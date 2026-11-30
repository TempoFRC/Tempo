#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "tempo/TempoAuto.h"
#include "AllianceSource.h"
#include "Background.h"
#include "AutoRun.h"
#include "CommandOps.h"
#include "ComposerAccess.h"
#include "RouteExecution.h"
#include "RouteLog.h"

namespace tempo::detail {

/// what a route command reads and drives, in Tempo types: the live pose, the
/// odometry reset, the chassis output, the robot clock and the measured speeds. `ticked`, which may
/// be empty, hears each tick: the speeds it commanded and the robot clock it
/// read.
struct RouteIo {
    std::function<detail::Pose2d()> pose;
    std::function<void(const detail::Pose2d&)> reset_pose;
    std::function<void(const detail::RobotSpeeds&)> output;
    std::function<double()> clock;
    std::function<void(TempoAuto&, const detail::RobotSpeeds&, double)> ticked;
    /// the drivetrain's measured robot-relative speeds, read before each tick,
    /// empty where none are reported: a route's first command, and the first
    /// after an arrive_with hand-off, steps from them within the leg's limits.
    std::function<std::optional<detail::RobotSpeeds>()> measured;
    /// The last command sent by any route sharing this drivetrain binding.
    std::shared_ptr<std::optional<detail::RobotSpeeds>> last_output =
        std::make_shared<std::optional<detail::RobotSpeeds>>();
};

/// one command's lifecycle, as the scheduler or a command group drives it.
class RouteStep {
public:
    virtual ~RouteStep() = default;
    virtual void initialize() = 0;
    virtual void execute() = 0;
    virtual bool is_finished() = 0;
    virtual void end(bool interrupted) = 0;
    /// whether ending now as finished hands recoveries still running to a tail.
    virtual bool hands_off() const { return false; }
};

/// one route occurrence: builds a fresh runtime every run, drives it with
/// `RouteExecution`, and ends its hooks when it ends. A route that is a step of
/// an auto joins that auto's `AutoRun`. One that runs on its own keeps its own
/// run for the recoveries it starts: run directly by the scheduler, it ends
/// with its route and hands each recovery still running to its own
/// `RecoveryTail`; inside a larger command it runs them to the end;
/// interrupted, it ends them. `hooks` says how its hooks run and what the route
/// command holds. A route that ends while one of its own ticks is on the stack,
/// as when a schedule that tick makes cancels the command it runs in, keeps its
/// runtime and hook state until that tick unwinds. A step of an auto that has
/// ended ticks no more and waits for the auto to end it. The WPILib-free half
/// of `tempo::TempoCommand`; mirrors Java `com.tempo.wpi.TempoCommand`.
///
/// Runtime construction and warm-up run off the robot loop. Before starting
/// the work, the loop reads the alliance source and captures the reset setting,
/// config and game pack (`BuildInputs`). The build uses those inputs in a
/// `BuildScope` to resolve the runtime's frame and configuration. In robot
/// planning mode, the loop does not wait for the build: `landed` reports
/// completion and `take` collects the result.
///
/// `hurry` moves a queued build to the urgent helper and stops requesting a
/// first plan. If the background helper has already started, the urgent helper
/// starts a second build because a thread at nice 19 may be starved by a busy
/// thread at nice 0. The first result is used and the other runtime is freed.
/// `discard` cancels queued work. Work already running frees its result on the
/// thread that built it. Destruction calls `discard`. Matches Java's `RouteBuild`.
class RouteBuild {
public:
    using RuntimeFactory = std::function<std::unique_ptr<TempoAuto>()>;

    /// what a build hands back: the runtime, whether the plans its warm-up asks
    /// for have been asked for (the first plan standing, for a route from its
    /// authored start), or the failure.
    struct Warmed {
        std::unique_ptr<TempoAuto> runtime;
        bool planned = false;
        std::exception_ptr failure;
    };

    /// build a runtime ahead of a run on the background helper, with its first
    /// plan where the route drives from its authored start and the plans of the
    /// later legs whose start it fixes.
    /// A route with no start pose starts from `live_start`, the robot's pose
    /// the loop read.
    static std::unique_ptr<RouteBuild> ahead(RuntimeFactory factory, Alliance alliance,
                                             std::optional<bool> reset,
                                             std::optional<detail::Pose2d> live_start = std::nullopt);
    /// Request plans for an existing `runtime` on the background helper. This
    /// includes the first leg if it drives from the authored start, and the
    /// later legs.
    static std::unique_ptr<RouteBuild> plan(std::unique_ptr<TempoAuto> runtime,
                                            RuntimeFactory factory, Alliance alliance,
                                            std::optional<bool> reset);
    /// build a runtime ahead of a run on the background helper, with no plans:
    /// a registered auto's route, built as Tempo is configured so a start
    /// nobody warmed has one to adopt.
    static std::unique_ptr<RouteBuild> unplanned(RuntimeFactory factory, Alliance alliance,
                                                 std::optional<bool> reset);
    /// build a runtime a loop is about to start on the urgent helper, without a
    /// first plan.
    static std::unique_ptr<RouteBuild> urgent(RuntimeFactory factory, Alliance alliance,
                                              std::optional<bool> reset,
                                              std::optional<detail::Pose2d> live_start = std::nullopt);
    /// build `runtime`, which the loop made as a start began, on the urgent
    /// helper, without a first plan. A hurry builds it nowhere else.
    static std::unique_ptr<RouteBuild> urgent(std::unique_ptr<TempoAuto> runtime,
                                              RuntimeFactory factory, Alliance alliance,
                                              std::optional<bool> reset);

    ~RouteBuild();
    RouteBuild(const RouteBuild&) = delete;
    RouteBuild& operator=(const RouteBuild&) = delete;

    /// whether the build asks for the runtime's plans as well: what the job
    /// read as it reached them, once it has.
    bool asks_for_plans() const;
    /// have a build started with no plans ask for them as well, so they land
    /// with the runtime. A job already past the point where it asks lands
    /// without them, and the next warm-up asks. Ignored once the loop has
    /// hurried the build to start.
    void ask_for_plans();
    /// whether a runtime, or a failure, has landed.
    bool landed() const;
    /// wait up to `limit` for the build to land, without running it here;
    /// whether it has. Tests wait this way; a robot loop never does.
    bool wait_landed_for(std::chrono::nanoseconds limit) const;
    /// what landed first; the other build, if any, is discarded. Only once `landed`.
    Warmed take();
    /// the loop needs the runtime now.
    void hurry();
    /// wait for the build and take it: the replay planning mode, and tests.
    Warmed join();
    /// wait for the build without hurrying it or giving up the plans it asks
    /// for, and take it: a warm-up where the loop waits for builds, and tests.
    /// A build no helper has started runs on the calling thread.
    Warmed settle();
    /// drop the build without waiting for it.
    void discard();
    /// the thread that ran the build, or empty while none has: a test seam.
    std::optional<std::thread::id> ran_on_for_testing() const;
    /// `ran_on_for_testing`, answerable after this build is gone: a test seam.
    std::function<std::optional<std::thread::id>()> ran_on_probe_for_testing() const;

private:
    struct Job;
    RouteBuild(std::shared_ptr<Job> job, std::shared_ptr<BackgroundTask> task);
    static std::shared_ptr<BackgroundTask> start(const std::shared_ptr<Job>& job, bool urgent);
    static void drop(std::shared_ptr<Job> job, std::shared_ptr<BackgroundTask> task);

    std::shared_ptr<Job> job_;
    std::shared_ptr<BackgroundTask> task_;
    std::shared_ptr<Job> rescue_job_;
    std::shared_ptr<BackgroundTask> rescue_;
    bool discarded_ = false;
};

/// how many runtimes a route command has taken in from a finished warm-up
/// build since the program began: a test seam that says a build has landed.
std::size_t warm_runtimes_landed_for_testing();

/// how many builds with no plans, and how many urgent builds, route commands
/// have started since the program began: test seams.
std::size_t unplanned_builds_for_testing();
std::size_t urgent_builds_for_testing();

/// make a helper's build of each runtime `failing` answers true for throw, or
/// with none, none. Set before the builds it covers start: a test seam.
void fail_builds_for_testing(std::function<bool(const TempoAuto&)> failing);

/// how a warmed command's pre-planning stands: the plans its warm-up asked for,
/// how many have landed, including any that found no route, and whether it has
/// finished, every runtime built and every plan it asks for asked for and
/// landed. The WPILib-free twin of `tempo::wpi::WarmProgress`.
struct WarmCounts {
    int plans_landed = 0;
    int plans_asked = 0;
    bool ready = false;

    /// this and `other` together, ready when both are.
    WarmCounts plus(const WarmCounts& other) const {
        return {plans_landed + other.plans_landed, plans_asked + other.plans_asked,
                ready && other.ready};
    }
    bool operator==(const WarmCounts&) const = default;
};

/// the commands robot code warms while disabled, so the warmed state of one
/// robot code stopped warming is freed: the runtimes and plans of an auto
/// deselected on the chooser. Robot code warms its selected auto once on every
/// disabled loop, so warm-ups count in epochs, not time: an epoch ends when a
/// command already warmed in it is warmed again, which is the next loop's
/// first warm-up, however long the loop took. As an epoch ends, a command not
/// warmed for `kStaleEpochs` epochs drops what its warm-up built, unless it
/// runs; warmed again, it builds it all again. Commands warmed together on each
/// loop, such as a selected auto and a backup, or the route commands of a
/// command group robot code built, keep theirs. As a command starts, every
/// other command robot code had stopped warming, one not warmed in the last
/// loop that warmed any, drops its warmed state at once, which cancels the
/// plans it still makes ahead: an auto deselected within the last second. One
/// warmed in that loop keeps its runtime and plans, so a route command that
/// starts later in the same group starts on them. A changed alliance needs no
/// entry here: each
/// command rebuilds a runtime resolved for the other alliance as it warms. Only
/// a warm-up robot code calls counts: a Setlist's warm-up of its own routes
/// registers nothing. A command leaves the registry as it is destroyed. The
/// root Tempo warms for the auto picked on a `TempoAutos` chooser is pinned: it
/// never goes stale, so it stays warm with a warm-up on any loop rather than
/// every loop. A new pick unpins the old, which then goes stale as any command
/// robot code stops warming does. Mirrors Java `com.tempo.wpi.WarmSelection`.
class WarmSelection {
public:
    /// a command whose warmed state can be dropped.
    class Root {
    public:
        /// drop what this command's warm-up built, unless it runs.
        virtual void drop_warmup() = 0;

    protected:
        Root() = default;
        Root(const Root&) = default;
        Root& operator=(const Root&) = default;
        /// leaves the registry, so it never holds a destroyed command.
        ~Root();
    };

    /// how many epochs a command goes unwarmed before it drops its warmed
    /// state: 50, a second of disabled loops at 20 ms.
    static constexpr std::uint64_t kStaleEpochs = 50;

    /// `root` is being warmed now. A command warmed again in the epoch ends
    /// it, and every other command not warmed for more than `kStaleEpochs`
    /// epochs drops what its warm-up built.
    static void warming(Root* root);
    /// an auto is starting with `root`: every other command robot code had
    /// stopped warming by the last loop that warmed any drops what its warm-up
    /// built, unless it runs, and leaves the registry. One warmed in that loop
    /// keeps its warm-up and its place. The starting command leaves the
    /// registry too, since its warm-up is spent.
    static void starting(Root* root);
    /// keep `root`, warmed by Tempo for the chooser's pick, from going stale.
    static void pin(Root* root);
    /// let every pinned command go stale again; what they warmed stays until it does.
    static void unpin_all();
    /// whether `root` is pinned: a test seam.
    static bool pinned_for_testing(const Root* root);
    /// forget every command: a test seam.
    static void reset_for_testing();
    /// how many commands the registry holds: a test seam.
    static std::size_t size_for_testing();
    /// `root` is gone.
    static void forget(Root* root);
};

class RouteCommandCore final : public RouteStep, public WarmSelection::Root {
public:
    using RuntimeFactory = std::function<std::unique_ptr<TempoAuto>()>;

    RouteCommandCore(RuntimeFactory factory, RouteIo io, CommandOps ops, HookPolicy hooks = {});
    ~RouteCommandCore() override;
    RouteCommandCore(const RouteCommandCore&) = delete;
    RouteCommandCore& operator=(const RouteCommandCore&) = delete;

    /// run as a step of `run`: count `match_time` from the moment that auto
    /// started, hand recoveries that outlive this route to it, and when the
    /// route ends report whether its last leg ends on a static heading and the
    /// arrival tolerance that leg accepts, empty where it keeps the configured
    /// default.
    void join_run(std::shared_ptr<AutoRun> run, bool static_exit_heading,
                  std::optional<double> exit_translation_tolerance_m = std::nullopt,
                  std::optional<double> exit_rotation_tolerance_rad = std::nullopt);

    /// pre-build the runtime and, for a route that drives from its authored
    /// start, its first plan. A no-op while a runtime for the live alliance is
    /// already waiting, and while a run is live, from initialize to end. The
    /// runtime is built, and its plan made, on a helper thread: where the loop
    /// does not wait for builds, a call only starts that work, or takes in what
    /// it finished, so the loop that calls it pays a field read and at most a
    /// hand-off. The alliance the runtime
    /// resolves its frame against is read here, on the loop. The first
    /// `initialize()` after the work finished adopts the runtime. One that comes
    /// sooner does not wait for it where the loop does not wait for builds: the
    /// build moves to the urgent helper and the run starts on the first loop
    /// after it lands. Where the loop waits for builds
    /// (`PlanningConfigs::in_background(false)`, or the replay planning
    /// mode), the warm-up and the start both complete on the loop that calls
    /// them, as a replay tick waits for each plan. One with nothing built builds
    /// on its own thread.
    void warmup();
    /// `warmup()` as robot code calls it, counting this command as one robot
    /// code warms (`WarmSelection`).
    void warmup_selected();
    /// how this route's pre-planning stands: the plans its warm-up asked for,
    /// the first leg's where the route drives from its authored start and each
    /// later leg's whose start the route fixes, and how many have landed. Not
    /// ready while the runtime is still being built, while the plans are still
    /// to be asked for, or while a run is live.
    WarmCounts warm_progress() const;
    /// how many plans of the first leg the warmed runtime's warm-up has asked
    /// for from the robot's pose; 0 with no warmed runtime.
    int live_plans_asked() const;
    /// how many poses the warmed runtime's warm-up has passed to the core; 0
    /// with no warmed runtime.
    int live_poses_reported() const;
    /// whether this command holds a warmed runtime now: false while a helper
    /// builds one or asks again for its plans.
    bool holds_warmed() const;
    /// what the run's first leg drove, in `first_plan_label`'s words; empty
    /// until the core has decided, as the first leg starts driving, and kept
    /// once the run ends.
    std::optional<std::string> plan_source() const;
    /// drop the runtime and plans the warm-up built, unless a run is live.
    void drop_warmup() override;
    /// build the runtime of the next run on the background helper, with no
    /// plans, when nothing is built or being built for it: a registered
    /// auto's routes, so a start nobody warmed adopts a runtime instead of
    /// waiting for one. Only where the loop does not wait for builds, and not
    /// for a route that starts at the robot's pose or reads its targets as it
    /// starts, which is built from what the loop reads then.
    void prebuild();
    /// whether a Setlist join waits for this route's runtime: a test seam.
    bool join_holding_for_testing() const { return join_holding_; }
    /// the runtime-frame start of the route the next run drives, building its
    /// runtime ahead of `initialize()` when none is waiting. The next
    /// initialize adopts that runtime. Empty while a build is in flight in the
    /// robot planning mode: the urgent helper builds it, and the caller asks
    /// again on a later loop.
    std::optional<detail::Pose2d> upcoming_start();
    /// whether the route `upcoming_start()` prepared runs mirrored.
    bool upcoming_flipped() const;
    /// the robot's live pose.
    detail::Pose2d live_pose() const { return io_.pose(); }
    /// Release the drivetrain with zero when a pending step ends.
    void stop_output();
    /// Slow within the upcoming leg's limits while its runtime builds, from
    /// `flow` (field vx, vy and turn rate) where nothing measured or sent gives
    /// the chassis's motion.
    /// Returns the field vx, vy and turn rate it commanded.
    std::array<double, 3> hold_at_rest(const std::optional<std::array<double, 5>>& flow = std::nullopt);
    void set_hold_constraints(std::function<TrajectoryConstraints()> constraints,
                              std::function<double()> track_width) {
        hold_constraints_ = std::move(constraints);
        hold_track_width_ = std::move(track_width);
    }
    /// slow the chassis to rest while a Setlist join waits for this route's
    /// runtime, from the motion `flow` names where the route before ended
    /// moving into this one (`hold_at_rest`), and say once when that has lasted
    /// a second, as a pending start does.
    /// Returns the field vx, vy and turn rate it commanded.
    std::array<double, 3> hold_for_join(const std::optional<std::array<double, 5>>& flow = std::nullopt);
    /// close a runtime built ahead of a run that will not come, releasing its
    /// handle. A build in flight is dropped without waiting: queued work never
    /// runs, and running work frees what it built on its own thread.
    void discard_upcoming();
    /// the run of the auto this route belongs to has started: a build still in
    /// flight for it moves to the urgent helper.
    void hurry_build();
    /// whether the run waits for its runtime's build to land before it starts.
    bool start_pending() const { return start_pending_; }
    /// whether the latest run failed as a drive to one target does: it could not
    /// start, its runtime could not be built, a tick faulted, or its last leg
    /// failed. A Setlist run skips its run_after commands then, and one whose
    /// connecting drive ended so has failed.
    bool drive_failed() const { return failed_at_start_ || run_faulted_ || last_leg_failed_; }
    /// whether the build of the route's runtime failed twice before the route
    /// started: its start fails the drive. Cleared as the command ends.
    bool start_failed() const { return start_failure_ != nullptr; }
    /// whether a warm-up left a runtime, or a build of one, for the next run.
    bool holds_warmup() const { return build_ != nullptr || warmed_ != nullptr; }
    /// whether this route, which its running auto has yet to reach, still has
    /// plans to ask for: its runtime is being built, or was built with its
    /// plans unasked, or holds plans that have yet to land, as when the robot
    /// is enabled before the warm-up has landed. A later leg that starts where
    /// the leg before it ends is asked for only once that leg's plan lands,
    /// which reading the progress takes in, so the route is asked until every
    /// plan has landed. Reads no native state: the last warm-up's reading
    /// stands. Mirrors Java `RouteCommand.plansDueAhead`.
    bool plans_due_ahead() const;
    /// ask for those plans as the warm-up would have, while the auto drives
    /// the routes before this one: take in a build that landed, and hand the
    /// helper below the loop the plan requests the start stopped. Returns
    /// whether more is left to ask for.
    bool plan_ahead_of_start();
    /// take over the runtime, or the build of one, that the warm-up of `other`
    /// left for its next run, where this command holds none: `other` is the
    /// same route of the same auto compiled for another root, so what it built
    /// is what this command would have. Mirrors Java `RouteCommand.takeWarmup`.
    void take_warmup(RouteCommandCore& other);
    /// the build or warm-up in flight, or nullptr: a test seam.
    const RouteBuild* build_for_testing() const { return build_.get(); }
    /// whether a start waits for a build in flight (true) or starts the run when
    /// it lands (false); the planning mode decides by default. A test seam.
    void waits_for_builds_for_testing(bool waits) { waits_for_builds_override_ = waits; }
    /// whether a runtime built ahead of the next run is waiting, once the build its
    /// warm-up started has finished: a test seam, which waits for the background
    /// work rather than abandon it.
    bool has_upcoming() {
        settle_warmup();
        return warmed_ != nullptr;
    }
    /// the runtime built ahead of the next run, or nullptr, as `has_upcoming`.
    const TempoAuto* upcoming_runtime() {
        settle_warmup();
        return warmed_.get();
    }
    /// wait for the build or warm-up in flight and take it in, without hurrying it.
    void settle_warmup();
    /// the reference pose the route is tracking now, or empty when it is not driving.
    std::optional<detail::Pose2d> reference_now() const;
    /// the command the scheduler knows this route command as, which its
    /// scheduled hooks never count as another command holding a subsystem.
    void set_owner(CommandHandle owner) { hooks_.owner = owner; }
    /// how the next run treats odometry: empty resets it by the route's own
    /// setting, false never resets it. A Setlist route step decides as its
    /// drive starts whether it is the first route of its auto to start; warmup
    /// plans ahead only a route that may reset.
    void set_reset(std::optional<bool> reset) { reset_override_ = reset; }
    /// mark this command's route as one with no start pose, which starts
    /// wherever the robot is: every runtime it builds starts from the robot's
    /// pose, read on the loop.
    void set_starts_at_live_pose(bool live) { starts_at_live_pose_ = live; }
    /// mark this command's route as one that reads a target from a supplier
    /// as each run starts: the loop reads them as the run starts and the
    /// runtime is built on the urgent helper, and the warm-up builds nothing
    /// ahead.
    void set_reads_targets_at_start(bool reads) { reads_targets_at_start_ = reads; }
    std::optional<bool> reset() const { return reset_override_; }
    /// the alliance a Setlist mixing blue and red routes resolves where the
    /// alliance source answers neutral, as its runtimes resolve it; empty, or
    /// an empty answer, where there is none.
    void set_alliance_fallback(std::function<std::optional<Alliance>()> fallback) {
        alliance_fallback_ = std::move(fallback);
    }
    /// call `listener` each time a leg of a run fails: the stall-or-deadline
    /// watchdog fires, the core fires a leg's fail case, or a leg is skipped or
    /// ends outside its arrival tolerance.
    void on_leg_failure(std::function<void()> listener) { leg_failure_ = std::move(listener); }
    /// hand the core's starts and ends of `owned` to `sink` rather than run
    /// them as this route's hooks; see `RouteExecution::step_hooks`.
    void step_hooks(std::vector<CommandHandle> owned, RouteExecution::StepSink sink) {
        step_owned_ = std::move(owned);
        step_sink_ = std::move(sink);
    }
    /// whether `command` runs as one of this route's hooks, here or in its run.
    bool runs_hook(CommandHandle command) const {
        return execution_ != nullptr && execution_->runs_hook(command);
    }
    /// the running hook of this route that refuses to give way to `incoming`, or null.
    CommandHandle hook_blocker(CommandHandle incoming) const {
        return execution_ != nullptr ? execution_->hook_blocker_for(incoming) : nullptr;
    }
    /// interrupt this route's hooks that are `incoming` or share a requirement with it.
    void claim_hooks(CommandHandle incoming) {
        if (execution_ != nullptr) execution_->claim_hooks_for(incoming);
    }
    /// how many ended runs still wait for a tick on the stack to unwind before
    /// their runtime is released.
    std::size_t retired_for_testing() const { return retired_.size(); }

    void initialize() override;
    void execute() override;
    bool is_finished() override;
    void end(bool interrupted) override;
    /// end the run before its route finishes, as a Setlist run's end_when or
    /// give_up_after does: interrupted, with the route's state left at done
    /// rather than cancelled.
    void end_early();
    bool hands_off() const override {
        return own_run_ && route_done_ && !own_run_->idle() && hooks_.scheduler.schedule_tail;
    }

    /// the runtime of the current run, or nullptr outside one.
    TempoAuto* runtime() const { return auto_.get(); }

    /// this route is step `step` of its auto, counting from 0, for the logged state.
    void set_step(int step) { step_ = step; }
    /// have every runtime this command builds end moving into the next drive
    /// the flow request `request` answers as the runtime is built
    /// (`TempoAuto::flow_request_`).
    void flow_into(std::function<std::shared_ptr<const FlowNext>()> request);
    /// start the next run from the motion `entry` names, field-frame vx, vy
    /// and turn rate, or at rest where it is empty.
    void set_flow_entry(std::optional<std::array<double, 3>> entry) { flow_entry_ = entry; }
    /// what the latest run left the robot doing as it ended moving into the
    /// next drive, or empty where it ended at rest.
    const std::optional<std::array<double, 5>>& flow_left() const { return flow_left_; }
    /// where the running route's last plan hands the robot to the next drive,
    /// x, y, heading, vx, vy and turn rate in the runtime frame, then the
    /// handover distance and 1 where the next drive is the next route itself or
    /// 0 where it is a drive to that route's start; or empty.
    std::optional<std::array<double, 8>> planned_exit() const;
    /// have the runtime the next run starts on plan its first leg ahead from
    /// `state`, where the drive before it plans to hand the robot over. False
    /// while that runtime is still being built, so a later loop asks again.
    bool expect_entry(const std::array<double, 8>& state);
    /// the handoff the latest plan made ahead was asked from, or empty: a test seam.
    const std::optional<std::array<double, 6>>& expected_entry_for_testing() const {
        return expected_entry_;
    }
    /// the name this command logs as when its run names no auto, and its
    /// pre-planning is reported under.
    void set_name(std::string name) { name_ = std::move(name); }

private:
    /// an ended run's runtime and hook state, kept until the tick that ended it unwinds.
    struct Retired {
        std::unique_ptr<TempoAuto> route;
        std::unique_ptr<RouteExecution> execution;
    };

    /// collect the build this command started, and say whether a start can go
    /// ahead now: false while a build is in flight in the robot planning mode,
    /// which then moves to the urgent helper, and true once `warmed_` holds a
    /// runtime the start can adopt. A runtime built ahead of the start is
    /// adopted only for the live alliance, the same game pack and the same
    /// serialized route; any other is freed. Where nothing is left to adopt,
    /// the urgent helper builds the runtime when the loop does not wait, and
    /// the loop builds it in the replay planning mode. A build in flight that
    /// fails is built once more on the urgent helper, and a second failure is
    /// rethrown as the start's own.
    bool ready_to_start();
    /// build the runtime the start under way runs on the urgent helper.
    void build_for_start();
    /// whether a start can adopt `warmed`, a runtime built ahead of it: built
    /// on the active game pack, under the background planning the active
    /// config states (`adopts_planning`), from the serialized route the factory
    /// builds now. A route with no start pose, serialized only as a run names the
    /// robot's pose, compares the planning values of its config instead.
    bool adoptable(TempoAuto& warmed);
    /// what is known of a warmed runtime against the active config.
    enum class Compared { Same, Different, NotYet };
    /// compare `warmed` with what the factory builds now, without serializing a
    /// route on the loop. Where a comparison is needed, the urgent helper makes
    /// it and a later call reads it; a run `starting` asks for none. Where the
    /// loop waits for builds, it compares here (`adoptable`).
    Compared compare_warmed(TempoAuto& warmed, bool starting);
    /// start the run if it can start now. Whether it started, or failed trying,
    /// which fails the drive and throws nothing.
    bool start_now();
    /// hold the robot at rest for a start still to come; a failure fails the drive.
    void hold_or_fail(bool say_long_hold);
    /// end the start under way as failed, naming the team callback that threw
    /// where one did. Throws nothing.
    void fail_at_start(const std::exception_ptr& failure);
    /// run a team callback of a start. One that throws stays named in
    /// `start_callback_`, so the failed start can say which it was.
    template <class Call>
    decltype(auto) calling(const char* callback, Call&& call) {
        start_callback_ = callback;
        if constexpr (std::is_void_v<std::invoke_result_t<Call>>) {
            std::forward<Call>(call)();
            start_callback_ = nullptr;
        } else {
            auto out = std::forward<Call>(call)();
            start_callback_ = nullptr;
            return out;
        }
    }
    /// whether the loop waits for a build in flight: where the planning mode
    /// has a tick wait for each plan it needs, read as the active config says
    /// now.
    bool waits_for_builds() const;
    /// take in a build that landed: its runtime becomes the warmed one. A
    /// failure frees what the build made, is said once, and returns false.
    bool land(RouteBuild::Warmed result, std::exception_ptr* failure = nullptr,
              std::unique_ptr<TempoAuto>* failed_runtime = nullptr);
    /// start the run on the runtime `ready_to_start` left, or one built here.
    void start_run();
    /// whether the run can start now: `ready_to_start`, and for a route that
    /// starts from the robot's pose or reads a supplied target, its runtime
    /// readied once by `prepare_live_start`. False while a build is in flight,
    /// and once a supplier failure has ended the run.
    bool can_start();
    /// ready the runtime of a route that starts from the robot's pose or reads
    /// a supplied target, on the loop as the run starts, without building it
    /// here: a warmed runtime started within the default arrival tolerance of
    /// where the robot is now is taken as it is; otherwise a runtime started
    /// from the robot's pose, its targets read, is built on the urgent helper
    /// and the run holds the chassis at rest until it lands. Answers the
    /// failure of a supplier that answered no target or threw, with nothing
    /// built.
    std::optional<TargetFailure> prepare_live_start();
    /// end the run that starts now as failed, before it drives: a supplied
    /// target could not be read. The console says why, the leg's
    /// `run_on_failure` recovery runs as a failed leg's does, the leg-failure
    /// listener hears of it, and the route finishes with the chassis at rest.
    void fail_run(const TargetFailure& failure);
    /// end the run that starts now as failed: its runtime could not be built,
    /// twice. The console says why (`tests/fixtures/api/routeStart.json`'s
    /// `buildFailed`), and the first leg's `run_on_failure` runs when the
    /// failed build left a route to read it from, as `fail_run` does.
    void fail_build(const std::exception_ptr& failure, std::unique_ptr<TempoAuto> runtime);
    /// hold the chassis at rest while the start waits for its runtime, saying
    /// once when it has waited `routeStart.json`'s `startHeldAfterS`.
    void hold_for_start();
    /// say once that a start or a join has held for a second.
    void say_if_held_long();
    /// count a start build that failed (`failure`) or that the start could not
    /// adopt, freeing what it built; the second fails the drive, keeping
    /// `runtime` to read its first leg's recovery from. Returns whether the
    /// start may build again.
    bool start_missed(std::exception_ptr failure, std::unique_ptr<TempoAuto> runtime);
    /// build the start's runtime again after a miss: a route that reads its
    /// targets as it starts reads them again (`prepare_live_start`), any other
    /// has the urgent helper build it.
    void build_again_for_start();
    /// the run's hook state, in the auto run it belongs to or one of its own.
    void begin_execution();
    /// the alliance a runtime of this occurrence resolves now, read on the loop
    /// for a build to resolve its frame against: what the alliance source
    /// answers, or the occurrence's fallback where the source answers neutral,
    /// so a build presets the alliance its runtime's consistency check expects.
    Alliance live_alliance() const;
    bool warm_retry_due() const;
    /// print, once each, the warmed runtime's plans that found no route
    /// (tests/fixtures/api/noRouteWarning.json).
    void report_no_route();

    void finish_route(bool interrupted = false);
    /// keep the running route on the configured follower gains: apply them when
    /// they differ from what the route last drove on.
    void apply_live_gains();
    /// whether the scheduler runs this command directly.
    bool runs_directly() const;
    /// whether this route is a step of an auto that has ended.
    bool auto_closed() const { return shared_run_ && shared_run_->closed(); }

    /// the robot's pose where the route starts at it, else empty.
    std::optional<detail::Pose2d> live_start() const {
        return starts_at_live_pose_ ? std::optional<detail::Pose2d>(io_.pose()) : std::nullopt;
    }

    RuntimeFactory factory_;
    // the motion the route before this one in a Setlist left the robot with,
    // which the next run starts from; empty to start at rest.
    std::optional<std::array<double, 3>> flow_entry_;
    // what the latest run left the robot doing as it ended moving into the
    // next drive; empty where it ended at rest or runs.
    std::optional<std::array<double, 5>> flow_left_;
    // the handoff the latest plan made ahead of a run was asked from.
    std::optional<std::array<double, 6>> expected_entry_;
    // the route has no start pose and starts wherever the robot is: each runtime
    // starts from the robot's pose the loop reads, the warmed one from the pose
    // read as its build began.
    bool starts_at_live_pose_ = false;
    bool reads_targets_at_start_ = false;
    std::optional<detail::Pose2d> warmed_live_start_;
    std::optional<detail::Pose2d> build_live_start_;
    // this start has readied its live runtime, once.
    bool live_prepared_ = false;
    // the build in flight is the one a start asked for, and the runtime it
    // lands is the one that start runs: it was built from the inputs the
    // start's loop captured.
    bool build_for_start_ = false;
    bool warmed_for_start_ = false;
    // the runtime the loop made as a start began, kept when its supplier failed.
    std::unique_ptr<TempoAuto> failed_start_;
    // when the pending start began holding, and whether it said it has held long.
    std::chrono::steady_clock::time_point pending_since_{};
    // the second failure of the start's build, and what that build left, kept
    // from a Setlist join for the route's own start.
    std::exception_ptr start_failure_;
    // the team callback that threw `start_failure_`, empty for a failed build.
    const char* failed_callback_ = nullptr;
    // the team callback a start is calling, left set by one that throws.
    const char* start_callback_ = nullptr;
    std::unique_ptr<TempoAuto> failed_build_;
    bool held_said_ = false;
    RouteIo io_;
    std::function<TrajectoryConstraints()> hold_constraints_;
    std::function<double()> hold_track_width_;
    std::array<double, 10> brake_history_{};
    bool braking_ = false;
    // set while end_early() ends the run.
    bool ending_early_ = false;
    bool first_output_ = true;
    CommandOps ops_;
    HookPolicy hooks_;
    std::shared_ptr<AutoRun> shared_run_;
    bool static_exit_heading_ = true;
    std::optional<double> exit_translation_tolerance_m_;
    std::optional<double> exit_rotation_tolerance_rad_;
    std::shared_ptr<AutoRun> own_run_;
    std::unique_ptr<TempoAuto> auto_;
    mutable std::optional<std::string> plan_source_;
    // the runtime built ahead of a run, and the build or warm-up of one still in
    // flight on a helper thread, whose result becomes `warmed_` when the loop
    // collects it. A runtime handed to a warm-up belongs to it until it lands.
    std::unique_ptr<TempoAuto> warmed_;
    std::unique_ptr<RouteBuild> build_;
    // whether the warmed runtime's plans are asked for (its first plan landed,
    // for a route from its authored start, and its later legs' asked for), and
    // when the last warm-up attempt that had not done so finished, so the loop
    // asks again about every second.
    bool warm_planned_ = false;
    // whether every plan asked for had landed when a warm-up last read the
    // progress
    bool warm_landed_ = false;
    // whether the warm-up is still to read which of the warmed runtime's
    // plans found no route: one has landed unplanned since it last read, or
    // the last plan landed while a run asked ahead of this route's start
    bool no_route_check_due_ = false;
    // whether this warm-up is a running auto's, asking ahead of this route's
    // start on an enabled loop, where nothing is read or printed
    bool planning_ahead_of_start_ = false;
    // planning values that differ from the warmed runtime's, and the live poll
    // count they were first seen at. The warmed runtime is built again once they
    // have held for two polls, so a supplier that keeps moving never stops a
    // warm-up from finishing.
    std::optional<detail::RobotConfig> pending_planning_;
    uint64_t pending_planning_since_ = 0;
    // the helper's comparison of what a warmed runtime was built from with one
    // config generation: -1 until it answers, then 1 for the same route, else 0.
    struct WarmComparison {
        std::shared_ptr<const detail::AuthoredRoute> route;
        std::shared_ptr<const detail::ResolvedConfig> config;
        std::uint64_t generation = 0;
        std::shared_ptr<std::atomic<int>> verdict;
    };
    std::optional<WarmComparison> comparison_;
    std::chrono::steady_clock::time_point warm_attempt_ended_{};
    // the last failure a background build reported, so a route that cannot be
    // built is said once.
    std::string warm_failure_;
    // initialize found the runtime's build in flight: the run starts on the
    // first execute after it lands.
    bool start_pending_ = false;
    // the start builds this start asked for that failed or that the start could
    // not adopt: the second fails the drive.
    int start_misses_ = 0;
    // a Setlist join holds at rest for this route's runtime: since when, for
    // the line a long hold prints.
    bool join_holding_ = false;
    // whether the loop waits for a build in flight rather than start the run
    // when it lands, in place of what the planning mode decides
    // (waits_for_builds()); empty for the planning mode's.
    std::optional<bool> waits_for_builds_override_;
    std::unique_ptr<RouteExecution> execution_;
    // the follower gains the running route drives on, empty until known.
    std::optional<FollowerGains> applied_gains_;
    double start_time_s_ = 0.0;
    bool initialized_ = false;
    // from initialize to end, which a scheduler or a larger command decides.
    bool running_ = false;
    bool route_done_ = false;
    // whether the latest run's last leg was skipped or missed.
    bool last_leg_failed_ = false;
    // whether the latest run ended as it started, with no runtime to drive.
    bool failed_at_start_ = false;
    // whether a tick fault ended the latest run.
    bool run_faulted_ = false;
    std::optional<bool> reset_override_;
    std::function<std::optional<Alliance>()> alliance_fallback_;
    std::function<void()> leg_failure_;
    std::vector<CommandHandle> step_owned_;
    RouteExecution::StepSink step_sink_;
    // what this run hands the logging consumers; null when nothing consumes.
    std::unique_ptr<RouteLog> log_;
    // which of its auto's routes this one is, and its own name.
    int step_ = 0;
    std::string name_;
    // execute calls on the stack, and the runs that ended under them.
    int ticking_ = 0;
    std::vector<Retired> retired_;
};

/// one path run of an auto. It starts the run's whole-run `run_before`
/// commands and waits for them; then its drive starts. The first route of the
/// auto to start resets odometry by its own setting and drives from where it
/// was authored to start. Every later one compares the robot's live pose with
/// the route's start in the route's runtime frame (`needs_connector`), and
/// when the robot is outside the arrival tolerance of the route that just
/// ended it drives there first; then the route runs. The connecting drive is a
/// one-leg route in the route's frame and avoid settings at the default speed
/// and control, with no hooks, no timeout and no odometry reset. A whole-run
/// `run` on a match time or a `when` condition may fire while it drives; one
/// at a fraction of the drive measures the route's own path. The run's commands
/// end with it; `end_when` and `give_up_after` end it early.
/// Then the whole-run `run_after` commands start, and the step waits for them.
/// Ended before the route starts, it closes the runtime built for the route.
/// Once its auto has ended it runs nothing more and waits for the auto to end
/// it.
///
/// a route step followed in its sequence by another route step starts that
/// step on the loop it ends. Where nothing is to happen at rest between the
/// two (no whole-run `run_after` here, no whole-run `run_before` there, no
/// `run_before` on the next route's first leg, and a next route with a start
/// pose of its own), the route ends moving into the next drive: the next
/// route, or the drive to its start. The core decides the speed and ends at
/// rest where the route's last waypoint arrives stopped
/// (`tempo_auto_flow_into_v2`). While the route drives its last stretch, the
/// next drive plans its first leg from where the route plans to hand over. A
/// connecting drive flows into its route the same way. Mirrors the Java
/// Setlist's `RouteStep`.
class RunStepCore final : public RouteStep {
public:
    using CoreFactory = std::function<std::unique_ptr<RouteCommandCore>(
        RouteCommandCore::RuntimeFactory)>;

    RunStepCore(std::shared_ptr<const void> definition, std::unique_ptr<RouteCommandCore> route,
                RunScope whole, std::shared_ptr<AutoRun> run,
                std::function<std::optional<Alliance>()> fallback_alliance,
                CoreFactory make_core, CommandOps ops, std::function<double()> clock);

    void initialize() override;
    void execute() override;
    bool is_finished() override;
    void end(bool interrupted) override;

    /// whether the latest run drove to the route's start first.
    bool connected() const { return connector_ != nullptr; }
    /// whether the latest run is on its connecting drive now.
    bool connecting() const {
        return phase_ == Phase::Drive && connector_ != nullptr && !route_started_;
    }
    /// whether the latest run started the route itself.
    bool route_started() const { return route_started_; }
    RouteCommandCore& route() { return *route_; }
    /// the connecting drive of the latest run, kept after it ends; nullptr when none ran.
    RouteCommandCore* last_connector() const { return connector_.get(); }
    /// `following` comes after this step in its sequence: it starts on the loop
    /// this step ends, and where nothing is to happen at rest between them,
    /// this step's route ends moving into it.
    void link_next(RunStepCore& following);
    /// `link_next`, `following` starting inside nested Setlists whose
    /// finally_do actions are `scopes`, outermost first: they run, innermost
    /// first, when `following` fails as this step starts it, since the
    /// groups around it never started those Setlists.
    void link_next(RunStepCore& following,
                   std::vector<std::vector<std::function<void()>>> scopes);
    /// the route step `link_next` linked this step to, nullptr when none.
    RunStepCore* linked_next() const { return next_; }

private:
    enum class Phase { Before, Drive, After, Done };

    /// the step has ended: the route step after it starts on this loop.
    void hand_on();
    /// start this step on the loop the step before it ends, and run its first
    /// loop there; the initialize its group calls next is spent.
    void prestart();
    /// once the route drives the stretch it hands over from, have the next
    /// drive plan its first leg from where the route plans to hand the robot over.
    void expect_next();
    /// plan this step's first drive ahead from `exit`, where the route before
    /// it plans to hand the robot over: this route's first leg where the core
    /// flows that route into it (`exit[7]`), and otherwise a connecting drive
    /// built now from there. Where the core flows into the route but the
    /// planned handoff stands within half the previous route's tolerances
    /// (`translation`, `rotation`) of needing a drive to the start, that drive
    /// is built too, so the join never builds one on the robot loop. Asked each
    /// loop; the core plans again only when the handoff moves. False while a
    /// runtime it needs is still being built.
    bool expect_entry(const std::array<double, 8>& exit, bool previous_static,
                      double translation, double rotation);
    /// have the route plan its first leg from where its connecting drive plans
    /// to hand the robot over, asked each loop as `expect_entry` is.
    void expect_route();
    /// release a connecting drive built ahead that the join did not run.
    void drop_prebuilt();
    /// the connecting drive from `origin`, in the runtime frame, to the route's
    /// start, flowing into the route where its first leg runs no `run_before`;
    /// nullptr where it cannot be built, with a console line unless it is built
    /// `ahead` of the join, which builds it again from the live pose.
    std::unique_ptr<RouteCommandCore> build_connector(const detail::Pose2d& origin, bool ahead);

    /// the loop's work for the current phase; execute() ends the step at rest
    /// when it throws.
    void execute_phase();
    /// the whole-run run_before commands are done; the drive starts.
    void begin_drive();
    void drive();
    /// start the route, from the motion `flow` names where the drive before it
    /// ended moving into it.
    void start_route(const std::optional<std::array<double, 5>>& flow = std::nullopt);
    /// the connecting drive failed: its leg gave up, stalled or had no route, or
    /// the drive could not be built. The run fails as one that gave up does:
    /// its run_on_failure starts, its route does not drive and its run_after
    /// commands are skipped. The chassis is commanded to rest, and the next
    /// join decides from rest.
    void fail_join();
    /// the drive is over: its whole-run commands end and, unless the run
    /// `failed` (it gave up, its connecting drive failed, or its last leg was
    /// missed or skipped), the run_after commands start, one at a time in
    /// written order.
    void end_drive(bool early, bool failed);
    /// whether the commands the step waits for have all ended; the one running
    /// is dropped once it ends and the next written starts.
    bool waited_out();
    void fire_due_triggers();
    /// start a whole-run command. One already running keeps running. It takes
    /// over from a hook, recovery or whole-run command that is the same command
    /// or shares a requirement with it, unless that one does not allow
    /// interruption. Returns whether it runs.
    bool start_hook(CommandHandle command);
    /// a leg failed, the connecting drive failed or the run gave up: the
    /// whole-run recovery starts, once a run.
    void fail();
    /// decide the join from the live pose and the route's start, then start the
    /// connecting drive or the route. While the route's runtime is still being
    /// built, its start is not known: the step slows the chassis within the
    /// limits, from the motion a route that flowed into it left, since a
    /// drivetrain command before it may have left one standing, and a later
    /// loop decides from the slowed motion.
    void join();
    /// the connecting drive to `start`, or nullptr when the robot is at it.
    std::unique_ptr<RouteCommandCore> connector_from_live_pose(const detail::Pose2d& start);
    bool stopped() const { return run_->closed(); }
    /// a start or an end the core decided, on the connecting drive or the
    /// route, for one of the run's own state triggers or run_while commands. A
    /// state trigger starts once a run; a run_while command starts and ends
    /// with its state, and one already running when the route takes the watch
    /// over from the connecting drive keeps running.
    void core_fired(CommandHandle command, bool end);
    /// the commands whose starts and ends the core decides for this step.
    std::vector<CommandHandle> core_owned() const;

    std::shared_ptr<const void> definition_;
    std::unique_ptr<RouteCommandCore> route_;
    RunScope whole_;
    std::shared_ptr<AutoRun> run_;
    std::function<std::optional<Alliance>()> fallback_alliance_;
    CoreFactory make_core_;
    CommandOps ops_;
    std::function<double()> clock_;
    RunHooks hooks_;
    // when each whole-run run is due: a match time on the auto clock, or a predicate.
    std::vector<std::function<bool()>> trigger_due_;
    std::vector<bool> trigger_fired_;
    // the whole-run run_before or run_after command the step waits for now,
    // and those written after it.
    std::vector<CommandHandle> waiting_;
    std::vector<CommandHandle> queued_;
    Phase phase_ = Phase::Done;
    std::unique_ptr<RouteCommandCore> connector_;
    bool connector_running_ = false;
    // the route step after this one in its sequence, which starts on the loop
    // this one ends; nullptr where something else follows.
    RunStepCore* next_ = nullptr;
    /// the finally_do actions of the nested Setlists `next_` starts inside,
    /// outermost first
    std::vector<std::vector<std::function<void()>>> next_scopes_;
    // this run started the step after it; and this step was started by the one
    // before it, so the initialize its group calls next is spent.
    bool handed_on_ = false;
    bool prestarted_ = false;
    // this step ended as it handed on, so the end its group calls next is spent.
    bool ended_by_hand_on_ = false;
    // this step runs the first loop the step before started it on.
    bool in_prestart_ = false;
    // the connecting drive the step before built ahead from where it planned
    // to hand over; nullptr where it built none.
    std::unique_ptr<RouteCommandCore> prebuilt_;
    bool route_started_ = false;
    // the drive has started but the route's start is not known yet: its
    // runtime's build is in flight, and the join is decided on the first loop
    // after it lands.
    bool awaiting_start_ = false;
    double drive_start_s_ = 0.0;
    bool failed_ = false;
    // the join under way needed a connecting drive that could not be built.
    bool connector_unbuilt_ = false;
    // which of its auto's routes this step's latest drive is, counting from 0.
    int step_ = 0;
    // the route's finally_do actions, run as the step ends however it ends.
    std::vector<std::function<void()>> route_finally_;
    // whether this start has yet to run route_finally_.
    bool finally_due_ = false;
    // the run's own state triggers and run_while commands, whose starts and
    // ends the core decides, and the state triggers that fired this run.
    std::vector<CommandHandle> core_once_;
    std::vector<CommandHandle> core_level_;
    std::vector<CommandHandle> fired_once_;
};

/// a `when(...)`: as it starts it makes its check once and runs the side it
/// picked, or nothing when the check is false and there is no `otherwise`.
/// Once its auto has ended it starts and runs nothing. Mirrors the Java
/// Setlist's `Branch`.
class BranchCore final : public RouteStep {
public:
    BranchCore(std::function<bool()> check, std::unique_ptr<RouteStep> yes,
               std::unique_ptr<RouteStep> no, std::shared_ptr<AutoRun> run);

    void initialize() override;
    void execute() override;
    bool is_finished() override;
    void end(bool interrupted) override;

    /// the side the latest start picked, or nullptr.
    RouteStep* chosen() const { return chosen_; }

private:
    std::function<bool()> check_;
    std::unique_ptr<RouteStep> yes_;
    std::unique_ptr<RouteStep> no_;
    std::shared_ptr<AutoRun> run_;
    RouteStep* chosen_ = nullptr;
};

/// a native step run as part of an auto's tree. As it starts it takes over
/// from a recovery that is the same command or shares a requirement with it;
/// when that recovery does not allow interruption the step does not run, the
/// way the scheduler refuses a command, and a console line says so. One that
/// requires the drivetrain makes the next route's heading count again. The
/// command runs and ends once per start. Once its auto has ended it runs no
/// more and does not report finished, and it ends when the auto ends it.
class CommandLeafCore final : public RouteStep {
public:
    CommandLeafCore(CommandHandle command, bool drives, std::shared_ptr<AutoRun> run,
                    CommandOps ops);

    void initialize() override;
    void execute() override;
    bool is_finished() override;
    void end(bool interrupted) override;

    /// whether a running recovery refused the latest start.
    bool refused() const { return refused_; }

private:
    CommandHandle command_;
    bool drives_;
    std::shared_ptr<AutoRun> run_;
    CommandOps ops_;
    bool refused_ = false;
    // started and not yet ended.
    bool running_ = false;
};

/// an auto that could not begin its run for `failure`: send zero through the
/// bound drivetrain and, when `print` is set, print the line a run that ends on a
/// failure prints.
void end_unstarted_auto(const std::string& auto_name, std::exception_ptr failure, bool print);

/// the loop of the command a Setlist hands out. Each initialize compiles a
/// fresh tree and a fresh `AutoRun`. It starts the auto clock on its first
/// loop and executes the run's recoveries after the tree each loop. When the
/// tree finishes with recoveries still running, a root the scheduler runs
/// directly ends and schedules each as its own `RecoveryTail`; a root inside a
/// larger command, a decorator included, runs them to the end. Interrupting the
/// root ends its recoveries. It ends by closing the runtimes built ahead of
/// time for routes that never ran, and its run with them, so a step a command
/// group starts again afterwards stays ended. A step or hook can end this
/// command from inside one of its calls, as a schedule that takes a subsystem
/// it holds does. The run then closes at once, so every step of it does
/// nothing more, and the tree, its recoveries and the warmed runtimes end as
/// the outermost call returns: a group of the tree whose own call is still on
/// the stack goes on over members that have not ended. A warmup compiles the
/// next run early, and the next initialize runs that tree. The WPILib-free half
/// of the adapter's root command; mirrors Java `Setlist.FreshRootCommand`.
class RootRunCore final : public RouteStep, public WarmSelection::Root {
public:
    /// one run's tree, the run its steps share, and its route commands.
    struct Compiled {
        std::unique_ptr<RouteStep> tree;
        std::shared_ptr<AutoRun> run;
        std::vector<RouteCommandCore*> routes;
        /// the Setlist's finally_do actions, run as the root ends, after its
        /// recoveries are handed off or ended.
        std::vector<std::function<void()>> finally_actions;
    };

    RootRunCore(std::function<Compiled()> compile, std::function<double()> clock,
                SchedulerPort scheduler);
    ~RootRunCore() override;
    RootRunCore(const RootRunCore&) = delete;
    RootRunCore& operator=(const RootRunCore&) = delete;

    /// compile the next run now, while the robot is disabled, and build every
    /// route's runtime; a route that may be the first to start and resets
    /// odometry also takes its first plan. The next initialize runs that tree.
    /// Called again, it compiles nothing and rebuilds only a runtime resolved
    /// for an alliance that has since changed. Does nothing while a run is live.
    void warmup();
    /// `warmup()` as robot code calls it, counting this command as one robot
    /// code warms (`WarmSelection`); its routes warm without counting.
    void warmup_selected();
    /// how the pre-planning of every route in the compiled run stands, summed;
    /// ready once the run is compiled and every route's is.
    WarmCounts warm_progress() const;
    /// drop every runtime and plan the warm-up built, unless a run is live. The
    /// compiled run has not run, so the next run adopts it and its initialize
    /// compiles nothing.
    void drop_warmup() override;
    /// build the runtimes of the next run's routes on the background helper,
    /// with no plans, and again after every run: a registered auto's root, so
    /// a start nobody warmed adopts them.
    void prebuild();
    /// whether a run compiled by `warmup()` waits for the next initialize.
    bool has_upcoming() const { return upcoming_.tree != nullptr; }
    /// the route commands of the run `warmup()` compiled, in compile order.
    const std::vector<RouteCommandCore*>& upcoming_routes() const { return upcoming_.routes; }
    /// a root robot code made for an auto starts on the run its auto's
    /// pre-planning warmed: where this root holds no warm-up of its own and
    /// `source`, not running, holds one, the two swap the runs `warmup()`
    /// compiled. Both runs come from the same routes and hooks, so the warmed
    /// one runs here and the other is left to `source`, which the start then
    /// drops as it drops every other warm-up. Returns whether they swapped.
    /// Mirrors Java `FreshRootCommand.adoptWarmed`.
    bool adopt_warmed(RootRunCore& source);
    /// a root the scheduler runs starts on what pre-planning warmed for the
    /// root `Tempo::update()` runs: where this root holds no warm-up of its own
    /// and `source`, compiled from the same Setlist and not running, holds one,
    /// each route of this root's next run takes the runtime and build of the
    /// same route of `source`'s. Each root keeps its tree, whose groups are its
    /// own. Returns whether the routes were handed over.
    bool take_route_warmups(RootRunCore& source);
    /// compile the run the next initialize adopts, where it can be compiled
    /// now. One that cannot, such as a run read before `Tempo::configure`, is
    /// compiled by the next warm-up or initialize, which reports the failure.
    void compile_ahead();

    void initialize() override;
    void execute() override;
    bool is_finished() override;
    void end(bool interrupted) override;
    bool hands_off() const override {
        return tree_done_ && run_ && !run_->idle() && scheduler_.schedule_tail;
    }

    /// whether the current run's tree has finished; recoveries may still run.
    bool tree_done() const { return tree_done_; }
    /// the current run, or nullptr outside one.
    AutoRun* run() const { return run_.get(); }
    /// whether a call of this command is on the stack.
    bool in_call() const { return calls_ > 0; }
    /// how many ended runs still wait for a call on the stack to return.
    std::size_t retired_for_testing() const { return retired_.size(); }

private:
    /// an ended run: its tree, whether the tree was still running, its run,
    /// its route commands and how it ended. Ended from inside a call, it is
    /// finished as the outermost call returns.
    struct Retired {
        std::unique_ptr<RouteStep> tree;
        bool tree_running = false;
        std::shared_ptr<AutoRun> run;
        std::vector<RouteCommandCore*> routes;
        bool interrupted = false;
        std::vector<std::function<void()>> finally_actions;
    };
    /// one call of this command on the stack. The outermost, as it returns,
    /// finishes every run that ended under it: `finish` where the call
    /// returns normally, rethrowing a failure of that work; the destructor
    /// where it throws, keeping the call's own failure.
    class Call final {
    public:
        explicit Call(RootRunCore& core);
        ~Call();
        void finish();
        Call(const Call&) = delete;
        Call& operator=(const Call&) = delete;

    private:
        RootRunCore& core_;
        bool finished_ = false;
    };

    /// the run's start, loop, finished check and end, which `initialize`,
    /// `execute`, `is_finished` and `end` run and contain.
    void start_run();
    void run_loop();
    bool run_finished();
    void end_run(bool interrupted);
    /// end this run because `failure` left its tree: a hook threw, or
    /// anything else the tree runs failed. The whole auto ends as interrupted,
    /// with its routes, steps, recoveries and finally_do actions, the
    /// drivetrain is sent zero, and one console line says what failed. The
    /// root then reports itself finished, so whatever runs it, the scheduler
    /// or `Tempo::update()`, ends it and releases what it requires, and the
    /// failure stops here instead of reaching the robot loop. A failure under
    /// a call of this command still on the stack goes on to that call, which
    /// contains it. Mirrors Java `FreshRootCommand.fault`;
    /// tests/fixtures/api/runnableAcceptance.json, autoFailure.
    void fault(std::exception_ptr failure);
    /// end `retired`'s tree, its recoveries and its routes' warmed runtimes.
    void finish_end(Retired retired);
    /// finish every run that ended under a call now returned.
    void settle();

    std::function<Compiled()> compile_;
    std::function<double()> clock_;
    SchedulerPort scheduler_;
    std::unique_ptr<RouteStep> tree_;
    std::shared_ptr<AutoRun> run_;
    std::vector<RouteCommandCore*> routes_;
    // the routes of the run that have yet to start and whose plans the warm-up
    // had not asked for as the run started, and the loops since they were last
    // asked for.
    std::vector<RouteCommandCore*> plans_ahead_;
    int plans_ahead_loops_ = 0;
    std::vector<std::function<void()>> finally_;
    bool tree_done_ = false;
    // the run ended on a failure; the root reports itself finished until it
    // starts again.
    bool faulted_ = false;
    // the auto's name, kept from the run for the line a failure prints.
    std::string auto_name_;
    int calls_ = 0;
    std::vector<Retired> retired_;
    // the next run, compiled ahead and not started. Destroying it closes the
    // runtimes its routes built.
    Compiled upcoming_;
    // whether this root builds its routes' runtimes ahead of every run: a
    // registered auto's root, which lives as long as its auto.
    bool prebuilds_ = false;
};

/// compiles the route leaves and branch checks of one run of a Setlist. Every
/// route compiles to a `RunStepCore` that decides as its drive starts whether
/// it is the run's first route. A frame shared by the whole run supplies the
/// alliance a mixed Blue and Red auto falls back on.
class RouteCompiler final {
public:
    using IoFactory = std::function<RouteIo()>;

    RouteCompiler(std::shared_ptr<AutoRun> run, CommandOps ops, IoFactory make_io);

    /// the step for one Composer route leaf, in compile order: `definition` is
    /// the occurrence with its run's leg commands merged in and `whole` its
    /// whole-run commands. A route that `may_be_first` is built to reset by its
    /// own setting, so warmup can plan it ahead.
    std::unique_ptr<RouteStep> compile(const std::shared_ptr<const void>& definition,
                                       const RunScope& whole, bool may_be_first);
    /// what a branch checks, once, as the auto reaches it: `predicate`, or the
    /// auto clock reaching `match_time_s` when `predicate` is empty.
    std::function<bool()> branch_check(std::function<bool()> predicate,
                                       double match_time_s) const;
    /// a route command over `factory`, built with this run's io and ops.
    std::unique_ptr<RouteCommandCore> make_core(RouteCommandCore::RuntimeFactory factory) const;

    /// every route command compiled so far, the ones a warmup prepares.
    const std::vector<RouteCommandCore*>& routes() const { return routes_; }
    const std::shared_ptr<AutoRun>& run() const { return run_; }

private:
    std::shared_ptr<AutoRun> run_;
    CommandOps ops_;
    IoFactory make_io_;
    std::shared_ptr<AuthoredAllianceFrame> frame_;
    std::vector<RouteCommandCore*> routes_;
};

/// every requirement token the hook commands of a route hold, in hook order,
/// each once and the drivetrain token left out: what a route command requires
/// beside the drivetrain.
std::vector<const void*> route_hook_requirements(const std::shared_ptr<const void>& definition,
                                                 const CommandOps& ops);
/// what a route step holds beside the drivetrain: its route's hook
/// requirements, then those of its run's whole-run commands, each once.
std::vector<const void*> run_requirements(const std::shared_ptr<const void>& definition,
                                          const RunScope& whole, const CommandOps& ops);
/// a run's whole-run commands as hooks, leg -1 standing for the whole run.
std::vector<ComposerAccess::Hook> whole_run_hooks(const RunScope& whole);
/// "the route from (x.xx, y.yy)", its authored start, or "the route from the
/// robot's pose" for a route with no start pose.
std::string route_name(const std::shared_ptr<const void>& definition);
/// "{kind} command '{name}' on the way to waypoint {n} of the route from
/// (x.xx, y.yy)", as the editor names the stretch; a whole-run command (leg -1)
/// is "on the whole drive of" its route.
std::string hook_name(const ComposerAccess::Hook& hook,
                      const std::shared_ptr<const void>& definition, const CommandOps& ops);
/// a route hook runs while its route drives, so one that needs the drivetrain
/// could only fight the route for it, and a run's whole-run commands likewise:
/// throws `std::invalid_argument` naming it.
void require_hooks_off_the_drivetrain(const std::shared_ptr<const void>& definition,
                                      const CommandOps& ops, const RunScope& whole = {});

}  // namespace tempo::detail
