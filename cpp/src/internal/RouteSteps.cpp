#include "RouteSteps.h"
#include "ConsoleLines.h"
#include "tempo/detail/Console.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <thread>
#include <utility>

#include "BuildInputs.h"
#include "DirectRuns.h"
#include "AngularDefaults.h"
#include "AutoRegistry.h"
#include "LiveConfig.h"
#include "LoopPriority.h"
#include "NativeHooks.h"
#include "PlanningMode.h"
#include "RouteConfig.h"
#include "RouteJoin.h"
#include "tempo/Facade.h"
#include "tempo/Mirroring.h"
#include "tempo/detail/Native.h"

namespace tempo::detail {

namespace {
std::atomic<std::size_t> g_warm_runtimes_landed{0};
}  // namespace

std::size_t warm_runtimes_landed_for_testing() { return g_warm_runtimes_landed.load(); }

namespace {
std::atomic<std::size_t> g_unplanned_builds{0};
std::atomic<std::size_t> g_urgent_builds{0};
}  // namespace

std::size_t unplanned_builds_for_testing() { return g_unplanned_builds.load(); }

namespace {
std::function<bool(const TempoAuto&)>& failing_builds() {
    static std::function<bool(const TempoAuto&)> failing;
    return failing;
}
}  // namespace

void fail_builds_for_testing(std::function<bool(const TempoAuto&)> failing) {
    failing_builds() = std::move(failing);
}
std::size_t urgent_builds_for_testing() { return g_urgent_builds.load(); }

namespace {

/// free `runtime` on the background helper: freeing the core runtime drops its
/// plans, caches and pack count, which costs a roboRIO loop more than a
/// millisecond. Its custom controller ends here, on the calling thread.
void release(std::unique_ptr<TempoAuto> runtime) {
    if (!runtime) return;
    try {
        ComposerAccess::end_control(*runtime);
    } catch (...) {
        // the runtime latches a controller's failure; nothing escapes here.
    }
    submit_background([stale = std::shared_ptr<TempoAuto>(std::move(runtime))]() mutable {
        stale.reset();
    });
}

}  // namespace

namespace {

/// the commands robot code warms, each with the epoch it was last warmed in,
/// and the epoch now. Recursive: a command a stale one drops as it drops its
/// warm-up leaves the registry.
struct WarmRegistry {
    std::recursive_mutex mutex;
    std::vector<std::pair<WarmSelection::Root*, std::uint64_t>> roots;
    std::uint64_t epoch = 0;
    // the commands pinned for the chooser's pick, which never go stale.
    std::vector<WarmSelection::Root*> pinned;
};

bool is_pinned(const WarmRegistry& registry, const WarmSelection::Root* root) {
    return std::find(registry.pinned.begin(), registry.pinned.end(), root) !=
           registry.pinned.end();
}

WarmRegistry& warm_registry() {
    static WarmRegistry registry;
    return registry;
}

}  // namespace

WarmSelection::Root::~Root() { WarmSelection::forget(this); }

void WarmSelection::warming(Root* root) {
    WarmRegistry& registry = warm_registry();
    std::lock_guard lock(registry.mutex);
    auto known = std::find_if(registry.roots.begin(), registry.roots.end(),
                              [root](const auto& entry) { return entry.first == root; });
    std::vector<Root*> stale;
    if (known != registry.roots.end() && known->second == registry.epoch) {
        ++registry.epoch;
        for (auto it = registry.roots.begin(); it != registry.roots.end();) {
            if (it->first != root && !is_pinned(registry, it->first) &&
                registry.epoch - it->second > kStaleEpochs) {
                stale.push_back(it->first);
                it = registry.roots.erase(it);
            } else {
                ++it;
            }
        }
        known = std::find_if(registry.roots.begin(), registry.roots.end(),
                             [root](const auto& entry) { return entry.first == root; });
    }
    if (known == registry.roots.end()) {
        registry.roots.emplace_back(root, registry.epoch);
    } else {
        known->second = registry.epoch;
    }
    for (Root* dropped : stale) dropped->drop_warmup();
}

void WarmSelection::starting(Root* root) {
    AutoRegistry::auto_started();
    WarmRegistry& registry = warm_registry();
    std::lock_guard lock(registry.mutex);
    std::vector<Root*> others;
    for (auto it = registry.roots.begin(); it != registry.roots.end();) {
        if (it->first == root) {
            // its warm-up is spent: warmed again, it registers again
            it = registry.roots.erase(it);
        } else if (it->second != registry.epoch) {
            others.push_back(it->first);
            std::erase(registry.pinned, it->first);
            it = registry.roots.erase(it);
        } else {
            ++it;
        }
    }
    for (Root* dropped : others) dropped->drop_warmup();
}

std::size_t WarmSelection::size_for_testing() {
    WarmRegistry& registry = warm_registry();
    std::lock_guard lock(registry.mutex);
    return registry.roots.size();
}

void WarmSelection::reset_for_testing() {
    WarmRegistry& registry = warm_registry();
    std::lock_guard lock(registry.mutex);
    registry.roots.clear();
    registry.pinned.clear();
    registry.epoch = 0;
}

void WarmSelection::pin(Root* root) {
    WarmRegistry& registry = warm_registry();
    std::lock_guard lock(registry.mutex);
    if (!is_pinned(registry, root)) registry.pinned.push_back(root);
}

void WarmSelection::unpin_all() {
    WarmRegistry& registry = warm_registry();
    std::lock_guard lock(registry.mutex);
    registry.pinned.clear();
}

bool WarmSelection::pinned_for_testing(const Root* root) {
    WarmRegistry& registry = warm_registry();
    std::lock_guard lock(registry.mutex);
    return is_pinned(registry, root);
}

void WarmSelection::forget(Root* root) {
    WarmRegistry& registry = warm_registry();
    std::lock_guard lock(registry.mutex);
    std::erase_if(registry.roots, [root](const auto& entry) { return entry.first == root; });
    std::erase(registry.pinned, root);
}

/// the work itself, with everything it reads handed in by the loop. The task
/// that runs it and the build that owns it share it, so it outlives a command
/// destroyed while it runs.
struct RouteBuild::Job {
    RuntimeFactory factory;
    Alliance alliance = Alliance::Blue;
    std::optional<bool> reset;
    // the config and game pack the loop captured as it started the work.
    std::shared_ptr<const BuildInputs> inputs;
    // the loop may turn this on while the job is queued or building
    // (`RouteBuild::ask_for_plans`); the job reads it once, as it reaches the
    // plans, and keeps what it read in `asked`: -1 until then, else 0 or 1.
    std::atomic<bool> plan{false};
    std::atomic<int> asked{-1};
    // the robot's pose the loop read, where the route starts with no start pose
    // of its own.
    std::optional<detail::Pose2d> live_start;
    // a runtime built earlier that this job asks the first plan of; whichever of
    // the job and a discard of it takes it first owns it.
    std::mutex claim;
    std::unique_ptr<TempoAuto> existing;
    bool has_existing = false;
    std::atomic<bool> abandoned{false};
    // written by the run before its task finishes; read once the task is done.
    Warmed result;
    std::mutex seen;
    std::optional<std::thread::id> ran_on;

    std::unique_ptr<TempoAuto> claim_existing() {
        std::lock_guard lock(claim);
        return std::move(existing);
    }

    /// stop asking for plans. A helper between two asks sees it as its 20 ms
    /// pause ends; it is never woken, since waking a helper takes a lock a
    /// starved helper at nice 19 can hold for milliseconds.
    void abandon() { abandoned.store(true); }

    void run() {
        {
            std::lock_guard lock(seen);
            ran_on = std::this_thread::get_id();
        }
        const BuildScope scope(inputs);
        std::unique_ptr<TempoAuto> candidate;
        try {
            if (has_existing) {
                candidate = claim_existing();
                if (!candidate) return;
                // a runtime the loop made for a start is built here; a warmed one already is
                detail::GeometryAccess::runtime_start_pose(*candidate);
            } else {
                candidate = factory();
                if (failing_builds() && failing_builds()(*candidate)) {
                    throw std::runtime_error("the build failed for a test");
                }
                ComposerAccess::preset_runtime_alliance(*candidate, alliance);
                if (live_start && ComposerAccess::awaits_live_start(*candidate)) {
                    ComposerAccess::start_from(*candidate, *live_start);
                }
                // always build the runtime itself: native construction is also
                // what bakes this route's planning keys into the shared per-pack
                // cache.
                detail::GeometryAccess::runtime_start_pose(*candidate);
            }
            // a route whose first leg the core plans from its authored start
            // takes its first plan and its later legs'; the core drives that
            // plan for a robot within the arrival tolerance of the start, reset
            // or not, first of its run or not. One whose first leg plans from
            // the live pose (no start pose) takes the later legs' alone.
            const bool asks = plan.load();
            asked.store(asks ? 1 : 0);
            result.planned = asks && (!ComposerAccess::starts_at_live_pose(*candidate)
                                          ? ask_for_plan(*candidate)
                                          : ask_for_later_legs(*candidate));
        } catch (...) {
            result.failure = std::current_exception();
        }
        result.runtime = std::move(candidate);
    }

    /// ask the core for the first plan, again for up to a second while a
    /// worker negotiates the route's junctions and plans; the loop's next
    /// warm-up asks once more. Returns whether the plan has landed.
    bool ask_for_plan(TempoAuto& target) {
        for (int attempt = 0; attempt < 50; ++attempt) {
            if (abandoned.load()) return false;
            // a worker may still hold the plan the core asked it for: asking
            // again takes it in once it has landed, and a plan stands to be
            // sampled from then on.
            (void)ComposerAccess::warm_step(target);
            if (ComposerAccess::plan_key(target) != 0) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return false;
    }

    /// ask the core for the later legs' plans, again for up to a second while
    /// a worker negotiates the route's junctions; the loop's next warm-up asks
    /// once more. Returns whether they were asked for.
    bool ask_for_later_legs(TempoAuto& target) {
        for (int attempt = 0; attempt < 50; ++attempt) {
            if (abandoned.load()) return false;
            if (ComposerAccess::warm_later_step(target)) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return false;
    }
};

RouteBuild::RouteBuild(std::shared_ptr<Job> job, std::shared_ptr<BackgroundTask> task)
    : job_(std::move(job)), task_(std::move(task)) {}

RouteBuild::~RouteBuild() { discard(); }

std::shared_ptr<BackgroundTask> RouteBuild::start(const std::shared_ptr<Job>& job,
                                                  bool urgent) {
    auto work = [job] { job->run(); };
    return urgent ? submit_urgent(std::move(work)) : submit_background(std::move(work));
}

std::unique_ptr<RouteBuild> RouteBuild::ahead(RuntimeFactory factory, Alliance alliance,
                                              std::optional<bool> reset,
                                              std::optional<detail::Pose2d> live_start) {
    auto job = std::make_shared<Job>();
    job->live_start = live_start;
    job->factory = std::move(factory);
    job->alliance = alliance;
    job->reset = reset;
    job->inputs = capture_build_inputs();
    job->plan = true;
    auto task = start(job, false);
    return std::unique_ptr<RouteBuild>(new RouteBuild(std::move(job), std::move(task)));
}

std::unique_ptr<RouteBuild> RouteBuild::plan(std::unique_ptr<TempoAuto> runtime,
                                             RuntimeFactory factory, Alliance alliance,
                                             std::optional<bool> reset) {
    auto job = std::make_shared<Job>();
    job->factory = std::move(factory);
    job->alliance = alliance;
    job->reset = reset;
    job->inputs = capture_build_inputs();
    job->plan = true;
    job->existing = std::move(runtime);
    job->has_existing = true;
    auto task = start(job, false);
    return std::unique_ptr<RouteBuild>(new RouteBuild(std::move(job), std::move(task)));
}

std::unique_ptr<RouteBuild> RouteBuild::unplanned(RuntimeFactory factory, Alliance alliance,
                                                  std::optional<bool> reset) {
    auto job = std::make_shared<Job>();
    job->factory = std::move(factory);
    job->alliance = alliance;
    job->reset = reset;
    job->inputs = capture_build_inputs();
    auto task = start(job, false);
    g_unplanned_builds.fetch_add(1);
    return std::unique_ptr<RouteBuild>(new RouteBuild(std::move(job), std::move(task)));
}

bool RouteBuild::asks_for_plans() const {
    const int asked = job_->asked.load();
    return asked < 0 ? job_->plan.load() : asked == 1;
}

void RouteBuild::ask_for_plans() {
    if (!job_->abandoned.load()) job_->plan.store(true);
}

std::unique_ptr<RouteBuild> RouteBuild::urgent(RuntimeFactory factory, Alliance alliance,
                                               std::optional<bool> reset,
                                               std::optional<detail::Pose2d> live_start) {
    auto job = std::make_shared<Job>();
    job->live_start = live_start;
    job->factory = std::move(factory);
    job->alliance = alliance;
    job->reset = reset;
    job->inputs = capture_build_inputs();
    auto task = start(job, true);
    g_urgent_builds.fetch_add(1);
    return std::unique_ptr<RouteBuild>(new RouteBuild(std::move(job), std::move(task)));
}

std::unique_ptr<RouteBuild> RouteBuild::urgent(std::unique_ptr<TempoAuto> runtime,
                                               RuntimeFactory factory, Alliance alliance,
                                               std::optional<bool> reset) {
    auto job = std::make_shared<Job>();
    job->factory = std::move(factory);
    job->alliance = alliance;
    job->reset = reset;
    job->inputs = capture_build_inputs();
    job->existing = std::move(runtime);
    job->has_existing = true;
    auto task = start(job, true);
    g_urgent_builds.fetch_add(1);
    return std::unique_ptr<RouteBuild>(new RouteBuild(std::move(job), std::move(task)));
}

bool RouteBuild::landed() const {
    return task_->done() || (rescue_ && rescue_->done());
}

bool RouteBuild::wait_landed_for(std::chrono::nanoseconds limit) const {
    return landed() || task_->wait_done_for(limit) || landed();
}

void RouteBuild::drop(std::shared_ptr<Job> job, std::shared_ptr<BackgroundTask> task) {
    if (!job) return;
    job->abandon();
    task->discard([job] { job->result.runtime.reset(); });
    if (job->has_existing) {
        if (std::unique_ptr<TempoAuto> owned = job->claim_existing()) {
            // the plan request never reached the runtime it was handed, so it is
            // freed here, off the loop.
            auto shared = std::make_shared<std::unique_ptr<TempoAuto>>(std::move(owned));
            submit_background([shared] { shared->reset(); });
        }
    }
}

RouteBuild::Warmed RouteBuild::take() {
    discarded_ = true;
    if (task_->done()) {
        drop(std::move(rescue_job_), std::move(rescue_));
        return std::move(job_->result);
    }
    drop(job_, task_);
    return std::move(rescue_job_->result);
}

void RouteBuild::hurry() {
    job_->abandon();
    // a runtime the loop made is built once, by its own job
    if (task_->promote() || rescue_ || job_->has_existing || !task_->running_below()) return;
    rescue_job_ = std::make_shared<Job>();
    rescue_job_->factory = job_->factory;
    rescue_job_->alliance = job_->alliance;
    rescue_job_->reset = job_->reset;
    rescue_job_->inputs = job_->inputs;
    rescue_job_->live_start = job_->live_start;
    rescue_ = start(rescue_job_, true);
}

RouteBuild::Warmed RouteBuild::join() {
    job_->abandon();
    drop(std::move(rescue_job_), std::move(rescue_));
    return settle();
}

RouteBuild::Warmed RouteBuild::settle() {
    if (rescue_) return join();
    discarded_ = true;
    task_->join();
    if (!task_->done()) {
        Warmed failed;
        failed.failure = std::make_exception_ptr(std::logic_error("the build was discarded"));
        return failed;
    }
    return std::move(job_->result);
}

void RouteBuild::discard() {
    if (discarded_) return;
    discarded_ = true;
    drop(job_, task_);
    drop(std::move(rescue_job_), std::move(rescue_));
}

std::optional<std::thread::id> RouteBuild::ran_on_for_testing() const {
    std::lock_guard lock(job_->seen);
    return job_->ran_on;
}

std::function<std::optional<std::thread::id>()> RouteBuild::ran_on_probe_for_testing() const {
    return [job = job_] {
        std::lock_guard lock(job->seen);
        return job->ran_on;
    };
}

RouteCommandCore::RouteCommandCore(RuntimeFactory factory, RouteIo io, CommandOps ops,
                                   HookPolicy hooks)
    : factory_(std::move(factory)), io_(std::move(io)), ops_(std::move(ops)),
      hooks_(std::move(hooks)) {
    if (io_.output) {
        io_.output = [output = std::move(io_.output), history = io_.last_output]
                (const detail::RobotSpeeds& command) {
            output(command);
            *history = command;
        };
    }
}

void RouteCommandCore::stop_output() {
    braking_ = false;
    if (io_.output) io_.output(detail::RobotSpeeds{});
}

std::array<double, 3> RouteCommandCore::hold_at_rest(const std::optional<std::array<double, 5>>& flow) {
    if (!io_.output) return {0.0, 0.0, 0.0};
    if (!braking_) {
        brake_history_.fill(std::numeric_limits<double>::quiet_NaN());
        braking_ = true;
    }
    auto measured = *io_.last_output;
    if (!measured && io_.measured) {
        measured = calling("measured speeds callback", [this] { return io_.measured(); });
    }
    if (measured && (!std::isfinite(measured->vx_mps) || !std::isfinite(measured->vy_mps)
            || !std::isfinite(measured->omega_rad_ps))) measured.reset();
    const double heading = calling("pose callback", [this] { return io_.pose(); }).heading_rad;
    if (!measured && flow && std::isfinite(heading) && std::isfinite((*flow)[0])
            && std::isfinite((*flow)[1]) && std::isfinite((*flow)[2])) {
        // the route before left the chassis moving: robot-relative here
        const double c = std::cos(heading);
        const double s = std::sin(heading);
        measured = detail::RobotSpeeds{(*flow)[0] * c + (*flow)[1] * s,
                                       -(*flow)[0] * s + (*flow)[1] * c, (*flow)[2]};
    }
    const auto motion = measured.value_or(detail::RobotSpeeds{});
    const auto& config = Tempo::config();
    const auto constraints = hold_constraints_ ? hold_constraints_() : config.constraints;
    double alpha = angular_defaults::acceleration_radps2(config);
    if (constraints.max_angular_acceleration_rad_s2 > 0.0) {
        // the leg's limit and the stated cap, each within the drivetrain's
        // ceiling; the cap routes run under already is
        const double leg = std::min(constraints.max_angular_acceleration_rad_s2,
            detail::resolved_config(config)->angular_ceilings[1]);
        const double stated = config.max_angular_acceleration_rad_s2;
        alpha = stated > 0.0 && std::isfinite(stated) ? std::min(alpha, leg) : leg;
    }
    const double track_width = hold_track_width_ ? hold_track_width_()
        : (config.is_differential() ? config.track_width_m : 0.0);
    const bool mecanum = track_width == 0.0 && config.drivetrain_type == DrivetrainType::Mecanum;
    if (track_width > 0.0) alpha = 0.0;
    // a leg's limit lowers the drivetrain's Speed::Full and never raises it, as
    // the core plans it; a drive that gives no Full lowers nothing
    double acceleration = constraints.max_acceleration_mps2;
    try {
        acceleration = std::min(acceleration, speed_of(Speed::Full, config).max_acceleration_mps2);
    } catch (const std::exception&) {
    }
    const double limits[] = {
        acceleration, alpha,
        mecanum ? (config.mecanum ? config.mecanum->strafe_efficiency : 0.8) : 0.0,
        mecanum ? angular_defaults::drive_radius_m(config) : 0.0,
        track_width};
    const double seed[] = {motion.vx_mps, motion.vy_mps, motion.omega_rad_ps};
    double out[3]{};
    const double now_heading =
        calling("pose callback", [this] { return io_.pose(); }).heading_rad;
    if (native::symbols().brake_output_v1(io_.clock(), now_heading,
            seed, limits, brake_history_.data(), out) < 0) {
        throw std::runtime_error(native::symbols().last_error());
    }
    calling("drive output callback", [&] { io_.output({out[0], out[1], out[2]}); });
    if (!std::isfinite(heading)) return {0.0, 0.0, 0.0};
    const double c = std::cos(heading);
    const double s = std::sin(heading);
    return {out[0] * c - out[1] * s, out[0] * s + out[1] * c, out[2]};
}

RouteCommandCore::~RouteCommandCore() {
    // out of the registry before anything a drop reads is gone.
    WarmSelection::forget(this);
    // a build in flight owns everything it reads, so it is dropped, never waited for.
    if (build_) build_->discard();
    release(std::move(warmed_));
    release(std::move(auto_));
    for (Retired& retired : retired_) release(std::move(retired.route));
}

void RouteCommandCore::join_run(std::shared_ptr<AutoRun> run, bool static_exit_heading,
                                std::optional<double> exit_translation_tolerance_m,
                                std::optional<double> exit_rotation_tolerance_rad) {
    shared_run_ = std::move(run);
    static_exit_heading_ = static_exit_heading;
    exit_translation_tolerance_m_ = exit_translation_tolerance_m;
    exit_rotation_tolerance_rad_ = exit_rotation_tolerance_rad;
}

Alliance RouteCommandCore::live_alliance() const {
    const Alliance live = live_runtime_alliance_supplier()();
    if (live == Alliance::Neutral && alliance_fallback_) {
        if (const std::optional<Alliance> fallback = alliance_fallback_()) return *fallback;
    }
    return live;
}

void RouteCommandCore::warmup() {
    // a live run holds its own runtime; one built now would wait behind it. A
    // route that reads its targets as it starts is built then.
    if (running_ || reads_targets_at_start_) return;
    // where the loop waits for builds, the warm-up completes on the loop that
    // asks for it: a build in flight is waited for, and one queued runs here.
    const bool waits = waits_for_builds();
    if (build_) {
        if (build_->landed()) {
            land(build_->take());
        } else if (waits) {
            land(build_->settle());
        } else {
            // a build ahead of the run with no plans, a registered auto's,
            // asks for them now, so they land with the runtime rather than a
            // loop after it.
            build_->ask_for_plans();
            return;
        }
    }
    if (!warmed_ && !warm_failure_.empty() && !warm_retry_due()) return;
    // answers on their way into the active config have not held yet
    if (warmed_ && Tempo::is_ready() && !live_rebuild_in_flight()) {
        const detail::RobotConfig& active = Tempo::config();
        const Compared compared = compare_warmed(*warmed_, false);
        if (compared == Compared::Different) {
            const uint64_t polls = live_poll_count();
            if (!pending_planning_ || !same_planning(*pending_planning_, active)) {
                pending_planning_ = active;
                pending_planning_since_ = polls;
            } else if (polls - pending_planning_since_ >= 2) {
                // a limit, tolerance or gap changed while disabled and has held:
                // plan again with it.
                ::tempo::detail::console_err("[Tempo] limits changed while disabled; preparing the auto again");
                pending_planning_.reset();
                warm_planned_ = false;
                warmed_for_start_ = false;
                release(std::move(warmed_));
            }
        } else if (compared == Compared::Same) {
            pending_planning_.reset();
        }
    }
    if (warmed_) {
        if (warmed_->warm_consistent()) {
            // a first plan that found no route never counts as planned, so
            // it is read as each attempt that leaves the runtime unplanned lands
            if (!planning_ahead_of_start_ && std::exchange(no_route_check_due_, false)) {
                report_no_route();
            }
            // a runtime whose junctions a worker is still negotiating takes its
            // plans on a later warmup; a warmed one needs nothing
            if (!warm_planned_ && warm_retry_due()) {
                build_live_start_ = warmed_live_start_;
                build_ = RouteBuild::plan(std::move(warmed_), factory_, live_alliance(),
                                          reset_override_);
                if (waits) land(build_->settle());
                return;
            }
            // a route that may start its run and keeps the robot's own pose has
            // its first leg planned from where the robot rests too, whether or
            // not its authored start has a route: on every loop this command
            // holds the runtime, which a helper asking again for the authored
            // plan holds meanwhile. Where the loop waits for its plans the core
            // plans nothing from the pose, and a runtime with no first plan
            // would plan in place.
            if ((warm_planned_ || !waits) && !planning_ahead_of_start_ && !reset_override_ &&
                !starts_at_live_pose_ && !warmed_->reset_odometry() && io_.pose &&
                ComposerAccess::pose_due(*warmed_)) {
                (void)ComposerAccess::warm_from_step(*warmed_, io_.pose(), io_.clock());
            }
            if (warm_planned_) {
                // a later leg that starts from where the leg before it ends is
                // asked for once that leg's plan lands, which reading the
                // progress takes in
                uint32_t counts[2] = {0, 0};
                const bool landed = ComposerAccess::warm_progress(*warmed_, counts) &&
                                    counts[0] == counts[1];
                // the later legs' plans are read once, as the last one lands;
                // a run asking ahead of this route's start leaves the read to
                // the next warm-up of a robot that is disabled again
                if (landed && !warm_landed_) {
                    if (planning_ahead_of_start_) {
                        no_route_check_due_ = true;
                    } else {
                        report_no_route();
                    }
                }
                warm_landed_ = landed;
            }
            return;
        }
        // a rebuild costs seconds on a roboRIO. Repeated prints with the same
        // alliances mean the consistency check is flapping, which shows up as
        // re-warm churn while disabled.
        ::tempo::detail::console_err("[Tempo] warm runtime discarded: resolved alliance changed");
        warm_planned_ = false;
        warmed_for_start_ = false;
        release(std::move(warmed_));
    }
    // the reset setting and the alliance are read here, on the loop: a Setlist
    // step sets the one as its drive starts, and the other's source may read
    // state only the loop writes.
    build_live_start_ = live_start();
    build_ = RouteBuild::ahead(factory_, live_alliance(), reset_override_, build_live_start_);
    if (waits) land(build_->settle());
}

void RouteCommandCore::report_no_route() {
    if (!warmed_) return;
    const std::string& auto_name =
        shared_run_ && !shared_run_->auto_name().empty() ? shared_run_->auto_name() : name_;
    for (const std::string& line : ComposerAccess::no_route_lines(*warmed_, auto_name)) {
        ::tempo::detail::console_err(line);
    }
}

void RouteCommandCore::warmup_selected() {
    if (running_) return;
    check_loop_priority_once();
    WarmSelection::warming(this);
    poll_live_config(io_.clock());
    warmup();
    const WarmCounts progress = warm_progress();
    RouteLog::pre_plan(name_, progress.plans_landed, progress.plans_asked, progress.ready);
}

std::optional<std::string> RouteCommandCore::plan_source() const {
    if (auto_) {
        if (const char* decided = first_plan_label(auto_->first_plan_source())) {
            plan_source_ = decided;
        }
    }
    return plan_source_;
}

WarmCounts RouteCommandCore::warm_progress() const {
    // nothing is planned ahead of a route that reads its targets as it starts
    if (reads_targets_at_start_ && !running_) return {0, 0, true};
    if (running_ || build_ || !warmed_) return {};
    uint32_t counts[2] = {0, 0};
    if (!ComposerAccess::warm_progress(*warmed_, counts)) return {};
    return {static_cast<int>(counts[0]), static_cast<int>(counts[1]),
            warm_planned_ && counts[0] == counts[1]};
}

int RouteCommandCore::live_plans_asked() const {
    return warmed_ ? ComposerAccess::live_plans_asked(*warmed_) : 0;
}

int RouteCommandCore::live_poses_reported() const {
    return warmed_ ? ComposerAccess::live_poses_reported(*warmed_) : 0;
}

bool RouteCommandCore::holds_warmed() const { return warmed_ != nullptr; }

void RouteCommandCore::drop_warmup() {
    if (running_) return;
    discard_upcoming();
}

bool RouteCommandCore::land(RouteBuild::Warmed result, std::exception_ptr* failure,
                            std::unique_ptr<TempoAuto>* failed_runtime) {
    const bool for_start = build_for_start_;
    // a runtime built with no plans asks for them on the next warm-up, without
    // the pause between attempts that did ask.
    const bool unplanned = build_ && !build_->asks_for_plans();
    build_.reset();
    warm_landed_ = false;
    build_for_start_ = false;
    warm_attempt_ended_ = std::chrono::steady_clock::now();
    if (unplanned) warm_attempt_ended_ -= std::chrono::seconds(1);
    if (result.failure) {
        if (failed_runtime != nullptr) {
            *failed_runtime = std::move(result.runtime);
        } else {
            release(std::move(result.runtime));
        }
        warm_planned_ = false;
        // the run that needs a runtime builds one itself and reports the cause
        // there; the warm-up only says what it could not do.
        std::string text = "the build failed";
        try {
            std::rethrow_exception(result.failure);
        } catch (const std::exception& error) {
            text = error.what();
        } catch (...) {
        }
        if (text != warm_failure_) {
            warm_failure_ = text;
            ::tempo::detail::console_err("[Tempo] warm-up of a route failed: " + text);
        }
        if (failure != nullptr) *failure = result.failure;
        return false;
    }
    warm_failure_.clear();
    if (result.runtime) {
        release(std::move(warmed_));
        warmed_ = std::move(result.runtime);
        warmed_live_start_ = build_live_start_;
        warm_planned_ = result.planned;
        warmed_for_start_ = for_start;
        no_route_check_due_ = !result.planned;
        g_warm_runtimes_landed.fetch_add(1);
    }
    return true;
}

bool RouteCommandCore::warm_retry_due() const {
    return std::chrono::steady_clock::now() - warm_attempt_ended_ >= std::chrono::seconds(1);
}

bool RouteCommandCore::ready_to_start() {
    if (start_failure_ && !running_) return false;
    while (build_) {
        RouteBuild::Warmed result;
        if (build_->landed()) {
            result = build_->take();
        } else if (waits_for_builds()) {
            result = build_->join();
        } else {
            build_->hurry();
            return false;
        }
        std::exception_ptr failure;
        std::unique_ptr<TempoAuto> failed;
        if (land(std::move(result), &failure, &failed)) break;
        // the start builds its runtime once more, and a second miss is the
        // start's own: a running command fails its drive, and a Setlist join
        // asking before the route starts keeps the failure for the route's own
        // start, which fails the drive.
        if (!start_missed(failure, std::move(failed))) break;
        build_again_for_start();
    }
    // a runtime built for this start is checked as any other: a Setlist join
    // can build it before a connecting drive, during which the alliance or the
    // config can change.
    if (!start_failure_ && warmed_) {
        // nothing is compared here: a runtime not yet compared with the active
        // config starts as built, and one found different is built again
        const bool replan = compare_warmed(*warmed_, true) == Compared::Different;
        if (replan) {
            // a limit, tolerance, gap or the game pack changed after the
            // warm-up and before the start, too late for the warm-up's
            // debounce: the run starts on the new values.
            ::tempo::detail::console_err(
                "[Tempo] limits changed since the auto was prepared; preparing it again");
            pending_planning_.reset();
        }
        if (replan || !warmed_->warm_consistent()) {
            warm_planned_ = false;
            if (warmed_for_start_) {
                warmed_for_start_ = false;
                if (start_missed(std::make_exception_ptr(std::runtime_error(
                                     "the runtime built for the start no longer matched the"
                                     " route, its game pack or its alliance")),
                                 std::move(warmed_)) &&
                    (!waits_for_builds() || reads_targets_at_start_)) {
                    // a replay start builds what it needs as it starts
                    build_again_for_start();
                }
            } else {
                release(std::move(warmed_));
                // a route that reads its targets as it starts reads them again
                if (reads_targets_at_start_) live_prepared_ = false;
            }
        }
    }
    if (start_failure_) {
        if (!running_) return false;
        fail_build(start_failure_, std::move(failed_build_));
        return false;
    }
    if (build_) return false;
    // a route that reads a supplied target as it starts has its runtime
    // readied by the start itself (`prepare_live_start`), from what it reads
    // on the loop.
    if (!warmed_ && !waits_for_builds() && (!reads_targets_at_start_ || live_prepared_)) {
        // the loop never builds a route: the urgent helper does, and the start
        // goes ahead on the first loop after it lands.
        build_for_start();
        return false;
    }
    return true;
}

bool RouteCommandCore::start_missed(std::exception_ptr failure,
                                    std::unique_ptr<TempoAuto> runtime) {
    if (++start_misses_ < 2) {
        release(std::move(runtime));
        return true;
    }
    start_failure_ = std::move(failure);
    failed_callback_ = nullptr;
    release(std::move(failed_build_));
    failed_build_ = std::move(runtime);
    return false;
}

void RouteCommandCore::build_again_for_start() {
    if (reads_targets_at_start_) {
        // its runtime is built from the targets it reads on the loop, never
        // from the factory with them unread: the next `can_start` reads them
        live_prepared_ = false;
        return;
    }
    build_for_start();
}

void RouteCommandCore::build_for_start() {
    build_live_start_ = calling("pose callback", [this] { return live_start(); });
    const Alliance alliance = calling("alliance callback", [this] { return live_alliance(); });
    build_ = RouteBuild::urgent(factory_, alliance, reset_override_, build_live_start_);
    build_for_start_ = true;
}

bool RouteCommandCore::waits_for_builds() const {
    return waits_for_builds_override_ ? *waits_for_builds_override_ : loop_waits_for_builds();
}

RouteCommandCore::Compared RouteCommandCore::compare_warmed(TempoAuto& warmed, bool starting) {
    // where the loop waits for builds, it compares for itself
    if (waits_for_builds()) return adoptable(warmed) ? Compared::Same : Compared::Different;
    const bool ready = Tempo::is_ready();
    if (!ComposerAccess::built_on_pack(warmed, ready ? detail::active_pack_owner() : nullptr)) {
        return Compared::Different;
    }
    const detail::RobotConfig* built_under = ComposerAccess::built_config(warmed);
    if (!ready) return built_under == nullptr ? Compared::Same : Compared::Different;
    if (!adopts_planning(built_under ? built_under->background_planning : std::nullopt,
                         Tempo::config().background_planning)) {
        return Compared::Different;
    }
    const std::uint64_t generation = config_generation();
    if (ComposerAccess::built_config_generation(warmed) == generation) return Compared::Same;
    const auto answered = [&](bool same) {
        if (same) ComposerAccess::restamp_config_generation(warmed, generation);
        return same ? Compared::Same : Compared::Different;
    };
    if (starts_at_live_pose_ || reads_targets_at_start_) {
        // no serialized route to compare: the numbers it was built from are
        return answered(built_under != nullptr && same_route_inputs(*built_under, Tempo::config()));
    }
    ComposerAccess::BuiltAs built = ComposerAccess::built_as(warmed);
    if (comparison_ && comparison_->route == built.route && comparison_->config == built.config
        && comparison_->generation == generation) {
        const int verdict = comparison_->verdict->load(std::memory_order_acquire);
        return verdict < 0 ? Compared::NotYet : answered(verdict == 1);
    }
    if (starting) return Compared::NotYet;
    auto verdict = std::make_shared<std::atomic<int>>(-1);
    comparison_ = WarmComparison{built.route, built.config, generation, verdict};
    submit_urgent([factory = factory_, built = std::move(built), verdict,
                   inputs = capture_build_inputs()] {
        const BuildScope scope(inputs);
        bool same = false;
        try {
            const std::unique_ptr<TempoAuto> fresh = factory();
            same = ComposerAccess::awaits_live_start(*fresh)
                    || ComposerAccess::reads_targets_at_start(*fresh)
                ? built.robot != nullptr && same_route_inputs(*built.robot, Tempo::config())
                : ComposerAccess::builds_as(*fresh, built);
        } catch (...) {
            // what a build would refuse: the runtime is built again, and that
            // build reports it
        }
        verdict->store(same ? 1 : 0, std::memory_order_release);
    });
    return Compared::NotYet;
}

bool RouteCommandCore::adoptable(TempoAuto& warmed) try {
    const bool ready = Tempo::is_ready();
    if (!ComposerAccess::built_on_pack(warmed, ready ? detail::active_pack_owner() : nullptr)) {
        return false;
    }
    if (!ready) return ComposerAccess::built_config(warmed) == nullptr;
    const detail::RobotConfig* built_under = ComposerAccess::built_config(warmed);
    if (!adopts_planning(built_under ? built_under->background_planning : std::nullopt,
                         Tempo::config().background_planning)) {
        return false;
    }
    const std::uint64_t generation = config_generation();
    if (ComposerAccess::built_config_generation(warmed) == generation) return true;
    std::unique_ptr<TempoAuto> fresh = factory_();
    bool same;
    if (ComposerAccess::awaits_live_start(*fresh) || ComposerAccess::reads_targets_at_start(*fresh)) {
        // a route with no start pose is serialized only as a run names the
        // robot's pose, and one that reads its targets as it starts from what
        // it read; the start compares the pose itself, and the route's inputs
        // here.
        const detail::RobotConfig* built = ComposerAccess::built_config(warmed);
        same = built != nullptr && same_route_inputs(*built, Tempo::config());
    } else {
        same = ComposerAccess::builds_as(*fresh, warmed);
    }
    // the same route under a config rebuilt from live suppliers: later checks
    // take the generation alone instead of building and serializing again.
    if (same) ComposerAccess::restamp_config_generation(warmed, generation);
    return same;
} catch (...) {
    // what a build now would refuse: the runtime is built again, and that build
    // fails the drive
    return false;
}

void RouteCommandCore::prebuild() {
    if (running_ || build_ || warmed_ || waits_for_builds() || starts_at_live_pose_ ||
        reads_targets_at_start_ || !Tempo::is_ready()) {
        return;
    }
    build_ = RouteBuild::unplanned(factory_, live_alliance(), reset_override_);
}

void RouteCommandCore::settle_warmup() {
    if (build_) land(build_->settle());
}

void RouteCommandCore::discard_upcoming() {
    braking_ = false;
    build_for_start_ = false;
    warmed_for_start_ = false;
    if (build_) {
        // queued work never runs; running work frees what it built on its own thread.
        std::unique_ptr<RouteBuild> dropped = std::move(build_);
        dropped->discard();
    }
    release(std::move(warmed_));
}

bool RouteCommandCore::plans_due_ahead() const {
    if (initialized_ || reads_targets_at_start_ || waits_for_builds()) return false;
    return build_ != nullptr || warmed_ == nullptr || !warm_planned_ || !warm_landed_;
}

bool RouteCommandCore::plan_ahead_of_start() {
    if (!plans_due_ahead()) return false;
    // the robot is driving the routes before this one: where it stands now is
    // not where this route starts
    planning_ahead_of_start_ = true;
    warmup();
    planning_ahead_of_start_ = false;
    return plans_due_ahead();
}

void RouteCommandCore::take_warmup(RouteCommandCore& other) {
    if (running_ || other.running_ || holds_warmup() || !other.holds_warmup()) return;
    warmed_ = std::move(other.warmed_);
    build_ = std::move(other.build_);
    warmed_live_start_ = std::exchange(other.warmed_live_start_, std::nullopt);
    build_live_start_ = std::exchange(other.build_live_start_, std::nullopt);
    warm_planned_ = std::exchange(other.warm_planned_, false);
    warm_landed_ = std::exchange(other.warm_landed_, false);
    warm_attempt_ended_ = other.warm_attempt_ended_;
    warmed_for_start_ = std::exchange(other.warmed_for_start_, false);
    build_for_start_ = std::exchange(other.build_for_start_, false);
}

void RouteCommandCore::hurry_build() {
    if (build_ && !build_->landed()) build_->hurry();
}

std::optional<detail::Pose2d> RouteCommandCore::upcoming_start() {
    start_callback_ = nullptr;
    try {
        if (!ready_to_start()) return std::nullopt;
        if (!warmed_) {
            // the replay planning mode, where a loop waits for what it needs: the
            // runtime is built here.
            warmed_ = factory_();
            warm_planned_ = false;
            if (ComposerAccess::awaits_live_start(*warmed_)) {
                warmed_live_start_ = calling("pose callback", [this] { return io_.pose(); });
                ComposerAccess::start_from(*warmed_, *warmed_live_start_);
            }
        }
        // a route that reads its targets as it starts is built then; its start is
        // known before that
        return detail::GeometryAccess::runtime_start_pose(*warmed_);
    } catch (...) {
        // kept for the route's own start, which fails the drive
        start_failure_ = std::current_exception();
        failed_callback_ = std::exchange(start_callback_, nullptr);
        release(std::move(failed_build_));
        failed_build_ = std::move(warmed_);
        warm_planned_ = false;
        warmed_for_start_ = false;
        return std::nullopt;
    }
}

bool RouteCommandCore::upcoming_flipped() const {
    return warmed_ && warmed_->is_flipped();
}

std::optional<detail::Pose2d> RouteCommandCore::reference_now() const {
    if (!auto_ || route_done_) return std::nullopt;
    return detail::GeometryAccess::expected_pose(*auto_, io_.clock() - start_time_s_);
}

bool RouteCommandCore::runs_directly() const {
    return hooks_.scheduler.runs_directly && hooks_.scheduler.runs_directly();
}

void RouteCommandCore::initialize() {
    check_loop_priority_once();
    // the plans other autos make ahead stop as this one starts
    WarmSelection::starting(this);
    // a run that was never ended still owns a core runtime; it is released
    // here rather than leaked behind the new one.
    if (initialized_ && !route_done_) end(true);
    initialized_ = true;
    first_output_ = true;
    running_ = true;
    plan_source_.reset();
    // a step of an auto that has ended stays ended, as when a command group
    // cancelled from inside one of its members starts a member again.
    if (shared_run_ && shared_run_->closed()) {
        route_done_ = true;
        return;
    }
    route_done_ = false;
    failed_at_start_ = false;
    run_faulted_ = false;
    // misses a Setlist join counted before this start stand only through the
    // failure they left
    if (!start_failure_) start_misses_ = 0;
    join_holding_ = false;
    live_prepared_ = false;
    // a build in flight never holds the loop: the run starts on the first
    // execute after it lands, and until then this command holds the chassis at
    // rest.
    pending_since_ = std::chrono::steady_clock::now();
    held_said_ = false;
    start_pending_ = !start_now() && !route_done_;
    // a command scheduled while the robot moves rests from its first loop
    if (start_pending_) hold_or_fail(false);
}

bool RouteCommandCore::start_now() {
    start_callback_ = nullptr;
    try {
        if (!can_start()) return false;
        start_pending_ = false;
        start_run();
    } catch (...) {
        fail_at_start(std::current_exception());
    }
    return true;
}

void RouteCommandCore::hold_or_fail(bool say_long_hold) {
    try {
        if (say_long_hold) {
            hold_for_start();
        } else {
            hold_at_rest();
        }
    } catch (...) {
        if (start_callback_ == nullptr) start_callback_ = "hold at rest";
        fail_at_start(std::current_exception());
    }
}

void RouteCommandCore::fail_at_start(const std::exception_ptr& failure) {
    // a start that cannot run fails its drive, and nothing reaches the robot loop
    start_pending_ = false;
    try {
        fail_build(failure, auto_ ? std::move(auto_) : std::move(warmed_));
    } catch (const std::exception& ending) {
        route_done_ = true;
        ::tempo::detail::console_fatal(
            std::string("[Tempo] ending the failed route start also failed (") + ending.what()
            + ")");
    } catch (...) {
        route_done_ = true;
        ::tempo::detail::console_fatal(
            "[Tempo] ending the failed route start also failed (unknown failure)");
    }
}

bool RouteCommandCore::can_start() {
    if (!ready_to_start()) return false;
    if ((!starts_at_live_pose_ && !reads_targets_at_start_) || live_prepared_) return true;
    live_prepared_ = true;
    if (const std::optional<TargetFailure> failure = prepare_live_start()) {
        fail_run(*failure);
        return false;
    }
    return ready_to_start();
}

std::optional<TargetFailure> RouteCommandCore::prepare_live_start() {
    const std::optional<detail::Pose2d> live =
        calling("pose callback", [this] { return live_start(); });
    if (warmed_ && !reads_targets_at_start_ && live && warmed_live_start_ && Tempo::is_ready()) {
        const detail::RobotConfig& config = Tempo::config();
        if (!needs_connector(*live, *warmed_live_start_, true, config.is_differential(),
                             config.default_translation_tolerance_m,
                             config.default_rotation_tolerance_rad)) {
            return std::nullopt;
        }
    }
    if (warmed_) {
        // the robot moved after the warm-up read its pose: the route starts where it is now
        release(std::move(warmed_));
        warm_planned_ = false;
        warmed_for_start_ = false;
    }
    std::unique_ptr<TempoAuto> fresh = factory_();
    ComposerAccess::preset_runtime_alliance(
        *fresh, calling("alliance callback", [this] { return live_alliance(); }));
    if (ComposerAccess::awaits_live_start(*fresh)) {
        ComposerAccess::start_from(
            *fresh, live ? *live : calling("pose callback", [this] { return io_.pose(); }));
    }
    if (ComposerAccess::reads_targets_at_start(*fresh)) {
        if (std::optional<TargetFailure> failure = ComposerAccess::read_targets(*fresh)) {
            failed_start_ = std::move(fresh);
            return failure;
        }
    }
    build_live_start_ = live;
    const Alliance alliance = calling("alliance callback", [this] { return live_alliance(); });
    build_ = RouteBuild::urgent(std::move(fresh), factory_, alliance, reset_override_);
    build_for_start_ = true;
    return std::nullopt;
}

void RouteCommandCore::begin_execution() {
    AutoRun* run = shared_run_.get();
    if (run == nullptr) {
        own_run_ = std::make_shared<AutoRun>(ops_);
        run = own_run_.get();
    } else {
        own_run_.reset();
    }
    execution_ = std::make_unique<RouteExecution>(ops_, *run, shared_run_ != nullptr,
                                                  start_time_s_, hooks_);
    if (leg_failure_) execution_->on_leg_failure(leg_failure_);
    if (step_sink_) execution_->step_hooks(step_owned_, step_sink_);
}

void RouteCommandCore::fail_build(const std::exception_ptr& failure,
                                  std::unique_ptr<TempoAuto> runtime) {
    std::string error = "unknown failure";
    try {
        std::rethrow_exception(failure);
    } catch (const std::exception& thrown) {
        error = thrown.what();
    } catch (...) {
    }
    const char* callback = std::exchange(start_callback_, nullptr);
    if (callback == nullptr) callback = std::exchange(failed_callback_, nullptr);
    TargetFailure failed;
    failed.line = callback != nullptr
        ? "[Tempo] the route's start failed: the " + std::string(callback) + " threw (" + error
            + "); the drive fails"
        : "[Tempo] the route's runtime could not be built (" + error + "); the drive fails";
    if (runtime && !runtime->segments_view().empty()) {
        failed.recovery = runtime->segments_view().front().fail_case_fallback;
    }
    failed_start_ = std::move(runtime);
    fail_run(failed);
}

void RouteCommandCore::flow_into(std::function<std::shared_ptr<const FlowNext>()> request) {
    factory_ = [build = std::move(factory_), request = std::move(request)] {
        std::unique_ptr<TempoAuto> runtime = build();
        ComposerAccess::set_flow_request(*runtime, request);
        return runtime;
    };
}

std::optional<std::array<double, 8>> RouteCommandCore::planned_exit() const {
    if (!auto_ || route_done_) return std::nullopt;
    return ComposerAccess::planned_exit(*auto_);
}

bool RouteCommandCore::expect_entry(const std::array<double, 8>& exit) {
    if (running_ || starts_at_live_pose_ || reads_targets_at_start_) return false;
    if (!upcoming_start() || !warmed_) return false;
    const std::array<double, 6> state{exit[0], exit[1], exit[2], exit[3], exit[4], exit[5]};
    const bool asked = ComposerAccess::expect_entry(*warmed_, state);
    if (asked) expected_entry_ = state;
    return asked;
}

std::array<double, 3> RouteCommandCore::hold_for_join(const std::optional<std::array<double, 5>>& flow) {
    if (!join_holding_) {
        join_holding_ = true;
        pending_since_ = std::chrono::steady_clock::now();
        held_said_ = false;
    }
    const auto braked = hold_at_rest(flow);
    say_if_held_long();
    return braked;
}

void RouteCommandCore::hold_for_start() {
    hold_at_rest();
    say_if_held_long();
}

void RouteCommandCore::say_if_held_long() {
    if (!held_said_ && std::chrono::steady_clock::now() - pending_since_ >= std::chrono::seconds(1)) {
        held_said_ = true;
        ::tempo::detail::console_err(
            "[Tempo] the route's start has waited 1 s for its runtime to be built; the"
            " robot holds at rest until it lands");
    }
}

void RouteCommandCore::fail_run(const TargetFailure& failure) {
    failed_at_start_ = true;
    auto_ = std::move(failed_start_);
    start_time_s_ = io_.clock();
    begin_execution();
    ::tempo::detail::console_fatal(failure.line);
    execution_->fail_start(failure.recovery);
    finish_route();
}

void RouteCommandCore::start_run() {
    // adopt a runtime built ahead of the start: its clock is anchored at t = 0
    // and the time base restarts right here, so a warmed runtime is
    // indistinguishable from a cold one, minus the first plan stalling the
    // first enabled tick. With none, in the replay planning mode, the runtime
    // is built here.
    failed_at_start_ = false;
    auto_ = warmed_ ? std::move(warmed_) : factory_();
    warmed_for_start_ = false;
    if (ComposerAccess::awaits_live_start(*auto_)) {
        ComposerAccess::start_from(*auto_, calling("pose callback", [this] { return io_.pose(); }));
    }
    flow_left_.reset();
    if (const auto entry = std::exchange(flow_entry_, std::nullopt)) {
        ComposerAccess::flow_in(*auto_, (*entry)[0], (*entry)[1], (*entry)[2]);
    }
    if (ComposerAccess::reads_targets_at_start(*auto_)) {
        // a runtime built again after its start's build failed reads here
        if (std::optional<TargetFailure> failure = ComposerAccess::read_targets(*auto_)) {
            failed_start_ = std::move(auto_);
            fail_run(*failure);
            return;
        }
    }
    // the run starts on the gains its route was built with, and takes the
    // configured ones from here whenever they change.
    applied_gains_ = ComposerAccess::applied_gains(*auto_);
    poll_live_config_now();
    apply_live_gains();
    start_time_s_ = io_.clock();
    begin_execution();
    const std::string auto_name =
        shared_run_ && !shared_run_->auto_name().empty() ? shared_run_->auto_name() : name_;
    log_ = RouteLog::begin(*auto_, auto_name, step_);
    if (log_ && log_->has_commands()) {
        execution_->on_command_started([this](CommandHandle command) {
            if (log_ && auto_) {
                log_->command(ops_.name ? ops_.name(command) : std::string(),
                              auto_->current_segment());
            }
        });
    }
    // seed odometry to the runtime-frame start (mirrored on the opposite
    // alliance), where the robot physically sits.
    const detail::Pose2d start = detail::GeometryAccess::runtime_start_pose(*auto_);
    const bool reset = reset_override_.value_or(auto_->reset_odometry())
        && !ComposerAccess::starts_at_live_pose(*auto_);
    if (reset && io_.reset_pose) {
        // a getter that reads a once-per-loop snapshot shows the reset a loop
        // or more later; the route rests until its pose leaves this reading or
        // reaches the start.
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const detail::Pose2d before = io_.pose
            ? calling("pose callback", [this] { return io_.pose(); })
            : detail::Pose2d{nan, nan, nan};
        calling("pose reset callback", [&] { io_.reset_pose(start); });
        ComposerAccess::await_start_reset(*auto_, before);
    }
}

void RouteCommandCore::execute() {
    // a run that ends under this call keeps its runtime and hook state in
    // `retired_` until the outermost call returns.
    struct Unwind {
        RouteCommandCore& core;
        ~Unwind() {
            if (--core.ticking_ == 0) {
                for (Retired& retired : core.retired_) release(std::move(retired.route));
                core.retired_.clear();
            }
        }
    };
    ++ticking_;
    Unwind unwind{*this};
    try {
        if (start_pending_ && !route_done_) {
            if (!start_now()) {
                if (!route_done_) {
                    hold_or_fail(true);
                    return;
                }
                // a supplier failed as the run started: the run has ended
                start_pending_ = false;
            }
        }
        if (!route_done_ && auto_ && !auto_closed()) {
            const auto loop_start = log_ && log_->times_loops()
                ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
            // the live config is sampled at most every 200 ms; a tick in between
            // compares six gains.
            const double clock_s = io_.clock();
            poll_live_config(clock_s);
            apply_live_gains();
            const double now = clock_s - start_time_s_;
            TempoAuto& route = *auto_;
            const detail::Pose2d pose = io_.pose();
            auto measured = io_.measured ? io_.measured() : std::nullopt;
            if (!measured && first_output_) measured = *io_.last_output;
            if (measured) ComposerAccess::set_measured_motion(route, *measured);
            first_output_ = false;
            braking_ = false;
            const auto speeds = execution_->tick(route, pose, now, io_.output);
            // a schedule the tick made can have ended this command or its auto.
            if (!route_done_ && !auto_closed()) {
                if (log_) {
                    const double route_tick_s = log_->times_loops()
                        ? std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                                        loop_start).count()
                        : std::numeric_limits<double>::quiet_NaN();
                    log_->tick(route, pose, speeds, now, route_tick_s);
                }
                if (io_.ticked) io_.ticked(route, speeds, clock_s);
                if (own_run_ && route.is_complete(now)) finish_route();
            }
        }
        // held here: a recovery can end this command, and a new run can replace it.
        if (const std::shared_ptr<AutoRun> run = own_run_; run && !run->idle()) run->execute();
    } catch (...) {
        const auto failure = std::current_exception();
        try { end(true); } catch (...) {}
        std::rethrow_exception(failure);
    }
}

void RouteCommandCore::apply_live_gains() {
    if (!auto_ || !Tempo::is_ready()) return;
    const FollowerGains& live = live_follower_gains();
    // a core runtime not built yet is built from the active config's gains
    if (!applied_gains_) applied_gains_ = Tempo::config().gains;
    if (!same_gains(live, *applied_gains_)) {
        auto_->apply_gains(live);
        applied_gains_ = live;
    }
}

bool RouteCommandCore::is_finished() {
    if (!initialized_) return false;
    if (own_run_) {
        // a command the scheduler runs directly ends with its route and hands
        // running recoveries to a tail; one inside a larger command runs them
        // to the end.
        return route_done_ && (own_run_->idle() || runs_directly());
    }
    // a route of an auto that has ended runs until the auto ends it.
    if (auto_closed()) return route_done_;
    return route_done_ || (auto_ && auto_->is_complete(io_.clock() - start_time_s_));
}

void RouteCommandCore::end(bool interrupted) {
    // an interrupted route hands the drivetrain to nothing: it stops
    if (interrupted && execution_) execution_->drop_flow();
    braking_ = false;
    running_ = false;
    start_failure_ = nullptr;
    failed_callback_ = nullptr;
    release(std::move(failed_build_));
    std::exception_ptr failure;
    auto cleanup = [&failure](const auto& action) {
        try { action(); } catch (...) { if (!failure) failure = std::current_exception(); }
    };
    if (start_pending_) {
        // the run never started: its build is dropped without waiting for it.
        start_pending_ = false;
        cleanup([&] { discard_upcoming(); });
    }
    if (!route_done_) {
        if (interrupted && log_ && auto_) {
            const auto phase = ending_early_ ? TempoAuto::Phase::Done : TempoAuto::Phase::Cancelled;
            cleanup([&] { log_->ended(*auto_, phase); });
        }
        cleanup([&] { finish_route(interrupted); });
    }
    if (own_run_ && !own_run_->idle()) {
        std::shared_ptr<AutoRun> recoveries = own_run_;
        if (interrupted || !hooks_.scheduler.schedule_tail) {
            // an interrupted command ends everything it started.
            cleanup([&] { recoveries->end(); });
        } else {
            for (auto& tail : recoveries->hand_off()) {
                cleanup([&] { hooks_.scheduler.schedule_tail(std::move(tail)); });
            }
        }
    }
    if (failure) std::rethrow_exception(failure);
}

void RouteCommandCore::end_early() {
    ending_early_ = true;
    try {
        end(true);
    } catch (...) {
        ending_early_ = false;
        throw;
    }
    ending_early_ = false;
}

void RouteCommandCore::finish_route(bool interrupted) {
    route_done_ = true;
    std::exception_ptr failure;
    // a leg the route failed on its last ticks, and a fault that stopped it, are
    // reported while its hooks still run, so a whole-run recovery that starts
    // now meets them, as Java's route does. A route interrupted after a fault
    // starts no recovery.
    if (auto_ && execution_) {
        try {
            execution_->check_leg_failures(*auto_);
            if (!failed_at_start_) execution_->report_fault(*auto_, interrupted);
        } catch (...) {
            failure = std::current_exception();
        }
    }
    if (auto_) {
        // a Setlist run skips its run_after commands when a fault stopped it or
        // its last leg failed: it gave up, stalled, owed a crossing or had no
        // route. A leg that ended outside its tolerance has not failed.
        const int last = static_cast<int>(auto_->segments_view().size()) - 1;
        const auto failed = auto_->failed_segment_indices();
        last_leg_failed_ = std::find(failed.begin(), failed.end(), last) != failed.end();
        run_faulted_ = ComposerAccess::drive_faulted(*auto_);
    }
    // the decision is read before the runtime that holds it goes
    plan_source();
    auto route = std::move(auto_);
    auto execution = std::move(execution_);
    flow_left_ = execution ? execution->flow_left() : std::nullopt;
    log_.reset();
    try {
        if (route && execution) {
            execution->end(*route, io_.output);
        } else if (io_.output) {
            io_.output(detail::RobotSpeeds{});
        }
    } catch (...) {
        if (!failure) failure = std::current_exception();
    }
    // every run builds its own core runtime, and this is the only place that
    // knows the run is over; releasing it frees the native handle on the
    // background helper. A tick of this run still on the stack reads both, so
    // they wait for it to unwind.
    if (ticking_ > 0) {
        retired_.push_back({std::move(route), std::move(execution)});
    }
    release(std::move(route));
    if (shared_run_) {
        shared_run_->route_ended(
            static_exit_heading_,
            exit_translation_tolerance_m_.value_or(
                Tempo::config().default_translation_tolerance_m),
            exit_rotation_tolerance_rad_.value_or(
                Tempo::config().default_rotation_tolerance_rad),
            flow_left_);
    }
    if (failure) std::rethrow_exception(failure);
}

RunStepCore::RunStepCore(std::shared_ptr<const void> definition,
                         std::unique_ptr<RouteCommandCore> route, RunScope whole,
                         std::shared_ptr<AutoRun> run,
                         std::function<std::optional<Alliance>()> fallback_alliance,
                         CoreFactory make_core, CommandOps ops, std::function<double()> clock)
    : definition_(std::move(definition)), route_(std::move(route)), whole_(std::move(whole)),
      run_(std::move(run)), fallback_alliance_(std::move(fallback_alliance)),
      make_core_(std::move(make_core)), ops_(ops), clock_(std::move(clock)),
      hooks_(std::move(ops)) {
    for (const RunTrigger& trigger : whole_.triggers) {
        if (trigger.condition.kind() == Condition::Kind::MatchTime) {
            const double seconds = trigger.condition.trigger_value();
            trigger_due_.push_back([run = run_, clock = clock_, seconds] {
                const double start = run->start_s();
                const double elapsed = std::isnan(start) ? 0.0 : clock() - start;
                return elapsed >= seconds;
            });
        } else if (trigger.condition.kind() == Condition::Kind::Predicate) {
            trigger_due_.push_back(trigger.condition.predicate());
        } else {
            // a fraction or a state: the core fires it on the route's first leg.
            trigger_due_.push_back([] { return false; });
            if (trigger.condition.kind() != Condition::Kind::Progress) {
                core_once_.push_back(trigger.command);
            }
        }
    }
    for (const RunTrigger& trigger : whole_.whiles) core_level_.push_back(trigger.command);
    route_finally_ = ComposerAccess::finally_actions(definition_);
    if (whole_.run_on_failure) route_->on_leg_failure([this] { fail(); });
    route_->step_hooks(core_owned(), [this](CommandHandle command, bool end) {
        core_fired(command, end);
    });
}

std::vector<CommandHandle> RunStepCore::core_owned() const {
    std::vector<CommandHandle> owned = core_once_;
    owned.insert(owned.end(), core_level_.begin(), core_level_.end());
    return owned;
}

void RunStepCore::core_fired(CommandHandle command, bool end) {
    if (phase_ != Phase::Drive) return;
    if (end) {
        hooks_.end({command});
        return;
    }
    const bool level =
        std::find(core_level_.begin(), core_level_.end(), command) != core_level_.end();
    if (!level) {
        if (std::find(fired_once_.begin(), fired_once_.end(), command) != fired_once_.end()) {
            return;
        }
        fired_once_.push_back(command);
    }
    start_hook(command);
}

void RunStepCore::initialize() {
    if (std::exchange(prestarted_, false)) {
        // the step before started this one on the loop it ended
        return;
    }
    phase_ = Phase::Before;
    handed_on_ = false;
    ended_by_hand_on_ = false;
    route_started_ = false;
    awaiting_start_ = false;
    connector_running_ = false;
    connector_.reset();
    failed_ = false;
    trigger_fired_.assign(trigger_due_.size(), false);
    fired_once_.clear();
    waiting_.clear();
    queued_.clear();
    finally_due_ = true;
    // the route's run_while takes the watch over from the connecting drive:
    // its held check asks whether this step runs the command.
    *whole_.watching = [this](CommandHandle command) { return hooks_.contains(command); };
    if (stopped()) {
        // the auto has ended; its route stays ended too.
        phase_ = Phase::Done;
        return;
    }
    run_->step_hooks(&hooks_);
    queued_ = whole_.run_before;
    if (waited_out() && !stopped()) begin_drive();
}

void RunStepCore::execute() {
    // the auto has ended; it ends this step as its outermost call returns.
    if (stopped()) return;
    // anything the loop runs that throws, such as the run's own end_when or a
    // run predicate, ends the step at rest before the error leaves it: the
    // route or connecting drive stops the chassis, as RouteCommandCore does.
    try {
        execute_phase();
        if (!stopped()) hand_on();
    } catch (...) {
        const auto failure = std::current_exception();
        try { end(true); } catch (...) {}
        // whatever failed, possibly at a join that was to carry speed, the
        // chassis stops
        try { route_->stop_output(); } catch (...) {}
        std::rethrow_exception(failure);
    }
}

namespace {

/// have every runtime `command` builds end moving into the drive the route
/// `next` runs, joined at the through `fraction` of the arrival in force at its
/// last waypoint, the join tested after the route of section `previous`: the
/// core reads the request as each runtime is built (`tempo_auto_flow_into_v2`).
/// A fraction that is not positive ends it at rest, as without a request.
void flow_into(RouteCommandCore& command, double fraction,
               const ComposerAccess::RouteSection& previous,
               const std::shared_ptr<const void>& next) {
    if (!(fraction > 0.0)) return;
    command.flow_into([fraction, previous, next] {
        return ComposerAccess::flow_request(fraction, previous, next);
    });
}

}  // namespace

void RunStepCore::link_next(RunStepCore& following,
                            std::vector<std::vector<std::function<void()>>> scopes) {
    next_scopes_ = std::move(scopes);
    link_next(following);
}

void RunStepCore::link_next(RunStepCore& following) {
    next_ = &following;
    const auto section = ComposerAccess::route_section(following.definition_);
    if (!whole_.run_after.empty() || !following.whole_.run_before.empty() ||
        section.starts_at_live_pose || section.reads_targets_at_start ||
        ComposerAccess::first_leg_runs_before(following.definition_)) {
        return;
    }
    const auto own = ComposerAccess::route_section(definition_);
    flow_into(*route_, own.exit_through_fraction, own, following.definition_);
}

void RunStepCore::hand_on() {
    RunStepCore* following = next_;
    // a step started by the one before it on this loop hands on no further:
    // its sequence advances to the step after it as usual, so a cancel reaches it
    if (following == nullptr || phase_ != Phase::Done || handed_on_ || in_prestart_) return;
    handed_on_ = true;
    // this step's own end runs before the next step's first loop, so nothing
    // it ends or runs as it ends overrides that loop's command
    end(false);
    ended_by_hand_on_ = true;
    // a step that fails as it starts here, ending itself, was never reached by
    // the groups around it: the finally_do actions of the nested Setlists it
    // starts inside run, innermost first, as they would had those Setlists
    // started and ended
    try {
        following->prestart();
    } catch (...) {
        const std::exception_ptr failure = std::current_exception();
        for (auto scope = next_scopes_.rbegin(); scope != next_scopes_.rend(); ++scope) {
            for (const auto& action : *scope) {
                try {
                    action();
                } catch (...) {
                    // the step's own failure is the one raised
                }
            }
        }
        std::rethrow_exception(failure);
    }
}

void RunStepCore::prestart() {
    // a start that fails ends the step before the failure leaves it, as a
    // loop that fails does
    try {
        initialize();
    } catch (...) {
        const std::exception_ptr failure = std::current_exception();
        try {
            end(true);
        } catch (...) {
            // the start's own failure is the one raised
        }
        std::rethrow_exception(failure);
    }
    prestarted_ = true;
    in_prestart_ = true;
    try {
        execute();
    } catch (...) {
        in_prestart_ = false;
        throw;
    }
    in_prestart_ = false;
}

void RunStepCore::expect_next() {
    RunStepCore* following = next_;
    if (following == nullptr || !route_started_) return;
    const auto exit = route_->planned_exit();
    if (!exit) return;
    const auto section = ComposerAccess::route_section(definition_);
    following->expect_entry(
        *exit, section.static_exit_heading_rad.has_value(),
        section.exit_translation_tolerance_m.value_or(
            Tempo::config().default_translation_tolerance_m),
        section.exit_rotation_tolerance_rad.value_or(
            Tempo::config().default_rotation_tolerance_rad));
}

bool RunStepCore::expect_entry(const std::array<double, 8>& exit, bool previous_static,
                               double translation, double rotation) {
    const std::optional<detail::Pose2d> start = route_->upcoming_start();
    if (!start) return false;
    const detail::Pose2d handoff{exit[0], exit[1], exit[2]};
    if (exit[7] == 1.0) {
        const bool compare = compares_heading(
            previous_static, ComposerAccess::route_section(definition_).entry_heading_free);
        const std::array<double, 5> planned{exit[3], exit[4], exit[5], exit[6], 1.0};
        if (!prebuilt_ && needs_connector(handoff, *start, compare,
                                          Tempo::config().is_differential(), translation / 2.0,
                                          rotation / 2.0, planned)) {
            prebuilt_ = build_connector(handoff, true);
        }
        if (prebuilt_) prebuilt_->expect_entry(exit);
        return route_->expect_entry(exit);
    }
    if (!prebuilt_) {
        prebuilt_ = build_connector(handoff, true);
        if (!prebuilt_) return true;
    }
    return prebuilt_->expect_entry(exit);
}

void RunStepCore::expect_route() {
    if (!connector_) return;
    if (const auto exit = connector_->planned_exit()) route_->expect_entry(*exit);
}

void RunStepCore::drop_prebuilt() {
    if (prebuilt_) {
        std::unique_ptr<RouteCommandCore> built = std::move(prebuilt_);
        built->discard_upcoming();
    }
}

void RunStepCore::execute_phase() {
    hooks_.promote();
    const auto closed = [this] { return stopped(); };
    switch (phase_) {
        case Phase::Before:
            hooks_.execute(closed);
            if (stopped()) return;
            if (waited_out()) begin_drive();
            break;
        case Phase::Drive:
            drive();
            if (stopped()) return;
            hooks_.execute(closed);
            break;
        case Phase::After:
            hooks_.execute(closed);
            if (stopped()) return;
            if (waited_out()) phase_ = Phase::Done;
            break;
        case Phase::Done:
            break;
    }
}

void RunStepCore::drive() {
    if (whole_.end_when && whole_.end_when->predicate()()) {
        end_drive(true, false);
        return;
    }
    if (whole_.give_up_after_s && clock_() - drive_start_s_ >= *whole_.give_up_after_s) {
        fail();
        if (stopped()) return;
        end_drive(true, true);
        return;
    }
    fire_due_triggers();
    if (stopped()) return;
    if (awaiting_start_) {
        // the join decided now starts its drive on this loop
        join();
        if (stopped() || awaiting_start_ || phase_ != Phase::Drive) return;
    }
    if (!route_started_) {
        connector_->execute();
        if (stopped()) return;
        expect_route();
        if (!connector_->is_finished()) return;
        connector_running_ = false;
        connector_->end(false);
        if (stopped()) return;
        if (connector_->drive_failed()) {
            fail_join();
            return;
        }
        const auto left = connector_->flow_left();
        // the route starts on the loop its connecting drive ends
        start_route(left);
        if (stopped()) return;
    }
    route_->execute();
    if (stopped()) return;
    if (route_->is_finished()) {
        route_->end(false);
        if (stopped()) return;
        // a route that failed to build or start, faulted on a tick or failed its
        // last leg has not reached where its run_after commands act
        end_drive(false, route_->drive_failed());
        return;
    }
    expect_next();
}

bool RunStepCore::is_finished() { return phase_ == Phase::Done; }

void RunStepCore::end(bool interrupted) {
    if (std::exchange(ended_by_hand_on_, false)) return;
    std::exception_ptr failure;
    auto cleanup = [&failure](const auto& action) {
        try { action(); } catch (...) { if (!failure) failure = std::current_exception(); }
    };
    if (phase_ == Phase::Drive) {
        if (route_started_) {
            cleanup([&] { route_->end(interrupted); });
        } else {
            if (connector_running_) {
                connector_running_ = false;
                cleanup([&] { connector_->end(interrupted); });
            } else if (awaiting_start_) {
                cleanup([&] { route_->stop_output(); });
            }
            // the route's runtime was built for a start that will not come.
            cleanup([&] { route_->discard_upcoming(); });
        }
    }
    cleanup([&] { drop_prebuilt(); });
    cleanup([&] { hooks_.end_all(); });
    run_->release_step_hooks(&hooks_);
    // a step ended twice, once as a loop throws and again as its group ends,
    // runs its finally_do actions once.
    if (std::exchange(finally_due_, false)) {
        for (const auto& action : route_finally_) cleanup(action);
    }
    queued_.clear();
    connector_running_ = false;
    awaiting_start_ = false;
    phase_ = Phase::Done;
    // the watch's held check reads this step no longer.
    *whole_.watching = nullptr;
    if (failure) std::rethrow_exception(failure);
}

void RunStepCore::begin_drive() {
    phase_ = Phase::Drive;
    drive_start_s_ = clock_();
    const bool first = run_->starts_first_route();
    step_ = run_->next_step();
    route_->set_step(step_);
    route_->set_reset(first ? std::nullopt : std::optional<bool>(false));
    // a route with no start pose starts wherever the robot is, so nothing drives to it
    if (first || ComposerAccess::route_section(definition_).starts_at_live_pose) {
        start_route();
    } else {
        join();
    }
}

void RunStepCore::join() {
    const std::optional<detail::Pose2d> start = route_->upcoming_start();
    if (!start && route_->start_failed()) {
        // the route's start fails the drive at rest
        awaiting_start_ = false;
        start_route();
        return;
    }
    if (!start) {
        awaiting_start_ = true;
        // slow from the motion the route before left; the join decides from
        // the robot's slowed motion, or from rest once it has stopped
        run_->slow_join_flow(route_->hold_for_join(run_->join_flow()));
        return;
    }
    awaiting_start_ = false;
    connector_unbuilt_ = false;
    connector_ = connector_from_live_pose(*start);
    drop_prebuilt();
    if (connector_unbuilt_) {
        fail_join();
        return;
    }
    const auto flow = run_->join_flow();
    if (connector_) {
        connector_running_ = true;
        connector_->set_flow_entry(flow ? std::optional<std::array<double, 3>>(
                                              {(*flow)[0], (*flow)[1], (*flow)[2]})
                                        : std::nullopt);
        connector_->initialize();
    } else {
        start_route(flow);
    }
}

void RunStepCore::start_route(const std::optional<std::array<double, 5>>& flow) {
    connector_running_ = false;
    route_started_ = true;
    route_->set_flow_entry(flow ? std::optional<std::array<double, 3>>(
                                      {(*flow)[0], (*flow)[1], (*flow)[2]})
                                : std::nullopt);
    route_->initialize();
}

void RunStepCore::fail_join() {
    connector_running_ = false;
    route_->stop_output();
    if (stopped()) return;
    run_->clear_join_flow();
    fail();
    if (stopped()) return;
    end_drive(true, true);
}

void RunStepCore::end_drive(bool early, bool failed) {
    if (early) {
        if (route_started_) {
            route_->end_early();
        } else {
            if (connector_running_) {
                connector_running_ = false;
                connector_->end_early();
            } else if (awaiting_start_) {
                route_->stop_output();
            }
            route_->discard_upcoming();
        }
        if (stopped()) return;
    }
    connector_running_ = false;
    awaiting_start_ = false;
    std::vector<CommandHandle> during;
    for (const RunTrigger& trigger : whole_.triggers) during.push_back(trigger.command);
    during.insert(during.end(), core_level_.begin(), core_level_.end());
    hooks_.end(during);
    if (stopped()) return;
    phase_ = Phase::After;
    waiting_.clear();
    queued_.clear();
    if (!failed) queued_ = whole_.run_after;
    if (waited_out() && !stopped()) phase_ = Phase::Done;
}

bool RunStepCore::waited_out() {
    std::erase_if(waiting_, [this](CommandHandle command) {
        return !hooks_.contains(command) && !route_->runs_hook(command);
    });
    while (waiting_.empty() && !queued_.empty()) {
        CommandHandle next = queued_.front();
        queued_.erase(queued_.begin());
        if (start_hook(next)) waiting_.push_back(next);
        if (stopped()) return false;
    }
    return waiting_.empty();
}

void RunStepCore::fire_due_triggers() {
    for (std::size_t i = 0; i < trigger_due_.size(); ++i) {
        if (trigger_fired_[i] || !trigger_due_[i]()) continue;
        trigger_fired_[i] = true;
        start_hook(whole_.triggers[i].command);
        if (stopped()) return;
    }
}

bool RunStepCore::start_hook(CommandHandle command) {
    if (hooks_.contains(command) || route_->runs_hook(command)) return true;
    CommandHandle blocker = hooks_.blocker(command);
    if (blocker == nullptr) blocker = route_->hook_blocker(command);
    if (blocker == nullptr) blocker = run_->blocker(command);
    if (blocker != nullptr) {
        ::tempo::detail::console_err(refused_line(ops_, command, blocker));
        return false;
    }
    hooks_.interrupt(command);
    route_->claim_hooks(command);
    run_->claim(command);
    // ending what it took over from can have ended the auto.
    if (stopped()) return false;
    bind_native_hook_auto_start(command, run_->start_s());
    // held before it starts, so one whose start throws still ends with its step.
    hooks_.started(command);
    initialize_hook(ops_, command);
    if (stopped()) {
        // its start ended the auto, and a whole-run command ends with its run;
        // one the auto's end has ended already ends no second time.
        hooks_.end({command});
        return false;
    }
    return true;
}

void RunStepCore::fail() {
    CommandHandle recovery = whole_.run_on_failure;
    if (failed_ || recovery == nullptr) return;
    failed_ = true;
    CommandHandle blocker = route_->hook_blocker(recovery);
    if (blocker == nullptr) blocker = run_->blocker(recovery);
    if (blocker != nullptr) {
        ::tempo::detail::console_err(refused_line(ops_, recovery, blocker));
        return;
    }
    route_->claim_hooks(recovery);
    if (stopped()) return;
    run_->adopt(recovery);
}

std::unique_ptr<RouteCommandCore> RunStepCore::connector_from_live_pose(const detail::Pose2d& start) {
    const detail::Pose2d live = route_->live_pose();
    // inside the arrival tolerance of the route that just ended, or the
    // configured default when no route precedes this one, the robot is at the start.
    const double translation = std::isnan(run_->join_translation_tolerance_m())
        ? Tempo::config().default_translation_tolerance_m
        : run_->join_translation_tolerance_m();
    const double rotation = std::isnan(run_->join_rotation_tolerance_rad())
        ? Tempo::config().default_rotation_tolerance_rad
        : run_->join_rotation_tolerance_rad();
    const bool compare = compares_heading(
        run_->compare_heading(), ComposerAccess::route_section(definition_).entry_heading_free);
    // a route the core ended moving into a drive to this start planned its exit
    // for that drive: it runs, wherever the robot reads
    const auto& flow = run_->join_flow();
    const bool core_connects = flow && (*flow)[4] == 0.0;
    if (!core_connects && !needs_connector(live, start, compare, Tempo::config().is_differential(),
                                           translation, rotation, flow)) {
        return nullptr;
    }
    std::unique_ptr<RouteCommandCore> drive =
        prebuilt_ ? std::move(prebuilt_) : build_connector(live, false);
    connector_unbuilt_ = drive == nullptr;
    if (drive) {
        drive->set_step(step_);
        RouteLog::connect(step_, live, start);
    }
    return drive;
}

std::unique_ptr<RouteCommandCore> RunStepCore::build_connector(const detail::Pose2d& origin,
                                                               bool ahead) {
    try {
        // the connecting drive is authored in the route's frame, so the pose it
        // leaves from goes there too.
        const detail::Pose2d from = route_->upcoming_flipped()
            ? detail::mirror(origin, detail::GeometryAccess::field_center(Tempo::pack()), Tempo::pack().symmetry_code())
            : origin;
        auto connector = ComposerAccess::connector(definition_, from, whole_);
        auto fallback = fallback_alliance_;
        auto core = make_core_(
            [definition = connector.definition, owner = connector.owner, fallback] {
                return ComposerAccess::new_runtime(definition,
                    OccurrenceResetPolicy::ForceNoReset,
                    fallback ? fallback() : std::nullopt);
            });
        if (fallback) core->set_alliance_fallback(fallback);
        core->set_hold_constraints([definition = connector.definition] {
            return ComposerAccess::entry_constraints(definition);
        }, [definition = connector.definition] {
            return ComposerAccess::entry_track_width(definition);
        });
        const auto section = ComposerAccess::route_section(connector.definition);
        core->join_run(run_, true, section.exit_translation_tolerance_m,
                       section.exit_rotation_tolerance_rad);
        core->set_step(step_);
        core->step_hooks(core_owned(), [this](CommandHandle command, bool end) {
            core_fired(command, end);
        });
        if (!ComposerAccess::first_leg_runs_before(definition_)) {
            // a connecting drive arrives through its route's start
            flow_into(*core, 1.0, section, definition_);
        }
        return core;
    } catch (const std::exception& error) {
        if (!ahead) {
            ::tempo::detail::console_errf(
                "[Tempo] the drive to the next route's start could not be built (%s);"
                " the run fails",
                error.what());
        }
        return nullptr;
    }
}

BranchCore::BranchCore(std::function<bool()> check, std::unique_ptr<RouteStep> yes,
                       std::unique_ptr<RouteStep> no, std::shared_ptr<AutoRun> run)
    : check_(std::move(check)), yes_(std::move(yes)), no_(std::move(no)), run_(std::move(run)) {}

void BranchCore::initialize() {
    chosen_ = nullptr;
    // the auto has ended; a branch a group starts again after that runs nothing.
    if (run_->closed()) return;
    chosen_ = check_() ? yes_.get() : no_.get();
    if (chosen_ != nullptr) chosen_->initialize();
}

void BranchCore::execute() {
    if (chosen_ != nullptr && !run_->closed()) chosen_->execute();
}

bool BranchCore::is_finished() { return chosen_ == nullptr || chosen_->is_finished(); }

void BranchCore::end(bool interrupted) {
    RouteStep* running = chosen_;
    chosen_ = nullptr;
    if (running != nullptr) running->end(interrupted);
}

CommandLeafCore::CommandLeafCore(CommandHandle command, bool drives,
                                 std::shared_ptr<AutoRun> run, CommandOps ops)
    : command_(command), drives_(drives), run_(std::move(run)), ops_(std::move(ops)) {}

void CommandLeafCore::initialize() {
    refused_ = false;
    running_ = false;
    if (run_) {
        if (run_->closed()) {
            // the auto has ended: a group that starts this step again after
            // it was cancelled from inside does not start the command.
            refused_ = true;
            return;
        }
        if (CommandHandle blocker = run_->blocker(command_)) {
            refused_ = true;
            ::tempo::detail::console_err(refused_line(ops_, command_, blocker));
            return;
        }
        run_->claim(command_);
        if (drives_) run_->drive_command_started();
    }
    running_ = true;
    ops_.initialize(command_);
}

void CommandLeafCore::execute() {
    if (running_ && !(run_ && run_->closed())) ops_.execute(command_);
}

bool CommandLeafCore::is_finished() {
    if (!running_) return true;
    // a step of an auto that has ended runs until the auto ends it.
    if (run_ && run_->closed()) return false;
    return ops_.is_finished(command_);
}

void CommandLeafCore::end(bool interrupted) {
    // once: a group ended from inside one of its members still asks that member
    // to end as its call returns.
    if (!running_) return;
    running_ = false;
    ops_.end(command_, interrupted);
}

RootRunCore::RootRunCore(std::function<Compiled()> compile, std::function<double()> clock,
                         SchedulerPort scheduler)
    : compile_(std::move(compile)), clock_(std::move(clock)), scheduler_(std::move(scheduler)) {
    // the first run is compiled here, so its initialize never compiles on the loop.
    compile_ahead();
}

void RootRunCore::compile_ahead() {
    if (upcoming_.tree || tree_ || calls_ > 0) return;
    try {
        upcoming_ = compile_();
    } catch (...) {
        upcoming_ = Compiled{};
    }
}

void RootRunCore::prebuild() {
    prebuilds_ = true;
    if (tree_ || calls_ > 0) return;
    compile_ahead();
    for (RouteCommandCore* route : upcoming_.routes) route->prebuild();
}

RootRunCore::~RootRunCore() {
    // out of the registry before anything a drop reads is gone.
    WarmSelection::forget(this);
}

RootRunCore::Call::Call(RootRunCore& core) : core_(core) {
    // a hook failure noted under an earlier call never reached the root.
    if (core_.calls_++ == 0) take_hook_failure();
}

RootRunCore::Call::~Call() {
    if (finished_) return;
    if (--core_.calls_ == 0) {
        // the call is throwing; its own failure is the one to report.
        try { core_.settle(); } catch (...) {}
    }
}

void RootRunCore::Call::finish() {
    finished_ = true;
    if (--core_.calls_ == 0) core_.settle();
}

void RootRunCore::warmup() {
    // a live run's tree belongs to the scheduler until it ends, and one ended
    // under a call still on the stack is not settled yet.
    if (tree_ || calls_ > 0) return;
    if (!upcoming_.tree) upcoming_ = compile_();
    for (RouteCommandCore* route : upcoming_.routes) route->warmup();
}

void RootRunCore::warmup_selected() {
    if (tree_ || calls_ > 0) return;
    check_loop_priority_once();
    WarmSelection::warming(this);
    poll_live_config(clock_());
    warmup();
    const WarmCounts progress = warm_progress();
    RouteLog::pre_plan(upcoming_.run ? upcoming_.run->auto_name() : std::string(),
                       progress.plans_landed, progress.plans_asked, progress.ready);
}

WarmCounts RootRunCore::warm_progress() const {
    if (tree_ || !upcoming_.tree) return {};
    WarmCounts progress{0, 0, true};
    for (const RouteCommandCore* route : upcoming_.routes) {
        progress = progress.plus(route->warm_progress());
    }
    return progress;
}

void RootRunCore::drop_warmup() {
    if (tree_ || calls_ > 0) return;
    for (RouteCommandCore* route : upcoming_.routes) route->discard_upcoming();
}

namespace {
bool holds_warmup(const std::vector<RouteCommandCore*>& routes) {
    return std::any_of(routes.begin(), routes.end(),
                       [](const RouteCommandCore* route) { return route->holds_warmup(); });
}
}  // namespace

bool RootRunCore::adopt_warmed(RootRunCore& source) {
    if (&source == this || tree_ || calls_ > 0 || source.tree_ || source.calls_ > 0) return false;
    if (upcoming_.tree && holds_warmup(upcoming_.routes)) return false;
    if (!source.upcoming_.tree || !holds_warmup(source.upcoming_.routes)) return false;
    std::swap(upcoming_, source.upcoming_);
    return true;
}

namespace {
// tests/fixtures/api/runnableAcceptance.json, autoFailure
std::string auto_ended_line(const std::string& auto_name, std::exception_ptr failure,
                            const std::string& hook, bool stopped) {
    static const std::string prefix = "[Tempo] ";
    std::string why;
    try {
        std::rethrow_exception(failure);
    } catch (const std::exception& error) {
        const std::string what = error.what();
        if (what.rfind(prefix, 0) == 0) {
            why = what.substr(prefix.size());
        } else {
            why = (hook.empty() ? "it threw " : "its hook '" + hook + "' threw ") + what;
        }
    } catch (...) {
        why = (hook.empty() ? "it threw " : "its hook '" + hook + "' threw ")
            + std::string("an unknown exception");
    }
    return "[Tempo] the auto \"" + auto_name + "\" ended: " + why
        + (stopped ? ". The drivetrain is stopped and the rest of the auto does not run"
                   : ". The rest of the auto does not run");
}

// send zero through the bound drivetrain, after a run that ended on a
// failure: whatever failed, a step that drove the drivetrain itself included,
// no speed it commanded stays behind. Returns whether zero was sent; false
// where no drivetrain is bound or the call threw.
bool stop_bound_drivetrain() noexcept {
    try {
        const std::function<RouteIo()> make_io = installed_drive_io();
        if (!make_io) return false;
        const RouteIo io = make_io();
        if (!io.output) return false;
        io.output(detail::RobotSpeeds{});
        return true;
    } catch (...) {
        return false;
    }
}
}  // namespace

void end_unstarted_auto(const std::string& auto_name, std::exception_ptr failure, bool print) {
    const bool stopped = stop_bound_drivetrain();
    if (print) {
        ::tempo::detail::console_fatal(auto_ended_line(auto_name, failure, {}, stopped));
    }
}

void RootRunCore::fault(std::exception_ptr failure) {
    if (calls_ > 0) std::rethrow_exception(failure);
    const std::string hook = take_hook_failure();
    // a root whose drive was never installed stops through a route of its
    // own, which goes with the tree as the run ends, so that stop comes first.
    bool stopped = false;
    if (!drive_io_installed() && !routes_.empty()) {
        try {
            routes_.front()->stop_output();
            stopped = true;
        } catch (...) {}
    }
    try { end_run(true); } catch (...) {}
    stopped = stop_bound_drivetrain() || stopped;
    faulted_ = true;
    ::tempo::detail::console_fatal(auto_ended_line(auto_name_, failure, hook, stopped));
}

namespace {
/// how many loops pass between two asks for the plans of the routes ahead of
/// a running auto: 100 ms.
constexpr int kPlansAheadEvery = 5;
}  // namespace

bool RootRunCore::take_route_warmups(RootRunCore& source) {
    if (&source == this || tree_ || calls_ > 0 || source.tree_ || source.calls_ > 0) return false;
    if (upcoming_.tree && holds_warmup(upcoming_.routes)) return false;
    if (!source.upcoming_.tree || !holds_warmup(source.upcoming_.routes)) return false;
    compile_ahead();
    if (!upcoming_.tree || upcoming_.routes.size() != source.upcoming_.routes.size()) {
        return false;
    }
    for (std::size_t i = 0; i < upcoming_.routes.size(); ++i) {
        upcoming_.routes[i]->take_warmup(*source.upcoming_.routes[i]);
    }
    return true;
}

void RootRunCore::initialize() {
    check_loop_priority_once();
    // the plans other autos make ahead stop as this one starts
    WarmSelection::starting(this);
    faulted_ = false;
    Compiled compiled = upcoming_.tree ? std::exchange(upcoming_, Compiled{}) : compile_();
    tree_ = std::move(compiled.tree);
    run_ = std::move(compiled.run);
    routes_ = std::move(compiled.routes);
    finally_ = std::move(compiled.finally_actions);
    tree_done_ = false;
    auto_name_ = run_ ? run_->auto_name() : std::string();
    // the run has started: every build a warm-up left in flight is now one a
    // loop will wait for.
    for (RouteCommandCore* route : routes_) route->hurry_build();
    try {
        start_run();
    } catch (...) {
        fault(std::current_exception());
    }
}

void RootRunCore::start_run() {
    Call call(*this);
    tree_->initialize();
    // hurrying a build stops its plan requests. A route the run has yet to
    // reach asks for its plans again while the routes before it drive.
    plans_ahead_.clear();
    plans_ahead_loops_ = 0;
    for (RouteCommandCore* route : routes_) {
        if (route->plans_due_ahead()) plans_ahead_.push_back(route);
    }
    call.finish();
}

void RootRunCore::execute() {
    if (faulted_) return;
    try {
        run_loop();
    } catch (...) {
        fault(std::current_exception());
    }
}

bool RootRunCore::is_finished() {
    if (faulted_) return true;
    try {
        return run_finished();
    } catch (...) {
        fault(std::current_exception());
        return true;
    }
}

void RootRunCore::end(bool interrupted) {
    try {
        end_run(interrupted);
    } catch (...) {
        if (calls_ > 0) throw;
        const std::exception_ptr failure = std::current_exception();
        const bool stopped = stop_bound_drivetrain();
        ::tempo::detail::console_fatal(
            auto_ended_line(auto_name_, failure, take_hook_failure(), stopped));
    }
}

void RootRunCore::run_loop() {
    Call call(*this);
    // held here: a step or hook can end this command, which closes the run,
    // and a closed run runs nothing more.
    if (const std::shared_ptr<AutoRun> run = run_; run && tree_) {
        run->mark_start(clock_());
        if (!tree_done_) tree_->execute();
        run->execute();
        // every 100 ms, ask for the plans of the routes ahead, and forget
        // those with none left to ask
        if (!plans_ahead_.empty() && run_ == run && ++plans_ahead_loops_ >= kPlansAheadEvery) {
            plans_ahead_loops_ = 0;
            std::erase_if(plans_ahead_,
                          [](RouteCommandCore* route) { return !route->plan_ahead_of_start(); });
        }
    }
    call.finish();
}

bool RootRunCore::run_finished() {
    if (!tree_) return false;
    Call call(*this);
    if (!tree_done_ && tree_->is_finished()) {
        // the tree is done; recoveries it started may still be running.
        tree_done_ = true;
        tree_->end(false);
    }
    // ending a step can have ended this command, which leaves it no run.
    const bool finished = tree_done_ && run_ &&
        (run_->idle() || (scheduler_.runs_directly && scheduler_.runs_directly()));
    call.finish();
    return finished;
}

void RootRunCore::end_run(bool interrupted) {
    if (!tree_) {
        // a root that is not running ends nothing: its compiled run is the
        // next run's, and only what its warm-up built is dropped.
        for (RouteCommandCore* route : upcoming_.routes) route->discard_upcoming();
        return;
    }
    Retired retired{std::move(tree_), !tree_done_, std::move(run_), std::move(routes_),
                    interrupted, std::move(finally_)};
    finally_.clear();
    routes_.clear();
    plans_ahead_.clear();
    tree_done_ = false;
    // the run is over: every step of it does nothing more, and a member a
    // command group starts again after this stays ended.
    if (retired.run) retired.run->close();
    if (calls_ > 0) {
        // a call of this command is on the stack, inside the tree: the groups
        // whose calls have not returned go on over their members, so those
        // end as the outermost call returns.
        retired_.push_back(std::move(retired));
        return;
    }
    finish_end(std::move(retired));
}

void RootRunCore::finish_end(Retired retired) {
    std::exception_ptr failure;
    auto cleanup = [&failure](const auto& action) {
        try { action(); } catch (...) { if (!failure) failure = std::current_exception(); }
    };
    if (retired.tree && retired.tree_running) {
        cleanup([&] { retired.tree->end(retired.interrupted); });
    }
    std::shared_ptr<AutoRun>& recoveries = retired.run;
    if (recoveries && !recoveries->idle()) {
        if (retired.interrupted || !scheduler_.schedule_tail) {
            // an interrupted auto ends everything it started.
            cleanup([&] { recoveries->end(); });
        } else {
            for (auto& tail : recoveries->hand_off()) {
                cleanup([&] { scheduler_.schedule_tail(std::move(tail)); });
            }
        }
    }
    for (const auto& action : retired.finally_actions) cleanup(action);
    // routes that never ran still hold the runtimes built for them ahead of time.
    for (RouteCommandCore* route : retired.routes) {
        cleanup([&] { route->discard_upcoming(); });
    }
    retired.tree.reset();
    // the next run is compiled now, so its initialize never compiles on the loop.
    if (calls_ == 0) {
        compile_ahead();
        if (prebuilds_ && (!Tempo::is_ready() || Tempo::config().warm_while_disabled)) {
            for (RouteCommandCore* route : upcoming_.routes) route->prebuild();
        }
    }
    if (failure) std::rethrow_exception(failure);
}

void RootRunCore::settle() {
    std::exception_ptr failure;
    while (!retired_.empty()) {
        Retired retired = std::move(retired_.front());
        retired_.erase(retired_.begin());
        try {
            finish_end(std::move(retired));
        } catch (...) {
            if (!failure) failure = std::current_exception();
        }
    }
    if (failure) std::rethrow_exception(failure);
}

RouteCompiler::RouteCompiler(std::shared_ptr<AutoRun> run, CommandOps ops, IoFactory make_io)
    : run_(std::move(run)), ops_(std::move(ops)), make_io_(std::move(make_io)),
      frame_(std::make_shared<AuthoredAllianceFrame>()) {}

std::unique_ptr<RouteCommandCore> RouteCompiler::make_core(
        RouteCommandCore::RuntimeFactory factory) const {
    return std::make_unique<RouteCommandCore>(std::move(factory), make_io_(), ops_);
}

std::unique_ptr<RouteStep> RouteCompiler::compile(const std::shared_ptr<const void>& definition,
                                                  const RunScope& whole, bool may_be_first) {
    // a route that may be the first of its run to start is built to reset
    // odometry by its own setting, so warmup can plan it ahead; as its drive
    // starts, the step learns whether it is first. Every later route starts
    // from live odometry and checks the live pose against its start as it begins.
    const auto section = ComposerAccess::route_section(definition);
    frame_->add_path(section.origin_alliance);
    auto frame = frame_;
    auto core = make_core([definition, frame] {
        return ComposerAccess::new_runtime(definition, OccurrenceResetPolicy::Authored,
                                           frame->fallback());
    });
    if (!may_be_first) core->set_reset(false);
    core->set_hold_constraints([definition] { return ComposerAccess::entry_constraints(definition); },
        [definition] { return ComposerAccess::entry_track_width(definition); });
    core->set_starts_at_live_pose(section.starts_at_live_pose);
    core->set_reads_targets_at_start(section.reads_targets_at_start);
    core->set_alliance_fallback([frame] { return frame->fallback(); });
    core->join_run(run_, section.static_exit_heading_rad.has_value(),
                   section.exit_translation_tolerance_m, section.exit_rotation_tolerance_rad);
    routes_.push_back(core.get());
    return std::make_unique<RunStepCore>(
        definition, std::move(core), whole, run_, [frame] { return frame->fallback(); },
        [ops = ops_, make_io = make_io_](RouteCommandCore::RuntimeFactory factory) {
            return std::make_unique<RouteCommandCore>(std::move(factory), make_io(), ops);
        },
        ops_, make_io_().clock);
}

std::function<bool()> RouteCompiler::branch_check(std::function<bool()> predicate,
                                                  double match_time_s) const {
    if (predicate) return predicate;
    return [run = run_, clock = make_io_().clock, match_time_s] {
        const double start = run->start_s();
        const double elapsed = std::isnan(start) ? 0.0 : clock() - start;
        return elapsed >= match_time_s;
    };
}

std::vector<const void*> route_hook_requirements(const std::shared_ptr<const void>& definition,
                                                 const CommandOps& ops) {
    std::vector<const void*> tokens;
    if (!ops.requirements) return tokens;
    for (const auto& hook : ComposerAccess::hooks(definition)) {
        for (const void* token : ops.requirements(hook.command)) {
            if (token == drive_requirement_token()) continue;
            if (std::find(tokens.begin(), tokens.end(), token) == tokens.end()) {
                tokens.push_back(token);
            }
        }
    }
    return tokens;
}

std::vector<const void*> run_requirements(const std::shared_ptr<const void>& definition,
                                          const RunScope& whole, const CommandOps& ops) {
    std::vector<const void*> tokens = route_hook_requirements(definition, ops);
    if (!ops.requirements) return tokens;
    for (CommandHandle command : whole.commands()) {
        for (const void* token : ops.requirements(command)) {
            if (token == drive_requirement_token()) continue;
            if (std::find(tokens.begin(), tokens.end(), token) == tokens.end()) {
                tokens.push_back(token);
            }
        }
    }
    return tokens;
}

std::vector<ComposerAccess::Hook> whole_run_hooks(const RunScope& whole) {
    std::vector<ComposerAccess::Hook> hooks;
    for (CommandHandle command : whole.run_before) hooks.push_back({"run_before", -1, command});
    for (const RunTrigger& trigger : whole.triggers) {
        hooks.push_back({"run", -1, trigger.command});
    }
    for (CommandHandle command : whole.run_after) hooks.push_back({"run_after", -1, command});
    for (const RunTrigger& trigger : whole.whiles) {
        hooks.push_back({"run_while", -1, trigger.command});
    }
    if (whole.run_on_failure) hooks.push_back({"run_on_failure", -1, whole.run_on_failure});
    return hooks;
}

std::string route_name(const std::shared_ptr<const void>& definition) {
    const auto section = ComposerAccess::route_section(definition);
    // tests/fixtures/api/pointToPoint.json, routeName
    if (section.starts_at_live_pose) return "the route from the robot's pose";
    const detail::Pose2d start = section.authored_entry;
    char text[96];
    std::snprintf(text, sizeof text, "the route from (%.2f, %.2f)", start.x_m, start.y_m);
    return text;
}

std::string hook_name(const ComposerAccess::Hook& hook,
                      const std::shared_ptr<const void>& definition, const CommandOps& ops) {
    const std::string name = ops.name ? ops.name(hook.command) : std::string();
    const std::string where = hook.leg < 0
                                  ? std::string("the whole drive")
                                  : "the way to waypoint " + std::to_string(hook.leg + 1);
    return std::string(hook.kind) + " command '" + name + "' on " + where + " of " +
           route_name(definition);
}

void require_hooks_off_the_drivetrain(const std::shared_ptr<const void>& definition,
                                      const CommandOps& ops, const RunScope& whole) {
    if (!ops.requirements) return;
    const void* drive = drive_requirement_token();
    std::vector<ComposerAccess::Hook> hooks = ComposerAccess::hooks(definition);
    for (const auto& hook : whole_run_hooks(whole)) hooks.push_back(hook);
    for (const auto& hook : hooks) {
        // an arrive_with command runs once its route has stopped driving and
        // takes the drivetrain over from it.
        if (std::string(hook.kind) == "arrive_with") continue;
        const auto requirements = ops.requirements(hook.command);
        if (std::find(requirements.begin(), requirements.end(), drive) != requirements.end()) {
            throw std::invalid_argument("[Tempo] " + hook_name(hook, definition, ops) +
                                        " requires the drivetrain, which its route already drives");
        }
    }
}

}  // namespace tempo::detail
