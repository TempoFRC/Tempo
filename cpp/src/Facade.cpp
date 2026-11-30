#include "tempo/Facade.h"
#include "internal/AllianceSource.h"
#include "internal/ConsoleLines.h"
#include "tempo/detail/Console.h"

#include "internal/RouteLog.h"
#include "internal/RoutesSaid.h"
#include "internal/AutoRegistry.h"

#include <atomic>
#include <bit>
#include <cstdint>
#include <memory>
#include <mutex>
#include <cstdio>
#include <exception>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tempo/Composer.h"
#include "tempo/detail/Native.h"
#include "internal/BundledPacks.h"
#include "internal/PackSelection.h"
#include "internal/PlanningMode.h"
#ifdef TEMPO_HAS_WPILIB
#include "tempo/wpi/WpiCompat.h"
#endif
#include "internal/Background.h"
#include "internal/BuildInputs.h"
#include "internal/FieldPrebake.h"
#include "internal/LiveConfig.h"
#include "internal/LoopPriority.h"
#include "internal/ResolvedFootprint.h"
#include "internal/RouteConfig.h"
#include "internal/DirectRuns.h"
#include "internal/RouteSteps.h"

namespace tempo {

namespace {
// said for a read of the config or the pack before one is applied
constexpr const char* kUnconfigured =
    "[Tempo] no config is applied yet; call Tempo::configure(...) first";
}  // namespace

namespace detail {
namespace {

PrebakeField& prebake_override() {
    static PrebakeField prebake;
    return prebake;
}

}  // namespace

void set_prebake_field_for_testing(PrebakeField prebake) {
    prebake_override() = std::move(prebake);
}

void prebake_field(const detail::RobotConfig& config, const GamePack& pack) noexcept {
    try {
        // the outline and plain-circle flag a route's runtime sends, so the
        // keys baked here are the ones its plans look up.
        const std::vector<detail::Point2d> outline = resolved_footprint_vertices(config);
        std::vector<double> xy;
        xy.reserve(outline.size() * 2);
        for (const detail::Point2d& vertex : outline) {
            xy.push_back(vertex.x_m);
            xy.push_back(vertex.y_m);
        }
        const uint8_t plain_circle =
            is_plain_circular_footprint(outline, config.robot_radius_m) ? 1 : 0;
        const native::Symbols& symbols = native::symbols();
        const uint64_t avoid_mask = symbols.pack_default_avoid_mask(pack.handle());
        const PrebakeField& prebake = prebake_override();
        for (const uint8_t alliance : {uint8_t{0}, uint8_t{1}}) {
            const int32_t status = prebake
                ? prebake(pack.handle(), alliance, config.robot_radius_m, xy.data(),
                          static_cast<uint32_t>(outline.size()), plain_circle, avoid_mask)
                : symbols.auto_prebake_field(pack.handle(), alliance, config.robot_radius_m,
                                             xy.data(), static_cast<uint32_t>(outline.size()),
                                             plain_circle, avoid_mask);
            if (status < 0) {
                const char* reason = symbols.last_error();
                if (!::tempo::detail::console_quiet()) std::fprintf(stderr, "[Tempo] field prebake skipped: %s\n",
                             reason != nullptr && *reason != '\0' ? reason
                                                                  : "the core gave no reason");
                return;
            }
        }
    } catch (const std::exception& error) {
        if (!::tempo::detail::console_quiet()) std::fprintf(stderr, "[Tempo] field prebake skipped: %s\n", error.what());
    } catch (...) {
        if (!::tempo::detail::console_quiet()) std::fprintf(stderr, "[Tempo] field prebake skipped: an unknown exception\n");
    }
}

namespace {

// the core's planning workers take the scheduling of the thread that starts
// them and cannot raise it later. Configure runs on the robot program's main
// thread during robot init, before any route asks for a plan, so they start
// here. The route-build helpers take this thread's scheduling too, so they
// start after the workers: an urgent helper started from a thread at nice 19
// would stay there.
void start_planning_workers() {
    native::symbols().pool_start_v1();
    start_helpers();
}

// the inputs of the build running on this thread.
thread_local const BuildInputs* t_build_inputs = nullptr;

}  // namespace

BuildScope::BuildScope(std::shared_ptr<const BuildInputs> inputs)
    : inputs_(std::move(inputs)), outer_(t_build_inputs) {
    t_build_inputs = inputs_.get();
}

BuildScope::~BuildScope() { t_build_inputs = outer_; }

const BuildInputs* active_build_inputs() { return t_build_inputs; }

namespace {
// bumped each time the active config is replaced.
std::atomic<std::uint64_t> g_config_generation{1};
}  // namespace

namespace {
std::atomic<bool> g_priority_armed{false};
std::atomic<bool> g_priority_checked{false};
std::function<void()>& priority_check() {
    static std::function<void()> check;
    return check;
}
}  // namespace

void arm_loop_priority_check() { g_priority_armed.store(true); }

void install_loop_priority_check(std::function<void()> check) {
    priority_check() = std::move(check);
}

void check_loop_priority_once() {
    if (!g_priority_armed.load(std::memory_order_acquire) ||
        g_priority_checked.exchange(true)) {
        return;
    }
    try {
        if (priority_check()) priority_check()();
    } catch (...) {
        // a robot whose HAL cannot answer has nothing to check.
    }
}

void report_loop_priority(bool on_roborio, bool real_time) {
    if (on_roborio && !real_time) ::tempo::detail::console_err(kLoopNotRealTime);
}

void reset_loop_priority_for_testing() {
    g_priority_armed.store(false);
    g_priority_checked.store(false);
}

void configured() {
    // registered autos build their runtimes ahead of their runs, on the
    // background helper.
    AutoRegistry::prebuild_all();
    arm_loop_priority_check();
}

void note_config_changed() { g_config_generation.fetch_add(1, std::memory_order_acq_rel); }

std::uint64_t config_generation() {
    if (const BuildInputs* build = t_build_inputs) return build->generation;
    return g_config_generation.load(std::memory_order_acquire);
}

std::shared_ptr<GamePack> active_pack_owner() {
    if (const BuildInputs* build = t_build_inputs) return build->pack;
    return Tempo::pack_;
}

std::shared_ptr<const BuildInputs> capture_build_inputs() {
    auto inputs = std::make_shared<BuildInputs>();
    if (const BuildInputs* build = t_build_inputs) {
        *inputs = *build;
        return inputs;
    }
    inputs->generation = g_config_generation.load(std::memory_order_acquire);
    if (Tempo::config_) inputs->config = std::make_shared<const detail::RobotConfig>(*Tempo::config_);
    inputs->is_red_alliance = Tempo::is_red_alliance_;
    inputs->pack = Tempo::pack_;
    if (inputs->pack) {
        // the pack caches these on first read; reading them here, on the loop,
        // leaves a build on a helper nothing to write.
        try {
            (void)detail::GeometryAccess::field_center(*inputs->pack);
        } catch (const std::exception&) {
            // a build that needs the center fails the same way on its own thread.
        }
        (void)inputs->pack->symmetry_code();
    }
    return inputs;
}

namespace {

std::mutex g_live_mutex;
double g_last_live_poll_s = 0.0;
bool g_live_polled = false;
// rate-limited polls that ran the sample step.
uint64_t g_live_poll_count = 0;

// a rebuild a helper finished: the config, or why these answers were refused.
struct FinishedRebuild {
    std::uint64_t epoch = 0;
    std::vector<double> answers;
    std::optional<detail::RobotConfig> config;
    std::shared_ptr<const ResolvedConfig> resolved;
    std::string refusal;
};

// the one hand-over between a helper and the loop: the helper stores a finished
// rebuild, and the loop takes it with one exchange. At most one rebuild is in
// flight, so nothing is ever stored over another.
std::atomic<FinishedRebuild*> g_finished{nullptr};

// everything below belongs to the robot loop.
// whether a rebuild was handed over and has not been taken back.
bool g_rebuild_in_flight = false;
// which `configure` the active config came from; a rebuild of an earlier one is dropped.
std::uint64_t g_live_epoch = 0;
// each setting's value in the last installed config, which a setting that fails
// keeps. Gains count as installed once the loop has applied them.
std::vector<double> g_last_good;
// the newest answers, with a failed setting's last good value: what to build.
std::vector<double> g_wanted;
LiveFailures g_live_failures;
// answers a rebuild refused as a combination, and the reason said for them.
std::vector<double> g_refused;
std::string g_refusal_said;
// the gains of the newest answers, which a running route follows.
std::optional<FollowerGains> g_loop_gains;
std::optional<bool> g_rebuilds_on_helper_for_testing;

bool same_bits(double a, double b) {
    return std::bit_cast<uint64_t>(a) == std::bit_cast<uint64_t>(b);
}

bool rebuilds_on_helper() {
    return g_rebuilds_on_helper_for_testing.value_or(!loop_waits_for_builds());
}

// whether two sets of answers agree on everything but the follower gains.
bool same_but_gains(const std::vector<double>& a, const std::vector<double>& b,
                    const std::vector<char>& gain_slots) {
    if (a.size() != b.size() || a.size() != gain_slots.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (gain_slots[i] == 0 && !same_bits(a[i], b[i])) return false;
    }
    return true;
}

// the whole rebuild, which runs no team code: a helper's work, or the loop's
// where the loop waits for builds. `active` is the core's reading of the active
// config, or empty with `base` to read it from.
std::unique_ptr<FinishedRebuild> build_rebuild(const std::shared_ptr<LiveRecipe>& recipe,
                                               std::vector<double> answers, std::uint64_t epoch,
                                               std::shared_ptr<const ResolvedConfig> active,
                                               const std::shared_ptr<const RobotConfig>& base) {
    auto done = std::make_unique<FinishedRebuild>();
    done->epoch = epoch;
    try {
        detail::RobotConfig next = recipe->build(answers);
        next.live = recipe;
        next.live_sampled = answers;
        std::shared_ptr<const ResolvedConfig> reading = read_config_ahead(next);
        if (!active && base) active = read_config_ahead(*base);
        require_usable_config(*reading, active.get());
        done->resolved = std::move(reading);
        done->config.emplace(std::move(next));
    } catch (const std::exception& refused) {
        done->refusal = refused.what();
    } catch (...) {
        done->refusal = "the rebuilt config was refused";
    }
    done->answers = std::move(answers);
    return done;
}

}  // namespace

void say_live_value_ignored(const char* reason) {
    ::tempo::detail::console_errf("[Tempo] live config value ignored: %s", reason);
}

/// the robot loop's side of the live config: it reads the suppliers, applies
/// new gains, hands a value snapshot to a helper and installs what comes back.
struct LiveConfigLoop {
    // takes back a finished rebuild, if one is waiting, and installs it unless
    // newer answers have overtaken it. Whether a config was installed.
    static bool land() {
        std::unique_ptr<FinishedRebuild> done(
            g_finished.exchange(nullptr, std::memory_order_acq_rel));
        if (!done) return false;
        g_rebuild_in_flight = false;
        bool installed = false;
        if (done->epoch == g_live_epoch && Tempo::config_
            && LiveValues::same_sample(done->answers, g_wanted)) {
            if (done->config) {
                Tempo::config_.emplace(std::move(*done->config));
                note_config_changed();
                adopt_resolved_config(std::move(done->resolved));
                g_last_good = Tempo::config_->live_sampled;
                g_refused.clear();
                g_refusal_said.clear();
                installed = true;
            } else {
                g_refused = std::move(done->answers);
                say_refusal(done->refusal);
            }
        }
        // the newest answers may have moved while that one was built.
        return hand_off() || installed;
    }

    // starts a rebuild of the newest answers if they need one and none is in
    // flight. Whether a config was installed, as it is where the loop builds.
    static bool hand_off() {
        if (g_rebuild_in_flight || !Tempo::config_ || !Tempo::config_->live) return false;
        if (LiveValues::same_sample(g_wanted, Tempo::config_->live_sampled)) {
            g_refused.clear();
            g_refusal_said.clear();
            return false;
        }
        std::shared_ptr<LiveRecipe> recipe = Tempo::config_->live;
        // built again they would fail the same way, whatever their gains
        if (!g_refused.empty() && same_but_gains(g_wanted, g_refused, recipe->gain_slots)) {
            return false;
        }
        std::shared_ptr<const ResolvedConfig> active = read_config_if_kept();
        std::shared_ptr<const RobotConfig> base;
        if (!active) base = std::make_shared<const RobotConfig>(*Tempo::config_);
        g_rebuild_in_flight = true;
        if (rebuilds_on_helper()) {
            submit_urgent([recipe = std::move(recipe), answers = g_wanted, epoch = g_live_epoch,
                           active = std::move(active), base = std::move(base)]() mutable {
                g_finished.store(
                    build_rebuild(recipe, std::move(answers), epoch, std::move(active), base)
                        .release(),
                    std::memory_order_release);
            });
            return false;
        }
        g_finished.store(
            build_rebuild(recipe, g_wanted, g_live_epoch, std::move(active), base).release(),
            std::memory_order_release);
        return land();
    }

    // reads every supplier on the loop. A setting that fails keeps its value from
    // the last installed config and says so; the others go on. Nothing here
    // throws into a robot loop.
    static bool sample() {
        if (!Tempo::config_ || !Tempo::config_->live) return false;
        const std::shared_ptr<LiveRecipe> recipe = Tempo::config_->live;
        if (g_last_good.size() != recipe->gain_slots.size()) configured();
        try {
            recipe->settings->read_into(
                g_last_good, g_wanted, g_live_failures,
                [](const std::string& setting, const std::string& reason) {
                    say_live_value_ignored((setting + ": " + reason).c_str());
                });
            bool gains_moved = false;
            for (std::size_t i = 0; i < g_wanted.size(); ++i) {
                if (recipe->gain_slots[i] != 0 && !same_bits(g_wanted[i], g_last_good[i])) {
                    g_last_good[i] = g_wanted[i];
                    gains_moved = true;
                }
            }
            // no route waits for a rebuild to take new gains, and from here
            // these win over any rebuild still to land
            if (gains_moved) g_loop_gains = recipe->gains(g_wanted);
            return hand_off();
        } catch (const std::exception& failed) {
            say_refusal(failed.what());
        } catch (...) {
            say_refusal("a live config sample failed");
        }
        return false;
    }

    // one line for each new reason a whole set of answers was refused.
    static void say_refusal(const std::string& reason) {
        if (g_refusal_said == reason) return;
        g_refusal_said = reason;
        say_live_value_ignored(g_refusal_said.c_str());
    }

    // a config was just configured: its answers are what the suppliers are
    // compared with, and what a setting that fails keeps.
    static void configured() {
        ++g_live_epoch;
        g_last_good = Tempo::config_ ? Tempo::config_->live_sampled : std::vector<double>{};
        g_wanted = g_last_good;
        g_live_failures = {};
        g_refused.clear();
        g_refusal_said.clear();
        g_loop_gains.reset();
    }

    static const FollowerGains& gains() {
        return g_loop_gains ? *g_loop_gains : Tempo::config_->gains;
    }
};

bool poll_live_config(double now_s) {
    const bool landed = LiveConfigLoop::land();
    {
        std::lock_guard lock(g_live_mutex);
        if (g_live_polled && now_s - g_last_live_poll_s < kLivePollPeriodS
            && now_s >= g_last_live_poll_s) {
            return landed;
        }
        g_live_polled = true;
        g_last_live_poll_s = now_s;
        ++g_live_poll_count;
    }
    return LiveConfigLoop::sample() || landed;
}

bool poll_live_config_now() {
    const bool landed = LiveConfigLoop::land();
    return LiveConfigLoop::sample() || landed;
}

const FollowerGains& live_follower_gains() { return LiveConfigLoop::gains(); }

bool live_rebuild_in_flight() {
    (void)LiveConfigLoop::land();
    return g_rebuild_in_flight;
}

void rebuild_live_config_on_helper_for_testing(std::optional<bool> on_helper) {
    g_rebuilds_on_helper_for_testing = on_helper;
}

bool same_route_inputs(const detail::RobotConfig& a, const detail::RobotConfig& b) {
    if (!same_planning(a, b) || !same_gains(a.gains, b.gains)
        || !same_bits(a.robot_radius_m, b.robot_radius_m)
        || a.footprint_vertices.size() != b.footprint_vertices.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.footprint_vertices.size(); ++i) {
        if (!same_bits(a.footprint_vertices[i][0], b.footprint_vertices[i][0])
            || !same_bits(a.footprint_vertices[i][1], b.footprint_vertices[i][1])) {
            return false;
        }
    }
    return true;
}

bool same_gains(const FollowerGains& a, const FollowerGains& b) {
    return same_bits(a.translation.kp, b.translation.kp)
        && same_bits(a.translation.ki, b.translation.ki)
        && same_bits(a.translation.kd, b.translation.kd)
        && same_bits(a.rotation.kp, b.rotation.kp)
        && same_bits(a.rotation.ki, b.rotation.ki)
        && same_bits(a.rotation.kd, b.rotation.kd);
}

bool same_planning(const detail::RobotConfig& a, const detail::RobotConfig& b) {
    return a.constraints == b.constraints
        && same_bits(a.default_translation_tolerance_m, b.default_translation_tolerance_m)
        && same_bits(a.default_rotation_tolerance_rad, b.default_rotation_tolerance_rad)
        && same_bits(a.obstacle_margin_m, b.obstacle_margin_m)
        && same_bits(a.max_angular_velocity_rad_s, b.max_angular_velocity_rad_s)
        && same_bits(a.max_angular_acceleration_rad_s2, b.max_angular_acceleration_rad_s2)
        && a.replan == b.replan
        && a.background_planning == b.background_planning
        && same_bits(a.follower_latency_s, b.follower_latency_s)
        && a.follower_latency_estimated == b.follower_latency_estimated
        && a.follower_latency_calibrated == b.follower_latency_calibrated
        && same_drive_and_terrain(a, b);
}

void reset_live_polling() {
    std::lock_guard lock(g_live_mutex);
    g_live_polled = false;
    g_last_live_poll_s = 0.0;
    g_live_poll_count = 0;
    g_rebuilds_on_helper_for_testing.reset();
    ++g_live_epoch;
    g_last_good.clear();
    g_wanted.clear();
    g_live_failures = {};
    g_refused.clear();
    g_refusal_said.clear();
    g_loop_gains.reset();
}

uint64_t live_poll_count() {
    std::lock_guard lock(g_live_mutex);
    return g_live_poll_count;
}

}  // namespace detail

std::optional<detail::RobotConfig> Tempo::config_;
std::function<bool()> Tempo::is_red_alliance_;
std::shared_ptr<GamePack> Tempo::pack_;
std::shared_ptr<GamePack> Tempo::installed_pack_;

std::function<bool()> detail::AllianceCheck::require(const char* caller) && {
    if (!check_) {
        throw std::invalid_argument(std::string("[Tempo] ") + caller
                                    + " needs is_red_alliance, a function answering whether the"
                                      " robot is on the red alliance; got an empty one");
    }
    return std::move(check_);
}

void Tempo::configure(const TempoConfig& config) { install(config, {}); }

void Tempo::configure(const TempoConfig& config, detail::AllianceCheck is_red_alliance) {
    install(config, std::move(is_red_alliance).require("Tempo::configure"));
}

void Tempo::install(const TempoConfig& config, std::function<bool()> is_red_alliance) {
    // resolved first: a config that is refused leaves the active one in place
    detail::RobotConfig resolved = detail::resolve(config);
    std::shared_ptr<GamePack> selected;
    if (resolved.bundled_pack) {
        selected = std::make_shared<GamePack>(GamePack::bundled(*resolved.bundled_pack));
    } else if (resolved.selected_game_pack) {
        selected = resolved.selected_game_pack;
    } else if (installed_pack_) {
        selected = installed_pack_;
    } else {
#ifdef TEMPO_HAS_WPILIB
        const auto deploy = wpilib::filesystem::GetDeployDirectory();
#else
        const auto deploy = std::filesystem::current_path() / "src/main/deploy";
#endif
        selected = std::make_shared<GamePack>(detail::load_active_pack(deploy));
    }
    // a config applied again loads the pack it loaded before: the active pack
    // stays, so the runtimes and plans built on it stay adoptable
    if (pack_ && selected != pack_ && pack_->same_content(*selected)) selected = pack_;
    config_ = std::move(resolved);
    is_red_alliance_ = std::move(is_red_alliance);
    detail::LiveConfigLoop::configured();
    detail::note_config_changed();
    // the routes built under this config start on its follower latency and
    // read the drivetrain's lag again
    native::symbols().measured_lag_forget();
    pack_ = std::move(selected);
    detail::start_planning_workers();
    detail::prebake_field(*config_, *pack_);
    detail::configured();
}

void Tempo::use_game_pack_for_testing(GamePack pack) {
    // the same pack given again keeps the active one, and what was built on it
    if (!pack_ || !pack_->same_content(pack)) {
        pack_ = std::make_shared<GamePack>(std::move(pack));
    }
    installed_pack_ = pack_;
}

GamePack Tempo::bundled_game_pack() {
    return GamePack::bundled(detail::kDefaultPack);
}

namespace detail {

namespace {
std::function<Alliance()>& fallback_slot() {
    static std::function<Alliance()> source;
    return source;
}

std::function<Alliance()>& testing_slot() {
    static std::function<Alliance()> source;
    return source;
}
}  // namespace

void alliance_fallback(std::function<Alliance()> source) {
    fallback_slot() = std::move(source);
}

const std::function<Alliance()>& alliance_fallback() {
    return fallback_slot();
}

void alliance_source_for_testing(std::function<Alliance()> source) {
    testing_slot() = std::move(source);
}

const std::function<Alliance()>& alliance_source_for_testing() {
    return testing_slot();
}

Alliance live_alliance() {
    if (testing_slot()) {
        return testing_slot()();
    }
    if (Tempo::is_ready()) {
        const BuildInputs* build = active_build_inputs();
        const std::function<bool()>& is_red_alliance =
            build ? build->is_red_alliance : Tempo::is_red_alliance_;
        if (is_red_alliance) {
            return is_red_alliance() ? Alliance::Red : Alliance::Blue;
        }
    }
    const std::function<Alliance()>& fallback = alliance_fallback();
    return fallback ? fallback() : Alliance::Blue;
}

}  // namespace detail

bool Tempo::is_ready() {
    if (const detail::BuildInputs* build = detail::active_build_inputs()) {
        return build->config != nullptr && build->pack != nullptr;
    }
    return config_.has_value() && pack_ != nullptr;
}

const detail::RobotConfig& Tempo::config() {
    const detail::BuildInputs* build = detail::active_build_inputs();
    if (build ? build->config == nullptr : !config_) {
        throw std::logic_error(kUnconfigured);
    }
    return build ? *build->config : *config_;
}

GamePack& Tempo::pack() {
    const detail::BuildInputs* build = detail::active_build_inputs();
    GamePack* pack = build ? build->pack.get() : pack_.get();
    if (pack == nullptr) {
        throw std::logic_error(kUnconfigured);
    }
    return *pack;
}

Composer Tempo::composer(const detail::Pose2d& start_pose) {
    if (!is_ready()) {
        throw std::logic_error(kUnconfigured);
    }
    return Composer::start_at(start_pose);
}

Composer Tempo::to(const detail::Pose2d& target) { return Composer::startless().to(target); }
Composer Tempo::to(const detail::Point2d& target) { return Composer::startless().to(target); }
Composer Tempo::to(double x, double y) { return Composer::startless().to(x, y); }
Composer Tempo::to(double x, double y, double heading_rad) {
    return Composer::startless().to(x, y, heading_rad);
}
Composer Tempo::to(const detail::Pose2d& target, const Bias& bias) {
    return Composer::startless().to(target, bias);
}
Composer Tempo::to(const detail::Point2d& target, const Bias& bias) {
    return Composer::startless().to(target, bias);
}
Composer Tempo::to(double x, double y, const Bias& bias) {
    return Composer::startless().to(x, y, bias);
}
Composer Tempo::to(double x, double y, double heading_rad, const Bias& bias) {
    return Composer::startless().to(x, y, heading_rad, bias);
}
Composer Tempo::to(std::function<std::optional<detail::Pose2d>()> target) {
    return Composer::startless().to(std::move(target));
}
Composer Tempo::to(std::function<std::optional<detail::Point2d>()> target) {
    return Composer::startless().to(std::move(target));
}

ExtensionRegistry& Tempo::extensions() {
    static ExtensionRegistry registry;
    return registry;
}

CommandRegistry& Tempo::commands() {
    static CommandRegistry registry{extensions()};
    return registry;
}

void Tempo::configure_drivetrain(detail::DrivetrainIo drivetrain, const TempoConfig& config,
                                 std::function<bool()> is_red_alliance) {
    if (!drivetrain.pose || !drivetrain.reset_pose || !drivetrain.drive) {
        throw std::invalid_argument("[Tempo] Tempo::configure needs a pose getter, a pose setter"
                                    " and a velocity runner; got an empty one");
    }
    if (!drivetrain.measured) {
        throw std::invalid_argument("[Tempo] Tempo::configure needs get_robot_relative_speeds, the"
                                    " drivetrain's measured robot-relative speeds; got an empty"
                                    " function");
    }
    install(config, std::move(is_red_alliance));
    // with no subsystem to give the scheduler, every start runs without it.
    detail::clear_scheduled_starts();
    detail::install_drive_io(
        [pose = std::move(drivetrain.pose), reset_pose = std::move(drivetrain.reset_pose),
         output = std::move(drivetrain.drive), measured = std::move(drivetrain.measured),
         history = std::make_shared<std::optional<detail::RobotSpeeds>>()] {
            detail::RouteIo io;
            io.pose = pose;
            io.reset_pose = reset_pose;
            io.output = output;
            io.measured = measured;
            io.last_output = history;
            io.clock = &detail::core_drive_seconds;
            return io;
        });
}

void Tempo::update() {
    detail::check_loop_priority_once();
    detail::AutoRegistry::tick(true);
    detail::update_autos();
}

void Tempo::stop() { detail::stop_autos(); }

void Tempo::reset_for_testing() {
    detail::AutoRegistry::reset_for_testing();
    detail::reset_autos_for_testing();
    detail::reset_live_polling();
    detail::forget_said_routes();
    detail::WarmSelection::reset_for_testing();
    TempoLogging::off();
    detail::RouteLog::reset_for_testing();
    detail::alliance_fallback({});
    detail::alliance_source_for_testing({});
    config_.reset();
    is_red_alliance_ = nullptr;
    detail::note_config_changed();
    pack_.reset();
    installed_pack_.reset();
    extensions().clear();
    commands().clear();
}

} // namespace tempo
