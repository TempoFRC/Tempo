#include "tempo/TempoCalibration.h"

#include <cerrno>
#include <cmath>
#include <mutex>
#include <future>
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <system_error>
#include <utility>

#if defined(_WIN32)
#include <io.h>
#else
#include <fcntl.h>
#include <unistd.h>
#endif

#include <nlohmann/json.hpp>

#include "tempo/Condition.h"
#include "tempo/Facade.h"
#include "tempo/TempoAutos.h"
#include "tempo/TempoLogging.h"
#include "tempo/detail/Console.h"
#include "tempo/detail/CoreMath.h"
#include "tempo/detail/Native.h"
#include "internal/AutoRegistry.h"
#include "internal/CalibrationAccess.h"
#include "internal/DirectRuns.h"
#include "internal/RouteConfig.h"

namespace tempo {
namespace detail {

/// what a calibration auto holds: its name, routines and options, and the
/// result of its latest run.
struct CalibrationState {
    std::string name;
    std::vector<std::string> routines;
    double space_m = TempoCalibration::kDefaultSpaceM;
    std::function<std::vector<double>()> wheels;
    bool wheels_in_meters = false;
    std::optional<std::vector<double>> turning_fractions;
    bool respect_limits = false;
    bool save_to_robot = false;
    std::mutex latest_mutex;
    std::optional<TempoCalibrationResult> latest;
};

namespace {

// 0 where `directory`'s entries reached storage, else the errno
int sync_directory(const std::filesystem::path& directory) {
#if defined(_WIN32)
    // Windows cannot open a directory to sync it
    (void) directory;
    return 0;
#else
    const int handle = ::open(directory.c_str(), O_RDONLY);
    if (handle < 0) return errno;
    const int error = ::fsync(handle) == 0 ? 0 : errno;
    ::close(handle);
    return error;
#endif
}

}  // namespace

std::string write_replacing(const std::filesystem::path& file, const std::string& text,
                            const std::function<int(const std::filesystem::path&)>& sync) {
    std::filesystem::path partial = file;
    partial += ".tmp";
    {
        struct Remove {
            const std::filesystem::path& path;
            ~Remove() {
                std::error_code ignored;
                std::filesystem::remove(path, ignored);
            }
        } remove{partial};
#if defined(_WIN32)
        std::FILE* out = _wfopen(partial.c_str(), L"wb");
#else
        std::FILE* out = std::fopen(partial.c_str(), "wb");
#endif
        if (out == nullptr) throw std::runtime_error("the file cannot be opened");
        bool written = std::fwrite(text.data(), 1, text.size(), out) == text.size()
            && std::fflush(out) == 0;
#if defined(_WIN32)
        written = written && _commit(_fileno(out)) == 0;
#else
        written = written && ::fsync(fileno(out)) == 0;
#endif
        written = (std::fclose(out) == 0) && written;
        if (!written) throw std::runtime_error("the write failed");
        std::filesystem::rename(partial, file);
    }
    const std::filesystem::path parent =
        file.has_parent_path() ? file.parent_path() : std::filesystem::path(".");
    const int error = sync ? sync(parent) : sync_directory(parent);
    // a filesystem with no directory sync answers EINVAL or ENOTSUP
    if (error == 0 || error == EINVAL || error == ENOTSUP) return {};
    return std::generic_category().message(error);
}

namespace {

using json = nlohmann::json;

/// the settings a run starts from: the configuration without its measured
/// limits, which the core reads the drive model's own limits, the stated
/// ones, the lever arm and the wheel radius from.
std::string settings(const CalibrationState& state) {
    if (!Tempo::is_ready()) {
        throw std::logic_error(
            "[Tempo] call Tempo::configure(...) before a calibration runs");
    }
    detail::RobotConfig unmeasured = Tempo::config();
    unmeasured.measured_limits.reset();
    json out;
    out["schema"] = "tempo.calibration-settings/v1";
    out["routines"] = state.routines;
    out["spaceM"] = state.space_m / 2.0;
    std::optional<std::string> refusal;
    out["config"] = json::parse(route_config_blob(unmeasured, &refusal));
    out["respectLimits"] = state.respect_limits;
    out["wheelPositions"] = state.wheels_in_meters ? "meters" : "radians";
    if (state.turning_fractions) out["turningFractions"] = *state.turning_fractions;
    if (state.save_to_robot) {
        const std::filesystem::path file = MeasuredConfigs::saved_file();
        out["saveToRobot"] = true;
        out["savedFile"] = file.string();
        std::error_code ignored;
        if (std::filesystem::is_regular_file(file, ignored)) {
            std::ifstream in(file, std::ios::binary);
            if (in) {
                out["previous"] = std::string(std::istreambuf_iterator<char>(in),
                                              std::istreambuf_iterator<char>());
            }
        }
    }
    return out.dump();
}

double number(const json& block, const char* key) {
    const auto at = block.find(key);
    return at == block.end() || at->is_null() ? std::numeric_limits<double>::quiet_NaN()
                                              : at->get<double>();
}

/// a result read from its JSON and report.
TempoCalibrationResult result_of(std::string routine, bool finished, std::string text,
                                 std::string report) {
    TempoCalibrationResult out;
    const json root = json::parse(text);
    const json m = root.contains("measured") ? root.at("measured") : json::object();
    if (m.contains("acceleration")) {
        for (const auto& p : m.at("acceleration")) {
            out.acceleration.push_back({p.at(0).get<double>(), p.at(1).get<double>()});
        }
    }
    if (m.contains("turning")) {
        for (const auto& p : m.at("turning")) {
            out.turning.push_back(
                {p.at(0).get<double>(), p.at(1).get<double>(), p.at(2).get<double>()});
        }
    }
    out.routine = std::move(routine);
    out.finished = finished;
    out.max_velocity_mps = number(m, "maxVelocityMps");
    out.max_acceleration_mps2 = number(m, "maxAccelerationMps2");
    out.max_deceleration_mps2 = number(m, "maxDecelerationMps2");
    out.max_angular_velocity_rad_s = number(m, "maxAngularVelocityRadS");
    out.max_angular_acceleration_rad_s2 = number(m, "maxAngularAccelerationRadS2");
    out.lag_s = number(m, "lagS");
    out.steering_lag_s = number(m, "steeringLagS");
    out.wheel_radius_m = number(m, "wheelRadiusM");
    if (root.contains("capped")) {
        for (const auto& key : root.at("capped")) out.capped.push_back(key.get<std::string>());
    }
    out.extrapolated_above_mps = number(root, "extrapolatedAboveMps");
    out.report = std::move(report);
    out.json = std::move(text);
    return out;
}

/// the language code the report's config line is written in.
constexpr std::uint8_t kCpp = 2;

}  // namespace

namespace {

// the work a run hands off the robot loop: building the settings and the core
// calibration, and the report, the merged file and the logged result, each
// long enough on a roboRIO to stall the loop. Each piece waits for the one
// before, so runs save in order.
std::mutex g_work_mutex;
std::shared_future<void> g_last_work;
// whether the calling thread runs a run's work, which never waits for work
// handed off before or after it
thread_local bool t_on_worker = false;

void submit(std::function<void()> work) {
    std::lock_guard lock(g_work_mutex);
    auto run = [previous = g_last_work, work = std::move(work)]() mutable {
        if (previous.valid()) previous.wait();
        // A shared future can keep its callable alive. Release the previous
        // future and keep the job's captures only for this invocation.
        previous = {};
        // a pooled std::async thread may run other work after this
        struct OnWorker {
            OnWorker() { t_on_worker = true; }
            ~OnWorker() { t_on_worker = false; }
        } on_worker;
        auto task = std::exchange(work, {});
        try {
            task();
        } catch (const std::exception& e) {
            if (!console_quiet()) std::fprintf(stderr, "%s\n", e.what());
        }
    };
    g_last_work = std::async(std::launch::async, std::move(run)).share();
}

}  // namespace

void await_calibration_work() {
    // on a run's work itself, as from a calibration logging consumer, the work
    // it would wait for includes the work running
    if (t_on_worker) return;
    std::shared_future<void> work;
    {
        std::lock_guard lock(g_work_mutex);
        work = g_last_work;
    }
    if (work.valid()) work.wait();
}

/// the core calibration a run's work makes, shared with the work that ends it.
struct MadeCalibration {
    std::atomic<void*> handle{nullptr};
    std::atomic<bool> refused{false};
    std::mutex mutex;
    std::string why;
};

/// one run of a routine on the drivetrain.
class CalibrationRun final : public RouteStep {
public:
    explicit CalibrationRun(std::shared_ptr<CalibrationState> state)
        : state_(std::move(state)) {}
    ~CalibrationRun() override = default;
    CalibrationRun(const CalibrationRun&) = delete;
    CalibrationRun& operator=(const CalibrationRun&) = delete;

    void initialize() override {
        std::function<RouteIo()> make_io = installed_drive_io();
        if (!make_io) {
            throw std::logic_error(
                "[Tempo] wire the drivetrain with Tempo::configure(...) before a calibration runs");
        }
        if (!Tempo::is_ready()) {
            throw std::logic_error(
                "[Tempo] call Tempo::configure(...) before a calibration runs");
        }
        // a command freed while it ran never reached its end, so its run ends here.
        if (made_) end(true);
        io_ = std::make_shared<const RouteIo>(make_io());
        status_ = 0;
        running_.clear();
        last_ended_.clear();
        auto made = std::make_shared<MadeCalibration>();
        made_ = made;
        // after any earlier run's save, so that the file this run merges with is current
        submit([made, state = state_] {
            try {
                const std::string text = settings(*state);
                void* handle = native::calibration_symbols().calibration_new(
                    reinterpret_cast<const uint8_t*>(text.data()),
                    static_cast<uint32_t>(text.size()));
                if (handle == nullptr) {
                    std::lock_guard lock(made->mutex);
                    made->why = std::string("[Tempo] calibration refused: ") + last_error();
                    made->refused = true;
                    return;
                }
                made->handle = handle;
            } catch (const std::exception& e) {
                std::lock_guard lock(made->mutex);
                made->why = std::string("[Tempo] calibration refused: ") + e.what();
                made->refused = true;
            }
        });
    }

    void execute() override {
        if (status_ != 0 || !made_) return;
        // robot code's callbacks can end this run, which hands the calibration
        // to the worker to free: nothing of it is read once `made_` has changed.
        const std::shared_ptr<MadeCalibration> made = made_;
        void* handle = made->handle.load();
        if (handle == nullptr) {
            // the robot holds still while the worker makes the calibration
            drive(0.0, 0.0, 0.0);
            if (made_ != made) return;
            if (made->refused.load()) {
                status_ = 2;
                std::lock_guard lock(made->mutex);
                throw std::runtime_error(made->why);
            }
            return;
        }
        // held here: a callback can start this routine again, which replaces `io_`.
        const std::shared_ptr<const RouteIo> io = io_;
        const Pose2d now = io->pose();
        if (!std::isfinite(now.x_m) || !std::isfinite(now.y_m) || !std::isfinite(now.heading_rad)) {
            drive(0.0, 0.0, 0.0);
            return;
        }
        const double pose[3] = {now.x_m, now.y_m, now.heading_rad};
        double measured[3]{};
        const double* speeds = nullptr;
        if (io->measured) {
            if (const std::optional<RobotSpeeds> reading = io->measured()) {
                measured[0] = reading->vx_mps;
                measured[1] = reading->vy_mps;
                measured[2] = reading->omega_rad_ps;
                speeds = measured;
            }
        }
        std::vector<double> wheels;
        const bool has_wheels = static_cast<bool>(state_->wheels);
        if (has_wheels) wheels = state_->wheels();
        if (made_ != made) return;
        double out[3]{};
        status_ = native::calibration_symbols().calibration_tick(
            handle, drive_clock()(), pose, speeds, has_wheels ? wheels.data() : nullptr,
            static_cast<uint32_t>(has_wheels ? wheels.size() : 0), out);
        if (status_ < 0) {
            drive(0.0, 0.0, 0.0);
            throw std::runtime_error(std::string("[Tempo] calibration failed: ") + last_error());
        }
        drive(out[0], out[1], out[2]);
        if (made_ != made) return;
        const std::string routine_now = text(handle, 2);
        if (routine_now != running_) {
            if (!running_.empty()) {
                last_ended_ = running_;
                // the texts now, while no tick runs beside them; the rest on the worker
                submit([state = state_, name = running_, json = text(handle, 0),
                        report = text(handle, 1)] { publish(*state, name, false, json, report); });
            }
            running_ = routine_now;
        }
    }

    bool is_finished() override { return status_ != 0; }

    void end(bool /*interrupted*/) override {
        std::shared_ptr<MadeCalibration> made = std::move(made_);
        made_.reset();
        // the run's end reaches the worker even where the zero command throws
        try {
            if (io_ && io_->output) drive(0.0, 0.0, 0.0);
        } catch (...) {
            if (made) finish(std::move(made));
            throw;
        }
        if (made) finish(std::move(made));
    }

private:
    /// hands a run's end to the worker.
    void finish(std::shared_ptr<MadeCalibration> made) {
        const bool stopped = status_ == 0;
        const std::string why = robot_disabled() ? "the robot was disabled" : "it was interrupted";
        const std::string name = running_.empty() ? last_ended_ : running_;
        // no tick runs after this: the worker stops, reports, saves and frees the calibration
        submit([made, state = state_, stopped, why, name] {
            void* handle = made->handle.exchange(nullptr);
            if (handle == nullptr) return;
            const auto& native = native::calibration_symbols();
            struct Release {
                void* handle;
                ~Release() { native::calibration_symbols().calibration_free(handle); }
            } release{handle};
            if (stopped) {
                native.calibration_stop(handle, reinterpret_cast<const uint8_t*>(why.data()),
                                        static_cast<uint32_t>(why.size()));
            }
            if (state->save_to_robot) save(handle, MeasuredConfigs::saved_file());
            const std::string report = text(handle, 1);
            std::fputs(report.c_str(), stdout);
            std::fflush(stdout);
            publish(*state, name, true, text(handle, 0), report);
        });
    }

    static std::string last_error() {
        const char* why = native::symbols().last_error();
        return why != nullptr ? why : "";
    }

    void drive(double vx, double vy, double omega) {
        // held for the call: the output can start this routine again, which
        // replaces `io_`.
        const std::shared_ptr<const RouteIo> io = io_;
        io->output(RobotSpeeds{vx, vy, omega});
    }

    /// tells the core whether the file was written: `failure` empty where it
    /// was, else the reason.
    static void saved(void* handle, const std::string& failure) {
        native::calibration_symbols().calibration_saved(
            handle, failure.empty() ? 1 : 0, reinterpret_cast<const uint8_t*>(failure.data()),
            static_cast<uint32_t>(failure.size()));
    }

    /// the merged result written to `file`; false where it could not be. The
    /// core's report says which.
    static bool save(void* handle, const std::filesystem::path& file) {
        std::string previous;
        bool has_previous = false;
        std::error_code ignored;
        if (std::filesystem::is_regular_file(file, ignored)) {
            std::ifstream in(file, std::ios::binary);
            if (in) {
                previous.assign(std::istreambuf_iterator<char>(in),
                                std::istreambuf_iterator<char>());
                has_previous = true;
            }
        }
        const auto merged_of = native::calibration_symbols().calibration_merged;
        const auto* bytes = has_previous ? reinterpret_cast<const uint8_t*>(previous.data())
                                         : nullptr;
        const auto count = static_cast<uint32_t>(has_previous ? previous.size() : 0);
        const int32_t length = merged_of(handle, bytes, count, nullptr, 0);
        if (length < 0) {
            const std::string why = last_error();
            saved(handle, why.empty() ? "the merged result could not be made" : why);
            return false;
        }
        std::string merged(static_cast<std::size_t>(length), '\0');
        merged_of(handle, bytes, count, reinterpret_cast<uint8_t*>(merged.data()),
                  static_cast<uint32_t>(merged.size()));
        try {
            if (file.has_parent_path()) std::filesystem::create_directories(file.parent_path());
            const std::string unsynced = write_replacing(file, merged);
            if (!unsynced.empty() && !console_quiet()) {
                std::fprintf(stderr,
                             "[Tempo] saved the calibration to %s, but its directory could not be"
                             " synced (%s); the save may not survive a power loss\n",
                             file.string().c_str(), unsynced.c_str());
            }
            saved(handle, "");
            return true;
        } catch (const std::exception& e) {
            const std::string why = e.what();
            saved(handle, why.empty() ? "the write failed" : why);
            if (!console_quiet()) {
                std::fprintf(stderr, "[Tempo] could not save the calibration to %s: %s\n",
                             file.string().c_str(), e.what());
            }
            return false;
        }
    }

    static void publish(CalibrationState& state, const std::string& routine, bool finished,
                        const std::string& json, const std::string& report) {
        TempoCalibrationResult result = result_of(routine, finished, json, report);
        {
            std::lock_guard lock(state.latest_mutex);
            state.latest = result;
        }
        const std::shared_ptr<const LogWiring> wiring = active_log_wiring();
        if (wiring->consumers.calibration) wiring->consumers.calibration(result);
    }

    /// a calibration's text: its result, report (in C++) or routine running.
    static std::string text(void* handle, std::uint8_t what) {
        const auto text_of = native::calibration_symbols().calibration_text;
        const int32_t length = text_of(handle, what, kCpp, nullptr, 0);
        if (length <= 0) return "";
        std::string out(static_cast<std::size_t>(length), '\0');
        text_of(handle, what, kCpp, reinterpret_cast<uint8_t*>(out.data()),
                static_cast<uint32_t>(out.size()));
        return out;
    }

    std::shared_ptr<CalibrationState> state_;
    std::shared_ptr<MadeCalibration> made_;
    std::shared_ptr<const RouteIo> io_;
    int32_t status_ = 0;
    std::string running_;
    std::string last_ended_;
};

std::shared_ptr<RouteStep> CalibrationAccess::step(const TempoCalibration::Routine& routine) {
    return routine.run_;
}

std::string CalibrationAccess::fingerprint(const TempoCalibration::Routine& routine) {
    const CalibrationState& state = *routine.state_;
    json out = json::array();
    out.push_back(state.name);
    out.push_back(state.routines);
    out.push_back(state.space_m);
    // a wheel position function counts by identity: two are never the same
    out.push_back(state.wheels ? static_cast<std::int64_t>(reinterpret_cast<std::intptr_t>(&state))
                               : std::int64_t{0});
    out.push_back(state.wheels_in_meters);
    out.push_back(state.turning_fractions ? json(*state.turning_fractions) : json(nullptr));
    out.push_back(state.respect_limits);
    out.push_back(state.save_to_robot);
    return "calibration" + out.dump();
}

}  // namespace detail

namespace {

/// the routines `all()` runs, in order: the straight drives first.
const std::vector<std::string> kNames = {"translation", "lag", "turning", "rotation",
                                         "wheelRadius"};

}  // namespace

TempoCalibration::Routine::Routine(std::string name, std::vector<std::string> routines)
    : state_(std::make_shared<detail::CalibrationState>()) {
    state_->name = std::move(name);
    state_->routines = std::move(routines);
    run_ = std::make_shared<detail::CalibrationRun>(state_);
    detail::AutoRegistry::born(this);
    detail::AutoRegistry::declared(state_->name, *this);
}

TempoCalibration::Routine::Routine(Routine&& other) noexcept
    : state_(std::move(other.state_)),
      run_(std::move(other.run_)),
      command_(std::move(other.command_)),
      scheduled_(other.scheduled_),
      started_(other.started_) {
    detail::AutoRegistry::born(this);
    detail::AutoRegistry::moved(&other, this);
}

TempoCalibration::Routine& TempoCalibration::Routine::operator=(Routine&& other) noexcept {
    if (this != &other) {
        detail::AutoRegistry::gone(this);
        state_ = std::move(other.state_);
        run_ = std::move(other.run_);
        command_ = std::move(other.command_);
        scheduled_ = other.scheduled_;
        started_ = other.started_;
        detail::AutoRegistry::moved(&other, this);
    }
    return *this;
}

TempoCalibration::Routine::~Routine() {
    detail::AutoRegistry::gone(this);
    try {
        if (command_) {
            const auto& commands = detail::step_commands();
            if (commands && commands->is_scheduled(command_.get())) {
                commands->cancel(command_.get());
            }
        }
        if (run_) detail::cancel_step(run_);
    } catch (...) {
    }
}

namespace {

detail::CalibrationState& authorable(const std::shared_ptr<detail::CalibrationState>& state) {
    if (!state) throw std::logic_error("[Tempo] this calibration auto was moved from");
    return *state;
}

}  // namespace

TempoCalibration::Routine& TempoCalibration::Routine::space(double meters) & {
    if (!std::isfinite(meters) || meters <= 0.0) {
        throw std::invalid_argument(
            "[Tempo] a calibration's space must be finite and positive; got "
            + detail::java_double(meters));
    }
    authorable(state_).space_m = meters;
    return *this;
}

TempoCalibration::Routine& TempoCalibration::Routine::wheel_distances(
        std::function<std::vector<double>()> meters) & {
    if (!meters) throw std::invalid_argument("[Tempo] wheel_distances needs a function");
    auto& state = authorable(state_);
    state.wheels = std::move(meters);
    state.wheels_in_meters = true;
    return *this;
}

TempoCalibration::Routine& TempoCalibration::Routine::wheel_positions(
        std::function<std::vector<double>()> radians) & {
    if (!radians) throw std::invalid_argument("[Tempo] wheel_positions needs a function");
    auto& state = authorable(state_);
    state.wheels = std::move(radians);
    state.wheels_in_meters = false;
    return *this;
}

TempoCalibration::Routine& TempoCalibration::Routine::turning_fractions(
        std::vector<double> fractions) & {
    for (double f : fractions) {
        if (!(f > 0.0 && f <= 1.0)) {
            throw std::invalid_argument("[Tempo] turning fractions must be in (0, 1]; got "
                                        + detail::java_double(f));
        }
    }
    auto& state = authorable(state_);
    if (fractions.empty()) {
        state.turning_fractions.reset();
    } else {
        state.turning_fractions = std::move(fractions);
    }
    return *this;
}

TempoCalibration::Routine& TempoCalibration::Routine::save_to_robot(bool enabled) & {
    authorable(state_).save_to_robot = enabled;
    return *this;
}

TempoCalibration::Routine& TempoCalibration::Routine::respect_limits(bool enabled) & {
    authorable(state_).respect_limits = enabled;
    return *this;
}

const std::string& TempoCalibration::Routine::name() const {
    return authorable(state_).name;
}

std::optional<TempoCalibrationResult> TempoCalibration::Routine::result() const {
    auto& state = authorable(state_);
    detail::await_calibration_work();
    std::lock_guard lock(state.latest_mutex);
    return state.latest;
}

void TempoCalibration::Routine::schedule() {
    const auto& commands = detail::step_commands();
    if (!commands) {
        throw std::logic_error(
            "[Tempo] tempo::wpi::configure(...) must be called before a calibration is scheduled");
    }
    detail::end_direct_runs(run_.get(), false);
    if (!command_) command_ = commands->make(run_, name());
    scheduled_ = true;
    started_ = true;
    commands->schedule(command_.get());
}

void TempoCalibration::Routine::start() {
    if (detail::starts_scheduled()) {
        schedule();
        return;
    }
    scheduled_ = false;
    started_ = true;
    detail::start_step(run_);
}

bool TempoCalibration::Routine::is_finished() const {
    if (!started_) return false;
    if (!scheduled_) return detail::step_finished(*run_);
    const auto& commands = detail::step_commands();
    return !command_ || !commands || !commands->is_scheduled(command_.get());
}

void TempoCalibration::Routine::cancel() {
    if (scheduled_) {
        const auto& commands = detail::step_commands();
        if (command_ && commands && commands->is_scheduled(command_.get())) {
            commands->cancel(command_.get());
        }
        return;
    }
    detail::cancel_step(run_);
}

TempoCalibration::Routine TempoCalibration::all() {
    return Routine("Tempo Calibration: All", kNames);
}

TempoCalibration::Routine TempoCalibration::translation() {
    return Routine("Tempo Calibration: Translation", {"translation"});
}

TempoCalibration::Routine TempoCalibration::lag() {
    return Routine("Tempo Calibration: Command Lag", {"lag"});
}

TempoCalibration::Routine TempoCalibration::turning() {
    return Routine("Tempo Calibration: Turning", {"turning"});
}

TempoCalibration::Routine TempoCalibration::rotation() {
    return Routine("Tempo Calibration: Rotation", {"rotation"});
}

TempoCalibration::Routine TempoCalibration::top_speed() {
    return Routine("Tempo Calibration: Top Speed", {"topSpeed"});
}

TempoCalibration::Routine TempoCalibration::wheel_radius() {
    return Routine("Tempo Calibration: Wheel Radius", {"wheelRadius"});
}

}  // namespace tempo
