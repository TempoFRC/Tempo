#include "tempo/MeasuredConfigs.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "tempo/Condition.h"
#include "tempo/detail/Console.h"
#ifdef TEMPO_HAS_WPILIB
#include "tempo/wpi/WpiCompat.h"
#endif

namespace tempo {
namespace {

using json = nlohmann::ordered_json;

std::mutex& override_mutex() {
    static std::mutex mutex;
    return mutex;
}

std::optional<std::filesystem::path>& saved_file_override() {
    static std::optional<std::filesystem::path> file;
    return file;
}

std::filesystem::path operating_directory() {
#ifdef TEMPO_HAS_WPILIB
    return std::filesystem::path(wpilib::filesystem::GetOperatingDirectory());
#else
    return std::filesystem::current_path();
#endif
}

std::filesystem::path deploy_file() {
#ifdef TEMPO_HAS_WPILIB
    const std::filesystem::path deploy(wpilib::filesystem::GetDeployDirectory());
#else
    const std::filesystem::path deploy = std::filesystem::current_path() / "src/main/deploy";
#endif
    return deploy / "tempo" / "calibration.json";
}

bool regular_file(const std::filesystem::path& file) {
    std::error_code ignored;
    return std::filesystem::is_regular_file(file, ignored);
}

double positive(const char* what, double value) {
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(std::string("[Tempo] a measured ") + what
                                    + " must be finite and positive; got "
                                    + detail::java_double(value));
    }
    return value;
}

// a JSON number. A string or a boolean is refused, as the core refuses it in a
// config.
double number_of(const json& value, const std::string& what) {
    if (!value.is_number()) {
        throw std::invalid_argument("[Tempo] " + what + ": expected a number");
    }
    return value.get<double>();
}

std::optional<double> number(const json& block, const char* key) {
    const auto at = block.find(key);
    if (at == block.end() || at->is_null()) return std::nullopt;
    return number_of(*at, std::string("measured.") + key);
}

// the points under `key`, each `size` numbers; none where the key is absent or
// null.
std::vector<std::vector<double>> points(const json& block, const char* key, std::size_t size,
                                        const char* shape) {
    std::vector<std::vector<double>> out;
    const auto at = block.find(key);
    if (at == block.end() || at->is_null()) return out;
    const std::string what = std::string("measured.") + key;
    if (!at->is_array()) throw std::invalid_argument("[Tempo] " + what + ": expected " + shape);
    for (const auto& point : *at) {
        if (!point.is_array() || point.size() != size) {
            throw std::invalid_argument("[Tempo] " + what + ": expected " + shape);
        }
        std::vector<double> p;
        for (const auto& x : point) p.push_back(number_of(x, what));
        out.push_back(std::move(p));
    }
    return out;
}

void put(json& out, const char* key, double value) {
    if (!std::isnan(value)) out[key] = value;
}

constexpr std::string_view kJsonLead = "[Tempo] cannot read the calibration: ";

/// the limits in `file`; a std::invalid_argument says why there are none,
/// without naming the file.
MeasuredConfigs read(const std::filesystem::path& file) {
    std::ifstream in(file, std::ios::binary);
    if (!in) throw std::invalid_argument("the file cannot be opened");
    std::ostringstream text;
    text << in.rdbuf();
    const std::string content = text.str();
    if (content.find_first_not_of(" \t\r\n") == std::string::npos) {
        throw std::invalid_argument("the file is empty");
    }
    try {
        return MeasuredConfigs::from_json(content);
    } catch (const std::invalid_argument& e) {
        std::string why = e.what();
        if (why.starts_with(kJsonLead)) why.erase(0, kJsonLead.size());
        if (why.starts_with("[Tempo] ")) why.erase(0, 8);
        throw std::invalid_argument(why);
    }
}

}  // namespace

MeasuredConfigs MeasuredConfigs::saved() {
    const std::filesystem::path file = saved_file();
    bool ignored = false;
    if (regular_file(file)) {
        try {
            return read(file);
        } catch (const std::invalid_argument& damaged) {
            // a damaged file on the robot is not worth ending the robot program for
            ignored = true;
            if (!detail::console_quiet()) {
                std::fprintf(stderr,
                             "[Tempo] ignored the saved calibration in %s: it cannot be read (%s)."
                             " Run the calibration again to replace it.\n",
                             file.string().c_str(), damaged.what());
            }
        }
    }
    bool overridden;
    {
        std::lock_guard lock(override_mutex());
        overridden = saved_file_override().has_value();
    }
    if (!overridden) {
        const std::filesystem::path deployed = deploy_file();
        if (regular_file(deployed)) return from_file(deployed);
    }
    if (!ignored && !detail::console_quiet()) {
        std::fprintf(stderr,
                     "[Tempo] no saved calibration in %s; routes plan with the configured"
                     " limits until one runs.\n",
                     file.string().c_str());
    }
    return MeasuredConfigs{};
}

MeasuredConfigs MeasuredConfigs::from_file(const std::filesystem::path& file) {
    try {
        return read(file);
    } catch (const std::invalid_argument& e) {
        // one separator throughout: the deploy copy's path is joined from parts
        // spelled with forward slashes, which Windows would print beside its own
        const std::string shown = std::filesystem::path(file).make_preferred().string();
        throw std::invalid_argument("[Tempo] cannot read " + shown + ": " + e.what());
    }
}

MeasuredConfigs MeasuredConfigs::from_json(std::string_view text) {
    json root;
    try {
        root = json::parse(text);
    } catch (const json::exception& e) {
        throw std::invalid_argument(std::string("[Tempo] cannot read the calibration: ")
                                    + e.what());
    }
    if (!root.is_object()) {
        throw std::invalid_argument("[Tempo] cannot read the calibration: not a JSON object");
    }
    const json& block = root.contains("measured") ? root.at("measured") : root;
    if (!block.is_object()) {
        throw std::invalid_argument("[Tempo] measured: expected an object");
    }
    MeasuredConfigs out;
    if (auto v = number(block, "maxVelocityMps")) out.max_velocity(*v);
    if (auto v = number(block, "maxAccelerationMps2")) out.max_acceleration(*v);
    if (auto v = number(block, "maxDecelerationMps2")) out.max_deceleration(*v);
    if (auto v = number(block, "maxAngularVelocityRadS")) out.max_angular_velocity(*v);
    if (auto v = number(block, "maxAngularAccelerationRadS2")) out.max_angular_acceleration(*v);
    if (auto v = number(block, "lagS")) out.lag(*v);
    if (auto v = number(block, "steeringLagS")) out.steering_lag(*v);
    if (auto v = number(block, "wheelRadiusM")) out.wheel_radius(*v);
    for (const auto& p : points(block, "acceleration", 2, "[speed, acceleration] pairs")) {
        out.acceleration_at(p[0], p[1]);
    }
    for (const auto& p : points(block, "turning", 3, "[speed, rate, acceleration] triples")) {
        out.turning_at(p[0], p[1], p[2]);
    }
    // the core refuses a curve that starts at no acceleration, and a config
    // built on one plans with an acceleration of zero
    const auto slowest = std::min_element(
        out.acceleration_.begin(), out.acceleration_.end(),
        [](const auto& a, const auto& b) { return a[0] < b[0]; });
    if (slowest != out.acceleration_.end() && (*slowest)[1] <= 0.0) {
        throw std::invalid_argument(
            "[Tempo] measured.acceleration: the slowest point needs a positive acceleration");
    }
    return out;
}

std::filesystem::path MeasuredConfigs::saved_file() {
    {
        std::lock_guard lock(override_mutex());
        if (saved_file_override()) return *saved_file_override();
    }
    return operating_directory() / std::filesystem::path(std::string(kSavedFile));
}

void MeasuredConfigs::saved_file_for_testing(std::optional<std::filesystem::path> file) {
    std::lock_guard lock(override_mutex());
    saved_file_override() = std::move(file);
}

MeasuredConfigs& MeasuredConfigs::max_velocity(double mps) & {
    max_velocity_mps_ = positive("top speed", mps);
    return *this;
}

MeasuredConfigs& MeasuredConfigs::max_acceleration(double mps2) & {
    max_acceleration_mps2_ = positive("acceleration", mps2);
    return *this;
}

MeasuredConfigs& MeasuredConfigs::acceleration_at(double speed_mps,
                                                  double acceleration_mps2) & {
    if (!std::isfinite(speed_mps) || speed_mps < 0.0 || !std::isfinite(acceleration_mps2)
            || acceleration_mps2 < 0.0) {
        throw std::invalid_argument(
            "[Tempo] an acceleration point needs a finite speed and acceleration, neither"
            " negative; got "
            + detail::java_double(speed_mps) + ", " + detail::java_double(acceleration_mps2));
    }
    acceleration_.push_back({speed_mps, acceleration_mps2});
    return *this;
}

MeasuredConfigs& MeasuredConfigs::max_deceleration(double mps2) & {
    max_deceleration_mps2_ = positive("deceleration", mps2);
    return *this;
}

MeasuredConfigs& MeasuredConfigs::max_angular_velocity(double rad_per_sec) & {
    max_angular_velocity_rad_s_ = positive("turn rate", rad_per_sec);
    return *this;
}

MeasuredConfigs& MeasuredConfigs::max_angular_acceleration(double rad_per_sec2) & {
    max_angular_acceleration_rad_s2_ = positive("angular acceleration", rad_per_sec2);
    return *this;
}

MeasuredConfigs& MeasuredConfigs::lag(double seconds) & {
    if (!std::isfinite(seconds) || seconds < 0.0) {
        throw std::invalid_argument("[Tempo] a measured lag must be finite and not negative; got "
                                    + detail::java_double(seconds));
    }
    lag_s_ = seconds;
    return *this;
}

MeasuredConfigs& MeasuredConfigs::steering_lag(double seconds) & {
    if (!std::isfinite(seconds) || seconds < 0.0) {
        throw std::invalid_argument(
            "[Tempo] a measured steering lag must be finite and not negative; got "
            + detail::java_double(seconds));
    }
    steering_lag_s_ = seconds;
    return *this;
}

MeasuredConfigs& MeasuredConfigs::turning_at(double speed_mps, double rate_rad_per_sec,
                                             double acceleration_rad_per_sec2) & {
    if (!std::isfinite(speed_mps) || speed_mps < 0.0 || !std::isfinite(rate_rad_per_sec)
            || rate_rad_per_sec < 0.0) {
        throw std::invalid_argument(
            "[Tempo] a turning point needs a finite speed and turn rate, neither negative; got "
            + detail::java_double(speed_mps) + ", " + detail::java_double(rate_rad_per_sec));
    }
    turning_.push_back({speed_mps, rate_rad_per_sec,
                        positive("turning acceleration", acceleration_rad_per_sec2)});
    return *this;
}

MeasuredConfigs& MeasuredConfigs::wheel_radius(double meters) {
    wheel_radius_m_ = positive("wheel radius", meters);
    return *this;
}

double MeasuredConfigs::planning_acceleration_mps2() const {
    double launch = max_acceleration_mps2_;
    if (std::isnan(launch) && !acceleration_.empty()) {
        launch = (*std::min_element(acceleration_.begin(), acceleration_.end()))[1];
    }
    if (std::isnan(launch)) return max_deceleration_mps2_;
    if (std::isnan(max_deceleration_mps2_)) return launch;
    return std::min(launch, max_deceleration_mps2_);
}

bool MeasuredConfigs::is_empty() const {
    return std::isnan(max_velocity_mps_) && std::isnan(max_acceleration_mps2_)
        && std::isnan(max_deceleration_mps2_) && std::isnan(max_angular_velocity_rad_s_)
        && std::isnan(max_angular_acceleration_rad_s2_) && std::isnan(lag_s_)
        && std::isnan(steering_lag_s_) && std::isnan(wheel_radius_m_) && acceleration_.empty() && turning_.empty();
}

std::string MeasuredConfigs::to_json() const {
    json out = json::object();
    put(out, "maxVelocityMps", max_velocity_mps_);
    put(out, "maxAccelerationMps2", max_acceleration_mps2_);
    put(out, "maxDecelerationMps2", max_deceleration_mps2_);
    put(out, "maxAngularVelocityRadS", max_angular_velocity_rad_s_);
    put(out, "maxAngularAccelerationRadS2", max_angular_acceleration_rad_s2_);
    put(out, "lagS", lag_s_);
    put(out, "steeringLagS", steering_lag_s_);
    put(out, "wheelRadiusM", wheel_radius_m_);
    if (!acceleration_.empty()) {
        json points = json::array();
        for (const auto& p : acceleration_) points.push_back({p[0], p[1]});
        out["acceleration"] = std::move(points);
    }
    if (!turning_.empty()) {
        json points = json::array();
        for (const auto& p : turning_) points.push_back({p[0], p[1], p[2]});
        out["turning"] = std::move(points);
    }
    return out.dump();
}

}  // namespace tempo
