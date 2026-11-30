#include "tempo/detail/DriveModels.h"
#include "tempo/ModuleConfigs.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <string>

#include "internal/Authoring.h"
#include "internal/ConsoleLines.h"
#include "internal/RouteConfig.h"
#include "tempo/TempoConfig.h"

namespace tempo {
namespace detail {

namespace {
// the warnings the live config resolving on this thread has printed.
thread_local std::set<std::string>* t_live_warnings = nullptr;
// a value tuned through many speeds words a new warning each time.
constexpr std::size_t kMaxLiveWarnings = 32;
}  // namespace

LiveWarningScope::LiveWarningScope(std::set<std::string>& said) : outer_(t_live_warnings) {
    t_live_warnings = &said;
}

LiveWarningScope::~LiveWarningScope() { t_live_warnings = outer_; }

bool say_in_live_scope(const std::string& message) {
    if (t_live_warnings == nullptr) return false;
    if (t_live_warnings->insert(message).second) {
        console_err(message);
        if (t_live_warnings->size() > kMaxLiveWarnings) t_live_warnings->clear();
    }
    return true;
}

namespace {
nlohmann::json drive_model(const char* group, const DcMotor& motor, double current,
        int count, double speed, double radius, double fraction) {
    return authoring_query({{"op", "drive"}, {"group", group}, {"current", current},
        {"count", count}, {"speed", speed}, {"radius", radius}, {"fraction", fraction},
        {"motor", {{"nominalVoltage", motor.nominal_voltage_v}, {"stallTorque", motor.stall_torque_nm},
            {"stallCurrent", motor.stall_current_a}, {"freeCurrent", motor.free_current_a},
            {"freeSpeed", motor.free_speed_rad_per_s}}}});
}
}

double net_drive_wheel_torque_nm(const DcMotor& motor, double current_per_motor_a,
        int motor_count, double max_drive_speed_mps, double wheel_radius_m, double current_fraction) {
    return drive_model("", motor, current_per_motor_a, motor_count, max_drive_speed_mps,
        wheel_radius_m, current_fraction)["netTorque"].get<double>();
}

std::string drive_calibration_warning(const char* group, const DcMotor& motor,
        double current_per_motor_a, double max_drive_speed_mps, double wheel_radius_m) {
    const auto warning = drive_model(group, motor, current_per_motor_a, 1,
        max_drive_speed_mps, wheel_radius_m, 1.0)["warning"];
    return warning.is_null() ? std::string{} : warning.get<std::string>();
}

} // namespace detail

namespace {
TrajectoryConstraints resolved_speed(Speed level, const TrajectoryConstraints& c) {
    const auto result = detail::authoring_query({{"op", "speed"}, {"level", static_cast<int>(level)},
        {"constraints", {c.max_velocity_mps, c.max_acceleration_mps2, c.max_centripetal_mps2,
            c.start_velocity_mps, c.end_velocity_mps, c.max_steer_rate_radps,
            c.max_angular_velocity_rad_s, c.max_angular_acceleration_rad_s2}},
        {"physics", nullptr}, {"angular", nullptr}})["limits"];
    return {result[0].get<double>(), result[1].get<double>(), result[2].get<double>(),
        result[3].get<double>(), result[4].get<double>(), result[5].get<double>(),
        result[6].get<double>(), result[7].get<double>()};
}
}

TrajectoryConstraints speed_of(Speed level, const TrajectoryConstraints& ceiling) {
    return resolved_speed(level, ceiling);
}

TrajectoryConstraints speed_of(Speed level, const TempoConfig& config) {
    return detail::speed_of(level, detail::resolve(config));
}

TrajectoryConstraints detail::speed_of(Speed level, const RobotConfig& config) {
    return config_speed(*resolved_config(config), level);
}

double detail::ModuleModel::derive_feedforward_latency(double robot_mass_kg, int num_modules) const {
    return detail::authoring_query({{"op", "latency"},
        {"mass", detail::authoring_number(robot_mass_kg / num_modules)}, {"radius", wheel_radius_m_},
        {"speed", max_drive_speed_mps_}, {"torque", drive_motor_.stall_torque_nm * drive_motor_count_}}).get<double>();
}

double detail::DifferentialModel::derive_feedforward_latency(double robot_mass_kg) const {
    const double torque = left_.drive_motor.stall_torque_nm * left_.motor_count
                          + right_.drive_motor.stall_torque_nm * right_.motor_count;
    return detail::authoring_query({{"op", "latency"},
        {"mass", detail::authoring_number(robot_mass_kg)}, {"radius", left_.wheel_radius_m},
        {"speed", max_drive_speed_mps_}, {"torque", torque}}).get<double>();
}

} // namespace tempo
