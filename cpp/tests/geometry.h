#pragma once

// WPILib-shaped geometry for the core-only test build. Tempo's public API
// takes any type with the WPILib C++ shape (X() and Y() in meters,
// Rotation().Radians(), chassis speeds' vx, vy and omega, each unit with
// value()), so these minimal types stand in for frc::Pose2d,
// frc::Translation2d and frc::ChassisSpeeds where no WPILib header is on the
// include path. They convert to and from the core's internal types, which the
// tests reach through tempo::detail::GeometryAccess, and keep the internal
// field names (x_m, y_m, heading_rad, vx_mps, ...) for reading results.

#include <array>
#include <cmath>
#include <optional>
#include <vector>

#include <tempo/Facade.h>
#include <tempo/RobotFootprint.h>
#include <tempo/detail/Geometry.h>

namespace tempo_test {

struct Meters {
    double v = 0.0;
    constexpr double value() const { return v; }
};

struct RadiansValue {
    double v = 0.0;
    constexpr double value() const { return v; }
};

struct MetersPerSecond {
    double v = 0.0;
    constexpr double value() const { return v; }
};

struct RadiansPerSecond {
    double v = 0.0;
    constexpr double value() const { return v; }
};

struct Rotation2d {
    double rad = 0.0;
    constexpr Rotation2d() = default;
    constexpr explicit Rotation2d(RadiansValue r) : rad(r.v) {}
    constexpr RadiansValue Radians() const { return RadiansValue{rad}; }
    double Cos() const { return std::cos(rad); }
    double Sin() const { return std::sin(rad); }
};

struct Translation2d {
    double x_m = 0.0;
    double y_m = 0.0;
    constexpr Translation2d() = default;
    constexpr Translation2d(double x, double y) : x_m(x), y_m(y) {}
    constexpr Translation2d(Meters x, Meters y) : x_m(x.v), y_m(y.v) {}
    Translation2d(const tempo::detail::Point2d& p) : x_m(p.x_m), y_m(p.y_m) {}
    operator tempo::detail::Point2d() const { return {x_m, y_m}; }
    constexpr Meters X() const { return Meters{x_m}; }
    constexpr Meters Y() const { return Meters{y_m}; }
    Meters Norm() const { return Meters{std::hypot(x_m, y_m)}; }
    Rotation2d Angle() const { return Rotation2d{RadiansValue{std::atan2(y_m, x_m)}}; }
};

struct Pose2d {
    double x_m = 0.0;
    double y_m = 0.0;
    double heading_rad = 0.0;
    constexpr Pose2d() = default;
    constexpr Pose2d(double x, double y, double heading) : x_m(x), y_m(y), heading_rad(heading) {}
    constexpr Pose2d(Meters x, Meters y, Rotation2d r) : x_m(x.v), y_m(y.v), heading_rad(r.rad) {}
    Pose2d(const tempo::detail::Pose2d& p) : x_m(p.x_m), y_m(p.y_m), heading_rad(p.heading_rad) {}
    operator tempo::detail::Pose2d() const { return {x_m, y_m, heading_rad}; }
    constexpr Meters X() const { return Meters{x_m}; }
    constexpr Meters Y() const { return Meters{y_m}; }
    constexpr Rotation2d Rotation() const { return Rotation2d{RadiansValue{heading_rad}}; }
    Pose2d RelativeTo(const Pose2d& other) const {
        return {x_m - other.x_m, y_m - other.y_m, heading_rad - other.heading_rad};
    }
    Translation2d to_point() const { return {x_m, y_m}; }
};

struct ChassisSpeeds {
    MetersPerSecond vx;
    MetersPerSecond vy;
    RadiansPerSecond omega;
    constexpr ChassisSpeeds() = default;
    constexpr ChassisSpeeds(double x, double y, double w) : vx{x}, vy{y}, omega{w} {}
    ChassisSpeeds(const tempo::detail::RobotSpeeds& s)
        : vx{s.vx_mps}, vy{s.vy_mps}, omega{s.omega_rad_ps} {}
    operator tempo::detail::RobotSpeeds() const { return {vx.v, vy.v, omega.v}; }
};

/// measured speeds that report nothing, for a test whose drivetrain measures
/// none.
inline std::optional<ChassisSpeeds> no_measured_speeds() { return std::nullopt; }

}  // namespace tempo_test

using tempo_test::ChassisSpeeds;
using tempo_test::Pose2d;
using tempo_test::Rotation2d;
using tempo_test::Translation2d;

/// the internal members a test reads, through the core's one way in.
using GA = tempo::detail::GeometryAccess;

/// a footprint's outline as the resolved config holds it.
inline std::vector<std::array<double, 2>> outline_of(const tempo::RobotFootprint& footprint) {
    std::vector<std::array<double, 2>> out;
    for (const auto& v : GA::vertices(footprint)) out.push_back({v.x_m, v.y_m});
    return out;
}

/// test points as the internal type an internal call reads.
inline std::vector<tempo::detail::Point2d> internal_points(const std::vector<Translation2d>& in) {
    return {in.begin(), in.end()};
}

/// `Tempo::configure` wired to an internal RouteIo through the WPILib-shaped
/// callbacks robot code passes, on the config already installed and with no
/// measured speeds.
template <class Io>
void drive_with(const Io& io) {
    const tempo::TempoConfig config = tempo::Tempo::config();
    tempo::Tempo::configure([read = io.pose] { return Pose2d(read()); },
                            [reset = io.reset_pose](const Pose2d& at) { reset(at); },
                            &tempo_test::no_measured_speeds,
                            [out = io.output](const ChassisSpeeds& speeds) { out(speeds); },
                            config);
}
