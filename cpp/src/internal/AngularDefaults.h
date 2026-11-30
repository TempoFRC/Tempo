#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "Authoring.h"
#include "ResolvedFootprint.h"
#include "RouteConfig.h"
#include "tempo/TempoConfig.h"
#include "tempo/Types.h"

// the chassis angular limits a route runs under when the robot config names none.
//
// A holonomic robot's wheels turn the chassis about its center, so the fastest turn
// is the one that drives the outermost wheel at its top speed: v / r rad/s for the
// robot's Speed::Full velocity v and the drive radius r (the largest swerve module
// offset; a mecanum drive's largest |x| + |y| wheel offset; without module offsets
// the footprint's: its circumradius for swerve, its largest |x| + |y| vertex for
// mecanum, sqrt(2) times the robot radius without an outline).
//
// The angular acceleration is the chassis torque over its moment of inertia. The
// wheels push with the force that gives Speed::Full's acceleration a, within the
// drive current limit and grip, through their mean lever arm r (the swerve module
// offset, a mecanum wheel's |x| + |y|), against a uniform plate over the bumper
// outline (the drivetrain frame grown by its bumper thicknesses), or over the
// outline when the config names no frame: a r / k^2 rad/s^2 for the squared radius
// of gyration k^2. Without wheel positions the drive radius would overstate the
// lever arm, and the cap is a / r over the drive radius. A differential drive's
// turn rate follows its path's curvature and takes no default. A cap the config
// names is kept as named up to the drivetrain's ceiling, and an infinite one runs
// at that ceiling, or uncapped where the config has no drive model.
//
// tests/fixtures/api/defaultAngularLimits.json pins the arithmetic for Java, Python
// and C++. Mirrors Java com.tempo.internal.AngularDefaults.
namespace tempo::detail::angular_defaults {

/// the cap a route runs under given the one the config states and the default: a
/// positive finite statement is kept, positive infinity leaves the turn uncapped
/// (0), and anything else takes the default.
inline double effective(double stated, double derived) {
    return authoring_query({{"op", "effectiveAngular"}, {"stated", authoring_number(stated)},
        {"derived", authoring_number(derived)}}).get<double>();
}

/// {v / r, a / r}, each 0 when it is not a finite positive rate.
inline std::array<double, 2> caps(double radius_m, double velocity_mps, double acceleration_mps2) {
    return authoring_query({{"op", "angularCaps"}, {"radius", authoring_number(radius_m)},
        {"velocity", authoring_number(velocity_mps)},
        {"acceleration", authoring_number(acceleration_mps2)}}).get<std::array<double, 2>>();
}

/// the largest module offset, or `robot_radius_m` without offsets.
inline double swerve_radius_m(const std::vector<std::array<double, 2>>& module_offsets,
                              double robot_radius_m) {
    return authoring_query({{"op", "radius"}, {"kind", "swerve"}, {"moduleOffsets", module_offsets},
        {"robotRadius", robot_radius_m}}).get<double>();
}

/// the stated mecanum turn radius, else the largest |x| + |y| over the outline's
/// vertices, else sqrt(2) times the robot radius: the core's mecanum turn radius.
inline double mecanum_radius_m(std::optional<double> stated_m,
                               const std::vector<std::array<double, 2>>& vertices,
                               double robot_radius_m) {
    return authoring_query({{"op", "radius"}, {"kind", "mecanum"}, {"vertices", vertices},
        {"mecanumTurnRadius", stated_m ? authoring_number(*stated_m) : nlohmann::json(nullptr)},
        {"robotRadius", robot_radius_m}}).get<double>();
}

/// the radius the wheels of `config`'s drivetrain turn the chassis about.
inline double drive_radius_m(const detail::RobotConfig& config) {
    switch (config.drivetrain_type) {
        case DrivetrainType::Differential:
            return 0.0;
        case DrivetrainType::Mecanum: {
            std::vector<std::array<double, 2>> vertices;
            for (const Point2d& vertex : resolved_footprint_vertices(config)) {
                vertices.push_back({vertex.x_m, vertex.y_m});
            }
            const std::optional<double> stated =
                config.mecanum ? config.mecanum->turn_radius_m() : std::nullopt;
            return mecanum_radius_m(stated, vertices, config.robot_radius_m);
        }
        case DrivetrainType::Swerve:
            break;
    }
    return swerve_radius_m(config.module_offsets_m, config.robot_radius_m);
}

/// the default chassis angular acceleration (rad/s^2) for a drive of `kind` ("swerve",
/// "mecanum" or "differential") with linear acceleration `acceleration_mps2`:
/// a r / k^2 for the mean lever arm r of its wheel offsets and the bumper outline's (or
/// the outline's) squared radius of gyration, and a over the drive radius without wheel
/// offsets; 0 where that is not a finite positive rate. `frame_and_bumpers_m` is {length, width, front, back, left, right}.
inline double acceleration_radps2(const char* kind,
                                  const std::vector<std::array<double, 2>>& module_offsets,
                                  const std::vector<std::array<double, 2>>& vertices,
                                  std::optional<std::array<double, 6>> frame_and_bumpers_m,
                                  std::optional<double> mecanum_turn_radius_m,
                                  double robot_radius_m, double acceleration_mps2) {
    nlohmann::json frame = nullptr;
    nlohmann::json bumpers = nullptr;
    if (frame_and_bumpers_m) {
        const auto& f = *frame_and_bumpers_m;
        frame = nlohmann::json::array({authoring_number(f[0]), authoring_number(f[1])});
        bumpers = nlohmann::json::array({authoring_number(f[2]), authoring_number(f[3]),
            authoring_number(f[4]), authoring_number(f[5])});
    }
    return authoring_query({{"op", "angularAcceleration"}, {"kind", kind},
        {"moduleOffsets", module_offsets}, {"vertices", vertices}, {"frame", frame},
        {"bumpers", bumpers},
        {"mecanumTurnRadius", mecanum_turn_radius_m
            ? authoring_number(*mecanum_turn_radius_m) : nlohmann::json(nullptr)},
        {"robotRadius", robot_radius_m},
        {"acceleration", authoring_number(acceleration_mps2)}}).get<double>();
}

/// the turn-rate cap (rad/s) routes run under: the config's, else the default; 0 for none.
inline double velocity_radps(const detail::RobotConfig& config) {
    return config_angular(*resolved_config(config))[0];
}

/// the angular acceleration cap (rad/s^2) routes run under; 0 for none.
inline double acceleration_radps2(const detail::RobotConfig& config) {
    return config_angular(*resolved_config(config))[1];
}

}  // namespace tempo::detail::angular_defaults
