#pragma once

// WPILib adapter internals: the RouteIo that binds a route command to WPILib
// callbacks.

#include <functional>
#include <optional>
#include <utility>

#include "tempo/wpi/WpiCompat.h"

#include "tempo/wpi/Geometry.h"
#include "../../internal/RouteSteps.h"

namespace tempo::wpi::internal {

/// a RouteIo over the WPILib drive callbacks and the robot clock. A route
/// command publishes nothing on its own; what it logs is what
/// `tempo::TempoLogging` was given.
inline ::tempo::detail::RouteIo route_io(std::function<wpilib::Pose2d()> pose_getter,
                                std::function<void(const wpilib::Pose2d&)> pose_setter,
                                std::function<void(const wpilib::ChassisSpeeds&)> velocity_runner,
                                std::function<std::optional<wpilib::ChassisSpeeds>()>
                                    robot_relative_speeds = {}) {
    ::tempo::detail::RouteIo io;
    io.pose = [pose_getter = std::move(pose_getter)] {
        return ::tempo::detail::pose_of(pose_getter());
    };
    io.reset_pose = [pose_setter = std::move(pose_setter)](const ::tempo::detail::Pose2d& pose) {
        pose_setter(::tempo::detail::wpi_pose(pose));
    };
    io.output = [velocity_runner = std::move(velocity_runner)](const ::tempo::detail::RobotSpeeds& speeds) {
        velocity_runner(::tempo::detail::wpi_speeds(speeds));
    };
    io.clock = [] { return wpilib::timestamp_seconds(); };
    if (robot_relative_speeds) {
        io.measured = [speeds = std::move(robot_relative_speeds)]()
            -> std::optional<::tempo::detail::RobotSpeeds> {
            return ::tempo::detail::measured_speeds_of(speeds());
        };
    }
    return io;
}

}  // namespace tempo::wpi::internal
