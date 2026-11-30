#pragma once

// WPILib adapter. Pulls in WPILib geometry through WpiCompat.h, which resolves
// the season's spelling. Not part of the core `tempo` target: build it only
// inside a robot project that links wpilibc / wpimath (see cpp/README.md,
// TEMPO_BUILD_WPILIB).

#include <cmath>
#include <string>
#include <string_view>

#include "tempo/wpi/WpiCompat.h"

#include "tempo/Types.h"
#include "tempo/detail/CoreMath.h"

namespace tempo {

/// a field pose with a fluent builder, unit helpers, and a named-pose registry
/// that round-trips through `deploy/tempo-poses.json`. C++ port of the Java
/// `com.tempo.wpi.Pose`. Immutable; builder methods return new instances.
///
/// ```cpp
/// auto p = Pose::At(3.3, 4.03).HeadingDeg(90);   // meters + degrees
/// composer.start_at(Pose::At(1.5, 6.5).ToWpi());
/// composer.to(Pose::Named("hubLeftScore").ToWpi());
/// ```
class Pose {
public:
    /// pose at (`x_meters`, `y_meters`), heading 0 rad. Chain Heading() or
    /// HeadingDeg() to rotate.
    ///
    /// @param x_meters the x coordinate, in meters
    /// @param y_meters the y coordinate, in meters
    /// @return a new Pose with heading 0
    static Pose At(double x_meters, double y_meters) { return Pose(x_meters, y_meters, 0.0); }

    /// look up a pose by name from the `deploy/tempo-poses.json` registry.
    /// Throws std::runtime_error if the name is unknown.
    ///
    /// @param name the name the pose was captured under
    /// @return the named pose
    static Pose Named(std::string_view name);

    /// save `pose` under `name` and persist to `deploy/tempo-poses.json`.
    ///
    /// @param name the name to save the pose under
    /// @param pose the field-frame pose to save
    static void Capture(std::string_view name, const wpilib::Pose2d& pose);

    // builder methods (return new Pose)

    /// a pose at the same position with the given heading.
    ///
    /// @param rad the heading, in radians
    /// @return a new Pose
    Pose Heading(double rad) const { return Pose(x_, y_, rad); }
    /// a pose at the same position with the given heading in degrees.
    ///
    /// @param angle_deg the heading, in degrees
    /// @return a new Pose
    Pose HeadingDeg(double angle_deg) const { return Pose(x_, y_, angle_deg * kDegToRad); }
    /// a pose at the same position whose heading points at `other`.
    ///
    /// @param other the pose to face
    /// @return a new Pose
    Pose Facing(const Pose& other) const {
        return Pose(x_, y_, detail::core_atan2(other.y_ - y_, other.x_ - x_));
    }

    // conversions

    /// this pose as a WPILib Pose2d.
    ///
    /// @return the WPILib pose
    wpilib::Pose2d ToWpi() const {
        return wpilib::Pose2d{wpilib::units::meter_t{x_}, wpilib::units::meter_t{y_},
                              wpilib::units::radian_t{rad_}};
    }

    /// the x coordinate, in meters.
    double X() const { return x_; }
    /// the y coordinate, in meters.
    double Y() const { return y_; }
    /// the heading, in radians.
    double HeadingRad() const { return rad_; }

private:
    Pose(double x, double y, double rad) : x_(x), y_(y), rad_(rad) {}
    static constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

    double x_;
    double y_;
    double rad_;
};

} // namespace tempo
