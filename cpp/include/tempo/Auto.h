#pragma once

#include <optional>
#include "detail/Geometry.h"

namespace tempo {

/// an autonomous routine Tempo can run: a `Setlist` or a `Composer` route.
///
/// Command-based robots call `schedule()` and the command scheduler runs the
/// auto. Robots without the command scheduler call `start()` from
/// `AutonomousInit`, `Tempo::update()` from `RobotPeriodic` and `Tempo::stop()`
/// from `DisabledInit`; an action or state machine that runs autos wraps
/// `start()` and `is_finished()`. The routine is authored the same way for both.
///
/// ```cpp
/// void Robot::AutonomousInit() { auto_.start(); }
/// void Robot::RobotPeriodic() { tempo::Tempo::update(); }
/// void Robot::DisabledInit() { tempo::Tempo::stop(); }
/// ```
class Auto {
public:
    virtual ~Auto() = default;

    /// the starting pose in the current alliance's frame, empty unless every path
    /// reaches an authored first start and all those poses are identical.
    template <detail::PoseLike P>
    std::optional<P> get_start_pose() const {
        auto pose = start_pose_value();
        return pose ? std::optional<P>(detail::make_pose<P>(*pose)) : std::nullopt;
    }

    /// the ending pose in the current alliance's frame, empty unless every path
    /// finishes its last route at the same fixed pose.
    template <detail::PoseLike P>
    std::optional<P> get_end_pose() const {
        auto pose = end_pose_value();
        return pose ? std::optional<P>(detail::make_pose<P>(*pose)) : std::nullopt;
    }

    /// schedule a fresh run with the command scheduler. Needs the WPILib
    /// adapter's `tempo::wpi::configure(...)`. `is_finished()` and `cancel()` then
    /// act on this run.
    virtual void schedule() = 0;
    /// start this auto. Without the command scheduler, any auto Tempo is
    /// running ends, interrupted, and this one starts fresh now; every
    /// `Tempo::update()` after this runs one loop of it, until it finishes.
    /// With the drivetrain bound to a subsystem through
    /// `tempo::wpi::configure(..., requirements)`, it schedules the auto's command
    /// instead, so the scheduler takes the drivetrain and the hooks' subsystems
    /// from their default commands.
    virtual void start() = 0;
    /// whether the latest run, begun by `start()` or `schedule()`, has ended:
    /// finished, cancelled or stopped, or its scheduled command is no longer
    /// scheduled. False before the first run and while it runs.
    virtual bool is_finished() const = 0;
    /// end the latest run, begun by `start()` or `schedule()`, interrupted, and
    /// cancel the command `schedule()` scheduled. Does nothing for a run that
    /// is not going.
    virtual void cancel() = 0;
    /// build ahead of the next `start()` while the robot is disabled: compile
    /// its next run and build every route's runtime, and the first plan of a
    /// route that may start first and resets odometry. Call it from the
    /// disabled loop; it does nothing while the auto runs.
    virtual void warmup() = 0;

protected:
    virtual std::optional<detail::Pose2d> start_pose_value() const { return std::nullopt; }
    virtual std::optional<detail::Pose2d> end_pose_value() const { return std::nullopt; }
    Auto() = default;
    Auto(const Auto&) = default;
    Auto(Auto&&) noexcept = default;
    Auto& operator=(const Auto&) = default;
    Auto& operator=(Auto&&) noexcept = default;
};

}  // namespace tempo
