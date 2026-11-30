#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "tempo/wpi/WpiCompat.h"
#include "tempo/wpi/Warmable.h"

#include "tempo/Tempo.h"
#include "tempo/Setlist.h"

namespace tempo::wpi {

/// the WPILib side of a Setlist: binds the drivetrain Tempo drives and hands
/// out a Setlist as an ordinary WPILib command.
class Setlist {
public:
    /// a named auto registered with TempoAutos, ready for steps and drives; the
    /// same as `tempo::Setlist::named(name)`.
    ///
    /// @param name the auto's name, shown on the chooser; a blank name throws
    ///     `std::invalid_argument`
    /// @return the new, empty Setlist
    static tempo::Setlist named(std::string name) {
        return tempo::Setlist::named(std::move(name));
    }

    /// the robot's field pose.
    using PoseGetter = std::function<wpilib::Pose2d()>;
    /// resets odometry to a field pose.
    using PoseSetter = std::function<void(const wpilib::Pose2d&)>;
    /// drives the robot at robot-relative speeds.
    using VelocityRunner = std::function<void(const wpilib::ChassisSpeeds&)>;
    /// the drivetrain's measured robot-relative speeds, empty where none are measured.
    using SpeedsGetter = std::function<std::optional<wpilib::ChassisSpeeds>()>;

    /// bind the drivetrain Tempo drives, leaving the installed config as it
    /// is; `tempo::wpi::configure(...)` calls this after it installs its
    /// config. For tests that install a config and a pack of their own; robot
    /// code calls `tempo::wpi::configure(...)`. An empty callback throws
    /// `std::invalid_argument`.
    ///
    /// @param requirements the drivetrain subsystem every route requires, as WPILib
    ///     `Requirements` (`{&drive_}`); empty for robots without the command scheduler
    /// @param pose_getter returns the robot's field pose
    /// @param pose_setter resets odometry to a field pose
    /// @param velocity_runner drives the robot at robot-relative WPILib ChassisSpeeds
    static void configure(wpilib::commands::Requirements requirements, PoseGetter pose_getter,
                          PoseSetter pose_setter, VelocityRunner velocity_runner);
    /// the form above with the drivetrain's measured robot-relative speeds: a
    /// route's first command, and the first after an arrive_with hand-off,
    /// steps from that motion within the leg's limits instead of from rest. An
    /// empty function or answer, or speeds with a non-finite component, report
    /// nothing.
    ///
    /// @param requirements the drivetrain subsystem every route requires, as WPILib
    ///     `Requirements` (`{&drive_}`); empty for robots without the command scheduler
    /// @param pose_getter returns the robot's field pose
    /// @param pose_setter resets odometry to a field pose
    /// @param velocity_runner drives the robot at robot-relative WPILib ChassisSpeeds
    /// @param robot_relative_speeds returns the measured robot-relative speeds,
    ///     empty where none are measured
    static void configure(wpilib::commands::Requirements requirements, PoseGetter pose_getter,
                          PoseSetter pose_setter, VelocityRunner velocity_runner,
                          SpeedsGetter robot_relative_speeds);
    /// whether the drivetrain has been bound.
    ///
    /// @return true once `configure(...)` or `tempo::wpi::configure(...)` has run
    static bool is_configured();
    /// an ordinary WPILib command compiling a fresh root every initialize,
    /// suitable for the season's chooser (2026 `frc::SendableChooser`, 2027
    /// `wpi::SendableChooser`), e.g. `chooser.AddOption(name, cmd.get())`.
    /// The command is `Warmable`: `tempo::wpi::warmup(cmd.get())` from the
    /// disabled loop compiles its next run early and builds every route's
    /// runtime; a route that could be the first to start, on either side of a
    /// `when`, and resets odometry also takes its first plan.
    ///
    /// @param setlist the Setlist to run; this call checks and freezes it, and
    ///     throws `std::logic_error` before `tempo::wpi::configure(...)`
    /// @return a new command, named after the Setlist
    static wpilib::commands::CommandPtr command(tempo::Setlist& setlist);
    /// clear the drivetrain binding and cancel the commands this adapter
    /// scheduled, so the next test case starts unbound.
    static void reset_for_testing();
};

/// one route as an ordinary WPILib command: a teleop button's drive, or a
/// route of a command group built by hand. The route runs as a one-route auto
/// that never registers, under the name the route was given, else "Route".
/// It warms and pre-plans like `Setlist::command`.
///
/// ```cpp
/// driver.A().WhileTrue(tempo::wpi::command(Tempo::to(kBranchG)));
/// ```
///
/// @param route the route to run
/// @return a new command that runs the route
wpilib::commands::CommandPtr command(tempo::Composer& route);
/// one route as an ordinary WPILib command: a teleop button's drive, or a
/// route of a command group built by hand. The route runs as a one-route auto
/// that never registers, under the name the route was given, else "Route".
///
/// @param route the route to run
/// @return a new command that runs the route
wpilib::commands::CommandPtr command(tempo::Composer&& route);

/// a calibration auto as an ordinary WPILib command that requires the
/// drivetrain, for a team's own chooser of commands or a button: releasing a
/// `WhileTrue` button stops it. Every command made for one auto runs the same
/// routine.
///
/// ```cpp
/// frc2::CommandPtr calibrate_command_ = tempo::wpi::command(calibrate_);
/// autoChooser_.AddOption("Calibrate", calibrate_command_.get());
/// ```
///
/// @param routine the calibration auto to run
/// @return a new command, named after the routine, that requires the drivetrain
wpilib::commands::CommandPtr command(tempo::TempoCalibration::Routine& routine);

/// set Tempo up in one call, once at startup, before any route is built:
/// install `config` as `Tempo::configure(config)` does, then bind the
/// drivetrain Tempo drives. The C++ spelling of Java's `Tempo.configure(...)`;
/// pose callbacks use WPILib Pose2d and the speeds are robot-relative WPILib
/// ChassisSpeeds. The alliance comes from the DriverStation; the overload below
/// takes a function that answers it instead.
///
/// ```cpp
/// tempo::wpi::configure(
///     [this] { return GetPose(); },
///     [this](frc::Pose2d pose) { ResetPose(pose); },
///     [this] { return GetRobotRelativeSpeeds(); },
///     [this](frc::ChassisSpeeds speeds) { DriveRobotRelative(speeds); },
///     kConfig,
///     {this});
/// ```
///
/// With requirements, `Auto::start()` schedules the auto's command and every
/// route requires the subsystem. Without them, for robots without the command
/// scheduler or with no subsystem to give, autos run through `Auto::start()`
/// and `Tempo::update()`; scheduled routes hold no subsystem, so nothing
/// checks a hook against the drivetrain.
///
/// @param pose_getter returns the robot's field pose
/// @param pose_setter resets odometry to a field pose
/// @param robot_relative_speeds returns the measured robot-relative speeds, so
///     a route's first command, and the first after an arrive_with hand-off,
///     steps from that motion within the leg's limits instead of from rest. An
///     empty answer, or speeds with a non-finite component, report nothing
/// @param velocity_runner drives the robot at robot-relative WPILib ChassisSpeeds
/// @param config the robot's config, such as a `TempoConfig{}` chain
/// @param requirements the drivetrain subsystem every route requires, as WPILib
///     `Requirements` (`{this}`); empty for robots without the command scheduler
/// @throws std::invalid_argument if any callback is empty; nothing is
///     installed then
/// @throws std::runtime_error if the game pack cannot be loaded
void configure(Setlist::PoseGetter pose_getter, Setlist::PoseSetter pose_setter,
               Setlist::SpeedsGetter robot_relative_speeds,
               Setlist::VelocityRunner velocity_runner, const TempoConfig& config,
               wpilib::commands::Requirements requirements = {});

/// the same setup, reading the alliance from `is_red_alliance` instead of the
/// DriverStation: true means the robot is on red, false means blue. A route
/// written for blue is mirrored when it answers true, one written for red when
/// it answers false, and a neutral route never is. It is read as a route warms
/// and as it starts. A later `configure` without one goes back to the
/// DriverStation.
///
/// ```cpp
/// tempo::wpi::configure(pose, reset, speeds, drive, config,
///                       AllianceFlipUtil::ShouldFlip, {this});
/// ```
///
/// @param pose_getter returns the robot's field pose
/// @param pose_setter resets odometry to a field pose
/// @param robot_relative_speeds returns the measured robot-relative speeds
/// @param velocity_runner drives the robot at robot-relative WPILib ChassisSpeeds
/// @param config the robot's config, such as a `TempoConfig{}` chain
/// @param is_red_alliance answers whether the robot is on the red alliance: a
///     function, function pointer, lambda or `std::function`
/// @param requirements the drivetrain subsystem every route requires, as WPILib
///     `Requirements` (`{this}`); empty for robots without the command scheduler
/// @throws std::invalid_argument if any callback or `is_red_alliance` is null
///     or empty; nothing is installed then
/// @throws std::runtime_error if the game pack cannot be loaded
void configure(Setlist::PoseGetter pose_getter, Setlist::PoseSetter pose_setter,
               Setlist::SpeedsGetter robot_relative_speeds,
               Setlist::VelocityRunner velocity_runner, const TempoConfig& config,
               ::tempo::detail::AllianceCheck is_red_alliance,
               wpilib::commands::Requirements requirements = {});

}  // namespace tempo::wpi

namespace tempo {
namespace detail {

template <>
struct SetlistStepAdapter<wpilib::commands::CommandPtr> {
    static OpaqueRunnable convert(wpilib::commands::CommandPtr&& command);
    /// whether `command` holds no command, as a moved-from CommandPtr does.
    static bool missing(const wpilib::commands::CommandPtr& command);
};

/// a WPILib time, `units::second_t` or any time unit that converts to it, as
/// the seconds `Setlist::wait` waits.
template <typename T>
    requires std::is_convertible_v<const T&, wpilib::units::second_t>
struct SetlistDuration<T> {
    static double seconds(const T& time) { return wpilib::units::second_t{time}.value(); }
};

}  // namespace detail
}  // namespace tempo
