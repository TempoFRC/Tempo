#pragma once

// the one file that knows which WPILib season the adapter is being built
// against. WPILib 2027 moved the whole C++ API: geometry and kinematics from
// `frc::` to `wpi::math::`, commands from `frc2::` to `wpi::cmd::`, ntcore from
// `nt::` to `wpi::nt::`, units from `units::` to `wpi::units::`, and every
// header gained a `wpi/` prefix plus a .hpp extension.
//
// several of those changes are renames rather than moves, so a plain
// `namespace wpi = frc` alias cannot carry them: ChassisSpeeds became
// ChassisVelocities, Timer::GetFPGATimestamp became Timer::GetTimestamp, and
// DriverStation::GetAlliance moved onto MatchState with respelled enumerators.
// One more is a merge: 2026 splits the command classes (`frc2::`) from the
// composition factories (`frc2::cmd::`), 2027 puts both in `wpi::cmd::`. The
// adapter therefore spells every WPILib name through the `tempo::wpilib`
// aliases below, and outside this file only `detail/WpilibYear.h`, which detects
// the season, and the wait hint in `Setlist.h` are year-aware.
//
// Mappings verified by compiling this adapter against the real headers of both
// seasons: wpilib 2026.2.1 and org.wpilib 2027.0.0-alpha-6.
//
// the season is detected from the headers on the include path, and
// -DTEMPO_WPILIB_YEAR=2027 overrides that when detection is not wanted.
//
// A vendordep cannot inject a compile definition into a consuming robot
// project, so detection selects the names that match its installed headers.
//
// wpi/commands2/Command.hpp exists only in 2027. Without that header,
// including desktop builds without WPILib, detection defaults to 2026.
//
// the include list is the union of what the adapter needs rather than one list
// per header, so the year conditional exists once. Every project that links
// tempo_wpi already links wpilibc, the command framework and ntcore.

#include <string_view>
#include <utility>

#include "tempo/detail/WpilibYear.h"

#if TEMPO_WPILIB_YEAR >= 2027

#include <wpi/commands2/Command.hpp>
#include <wpi/commands2/CommandHelper.hpp>
#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/ParallelCommandGroup.hpp>
#include <wpi/commands2/ParallelDeadlineGroup.hpp>
#include <wpi/commands2/ParallelRaceGroup.hpp>
#include <wpi/commands2/Requirements.hpp>
#include <wpi/commands2/SequentialCommandGroup.hpp>
#include <wpi/commands2/Subsystem.hpp>
#include <wpi/commands2/WaitCommand.hpp>
#include <wpi/driverstation/Alliance.hpp>
#include <wpi/driverstation/MatchState.hpp>
#include <wpi/driverstation/RobotState.hpp>
#include <wpi/framework/RobotBase.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/geometry/Transform2d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>
#include <wpi/nt/BooleanTopic.hpp>
#include <wpi/nt/DoubleTopic.hpp>
#include <wpi/nt/IntegerTopic.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/StringArrayTopic.hpp>
#include <wpi/nt/StringTopic.hpp>
#include <wpi/nt/StructArrayTopic.hpp>
#include <wpi/nt/StructTopic.hpp>
// the chooser of autos: alpha-7 replaced SendableChooser with the tunables
// library's Selectable, which every alpha-7 robot links through the command
// framework; alpha-6 has SendableChooser alone.
#if __has_include(<wpi/tunables/Selectable.hpp>)
#include <wpi/tunables/Selectable.hpp>
#define TEMPO_WPILIB_SELECTABLE 1
#else
#include <wpi/smartdashboard/SendableChooser.hpp>
#endif
#include <wpi/system/Filesystem.hpp>
#include <wpi/system/Timer.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>

#else

#include <frc/DriverStation.h>
#include <frc/Filesystem.h>
#include <frc/RobotBase.h>
#include <frc/Timer.h>
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Rotation2d.h>
#include <frc/geometry/Transform2d.h>
#include <frc/geometry/Translation2d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/smartdashboard/SendableChooser.h>
#include <frc2/command/Command.h>
#include <frc2/command/CommandHelper.h>
#include <frc2/command/CommandPtr.h>
#include <frc2/command/CommandScheduler.h>
#include <frc2/command/Commands.h>
#include <frc2/command/ParallelCommandGroup.h>
#include <frc2/command/ParallelDeadlineGroup.h>
#include <frc2/command/ParallelRaceGroup.h>
#include <frc2/command/Requirements.h>
#include <frc2/command/SequentialCommandGroup.h>
#include <frc2/command/Subsystem.h>
#include <frc2/command/WaitCommand.h>
#include <networktables/BooleanTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/IntegerTopic.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/StringArrayTopic.h>
#include <networktables/StringTopic.h>
#include <networktables/StructArrayTopic.h>
#include <networktables/StructTopic.h>
#include <units/angle.h>
#include <units/angular_velocity.h>
#include <units/length.h>
#include <units/time.h>
#include <units/velocity.h>

#endif

namespace tempo::wpilib {

#if TEMPO_WPILIB_YEAR >= 2027

// every 2027 name keeps its leading `::`. This repo's own adapter namespace is
// `tempo::wpi`, so an unqualified `wpi::` written anywhere inside `tempo`
// resolves to that one instead of WPILib's.
using Pose2d = ::wpi::math::Pose2d;
using Rotation2d = ::wpi::math::Rotation2d;
using Transform2d = ::wpi::math::Transform2d;
using Translation2d = ::wpi::math::Translation2d;
// Keeps the 2026 spelling so adapter code compiles unchanged on both seasons.
using ChassisSpeeds = ::wpi::math::ChassisVelocities;
namespace filesystem = ::wpi::filesystem;
namespace nt = ::wpi::nt;
namespace units = ::wpi::units;
// `commands` holds the classes and `cmd` the composition factories. 2027 keeps
// both in one namespace; 2026 nests the factories one level deeper.
namespace commands = ::wpi::cmd;
namespace cmd = ::wpi::cmd;
#if defined(TEMPO_WPILIB_SELECTABLE)
template <typename T>
using Chooser = ::wpi::tunables::Selectable<T>;
#else
template <typename T>
using Chooser = ::wpi::SendableChooser<T>;
#endif

#else

using Pose2d = ::frc::Pose2d;
using Rotation2d = ::frc::Rotation2d;
using Transform2d = ::frc::Transform2d;
using Translation2d = ::frc::Translation2d;
using ChassisSpeeds = ::frc::ChassisSpeeds;
namespace filesystem = ::frc::filesystem;
namespace nt = ::nt;
namespace units = ::units;
namespace commands = ::frc2;
namespace cmd = ::frc2::cmd;
template <typename T>
using Chooser = ::frc::SendableChooser<T>;

#endif

/// seconds of robot running time from `Timer::GetTimestamp`, which reads
/// RobotController's time source. A log replay that sets that source with
/// `RobotController::SetTimeSource` times every route as the logged run did;
/// `Timer::GetFPGATimestamp` reads the hardware clock no replay controls. Java
/// reads `Timer.getTimestamp` and Python `wpilib.Timer.getTimestamp` for the
/// same reason.
inline double timestamp_seconds() {
#if TEMPO_WPILIB_YEAR >= 2027
    return ::wpi::Timer::GetTimestamp().value();
#else
    return ::frc::Timer::GetTimestamp().value();
#endif
}

/// True only when the driver station reports red. 2027 moved the accessor off
/// DriverStation onto MatchState and respelled the enumerators, so this is a
/// helper rather than a type alias. An absent alliance reads as not-red, the
/// blue-frame fallback both seasons' callers already expect.
inline bool alliance_is_red() {
#if TEMPO_WPILIB_YEAR >= 2027
    auto alliance = ::wpi::MatchState::GetAlliance();
    return alliance.has_value() && *alliance == ::wpi::Alliance::RED;
#else
    auto alliance = ::frc::DriverStation::GetAlliance();
    return alliance.has_value() && *alliance == ::frc::DriverStation::Alliance::kRed;
#endif
}

/// add `value` to `chooser` under `name`; an option already under `name` is
/// pointed at `value`. SendableChooser spells it AddOption, Selectable Add.
template <typename T>
void chooser_add(Chooser<T>& chooser, std::string_view name, T value) {
#if defined(TEMPO_WPILIB_SELECTABLE)
    chooser.Add(name, std::move(value));
#else
    chooser.AddOption(name, std::move(value));
#endif
}

/// add `value` to `chooser` under `name` and make it the default.
template <typename T>
void chooser_add_default(Chooser<T>& chooser, std::string_view name, T value) {
#if defined(TEMPO_WPILIB_SELECTABLE)
    chooser.AddDefault(name, std::move(value));
#else
    chooser.SetDefaultOption(name, std::move(value));
#endif
}

/// whether the robot is disabled. 2027 moved the accessor off DriverStation
/// onto RobotState.
inline bool robot_disabled() {
#if TEMPO_WPILIB_YEAR >= 2027
    return ::wpi::RobotState::IsDisabled();
#else
    return ::frc::DriverStation::IsDisabled();
#endif
}

/// whether this process runs on robot hardware rather than in simulation.
inline bool on_real_robot() {
#if TEMPO_WPILIB_YEAR >= 2027
    return ::wpi::RobotBase::IsReal();
#else
    return ::frc::RobotBase::IsReal();
#endif
}

/// whether this process runs on a roboRIO; a SystemCore is not one.
inline bool on_roborio() {
#if TEMPO_WPILIB_YEAR >= 2027
    return false;
#else
    const auto type = ::frc::RobotBase::GetRuntimeType();
    return type == ::frc::kRoboRIO || type == ::frc::kRoboRIO2;
#endif
}

/// the two `Command::InterruptionBehavior` enumerators, spelled for whichever
/// WPILib is on the include path.
///
/// Alpha-6 declares `kCancelSelf`; alpha-7 declares `CANCEL_SELF`.
/// TEMPO_WPILIB_YEAR is 2027 for both and cannot distinguish them.
///
/// A requires-expression detects the enumerator so consumer builds need no
/// extra flags. Both branches type-check on every 2027 release.
template <typename Behavior>
constexpr Behavior interruption_cancel_self() {
    if constexpr (requires { Behavior::kCancelSelf; }) {
        return Behavior::kCancelSelf;
    } else {
        return Behavior::CANCEL_SELF;
    }
}

template <typename Behavior>
constexpr Behavior interruption_cancel_incoming() {
    if constexpr (requires { Behavior::kCancelIncoming; }) {
        return Behavior::kCancelIncoming;
    } else {
        return Behavior::CANCEL_INCOMING;
    }
}

}  // namespace tempo::wpilib
