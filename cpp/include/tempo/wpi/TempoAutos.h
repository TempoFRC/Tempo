#pragma once

#include <functional>
#include <memory>

#include "tempo/wpi/WpiCompat.h"

#include "tempo/Auto.h"
#include "tempo/TempoAutos.h"

namespace tempo::wpi {

/// the season's stock chooser of autos: 2026 `frc::SendableChooser<tempo::Auto*>`,
/// 2027 alpha-6 `wpi::SendableChooser<tempo::Auto*>`, and from alpha-7, which
/// has no SendableChooser, the tunables library's
/// `wpi::tunables::Selectable<tempo::Auto*>`. Publish it with
/// `frc::SmartDashboard::PutData("Auto", chooser.get())` (2026),
/// `wpi::SmartDashboard::PutData("Auto", chooser.get())` (alpha-6) or
/// `wpi::tunables::Publish("Auto", *chooser)` (alpha-7).
using AutoChooser = wpilib::Chooser<tempo::Auto*>;

/// the season's stock chooser of commands, which a team fills with its own
/// autos and hands to `TempoAutos::populate`: 2026 `frc::SendableChooser`,
/// 2027 alpha-6 `wpi::SendableChooser`, from alpha-7
/// `wpi::tunables::Selectable`.
using CommandChooser = wpilib::Chooser<wpilib::commands::Command*>;

/// a stock WPILib chooser of the autos `tempo::TempoAutos` holds.
///
/// ```cpp
/// std::shared_ptr<tempo::wpi::AutoChooser> autos_ = tempo::wpi::TempoAutos::chooser();
/// frc::SmartDashboard::PutData("Auto", autos_.get());
///
/// // command-based
/// void Robot::AutonomousInit() {
///     if (tempo::Auto* chosen = autos_->GetSelected()) chosen->schedule();
/// }
/// ```
///
/// Options follow registration order, and autos registered after the chooser
/// is built join it as they register. The chooser has no default unless one
/// is given, so an empty selection runs nothing. While the robot is disabled,
/// the auto picked on the newest chooser, or on the chooser picked on last, is
/// pre-planned on the loop that runs it: `Tempo::update()` for an auto that
/// starts, the command scheduler's loop for one that is scheduled. Nothing
/// else needs wiring. The chooser comes back shared so Tempo can tell when it
/// is gone; its options point at the autos, which must outlive it. The C++
/// spelling of Java's `TempoAutos.chooser(...)`.
class TempoAutos {
public:
    /// which registered autos a chooser lists.
    using Filter = tempo::TempoAutos::Filter;

    /// a chooser of every registered auto, in the order they registered, with
    /// no default.
    ///
    /// @return a new stock WPILib chooser for robot code to publish
    static std::shared_ptr<AutoChooser> chooser();
    /// a chooser of every registered auto with `default_auto`, a registered
    /// one, selected. One that is not registered throws `std::invalid_argument`.
    ///
    /// @param default_auto the registered auto selected until another is picked
    /// @return a new stock WPILib chooser for robot code to publish
    static std::shared_ptr<AutoChooser> chooser(tempo::Auto& default_auto);
    /// a chooser of the registered autos `only` keeps, with no default:
    /// `chooser([](auto only) { return only.setlists().named("Comp.*"); })`.
    ///
    /// @param only narrows the empty Filter it is handed
    /// @return a new stock WPILib chooser for robot code to publish
    static std::shared_ptr<AutoChooser> chooser(std::function<Filter(Filter)> only);

    /// add every registered Setlist, Composer and calibration routine to a
    /// chooser of commands the robot already has, beside its other autos.
    ///
    /// ```cpp
    /// frc::SendableChooser<frc2::Command*> autos_;
    ///
    /// tempo::wpi::TempoAutos::populate(autos_);
    /// autos_.AddOption("Drive forward", driveForward_.get());
    /// frc::SmartDashboard::PutData("Auto", &autos_);
    ///
    /// frc2::Command* Robot::GetAutonomousCommand() { return autos_.GetSelected(); }
    /// ```
    ///
    /// Options follow registration order, and autos registered later join as
    /// they register. Any other `Auto` is not a command and is skipped. Nothing
    /// freezes here: an option freezes its auto when it is scheduled or
    /// composed. An option follows its auto as it moves. One whose auto cannot
    /// start, or is gone, prints why, stops the drivetrain and finishes at once.
    ///
    /// The auto picked on this chooser is pre-planned while the robot is
    /// disabled, as on `chooser()`; a pick that is not a Tempo auto plans
    /// nothing. The chooser's default and `OnChange` listener stay robot
    /// code's. Filling the same chooser again adds nothing twice.
    ///
    /// Tempo owns the commands the options point at, for the life of the
    /// program, and each chooser has its own. The chooser must outlive Tempo's use of it: Tempo keeps a
    /// reference to add later autos and to read the pick.
    ///
    /// @param chooser the robot's chooser of commands
    static void populate(CommandChooser& chooser);
};

}  // namespace tempo::wpi
