#pragma once

#include <functional>
#include <memory>
#include <regex>
#include <string>
#include <string_view>
#include <vector>

#include "tempo/Auto.h"

namespace tempo {

namespace detail { class AutoRegistry; }

/// every named auto, and the pick Tempo pre-plans while the robot is disabled.
///
/// A named auto registers itself as it is made: `tempo::Setlist::named("Two Piece")`,
/// or a route written `Composer::named("Taxi").start_at(...)`. An unnamed
/// Composer never registers itself. A second auto under a name waits until
/// the registry is next read (`names`, `get`, `all`, a chooser, `pre_plan`, a
/// disabled loop); then the same content is dropped. Different content is
/// refused with `std::logic_error` by one of those calls made before Tempo
/// has seen the robot enabled. A robot loop throws nothing, and nothing throws
/// once Tempo has seen it: the clash is printed once for the name
/// and the first auto keeps the name.
/// Content compares a hook made of
/// captureless lambdas by their types and any other hook, command or check
/// by itself, so two autos built from the same code are the same only when
/// their hooks are captureless lambdas. Two autos that have both frozen are
/// compared at once, and a clash is printed on the console. A name a chooser lists is kept:
/// renaming its auto is refused. Autos may live anywhere, as members or
/// constants, and a registered auto follows itself as it is moved; it must
/// outlive the choosers that list it. The WPILib adapter's
/// `tempo::wpi::TempoAutos::chooser()` builds the season's stock chooser of
/// them.
///
/// ```cpp
/// std::shared_ptr<frc::SendableChooser<tempo::Auto*>> autos_ =
///     tempo::wpi::TempoAutos::chooser();
/// frc::SmartDashboard::PutData("Auto", autos_.get());
///
/// void Robot::AutonomousInit() {
///     if (tempo::Auto* chosen = autos_->GetSelected()) chosen->start();
/// }
/// void Robot::RobotPeriodic() { tempo::Tempo::update(); }
/// void Robot::DisabledInit() { tempo::Tempo::stop(); }
/// ```
///
/// While the robot is disabled, the auto picked on the chooser is pre-planned:
/// its route runtimes and plans are built in the background and kept up to
/// date, and picking another re-plans. The pre-planning runs on the loop that
/// runs the auto: `Tempo::update()` for a robot that starts autos, the command
/// scheduler's loop for one that schedules them. Mirrors Java
/// `com.tempo.TempoAutos`.
class TempoAutos {
public:
    /// which registered autos a chooser lists:
    /// `[](auto only) { return only.setlists().named("Comp.*"); }`.
    class Filter {
    public:
        /// Setlists, and Composers too when `composers()` is also given.
        ///
        /// @return a new Filter that also keeps Setlists
        Filter setlists() const;
        /// named Composers, and Setlists too when `setlists()` is also given.
        ///
        /// @return a new Filter that also keeps named Composers
        Filter composers() const;
        /// autos whose whole name matches the ECMAScript regular expression
        /// `regex`. An invalid expression throws `std::regex_error`.
        ///
        /// @param regex an ECMAScript regular expression the whole name must
        ///     match
        /// @return a new Filter that keeps only matching names
        Filter named(const std::string& regex) const;

    private:
        friend class detail::AutoRegistry;
        Filter() = default;

        bool setlists_ = false;
        bool composers_ = false;
        std::shared_ptr<const std::regex> named_;
    };

    /// register `routine` under its own name: a Setlist's, or the name a
    /// Composer was given with `named(...)`. Registering an auto that
    /// registered itself keeps it registered when auto-registration is turned
    /// off. An auto with no name throws `std::invalid_argument`. Java's
    /// `TempoAutos.register(auto)`; `register` is a C++ keyword.
    ///
    /// @param routine the auto to register; it must outlive the choosers that
    ///     list it
    static void register_auto(Auto& routine);
    /// register `routine` under `name`, which replaces the name it registered
    /// itself under. An unnamed Composer, or an `Auto` robot code wrote itself,
    /// registers this way.
    ///
    /// @param name the name the chooser shows and `get` finds
    /// @param routine the auto to register; it must outlive the choosers that
    ///     list it
    static void register_auto(const std::string& name, Auto& routine);
    /// whether named autos register themselves; on by default. Turning it off
    /// removes every auto that registered itself, so it may come before or
    /// after the autos are made, but before a chooser is built.
    ///
    /// @param enabled whether named autos register themselves as they are made
    static void auto_register(bool enabled);
    /// the registered names, in the order they registered.
    ///
    /// @return the registered names
    static std::vector<std::string> names();
    /// the auto registered under `name`, or nullptr.
    ///
    /// @param name the name the auto registered under
    /// @return the auto, or nullptr when no auto has that name
    static Auto* get(std::string_view name);
    /// every registered auto, in the order they registered.
    ///
    /// @return the registered autos
    static std::vector<Auto*> all();
    /// the auto picked now, which Tempo pre-plans while disabled when it is
    /// registered: the selection of the chooser picked on last, or what the
    /// `pre_plan` supplier answers. Nullptr when nothing is picked.
    ///
    /// @return the picked auto, or nullptr
    static Auto* selected();
    /// pre-plan what `pick` answers while the robot is disabled, as a Tempo
    /// chooser's pick is: for a chooser robot code builds itself,
    /// `TempoAutos::pre_plan([this] { return chooser_.GetSelected(); })`. The
    /// pick warms whatever `PlanningConfigs::warm_while_disabled` says, until
    /// a Tempo chooser is built or picked on.
    ///
    /// @param pick answers the auto picked now, or nullptr for none; read on
    ///     the disabled loop
    static void pre_plan(std::function<Auto*()> pick);
    /// forget every auto, chooser and pick, and turn auto-registration back
    /// on: a test seam.
    static void reset_for_testing();
};

}  // namespace tempo
