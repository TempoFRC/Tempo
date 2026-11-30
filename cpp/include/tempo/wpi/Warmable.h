#pragma once

#include <optional>

#include "tempo/wpi/WpiCompat.h"

namespace tempo::wpi {

/// how a warmed auto's pre-planning stands while the robot is disabled. A
/// warm-up plans a route's first leg, where the route starts at its authored
/// start, and every later leg whose start the route fixes: a leg that starts
/// where the leg before it ends, with that end's authored heading and the speed
/// the route carries through the junction. An auto the robot then drives as
/// authored plans none of those legs once it runs. Legs whose start is known
/// only as the auto runs, such as the first leg after a connecting drive or a
/// leg after one that turns with a live aim, still plan as they start. The C++
/// spelling of Java's `com.tempo.wpi.WarmProgress`.
struct WarmProgress {
    /// the plans the warm-up asked for that have finished, including any that
    /// found no route
    int plans_landed = 0;
    /// the plans the warm-up asked for
    int plans_asked = 0;
    /// whether pre-planning has finished: every runtime is built, every plan
    /// it asks for has been asked for, and each has landed
    bool ready = false;

    bool operator==(const WarmProgress&) const = default;
};

/// a command that can build its startup work, route runtimes, first plans and
/// the plans of the later legs whose start the route fixes, while the robot is
/// disabled, so the first enabled loop does not pay for it and an auto driven
/// as authored plans nothing as it runs.
/// `tempo::TempoCommand` and the command `tempo::wpi::Setlist::command()`
/// returns are warmable. The C++ spelling of Java's `com.tempo.wpi.Warmable`.
class Warmable {
public:
    virtual ~Warmable() = default;

    /// build what the next run needs, on a background thread: a call starts the
    /// work, or takes in what it finished, and returns. Does nothing once warm;
    /// a runtime resolved for an alliance that has since changed is rebuilt.
    /// Ignored while the command runs, scheduled or inside a larger command. A
    /// command robot code stops warming, such as an auto deselected on the
    /// chooser, frees what its warm-up built once 50 disabled loops have warmed
    /// other commands and not it, and builds it again when it is warmed again;
    /// one auto starting frees the others'.
    virtual void Warmup() = 0;

    /// how this command's pre-planning stands: the plans its warm-up asked
    /// for, how many have landed, and whether it has finished. A robot program
    /// can show it while disabled, for example as a dashboard indicator that
    /// the selected auto is ready to run without planning. Read it on the loop
    /// that calls `Warmup()`.
    ///
    /// @return the progress; all zero and not ready before a warm-up has built
    ///     its runtimes
    virtual WarmProgress warm_progress() const { return {}; }

protected:
    Warmable() = default;
    Warmable(const Warmable&) = default;
    Warmable(Warmable&&) = default;
    Warmable& operator=(const Warmable&) = default;
    Warmable& operator=(Warmable&&) = default;
};

/// warm `command` when it is warmable, as the robot's disabled loop does for
/// the selected auto: `tempo::wpi::warmup(chooser.GetSelected())`. Returns
/// whether it was; any other command, and null, is left alone. A decorator
/// such as `WithName` or `WithTimeout` wraps the command in one that is not
/// warmable, so the chooser holds the Setlist's own command, which already
/// carries the Setlist's name.
///
/// @param command the command to warm, or null
/// @return whether `command` was warmable and was warmed
bool warmup(wpilib::commands::Command* command);

/// how `command`'s pre-planning stands when it is warmable, as
/// `Warmable::warm_progress`; empty for any other command, and for null.
///
/// @param command the command to read, or null
/// @return the progress, or empty when `command` is not warmable
std::optional<WarmProgress> warm_progress(wpilib::commands::Command* command);

}  // namespace tempo::wpi
