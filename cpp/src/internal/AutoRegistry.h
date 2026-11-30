#pragma once

// the autos `TempoAutos` knows by name, the choosers built from them, and the
// pick Tempo pre-plans while the robot is disabled. Mirrors Java
// `com.tempo.internal.AutoRegistry`.
//
// A named auto registers itself as it is made: a Setlist through its
// constructor, a Composer through the start methods of `Composer::named(...)`.
// Registration by hand marks an entry as kept, so turning auto-registration
// off removes only what registered itself. A name holds one auto: the same
// auto again is ignored, and another waits for content comparison. An auto
// is known by its address, so a Setlist or
// Composer reports each move and its destruction here; a chooser that lists a
// moved auto has its option pointed at the new address.
//
// An auto made or registered under a name another auto holds waits, listed
// nowhere, until the registry is next read (names, get, all, a chooser, a
// pre-planning loop while disabled, `pre_plan`) or both autos have frozen. It
// is then compared with the holder by content and the same content is
// dropped. Different content is refused by throwing only from a call robot
// code makes before the robot is first enabled, where it is seen as the robot
// starts up. A pre-planning loop never throws, and nothing throws once the
// robot has been enabled, since that would end the robot program: the clash
// is printed once for the name,
// the waiting auto is dropped and the first auto keeps the name. A freeze
// prints a clash the same way and the auto waits for the next read or loop; an
// enabled loop compares nothing. Comparing freezes both, so an auto named before its legs are
// written is never frozen while it is still being authored. A name a chooser
// lists is kept: renaming its auto is refused.
//
// `populate` lists the autos on a chooser robot code owns, whose options are
// commands the adapter finds by name, so a move or a destruction of the auto
// changes nothing on the chooser. It compares and freezes nothing, since a named
// Composer registers before its legs are written. Tempo sets no change listener
// on such a chooser, because WPILib keeps one and it is robot code's: the
// pre-plan source reads its selection each loop.
//
// Pre-planning follows one pick: the selection of the chooser that changed
// last, or of the newest chooser, or what a `pre_plan` supplier answers. While
// the robot is disabled it warms the root that pick's `start()` will run, on
// the loop that runs that root, once per loop: on a robot whose drivetrain is
// bound to a subsystem `start()` schedules the auto's command, whose root the
// command scheduler's loop warms; otherwise `Tempo::update()` warms the root it
// runs. `schedule()` on such a robot runs that same command. The root is pinned
// in `WarmSelection`, so it never goes stale; a new pick unpins the old one,
// whose warmed state then frees as any deselected auto's does. Enabling unpins
// it, on either loop, and leaves the warmed state for the start to adopt. Only
// a Setlist or a Composer pre-plans; any other `Auto` is listed and picked
// without one.

#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "tempo/TempoAutos.h"

namespace tempo::detail {

/// the stock chooser a binding built, as the registry reaches it.
struct ChooserPort {
    /// add `routine` under `name`; called again with a name already added, it
    /// points that option at `routine`, as WPILib's `AddOption` does.
    std::function<void(const std::string&, Auto*)> add_option;
    /// add `routine` under `name` and select it unless another is picked.
    std::function<void(const std::string&, Auto*)> set_default;
    /// the chooser's current selection, or nullptr.
    std::function<Auto*()> selected;
    /// whether the chooser still exists; a destroyed one is forgotten. Empty
    /// for a chooser robot code owns, which outlives Tempo's use of it.
    std::function<bool()> alive;
};

class DirectAuto;
class RouteStep;

/// what an auto runs as a command: the auto state of a Setlist or Composer, or
/// the step of a calibration routine.
struct CommandTarget {
    std::shared_ptr<DirectAuto> direct;
    std::shared_ptr<RouteStep> step;
};

class AutoRegistry {
public:
    /// the refusals and notices every binding gives, from
    /// tests/fixtures/api/autoRegistry.json.
    static std::string duplicate_name(const std::string& name);
    static std::string duplicate_name_kept(const std::string& name);
    static const char* const kUnnamed;
    static const char* const kBlankName;
    static const char* const kDefaultNotRegistered;
    static const char* const kAutoRegisterAfterChooser;
    static std::string pre_plan_failed(const std::string& name, const std::string& reason);
    static std::string renamed_after_chooser(const std::string& name);

    /// validate an auto name before its route is constructed.
    static void require_name(const std::string& name);

    /// `routine` was made with `name`: register it unless auto-registration
    /// is off or it is already registered by hand.
    static void declared(const std::string& name, Auto& routine);
    /// `routine` has just frozen: compare it with an auto waiting on its name,
    /// or that it waits on, when that one has frozen too, printing a clash
    /// once for the name and throwing nothing.
    static void frozen(const Auto& routine);
    /// build the runtimes of every registered auto that is frozen ahead of its
    /// runs, with no plans, so a start nobody warmed adopts them: Tempo calls
    /// this as it is configured. An auto frozen later is built as it freezes.
    static void prebuild_all();
    /// a Setlist or Composer now lives at `routine`, registered or not.
    static void born(const Auto* routine) noexcept;
    /// the auto at `from` now lives at `to`.
    static void moved(const Auto* from, Auto* to) noexcept;
    /// the auto at `routine` is gone.
    static void gone(const Auto* routine) noexcept;

    static void register_auto(const std::string* name, Auto& routine);
    static void auto_register(bool enabled);
    static std::vector<std::string> names();
    static Auto* get(std::string_view name);
    static std::vector<Auto*> all();

    /// every registered auto `filter` accepts, in registration order, offered
    /// to `port` with `default_auto` set as its default when given; autos
    /// registered later are offered as they register, and `identity` names the
    /// chooser to `picked` and `options_for_testing`. The chooser becomes the
    /// pre-plan source.
    static void chooser(const void* identity, ChooserPort port, Auto* default_auto,
                        const TempoAutos::Filter& filter);
    /// list every registered auto that has a command on a chooser robot code
    /// owns, in registration order; autos registered later are listed as they
    /// register. The chooser's default stays robot code's. Compares and freezes
    /// nothing. The chooser becomes the pre-plan source. The same `identity`
    /// again adds no option.
    static void populate(const void* identity, ChooserPort port);
    /// the auto registered under `name`, or nullptr, comparing nothing.
    static Auto* holder(std::string_view name);
    /// whether `routine` is a Setlist, a Composer or a calibration routine.
    static bool has_command(const Auto* routine);
    /// what the auto registered under `name` runs as a command, freezing a
    /// Setlist or Composer. Holds no registry lock over the freeze. Throws when
    /// no such auto is registered.
    static CommandTarget command_target(std::string_view name);
    /// the chooser `identity` changed its selection: it becomes the source. A
    /// populated chooser reports no changes and is ignored.
    static void picked(const void* identity);
    /// pre-plan what `pick` answers while disabled, whatever
    /// `PlanningConfigs::warm_while_disabled` says.
    static void pre_plan(std::function<Auto*()> pick);
    static Auto* selected();

    /// one loop of pre-planning: unpin when enabled, or when the config turns
    /// warming while disabled off and the pick is a chooser's rather than a
    /// `pre_plan` supplier's; otherwise compare waiting
    /// autos, throwing a refusal as reading the registry does, follow the
    /// pick, ignoring a Setlist or Composer that has been destroyed, and on
    /// the loop that runs its
    /// start root warm and pin that root. A pick whose pre-planning failed is
    /// tried again about once a second; its notice prints once. Two different
    /// autos under one name are printed once and the first keeps the name: a
    /// loop throws nothing. A loop that
    /// warms a pick it warmed before, once that pick is pre-planned, freezes
    /// and builds ahead one of the autos registered before the first
    /// pre-planning loop.
    /// `Tempo::update()` calls this with `from_update` true, the scheduler's
    /// loop with false. On a robot that never calls `Tempo::update()`, the
    /// scheduler's loop warms the root `Tempo::update()` runs, which a
    /// drivetrain bound without its subsystem starts on.
    static void tick(bool from_update);

    /// a route or an auto of robot code's is starting, which only an enabled
    /// robot does: the robot counts as enabled once from here on. A robot whose
    /// own chooser picks its autos and that never calls `Tempo::update()` runs
    /// no pre-planning loop to see it enabled.
    static void auto_started();

    /// how the robot reads whether it is disabled; the WPILib adapter installs
    /// the DriverStation's. Without one, pre-planning never warms.
    static void install_disabled_source(std::function<bool()> disabled);

    /// whether `filter` lists `routine` under `name`.
    static bool accepts(const TempoAutos::Filter& filter, const std::string& name,
                        const Auto* routine);
    /// a filter that accepts every auto.
    static TempoAutos::Filter all_filter() { return {}; }
    /// the name `routine` is registered under, the first when there are
    /// several, or empty.
    static std::string name_of(const Auto* routine);

    /// the option names the chooser `identity` lists, in order: a test seam.
    static std::vector<std::string> options_for_testing(const void* identity);
    /// the names of the autos waiting to be compared, in order.
    static std::vector<std::string> pending_for_testing();
    /// the pick pinned for pre-planning, or nullptr: a test seam.
    static Auto* pinned_for_testing();
    /// whether the robot counts as disabled for pre-planning: a test seam.
    static void set_disabled_for_testing(std::function<bool()> disabled);
    /// whether the helper threads count as idle for a step ahead of a pick: a
    /// test seam.
    static void set_helpers_idle_for_testing(std::function<bool()> idle);
    /// the clock, in seconds, a failed pick's retry waits on: a test seam.
    static void set_clock_for_testing(std::function<double()> clock);
    /// forget every auto, chooser and pick, and turn auto-registration back on.
    static void reset_for_testing();
};

}  // namespace tempo::detail
