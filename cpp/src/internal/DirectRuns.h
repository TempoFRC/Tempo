#pragma once

// autos run without a command scheduler: `Auto::start()` begins one,
// `Tempo::update()` runs one loop of each, and `Tempo::stop()` ends them. Each
// run is a Setlist root over the same route steps the WPILib adapter runs, with
// Tempo's own groups in place of WPILib's.

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "RouteSteps.h"
#include "SetlistAccess.h"
#include "TreeAssembly.h"

namespace tempo::detail {

/// how every route a run builds reads the robot: installed by the
/// `Tempo::configure` that wires a drivetrain and by the WPILib adapter's
/// `tempo::wpi::configure`, the most recent winning.
void install_drive_io(std::function<RouteIo()> make_io);
/// whether a drive has been installed.
bool drive_io_installed();
/// the installed drive's reads and writes, made fresh; empty when no drive
/// has been installed.
std::function<RouteIo()> installed_drive_io();
/// the robot clock `Tempo::configure` gives its routes, in seconds; a test seam.
void set_drive_clock_for_testing(std::function<double()> clock);
/// the clock `Tempo::configure` gives its routes: the test clock when one is set,
/// else a steady clock, in seconds.
double core_drive_seconds();
/// the clock a run without a scheduler reads: the test clock when one is set,
/// else the installed drive's.
std::function<double()> drive_clock();

/// the parts of a tree run without a scheduler: route steps as compiled,
/// native steps through `ops`, a wait on `clock`, Tempo's own sequence,
/// parallel, race and deadline groups that follow WPILib's group rules, and
/// branches over `BranchCore`.
TreeParts<std::unique_ptr<RouteStep>> scheduler_free_parts(const CommandOps& ops,
                                                            std::function<double()> clock);

/// one auto's state for `start()`: its frozen definition, the root it runs
/// without a scheduler (kept across starts, so a warm-up compiles the next run
/// ahead of it), or the command a command-based robot schedules for it.
class DirectAuto;

/// the auto state of `definition`, a frozen Setlist. Held by the Setlist, or by
/// the Composer whose one-route Setlist it is.
std::shared_ptr<DirectAuto> make_direct_auto(
    std::shared_ptr<const SetlistAccess::Definition> definition);

/// start `target`. Bound to a drivetrain subsystem through the WPILib adapter,
/// this schedules the auto's command; otherwise every running auto ends,
/// interrupted, and a fresh run of `target` starts. Called while
/// `update_autos()` runs, it waits until that loop is over.
void start_auto(const std::shared_ptr<DirectAuto>& target);
/// make the run `schedule()` just scheduled for `target`'s definition the one
/// `auto_finished` reports on, until the next start.
void note_scheduled_auto(DirectAuto& target);
/// whether `target`'s latest run, from a start or a schedule, has ended; false
/// before its first.
bool auto_finished(const DirectAuto& target);
/// end `target`'s run, interrupted, or cancel the command its start scheduled.
/// Called while `update_autos()` runs, it waits until that loop is over.
void cancel_auto(const std::shared_ptr<DirectAuto>& target);
/// build ahead of `target`'s next start: compile the next run and its routes'
/// runtimes and first plans, or warm the command a start would schedule. Does
/// nothing while it runs.
void warmup_auto(const std::shared_ptr<DirectAuto>& target);
/// one loop of every running auto. While the robot is disabled, a run whose
/// steps do not run when disabled ends, interrupted, instead.
void update_autos();
/// end every running auto, interrupted. Called while `update_autos()` runs, it
/// waits until that loop is over.
void stop_autos();

/// how a command-based robot starts an auto: by scheduling a command made for
/// it. The WPILib adapter installs these when the drivetrain is bound to a
/// subsystem. `make` builds the command an auto keeps; the rest act on it.
struct ScheduledStarts {
    std::function<std::shared_ptr<void>(std::shared_ptr<const SetlistAccess::Definition>)> make;
    std::function<void(void*)> schedule;
    std::function<void(void*)> cancel;
    std::function<bool(void*)> is_scheduled;
    std::function<void(void*)> warmup;
    /// the root a command runs, which pre-planning pins; optional.
    std::function<WarmSelection::Root*(void*)> root;
    /// build the routes of the command's next run ahead, with no plans, and
    /// again after each run; optional.
    std::function<void(void*)> prebuild;
};
void install_scheduled_starts(ScheduledStarts starts);
/// whether `start()` schedules the auto's command rather than running it from
/// `update_autos()`.
bool starts_scheduled();
/// the frozen Setlist `target` runs.
const std::shared_ptr<const SetlistAccess::Definition>& auto_definition(const DirectAuto& target);
/// warm the root `target`'s next start runs, as `warmup_auto` does, and pin it
/// in `WarmSelection`: the scheduled command's root on a robot whose starts
/// schedule, else the root `update_autos()` runs.
void pre_plan_auto(const std::shared_ptr<DirectAuto>& target);
/// whether the pre-planning of the root `pre_plan_auto` warms for `target` is
/// complete; false while it is under way or that root was never made.
bool pre_planned_auto(const std::shared_ptr<DirectAuto>& target);
/// build the runtimes of the run `target`'s next start begins on the
/// background helper, with no plans, and again after each of its runs: a
/// registered auto.
void prebuild_auto(const std::shared_ptr<DirectAuto>& target);
/// the root `update_autos()` runs for `target`, where it is made and no run
/// of it is live, else nullptr: what pre-planning warms for a drivetrain bound
/// without its subsystem, and what the command `schedule()` runs takes over as
/// it starts.
RootRunCore* made_direct_root(DirectAuto& target);
/// the auto state made for the frozen Setlist `definition`, or nullptr.
std::shared_ptr<DirectAuto> direct_auto_of(const void* definition);
/// on the scheduler's loop of a drivetrain bound without its subsystem, make
/// the command `schedule()` runs for `target` once the root pre-planning warms
/// is made, so a schedule compiles nothing.
void prepare_scheduled_auto(const std::shared_ptr<DirectAuto>& target);
/// how the WPILib adapter lets go of the command it cached for a frozen
/// Setlist. Installed once and kept across rebinding the drive, since a
/// cached command outlives the starts that made it; a plain function, so a
/// helper thread freeing a state reads it safely as the loop installs it.
void install_root_forgetter(void (*forget)(const void*));
/// let go of the command the WPILib adapter cached for the frozen Setlist
/// `definition`, whose freeze a step ahead of a pick made and robot code has
/// since undone or freed.
void forget_scheduled_root(const void* definition);
/// start autos without a scheduler from now on.
void clear_scheduled_starts();

/// whether the robot is disabled, as `update_autos()` asks it. The WPILib
/// adapter installs the DriverStation's answer; without one the robot never
/// counts as disabled.
void set_disabled_source(std::function<bool()> disabled);
/// whether the robot is disabled, as the installed source answers it.
bool robot_disabled();

/// a run of a step that drives the drivetrain without the command scheduler,
/// such as a calibration routine: `start_step` ends every running auto and
/// step, interrupted, and initializes `step`; every `update_autos()` after it
/// executes it and ends it once it has finished. While the robot is disabled
/// an update ends it, interrupted. A start or cancel asked for while
/// `update_autos()` runs waits until that loop is over.
void start_step(const std::shared_ptr<RouteStep>& step);
/// whether `step` has been started and is no longer running, nor waiting to
/// start after the update in progress.
bool step_finished(const RouteStep& step);
/// end `step`, interrupted, if it is running.
void cancel_step(const std::shared_ptr<RouteStep>& step);
/// end the runs without a scheduler that a scheduled run of `work`, a frozen
/// Setlist or a step, replaces: those of `work`, and with `every` each one that
/// drives, which an auto with no route does not. A start of one waiting for
/// `update_autos()` to end is dropped. A step ends now, even from inside that
/// loop, since the run taking it shares its state; an auto ends as the loop
/// does.
void end_direct_runs(const void* work, bool every);
/// how the WPILib adapter ends the scheduled runs a start without the scheduler
/// replaces, told the frozen Setlist or step starting and whether it drives.
/// Installed once and kept across rebinding the drive.
void install_direct_start_watch(void (*starting)(const void* work, bool drives));

/// how a step is scheduled as a command on a command-based robot: `make`
/// wraps the step in a command of the given name that requires the
/// drivetrain, and the rest act on that command. The WPILib adapter installs
/// these.
struct StepCommands {
    std::function<std::shared_ptr<void>(std::shared_ptr<RouteStep>, const std::string&)> make;
    std::function<void(void*)> schedule;
    std::function<void(void*)> cancel;
    std::function<bool(void*)> is_scheduled;
};
void install_step_commands(StepCommands commands);
/// the installed step commands, empty without the WPILib adapter.
const std::optional<StepCommands>& step_commands();
void clear_step_commands();

/// the root `target` runs without a scheduler, or null before its first start
/// or warm-up; a test seam.
RootRunCore* direct_root_for_testing(const DirectAuto& target);

/// stop every auto and forget the installed drive, starts and disabled source.
void reset_autos_for_testing();

}  // namespace tempo::detail
