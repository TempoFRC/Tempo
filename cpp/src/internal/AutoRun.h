#pragma once

#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "CommandOps.h"

namespace tempo::detail {

class RunHooks;

/// what one run of an auto shares across its steps: the moment it started,
/// which `Condition::match_time` counts from in every route; whether a route
/// has started yet, since only the first to start resets odometry; what the
/// next route's join test uses (whether its start heading counts, and the
/// arrival tolerance of the route that just ended); and the `run_on_failure`
/// recoveries that outlive the route that started them. Every run builds a
/// fresh one. Mirrors Java `com.tempo.wpi.AutoRun`.
///
/// recoveries run inside the auto: its owner executes them each loop after its
/// own steps and interrupts them when it is interrupted. When the auto's steps
/// finish while recoveries still run, an owner the scheduler runs directly ends
/// and hands each one to its own `RecoveryTail`, which holds only that
/// recovery's subsystems; an owner running inside a larger command, a decorator
/// included, keeps running them until they finish.
///
/// inside the auto, a step, hook or recovery that starts takes over from a
/// recovery, or a whole-run command of the route step running, that is the same
/// command or shares a subsystem with it, the way WPILib interrupts a command
/// whose subsystem a new one takes; one that does not allow interruption
/// (kCancelIncoming) refuses the newcomer instead.
class AutoRun final {
public:
    explicit AutoRun(CommandOps ops);

    /// the auto clock's origin on the robot clock, or NaN before the auto's first loop.
    double start_s() const { return start_s_; }
    /// start the auto clock at `now_s` unless it has started.
    void mark_start(double now_s);

    /// true for the first route of this run to start driving, false for every
    /// later one: the first resets odometry by its own setting and never
    /// connects, whichever route it is.
    bool starts_first_route() {
        const bool first = !route_started_;
        route_started_ = true;
        return first;
    }
    /// the number the next route to drive in this run takes, counting from 0.
    int next_step() { return steps_++; }
    /// name this run's auto `name`, as its logged state carries it.
    void set_auto_name(std::string name) { auto_name_ = std::move(name); }
    /// the name of this run's auto, empty where none was given.
    const std::string& auto_name() const { return auto_name_; }
    /// the whole-run commands of the route step running now.
    void step_hooks(RunHooks* hooks) { step_hooks_ = hooks; }
    /// the route step running `hooks` has ended.
    void release_step_hooks(const RunHooks* hooks) {
        if (step_hooks_ == hooks) step_hooks_ = nullptr;
    }
    /// whether `command` runs as a whole-run command of the route step running now.
    bool runs_step_hook(CommandHandle command) const;

    /// whether the next route's start heading is compared with the robot's
    /// before it runs: false only while the robot last drove a route that ends
    /// on a dynamic heading.
    bool compare_heading() const { return compare_heading_; }
    /// how far from the next route's start the robot may stand, meters: the
    /// arrival tolerance of the route that just ended, or NaN when no route
    /// precedes the join.
    double join_translation_tolerance_m() const { return join_translation_tolerance_m_; }
    /// the heading counterpart of `join_translation_tolerance_m`, radians.
    double join_rotation_tolerance_rad() const { return join_rotation_tolerance_rad_; }
    /// how the route that just ended flowed into the next drive: its last
    /// command's field-frame vx, vy and turn rate and its last leg's moving
    /// handover distance; empty where it ended at rest.
    const std::optional<std::array<double, 5>>& join_flow() const { return join_flow_; }
    /// a route or connecting drive ended; `static_exit_heading` is its last
    /// leg's, the tolerances are the ones its last leg accepts as arriving, and
    /// `flow` is how it ended moving into the next drive, or empty where it
    /// ended at rest.
    void route_ended(bool static_exit_heading, double translation_tolerance_m,
                     double rotation_tolerance_rad,
                     std::optional<std::array<double, 5>> flow = std::nullopt) {
        join_flow_ = flow;
        compare_heading_ = static_exit_heading;
        join_translation_tolerance_m_ = translation_tolerance_m;
        join_rotation_tolerance_rad_ = rotation_tolerance_rad;
    }
    /// the join stopped the robot while the next route's runtime was built: it
    /// no longer moves as the route before left it.
    void clear_join_flow() { join_flow_.reset(); }
    /// the join slowed the robot to `motion` (field vx, vy and turn rate) while
    /// the next route's runtime was built: the flow the join decides from moves
    /// with it, and ends once the robot is at rest.
    void slow_join_flow(const std::array<double, 3>& motion) {
        if (!join_flow_) return;
        if (std::hypot(motion[0], motion[1]) <= 1e-3) {
            join_flow_.reset();
            return;
        }
        (*join_flow_)[0] = motion[0];
        (*join_flow_)[1] = motion[1];
        (*join_flow_)[2] = motion[2];
    }
    /// a command that requires the drivetrain started: the robot is no longer
    /// where a route left it.
    void drive_command_started() {
        join_flow_.reset();
        compare_heading_ = true;
        join_translation_tolerance_m_ = std::numeric_limits<double>::quiet_NaN();
        join_rotation_tolerance_rad_ = std::numeric_limits<double>::quiet_NaN();
    }

    /// the running recovery, or whole-run command of the route step running
    /// now, that refuses to give way to `incoming`: one that is the same
    /// command or shares a requirement with it, and does not allow
    /// interruption. Null when none does.
    CommandHandle blocker(CommandHandle incoming) const;
    /// make way for `incoming`: interrupt every recovery, and every whole-run
    /// command of the route step running now, that is the same command or
    /// shares a requirement with it. Returns false, interrupting nothing, when
    /// one of them does not allow interruption.
    bool claim(CommandHandle incoming);
    /// start `recovery`; its first execute is the next loop. A recovery already
    /// running keeps running. Returns false when a running recovery refuses to
    /// give way to it.
    bool adopt(CommandHandle recovery);
    /// one loop of every running recovery; finished ones end.
    void execute();
    /// true when no recovery is running.
    bool idle() const { return running_.empty() && starting_.empty(); }
    /// one `RecoveryTail` per recovery still running, which this run no longer
    /// runs. The run is over.
    std::vector<std::unique_ptr<RecoveryTail>> hand_off();
    /// interrupt every recovery still running. The run is over.
    void end();
    /// the run is over: it starts and runs no recovery again, and a step of it
    /// that a command group starts after this does not start.
    void close() { closed_ = true; }
    bool closed() const { return closed_; }

    const CommandOps& ops() const { return ops_; }

private:
    CommandOps ops_;
    std::vector<CommandHandle> running_;
    // adopted this loop: their first execute is the next loop, as a scheduled command's is.
    std::vector<CommandHandle> starting_;
    double start_s_ = std::numeric_limits<double>::quiet_NaN();
    bool compare_heading_ = true;
    // the arrival tolerance of the route that just ended; NaN when no route
    // precedes the next join, which then uses the configured default.
    double join_translation_tolerance_m_ = std::numeric_limits<double>::quiet_NaN();
    double join_rotation_tolerance_rad_ = std::numeric_limits<double>::quiet_NaN();
    std::optional<std::array<double, 5>> join_flow_;
    bool closed_ = false;
    bool route_started_ = false;
    // routes that have started driving this run, and the auto's name.
    int steps_ = 0;
    std::string auto_name_;
    // the whole-run commands of the route step running now, or null.
    RunHooks* step_hooks_ = nullptr;
};

/// the whole-run commands one route step is running: its run_before, run and
/// run_after commands. The step starts, executes and
/// ends them itself, as a command group runs its members. While the step runs,
/// its auto's `AutoRun` consults these too, so a route hook, step or recovery
/// that starts takes over from one of them that is the same command or shares
/// a subsystem with it, unless that one does not allow interruption. Mirrors
/// Java `com.tempo.wpi.RunHooks`.
class RunHooks final {
public:
    explicit RunHooks(CommandOps ops) : ops_(std::move(ops)) {}

    bool contains(CommandHandle command) const;
    /// the running hook that is `incoming` or shares a requirement with it and refuses it.
    CommandHandle blocker(CommandHandle incoming) const;
    /// end every running hook that is `incoming` or shares a requirement with it.
    void interrupt(CommandHandle incoming);
    /// `hook`, which the caller has cleared to start and initialized, runs from
    /// the next loop.
    void started(CommandHandle hook) { started_.push_back(hook); }
    /// Make hooks started on earlier loops eligible to execute. A hook started
    /// during this loop first executes on the next loop, matching scheduled
    /// command behavior.
    void promote();
    /// one loop of every running hook; finished ones end. `stopped` says the
    /// auto has ended, and then the rest of the loop runs nothing.
    void execute(const std::function<bool()>& stopped);
    /// interrupt `hooks` that are still running.
    void end(const std::vector<CommandHandle>& hooks);
    /// interrupt every hook still running.
    void end_all();

private:
    CommandOps ops_;
    std::vector<CommandHandle> running_;
    // started this loop: their first execute is the next loop.
    std::vector<CommandHandle> started_;
};

/// a recovery still running when its auto's steps finished, scheduled on its
/// own. It requires only that recovery's subsystems, never the drivetrain, so
/// the auto releases the drive the moment its steps finish, and it answers for
/// the recovery's name, interruption behavior and whether it runs disabled. It
/// does not initialize the recovery again: the recovery carries on from where
/// the auto left it, and the tail ends when it does. Mirrors Java
/// `AutoRun.RecoveryTail`.
class RecoveryTail final {
public:
    RecoveryTail(CommandOps ops, CommandHandle recovery);

    void initialize() {}
    void execute() { execute_hook(ops_, recovery_); }
    bool is_finished() const { return ops_.is_finished(recovery_); }
    void end(bool interrupted) { ops_.end(recovery_, interrupted); }

    /// the recovery's requirement tokens, as they stood when the tail was built.
    const std::vector<const void*>& requirements() const { return requirements_; }
    /// the recovery's name, as it stood when the tail was built.
    const std::string& name() const { return name_; }
    bool runs_when_disabled() const {
        return ops_.runs_when_disabled && ops_.runs_when_disabled(recovery_);
    }
    /// whether the recovery refuses a newcomer rather than giving way to it.
    bool cancel_incoming() const {
        return ops_.cancel_incoming && ops_.cancel_incoming(recovery_);
    }
    CommandHandle recovery() const { return recovery_; }

private:
    CommandOps ops_;
    CommandHandle recovery_;
    std::vector<const void*> requirements_;
    std::string name_;
};

/// whether `incoming` would take over from `running`: the same command, or one
/// sharing a requirement with it.
bool conflicts(const CommandOps& ops, CommandHandle running, CommandHandle incoming);
/// the first of `commands` that conflicts with `incoming` and refuses it.
CommandHandle blocker_among(const CommandOps& ops, const std::vector<CommandHandle>& commands,
                            CommandHandle incoming);
/// end every one of `commands` that conflicts with `incoming`.
void interrupt_conflicting(const CommandOps& ops, std::vector<CommandHandle>& commands,
                           CommandHandle incoming);
/// the console line for a start `blocker` refused.
std::string refused_line(const CommandOps& ops, CommandHandle incoming, CommandHandle blocker);

}  // namespace tempo::detail
