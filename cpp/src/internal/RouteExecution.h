#pragma once

#include <functional>
#include <string>
#include <vector>

#include "tempo/TempoAuto.h"
#include "AutoRun.h"
#include "CommandOps.h"
#include "../wpi/internal/SegmentFailureWatchdog.h"

namespace tempo::detail {

/// how a route runs its hook commands. A route Tempo built runs them inline
/// and requires their subsystems; one built by hand cannot see its hooks when
/// it is built, so it schedules them on their own through `scheduler`. Either
/// way a hook or recovery that needs one of `held`, the requirement tokens the
/// route command itself holds, is skipped with a console line. Scheduled on its
/// own, one is also skipped when another scheduled command holds one of its
/// subsystems: that command may be an auto the route command runs in, which the
/// schedule would cancel. `owner` is the route command as the scheduler knows
/// it. A subsystem's default command gives way, and so does a hook or recovery
/// that a route built by hand scheduled, from the scheduler starting it until
/// it ends: those take over from one another as WPILib would, across routes too.
struct HookPolicy {
    bool inline_hooks = true;
    std::vector<const void*> held{drive_requirement_token()};
    SchedulerPort scheduler;
    CommandHandle owner = nullptr;
};

/// one run of a route's hooks and completion policy, shared by Composer and
/// Setlist routes. Run inline, hook commands run as part of the route, the way
/// a command group runs its members: this initializes, executes and ends them
/// through `CommandOps` and never schedules them, so a hook cannot interrupt
/// the route or the auto around it, and `run_on_failure` recoveries go to
/// `run`, which outlives the route. Scheduled, hooks and recoveries go to the
/// scheduler on their own once the tick is over, in the order the route fired
/// them, so no schedule lands in the middle of a tick. A hook ends with its
/// route: one requested on the loop the route finishes still starts, and the
/// route cancels it as it ends. A recovery outlives the route. A route that ends
/// while one of its ticks is on the stack does nothing more on that tick but
/// end what it starts. Mirrors Java `com.tempo.wpi.TempoCommand`.
class RouteExecution final {
public:
    using Output = std::function<void(const detail::RobotSpeeds&)>;

    /// `run` receives the recoveries this route starts. With `anchor_clock`,
    /// `match_time` counts from `run.start_s()` rather than the route's first
    /// tick; `route_start_s` is the robot-clock time the route's tick clock
    /// starts from.
    RouteExecution(CommandOps ops, AutoRun& run, bool anchor_clock, double route_start_s,
                   HookPolicy hooks = {});

    detail::RobotSpeeds tick(TempoAuto& route, const detail::Pose2d& pose, double now_s, const Output& output);
    /// the route is over: report skipped legs not yet reported, cancel it, end
    /// every hook still running, and stop the chassis, unless the route ended
    /// moving into the next drive, which takes it over. Called while a tick of
    /// this route is on the stack, the rest of that tick schedules nothing.
    void end(TempoAuto& route, const Output& output);
    /// what the route left the robot doing as it ended moving into the next
    /// drive, its last command's field-frame vx, vy and turn rate and its last
    /// leg's moving handover distance; empty where it ended at rest or runs.
    const std::optional<std::array<double, 5>>& flow_left() const { return flow_left_; }
    /// the route was interrupted: it hands the drivetrain to nothing, and stops.
    void drop_flow() { flow_left_.reset(); }

    /// call `listener` each time a leg of this run fails: the stall-or-deadline
    /// watchdog fires, the core fires a leg's fail case, or a leg is skipped or
    /// ends outside its arrival tolerance.
    void on_leg_failure(std::function<void()> listener) { leg_failure_ = std::move(listener); }
    /// a start (`end` false) or an end the core decided for a command another
    /// step runs.
    using StepSink = std::function<void(CommandHandle, bool end)>;
    /// hand the core's starts and ends of `owned`, a Setlist run's own state
    /// triggers and run_while commands, to `sink`: the run's step runs them
    /// across its connecting drive and its route.
    void step_hooks(std::vector<CommandHandle> owned, StepSink sink) {
        step_owned_ = std::move(owned);
        step_sink_ = std::move(sink);
    }
    /// call `listener` with each hook and recovery this route starts.
    void on_command_started(std::function<void(CommandHandle)> listener) {
        command_started_ = std::move(listener);
    }
    /// whether `hook` runs as one of this route's hooks, or as a whole-run
    /// command of the route step this route belongs to.
    bool runs_hook(CommandHandle hook) const { return hook_running(hook); }
    /// the running hook of this route that refuses to give way to `incoming`, or null.
    CommandHandle hook_blocker_for(CommandHandle incoming) const {
        return hooks_.inline_hooks ? hook_blocker(incoming) : nullptr;
    }
    /// interrupt this route's hooks that are `incoming` or share a requirement with it.
    void claim_hooks_for(CommandHandle incoming) {
        if (hooks_.inline_hooks) claim_hooks(incoming);
    }
    /// the run failed before it drove, on leg `recovery`'s owner: start the
    /// leg's `run_on_failure` recovery, when there is one, as a failed leg's
    /// starts, and tell the leg-failure listener.
    void fail_start(CommandHandle recovery);
    /// with a leg-failure listener, tell it about each leg the core has
    /// skipped or ended outside its arrival tolerance since the last look. The
    /// route checks once more as it finishes, while its hooks still run, so a
    /// recovery that starts then meets them.
    void check_leg_failures(const TempoAuto& route);
    /// with a fault latched on `route`, print its line and, unless the route
    /// was `interrupted` or its last leg was over, fail its drive: a leg failure
    /// the core fired on the faulted tick starts its recovery, a leg the fault
    /// found driving starts its own, and the leg-failure listener is told. A leg
    /// that had ended or never drove starts none.
    void report_fault(TempoAuto& route, bool interrupted);

private:
    /// tell the leg-failure listener, if any, that a leg failed.
    void leg_failed() {
        if (leg_failure_) leg_failure_();
    }
    /// start `hook`. A hook already running keeps running. Run inline, it takes
    /// over from a running hook or recovery that is the same command or shares
    /// a requirement with it, unless that one does not allow interruption.
    /// Scheduled on its own, the scheduler decides. Returns whether it runs.
    bool start_hook(CommandHandle hook);
    /// start `recovery`, which outlives the route: in `run`, or scheduled on
    /// its own for a route built by hand.
    void adopt_recovery(CommandHandle recovery);
    /// whether `command` stays off every requirement the route command holds;
    /// one that needs one is skipped with a console line.
    bool clear_of_held(CommandHandle command, const char* what) const;
    /// whether `command` can be scheduled on its own: clear of what the route
    /// command holds, and of every subsystem another scheduled command holds
    /// other than as its default command. One that is not is skipped with a
    /// console line naming the holder.
    bool schedulable(CommandHandle command, const char* what) const;
    /// schedule what this tick requested, hooks and recoveries in the order the
    /// route fired them. A hook scheduled after the route ended is cancelled at once.
    void schedule_requested();
    /// whether the route has ended, or the auto it is a step of has: the rest
    /// of a tick then starts and runs nothing.
    bool stopped() const { return ended_ || run_.closed(); }
    bool hook_running(CommandHandle hook) const;
    /// the running hook of this route that refuses to give way to `incoming`.
    CommandHandle hook_blocker(CommandHandle incoming) const;
    /// interrupt the route's hooks that are `incoming` or share a requirement with it.
    void claim_hooks(CommandHandle incoming);
    /// one loop of every hook started before this tick; finished ones end.
    void execute_hooks();
    /// drop the blocking hook that has ended and start the next one written,
    /// skipping any a running hook refuses. Returns whether a blocking hook is
    /// still running or now started.
    bool advance_blocking();
    /// the line refusing `command` on a route command built by hand, which holds
    /// only `held`, when the command requires anything else; empty otherwise.
    std::string outside_the_route(CommandHandle command) const;
    /// start the hooks the core fired since the last drain; a recovery goes to
    /// the run that outlives the route.
    void start_fired(TempoAuto& route);
    /// end an arrive_with command whose leg the core took back or moved past,
    /// before Tempo drives; one that never initialized is dropped.
    void end_arrival_cut_short();
    /// hand the leg to its arrive_with command, which runs as part of the route
    /// command and so needs no check against the drivetrain the route holds. It
    /// takes over from a running hook or recovery that shares a requirement
    /// with it; one that does not allow interruption refuses it with a console
    /// line, and the leg goes back to Tempo, which drives the arrival. The
    /// command starts on the first loop the route sends the drivetrain nothing.
    void start_arrival(TempoAuto& route, CommandHandle command, double now_s);
    /// one loop of the arrive_with command. Its end is the leg's arrival; the
    /// leg leaving `HandedOff` without it ends it interrupted.
    void run_arrival(TempoAuto& route, double now_s);
    /// print the console line for every skipped leg not yet reported.
    void report_skipped_legs(TempoAuto& route);

    CommandOps ops_;
    AutoRun& run_;
    bool anchor_clock_;
    double route_start_s_;
    HookPolicy hooks_;
    bool ticked_ = false;
    std::vector<CommandHandle> running_hooks_;
    // started this tick: their first execute is the next tick, as it would be
    // for a scheduled command.
    std::vector<CommandHandle> started_hooks_;
    // hooks scheduled on their own, which end with the route.
    std::vector<CommandHandle> scheduled_hooks_;
    // hooks and recoveries requested this tick, in order, and which of them are hooks.
    std::vector<CommandHandle> requested_;
    std::vector<CommandHandle> requested_hooks_;
    bool ended_ = false;
    // the run_before / run_after hook the current blocking phase waits for, and
    // those written after it, which start one at a time in written order.
    std::vector<CommandHandle> blocking_;
    std::vector<CommandHandle> queued_blocking_;
    // the arrive_with command driving the leg handed to it, the leg it was
    // handed, and whether it has initialized.
    CommandHandle arrival_ = nullptr;
    int arrival_segment_ = -1;
    bool arrival_initialized_ = false;
    // whether the route sent the drivetrain its command this loop.
    bool route_wrote_ = false;
    std::optional<std::array<double, 5>> flow_left_;
    wpi::internal::SegmentFailureWatchdog watchdog_;
    std::size_t reported_skipped_legs_ = 0;
    int last_segment_ = -1;
    std::function<void()> leg_failure_;
    std::function<void(CommandHandle)> command_started_;
    // the commands a Setlist run's step runs itself, and where their starts and ends go.
    std::vector<CommandHandle> step_owned_;
    StepSink step_sink_;
    // skipped plus missed legs seen so far this run, for the listener.
    int leg_failures_seen_ = 0;
};

} // namespace tempo::detail
