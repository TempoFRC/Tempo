#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "tempo/Composer.h"
#include "tempo/TempoAuto.h"
#include "tempo/Types.h"
#include "tempo/sim/TempoSimulator.h"  // Realism

namespace tempo {

/// Headless simulation of a whole authored route rather than of a start/end
/// pair. Ticks the TempoAuto at 50 Hz with a holonomic
/// point-mass, advancing blocking phases immediately (a simulation runs no
/// commands) and arriving legs by the configured tolerance, the way the WPILib
/// adapter does on a robot. An `arrive_with` command reaches its waypoint at
/// the handover: the robot stands there at rest.
///
///     SimRun run = SimRun::of(std::move(route)).with_realism(Realism::typical()).go();
///     run.duration_s(); run.max_error_m(); run.frames(); run.write_csv(p);
///     tempo::wpi::final_pose(run);   // the pose it ended at, as a WPILib Pose2d
class SimRun {
public:
    /// One recorded tick. `error_m` is distance from the follower's expected pose.
    struct Frame {
        double time_s = 0.0;
        double error_m = 0.0;

    private:
        friend class SimRun;
        friend struct detail::GeometryAccess;
        detail::Pose2d pose;
        detail::RobotSpeeds command;
    };

    /// one hook the route scheduled: when, the command that would have been
    /// scheduled (never run), its name, the leg that was current and the phase
    /// the auto was in. The phase tells a `run_before` apart from a
    /// `run_after` on the same leg. The name is the command's own, as the
    /// installed command operations give it (the WPILib adapter's
    /// `GetName()`; `runOnce`, `waitUntil` or `startEnd` for a hook made from
    /// a callable).
    struct Fired {
        double time_s = 0.0;
        CommandHandle command = nullptr;
        std::string name;
        int segment_index = -1;
        TempoAuto::Phase phase = TempoAuto::Phase::NotStarted;
    };

    static SimRun of(Composer route) { return SimRun(std::move(route)); }

    SimRun& with_realism(const Realism& realism) {
        realism_ = realism;
        return *this;
    }

    /// start the simulated robot at `pose`, in the field frame, for a route
    /// with no start pose (`Tempo::to(...)`), which starts wherever the robot
    /// is. `go()` throws `std::logic_error` on a route with a start pose of its
    /// own, and with the console line when a supplied target cannot be read.
    template <detail::PoseLike P>
    SimRun& starting_at(const P& pose) {
        live_start_ = detail::pose_of(pose);
        return *this;
    }

    /// execute the simulation. Returns *this for the result accessors.
    SimRun& go();

    double duration_s() const { require_ran(); return duration_s_; }
    double max_error_m() const { require_ran(); return max_error_m_; }
    const std::vector<Frame>& frames() const { require_ran(); return frames_; }
    /// every hook this route scheduled, in the order it scheduled them. The
    /// commands do not execute, so the record is the schedule decision alone.
    const std::vector<Fired>& fired() const { require_ran(); return fired_; }
    /// whether a hook named `name` fired at any point in the run.
    bool fired_any(const std::string& name) const;
    /// when the hook named `name` first fired, or NaN if it never did.
    double first_fired_at(const std::string& name) const;
    void write_csv(const std::string& path) const;

private:
    friend struct SimRunTestAccess;
    friend struct detail::GeometryAccess;

    const detail::Pose2d& final_pose() const { require_ran(); return final_pose_; }
    /// the last driving target the run saw, the route's final destination.
    /// empty if the route never reached a driving phase. SimAssert's seam.
    const std::optional<detail::Point2d>& last_target() const { require_ran(); return last_target_; }

    explicit SimRun(Composer route) : route_(std::move(route)) {}

    void require_ran() const {
        if (!ran_) throw std::logic_error("call go() first");
    }

    /// tempo_sim_physics_step reports 0 only when the core panicked inside the
    /// step, leaving the output buffer holding the previous tick. Continuing
    /// would record a run that silently stopped advancing, so the run fails.
    static void require_stepped(uint8_t status);

    void record(const std::vector<CommandHandle>& commands, double t, const TempoAuto& auto_ref,
                TempoAuto::Phase phase);

    Composer route_;
    Realism realism_;
    std::optional<detail::Pose2d> live_start_;
    std::vector<Frame> frames_;
    std::vector<Fired> fired_;
    detail::Pose2d final_pose_;
    double duration_s_ = 0.0;
    double max_error_m_ = 0.0;
    std::optional<detail::Point2d> last_target_;
    bool ran_ = false;
};

/// fluent headless regression checks over a whole authored route. `check()`
/// runs one SimRun and throws std::runtime_error naming the first violated
/// bound. Bounds are plain seconds/meters (no units library in the C++ core).
class SimAssert {
public:
    static SimAssert that(Composer route) { return SimAssert(std::move(route)); }

    SimAssert& with_realism(const Realism& realism) { realism_ = realism; return *this; }
    SimAssert& finishes_within(double seconds) { finishes_within_s_ = seconds; return *this; }
    SimAssert& stays_within(double meters) { stays_within_m_ = meters; return *this; }
    SimAssert& ends_within(double meters) { ends_within_m_ = meters; return *this; }
    /// a hook with this name must fire at some point in the run. Matched by
    /// name, so a command asserted on needs a fixed one; `SimRun::fired()`
    /// also carries the command itself.
    SimAssert& fires(std::string command_name) {
        fires_.push_back(std::move(command_name));
        return *this;
    }
    /// a hook with this name must not fire at any point in the run.
    SimAssert& never_fires(std::string command_name) {
        never_fires_.push_back(std::move(command_name));
        return *this;
    }
    /// these hooks must fire, and in this relative order. Other hooks may fire
    /// between them.
    SimAssert& fires_in_order(std::vector<std::string> command_names) {
        fires_in_order_ = std::move(command_names);
        return *this;
    }

    SimRun check();

private:
    explicit SimAssert(Composer route) : route_(std::move(route)) {}

    Composer route_;
    Realism realism_;
    std::optional<double> finishes_within_s_;
    std::optional<double> stays_within_m_;
    std::optional<double> ends_within_m_;
    std::vector<std::string> fires_;
    std::vector<std::string> never_fires_;
    std::optional<std::vector<std::string>> fires_in_order_;
};

} // namespace tempo
