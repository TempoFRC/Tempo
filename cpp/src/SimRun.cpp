#include "tempo/sim/SimRun.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <stdexcept>

#include "internal/ComposerAccess.h"
#include "internal/NativeHooks.h"
#include "tempo/Facade.h"
#include "tempo/TempoAuto.h"
#include "tempo/detail/Native.h"

namespace tempo {

namespace {
constexpr double kTickS = 0.02;
constexpr double kMaxDurationS = 60.0;

/// the name the installed command operations give `command`, or "command"
/// where they cannot name it.
std::string name_of(CommandHandle command) {
    try {
        const detail::CommandOps ops = detail::effective_command_ops();
        if (ops.name) return ops.name(command);
    } catch (const std::exception&) {
    }
    return "command";
}

/// the fired names as a list reads in the Java and Python messages.
std::string names_of(const std::vector<std::string>& names) {
    std::string out = "[";
    for (std::size_t i = 0; i < names.size(); ++i) {
        if (i > 0) out += ", ";
        out += names[i];
    }
    return out + "]";
}

std::string fixed(double value, int digits) {
    char buffer[64];
    std::snprintf(buffer, sizeof buffer, "%.*f", digits, value);
    return buffer;
}
}  // namespace

void SimRun::record(const std::vector<CommandHandle>& commands, double t,
                    const TempoAuto& auto_ref, TempoAuto::Phase phase) {
    for (CommandHandle command : commands) {
        fired_.push_back(Fired{t, command, name_of(command), auto_ref.current_segment(), phase});
    }
}

bool SimRun::fired_any(const std::string& name) const {
    require_ran();
    return std::any_of(fired_.begin(), fired_.end(),
                       [&](const Fired& f) { return f.name == name; });
}

double SimRun::first_fired_at(const std::string& name) const {
    require_ran();
    for (const Fired& f : fired_) {
        if (f.name == name) return f.time_s;
    }
    return std::numeric_limits<double>::quiet_NaN();
}

void SimRun::require_stepped(uint8_t status) {
    if (status != 0) {
        return;
    }
    const char* detail = native::symbols().last_error();
    throw std::runtime_error(std::string("tempo: sim physics step failed: ")
                             + (detail && *detail ? detail : "unknown error"));
}

// the point-mass integrator and the seeded realism streams run in the Rust
// core (sim_physics), so a seeded run produces the same frames in Java,
// Python, and C++. This loop owns what a robot program would: ticking the
// runtime, advancing blocking phases instantly (a simulation runs no
// commands), and arriving legs by tolerance.
SimRun& SimRun::go() {
    frames_.clear();
    fired_.clear();
    max_error_m_ = 0.0;
    last_target_.reset();
    // the loop below ticks as fast as it can, so each plan lands on the tick
    // that asks for it, as on any machine
    std::unique_ptr<TempoAuto> auto_ = detail::ComposerAccess::new_replay_runtime(route_);
    const double translation_tol_m = Tempo::config().default_translation_tolerance_m;
    const double rotation_tol_rad = Tempo::config().default_rotation_tolerance_rad;
    const auto& sym = native::symbols();

    if (detail::ComposerAccess::awaits_live_start(*auto_)) {
        if (!live_start_) {
            throw std::logic_error(
                "[Tempo] a route with no start pose starts wherever the robot is; say where"
                " with SimRun::starting_at(pose)");
        }
        detail::ComposerAccess::start_from(*auto_, *live_start_);
    } else if (live_start_) {
        throw std::logic_error(
            "[Tempo] SimRun::starting_at(pose) places the robot for a route with no start pose;"
            " this route starts at its own");
    }
    if (detail::ComposerAccess::reads_targets_at_start(*auto_)) {
        if (std::optional<detail::TargetFailure> failure =
                detail::ComposerAccess::read_targets(*auto_)) {
            throw std::logic_error(failure->line);
        }
    }
    detail::Pose2d start =
        detail::ComposerAccess::starts_at_live_pose(*auto_) ? *live_start_ : detail::GeometryAccess::start_pose(*auto_);
    // the point-mass physics this run's realism describes, at rest at `pose`.
    auto new_physics = [&](const detail::Pose2d& pose) {
        void* physics = sym.sim_physics_new(
            pose.x_m, pose.y_m, pose.heading_rad,
            kTickS, realism_.motor_lag_tau_s, realism_.accel_limit_mps2,
            realism_.odom_sigma_xy_m, realism_.odom_sigma_theta_rad,
            realism_.loop_jitter_sigma_s, realism_.seed);
        if (physics == nullptr) {
            throw std::invalid_argument("sim physics rejected the realism parameters");
        }
        return physics;
    };
    void* sim = new_physics(start);

    detail::Pose2d true_pose = start;
    detail::Pose2d reported = start;
    double step[8] = {};
    double t = 0.0;
    // a physics session placed at a waypoint counts its clock from zero; the
    // run's clock goes on from the handover.
    double clock_base_s = 0.0;
    try {
        while (t <= kMaxDurationS && !auto_->is_complete(t)) {
            detail::RobotSpeeds cmd = detail::GeometryAccess::tick(*auto_, reported, t);
            // the pose the follower drove from this tick. Placing the robot at
            // an arrive_with waypoint moves it without the follower, so that
            // frame's error is measured from where it handed over.
            const detail::Pose2d tracked = reported;

            TempoAuto::Phase phase = auto_->phase();
            if (phase == TempoAuto::Phase::PreBlocking
                    || phase == TempoAuto::Phase::PostBlocking) {
                // a simulation runs no commands: blocking work completes
                // instantly. The decision to schedule them is still recorded,
                // the only trace of a run_before or run_after.
                record(auto_->drain_pending_blocking_commands(), t, *auto_, phase);
                auto_->notify_blocking_done(t);
            } else if (phase == TempoAuto::Phase::HandedOff) {
                // a simulation runs no commands: the arrive_with command
                // reaches the waypoint at once, and the robot stands there at
                // rest, at the leg's end heading or, with none, the heading it
                // handed over at. The next leg starts from there.
                record(auto_->drain_pending_schedule_commands(), t, *auto_, phase);
                if (CommandHandle arrival = auto_->take_arrival()) {
                    record({arrival}, t, *auto_, phase);
                }
                std::optional<detail::Point2d> waypoint =
                    detail::GeometryAccess::current_segment_target(*auto_);
                if (waypoint) {
                    std::optional<double> heading = auto_->current_target_heading_rad();
                    detail::Pose2d arrived{waypoint->x_m, waypoint->y_m,
                                           heading ? *heading : true_pose.heading_rad};
                    void* placed = new_physics(arrived);
                    sym.sim_physics_free(sim);
                    sim = placed;
                    true_pose = arrived;
                    reported = arrived;
                    clock_base_s = t;
                }
                auto_->notify_handoff_done(t);
            } else if (phase == TempoAuto::Phase::Driving) {
                std::optional<detail::Point2d> target = detail::GeometryAccess::current_segment_target(*auto_);
                if (target) {
                    last_target_ = target;
                }
                // per-segment arrive_within overrides the config defaults, the same
                // resolution the robot adapter does.
                const detail::SegmentSpec* spec = auto_->current_segment_spec();
                const double tol = (spec != nullptr && spec->translation_tolerance_m)
                    ? *spec->translation_tolerance_m
                    : translation_tol_m;
                const double rot_tol = (spec != nullptr && spec->rotation_tolerance_rad)
                    ? *spec->rotation_tolerance_rad
                    : rotation_tol_rad;
                // the same predicate the robot runs, heading term included.
                // arriving on distance alone would pass routes that hang on the
                // field.
                if (detail::GeometryAccess::arrived_by_tolerance(*auto_, reported, tol, rot_tol)) {
                    auto_->notify_segment_arrived_by_tolerance(t);
                }
            }
            record(auto_->drain_pending_schedule_commands(), t, *auto_, phase);

            std::optional<detail::Pose2d> expected = detail::GeometryAccess::expected_pose(*auto_, t);
            double error_m = expected
                ? std::hypot(tracked.x_m - expected->x_m, tracked.y_m - expected->y_m)
                : 0.0;
            max_error_m_ = std::max(max_error_m_, error_m);
            Frame frame;
            frame.time_s = t;
            frame.pose = reported;
            frame.command = cmd;
            frame.error_m = error_m;
            frames_.push_back(frame);

            require_stepped(
                sym.sim_physics_step(sim, cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps, step));
            true_pose = detail::Pose2d{step[0], step[1], step[2]};
            reported = detail::Pose2d{step[3], step[4], step[5]};
            t = clock_base_s + step[6];
        }
    } catch (...) {
        sym.sim_physics_free(sim);
        throw;
    }
    sym.sim_physics_free(sim);
    final_pose_ = true_pose;
    duration_s_ = t;
    ran_ = true;
    return *this;
}

void SimRun::write_csv(const std::string& path) const {
    require_ran();
    std::ofstream out(path);
    if (!out) throw std::runtime_error("could not write " + path);
    out << "time_s,x,y,heading,vx,vy,omega,error_m\n";
    for (const Frame& f : frames_) {
        out << f.time_s << ',' << f.pose.x_m << ',' << f.pose.y_m << ','
            << f.pose.heading_rad << ',' << f.command.vx_mps << ','
            << f.command.vy_mps << ',' << f.command.omega_rad_ps << ','
            << f.error_m << '\n';
    }
}

SimRun SimAssert::check() {
    SimRun run = SimRun::of(std::move(route_));
    run.with_realism(realism_);
    run.go();
    if (finishes_within_s_ && run.duration_s() > *finishes_within_s_) {
        throw std::runtime_error(
            "route took " + std::to_string(run.duration_s()) + " s, bound was "
            + std::to_string(*finishes_within_s_) + " s");
    }
    if (stays_within_m_ && run.max_error_m() > *stays_within_m_) {
        throw std::runtime_error(
            "tracking error peaked at " + std::to_string(run.max_error_m())
            + " m, bound was " + std::to_string(*stays_within_m_) + " m");
    }
    if (ends_within_m_) {
        if (!detail::GeometryAccess::last_target(run)) {
            throw std::runtime_error("route never reached a driving phase");
        }
        double d = std::hypot(detail::GeometryAccess::final_pose(run).x_m - detail::GeometryAccess::last_target(run)->x_m,
                              detail::GeometryAccess::final_pose(run).y_m - detail::GeometryAccess::last_target(run)->y_m);
        if (d > *ends_within_m_) {
            throw std::runtime_error(
                "ended " + std::to_string(d) + " m from the final target, bound was "
                + std::to_string(*ends_within_m_) + " m");
        }
    }
    std::vector<std::string> actual;
    for (const SimRun::Fired& f : run.fired()) actual.push_back(f.name);
    for (const std::string& name : fires_) {
        if (!run.fired_any(name)) {
            throw std::runtime_error("hook \"" + name + "\" never fired; the run scheduled "
                                     + names_of(actual));
        }
    }
    for (const std::string& name : never_fires_) {
        if (run.fired_any(name)) {
            throw std::runtime_error("hook \"" + name + "\" fired at "
                                     + fixed(run.first_fired_at(name), 2)
                                     + " s and should not have");
        }
    }
    if (fires_in_order_) {
        auto at = actual.begin();
        for (const std::string& name : *fires_in_order_) {
            at = std::find(at, actual.end(), name);
            if (at == actual.end()) {
                throw std::runtime_error("hooks fired out of order or not at all: expected "
                                         + names_of(*fires_in_order_) + "; got "
                                         + names_of(actual));
            }
            ++at;
        }
    }
    return run;
}

} // namespace tempo
