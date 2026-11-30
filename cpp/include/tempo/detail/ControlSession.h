#pragma once

#include "../Control.h"
#include <cstdint>
#include <memory>

namespace tempo {
namespace detail {

/// One initialized controller, owned by a driving leg.
class ControlSession {
public:
    ControlSession() = default;
    ControlSession(const ControlSession&) = delete;
    ControlSession& operator=(const ControlSession&) = delete;
    ~ControlSession() {
        try { end(true); } catch (...) { }
    }

    detail::RobotSpeeds compute(const Control& control, int leg, const detail::Pose2d& pose, double now_s,
                        double elapsed_s, detail::RobotSpeeds suggested, const double* reference, int status) {
        if (follower_ && leg_ != leg) end(false);
        if (status < 0) throw std::runtime_error("custom-control reference unavailable");
        if (status == 0) {
            paused_ = true;
            return {};
        }
        // a stop of the core's own, within the leg's limits, with no reference to track
        if (status == 3) {
            paused_ = true;
            return suggested;
        }
        bool first = !follower_;
        bool reset = first || paused_ || revision_ != reference[6]
            || now_s <= last_time_ || now_s - last_time_ > 5.0;
        ControlContext ctx;
        ctx.robot_pose = pose;
        ctx.setpoint_pose = {reference[0], reference[1], reference[2]};
        ctx.setpoint_vx_mps = reference[3];
        ctx.setpoint_vy_mps = reference[4];
        ctx.suggested = suggested;
        ctx.elapsed_s = elapsed_s;
        ctx.timestamp_s = now_s;
        ctx.dt_s = reset ? 0.0 : now_s - last_time_;
        ctx.setpoint_omega_rad_ps = reference[5];
        if (first) {
            auto epoch = epoch_;
            auto acquired = std::make_shared<PathFollower>(control.hook());
            if (epoch != epoch_) {
                if (acquired->end) acquired->end(true);
                return {};
            }
            follower_ = std::move(acquired);
            leg_ = leg;
        }
        revision_ = reference[6];
        last_time_ = now_s;
        paused_ = false;
        auto active = follower_;
        if (first && active->initialize) active->initialize(ctx);
        else if (reset && active->reset) active->reset(ctx);
        if (active != follower_) return {};
        detail::RobotSpeeds cmd = (*active)(ctx);
        if (active != follower_) return {};
        if (!std::isfinite(cmd.vx_mps) || !std::isfinite(cmd.vy_mps)
            || !std::isfinite(cmd.omega_rad_ps)) {
            throw std::invalid_argument("custom controller must return finite robot-relative speeds");
        }
        if (status == 2) { cmd.vx_mps = 0.0; cmd.vy_mps = 0.0; }
        return cmd;
    }

    void end(bool interrupted) {
        ++epoch_;
        auto ended = std::exchange(follower_, {});
        leg_ = -1;
        paused_ = false;
        if (ended && ended->end) ended->end(interrupted);
    }

    int active_leg() const { return leg_; }

private:
    std::shared_ptr<PathFollower> follower_;
    std::uint64_t epoch_ = 0;
    int leg_ = -1;
    double revision_ = 0.0;
    double last_time_ = 0.0;
    bool paused_ = false;
};

} // namespace detail
} // namespace tempo
