#pragma once

// Offline 50 Hz integrator, drive a simulated robot through a Tempo trajectory
// and record every tick, with no real robot or WPILib simulator. Header-only and
// WPILib-free. C++ port of the Java `com.tempo.internal.sim.TempoSimulator` and the
// Python `tempo.sim.TempoSimulator` (same model; RNG stream differs by language).

#include <algorithm>
#include <cmath>
#include <fstream>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "tempo/Alliance.h"
#include "tempo/Facade.h"
#include "tempo/detail/HeadingSpec.h"
#include "tempo/Replanner.h"
#include "tempo/Types.h"

namespace tempo {

/// Realism configuration for TempoSimulator. `none()` (the default) reproduces
/// the perfect integrator exactly, bit-identical to a plain TempoSimulator with
/// no with_realism() call. Each wither returns a modified copy (fluent builder).
struct Realism {
    double motor_lag_tau_s = 0.0;
    double accel_limit_mps2 = 0.0;
    double odom_sigma_xy_m = 0.0;
    double odom_sigma_theta_rad = 0.0;
    double loop_jitter_sigma_s = 0.0;
    long long seed = 42;

    /// perfect-integrator mode: no lag, no noise, no jitter. Default behavior.
    static Realism none() { return Realism{}; }

    /// Representative real-world noise profile: 100 ms motor lag, 6 m/s² accel
    /// cap, 2 mm odometry XY noise, 1 mrad heading noise, 2 ms loop jitter.
    static Realism typical() {
        return Realism{}
            .motor_lag_tau(0.10)
            .accel_limit(6.0)
            .odometry_noise(0.002, 0.001)
            .loop_jitter(0.002);
    }

    Realism motor_lag_tau(double tau_s) const {
        require(tau_s, "motor_lag_tau");
        auto c = *this;
        c.motor_lag_tau_s = tau_s;
        return c;
    }
    Realism accel_limit(double mps2) const {
        require(mps2, "accel_limit");
        auto c = *this;
        c.accel_limit_mps2 = mps2;
        return c;
    }
    Realism odometry_noise(double sigma_xy_m, double sigma_theta_rad) const {
        require(sigma_xy_m, "odometry_noise sigma_xy");
        require(sigma_theta_rad, "odometry_noise sigma_theta");
        auto c = *this;
        c.odom_sigma_xy_m = sigma_xy_m;
        c.odom_sigma_theta_rad = sigma_theta_rad;
        return c;
    }
    Realism loop_jitter(double sigma_s) const {
        require(sigma_s, "loop_jitter");
        auto c = *this;
        c.loop_jitter_sigma_s = sigma_s;
        return c;
    }
    Realism with_seed(long long s) const {
        auto c = *this;
        c.seed = s;
        return c;
    }

private:
    static void require(double v, const char* name) {
        if (!std::isfinite(v) || v < 0.0) {
            throw std::invalid_argument(std::string(name) + " must be finite and >= 0");
        }
    }
};

namespace detail {

/// One recorded tick. `actual_pose` is the reported (odometry) pose; in perfect
/// mode (Realism::none()) it equals the true physical pose.
struct SimFrame {
    double time_s = 0.0;
    detail::Pose2d actual_pose;
    detail::RobotSpeeds command;
    double tracking_error_m = 0.0;
    bool complete = false;
};

/// the simulated chassis between ticks: its achieved field-frame velocity and
/// turn rate. Each step() is the core's sim physics step
/// (rust/core/src/sim_physics.rs): the robot-frame command turns into the field
/// frame at the heading the tick starts from, the first-order motor lag and the
/// acceleration clamp act on that field-frame velocity, and a non-finite command
/// component is a stop on its axis. A robot spinning while it holds a constant
/// field velocity is therefore not accelerating. The caller integrates the pose
/// with forward Euler from vx, vy and omega.
struct SimChassis {
    double vx = 0.0;
    double vy = 0.0;
    double omega = 0.0;

    void step(double cmd_vx, double cmd_vy, double cmd_omega, double heading_rad, double dt,
              double motor_lag_tau_s, double accel_limit_mps2) {
        const double robot_vx = std::isfinite(cmd_vx) ? cmd_vx : 0.0;
        const double robot_vy = std::isfinite(cmd_vy) ? cmd_vy : 0.0;
        const double turn = std::isfinite(cmd_omega) ? cmd_omega : 0.0;
        const double cos_h = std::cos(heading_rad);
        const double sin_h = std::sin(heading_rad);
        const double field_vx = robot_vx * cos_h - robot_vy * sin_h;
        const double field_vy = robot_vx * sin_h + robot_vy * cos_h;

        const double prev_vx = vx, prev_vy = vy;
        if (motor_lag_tau_s > 0.0) {
            const double alpha = 1.0 - std::exp(-dt / motor_lag_tau_s);
            vx += (field_vx - vx) * alpha;
            vy += (field_vy - vy) * alpha;
            omega += (turn - omega) * alpha;
        } else {
            vx = field_vx;
            vy = field_vy;
            omega = turn;
        }

        if (accel_limit_mps2 > 0.0) {
            const double dvx = vx - prev_vx;
            const double dvy = vy - prev_vy;
            const double dv = std::hypot(dvx, dvy);
            const double max_dv = accel_limit_mps2 * dt;
            if (dv > max_dv) {
                const double k = max_dv / dv;
                vx = prev_vx + dvx * k;
                vy = prev_vy + dvy * k;
            }
        }
    }
};

class TempoSimulator {
public:
    /// a one-time positional disturbance ("kick") injected during run(). On the
    /// first tick at or after `at_time_s`, `(dx_m, dy_m)` is added to the
    /// simulated field-frame pose, modeling a defender bump or wheel slip so the
    /// replanner's recovery can be observed.
    struct Shove {
        double at_time_s = 0.0;
        double dx_m = 0.0;
        double dy_m = 0.0;
    };

    /// @param drift_stdev_per_tick_m Gaussian noise stdev per tick. Typical
    ///        real-world drift is 0.002 to 0.01; 0 means a perfect simulated robot.
    /// @param shove One-time mid-run positional disturbance, or std::nullopt for
    ///        none. Used to demonstrate replanner recovery.
    TempoSimulator(detail::Pose2d start_pose, detail::Point2d end_point, Alliance alliance,
                   std::optional<double> end_heading_rad = std::nullopt,
                   double drift_stdev_per_tick_m = 0.0,
                   std::optional<Shove> shove = std::nullopt)
        : start_pose_(start_pose),
          end_point_(end_point),
          alliance_(alliance),
          rotation_(end_heading_rad
                        ? detail::HeadingSpec::to_angle(start_pose.heading_rad, *end_heading_rad)
                        : detail::HeadingSpec::hold(start_pose.heading_rad)),
          drift_stdev_per_tick_m_(drift_stdev_per_tick_m),
          shove_(shove) {}

    /// Enable realism effects for the next run(). Fluent; default is none().
    TempoSimulator& with_realism(const Realism& realism) {
        realism_ = realism;
        return *this;
    }

    /// tick the replanner at 50 Hz, integrate commanded speeds, record one frame
    /// per tick. Stops when the replanner reports complete or at 30 s.
    void run() {
        frames_.clear();
        ran_ = false;

        // legacy drift stream, seed and draw order preserved exactly for
        // bit-identity in perfect (none()) mode.
        std::mt19937 rng(42);
        std::normal_distribution<double> noise(0.0, 1.0);

        // Separate realism stream so the legacy stream is never disturbed.
        std::mt19937 realism_rng(static_cast<std::mt19937::result_type>(realism_.seed));
        std::normal_distribution<double> n01(0.0, 1.0);

        Replanner replanner = Replanner::build(
            Tempo::pack(), Tempo::config(), alliance_, rotation_, start_pose_, end_point_,
            0.0, Tempo::pack().default_avoid_mask());

        detail::Pose2d true_pose = start_pose_;
        double odom_dx = 0.0, odom_dy = 0.0, odom_dh = 0.0;
        detail::SimChassis chassis;
        double t = 0.0;
        bool shoved = false;

        while (t <= kMaxDurationS) {
            // Reported (odometry) pose, drifts off true_pose when odom noise active.
            detail::Pose2d reported{true_pose.x_m + odom_dx, true_pose.y_m + odom_dy,
                            true_pose.heading_rad + odom_dh};

            // measure tracking error before tick(): tick() runs the replan check
            // first, so reading the error afterward samples the freshly-replanned
            // trajectory and hides a disturbance spike.
            double track_err = replanner.tracking_error_m(reported, t);
            detail::RobotSpeeds cmd = replanner.tick(reported, t);
            bool complete = replanner.is_complete(t);

            frames_.push_back(SimFrame{t, reported, cmd, track_err, complete});
            if (complete) break;

            // tick duration, jittered when loop_jitter is active.
            double dt = kTickS;
            if (realism_.loop_jitter_sigma_s > 0.0) {
                dt = std::max(0.005, kTickS + n01(realism_rng) * realism_.loop_jitter_sigma_s);
            }

            chassis.step(cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps, true_pose.heading_rad, dt,
                         realism_.motor_lag_tau_s, realism_.accel_limit_mps2);

            // legacy drift draws (x then y), call order preserved exactly.
            double drift_x = noise(rng) * drift_stdev_per_tick_m_;
            double drift_y = noise(rng) * drift_stdev_per_tick_m_;
            double new_x = true_pose.x_m + chassis.vx * dt + drift_x;
            double new_y = true_pose.y_m + chassis.vy * dt + drift_y;
            double new_h = true_pose.heading_rad + chassis.omega * dt;

            // apply the one-time shove on the first tick at or after its
            // trigger time.
            if (shove_ && !shoved && t >= shove_->at_time_s) {
                new_x += shove_->dx_m;
                new_y += shove_->dy_m;
                shoved = true;
            }

            true_pose = detail::Pose2d{new_x, new_y, new_h};

            // Accumulate odometry noise (realism stream only).
            if (realism_.odom_sigma_xy_m > 0.0 || realism_.odom_sigma_theta_rad > 0.0) {
                odom_dx += n01(realism_rng) * realism_.odom_sigma_xy_m;
                odom_dy += n01(realism_rng) * realism_.odom_sigma_xy_m;
                odom_dh += n01(realism_rng) * realism_.odom_sigma_theta_rad;
            }

            t += dt;
        }

        final_true_pose_ = true_pose;
        ran_ = true;
    }

    const std::vector<SimFrame>& frames() const { return frames_; }
    double duration_s() const { return frames_.empty() ? 0.0 : frames_.back().time_s; }
    detail::Pose2d final_pose() const { return frames_.empty() ? start_pose_ : frames_.back().actual_pose; }

    /// final noise-free (physical) pose after run(). With odometry noise active,
    /// the reported final_pose() drifts off this. Equals final_pose() in perfect
    /// (none()) mode.
    detail::Pose2d true_pose() const { return ran_ ? final_true_pose_ : start_pose_; }

    double max_tracking_error_m() const {
        double m = 0.0;
        for (const auto& f : frames_) m = std::max(m, f.tracking_error_m);
        return m;
    }

    /// write recorded frames as CSV (time_s, actual_x/y/h, commanded vx/vy/omega,
    /// tracking_error, complete).
    void write_csv(const std::filesystem::path& path) const {
        std::ofstream out(path);
        out << "time_s,actual_x,actual_y,actual_h,commanded_vx,commanded_vy,"
               "commanded_omega,tracking_error,complete\n";
        for (const auto& f : frames_) {
            out << f.time_s << ',' << f.actual_pose.x_m << ',' << f.actual_pose.y_m << ','
                << f.actual_pose.heading_rad << ',' << f.command.vx_mps << ','
                << f.command.vy_mps << ',' << f.command.omega_rad_ps << ','
                << f.tracking_error_m << ',' << (f.complete ? 1 : 0) << '\n';
        }
    }

private:
    static constexpr double kTickS = 0.02;        // 50 Hz
    static constexpr double kMaxDurationS = 30.0;  // safety cap

    detail::Pose2d start_pose_;
    detail::Point2d end_point_;
    Alliance alliance_;
    detail::HeadingSpec rotation_;
    double drift_stdev_per_tick_m_;
    std::optional<Shove> shove_;
    Realism realism_{};
    detail::Pose2d final_true_pose_{};
    bool ran_ = false;
    std::vector<SimFrame> frames_;
};

} // namespace detail
} // namespace tempo
