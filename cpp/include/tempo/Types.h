// core value types. No WPILib dependency, safe to include anywhere.
// all distances in meters, angles in radians, speeds in m/s or rad/s.
#pragma once

#include "detail/Geometry.h"
#include "ReplanMode.h"

namespace tempo {

/// velocity, acceleration, and curvature limits the trajectory generator
/// respects when building a profile. Also the start/end velocities for the
/// profile (usually 0).
struct TrajectoryConstraints {
    /// top speed, in meters per second. Defaults to 5.
    double max_velocity_mps = 5.0;
    /// top linear acceleration, in meters per second squared. Defaults to 6.
    double max_acceleration_mps2 = 6.0;
    /// top centripetal acceleration in turns, in meters per second squared. Defaults to 8.1.
    ///
    /// 8.1 ≈ wheel_cof * g * 0.75 at the default μ = 1.1, friction-limited
    /// cornering, the out-of-the-box default. Must stay byte-identical to the
    /// core/FFI default and the other wrappers (conformance parity).
    double max_centripetal_mps2 = 8.1;
    /// speed at the start of the profile, in meters per second. Defaults to 0.
    double start_velocity_mps = 0.0;
    /// speed at the end of the profile, in meters per second. Defaults to 0.
    double end_velocity_mps = 0.0;
    /// opt-in cap on how fast the swerve modules can slew their azimuth, in
    /// radians per second; 0 (the default) means no cap. Caps speed at
    /// max_steer_rate / |curvature| so corners the modules can't turn through
    /// aren't planned (binds tighter than centripetal in tight corners).
    double max_steer_rate_radps = 0.0;
    /// top turn rate, in radians per second; 0 (the default) inherits the
    /// robot's chassis rotation limit.
    double max_angular_velocity_rad_s = 0.0;
    /// top turn acceleration, in radians per second squared; 0 (the default)
    /// inherits the robot's chassis limit.
    double max_angular_acceleration_rad_s2 = 0.0;

    /// reasonable defaults for a Kraken-swerve FRC robot: 5 m/s max, 6 m/s^2
    /// max accel, 8.1 m/s^2 max centripetal, start and end at rest.
    ///
    /// @return the default constraints
    static TrajectoryConstraints defaults() { return {}; }

    /// field-by-field equality.
    ///
    /// @param o the constraints to compare with
    /// @return true if every field is equal
    bool operator==(const TrajectoryConstraints& o) const {
        return max_velocity_mps == o.max_velocity_mps
            && max_acceleration_mps2 == o.max_acceleration_mps2
            && max_centripetal_mps2 == o.max_centripetal_mps2
            && start_velocity_mps == o.start_velocity_mps
            && end_velocity_mps == o.end_velocity_mps
            && max_steer_rate_radps == o.max_steer_rate_radps
            && max_angular_velocity_rad_s == o.max_angular_velocity_rad_s
            && max_angular_acceleration_rad_s2 == o.max_angular_acceleration_rad_s2;
    }
    /// field-by-field inequality.
    ///
    /// @param o the constraints to compare with
    /// @return true if any field differs
    bool operator!=(const TrajectoryConstraints& o) const { return !(*this == o); }
};

/// PID gains for a single control axis. Mirrors PathPlanner's `PIDConstants`.
struct PidConstants {
    /// proportional gain.
    double kp = 0.0;
    /// integral gain (usually 0 for a well-modelled drivetrain).
    double ki = 0.0;
    /// derivative gain.
    double kd = 0.0;
};

/// PID gains for the trajectory follower: one `PidConstants` for the
/// translation (xy) axis and one for the rotation (theta) axis.
struct FollowerGains {
    /// gains for the linear (xy) axis. Defaults to kP 8.
    PidConstants translation{8.0, 0.0, 0.0};
    /// gains for the angular (theta) axis. Defaults to kP 6.
    PidConstants rotation{6.0, 0.0, 0.0};

    /// a starting point for a swerve drivetrain: proportional gains 8
    /// (translation) and 6 (rotation).
    ///
    /// @return the default gains
    static FollowerGains defaults() { return {}; }
};

/// knobs that control when the replanner triggers and how it behaves.
/// `defaults()` gives the recommended starting values.
struct ReplanSettings {
    /// whether mid-leg replanning runs at all. Defaults to true.
    bool enabled = true;
    /// tracking error that triggers a replan, in meters. Defaults to 0.25.
    double tracking_error_threshold_m = 0.25;
    /// shortest time between two replans, in seconds. Defaults to 0.1.
    double min_interval_s = 0.1;
    /// time over which the new plan blends in, in seconds. Defaults to 0.25.
    double blend_duration_s = 0.25;
    /// background-thread replans: the tick that trips the tracking-error
    /// threshold kicks planning onto a worker and keeps following the current
    /// trajectory; the new route swaps in (with the usual blend) when ready,
    /// the control tick stays wait-free. Off by default (synchronous replans
    /// are deterministic tick-for-tick). The initial plan is always synchronous.
    /// In an auto on a robot the same flag makes a leg longer than 8 m plan its
    /// opening first (`ReplanningConfigs::opening_first`).
    bool async_replan = false;
    /// where a replan heads after the robot is pushed off its path; see
    /// `ReplanMode`. Defaults to `ReplanMode::RejoinPath`.
    ReplanMode mode = ReplanMode::RejoinPath;

    /// conservative defaults: replanning on, 0.25 m error threshold, 10 Hz max
    /// rate, 250 ms blend window, synchronous replans that rejoin the planned path.
    ///
    /// @return the default settings
    static ReplanSettings defaults() { return {}; }

    /// a copy with replanning turned off (the path is held).
    ///
    /// @return a new `ReplanSettings`
    ReplanSettings disabled() const {
        ReplanSettings r = *this;
        r.enabled = false;
        return r;
    }

    /// a copy with the given `ReplanMode`: where a replan heads after the
    /// robot is pushed off its path. `RejoinPath` (the default) returns to the
    /// planned path ahead and follows it; `NewPath` plans a new path straight
    /// to the leg's end.
    ///
    /// @param replan_mode where a replan heads
    /// @return a new `ReplanSettings`
    ReplanSettings with_mode(ReplanMode replan_mode) const {
        ReplanSettings r = *this;
        r.mode = replan_mode;
        return r;
    }

    /// field-by-field equality.
    ///
    /// @return true if every field is equal
    bool operator==(const ReplanSettings&) const = default;
};

} // namespace tempo
