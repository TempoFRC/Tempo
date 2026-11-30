#pragma once

#include <cmath>
#include <concepts>
#include <cstdint>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>

#include "Types.h"

namespace tempo {

namespace detail { class ControlSession; }
class Control;

/// Per-tick inputs to a custom controller: the measured pose, setpoint pose and
/// field-frame velocity, Tempo's suggested command, and elapsed leg time. The
/// poses and the suggested command read as WPILib types through
/// `tempo::wpi::robot_pose(ctx)`, `setpoint_pose(ctx)` and `suggested(ctx)`.
struct ControlContext {
    /// planned field-frame x velocity, in meters per second.
    double setpoint_vx_mps = 0.0;
    /// planned field-frame y velocity, in meters per second.
    double setpoint_vy_mps = 0.0;
    /// time since this leg started driving, in seconds.
    double elapsed_s = 0.0;
    /// the runtime clock used for this tick, in seconds.
    double timestamp_s = 0.0;
    /// time since the preceding accepted controller tick, in seconds; zero after
    /// a reset.
    double dt_s = 0.0;
    /// planned heading rate, in radians per second; zero for a held or
    /// overridden heading.
    double setpoint_omega_rad_ps = 0.0;

private:
    friend struct detail::GeometryAccess;
    friend class detail::ControlSession;
    friend class Control;
    detail::Pose2d robot_pose;
    detail::Pose2d setpoint_pose;
    detail::RobotSpeeds suggested;
};

namespace detail {
/// a controller answering WPILib chassis speeds, as one answering the
/// internal command; empty when `fn` is an empty function.
template <class Context, class F>
std::function<RobotSpeeds(const Context&)> lower_compute(F&& fn) {
    if (empty_callable(fn)) return {};
    return [fn = std::forward<F>(fn)](const Context& ctx) mutable { return speeds_of(fn(ctx)); };
}
}  // namespace detail

/// a function from the tick's ControlContext to WPILib chassis speeds.
template <class F>
concept ControlCompute = std::invocable<F&, const ControlContext&>
    && detail::SpeedsLike<std::remove_cvref_t<std::invoke_result_t<F&, const ControlContext&>>>;

/// a control hook: returns robot-relative WPILib chassis speeds for the tick.
struct PathFollower {
    /// a callback that takes the tick's ControlContext and returns nothing.
    using Reset = std::function<void(const ControlContext&)>;
    /// called before the first compute of a driving leg, never during warm-up.
    Reset initialize;
    /// resets controller history after a replaced or rebased plan or a native hold.
    Reset reset;
    /// called once to release this leg's controller resources: true for
    /// cancellation, failure, or disposal.
    std::function<void(bool)> end;

    /// an empty follower, which `Control::custom` refuses.
    PathFollower() = default;
    /// an empty follower, which `Control::custom` refuses.
    PathFollower(std::nullptr_t) {}
    /// a follower computing each tick with `compute_fn`, with `reset_fn` as both
    /// its initialize and reset callbacks.
    ///
    /// @param compute_fn takes the tick's ControlContext and returns
    ///     robot-relative WPILib chassis speeds
    /// @param reset_fn called before the first compute of a driving leg and after
    ///     a replaced or rebased plan
    /// @param end_fn called once as the leg's controller is released, with true
    ///     for cancellation, failure, or disposal; none by default
    template <ControlCompute F>
    PathFollower(F compute_fn, Reset reset_fn, std::function<void(bool)> end_fn = {})
        : initialize(reset_fn), reset(std::move(reset_fn)), end(std::move(end_fn)),
          compute_(detail::lower_compute<ControlContext>(std::move(compute_fn))) {}
    /// a follower computing each tick with `fn`, with no callbacks.
    ///
    /// @param fn takes the tick's ControlContext and returns robot-relative
    ///     WPILib chassis speeds
    template <ControlCompute F>
        requires(!std::same_as<std::remove_cvref_t<F>, PathFollower>)
    PathFollower(F&& fn) : compute_(detail::lower_compute<ControlContext>(std::forward<F>(fn))) {}
    /// whether this follower has a compute function.
    ///
    /// @return true when it can compute a command
    explicit operator bool() const { return static_cast<bool>(compute_); }

private:
    friend struct detail::GeometryAccess;
    friend class detail::ControlSession;
    friend class Control;
    using Compute = std::function<detail::RobotSpeeds(const ControlContext&)>;

    static PathFollower of(Compute compute_fn) {
        PathFollower follower;
        follower.compute_ = std::move(compute_fn);
        return follower;
    }
    detail::RobotSpeeds operator()(const ControlContext& ctx) const { return compute_(ctx); }
    Compute compute_;
};

/// standard trajectory control with optional controller and output-filter hooks.
/// holonomic drivetrains use timed feedforward and PID. Tank drivetrains resolve
/// to RAMSETE when the route is lowered. Tempo owns planning and completion.
class Control {
public:
    /// the drivetrain-specific native implementation a control runs on:
    /// `Trajectory` for holonomic drivetrains, `Differential` (RAMSETE) for tank.
    enum class Base { Trajectory = 0, Differential = 2 };

    /// timed feedforward and PID, with automatic RAMSETE resolution for tank drivetrains.
    ///
    /// @return the standard control
    static Control standard() {
        return Control(Base::Trajectory, Family::Standard, 0.0, 0.0, nullptr);
    }

    /// replace the output command with a caller-supplied robot-relative controller.
    /// Its output is exempt from Tempo's leg limits. Motion prediction and native
    /// commands use that output; suggestions keep their own slew history.
    /// The controller is responsible for its own bounds.
    ///
    /// @param follower the controller, returning robot-relative chassis speeds each tick
    /// @return the custom control
    /// @throws std::invalid_argument if `follower` has no compute function
    static Control custom(PathFollower follower) {
        if (!follower) throw std::invalid_argument("custom follower must be callable");
        return Control(Base::Trajectory, Family::Fixed, 0.0, 0.0, std::move(follower));
    }

    /// create independent controller state for each driving leg and repeated run.
    /// Each controller's output has the same limit exemption as `custom(PathFollower)`.
    ///
    /// @param factory makes a fresh PathFollower for each driving leg and run
    /// @return the custom control
    /// @throws std::invalid_argument if `factory` is empty
    static Control custom(std::function<PathFollower()> factory) {
        if (!factory) throw std::invalid_argument("controller factory must be callable");
        Control control(Base::Trajectory, Family::Fixed, 0.0, 0.0, nullptr);
        control.factory_ = std::move(factory);
        return control;
    }

    /// Transform the built-in or custom controller's robot-relative output each
    /// tick: `filter` takes and returns WPILib chassis speeds.
    /// The result is exempt from Tempo's leg limits. Motion prediction and native
    /// commands use that output; suggestions keep their own slew history.
    /// The filter is responsible for its own bounds.
    ///
    /// @param filter takes this tick's robot-relative WPILib chassis speeds and
    ///     returns the speeds to send
    /// @return a new Control with the filter applied after this one's output; this
    ///     Control is unchanged
    /// @throws std::invalid_argument if `filter` is empty
    template <detail::SpeedsFilter F>
    Control then_filter(F filter) const {
        if (detail::empty_callable(filter)) throw std::invalid_argument("filter must be callable");
        using S = detail::sole_arg_t<F>;
        return then_filter(RobotSpeedsFilter(
            [filter = std::move(filter)](const detail::RobotSpeeds& speeds) mutable {
                return detail::speeds_of(filter(detail::make_speeds<S>(speeds)));
            }));
    }

    /// the base this control runs on: `Differential` for the standard control
    /// once Tempo is configured for a differential drivetrain, else its own base.
    ///
    /// @return the resolved base
    Base resolved_base() const;
    /// reserved scalar in the serialized route and native configuration.
    ///
    /// @return always 0
    double scalar() const { return 0.0; }
    /// the differential track width this control carries, in meters; 0 when it
    /// carries none.
    ///
    /// @return the track width, in meters
    double track_m() const { return track_m_; }
    /// the base this control was made with, before drivetrain resolution.
    ///
    /// @return the base
    Base base() const { return base_; }
    /// acquire a controller for one activation: a fresh one from the factory of
    /// `custom(std::function<PathFollower()>)`, else the held follower, which is
    /// empty for built-in control.
    ///
    /// @return the controller, or an empty follower for built-in control
    /// @throws std::invalid_argument if the factory returns an empty follower
    PathFollower hook() const {
        if (!factory_) return hook_;
        PathFollower follower = factory_();
        if (!follower) throw std::invalid_argument("controller factory must return a callable follower");
        return follower;
    }

    /// tank heading follows the path tangent instead of authored rotation.
    ///
    /// @return true when the resolved base is `Differential`
    bool is_heading_coupled() const { return resolved_base() == Base::Differential; }

private:
    friend struct detail::GeometryAccess;
    /// an output filter: edits a robot-frame command.
    using RobotSpeedsFilter = std::function<detail::RobotSpeeds(const detail::RobotSpeeds&)>;
    Control then_filter(RobotSpeedsFilter filter) const {
        if (!filter) throw std::invalid_argument("filter must be callable");
        if (!factory_) return Control(base_, family_, 0.0, track_m_, filtered(hook_, filter));
        Control control(base_, family_, 0.0, track_m_, nullptr);
        control.factory_ = [source = *this, filter] { return filtered(source.hook(), filter); };
        return control;
    }
    static PathFollower filtered(PathFollower inner, RobotSpeedsFilter filter);
    enum class Family { Fixed, Standard };

    Control(Base base, Family family, double reserved_scalar, double track_m, PathFollower hook)
        : base_(base), family_(family), track_m_(track_m), hook_(std::move(hook)) {
        (void)reserved_scalar;
    }

    /// native codes retain their original values across the C ABI.
    uint8_t kind_code() const {
        switch (resolved_base()) {
            case Base::Trajectory: return 0;
            case Base::Differential: return 2;
        }
        throw std::logic_error("kind_code: unsupported Control::Base");
    }
    bool has_hook() const { return static_cast<bool>(hook_) || static_cast<bool>(factory_); }

    friend class Replanner;
    friend class TempoAuto;
    friend struct ControlTestAccess;

    Base base_;
    Family family_ = Family::Fixed;
    double track_m_ = 0.0;
    PathFollower hook_;
    std::function<PathFollower()> factory_;
};

} // namespace tempo
