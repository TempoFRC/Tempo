#pragma once

#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>
#include <utility>

#include "Types.h"
#include "detail/ConfigUnits.h"
#include "detail/LiveValues.h"

namespace tempo {

namespace detail { class ConfigAssembler; }

/// how hard trajectories may drive. Goes in `TempoConfig::with_limits(...)`. Any
/// limit left out comes from the drivetrain.
///
/// With a drive model (swerve modules with the mass and four module offsets,
/// a tank's two sides), a value here replaces the estimate Tempo derives, up
/// to the drivetrain's ceiling from simple physics: the theoretical wheel
/// free speed, the force at the drive current limit over the mass within
/// grip, and grip for cornering. A value above a ceiling plans at the
/// ceiling. Measured limits are ceilings in place of those. With neither, as
/// on mecanum, the values here stand.
///
/// ```cpp
/// tempo::LimitsConfigs{}.max_velocity(4.5).max_acceleration(8.5).max_centripetal(7)
/// ```
///
/// A plain number is SI, and each limit also takes a WPILib unit. Every limit
/// also takes a callable returning a plain SI number, which makes it live: Tempo
/// samples it at 5 Hz and the next route it builds uses the new value. A route
/// warmed while disabled is built again once the value has held.
class LimitsConfigs {
public:
    /// no limits stated.
    LimitsConfigs() = default;

    /// a whole constraint set, carrying its start speed, end speed and steer-rate
    /// cap, which no other setting states. A setter called on the result changes
    /// only that value.
    ///
    /// @param constraints the whole constraint set
    /// @return the limits
    static LimitsConfigs of(const TrajectoryConstraints& constraints) {
        LimitsConfigs config;
        config.base_ = constraints;
        return config;
    }

    /// top speed trajectories may command.
    ///
    /// @param mps the top speed, in meters per second; finite and positive
    /// @return this `LimitsConfigs`, for chaining
    /// @throws std::invalid_argument if `mps` is not finite and positive
    LimitsConfigs& max_velocity(double mps) & {
        require_positive(mps, kVelocityRefusal);
        max_velocity_mps_ = [mps] { return mps; };
        live_.clear("limits.max_velocity");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(LimitsConfigs, max_velocity, (double mps), (mps))
    TEMPO_DETAIL_UNIT_SETTER(LimitsConfigs, max_velocity, meters_per_second_t)

    /// top speed trajectories may command, read live from `mps`.
    ///
    /// @param mps supplies the top speed, in meters per second, sampled at 5 Hz
    /// @return this `LimitsConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    LimitsConfigs& max_velocity(detail::NumberSupplier supplied) & {
        std::function<double()> mps = std::move(supplied).take();
        require_source(mps);
        max_velocity_mps_ = live_.tunable("limits.max_velocity", std::move(mps), [](double value) {
            return require_positive(value, kVelocityRefusal);
        });
        return *this;
    }
    TEMPO_DETAIL_CHAIN(LimitsConfigs, max_velocity, (detail::NumberSupplier mps), (std::move(mps)))

    /// peak acceleration trajectories may command.
    ///
    /// @param mps2 the peak acceleration, in meters per second squared; finite and positive
    /// @return this `LimitsConfigs`, for chaining
    /// @throws std::invalid_argument if `mps2` is not finite and positive
    LimitsConfigs& max_acceleration(double mps2) & {
        require_positive(mps2, kAccelerationRefusal);
        max_acceleration_mps2_ = [mps2] { return mps2; };
        live_.clear("limits.max_acceleration");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(LimitsConfigs, max_acceleration, (double mps2), (mps2))
    TEMPO_DETAIL_UNIT_SETTER(LimitsConfigs, max_acceleration, meters_per_second_squared_t)

    /// peak acceleration, read live from `mps2`.
    ///
    /// @param mps2 supplies the peak acceleration, in meters per second squared, sampled at 5 Hz
    /// @return this `LimitsConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    LimitsConfigs& max_acceleration(detail::NumberSupplier supplied) & {
        std::function<double()> mps2 = std::move(supplied).take();
        require_source(mps2);
        max_acceleration_mps2_ =
            live_.tunable("limits.max_acceleration", std::move(mps2), [](double value) {
                return require_positive(value, kAccelerationRefusal);
            });
        return *this;
    }
    TEMPO_DETAIL_CHAIN(LimitsConfigs, max_acceleration, (detail::NumberSupplier mps2), (std::move(mps2)))

    /// peak centripetal (cornering) acceleration; defaults to the acceleration
    /// cap when one is named here, else the drivetrain's.
    ///
    /// @param mps2 the peak centripetal acceleration, in meters per second squared; finite
    ///     and positive
    /// @return this `LimitsConfigs`, for chaining
    /// @throws std::invalid_argument if `mps2` is not finite and positive
    LimitsConfigs& max_centripetal(double mps2) & {
        require_positive(mps2, kCentripetalRefusal);
        max_centripetal_mps2_ = [mps2] { return mps2; };
        live_.clear("limits.max_centripetal");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(LimitsConfigs, max_centripetal, (double mps2), (mps2))
    TEMPO_DETAIL_UNIT_SETTER(LimitsConfigs, max_centripetal, meters_per_second_squared_t)

    /// peak centripetal acceleration, read live from `mps2`.
    ///
    /// @param mps2 supplies the peak centripetal acceleration, in meters per second squared,
    ///     sampled at 5 Hz
    /// @return this `LimitsConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    LimitsConfigs& max_centripetal(detail::NumberSupplier supplied) & {
        std::function<double()> mps2 = std::move(supplied).take();
        require_source(mps2);
        max_centripetal_mps2_ =
            live_.tunable("limits.max_centripetal", std::move(mps2), [](double value) {
                return require_positive(value, kCentripetalRefusal);
            });
        return *this;
    }
    TEMPO_DETAIL_CHAIN(LimitsConfigs, max_centripetal, (detail::NumberSupplier mps2), (std::move(mps2)))

    /// top turn rate, the rate routes plan their turns within. The planner
    /// slew-limits the reference heading to it. Heading feedback adds to the
    /// planned rate and may pass it, up to the turn rate the drivetrain's free
    /// speed gives. Left out, or zero, routes turn within the rate that drives
    /// the outermost wheel at full speed. On swerve a rate above the drivetrain's
    /// ceiling, an infinite one included, plans at the ceiling.
    ///
    /// @param rad_per_sec the top turn rate, in radians per second; not negative or NaN
    /// @return this `LimitsConfigs`, for chaining
    /// @throws std::invalid_argument if the rate is negative or NaN
    LimitsConfigs& max_angular_velocity(double rad_per_sec) & {
        require_angular_velocity(rad_per_sec);
        max_angular_velocity_rad_s_ = [rad_per_sec] { return rad_per_sec; };
        live_.clear("limits.max_angular_velocity");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(LimitsConfigs, max_angular_velocity, (double rad_per_sec), (rad_per_sec))
    TEMPO_DETAIL_UNIT_SETTER(LimitsConfigs, max_angular_velocity, radians_per_second_t)

    /// top turn rate, read live from `rad_per_sec`.
    ///
    /// @param rad_per_sec supplies the top turn rate, in radians per second, sampled at 5 Hz
    /// @return this `LimitsConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    LimitsConfigs& max_angular_velocity(detail::NumberSupplier supplied) & {
        std::function<double()> rad_per_sec = std::move(supplied).take();
        require_source(rad_per_sec);
        max_angular_velocity_rad_s_ = live_.tunable("limits.max_angular_velocity",
                                                    std::move(rad_per_sec),
                                                    require_angular_velocity);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(LimitsConfigs, max_angular_velocity, (detail::NumberSupplier rad_per_sec), (std::move(rad_per_sec)))

    /// top turn acceleration. Left out, or zero, routes take the robot's full
    /// acceleration over the largest wheel offset. On swerve a limit above the
    /// drivetrain's ceiling, positive infinity included, plans at the ceiling.
    ///
    /// @param rad_per_sec2 the top turn acceleration, in radians per second squared; not
    ///     negative or NaN
    /// @return this `LimitsConfigs`, for chaining
    /// @throws std::invalid_argument if the limit is negative or NaN
    LimitsConfigs& max_angular_acceleration(double rad_per_sec2) & {
        require_angular_acceleration(rad_per_sec2);
        max_angular_acceleration_rad_s2_ = [rad_per_sec2] { return rad_per_sec2; };
        live_.clear("limits.max_angular_acceleration");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(LimitsConfigs, max_angular_acceleration, (double rad_per_sec2),
                       (rad_per_sec2))
    TEMPO_DETAIL_UNIT_SETTER(LimitsConfigs, max_angular_acceleration, radians_per_second_squared_t)

    /// top turn acceleration, read live from `rad_per_sec2`.
    ///
    /// @param rad_per_sec2 supplies the top turn acceleration, in radians per second squared,
    ///     sampled at 5 Hz
    /// @return this `LimitsConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    LimitsConfigs& max_angular_acceleration(detail::NumberSupplier supplied) & {
        std::function<double()> rad_per_sec2 = std::move(supplied).take();
        require_source(rad_per_sec2);
        max_angular_acceleration_rad_s2_ = live_.tunable("limits.max_angular_acceleration",
                                                         std::move(rad_per_sec2),
                                                         require_angular_acceleration);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(LimitsConfigs, max_angular_acceleration,
                       (detail::NumberSupplier rad_per_sec2), (std::move(rad_per_sec2)))

private:
    friend class detail::ConfigAssembler;
    friend struct LimitsConfigsTestAccess;

    static double require_angular_velocity(double value) {
        if (std::isnan(value) || value < 0.0) {
            throw std::invalid_argument("max_angular_velocity_rad_s must not be negative or NaN");
        }
        return value;
    }

    static double require_angular_acceleration(double value) {
        if (std::isnan(value) || value < 0.0) {
            throw std::invalid_argument(
                "max_angular_acceleration_rad_s2 must not be negative or NaN");
        }
        return value;
    }

    // an angular limit that lands in the constraints, on a drivetrain with no
    // robot-wide channel, is a finite number.
    static double require_finite_angular(double value) {
        if (!std::isfinite(value) || value < 0.0) {
            throw std::invalid_argument("angular limit must be finite and non-negative");
        }
        return value;
    }

    static void require_source(const std::function<double()>& source) {
        if (!source) throw std::invalid_argument("a live limit needs a supplier");
    }

    static constexpr const char* kVelocityRefusal = "max velocity must be finite and positive";
    static constexpr const char* kAccelerationRefusal =
        "max acceleration must be finite and positive";
    static constexpr const char* kCentripetalRefusal =
        "max centripetal must be finite and positive";

    static double require_positive(double value, const char* refusal) {
        if (!std::isfinite(value) || value <= 0.0) throw std::invalid_argument(refusal);
        return value;
    }

    static std::optional<double> angular(const std::function<double()>& source) {
        if (!source) return std::nullopt;
        return require_finite_angular(source());
    }

    // whether a linear limit is stated, alone or in a whole constraint set.
    bool states_linear() const {
        return base_.has_value() || static_cast<bool>(max_velocity_mps_)
            || static_cast<bool>(max_acceleration_mps2_)
            || static_cast<bool>(max_centripetal_mps2_);
    }

    /// the constraints these limits ask for, over the ones the drivetrain derives.
    ///
    /// A limit left out keeps `hardware`'s. An acceleration named here resets the
    /// boundary speeds and steer-rate cap and is the default centripetal limit.
    /// With `robot_wide_angular`, the angular setters write the config's robot-wide
    /// channel, so they leave the constraints' angular values at zero. Every limit
    /// is read here, once per build of the config.
    TrajectoryConstraints resolve_against(const std::optional<TrajectoryConstraints>& hardware,
                                          bool robot_wide_angular) const {
        const std::optional<double> angular_velocity =
            robot_wide_angular ? std::nullopt : angular(max_angular_velocity_rad_s_);
        const std::optional<double> angular_acceleration =
            robot_wide_angular ? std::nullopt : angular(max_angular_acceleration_rad_s2_);
        const auto read = [](const std::function<double()>& source) -> std::optional<double> {
            return source ? std::optional<double>(source()) : std::nullopt;
        };
        if (base_) {
            TrajectoryConstraints c = *base_;
            c.max_velocity_mps = read(max_velocity_mps_).value_or(c.max_velocity_mps);
            c.max_acceleration_mps2 = read(max_acceleration_mps2_).value_or(c.max_acceleration_mps2);
            c.max_centripetal_mps2 = read(max_centripetal_mps2_).value_or(c.max_centripetal_mps2);
            if (robot_wide_angular) {
                if (max_angular_velocity_rad_s_) c.max_angular_velocity_rad_s = 0.0;
                if (max_angular_acceleration_rad_s2_) c.max_angular_acceleration_rad_s2 = 0.0;
            } else {
                c.max_angular_velocity_rad_s =
                    angular_velocity.value_or(c.max_angular_velocity_rad_s);
                c.max_angular_acceleration_rad_s2 =
                    angular_acceleration.value_or(c.max_angular_acceleration_rad_s2);
            }
            return c;
        }
        const std::optional<double> velocity = read(max_velocity_mps_);
        const std::optional<double> centripetal = read(max_centripetal_mps2_);
        if (!hardware) {
            if (velocity && !max_acceleration_mps2_) {
                throw std::logic_error(
                    "LimitsConfigs needs .max_acceleration(...) beside .max_velocity(...), "
                    "or a drivetrain to take the acceleration from");
            }
            if (!velocity) {
                throw std::logic_error(
                    "LimitsConfigs needs .max_velocity(...) beside .max_acceleration(...), "
                    "or a drivetrain to take the velocity from");
            }
        }
        if (!max_acceleration_mps2_) {
            // Boundary velocities and the steer-rate cap come from the drivetrain too:
            // they describe the same hardware, not the speed the author picked.
            TrajectoryConstraints inherited = *hardware;
            inherited.max_velocity_mps = velocity.value_or(inherited.max_velocity_mps);
            inherited.max_centripetal_mps2 = centripetal.value_or(inherited.max_centripetal_mps2);
            inherited.max_angular_velocity_rad_s =
                angular_velocity.value_or(inherited.max_angular_velocity_rad_s);
            inherited.max_angular_acceleration_rad_s2 =
                angular_acceleration.value_or(inherited.max_angular_acceleration_rad_s2);
            return inherited;
        }
        const double acceleration = max_acceleration_mps2_();
        TrajectoryConstraints c;
        c.max_velocity_mps = velocity ? *velocity : hardware->max_velocity_mps;
        c.max_acceleration_mps2 = acceleration;
        c.max_centripetal_mps2 = centripetal ? *centripetal : acceleration;
        c.start_velocity_mps = 0.0;
        c.end_velocity_mps = 0.0;
        c.max_angular_velocity_rad_s = angular_velocity.value_or(0.0);
        c.max_angular_acceleration_rad_s2 = angular_acceleration.value_or(0.0);
        return c;
    }

    // each limit is read when the config resolves, and again on every rebuild of
    // a live one; an empty function is a limit left unset.
    std::function<double()> max_velocity_mps_;
    std::function<double()> max_acceleration_mps2_;
    std::function<double()> max_centripetal_mps2_;
    std::function<double()> max_angular_velocity_rad_s_;
    std::function<double()> max_angular_acceleration_rad_s2_;
    std::optional<TrajectoryConstraints> base_;
    detail::LiveValues live_;
};

}  // namespace tempo
