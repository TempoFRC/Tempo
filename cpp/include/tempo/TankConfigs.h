#pragma once

#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "DcMotor.h"
#include "detail/ConfigUnits.h"
#include "detail/DriveModels.h"

namespace tempo {

namespace detail { class ConfigAssembler; }

/// one side of a tank drivetrain. Needs the motor, gear ratio, wheel radius and
/// stator current limit; the motor count defaults to 1.
///
/// ```cpp
/// auto side = tempo::TankSideConfigs{}
///     .motor(tempo::DcMotor::kraken_x60()).motor_count(2).ratio(8.45)
///     .wheel_radius(0.0762).stator_current_limit(60.0);
/// ```
class TankSideConfigs {
public:
    /// a side with nothing set.
    TankSideConfigs() = default;

    /// the drive motor, before the gear reduction.
    ///
    /// @param base_motor one drive motor before reduction
    /// @return this `TankSideConfigs`, for chaining
    TankSideConfigs& motor(DcMotor base_motor) & {
        motor_ = base_motor;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TankSideConfigs, motor, (DcMotor base_motor), (base_motor))

    /// how many motors drive this side. Defaults to 1.
    ///
    /// @param count motors on this side; at least 1
    /// @return this `TankSideConfigs`, for chaining
    /// @throws std::invalid_argument if `count` is below 1
    TankSideConfigs& motor_count(int count) & {
        if (count < 1) throw std::invalid_argument("differential side needs >= 1 motor");
        motor_count_ = count;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TankSideConfigs, motor_count, (int count), (count))

    /// the drive gear ratio.
    ///
    /// @param value motor rotations per wheel rotation; finite and positive
    /// @return this `TankSideConfigs`, for chaining
    /// @throws std::invalid_argument if the ratio is not finite and positive
    TankSideConfigs& ratio(double value) & {
        detail::ModuleModel::validate_ratio(value);
        ratio_ = value;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TankSideConfigs, ratio, (double value), (value))

    /// the wheel radius.
    ///
    /// @param meters wheel radius, in meters; finite and positive
    /// @return this `TankSideConfigs`, for chaining
    /// @throws std::invalid_argument if the radius is not finite and positive
    TankSideConfigs& wheel_radius(double meters) & {
        if (!std::isfinite(meters) || meters <= 0.0)
            throw std::invalid_argument("wheel_radius_m must be finite and positive");
        wheel_radius_m_ = meters;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TankSideConfigs, wheel_radius, (double meters), (meters))
    TEMPO_DETAIL_UNIT_SETTER(TankSideConfigs, wheel_radius, meter_t)

    /// the stator current limit of each motor on this side.
    ///
    /// @param amps stator current limit per motor, in amps; finite and positive
    /// @return this `TankSideConfigs`, for chaining
    /// @throws std::invalid_argument if the limit is not finite and positive
    TankSideConfigs& stator_current_limit(double amps) & {
        if (!std::isfinite(amps) || amps <= 0.0)
            throw std::invalid_argument("drive_current_limit_a must be finite and positive");
        stator_limit_a_ = amps;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TankSideConfigs, stator_current_limit, (double amps), (amps))
    TEMPO_DETAIL_UNIT_SETTER(TankSideConfigs, stator_current_limit, ampere_t)

private:
    friend class TankConfigs;

    detail::DifferentialSideModel model(const char* label) const {
        const std::string missing = detail::join_unset({{"motor", !motor_},
                                                         {"ratio", !ratio_},
                                                         {"wheel_radius", !wheel_radius_m_},
                                                         {"stator_current_limit", !stator_limit_a_}});
        if (!missing.empty()) {
            throw std::invalid_argument(
                std::string("TankSideConfigs needs motor, ratio, wheel_radius and"
                            " stator_current_limit; the ")
                + label + " side is missing " + missing);
        }
        detail::DifferentialSideModel out;
        out.drive_motor = motor_->with_reduction(*ratio_);
        out.motor_count = motor_count_;
        out.wheel_radius_m = *wheel_radius_m_;
        out.drive_current_limit_a = *stator_limit_a_;
        return out;
    }

    std::optional<DcMotor> motor_;
    int motor_count_ = 1;
    std::optional<double> ratio_;
    std::optional<double> wheel_radius_m_;
    std::optional<double> stator_limit_a_;
};

/// a tank drivetrain. Needs both sides, the top speed and the track width; the
/// grip defaults to 1.1 (Colson on carpet).
///
/// ```cpp
/// auto tank = tempo::TankConfigs{}.left(side).right(side).top_speed(5.2).track_width(0.6);
/// ```
class TankConfigs {
public:
    /// a tank drivetrain with nothing set.
    TankConfigs() = default;

    /// the left side.
    ///
    /// @param side the left gearbox
    /// @return this `TankConfigs`, for chaining
    TankConfigs& left(const TankSideConfigs& side) & {
        left_ = side;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TankConfigs, left, (const TankSideConfigs& side), (side))

    /// the right side.
    ///
    /// @param side the right gearbox
    /// @return this `TankConfigs`, for chaining
    TankConfigs& right(const TankSideConfigs& side) & {
        right_ = side;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TankConfigs, right, (const TankSideConfigs& side), (side))

    /// the robot's real top speed at 12 V.
    ///
    /// @param mps measured top speed at 12 V, in meters per second; finite and positive
    /// @return this `TankConfigs`, for chaining
    /// @throws std::invalid_argument if the speed is not finite and positive
    TankConfigs& top_speed(double mps) & {
        if (!std::isfinite(mps) || mps <= 0.0)
            throw std::invalid_argument("max_drive_speed_mps must be finite and positive");
        top_speed_mps_ = mps;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TankConfigs, top_speed, (double mps), (mps))
    TEMPO_DETAIL_UNIT_SETTER(TankConfigs, top_speed, meters_per_second_t)

    /// the distance between the left and right wheels.
    ///
    /// @param meters track width, in meters; finite and positive
    /// @return this `TankConfigs`, for chaining
    /// @throws std::invalid_argument if the width is not finite and positive
    TankConfigs& track_width(double meters) & {
        if (!std::isfinite(meters) || meters <= 0.0)
            throw std::invalid_argument("track_width_m must be finite and positive");
        track_width_m_ = meters;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TankConfigs, track_width, (double meters), (meters))
    TEMPO_DETAIL_UNIT_SETTER(TankConfigs, track_width, meter_t)

    /// the wheel's grip on the carpet. Defaults to 1.1.
    ///
    /// @param value coefficient of friction; finite and positive
    /// @return this `TankConfigs`, for chaining
    /// @throws std::invalid_argument if the value is not finite and positive
    TankConfigs& cof(double value) & {
        if (!std::isfinite(value) || value <= 0.0)
            throw std::invalid_argument("wheel_cof must be finite and positive");
        cof_ = value;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TankConfigs, cof, (double value), (value))

private:
    friend class detail::ConfigAssembler;

    detail::DifferentialModel model() const {
        const std::string missing = detail::join_unset({{"left", !left_},
                                                         {"right", !right_},
                                                         {"top_speed", !top_speed_mps_},
                                                         {"track_width", !track_width_m_}});
        if (!missing.empty()) {
            throw std::invalid_argument(
                "TankConfigs needs left, right, top_speed and track_width; missing " + missing);
        }
        return detail::DifferentialModel(left_->model("left"), right_->model("right"),
                                         *top_speed_mps_, *track_width_m_, cof_);
    }

    std::optional<TankSideConfigs> left_;
    std::optional<TankSideConfigs> right_;
    std::optional<double> top_speed_mps_;
    std::optional<double> track_width_m_;
    double cof_ = 1.1;
};

}  // namespace tempo
