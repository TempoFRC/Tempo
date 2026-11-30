#pragma once

#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

#include "RobotFootprint.h"
#include "detail/ConfigUnits.h"

namespace tempo {

namespace detail { class ConfigAssembler; }

/// the bumpers around a rectangular frame. Thicknesses are measured outward from
/// each frame side (front = +X, back = -X, left = +Y, right = -Y). A plain number
/// is meters; each size also takes a WPILib length unit.
///
/// A side's own thickness beats `thickness(...)` and a corner's own shape beats
/// `round_corners(...)` and `chamfer_corners(...)`, whichever was written first.
/// Between those two the later call wins. Unset sides are 0 and unset corners
/// are square.
///
/// ```cpp
/// auto bumpers = tempo::BumperConfigs{}
///     .thickness(0.083).front_thickness(0.089)
///     .round_corners(0.025)
///     .chamfer_corner(tempo::Corner::BackLeft, 0.04);
/// ```
class BumperConfigs {
public:
    /// no bumpers yet.
    BumperConfigs() = default;

    /// all four sides.
    ///
    /// @param meters bumper thickness, in meters; finite and not negative
    /// @return this `BumperConfigs`, for chaining
    /// @throws std::invalid_argument if the thickness is negative or not finite
    BumperConfigs& thickness(double meters) & {
        all_m_ = require_thickness(meters);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, thickness, (double meters), (meters))
    TEMPO_DETAIL_UNIT_SETTER(BumperConfigs, thickness, meter_t)

    /// the front (+X) side.
    ///
    /// @param meters front bumper thickness, in meters; finite and not negative
    /// @return this `BumperConfigs`, for chaining
    /// @throws std::invalid_argument if the thickness is negative or not finite
    BumperConfigs& front_thickness(double meters) & {
        front_m_ = require_thickness(meters);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, front_thickness, (double meters), (meters))
    TEMPO_DETAIL_UNIT_SETTER(BumperConfigs, front_thickness, meter_t)

    /// the back (-X) side.
    ///
    /// @param meters back bumper thickness, in meters; finite and not negative
    /// @return this `BumperConfigs`, for chaining
    /// @throws std::invalid_argument if the thickness is negative or not finite
    BumperConfigs& back_thickness(double meters) & {
        back_m_ = require_thickness(meters);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, back_thickness, (double meters), (meters))
    TEMPO_DETAIL_UNIT_SETTER(BumperConfigs, back_thickness, meter_t)

    /// the left (+Y) side.
    ///
    /// @param meters left bumper thickness, in meters; finite and not negative
    /// @return this `BumperConfigs`, for chaining
    /// @throws std::invalid_argument if the thickness is negative or not finite
    BumperConfigs& left_thickness(double meters) & {
        left_m_ = require_thickness(meters);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, left_thickness, (double meters), (meters))
    TEMPO_DETAIL_UNIT_SETTER(BumperConfigs, left_thickness, meter_t)

    /// the right (-Y) side.
    ///
    /// @param meters right bumper thickness, in meters; finite and not negative
    /// @return this `BumperConfigs`, for chaining
    /// @throws std::invalid_argument if the thickness is negative or not finite
    BumperConfigs& right_thickness(double meters) & {
        right_m_ = require_thickness(meters);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, right_thickness, (double meters), (meters))
    TEMPO_DETAIL_UNIT_SETTER(BumperConfigs, right_thickness, meter_t)

    /// all four corners, by radius.
    ///
    /// @param radius arc radius, in meters; positive
    /// @return this `BumperConfigs`, for chaining
    /// @throws std::invalid_argument if `radius` is not positive
    BumperConfigs& round_corners(double radius) & {
        all_corners_ = round_shape(radius);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, round_corners, (double radius), (radius))
    TEMPO_DETAIL_UNIT_SETTER(BumperConfigs, round_corners, meter_t)

    /// all four corners, by how much is cut off each edge.
    ///
    /// @param size length cut off each adjacent edge, in meters; positive
    /// @return this `BumperConfigs`, for chaining
    /// @throws std::invalid_argument if `size` is not positive
    BumperConfigs& chamfer_corners(double size) & {
        all_corners_ = chamfer_shape(size);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, chamfer_corners, (double size), (size))
    TEMPO_DETAIL_UNIT_SETTER(BumperConfigs, chamfer_corners, meter_t)

    /// one corner, by radius.
    ///
    /// @param corner the corner to shape
    /// @param radius arc radius, in meters; positive
    /// @return this `BumperConfigs`, for chaining
    /// @throws std::invalid_argument if `radius` is not positive
    BumperConfigs& round_corner(Corner corner, double radius) & {
        corners_[index(corner)] = round_shape(radius);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, round_corner, (Corner corner, double radius), (corner, radius))

    /// one corner, by how much is cut off each edge.
    ///
    /// @param corner the corner to shape
    /// @param size length cut off each adjacent edge, in meters; positive
    /// @return this `BumperConfigs`, for chaining
    /// @throws std::invalid_argument if `size` is not positive
    BumperConfigs& chamfer_corner(Corner corner, double size) & {
        corners_[index(corner)] = chamfer_shape(size);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, chamfer_corner, (Corner corner, double size), (corner, size))

#if TEMPO_CONFIG_UNITS_SEASON > 0
    /// one corner, by radius in any length unit.
    ///
    /// @param corner the corner to shape
    /// @param radius arc radius; positive
    /// @return this `BumperConfigs`, for chaining
    /// @throws std::invalid_argument if `radius` is not positive
    BumperConfigs& round_corner(Corner corner, detail::config_units::meter_t radius) & {
        return round_corner(corner, radius.value());
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, round_corner,
                       (Corner corner, detail::config_units::meter_t radius),
                       (corner, radius.value()))

    /// one corner, by how much is cut off each edge, in any length unit.
    ///
    /// @param corner the corner to shape
    /// @param size length cut off each adjacent edge; positive
    /// @return this `BumperConfigs`, for chaining
    /// @throws std::invalid_argument if `size` is not positive
    BumperConfigs& chamfer_corner(Corner corner, detail::config_units::meter_t size) & {
        return chamfer_corner(corner, size.value());
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, chamfer_corner,
                       (Corner corner, detail::config_units::meter_t size),
                       (corner, size.value()))
#endif

    /// one corner stays sharp, whatever the all-corners setting says.
    ///
    /// @param corner the corner to keep square
    /// @return this `BumperConfigs`, for chaining
    BumperConfigs& square_corner(Corner corner) & {
        corners_[index(corner)] = detail::CornerShape{};
        return *this;
    }
    TEMPO_DETAIL_CHAIN(BumperConfigs, square_corner, (Corner corner), (corner))

    /// the front (+X) bumper thickness.
    ///
    /// @return the thickness, in meters
    double front_m() const { return front_m_.value_or(all_m_.value_or(0.0)); }
    /// the back (-X) bumper thickness.
    ///
    /// @return the thickness, in meters
    double back_m() const { return back_m_.value_or(all_m_.value_or(0.0)); }
    /// the left (+Y) bumper thickness.
    ///
    /// @return the thickness, in meters
    double left_m() const { return left_m_.value_or(all_m_.value_or(0.0)); }
    /// the right (-Y) bumper thickness.
    ///
    /// @return the thickness, in meters
    double right_m() const { return right_m_.value_or(all_m_.value_or(0.0)); }

private:
    friend class detail::ConfigAssembler;

    static constexpr std::size_t index(Corner corner) { return static_cast<std::size_t>(corner); }

    static double require_thickness(double meters) {
        if (!std::isfinite(meters) || meters < 0.0) {
            throw std::invalid_argument("bumper thickness must be finite and >= 0");
        }
        return meters;
    }

    static detail::CornerShape round_shape(double radius) {
        if (!(radius > 0.0)) throw std::invalid_argument("round radius must be positive");
        return {detail::CornerShape::Kind::Round, radius};
    }

    static detail::CornerShape chamfer_shape(double size) {
        if (!(size > 0.0)) throw std::invalid_argument("chamfer size must be positive");
        return {detail::CornerShape::Kind::Chamfer, size};
    }

    /// each corner's shape, in the order of `Corner`.
    std::array<detail::CornerShape, 4> resolved_corners() const {
        std::array<detail::CornerShape, 4> out;
        for (std::size_t i = 0; i < out.size(); ++i) {
            out[i] = corners_[i].value_or(all_corners_.value_or(detail::CornerShape{}));
        }
        return out;
    }

    std::optional<double> all_m_;
    std::optional<double> front_m_;
    std::optional<double> back_m_;
    std::optional<double> left_m_;
    std::optional<double> right_m_;
    std::optional<detail::CornerShape> all_corners_;
    std::array<std::optional<detail::CornerShape>, 4> corners_;
};

}  // namespace tempo
