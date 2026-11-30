#pragma once

#include <array>
#include <cmath>
#include <initializer_list>
#include <map>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <vector>

#include "Types.h"
#include "detail/ConfigUnits.h"
#include "detail/CoreMath.h"

namespace tempo {

/// the robot's whole outline as an exact polygon in the robot frame (+X forward,
/// +Y left, origin at center), given to `TempoConfig::with_footprint(...)`. The C++
/// counterpart to Java/Python `RobotFootprint`, same geometry, so the three
/// wrappers derive the same `circumradius_m()` (what the planner uses for obstacle
/// clearance, the only footprint measure that is rotation-safe) from the same
/// robot description.

/// the four frame corners, named in the robot frame.
enum class Corner {
    FrontLeft,  ///< the front-left corner (+X, +Y).
    FrontRight, ///< the front-right corner (+X, -Y).
    BackLeft,   ///< the back-left corner (-X, +Y).
    BackRight   ///< the back-right corner (-X, -Y).
};

namespace detail {

class ConfigAssembler;

/// how one bumper corner is cut: sharp, a straight bevel taking `size_m` off each
/// edge, or a circular arc of radius `size_m`.
struct CornerShape {
    enum class Kind { Square, Chamfer, Round };
    Kind kind = Kind::Square;
    double size_m = 0.0;
};

}  // namespace detail

/// the full robot outline, bumpers included, exposing the exact polygon and the
/// `circumradius_m()` the planner uses for obstacle clearance. A plain number is
/// meters; each size also takes a WPILib length unit.
class RobotFootprint {
public:
    /// a rectangular outside footprint.
    ///
    /// @param width_m total left-to-right size (Y), in meters; positive
    /// @param length_m total front-to-back size (X), in meters; positive
    /// @return the footprint
    /// @throws std::invalid_argument if a dimension is not positive
    static RobotFootprint rectangle(double width_m, double length_m) {
        if (width_m <= 0.0 || length_m <= 0.0)
            throw std::invalid_argument("footprint dimensions must be positive");
        double x = length_m / 2.0, y = width_m / 2.0;
        return from_vertices({{x, -y}, {x, y}, {-x, y}, {-x, -y}});
    }
    /// a square outside footprint.
    ///
    /// @param side_m total side length, in meters; positive
    /// @return the footprint
    static RobotFootprint square(double side_m) { return rectangle(side_m, side_m); }
    /// a round-frame robot.
    ///
    /// @param radius_m distance from the center to the outer edge, in meters; positive
    /// @return the footprint, a 32-sided polygon
    /// @throws std::invalid_argument if `radius_m` is not positive
    static RobotFootprint circle(double radius_m) {
        if (radius_m <= 0.0) throw std::invalid_argument("circle radius must be positive");
        std::vector<detail::Point2d> v;
        for (int i = 0; i < kCircleSegments; ++i) {
            double a = 2.0 * std::numbers::pi * i / kCircleSegments;
            v.emplace_back(radius_m * detail::core_cos(a), radius_m * detail::core_sin(a));
        }
        return RobotFootprint(std::move(v), radius_m);
    }
    /// a regular hexagon with flats centered on the axes.
    ///
    /// @param inradius_m distance from the center to a flat side's midpoint (apothem), in
    ///     meters; positive
    /// @return the footprint
    /// @throws std::invalid_argument if `inradius_m` is not positive
    static RobotFootprint hexagon(double inradius_m) {
        if (inradius_m <= 0.0) throw std::invalid_argument("hexagon inradius must be positive");
        double circ = inradius_m / detail::core_cos(std::numbers::pi / 6.0);
        std::vector<detail::Point2d> v;
        for (int i = 0; i < 6; ++i) {
            double a = std::numbers::pi / 6.0 + 2.0 * std::numbers::pi * i / 6.0;
            v.emplace_back(circ * detail::core_cos(a), circ * detail::core_sin(a));
        }
        return RobotFootprint(std::move(v), circ);
    }
    /// a custom outline: robot-frame WPILib Translation2d vertices.
    ///
    /// @param vertices at least three outline vertices in the robot frame, in meters
    /// @return the footprint
    /// @throws std::invalid_argument if fewer than three vertices are given
    template <detail::TranslationLike T>
    static RobotFootprint polygon(const std::vector<T>& vertices) {
        return polygon(lowered(vertices));
    }
    /// a custom outline: robot-frame WPILib Translation2d vertices.
    ///
    /// @param vertices at least three outline vertices in the robot frame, in meters
    /// @return the footprint
    /// @throws std::invalid_argument if fewer than three vertices are given
    template <detail::TranslationLike T>
    static RobotFootprint polygon(std::initializer_list<T> vertices) {
        return polygon(lowered(std::vector<T>(vertices)));
    }

#if TEMPO_CONFIG_UNITS_SEASON > 0
    /// a rectangular outside footprint, in any length unit.
    ///
    /// @param width total left-to-right size (Y); positive
    /// @param length total front-to-back size (X); positive
    /// @return the footprint
    /// @throws std::invalid_argument if a dimension is not positive
    static RobotFootprint rectangle(detail::config_units::meter_t width,
                                    detail::config_units::meter_t length) {
        return rectangle(width.value(), length.value());
    }
    /// a square outside footprint, in any length unit.
    ///
    /// @param side total side length; positive
    /// @return the footprint
    static RobotFootprint square(detail::config_units::meter_t side) {
        return square(side.value());
    }
    /// a round-frame robot, in any length unit.
    ///
    /// @param radius distance from the center to the outer edge; positive
    /// @return the footprint, a 32-sided polygon
    /// @throws std::invalid_argument if `radius` is not positive
    static RobotFootprint circle(detail::config_units::meter_t radius) {
        return circle(radius.value());
    }
    /// a regular hexagon with flats centered on the axes, in any length unit.
    ///
    /// @param inradius distance from the center to a flat side's midpoint; positive
    /// @return the footprint
    /// @throws std::invalid_argument if `inradius` is not positive
    static RobotFootprint hexagon(detail::config_units::meter_t inradius) {
        return hexagon(inradius.value());
    }
#endif

    /// Farthest distance from center to any outline point (rotation-safe clearance).
    ///
    /// @return the circumradius, in meters
    double circumradius_m() const { return circumradius_m_; }

private:
    friend struct detail::GeometryAccess;
    friend class detail::ConfigAssembler;
    template <class T>
    static std::vector<detail::Point2d> lowered(const std::vector<T>& vertices) {
        std::vector<detail::Point2d> out;
        out.reserve(vertices.size());
        for (const T& v : vertices) out.push_back(detail::point_of(v));
        return out;
    }
    /// a rectangular frame grown by its bumpers, corners in the order front-left,
    /// front-right, back-left, back-right.
    static RobotFootprint framed(double width_m, double length_m, double front_m, double back_m,
                                 double left_m, double right_m,
                                 const std::array<detail::CornerShape, 4>& corners) {
        double half_len = length_m / 2.0, half_wid = width_m / 2.0;
        double xF = half_len + front_m, xB = -(half_len + back_m);
        double yL = half_wid + left_m, yR = -(half_wid + right_m);
        std::vector<detail::Point2d> v;  // walk CCW
        add_corner(v, {xF, yR}, 1, 0, 0, 1, corners[1]);
        add_corner(v, {xF, yL}, 0, 1, -1, 0, corners[0]);
        add_corner(v, {xB, yL}, -1, 0, 0, -1, corners[2]);
        add_corner(v, {xB, yR}, 0, -1, 1, 0, corners[3]);
        RobotFootprint footprint = from_vertices(std::move(v));
        footprint.frame_and_bumpers_m_ =
            std::array<double, 6>{length_m, width_m, front_m, back_m, left_m, right_m};
        return footprint;
    }
    static RobotFootprint polygon(std::vector<detail::Point2d> vertices) {
        if (vertices.size() < 3) throw std::invalid_argument("footprint polygon needs >= 3 vertices");
        return from_vertices(std::move(vertices));
    }
    /// the outline the planner reads (`tempo::wpi::vertices`).
    const std::vector<detail::Point2d>& vertices() const { return vertices_; }
    /// the rectangular drivetrain frame the outline wraps and its bumpers, {length, width,
    /// front, back, left, right} in meters, empty when unknown.
    const std::optional<std::array<double, 6>>& frame_and_bumpers_m() const {
        return frame_and_bumpers_m_;
    }
    static constexpr int kRoundCornerSegments = 4;
    static constexpr int kCircleSegments = 32;

    RobotFootprint(std::vector<detail::Point2d> v, double circ)
        : vertices_(std::move(v)), circumradius_m_(circ) {
        if (circumradius_m_ <= 0.0)
            throw std::invalid_argument("footprint circumradius must be positive");
    }
    static RobotFootprint from_vertices(std::vector<detail::Point2d> v) {
        double max = 0.0;
        for (const auto& p : v) max = std::max(max, detail::core_hypot(p.x_m, p.y_m));
        return RobotFootprint(std::move(v), max);
    }
    static void add_corner(std::vector<detail::Point2d>& out, detail::Point2d corner, double dinX, double dinY,
                           double doutX, double doutY, detail::CornerShape style) {
        double cx = corner.x_m, cy = corner.y_m;
        if (style.kind == detail::CornerShape::Kind::Square) {
            out.push_back(corner);
            return;
        }
        if (style.kind == detail::CornerShape::Kind::Chamfer) {
            double t = style.size_m;
            out.emplace_back(cx - dinX * t, cy - dinY * t);
            out.emplace_back(cx + doutX * t, cy + doutY * t);
            return;
        }
        double rad = style.size_m;
        double ex = cx - dinX * rad, ey = cy - dinY * rad;       // entering tangent
        double centerX = cx + (doutX - dinX) * rad;
        double centerY = cy + (doutY - dinY) * rad;
        double v0x = ex - centerX, v0y = ey - centerY;
        for (int i = 0; i <= kRoundCornerSegments; ++i) {
            double a = (std::numbers::pi / 2.0) * i / kRoundCornerSegments;
            double cos = detail::core_cos(a), sin = detail::core_sin(a);
            // Callers pass axis-aligned directions, so one of v0x and v0y is exactly
            // zero and each sum below has a zero product: a fused multiply-add
            // rounds it as the separate operations do. The volatile stores keep
            // every product rounded before its sum, as Java and Python round
            // them, for a caller whose directions are not axis-aligned. The other
            // products here scale by 0, 1 or 2 and are exact either way.
            volatile double xc = v0x * cos, ys = v0y * sin, xs = v0x * sin, yc = v0y * cos;
            out.emplace_back(centerX + (xc - ys), centerY + (xs + yc));
        }
    }

    std::vector<detail::Point2d> vertices_;

    std::optional<std::array<double, 6>> frame_and_bumpers_m_;
    double circumradius_m_;
};

} // namespace tempo
