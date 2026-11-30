#pragma once

#include <stdexcept>

#include "KeepIn.h"
#include "Replanner.h"  // AvoidRegion
#include "Types.h"

namespace tempo {

/// an area of the field. The method it is passed to decides what the planner
/// does with it:
///
/// ```cpp
/// .avoid(Region::circle(kHub, 0.6096))
/// .stay_within(Region::rectangle(0, 0, 8, 8))
/// ```
///
/// Both `avoid` and `stay_within` accept this value, lowering it to
/// `AvoidRegion` or `KeepIn` at the call site.
///
/// Coordinates are in the authoring alliance's field frame; Tempo mirrors them
/// for the opposite alliance. Only convex shapes are representable. Keep-in
/// constraints erode the region by the robot radius to contain the footprint
/// at any heading.
class Region {
public:
    /// the region's shape: an axis-aligned rectangle, a circle, or an
    /// axis-aligned square.
    enum class Kind { Rect, Circle, Square };

    /// rectangular bounds of a named element in the configured game pack: a zone,
    /// an obstacle, whatever the pack calls it. Resolved when called, so
    /// `Tempo::configure(...)` must have run.
    ///
    /// @param zone the pack element to take the bounds of
    /// @return the element's bounding rectangle
    /// @throws std::runtime_error if the game pack has no element with that id
    static Region zone(const Zone& zone);

    /// an axis-aligned rectangle, in meters.
    ///
    /// @param min_x the left edge, in meters
    /// @param min_y the bottom edge, in meters
    /// @param max_x the right edge, in meters; greater than `min_x`
    /// @param max_y the top edge, in meters; greater than `min_y`
    /// @return the region
    /// @throws std::invalid_argument if a min is not strictly less than its max
    static Region rectangle(double min_x, double min_y, double max_x, double max_y) {
        if (min_x >= max_x || min_y >= max_y) {
            throw std::invalid_argument(
                "region rectangle: min_x/min_y must be strictly less than max_x/max_y");
        }
        Region r;
        r.kind_ = Kind::Rect;
        r.a_ = min_x; r.b_ = min_y; r.c_ = max_x; r.d_ = max_y;
        return r;
    }

    /// the rectangle between two WPILib Translation2d corners.
    ///
    /// @param bottom_left the corner with the smaller x and y
    /// @param top_right the corner with the larger x and y
    /// @return the region
    /// @throws std::invalid_argument if `bottom_left` is not below and left of `top_right`
    template <detail::TranslationLike T>
    static Region rectangle(const T& bottom_left, const T& top_right) {
        const detail::Point2d a = detail::point_of(bottom_left), b = detail::point_of(top_right);
        return rectangle(a.x_m, a.y_m, b.x_m, b.y_m);
    }

    /// a disc around (`center_x`, `center_y`), in meters.
    ///
    /// @param center_x x of the center, in meters
    /// @param center_y y of the center, in meters
    /// @param radius the radius, in meters; positive
    /// @return the region
    /// @throws std::invalid_argument if `radius` is not positive
    static Region circle(double center_x, double center_y, double radius) {
        if (!(radius > 0.0)) {
            throw std::invalid_argument("region circle: radius must be positive");
        }
        Region r;
        r.kind_ = Kind::Circle;
        r.a_ = center_x; r.b_ = center_y; r.c_ = radius;
        return r;
    }

    /// a circle about a WPILib Translation2d.
    ///
    /// @param center the center
    /// @param radius the radius, in meters; positive
    /// @return the region
    /// @throws std::invalid_argument if `radius` is not positive
    template <detail::TranslationLike T>
    static Region circle(const T& center, double radius) {
        const detail::Point2d c = detail::point_of(center);
        return circle(c.x_m, c.y_m, radius);
    }

    /// an axis-aligned square around (`center_x`, `center_y`), in meters.
    ///
    /// @param center_x x of the center, in meters
    /// @param center_y y of the center, in meters
    /// @param side_length the length of each side, in meters; positive
    /// @return the region
    /// @throws std::invalid_argument if `side_length` is not positive
    static Region square(double center_x, double center_y, double side_length) {
        if (!(side_length > 0.0)) {
            throw std::invalid_argument("region square: side length must be positive");
        }
        Region r;
        r.kind_ = Kind::Square;
        r.a_ = center_x; r.b_ = center_y; r.c_ = side_length;
        return r;
    }

    /// a square about a WPILib Translation2d.
    ///
    /// @param center the center
    /// @param side_length the length of each side, in meters; positive
    /// @return the region
    /// @throws std::invalid_argument if `side_length` is not positive
    template <detail::TranslationLike T>
    static Region square(const T& center, double side_length) {
        const detail::Point2d c = detail::point_of(center);
        return square(c.x_m, c.y_m, side_length);
    }

    /// which shape this region is.
    ///
    /// @return the shape
    Kind kind() const { return kind_; }

    /// a copy grown outward by `margin` meters. A square's side grows by twice
    /// the margin.
    ///
    /// @param margin how far to grow each edge or the radius outward, in meters
    /// @return the grown copy; this region is unchanged
    Region grown_by(double margin) const {
        Region r = *this;
        switch (kind_) {
            case Kind::Rect:
                r.a_ -= margin; r.b_ -= margin; r.c_ += margin; r.d_ += margin;
                return r;
            case Kind::Circle:
                r.c_ += margin;
                return r;
            case Kind::Square:
                r.c_ += 2 * margin;
                return r;
        }
        return r;
    }

    /// this region as a keep-in constraint. A square lowers to its rectangle,
    /// the planner has no square keep-in case, and they cover the same area.
    ///
    /// @return the keep-in constraint covering this region
    KeepIn as_keep_in() const {
        switch (kind_) {
            case Kind::Rect:
                return KeepIn::rectangle(a_, b_, c_, d_);
            case Kind::Circle:
                return KeepIn::circle(a_, b_, c_);
            case Kind::Square: {
                double half = c_ / 2.0;
                return KeepIn::rectangle(a_ - half, b_ - half, a_ + half, b_ + half);
            }
        }
        throw std::logic_error("Region::as_keep_in: unhandled Kind");
    }

    /// this region as an avoid region. A square lowers to its rectangle here too:
    /// C++'s `AvoidRegion` has no square case (Java's `AvoidZone` does), and the
    /// two cover the same area.
    ///
    /// @return the avoid region covering this region
    AvoidRegion as_avoid_region() const {
        switch (kind_) {
            case Kind::Rect:
                return AvoidRegion::rectangle(a_, b_, c_, d_);
            case Kind::Circle:
                return AvoidRegion::circle(a_, b_, c_);
            case Kind::Square: {
                double half = c_ / 2.0;
                return AvoidRegion::rectangle(a_ - half, b_ - half, a_ + half, b_ + half);
            }
        }
        throw std::logic_error("Region::as_avoid_region: unhandled Kind");
    }

private:
    Kind kind_ = Kind::Rect;
    // Rect: min_x, min_y, max_x, max_y. Circle: cx, cy, radius. Square: cx, cy, side.
    double a_ = 0.0, b_ = 0.0, c_ = 0.0, d_ = 0.0;
};

} // namespace tempo
