#pragma once

#include <string>
#include <utility>

namespace tempo {

/// a reference to a named pack element (zone/obstacle/avoid zone) by id, used
/// with the Composer `stay_within` API.
struct Zone {
    /// the element's id in the game pack.
    std::string id;
    /// a reference to the pack element named `id`. The id is resolved against
    /// the loaded game pack when the route uses it.
    ///
    /// @param id the element's id in the game pack
    /// @return the zone reference
    static Zone named(std::string id) { return Zone{std::move(id)}; }
};

/// a convex region the planned path must stay inside, the keep-in mirror of an
/// avoid zone (Composer `stay_within`). Rectangles and circles only. The planner
/// erodes the region by the robot radius to keep the footprint inside at any heading.
struct KeepIn {
    /// the region's shape: an axis-aligned rectangle or a circle.
    enum class Kind { Rect, Circle };

    /// which shape this region is. Defaults to `Rect`.
    Kind kind = Kind::Rect;
    /// `Rect` only: the corners, bottom-left (`min_x`, `min_y`) to top-right
    /// (`max_x`, `max_y`), in meters.
    double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;  // Rect
    /// `Circle` only: the center (`center_x`, `center_y`) and `radius_m`, in meters.
    double center_x = 0.0, center_y = 0.0, radius_m = 0.0;      // Circle

    /// a rectangular keep-in region, in meters.
    ///
    /// @param min_x the left edge, in meters
    /// @param min_y the bottom edge, in meters
    /// @param max_x the right edge, in meters
    /// @param max_y the top edge, in meters
    /// @return the keep-in region
    static KeepIn rectangle(double min_x, double min_y, double max_x, double max_y) {
        KeepIn k;
        k.kind = Kind::Rect;
        k.min_x = min_x;
        k.min_y = min_y;
        k.max_x = max_x;
        k.max_y = max_y;
        return k;
    }

    /// a circular keep-in region, in meters.
    ///
    /// @param center_x x of the center, in meters
    /// @param center_y y of the center, in meters
    /// @param radius_m the radius, in meters
    /// @return the keep-in region
    static KeepIn circle(double center_x, double center_y, double radius_m) {
        KeepIn k;
        k.kind = Kind::Circle;
        k.center_x = center_x;
        k.center_y = center_y;
        k.radius_m = radius_m;
        return k;
    }

    /// a copy grown outward by `margin` meters.
    ///
    /// @param margin how far to grow each edge or the radius outward, in meters
    /// @return the grown copy; this region is unchanged
    KeepIn grown_by(double margin) const {
        if (kind == Kind::Rect) {
            return rectangle(min_x - margin, min_y - margin, max_x + margin, max_y + margin);
        }
        return circle(center_x, center_y, radius_m + margin);
    }
};

} // namespace tempo
