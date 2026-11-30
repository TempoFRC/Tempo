#pragma once

#include <string>

#include "Facade.h"
#include "Mirroring.h"
#include "Types.h"

namespace tempo {

/// Field dimensions, zone membership, and alliance mirroring from the game
/// pack loaded by `Tempo`.
class Field {
public:
    Field() = delete;

    /// field length, from the loaded game pack.
    ///
    /// @return the field length, in meters
    static double length() { return Tempo::pack().field_length_m(); }

    /// field width, from the loaded game pack.
    ///
    /// @return the field width, in meters
    static double width() { return Tempo::pack().field_width_m(); }

    /// whether `point`, a WPILib Translation2d, is inside the named zone.
    ///
    /// @param zone_id the zone's id in the game pack
    /// @param point the point to test, in the field frame
    /// @return true when the point is inside the zone
    template <detail::TranslationLike T>
    static bool contains(const std::string& zone_id, const T& point) {
        return Tempo::pack().point_in_zone(point, zone_id);
    }

    /// `value`, a WPILib Translation2d or Pose2d, mirrored to the other
    /// alliance about the pack's mirroring center. The field center itself is
    /// `tempo::wpi::field_center()`.
    ///
    /// @param value the point or pose to mirror
    /// @return the mirrored value, of the type given
    template <class T>
        requires detail::TranslationLike<T> || detail::PoseLike<T>
    static T mirror(const T& value) {
        const detail::Point2d center = detail::GeometryAccess::field_center(Tempo::pack());
        const int symmetry = Tempo::pack().symmetry_code();
        if constexpr (detail::PoseLike<T>) {
            return detail::make_pose<T>(detail::mirror(detail::pose_of(value), center, symmetry));
        } else {
            return detail::make_point<T>(detail::mirror(detail::point_of(value), center, symmetry));
        }
    }
};

} // namespace tempo
