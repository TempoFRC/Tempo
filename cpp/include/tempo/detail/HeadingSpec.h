#pragma once

#include <functional>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "../Mirroring.h"
#include "../Types.h"

namespace tempo {
namespace detail {

/// the baked heading profile for one segment, mirroring the Rust
/// `HeadingSpec`. Nothing authors one directly: a waypoint heading and
/// `.rotation_target(...)` lower to this on the way to the native side. A starting heading plus
/// ascending keyframes pin the commanded angle at path fractions; the core
/// interpolates under any `max_turn_rate_rad_s` cap. An empty keyframe list
/// holds `start_heading_rad` unless `free_heading` is set; `face_travel`
/// couples heading to the path tangent and ignores keyframes. Angles are plain
/// radians (WPILib-free core).
struct HeadingSpec {
    /// One pinned heading along the segment.
    ///
    ///   * `at_fraction`: path fraction in [0, 1] where this angle applies.
    ///   * `angle_rad`: commanded field-frame heading (radians).
    ///   * `max_turn_rate_rad_s`: optional cap on angular velocity reaching this
    ///     keyframe; `std::nullopt` = no cap (maps to NaN on the wire).
    struct Keyframe {
        double at_fraction = 0.0;
        double angle_rad = 0.0;
        std::optional<double> max_turn_rate_rad_s;

        bool operator==(const Keyframe& o) const {
            return at_fraction == o.at_fraction && angle_rad == o.angle_rad
                && max_turn_rate_rad_s == o.max_turn_rate_rad_s;
        }
        bool operator!=(const Keyframe& o) const { return !(*this == o); }
    };

    /// one Rotation Lock or Key: `at_fraction` of the leg's path distance, in
    /// [0, 1], and `key` true for a Key, false for a Lock.
    struct LockMarker {
        double at_fraction = 0.0;
        bool key = false;

        bool operator==(const LockMarker& o) const {
            return at_fraction == o.at_fraction && key == o.key;
        }
        bool operator!=(const LockMarker& o) const { return !(*this == o); }
    };

    /// initial robot heading (radians) at the start of the segment.
    double start_heading_rad = 0.0;
    /// differential drive: face the travel direction; `keyframes` are ignored.
    bool face_travel = false;
    /// the leg requires no heading (`to(x, y)`, and no rotation target, aim or
    /// face travel decides it): the core chooses one,
    /// holding when nothing later requires a heading and otherwise turning
    /// toward the next required heading. Serialized only when set.
    bool free_heading = false;
    /// heading keyframes, ascending by `at_fraction`. Empty means hold
    /// `start_heading_rad` for the entire segment.
    std::vector<Keyframe> keyframes;
    /// Rotation Locks and Keys in authored order; the core resolves them
    /// across legs.
    std::vector<LockMarker> rotation_locks;

    HeadingSpec() = default;
    HeadingSpec(double start_heading_rad_, bool face_travel_,
                    std::vector<Keyframe> keyframes_)
        : start_heading_rad(start_heading_rad_),
          face_travel(face_travel_),
          keyframes(std::move(keyframes_)) {}

    /// hold a constant heading for the whole segment (no keyframes).
    static HeadingSpec hold(double start_heading_rad) {
        return HeadingSpec(start_heading_rad, false, {});
    }

    /// face the travel direction (differential drives); keyframes ignored.
    static HeadingSpec face_travel_at(double start_heading_rad) {
        return HeadingSpec(start_heading_rad, true, {});
    }

    /// single end keyframe: start at `start_heading_rad`, arrive at
    /// `end_angle_rad` by the end of the segment.
    static HeadingSpec to_angle(double start_heading_rad, double end_angle_rad) {
        return HeadingSpec(start_heading_rad, false,
                               {Keyframe{1.0, end_angle_rad, std::nullopt}});
    }

    /// the determinate end heading this rotation aims for, or `std::nullopt`
    /// when there is none to be "within" (a `face_travel` segment). With no
    /// keyframes the held `start_heading_rad` is the target; otherwise the last
    /// keyframe's angle. Used for tolerance-based arrival checks.
    std::optional<double> target_heading_rad() const {
        if (face_travel) {
            return std::nullopt;
        }
        if (keyframes.empty()) {
            return start_heading_rad;
        }
        return keyframes.back().angle_rad;
    }

    /// Alliance-flip mirror: each keyframe angle and the start heading are
    /// flipped via `flip_angle` (typically a ±π rotation), `face_travel`
    /// preserved.
    HeadingSpec flipped(double flipped_start_heading_rad,
                            const std::function<double(double)>& flip_angle) const {
        std::vector<Keyframe> flipped_kfs;
        flipped_kfs.reserve(keyframes.size());
        for (const auto& kf : keyframes) {
            flipped_kfs.push_back(
                Keyframe{kf.at_fraction, flip_angle(kf.angle_rad), kf.max_turn_rate_rad_s});
        }
        HeadingSpec flipped(flipped_start_heading_rad, face_travel, std::move(flipped_kfs));
        flipped.rotation_locks = rotation_locks;
        flipped.free_heading = free_heading;
        return flipped;
    }

    bool operator==(const HeadingSpec& o) const {
        return start_heading_rad == o.start_heading_rad && face_travel == o.face_travel
            && free_heading == o.free_heading && keyframes == o.keyframes
            && rotation_locks == o.rotation_locks;
    }
    bool operator!=(const HeadingSpec& o) const { return !(*this == o); }
};

/// mirror a `HeadingSpec` across the field center. Each keyframe angle and the
/// start heading are flipped by π; `face_travel` is preserved (its heading
/// derives from the already-mirrored path geometry). The π flip is independent
/// of the pivot, so `center` is accepted for signature symmetry but unused.
///
/// lives here rather than on `Mirroring` because nothing outside Tempo holds a
/// `HeadingSpec` to pass in.
inline HeadingSpec flip_heading_spec(const HeadingSpec& rotation, const detail::Point2d& /*center*/,
                                     int symmetry = 0) {
    return rotation.flipped(Mirroring::flip_heading(rotation.start_heading_rad, symmetry),
                            [symmetry](double a) { return Mirroring::flip_heading(a, symmetry); });
}

} // namespace detail
} // namespace tempo
