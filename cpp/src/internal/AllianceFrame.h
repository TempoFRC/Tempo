#pragma once

#include "tempo/Alliance.h"
#include "tempo/Facade.h"
#include "tempo/Mirroring.h"

namespace tempo::detail {

struct AllianceFrame {
    Alliance alliance;
    bool flipped;
    std::optional<Point2d> center;
    int symmetry;

    Pose2d pose(const Pose2d& authored) const {
        return flipped ? mirror(authored, *center, symmetry) : authored;
    }
};

inline AllianceFrame resolve_alliance_frame(Alliance origin, Alliance current) {
    const bool flipped = is_opposite_of(origin, current);
    return {current, flipped,
            flipped ? std::optional<Point2d>(GeometryAccess::field_center(Tempo::pack()))
                    : std::nullopt,
            flipped ? Tempo::pack().symmetry_code() : 0};
}

}  // namespace tempo::detail
