#pragma once

#include <stdexcept>

#include "Types.h"

namespace tempo {

/// named leg limits. Full is the default.
/// Full and Careful are budgets: the TempoConfig overload of speed_of derives
/// acceleration from budgeted current and traction, and bare constraints use
/// scalar fractions. Careful's 80% speed and 50% acceleration are its fractions
/// without a drivetrain model; with one it budgets 95% of rated velocity, 85% of
/// drive current and 90% of grip. Half and Crawl are shares of every one of Full's
/// resolved limits, angular limits included, with or without a drivetrain model.
enum class Speed {
    Full,     ///< Everything the robot is configured for. The default.
    /// 95% rated velocity, 85% current and 90% grip with a drivetrain model;
    /// 80% speed and 50% acceleration without one.
    Careful,
    Half,     ///< Half of every Full limit, angular limits included.
    Crawl     ///< A quarter of every Full limit, angular limits included.
};

/// Fractions for scalar-only constraints, without a drivetrain model.
struct SpeedFractions {
    /// share of the maximum velocity.
    double velocity;
    /// share of the maximum acceleration.
    double acceleration;
    /// share of the maximum centripetal acceleration.
    double centripetal;
};

/// the scalar fractions `level` applies to bare constraints, without a
/// drivetrain model.
///
/// @param level the named level
/// @return its velocity, acceleration and centripetal fractions
inline SpeedFractions speed_fractions(Speed level) {
    switch (level) {
        case Speed::Full:    return {1.00, 1.00, 1.00};
        case Speed::Careful: return {0.80, 0.50, 0.71};
        case Speed::Half:    return {0.50, 0.50, 0.50};
        case Speed::Crawl:   return {0.25, 0.25, 0.25};
    }
    throw std::logic_error("speed_fractions: unhandled Speed");
}

/// 1.0 for a budget level; otherwise the share of Full's resolved limits. A share
/// level takes no current fraction of its own, so a drivetrain whose calibrated
/// losses leave little current headroom still resolves it.
///
/// @param level the named level
/// @return 0.5 for `Half`, 0.25 for `Crawl`, 1.0 otherwise
inline double speed_share_of_full(Speed level) {
    switch (level) {
        case Speed::Half:  return 0.50;
        case Speed::Crawl: return 0.25;
        default:           return 1.0;
    }
}

/// `level` resolved against `ceiling`. Entry/exit velocities are the junction's
/// business, not the level's, and the steer-rate cap belongs to the modules, so
/// all three pass through untouched. Half and Crawl take their share of the
/// angular limits too; a zero angular limit inherits the robot-wide cap, which bare
/// constraints do not carry, so it stays zero here and the TempoConfig overload
/// scales that cap.
///
/// @param level the named level
/// @param ceiling the limits `level` is resolved against
/// @return the limits for `level`
TrajectoryConstraints speed_of(Speed level, const TrajectoryConstraints& ceiling);

} // namespace tempo
