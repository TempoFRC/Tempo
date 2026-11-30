#pragma once

#include <stdexcept>

#include "tempo/detail/NumberText.h"

namespace tempo {

/// how the robot transitions between consecutive segments. Mirrors the Java /
/// Python `Junction` type.
struct Junction {
    /// the transition variant: drive through (`Smooth`), stop (`Stop`), or stop
    /// and hold (`Wait`).
    enum class Kind { Smooth, Stop, Wait };

    /// which transition this is. Defaults to `Smooth`.
    Kind kind = Kind::Smooth;
    /// `Smooth` only: the carry-speed cap, a fraction of the lower adjacent
    /// maximum velocity. Defaults to 0.7.
    double velocity_fraction = 0.7;  // Smooth: fraction of blended velocity
    /// `Wait` only: how long the robot holds at the waypoint, in seconds.
    double wait_s = 0.0;             // Wait: pause duration

    /// Explicit carry-speed cap (70% when omitted). Composer uses Arrival::Through() at 100%.
    /// Fraction in (0, 1].
    ///
    /// @param fraction the carry-speed cap, a fraction in (0, 1] of the lower
    ///     adjacent maximum velocity; defaults to 0.7
    /// @return the smooth junction
    /// @throws std::invalid_argument if `fraction` is outside (0, 1]
    static Junction smooth(double fraction = 0.7) {
        if (!(fraction > 0.0 && fraction <= 1.0)) {
            throw std::invalid_argument("fraction must be in (0, 1]; got "
                                        + detail::number_text(fraction));
        }
        Junction j;
        j.kind = Kind::Smooth;
        j.velocity_fraction = fraction;
        return j;
    }

    /// come to a full stop at the waypoint.
    ///
    /// @return the stop junction
    static Junction stop() {
        Junction j;
        j.kind = Kind::Stop;
        return j;
    }

    /// stop at the waypoint and wait `seconds` before continuing.
    ///
    /// @param seconds how long to hold at the waypoint, in seconds; zero or more
    /// @return the wait junction
    /// @throws std::invalid_argument if `seconds` is negative or NaN
    static Junction wait(double seconds) {
        if (!(seconds >= 0.0)) {
            throw std::invalid_argument("seconds must be non-negative; got "
                                        + detail::number_text(seconds));
        }
        Junction j;
        j.kind = Kind::Wait;
        j.wait_s = seconds;
        return j;
    }
};

} // namespace tempo
