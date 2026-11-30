#pragma once

#include "Junction.h"

namespace tempo {

/// Speed and wait behavior at a leg's target: `.arrival(Arrival::Stop())`.
/// Sticky: applies to the leg it follows and every leg after, until changed.
/// Composer defaults to `Through()`: the full carry-speed cap of the
/// lower adjacent maximum velocity, subject to geometry and trajectory limits.
///
/// ```cpp
/// .arrival(Arrival::Through())      // default: full carry-speed cap
/// .arrival(Arrival::through(0.9))   // through, carrying 90%
/// .arrival(Arrival::Stop())         // come to a full stop
/// .arrival(Arrival::pause(1.0))     // stop and hold 1 s before the next leg
/// ```
class Arrival {
public:
    /// The default: drive through the target with the full carry-speed cap.
    /// The centripetal limit constrains cornering, and a corner that nearly
    /// reverses direction, or where stopping is faster, stops.
    ///
    /// @return the through arrival
    static Arrival Through() { return Arrival(Junction::smooth(1.0)); }

    /// come to a full stop at the target.
    ///
    /// @return the stop arrival
    static Arrival Stop() { return Arrival(Junction::stop()); }

    /// Drive through the target carrying `fraction` of the speed.
    ///
    /// @param fraction the carry-speed cap, a fraction in (0, 1] of the lower
    ///     adjacent maximum velocity
    /// @return the through arrival
    /// @throws std::invalid_argument if `fraction` is outside (0, 1]
    static Arrival through(double fraction) { return Arrival(Junction::smooth(fraction)); }

    /// stop at the target and hold for `duration_s` before the next leg starts.
    ///
    /// @param duration_s how long to hold at the target, in seconds; zero or more
    /// @return the pause arrival
    /// @throws std::invalid_argument if `duration_s` is negative
    static Arrival pause(double duration_s) { return Arrival(Junction::wait(duration_s)); }

    /// Internal: the junction this arrival lowers to.
    ///
    /// @return the junction
    const Junction& junction() const { return junction_; }

private:
    explicit Arrival(Junction junction) : junction_(junction) {}
    Junction junction_;
};

} // namespace tempo
