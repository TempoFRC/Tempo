#pragma once

#include <stdexcept>

#include "Types.h"

namespace tempo {

/// Readable factories for `ReplanSettings`; each one says what the replanner
/// will do and shows its numbers.
///
/// ```cpp
/// .replanning(Replanning::standard())     // drift > 0.25 m, max 10 Hz, 250 ms blend
/// .replanning(Replanning::background())   // same triggers, planning off-thread
/// .replanning(Replanning::on_drift(0.5))  // custom drift threshold (meters)
/// .replanning(Replanning::off())          // never replan
/// ```
class Replanning {
public:
    Replanning() = delete;

    /// Replan on the control loop when tracking drift exceeds 0.25 m, at
    /// most every 100 ms (10 Hz), blending old to new route over 250 ms.
    ///
    /// @return the default settings
    static ReplanSettings standard() { return ReplanSettings::defaults(); }

    /// same triggers and numbers as `standard()`, but planning runs on a
    /// background thread and the robot keeps following its current route until
    /// the replacement is ready. Use for long routes where a mid-drive planning
    /// stall would be a control gap. In an auto on a robot it also makes a leg
    /// longer than 8 m plan its opening first.
    ///
    /// @return the settings with `async_replan` on
    static ReplanSettings background() {
        ReplanSettings r = ReplanSettings::defaults();
        r.async_replan = true;
        return r;
    }

    /// like `standard()` with a custom drift threshold (meters).
    ///
    /// @param threshold_m tracking error that triggers a replan, in meters; positive
    /// @return the settings
    /// @throws std::invalid_argument if `threshold_m` is not positive
    static ReplanSettings on_drift(double threshold_m) {
        if (!(threshold_m > 0.0)) {
            throw std::invalid_argument("drift threshold must be positive");
        }
        ReplanSettings r = ReplanSettings::defaults();
        r.tracking_error_threshold_m = threshold_m;
        return r;
    }

    /// never replan: follow the originally planned route to the end.
    ///
    /// @return the settings with replanning disabled
    static ReplanSettings off() { return ReplanSettings::defaults().disabled(); }
};

} // namespace tempo
