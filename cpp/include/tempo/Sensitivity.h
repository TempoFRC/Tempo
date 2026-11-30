#pragma once

namespace tempo {

/// how touchy the replanner is about drift, relative to the derived threshold
/// (arrival tolerance + robot size). Used as the named values of
/// `ReplanningConfigs::drift(Sensitivity)`; that method also takes an
/// exact distance in meters.
enum class Sensitivity {
    /// replan at half the derived drift threshold, reroutes sooner.
    High,
    /// tolerate double the derived drift threshold before rerouting.
    Low,
};

/// the derived-threshold multiplier a `Sensitivity` stands for.
///
/// @param s the sensitivity
/// @return 0.5 for `High`, 2 for `Low`
inline double sensitivity_scale(Sensitivity s) {
    return s == Sensitivity::High ? 0.5 : 2.0;
}

} // namespace tempo
