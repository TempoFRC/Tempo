#pragma once

#include <cstdint>

namespace tempo {

/// where a mid-leg replan heads after the robot is pushed off its leg's path
/// (off the path, behind schedule, or relocalized); set with
/// `ReplanSettings::with_mode(...)` or `ReplanningConfigs::mode(...)`.
///   * `RejoinPath`: back onto the planned path at the nearest point ahead of
///     where the robot fell behind, then along it with its headings, so a path
///     shaped on purpose (a sweep over game pieces) is still driven. When no
///     clear way back exists, the robot drives a new path to the leg's end and
///     Tempo logs the `rejoin` warning. The default.
///   * `NewPath`: a new path from where the robot is to the leg's end, which
///     drops any stretch of the planned path not yet driven.
/// Replans for a crossing, and the plan that replaces a long leg's opening,
/// plan a fresh path in either mode. The value is the native code in
/// `CReplanSettings::mode`.
enum class ReplanMode : uint8_t {
    RejoinPath = 0, ///< back onto the planned path ahead, then along it. The default.
    NewPath = 1     ///< a new path from where the robot is to the leg's end.
};

} // namespace tempo
