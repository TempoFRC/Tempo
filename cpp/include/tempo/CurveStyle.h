#pragma once

#include <cstdint>

namespace tempo {

/// how a segment's path is shaped between its route nodes, set per segment with
/// `Composer::curve(...)` (sticky, like the follower).
///   * `Smooth`: Catmull-Rom curve through the route (the default).
///   * `Straight`: straight chord lines through the route nodes (a polyline).
/// Spline style only; obstacle routing is unchanged.
enum class CurveStyle : uint8_t { Smooth = 0, Straight = 1 };

} // namespace tempo
