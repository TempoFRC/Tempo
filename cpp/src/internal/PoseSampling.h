#pragma once

#include <algorithm>

namespace tempo::detail {

// matches the native pose sampler's maximum output count.
inline constexpr int kPoseSampleCap = 65'536;

constexpr int bounded_pose_count(int count, int minimum) {
    return std::clamp(count, minimum, kPoseSampleCap);
}

} // namespace tempo::detail
