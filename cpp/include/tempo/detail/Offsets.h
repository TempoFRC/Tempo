#pragma once

#include <array>
#include <ranges>
#include <vector>

#include "Geometry.h"

namespace tempo::detail {

/// a range of WPILib Translation2d, such as a `wpi::array` or `std::vector` of them.
template <class R>
concept TranslationRange =
    std::ranges::input_range<R> && TranslationLike<std::ranges::range_value_t<R>>;

/// offsets as {x, y} in meters, in the range's order.
template <TranslationRange R>
std::vector<std::array<double, 2>> offsets_of(const R& translations) {
    std::vector<std::array<double, 2>> out;
    for (const auto& translation : translations) {
        const Point2d point = point_of(translation);
        out.push_back({point.x_m, point.y_m});
    }
    return out;
}

}  // namespace tempo::detail
