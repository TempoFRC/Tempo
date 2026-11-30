#pragma once

#include "Authoring.h"
#include <array>
#include <cstddef>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

// the console line a route prints as it freezes when a leg asks for more than the
// robot's Speed::Full: a velocity, acceleration or centripetal acceleration limit
// the drivetrain cannot deliver, which the core lowers to Speed::Full's.
//
// tests/fixtures/api/limitsAboveFull.json holds the wording and its cases for Java,
// Python and C++. Mirrors Java com.tempo.internal.LimitsCheck.
namespace tempo::detail::limits_check {

/// {velocity, acceleration, centripetal acceleration}.
using Limits = std::array<double, 3>;

/// the line for a route named `route_name` (empty when unnamed) whose legs have the
/// limits `legs`, against `full`; empty when no leg exceeds it.
inline std::optional<std::string> line(const std::optional<std::string>& route_name,
                                       const Limits& full, const std::vector<Limits>& legs) {
    const auto result = authoring_query({{"op", "limits"}, {"full", full}, {"legs", legs},
        {"route", route_name ? nlohmann::json(*route_name) : nlohmann::json(nullptr)}});
    return result.is_null() ? std::nullopt : std::optional(result.get<std::string>());
}

}  // namespace tempo::detail::limits_check
