#pragma once

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace tempo {
namespace detail {

/// `value` in the shortest spelling that reads back as the same double, as
/// Java and Python spell it in a message: 1.5, -0.25, 2.0, NaN, Infinity,
/// -Infinity.
inline std::string number_text(double value) {
    if (std::isnan(value)) return "NaN";
    if (std::isinf(value)) return value > 0 ? "Infinity" : "-Infinity";
    char text[32];
    for (int digits = 1; digits <= 17; ++digits) {
        std::snprintf(text, sizeof text, "%.*g", digits, value);
        if (std::strtod(text, nullptr) == value) break;
    }
    std::string spelled = text;
    if (spelled.find_first_of(".e") == std::string::npos) {
        spelled += ".0";
    }
    return spelled;
}

} // namespace detail
} // namespace tempo
