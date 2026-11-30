#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "tempo/detail/NumberText.h"

namespace tempo {

/// directional temporary growth of the robot footprint in robot frame
/// (+X front, +Y left).
struct RobotExtension {
    double front_m = 0.0;
    double back_m = 0.0;
    double left_m = 0.0;
    double right_m = 0.0;

    /// no extension.
    RobotExtension() = default;
    /// an extension of each side, in meters.
    ///
    /// @throws std::invalid_argument if a value is negative or not finite
    RobotExtension(double front, double back, double left, double right) {
        front_m = require(front, "front_m");
        back_m = require(back, "back_m");
        left_m = require(left, "left_m");
        right_m = require(right, "right_m");
    }

    static RobotExtension none() { return {}; }
    static RobotExtension front(double meters) { return rect(meters, 0.0, 0.0, 0.0); }
    static RobotExtension back(double meters) { return rect(0.0, meters, 0.0, 0.0); }
    static RobotExtension left(double meters) { return rect(0.0, 0.0, meters, 0.0); }
    static RobotExtension right(double meters) { return rect(0.0, 0.0, 0.0, meters); }
    static RobotExtension rect(double front_m, double back_m, double left_m, double right_m) {
        return {front_m, back_m, left_m, right_m};
    }

    /** Per-direction max of this extension and other (treats every field as max). */
    RobotExtension united_with(const RobotExtension& other) const {
        return rect(std::max(front_m, other.front_m), std::max(back_m, other.back_m),
                    std::max(left_m, other.left_m), std::max(right_m, other.right_m));
    }
    /** True when all four directions are zero (no extension). */
    bool is_none() const {
        return front_m == 0.0 && back_m == 0.0 && left_m == 0.0 && right_m == 0.0;
    }

    friend bool operator==(const RobotExtension&, const RobotExtension&) = default;

private:
    static double require(double value, const char* name) {
        if (!std::isfinite(value) || value < 0.0) {
            throw std::invalid_argument(std::string(name) + " must be finite and >= 0; got "
                                        + detail::number_text(value));
        }
        return value;
    }
};

} // namespace tempo
