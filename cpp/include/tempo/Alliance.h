#pragma once

#include <cstdint>

namespace tempo {

/// Alliance frame an auto is authored in / the robot is running on. The
/// numeric codes match the Rust FFI (0 = Blue, 1 = Red, 2 = Neutral).
enum class Alliance : uint8_t {
    /// the blue alliance.
    Blue = 0,
    /// the red alliance.
    Red = 1,
    /// no alliance: only neutral obstacles apply and nothing mirrors.
    Neutral = 2,
};

/// encoded value crossing the FFI boundary; matches the Rust discriminant.
///
/// @param a the alliance to encode
/// @return 0 for blue, 1 for red, 2 for neutral
inline uint8_t alliance_code(Alliance a) {
    return static_cast<uint8_t>(a);
}

/// whether `a` and `b` are opposite alliances (Blue vs Red).
///
/// @param a one alliance
/// @param b the other alliance
/// @return true for blue against red or red against blue; false whenever
///     either is neutral
inline bool is_opposite_of(Alliance a, Alliance b) {
    return (a == Alliance::Blue && b == Alliance::Red)
        || (a == Alliance::Red && b == Alliance::Blue);
}

} // namespace tempo
