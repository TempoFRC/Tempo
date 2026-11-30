#pragma once

namespace tempo {

/// unit-explicit distance factories (the distance analog of the Angles and
/// Rates helpers). Each returns meters, so call sites read `tempo::inches(6)`.

/// a distance in meters (identity; for symmetry with `inches` and `feet`).
///
/// @param m the distance, in meters
/// @return the distance, in meters
inline double meters(double m) { return m; }
/// a distance in inches, returned in meters.
///
/// @param in the distance, in inches
/// @return the distance, in meters
inline double inches(double in) { return in * 0.0254; }
/// a distance in feet, returned in meters.
///
/// @param ft the distance, in feet
/// @return the distance, in meters
inline double feet(double ft) { return ft * 0.3048; }

} // namespace tempo
