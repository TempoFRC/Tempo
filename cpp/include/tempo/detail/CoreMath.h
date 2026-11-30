#pragma once

// hypot, atan2, sin and cos from tempo_core, correctly rounded, the values the
// planner computes. Robot radii, footprint outlines and aim headings go through
// these so C++, Java and Python hand the planner the same bits on every target:
// the platform libm rounds some arguments to the neighboring double, and
// differently by target.
namespace tempo {
namespace detail {

/// sqrt(x^2 + y^2), correctly rounded.
double core_hypot(double x, double y);
/// the angle of (x, y), correctly rounded.
double core_atan2(double y, double x);
/// sin(x), correctly rounded.
double core_sin(double x);
/// cos(x), correctly rounded.
double core_cos(double x);

} // namespace detail
} // namespace tempo
