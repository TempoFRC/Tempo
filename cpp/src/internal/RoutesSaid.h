#pragma once

namespace tempo::detail {

/// forget which routes have said their passed-on-arrival lines, so a route built
/// again says them again. `Tempo::reset_for_testing` does it; a test that builds
/// the same route twice in one configuration calls it between builds.
void forget_said_routes();

}  // namespace tempo::detail
