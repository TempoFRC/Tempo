#pragma once

#include <chrono>

namespace tempo_test {

/// a time in seconds, which `Setlist::wait` reads in the WPILib-free core.
using Seconds = std::chrono::duration<double>;

}  // namespace tempo_test
