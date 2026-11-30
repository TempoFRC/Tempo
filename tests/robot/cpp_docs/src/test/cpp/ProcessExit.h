// a process that has bound Tempo's drivetrain and scheduled an auto ends on its
// own: ProcessExitTest runs this test binary again with kExitProbeFlag, and the
// probe returns from main with Tempo's state still in place, as a robot program
// or a team's test binary does.
#pragma once

#include <string>

namespace tempo_test {

inline constexpr const char* kExitProbeFlag = "--tempo-exit-probe";

/// the path this test binary was started from, for running it again.
std::string& self_path();

/// bind a drivetrain, schedule a named Setlist through the scheduler, then
/// return with nothing reset. Its exit status is main's.
int run_exit_probe();

}  // namespace tempo_test
