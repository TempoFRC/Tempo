#pragma once

#include <functional>

namespace tempo::detail {

/// says once, on a roboRIO, that the robot loop thread does not run at
/// real-time priority. A roboRIO's two cores are shared with NI's services and
/// Tempo's helpers, so a loop at normal priority can wait several
/// milliseconds to run: on a bench robot on 2026-10-08 the worst warmed Java
/// loop inside Tempo took 9.7 ms at normal priority and 2.9 ms at real-time
/// priority. `Tempo::configure` arms the check, and it runs on the first loop
/// Tempo does work on afterwards, since robot code raises its thread at the
/// end of robot init, after configuring Tempo. The WPILib-free core cannot
/// tell a roboRIO; the WPILib adapter installs the check that can.
void arm_loop_priority_check();

/// the check the WPILib adapter installs: it prints the line when the calling
/// thread is a roboRIO's robot loop at normal priority.
void install_loop_priority_check(std::function<void()> check);

/// run the installed check once after `arm_loop_priority_check`, on the
/// calling thread, a robot loop. Costs an atomic read after the first call.
void check_loop_priority_once();

/// the check's decision: print `kLoopNotRealTime` for a robot loop on a
/// roboRIO that is not at real-time priority, nothing otherwise.
void report_loop_priority(bool on_roborio, bool real_time);

/// disarm the check and forget that it ran. A test seam.
void reset_loop_priority_for_testing();

/// the line the check prints, the same in every binding but for the call it
/// names.
inline constexpr const char* kLoopNotRealTime =
    "[Tempo] the robot loop thread is not at real-time priority, so on a roboRIO other"
    " threads can hold a loop for several milliseconds; raise it at the end of robotInit"
    " with frc::SetCurrentThreadPriority(true, 99)";

}  // namespace tempo::detail
