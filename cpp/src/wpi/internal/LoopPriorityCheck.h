#pragma once

#include <cstdio>

#if defined(__linux__)
#include <sched.h>
#endif

#include "tempo/wpi/WpiCompat.h"
#include "../../internal/LoopPriority.h"

namespace tempo::wpi::internal {

/// install the check `Tempo::configure` arms: on a roboRIO, a robot loop
/// thread that runs under neither SCHED_FIFO nor SCHED_RR is not at real-time
/// priority, and the line says how to raise it.
inline void install_loop_priority_check() {
    ::tempo::detail::install_loop_priority_check([] {
#if defined(__linux__)
        if (!::tempo::wpilib::on_roborio()) return;
        const int policy = sched_getscheduler(0);
        ::tempo::detail::report_loop_priority(true, policy == SCHED_FIFO || policy == SCHED_RR);
#endif
    });
}

}  // namespace tempo::wpi::internal
