#pragma once

#include <string>

#include "tempo/detail/Console.h"

namespace tempo::detail {

// Console lines printed off the robot loop, the twin of Java's `TempoConsole`.
// A loop hands over the finished line and the console thread writes it, so a
// line costs the loop one allocation and an atomic exchange, never a write.
// On a roboRIO a write to the console wakes the tee that copies the robot
// program's output, on the writer's core: on 2026-11-12 a robot thread at
// normal priority that printed one line inside its first disabled loop then
// waited 9 to 14 ms for a core. The thread (`TempoConsole`) runs under
// SCHED_BATCH at nice 19 and looks for lines every 20 ms instead of being
// woken, since waking a thread takes a lock a thread at nice 19 can hold for
// milliseconds. Lines print in the order they were handed over, each with one
// write.

/// print `line` and a newline to standard error from the console thread,
/// unless the console is quiet.
void console_err(std::string line);

/// `console_err` of a line made with a printf format and its arguments,
/// formatted on the calling thread.
#if defined(__GNUC__)
__attribute__((format(printf, 1, 2)))
#endif
void console_errf(const char* format, ...);

/// print `line`, about a failure that ends a route or the auto, to standard
/// error from the console thread whatever the console settings.
void console_fatal(std::string line);

/// start the console thread from the calling thread, so the first line of a
/// robot loop finds it running: `Tempo::configure` calls this.
void console_prepare();

/// print every line handed over so far on the calling thread before
/// returning. For tests and for a program about to exit, which calls it by
/// itself; a loop never calls it.
void console_flush();

}  // namespace tempo::detail
