// A bare number names no unit, so `Setlist::wait` does not compile on one and
// its static_assert names a time to write instead. CMake compiles this file
// once per TEMPO_CASE_* and expects that text in the compiler's output;
// TEMPO_CASE_control waits on a time and must compile.

#include <chrono>

#include <tempo/Setlist.h>

namespace {

void cases(tempo::Setlist& autonomous) {
#if defined(TEMPO_CASE_control)
    autonomous.wait(std::chrono::milliseconds(500));
    tempo::Setlist::named("chained").wait(std::chrono::duration<double>(0.5));
#elif defined(TEMPO_CASE_double)
    autonomous.wait(0.5);
#elif defined(TEMPO_CASE_int)
    tempo::Setlist::named("chained").wait(1);
#else
#error "define one TEMPO_CASE_*"
#endif
}

}  // namespace
