// AddressSanitizer reads its options from this function before main, so the
// instrumented test binary keeps leak detection on without an ASAN_OPTIONS
// entry in its CTest environment, which then holds TEMPO_PLANNING_MODE alone.
// A property value with two entries is a CMake list, and gtest_discover_tests
// in CMake 3.31 passes each entry as an argument of its own, which leaves the
// second unset.
extern "C" const char* __asan_default_options() { return "detect_leaks=1"; }
