// A hook callable that returns a command does not compile: it would run only
// to make the command. CMake compiles this file once per TEMPO_CASE_* and
// expects the static_assert's text in the compiler's output; TEMPO_CASE_control
// is the same calls with callables a hook takes, and must compile.

#include <tempo/Composer.h>
#include <tempo/Hooks.h>
#include <tempo/Setlist.h>

namespace {

// stands in for a command a factory would make.
struct Command {};

void cases(tempo::Composer& path, tempo::Setlist& autonomous) {
#if defined(TEMPO_CASE_control)
    path.run_before([] {}).run_after([] { return true; }).run(0, 1, [] {}, [] {});
    autonomous.then([] {}).parallel(path, [] {});
    (void)tempo::hooks::once([] {});
#elif defined(TEMPO_CASE_composer_hook)
    path.run(0, 1, [] { return Command{}; });
#elif defined(TEMPO_CASE_wait_hook)
    path.run_before([] { return Command{}; });
#elif defined(TEMPO_CASE_window)
    path.run(0, 1, [] {}, [] { return Command{}; });
#elif defined(TEMPO_CASE_setlist_then)
    autonomous.then([] { return Command{}; });
#elif defined(TEMPO_CASE_group_member)
    autonomous.parallel(path, [] { return Command{}; });
#elif defined(TEMPO_CASE_pointer)
    static Command made;
    path.run_after([] { return &made; });
#elif defined(TEMPO_CASE_hooks_factory)
    (void)tempo::hooks::once([] { return Command{}; });
#else
#error "define one TEMPO_CASE_*"
#endif
}

}  // namespace

int main() {
    auto path = tempo::Composer::start_at(0.0, 0.0, 0.0).to(1.0, 0.0);
    tempo::Setlist autonomous = tempo::Setlist::named("compile");
    cases(path, autonomous);
}
