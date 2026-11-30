#include "ConsoleLines.h"

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>

#include "Background.h"
#include "tempo/detail/Native.h"

namespace tempo::detail {

namespace {

/// how often the idle console thread looks for lines, as Java's
/// `TempoConsole.POLL_NS`.
constexpr std::chrono::milliseconds kPoll{20};

struct Printer;
Printer& printer();

/// the console thread and the lines waiting for it. Never destroyed: the
/// thread is detached and a line may be handed over as the program exits.
struct Printer {
    struct Line {
        std::string text;
        Line* next = nullptr;
    };

    // the lines handed over, newest first. A loop pushes without a lock.
    std::atomic<Line*> pushed{nullptr};
    // held while lines are taken and written, so two threads printing keep
    // the order the lines were handed over in.
    std::mutex printing;
    std::once_flag started;
    // whether the console thread is there to print what is handed over. False
    // where the OS would not start it, and again once the program is exiting,
    // since a line said from a static destructor comes after the last flush.
    std::atomic<bool> printsLater{false};

    void add(std::string text) {
        Line* line = new Line{std::move(text)};
        line->next = pushed.load(std::memory_order_relaxed);
        while (!pushed.compare_exchange_weak(line->next, line, std::memory_order_release,
                                             std::memory_order_relaxed)) {
        }
        start();
        if (!printsLater.load(std::memory_order_acquire)) drain();
    }

    void start() {
        std::call_once(started, [this] {
            // a program that returns from main prints what its last loop said.
            std::atexit([] { printer().exiting(); });
            try {
                std::thread([this] { loop(); }).detach();
                printsLater.store(true, std::memory_order_release);
            } catch (...) {
                // with no thread each line prints as it is said.
            }
        });
    }

    void exiting() {
        printsLater.store(false, std::memory_order_release);
        drain();
    }

    void drain() {
        std::lock_guard lock(printing);
        Line* taken = pushed.exchange(nullptr, std::memory_order_acquire);
        // oldest first, the order the lines were handed over in.
        Line* ordered = nullptr;
        while (taken != nullptr) {
            Line* next = taken->next;
            taken->next = ordered;
            ordered = taken;
            taken = next;
        }
        while (ordered != nullptr) {
            std::unique_ptr<Line> line(ordered);
            ordered = line->next;
            line->text.push_back('\n');
            std::fwrite(line->text.data(), 1, line->text.size(), stderr);
            std::fflush(stderr);
        }
    }

    void loop() {
        name_this_thread("TempoConsole");
        try {
            native::symbols().run_below_the_loop();
        } catch (...) {
            // the thread keeps the scheduling of the thread that started it.
        }
        for (;;) {
            if (pushed.load(std::memory_order_acquire) != nullptr) drain();
            std::this_thread::sleep_for(kPoll);
        }
    }
};

Printer& printer() {
    static Printer* instance = new Printer;
    return *instance;
}

}  // namespace

void console_err(std::string line) {
    if (!console_quiet()) printer().add(std::move(line));
}

void console_errf(const char* format, ...) {
    if (console_quiet()) return;
    std::va_list args;
    va_start(args, format);
    std::va_list measured;
    va_copy(measured, args);
    const int length = std::vsnprintf(nullptr, 0, format, measured);
    va_end(measured);
    std::string line(length > 0 ? static_cast<std::size_t>(length) : 0, '\0');
    if (length > 0) std::vsnprintf(line.data(), line.size() + 1, format, args);
    va_end(args);
    printer().add(std::move(line));
}

void console_fatal(std::string line) { printer().add(std::move(line)); }

void console_prepare() { printer().start(); }

void console_flush() { printer().drain(); }

}  // namespace tempo::detail
