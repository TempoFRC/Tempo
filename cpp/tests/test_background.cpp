// the helper threads route builds and warm-up plans run on, and what a loop
// sees of them. Mirrors Java BackgroundWorkTest and Python test_background.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef __linux__
#include <poll.h>
#include <sys/resource.h>
#include <unistd.h>
#endif

#include "internal/ConsoleLines.h"
#include "internal/Background.h"
#include "internal/ComposerAccess.h"
#include "internal/RouteSteps.h"
#include "tempo/Tempo.h"
#include "tempo/detail/Native.h"

namespace {

using tempo::detail::submit_background;
using tempo::detail::submit_urgent;

/// holds the background helper busy until released.
class Busy {
public:
    Busy() {
        submit_background([this] {
            std::unique_lock lock(mutex_);
            busy_ = true;
            changed_.notify_all();
            changed_.wait_for(lock, std::chrono::seconds(10), [this] { return release_; });
        });
        std::unique_lock lock(mutex_);
        changed_.wait_for(lock, std::chrono::seconds(10), [this] { return busy_; });
    }
    ~Busy() { release(); }
    void release() {
        {
            std::lock_guard lock(mutex_);
            release_ = true;
        }
        changed_.notify_all();
        // a task after the held one shows the helper has passed everything queued.
        auto after = submit_background([] {});
        for (int i = 0; i < 10000 && !after->done(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

private:
    std::mutex mutex_;
    std::condition_variable changed_;
    bool busy_ = false;
    bool release_ = false;
};

void await_done(const std::shared_ptr<tempo::detail::BackgroundTask>& task) {
    for (int i = 0; i < 10000 && !task->done(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(task->done());
}

TEST(Background, ATaskRunsOnAnotherThreadAndIsJoined) {
    std::thread::id ran_on;
    auto task = submit_background([&] { ran_on = std::this_thread::get_id(); });
    // wait for the thread itself: a join would take a task it has not started.
    for (int i = 0; i < 10000 && !task->done(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    task->join();
    EXPECT_TRUE(task->done());
    EXPECT_NE(ran_on, std::this_thread::get_id());
}

TEST(Background, ACallerTakesOverATaskTheThreadHasNotStarted) {
    std::mutex mutex;
    std::condition_variable changed;
    bool busy = false;
    bool release = false;
    auto occupying = submit_background([&] {
        std::unique_lock lock(mutex);
        busy = true;
        changed.notify_all();
        changed.wait_for(lock, std::chrono::seconds(10), [&] { return release; });
    });
    {
        std::unique_lock lock(mutex);
        ASSERT_TRUE(changed.wait_for(lock, std::chrono::seconds(10), [&] { return busy; }));
    }
    std::thread::id ran_on;
    auto queued = submit_background([&] { ran_on = std::this_thread::get_id(); });
    queued->join();
    EXPECT_EQ(ran_on, std::this_thread::get_id()) << "the loop's join ran the queued task itself";
    {
        std::lock_guard lock(mutex);
        release = true;
    }
    changed.notify_all();
    // the held task reads this test's locals, so the test outlives it.
    occupying->join();
}

TEST(Background, AThrowingTaskDoesNotEndTheThread) {
    auto failing = submit_background([] { throw std::runtime_error("no route"); });
    failing->join();
    std::atomic<bool> ran{false};
    auto next = submit_background([&] { ran = true; });
    next->join();
    EXPECT_TRUE(ran.load());
}

TEST(Background, ADiscardedQueuedTaskNeverRuns) {
    Busy busy;
    std::atomic<bool> ran{false};
    std::atomic<bool> cleaned{false};
    auto queued = submit_background([&] { ran = true; });
    queued->discard([&] { cleaned = true; });
    busy.release();
    EXPECT_FALSE(ran.load()) << "a discarded queued task ran";
    EXPECT_FALSE(cleaned.load()) << "a task that never ran has nothing to clean up";
    EXPECT_FALSE(queued->done());
}

TEST(Background, ATaskDiscardedWhileItRunsCleansUpOnItsOwnThread) {
    std::mutex mutex;
    std::condition_variable changed;
    bool started = false;
    bool release = false;
    std::thread::id worker;
    auto running = submit_background([&] {
        std::unique_lock lock(mutex);
        worker = std::this_thread::get_id();
        started = true;
        changed.notify_all();
        changed.wait_for(lock, std::chrono::seconds(10), [&] { return release; });
    });
    {
        std::unique_lock lock(mutex);
        ASSERT_TRUE(changed.wait_for(lock, std::chrono::seconds(10), [&] { return started; }));
    }
    std::atomic<bool> cleaned{false};
    std::thread::id cleaned_on;
    const auto before = std::chrono::steady_clock::now();
    running->discard([&] {
        cleaned_on = std::this_thread::get_id();
        cleaned = true;
    });
    EXPECT_LT(std::chrono::steady_clock::now() - before, std::chrono::milliseconds(200))
        << "discarding a running task waited for it";
    EXPECT_FALSE(cleaned.load()) << "the cleanup ran before the work ended";
    {
        std::lock_guard lock(mutex);
        release = true;
    }
    changed.notify_all();
    for (int i = 0; i < 10000 && !cleaned.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(cleaned.load());
    EXPECT_EQ(cleaned_on, worker);
}

TEST(Background, DiscardingARunningTaskTwiceKeepsTheFirstCleanup) {
    std::mutex mutex;
    std::condition_variable changed;
    bool started = false;
    bool release = false;
    auto running = submit_background([&] {
        std::unique_lock lock(mutex);
        started = true;
        changed.notify_all();
        changed.wait_for(lock, std::chrono::seconds(10), [&] { return release; });
    });
    {
        std::unique_lock lock(mutex);
        ASSERT_TRUE(changed.wait_for(lock, std::chrono::seconds(10), [&] { return started; }));
    }
    std::atomic<bool> cleaned{false};
    running->discard([&] { cleaned = true; });
    running->discard({});
    {
        std::lock_guard lock(mutex);
        release = true;
    }
    changed.notify_all();
    for (int i = 0; i < 10000 && !cleaned.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(cleaned.load()) << "a second discard dropped the cleanup";
}

TEST(Background, APromotedTaskRunsOnTheUrgentHelper) {
    Busy busy;
    std::thread::id ran_on;
    auto queued = submit_background([&] { ran_on = std::this_thread::get_id(); });
    ASSERT_TRUE(queued->promote()) << "a queued task was not promoted";
    await_done(queued);
    std::thread::id urgent_id;
    auto urgent = submit_urgent([&] { urgent_id = std::this_thread::get_id(); });
    await_done(urgent);
    EXPECT_EQ(ran_on, urgent_id);
    EXPECT_FALSE(queued->promote()) << "a finished task was promoted again";
}

/// the calling thread's scheduling policy and nice value, from /proc.
std::pair<long, long> scheduling() {
    std::ifstream file("/proc/thread-self/stat");
    std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    std::istringstream fields(text.substr(text.rfind(')') + 2));
    std::vector<std::string> values;
    for (std::string field; fields >> field;) values.push_back(field);
    return {std::stol(values.at(38)), std::stol(values.at(16))};
}

// the urgent helper runs under SCHED_BATCH at nice 0 and the background
// helper under SCHED_BATCH at nice 19, read from the kernel's own record of each
// thread.
TEST(Background, TheHelpersRunInTheirOwnSchedulingClasses) {
    if (!std::ifstream("/proc/thread-self/stat")) GTEST_SKIP() << "Linux only";
    std::pair<long, long> below_class;
    std::pair<long, long> urgent_class;
    auto below = submit_background([&] { below_class = scheduling(); });
    auto urgent = submit_urgent([&] { urgent_class = scheduling(); });
    await_done(below);
    await_done(urgent);
    EXPECT_EQ(below_class, std::make_pair(3L, 19L));
    EXPECT_EQ(urgent_class, std::make_pair(3L, 0L));
}

#ifdef __linux__
/// the scheduling policy and nice value of the first thread of this process
/// named `name`, from /proc, once one is there; empty when none appears within
/// ten seconds.
std::optional<std::pair<long, long>> thread_scheduling(const std::string& name) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
        for (const auto& task : std::filesystem::directory_iterator("/proc/self/task")) {
            std::ifstream comm(task.path() / "comm");
            std::string found;
            std::getline(comm, found);
            if (found != name) continue;
            std::ifstream file(task.path() / "stat");
            std::string text((std::istreambuf_iterator<char>(file)),
                             std::istreambuf_iterator<char>());
            std::istringstream fields(text.substr(text.rfind(')') + 2));
            std::vector<std::string> values;
            for (std::string field; fields >> field;) values.push_back(field);
            return std::make_pair(std::stol(values.at(38)), std::stol(values.at(16)));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return std::nullopt;
}

/// the nice value of the first thread of this process named `name`.
std::optional<long> thread_nice(const std::string& name) {
    const auto found = thread_scheduling(name);
    if (!found) return std::nullopt;
    return found->second;
}

// each helper carries the name Java gives its twin, so a thread listing or a
// kernel scheduler trace of a robot program tells them apart.
TEST(Background, TheHelpersCarryTheirNames) {
    auto name = [] {
        std::ifstream comm("/proc/thread-self/comm");
        std::string found;
        std::getline(comm, found);
        return found;
    };
    std::string below_name;
    std::string urgent_name;
    auto below = submit_background([&] { below_name = name(); });
    auto urgent = submit_urgent([&] { urgent_name = name(); });
    await_done(below);
    await_done(urgent);
    EXPECT_EQ(below_name, "TempoBuild");
    EXPECT_EQ(urgent_name, "TempoUrgent");
}

/// standard error as a pipe for a test's span, read with a time limit.
class StderrPipe {
public:
    StderrPipe() {
        std::fflush(stderr);
        EXPECT_EQ(pipe(ends_), 0);
        saved_ = dup(STDERR_FILENO);
        dup2(ends_[1], STDERR_FILENO);
    }
    ~StderrPipe() {
        std::fflush(stderr);
        dup2(saved_, STDERR_FILENO);
        close(saved_);
        close(ends_[0]);
        close(ends_[1]);
    }
    /// what arrives within `limit` of the call, up to the first byte count that
    /// holds `lines` newlines.
    std::string read_lines(std::size_t lines, std::chrono::milliseconds limit) {
        std::string text;
        const auto deadline = std::chrono::steady_clock::now() + limit;
        while (static_cast<std::size_t>(std::count(text.begin(), text.end(), '\n')) < lines) {
            const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - std::chrono::steady_clock::now());
            if (left.count() <= 0) break;
            pollfd waiting{ends_[0], POLLIN, 0};
            if (poll(&waiting, 1, static_cast<int>(left.count())) <= 0) break;
            char buffer[512];
            const ssize_t got = read(ends_[0], buffer, sizeof buffer);
            if (got <= 0) break;
            text.append(buffer, static_cast<std::size_t>(got));
        }
        return text;
    }

private:
    int ends_[2] = {-1, -1};
    int saved_ = -1;
};

// a line handed to the console prints with no write by the thread that handed
// it over: this thread only waits, and the lines arrive, in the order they
// were handed over, from the console thread, which runs under SCHED_BATCH at
// nice 19 as Java's TempoConsole does.
TEST(Console, ALinePrintsFromTheConsoleThreadBelowTheLoop) {
    StderrPipe console;
    tempo::detail::console_err("[Tempo] first");
    tempo::detail::console_errf("[Tempo] %s, %d", "second", 2);
    tempo::detail::console_fatal("[Tempo] third");
    EXPECT_EQ(console.read_lines(3, std::chrono::seconds(10)),
              "[Tempo] first\n[Tempo] second, 2\n[Tempo] third\n");
    const auto scheduling = thread_scheduling("TempoConsole");
    ASSERT_TRUE(scheduling.has_value()) << "no thread named TempoConsole";
    EXPECT_EQ(*scheduling, std::make_pair(3L, 19L));
    EXPECT_EQ(console.read_lines(1, std::chrono::milliseconds(100)), "") << "a line printed twice";
}

// configure starts the console thread, so a loop's first line finds it running.
TEST(Console, PrepareStartsTheThreadWithNoLine) {
    tempo::detail::console_prepare();
    EXPECT_TRUE(thread_scheduling("TempoConsole").has_value());
}

// a quiet console drops every line but a fatal one, as the line is handed
// over; a flush prints what waits on the calling thread.
TEST(Console, AQuietConsoleKeepsOnlyFatalLines) {
    StderrPipe console;
    tempo::detail::console_quiet_flag().store(true);
    tempo::detail::console_err("[Tempo] dropped");
    tempo::detail::console_errf("[Tempo] %s", "dropped too");
    tempo::detail::console_fatal("[Tempo] the auto ended");
    tempo::detail::console_quiet_flag().store(false);
    tempo::detail::console_flush();
    EXPECT_EQ(console.read_lines(1, std::chrono::seconds(10)), "[Tempo] the auto ended\n");
    EXPECT_EQ(console.read_lines(1, std::chrono::milliseconds(100)), "");
}

/// a pack with nothing on a 20 m square field.
constexpr const char* kOpenPack = R"toml(
[meta]
name = "Open"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

/// configure, then build the process's first runtime on the background
/// helper, and hand the urgent helper its first work from a thread at nice 19,
/// as Java's warm-up thread does. Exits 0 when the core's urgent planning
/// worker and the urgent helper both run at this thread's nice, or at 0 where
/// that is lower, and the background helper below them; it says what it read
/// on stderr.
[[noreturn]] void probe_first_runtime_on_a_helper() {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kOpenPack));
    tempo::Tempo::configure(config);
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
    const long own = std::max(getpriority(PRIO_PROCESS, 0), 0);
    auto route = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    route.to(6, 2);
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    auto build = tempo::detail::RouteBuild::ahead(
        [definition] {
            return tempo::detail::ComposerAccess::new_runtime(
                definition, tempo::detail::OccurrenceResetPolicy::Authored);
        },
        tempo::Alliance::Blue, std::nullopt);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (!build->landed() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const bool landed = build->landed();
    const auto built_on = build->ran_on_for_testing();
    const bool on_helper = landed && built_on && *built_on != std::this_thread::get_id();
    tempo::detail::RouteBuild::Warmed warmed;
    if (landed) warmed = build->take();
    std::atomic<long> below{-100};
    await_done(submit_background([&] { below = scheduling().second; }));
    std::atomic<long> urgent{-100};
    std::thread lowered([&] {
        tempo::native::symbols().run_below_the_loop();
        await_done(submit_urgent([&] { urgent = scheduling().second; }));
    });
    lowered.join();
    const std::optional<long> worker = thread_nice("tempo-urgent");
    std::fprintf(stderr, "own %ld, urgent worker %ld, urgent helper %ld, background helper %ld,"
                 " built on a helper %d, failed %d\n",
                 own, worker.value_or(-100), urgent.load(), below.load(), on_helper ? 1 : 0,
                 warmed.failure ? 1 : 0);
    std::fflush(stderr);
    const bool right = on_helper && !warmed.failure && worker == own && urgent == own &&
                       below == std::max(own, 19L);
    std::_Exit(right ? 0 : 1);
}

// the first runtime of a process, built on the background helper after
// configure, leaves the core's urgent planning worker at the configuring
// thread's nice, and the urgent helper too though a thread at nice 19 hands it
// its first work: configure starts the core's workers and then both helpers
// from its own thread. The probe runs in a fresh process, where nothing has
// started either yet.
TEST(Background, TheFirstRuntimeBuiltOnAHelperLeavesTheUrgentWorkersAtTheConfiguringNice) {
    if (!std::ifstream("/proc/thread-self/stat")) GTEST_SKIP() << "Linux only";
    GTEST_FLAG_SET(death_test_style, "threadsafe");
    EXPECT_EXIT(probe_first_runtime_on_a_helper(), ::testing::ExitedWithCode(0), "");
}
#endif

} // namespace

// a helper with work queued or running is not idle; one that has drained its
// work is.
TEST(Background, HelpersAreIdleOnlyWithNoWorkQueuedOrRunning) {
    using namespace std::chrono_literals;
    const auto settles = [](auto condition) {
        const auto end = std::chrono::steady_clock::now() + 5s;
        while (std::chrono::steady_clock::now() < end) {
            if (condition()) return true;
            std::this_thread::sleep_for(5ms);
        }
        return condition();
    };
    for (const bool urgent : {false, true}) {
        ASSERT_TRUE(settles([] { return tempo::detail::helpers_idle(); }));
        std::mutex mutex;
        std::condition_variable changed;
        bool started = false;
        bool released = false;
        auto held = [&] {
            std::unique_lock lock(mutex);
            started = true;
            changed.notify_all();
            changed.wait_for(lock, 5s, [&] { return released; });
        };
        auto task = urgent ? tempo::detail::submit_urgent(held)
                           : tempo::detail::submit_background(held);
        EXPECT_FALSE(tempo::detail::helpers_idle()) << "queued";
        {
            std::unique_lock lock(mutex);
            ASSERT_TRUE(changed.wait_for(lock, 5s, [&] { return started; }));
        }
        EXPECT_FALSE(tempo::detail::helpers_idle()) << "running";
        {
            std::lock_guard lock(mutex);
            released = true;
        }
        changed.notify_all();
        EXPECT_TRUE(settles([] { return tempo::detail::helpers_idle(); }));
    }
}
