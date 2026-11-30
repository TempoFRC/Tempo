#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>

namespace tempo::detail {

/// a unit of helper work, run once. The twin of Java's `Background.Task`.
///
/// a loop that no longer wants the work discards it: a task no helper has
/// started never runs, and one already running hands its result to the
/// cleanup on the thread running it, so a loop never waits on a helper to
/// cancel. `join` waits, and takes over a queued task on the calling thread; a
/// loop calls it only in the replay planning mode, where a tick waits for what
/// it needs.
class BackgroundTask : public std::enable_shared_from_this<BackgroundTask> {
public:
    explicit BackgroundTask(std::function<void()> work) : work_(std::move(work)) {}

    /// whether the work has run to its end.
    bool done() const noexcept { return state_.load(std::memory_order_acquire) == State::Done; }

    /// whether a thread runs the work now.
    bool running() const noexcept {
        const State state = state_.load(std::memory_order_acquire);
        return state == State::Running || state == State::RunningUrgent;
    }

    /// whether a thread other than the urgent helper runs the work now.
    bool running_below() const noexcept {
        return state_.load(std::memory_order_acquire) == State::Running;
    }

    /// Queue an unstarted task on the urgent helper. The background helper may
    /// still start it first. Returns true if the task was queued; a running
    /// task continues on its current thread.
    bool promote();

    /// the work is no longer wanted. A task no thread has started never runs.
    /// One running runs `cleanup` on the thread running it, once the work
    /// ends. One that has finished runs `cleanup` on the background helper.
    /// Never waits.
    void discard(std::function<void()> cleanup);

    /// wait for the work: one a helper is running is waited for, and one no
    /// helper has begun runs on the calling thread. The work reports its own
    /// failure through what it captured. For tests, and for a loop that waits
    /// for builds (`PlanningConfigs::in_background(false)`, or the replay
    /// planning mode).
    void join();

    /// wait up to `limit` for the work to run to its end, without running it
    /// here; whether it has. Tests wait this way; a robot loop never does.
    bool wait_done_for(std::chrono::nanoseconds limit);

    /// run the work if no thread has started it; a helper's entry, `urgent`
    /// for the urgent helper.
    void run(bool urgent = false);

private:
    enum class State { New, Running, RunningUrgent, Done, Abandoned, Discarded };
    std::function<void()> work_;
    std::function<void()> cleanup_;
    std::atomic<State> state_{State::New};
    std::mutex mutex_;
    std::condition_variable finished_;
};

/// start both helpers from the calling thread, whose scheduling a new thread
/// takes: `Tempo::configure` starts them on the robot program's main thread,
/// after the core's planning workers. A helper started later starts on first
/// use. An urgent helper a lowered thread started could never return to nice
/// 0, since raising a thread needs a privilege robot code lacks.
void start_helpers();

/// name the calling thread `name` (15 bytes at most on Linux), as a thread
/// listing or a kernel scheduler trace shows it. Does nothing where the
/// platform has no call for it.
void name_this_thread(const char* name);

/// whether neither helper has work queued or running: a loop with optional
/// work to hand over waits for this, so that work never competes with work
/// handed over before.
bool helpers_idle();

/// run `work` on the background helper (`TempoBuild`): builds ahead of a run
/// and closing what a run left behind, work nothing waits for. The thread runs
/// below the loop's scheduling (`tempo_run_below_the_loop`, `SCHED_BATCH` at
/// nice 19), the way the core's background planning workers run, so a loop
/// raised to real-time priority does not hand its priority to it. It looks for
/// work every 10 ms rather than being woken, and the loop hands work over
/// without a lock, so a loop never waits on a starved thread at nice 19.
std::shared_ptr<BackgroundTask> submit_background(std::function<void()> work);

/// run `work` on the urgent helper (`TempoUrgent`): a build a loop is about to
/// start. The thread runs beside the loop (`tempo_run_beside_the_loop`:
/// `SCHED_BATCH` at nice 0), as the core's urgent planning worker does, so a
/// busy thread at normal priority never starves it. Raising a thread's
/// priority needs a privilege robot code lacks, so no helper changes class.
std::shared_ptr<BackgroundTask> submit_urgent(std::function<void()> work);

}  // namespace tempo::detail
