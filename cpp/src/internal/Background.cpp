#include "Background.h"

#include <chrono>
#include <deque>
#include <exception>
#include <thread>

#if defined(__linux__)
#include <pthread.h>
#endif

#include "ConsoleLines.h"
#include "tempo/detail/Native.h"

namespace tempo::detail {

namespace {

/// one helper thread and its queue. Never destroyed: a detached thread parked
/// on its condition variable costs nothing at exit, and a destructor that
/// joined it would wait out whatever route build it was running.
///
/// The urgent lane is woken as work arrives. The background lane looks for
/// work every 10 ms instead, and takes it from a list a loop pushes onto
/// without a lock: waking a thread, or taking a lock it holds, waits on a
/// thread at nice 19 that a busy core can keep from running for milliseconds.
struct Lane {
    explicit Lane(bool urgent_lane) : urgent(urgent_lane) {}

    struct Node {
        std::shared_ptr<BackgroundTask> task;
        Node* next = nullptr;
    };

    const bool urgent;
    std::mutex mutex;
    std::condition_variable wake;
    std::deque<std::shared_ptr<BackgroundTask>> queue;
    // the background lane's work, newest first.
    std::atomic<Node*> pushed{nullptr};
    // whether the helper is taking or running work, set before work leaves its
    // queue so idle() never sees neither.
    std::atomic<bool> busy{false};
    std::once_flag started;

    // the queue is read before `busy`: a helper sets `busy` before it takes
    // work off the queue, so work seen gone is seen running or done.
    bool idle() {
        if (urgent) {
            std::lock_guard lock(mutex);
            return queue.empty() && !busy.load();
        }
        if (pushed.load() != nullptr) return false;
        return !busy.load();
    }

    void start() {
        std::call_once(started, [this] { std::thread([this] { loop(); }).detach(); });
    }

    void add(std::shared_ptr<BackgroundTask> task) {
        if (!urgent) {
            Node* node = new Node{std::move(task)};
            node->next = pushed.load(std::memory_order_relaxed);
            while (!pushed.compare_exchange_weak(node->next, node, std::memory_order_release,
                                                 std::memory_order_relaxed)) {
            }
            start();
            return;
        }
        {
            std::lock_guard lock(mutex);
            queue.push_back(std::move(task));
        }
        start();
        wake.notify_one();
    }

    void loop() {
        name_this_thread(urgent ? "TempoUrgent" : "TempoBuild");
        try {
            if (urgent) {
                native::symbols().run_beside_the_loop();
            } else {
                native::symbols().run_below_the_loop();
            }
        } catch (...) {
            // the thread keeps the scheduling of the thread that started it.
        }
        for (;;) {
            if (!urgent) {
                busy.store(true);
                Node* taken = pushed.exchange(nullptr);
                if (taken == nullptr) {
                    busy.store(false, std::memory_order_release);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    continue;
                }
                // oldest first, the order the work was handed over in.
                Node* ordered = nullptr;
                while (taken != nullptr) {
                    Node* next = taken->next;
                    taken->next = ordered;
                    ordered = taken;
                    taken = next;
                }
                while (ordered != nullptr) {
                    std::unique_ptr<Node> node(ordered);
                    ordered = node->next;
                    node->task->run(false);
                }
                busy.store(false, std::memory_order_release);
                continue;
            }
            std::shared_ptr<BackgroundTask> task;
            {
                std::unique_lock lock(mutex);
                wake.wait(lock, [this] { return !queue.empty(); });
                busy.store(true, std::memory_order_release);
                task = std::move(queue.front());
                queue.pop_front();
            }
            task->run(true);
            busy.store(false, std::memory_order_release);
        }
    }
};

Lane& below() {
    static Lane* instance = new Lane(false);
    return *instance;
}

Lane& urgent() {
    static Lane* instance = new Lane(true);
    return *instance;
}

}  // namespace

void name_this_thread(const char* name) {
#if defined(__linux__)
    pthread_setname_np(pthread_self(), name);
#else
    (void)name;
#endif
}

bool helpers_idle() { return below().idle() && urgent().idle(); }

bool BackgroundTask::promote() {
    if (state_.load(std::memory_order_acquire) != State::New) return false;
    // the task waits in both queues; whichever helper reaches it first runs it,
    // and the other finds it started.
    urgent().add(shared_from_this());
    return true;
}

void BackgroundTask::discard(std::function<void()> cleanup) {
    std::function<void()> now;
    {
        std::lock_guard lock(mutex_);
        cleanup_ = std::move(cleanup);
        State state = state_.load(std::memory_order_acquire);
        switch (state) {
            case State::New:
                state_.store(State::Discarded, std::memory_order_release);
                cleanup_ = nullptr;
                return;
            case State::Running:
            case State::RunningUrgent:
                state_.store(State::Abandoned, std::memory_order_release);
                return;
            case State::Done:
                state_.store(State::Discarded, std::memory_order_release);
                now = std::move(cleanup_);
                cleanup_ = nullptr;
                break;
            case State::Abandoned:
            case State::Discarded:
                return;
        }
    }
    if (now) submit_background(std::move(now));
}

void BackgroundTask::run(bool on_urgent) {
    {
        std::lock_guard lock(mutex_);
        if (state_.load(std::memory_order_acquire) != State::New) return;
        state_.store(on_urgent ? State::RunningUrgent : State::Running,
                     std::memory_order_release);
    }
    try {
        work_();
    } catch (...) {
        // the work captured what it reports; nothing more escapes the thread.
    }
    std::function<void()> release;
    {
        std::lock_guard lock(mutex_);
        if (state_.load(std::memory_order_acquire) == State::Abandoned) {
            state_.store(State::Discarded, std::memory_order_release);
            release = std::move(cleanup_);
            cleanup_ = nullptr;
        } else {
            state_.store(State::Done, std::memory_order_release);
        }
    }
    finished_.notify_all();
    if (release) {
        try {
            release();
        } catch (...) {
            // a cleanup that fails leaves nothing more to do with the result.
        }
    }
}

void BackgroundTask::join() {
    run(false);
    std::unique_lock lock(mutex_);
    finished_.wait(lock, [this] { return !running(); });
}

bool BackgroundTask::wait_done_for(std::chrono::nanoseconds limit) {
    std::unique_lock lock(mutex_);
    return finished_.wait_for(lock, limit, [this] { return done(); });
}

void start_helpers() {
    urgent().start();
    below().start();
    console_prepare();
}

std::shared_ptr<BackgroundTask> submit_background(std::function<void()> work) {
    auto task = std::make_shared<BackgroundTask>(std::move(work));
    below().add(task);
    return task;
}

std::shared_ptr<BackgroundTask> submit_urgent(std::function<void()> work) {
    auto task = std::make_shared<BackgroundTask>(std::move(work));
    urgent().add(task);
    return task;
}

}  // namespace tempo::detail
