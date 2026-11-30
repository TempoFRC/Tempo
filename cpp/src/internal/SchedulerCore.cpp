#include "SchedulerCore.h"
#include "ConsoleLines.h"
#include "tempo/detail/Console.h"

#include <algorithm>
#include <cstdio>
#include <utility>

namespace tempo::detail {

bool SchedulerIdentity::was_released(const void* subsystem) const {
    return std::find(released.begin(), released.end(), subsystem) != released.end();
}

TailOwner::TailOwner(SchedulerBackend& backend, MakeCommand make)
    : backend_(backend), make_(std::move(make)) {}

bool TailOwner::schedule(std::unique_ptr<RecoveryTail> tail) {
    RecoveryTail& held = *tail;
    Entry entry{std::move(tail), make_(held, *this), false};
    const CommandHandle handle = entry.command.handle;
    tails_.push_back(std::move(entry));
    backend_.schedule(handle);
    if (backend_.is_scheduled(handle)) return true;
    // the scheduler turned the tail away; the recovery it carries ends here,
    // as an interrupted command does.
    for (Entry& refused : tails_) {
        if (refused.command.handle != handle) continue;
        refused.ended = true;
        refused.tail->end(true);
        break;
    }
    return false;
}

void TailOwner::ended(const RecoveryTail& tail) {
    for (Entry& entry : tails_) {
        if (entry.tail.get() == &tail) entry.ended = true;
    }
}

void TailOwner::reap() {
    std::erase_if(tails_, [this](const Entry& entry) {
        return entry.ended && !backend_.is_scheduled(entry.command.handle);
    });
    std::vector<std::weak_ptr<SchedulerIdentity>> waiting;
    for (const auto& weak : handing_off_) {
        auto identity = weak.lock();
        if (!identity) continue;
        if (identity->restarted) {
            waiting.push_back(weak);
            continue;
        }
        identity->handing_off = false;
        identity->released.clear();
    }
    handing_off_ = std::move(waiting);
}

const RecoveryTail* TailOwner::tail_of(CommandHandle command) const {
    for (const Entry& entry : tails_) {
        if (entry.command.handle == command) return entry.tail.get();
    }
    return nullptr;
}

void TailOwner::settle_later(std::weak_ptr<SchedulerIdentity> identity) {
    handing_off_.push_back(std::move(identity));
}

void SchedulerBackend::schedule_by_route(CommandHandle command) {
    if (!watching_) {
        watching_ = true;
        on_command_initialize([this](CommandHandle started) {
            if (std::erase(pending_, started) > 0 && !by_route(started)) {
                by_routes_.push_back(started);
            }
        });
        on_command_end([this](CommandHandle ended) { std::erase(by_routes_, ended); });
        on_loop_start([this] { pending_.clear(); });
    } else {
        // asked for with every schedule: a scheduler told to unregister its
        // subsystems drops the loop start too.
        keep_loop_start();
    }
    if (std::find(pending_.begin(), pending_.end(), command) == pending_.end()) {
        pending_.push_back(command);
    }
    schedule(command);
    // started, it has joined the record already; refused, it never will.
    if (schedules_at_once()) std::erase(pending_, command);
}

bool SchedulerBackend::by_route(CommandHandle command) const {
    return std::find(by_routes_.begin(), by_routes_.end(), command) != by_routes_.end();
}

SchedulerPort make_scheduler_port(SchedulerBackend& backend,
                                  std::shared_ptr<SchedulerIdentity> identity,
                                  TailOwner* tails) {
    SchedulerBackend* scheduler = &backend;
    SchedulerPort port;
    port.is_scheduled = [scheduler](CommandHandle command) {
        return scheduler->is_scheduled(command);
    };
    port.schedule = [scheduler](CommandHandle command) { scheduler->schedule(command); };
    port.cancel = [scheduler](CommandHandle command) { scheduler->cancel(command); };
    port.requiring = [scheduler](const void* subsystem) {
        return scheduler->requiring(subsystem);
    };
    port.default_command = [scheduler](const void* subsystem) {
        return scheduler->default_command(subsystem);
    };
    port.name = [scheduler](CommandHandle command) { return scheduler->name(command); };
    port.schedule_by_route = [scheduler](CommandHandle command) {
        scheduler->schedule_by_route(command);
    };
    port.by_route = [scheduler](CommandHandle command) { return scheduler->by_route(command); };
    port.runs_directly = [scheduler, identity] {
        const CommandHandle runner = identity ? identity->runner() : nullptr;
        return runner != nullptr && scheduler->is_scheduled(runner);
    };
    if (tails != nullptr) {
        port.schedule_tail = [tails, identity](std::unique_ptr<RecoveryTail> tail) {
            const std::vector<const void*> requirements = tail->requirements();
            // the owner's hand-off settles at the next reap whether or not the
            // scheduler takes the tail.
            if (identity) tails->settle_later(identity);
            if (!tails->schedule(std::move(tail)) || !identity) return;
            for (const void* subsystem : requirements) {
                if (!identity->was_released(subsystem)) identity->released.push_back(subsystem);
            }
        };
    }
    return port;
}

HandOffCommand::HandOffCommand(std::unique_ptr<RouteStep> step,
                               std::shared_ptr<SchedulerIdentity> identity, std::string name)
    : step_(std::move(step)), identity_(std::move(identity)), name_(std::move(name)) {}

void HandOffCommand::initialize(CommandHandle self) {
    if (identity_->handing_off) {
        // the tails still hold subsystems this command names. The hand-off
        // stays as it is, so the scheduler leaves those with the tails when
        // this start ends, and settles at the first reap after that.
        refused_ = true;
        identity_->restarted = true;
        ::tempo::detail::console_errf(
            "[Tempo] command '%s' was scheduled again on the loop it handed off its"
            " recoveries; it ends at once",
            name_.c_str());
        return;
    }
    refused_ = false;
    identity_->self = self;
    identity_->released.clear();
    step_->initialize();
}

void HandOffCommand::end(bool interrupted) {
    if (refused_) {
        refused_ = false;
        identity_->restarted = false;
        return;
    }
    step_->end(interrupted);
}

bool HandOffCommand::is_finished() {
    if (refused_) return true;
    if (!step_->is_finished()) return false;
    // ending now as finished hands recoveries still running to their tails,
    // which take their subsystems from this command as it ends.
    identity_->handing_off = step_->hands_off();
    return true;
}

}  // namespace tempo::detail
