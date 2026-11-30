#include "FreezeAhead.h"
#include "ConsoleLines.h"

#include <atomic>
#include <cstdio>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "DirectRuns.h"
#include "tempo/detail/Console.h"

namespace tempo::detail::freeze_ahead {
namespace {

using Key = const void*;
using DefinitionRef = std::weak_ptr<const SetlistAccess::Definition>;

/// a recorded author state. Held weakly: robot code's handles alone keep it
/// alive, and its destructor drops its record (`gone`).
struct Owner {
    std::weak_ptr<SetlistAccess::AuthorState> setlist;
    std::weak_ptr<ComposerAccess::AuthorState> composer;
    bool route = false;
};

/// what a step's preparation of an owner met, in the order it met it: a
/// Setlist or route it froze or found frozen, or a console line it printed.
/// A hook Setlist commits a freeze of its own (`own_commit`), which stands
/// whether the freeze around it publishes or not.
struct Event {
    Key child = nullptr;
    std::string line;
    bool own_commit = false;
};

struct Records {
    std::mutex mutex;
    std::unordered_map<Key, Owner> objects;
    // each author state a step froze and robot code has not used
    std::unordered_set<Key> speculative;
    // containment among frozen author states
    std::unordered_map<Key, std::unordered_set<Key>> children;
    std::unordered_map<Key, std::unordered_set<Key>> parents;
    // per owner, what its preparation in a step met, replayed as robot code
    // first uses it so its lines print in the order its own freeze prints them
    std::unordered_map<Key, std::vector<Event>> events;
    // a route's authoring as it stood before a step's freeze of it closed it
    std::unordered_map<Key, std::shared_ptr<ComposerAccess::AuthorState>> before;
    // per route, the root a step compiled for its one-route Setlist, which the
    // route's one-route auto runs: the route's undo, or freeing the Composer,
    // lets go of it
    std::unordered_map<Key, std::vector<std::pair<Key, DefinitionRef>>> roots;
    // those roots' definitions, which freeing their one-route Setlist keeps
    std::unordered_set<Key> kept;
    // what start() runs for a recorded Setlist freed off the robot loop, such
    // as by a helper finishing a build that held it: freed on the next
    // pre-planning loop, since freeing it reaches the command scheduler
    std::vector<std::shared_ptr<DirectAuto>> parked;
    // whether anything above is kept, read without the lock: a use of an auto
    // no step froze takes no lock
    std::atomic<bool> any{false};
};

Records& records() {
    static Records* kept = new Records();
    return *kept;
}

// the robot loop's thread, the one pre-planning runs on, known from its first
// loop; records exist only after a step, which that loop takes
std::atomic<std::thread::id> g_loop{};

thread_local bool t_stepping = false;
// the author states whose own preparation runs on this thread, innermost last
thread_local std::vector<Key> t_freezing;
// the routes a step on this thread prepared, given their authoring back if it fails
thread_local std::vector<std::shared_ptr<ComposerAccess::AuthorState>> t_prepared;
// per freeze transaction open on this thread, innermost last, what robot code's
// freeze reached; each is used only once its transaction publishes
thread_local std::vector<std::vector<Key>> t_uses;
// whether this thread holds the records' lock, and the author states freed
// meanwhile, whose records drop once it lets go. Trivially destructible, so a
// state freed during static destruction still reads them.
thread_local bool t_locked = false;
/// a freed author state and what it had frozen, by address and weakly.
struct Freed {
    Key key;
    Key definition;
    DefinitionRef compiled;
};
thread_local std::vector<Freed>* t_gone = nullptr;

void drop_gone();

/// the records' lock. An author state freed while it is held, by the last
/// strong reference going out of scope under it, drops its record after.
class Held {
public:
    Held() : lock_(records().mutex) { t_locked = true; }
    ~Held() {
        t_locked = false;
        lock_.unlock();
        drop_gone();
    }
    Held(const Held&) = delete;
    Held& operator=(const Held&) = delete;

private:
    std::unique_lock<std::mutex> lock_;
};

Key container() { return t_freezing.empty() ? nullptr : t_freezing.back(); }

/// called under the lock.
void refresh(Records& r) {
    r.any.store(!r.speculative.empty() || !r.children.empty() || !r.events.empty() ||
                    !r.before.empty() || !r.roots.empty() || !r.objects.empty() ||
                    !r.parked.empty(),
                std::memory_order_release);
}

/// called under the lock.
void drop_object(Records& r, Key key) {
    if (r.speculative.contains(key) || r.children.contains(key) || r.parents.contains(key) ||
        r.before.contains(key) || r.events.contains(key) || r.roots.contains(key)) {
        return;
    }
    r.objects.erase(key);
}

/// called under the lock.
void forget_edges(Records& r, Key key) {
    if (auto found = r.children.find(key); found != r.children.end()) {
        const std::unordered_set<Key> children = std::move(found->second);
        r.children.erase(found);
        for (Key child : children) {
            if (auto up = r.parents.find(child); up != r.parents.end()) {
                up->second.erase(key);
                if (up->second.empty()) r.parents.erase(up);
            }
            drop_object(r, child);
        }
    }
    if (auto found = r.parents.find(key); found != r.parents.end()) {
        const std::unordered_set<Key> parents = std::move(found->second);
        r.parents.erase(found);
        for (Key parent : parents) {
            if (auto down = r.children.find(parent); down != r.children.end()) {
                down->second.erase(key);
                if (down->second.empty()) r.children.erase(down);
            }
            drop_object(r, parent);
        }
    }
    drop_object(r, key);
}

/// take the roots kept for `key` into `out`, or drop them when `out` is
/// null. Called under the lock.
void take_roots(Records& r, Key key, std::vector<DefinitionRef>* out) {
    const auto found = r.roots.find(key);
    if (found == r.roots.end()) return;
    for (const auto& [definition, root] : found->second) {
        r.kept.erase(definition);
        if (out != nullptr) out->push_back(root);
    }
    r.roots.erase(found);
}

/// forget everything kept for `key` but its object. Called under the lock.
void forget(Records& r, Key key) {
    r.before.erase(key);
    r.events.erase(key);
    take_roots(r, key, nullptr);
    forget_edges(r, key);
}

/// let go of the cached roots of these definitions, once the lock is out.
void forget_roots(const std::vector<DefinitionRef>& roots) {
    for (const DefinitionRef& root : roots) {
        if (auto definition = root.lock()) forget_scheduled_root(definition.get());
    }
}

/// give `owner` back the authoring kept before a step's freeze of it. Called
/// under the lock.
void restore(Records& r, const std::shared_ptr<ComposerAccess::AuthorState>& owner) {
    auto found = r.before.find(owner.get());
    if (found == r.before.end()) return;
    const std::shared_ptr<const ComposerAccess::AuthorState> kept = std::move(found->second);
    r.before.erase(found);
    *owner = *kept;
}

/// drop the record of the author state `key`, freed. The roots a step
/// compiled for it go into `orphaned`, to be let go of now, but for a
/// one-route Setlist's, which its route's one-route auto still runs. Called
/// under the lock.
void purge(Records& r, const Freed& gone, std::vector<DefinitionRef>& orphaned) {
    const Key key = gone.key;
    if (r.speculative.erase(key) != 0) {
        take_roots(r, key, &orphaned);
        // by address: a strong reference dropped under the lock could free a
        // state, whose destructor takes the lock.
        if (gone.definition != nullptr && !r.kept.contains(gone.definition)) {
            orphaned.push_back(gone.compiled);
        }
    }
    forget(r, key);
    r.objects.erase(key);
}

void drop_gone() {
    while (t_gone != nullptr && !t_gone->empty()) {
        const std::vector<Freed> freed = std::move(*t_gone);
        t_gone->clear();
        std::vector<DefinitionRef> orphaned;
        {
            Held held;
            Records& r = records();
            for (const Freed& each : freed) purge(r, each, orphaned);
            refresh(r);
        }
        // a root a step compiled for an auto robot code freed unused.
        forget_roots(orphaned);
    }
}

void freed(Key key, const std::shared_ptr<const SetlistAccess::Definition>& compiled) noexcept {
    Records& r = records();
    if (!r.any.load(std::memory_order_acquire)) return;
    try {
        if (t_gone == nullptr) t_gone = new std::vector<Freed>();
        t_gone->push_back({key, compiled.get(), compiled});
        if (!t_locked) drop_gone();
    } catch (...) {
        // a record left behind names a freed key no live state can match: a
        // lookup checks its owner is alive.
    }
}

/// whether the record of `key` names an author state still alive. Called
/// under the lock.
bool alive(const Records& r, Key key) {
    const auto found = r.objects.find(key);
    if (found == r.objects.end()) return false;
    return found->second.route ? !found->second.composer.expired()
                               : !found->second.setlist.expired();
}

/// whether `key` is frozen only by a step, its state alive. Called under the lock.
bool speculative(const Records& r, Key key) {
    return r.speculative.contains(key) && alive(r, key);
}

/// add to `lines` the lines `key` and what its step's preparation met hold,
/// in the order that preparation printed them, as a freeze of them prints
/// them: a Setlist's on every freeze, so they stay held, and a route's once,
/// so they are taken and the route's kept authoring counts them checked. A
/// hook Setlist met on the way goes into `own`: its own freeze commits as it
/// is met. Called under the lock.
void take_lines(Records& r, Key key, std::unordered_set<Key>& seen,
                std::vector<std::string>& lines, std::vector<Key>& own) {
    if (!speculative(r, key) || !seen.insert(key).second) return;
    const auto found = r.events.find(key);
    if (found == r.events.end()) return;
    const bool route = r.objects.at(key).route;
    std::vector<Event> kept;
    for (Event& event : found->second) {
        if (event.child != nullptr) {
            if (event.own_commit && speculative(r, event.child)) own.push_back(event.child);
            take_lines(r, event.child, seen, lines, own);
            kept.push_back(std::move(event));
        } else if (route) {
            lines.push_back(std::move(event.line));
            if (auto before = r.before.find(key); before != r.before.end()) {
                before->second->limits_checked = true;
            }
        } else {
            lines.push_back(event.line);
            kept.push_back(std::move(event));
        }
    }
    if (kept.empty()) {
        r.events.erase(found);
    } else {
        found->second = std::move(kept);
    }
}

void print(const std::vector<std::string>& lines) {
    for (const std::string& line : lines) ::tempo::detail::console_err(line);
}

void use(const void* owner, bool print_lines);

void reach(Key key, Owner owner, bool own_commit) {
    const Key holder = container();
    if (holder == key) return;
    if (!t_stepping) {
        if (t_uses.empty()) {
            used(key);
            return;
        }
        // robot code's freeze prints what a step held as it reaches it, as its
        // own freeze of it would, and uses it once the freeze publishes; a
        // hook Setlist inside it is used now, as its own freeze publishes.
        t_uses.back().push_back(key);
        Records& r = records();
        if (!r.any.load(std::memory_order_acquire)) return;
        std::vector<std::string> lines;
        std::vector<Key> own;
        {
            Held held;
            std::unordered_set<Key> seen;
            take_lines(r, key, seen, lines, own);
            refresh(r);
        }
        print(lines);
        for (Key hook : own) use(hook, false);
        return;
    }
    if (holder == nullptr) return;
    Records& r = records();
    Held held;
    r.children[holder].insert(key);
    r.parents[key].insert(holder);
    r.events[holder].push_back({key, {}, own_commit});
    r.objects.try_emplace(key, std::move(owner));
    refresh(r);
}

/// the end of the outermost step: a freeze that failed froze nothing, so the
/// routes it prepared get their authoring back, what it found inside them is
/// contained by nothing, and the lines it held are dropped, to print again
/// with its next freeze.
void ended() {
    std::vector<std::shared_ptr<ComposerAccess::AuthorState>> prepared = std::move(t_prepared);
    t_prepared.clear();
    {
        Records& r = records();
        Held held;
        for (const auto& owner : prepared) {
            if (!r.speculative.contains(owner.get())) restore(r, owner);
            drop_object(r, owner.get());
        }
        std::vector<Key> failed;
        for (const auto& [owner, unused] : r.events) {
            if (!r.speculative.contains(owner)) failed.push_back(owner);
        }
        for (const auto& [owner, unused] : r.children) {
            if (!r.speculative.contains(owner)) failed.push_back(owner);
        }
        for (Key owner : failed) forget(r, owner);
        refresh(r);
    }
}

/// promote `key` and what its step's preparation met, in that order, adding
/// the lines it held to `lines`. Called under the lock.
void promote(Records& r, Key key, std::unordered_set<Key>& promoted,
             std::vector<std::string>& lines) {
    if (promoted.contains(key) || r.speculative.erase(key) == 0) return;
    promoted.insert(key);
    const auto found = r.events.find(key);
    if (found == r.events.end()) return;
    const std::vector<Event> met = std::move(found->second);
    r.events.erase(found);
    for (const Event& event : met) {
        if (event.child != nullptr) {
            promote(r, event.child, promoted, lines);
        } else {
            lines.push_back(event.line);
        }
    }
}

void use(const void* owner, bool print_lines) {
    Records& r = records();
    if (t_stepping || !r.any.load(std::memory_order_acquire)) return;
    std::vector<std::string> lines;
    {
        Held held;
        if (!speculative(r, owner)) return;
        std::unordered_set<Key> promoted;
        promote(r, owner, promoted, lines);
        for (Key each : promoted) forget(r, each);
        refresh(r);
    }
    if (print_lines) print(lines);
}

}  // namespace

Stepping::Stepping() : outer_(t_stepping) { t_stepping = true; }

Stepping::~Stepping() {
    t_stepping = outer_;
    if (outer_) return;
    try {
        ended();
    } catch (...) {
        // records left as they are hold nothing robot code can see but memory.
    }
}

bool in_step() { return t_stepping; }

Freezing::Freezing(const void* owner) { t_freezing.push_back(owner); }

Freezing::~Freezing() { t_freezing.pop_back(); }

Uses::Uses() { t_uses.emplace_back(); }

Uses::~Uses() { t_uses.pop_back(); }

void Uses::publish() {
    std::vector<Key> reached = std::move(t_uses.back());
    t_uses.back().clear();
    // their lines printed as the freeze reached them.
    for (Key key : reached) use(key, false);
}

void reached(const std::shared_ptr<SetlistAccess::AuthorState>& owner) {
    reach(owner.get(), Owner{owner, {}, false}, false);
}

void reached(const std::shared_ptr<ComposerAccess::AuthorState>& owner) {
    reach(owner.get(), Owner{{}, owner, true}, false);
}

void reached_hook(const std::shared_ptr<SetlistAccess::AuthorState>& owner) {
    reach(owner.get(), Owner{owner, {}, false}, true);
}

void preparing(const std::shared_ptr<ComposerAccess::AuthorState>& owner) {
    if (!t_stepping) return;
    Records& r = records();
    Held held;
    if (r.before.contains(owner.get())) return;
    r.before.emplace(owner.get(), std::make_shared<ComposerAccess::AuthorState>(*owner));
    r.objects.try_emplace(owner.get(), Owner{{}, owner, true});
    t_prepared.push_back(owner);
    refresh(r);
}

void committing(const std::vector<std::shared_ptr<SetlistAccess::AuthorState>>& setlists,
                const std::vector<std::shared_ptr<ComposerAccess::AuthorState>>& composers) {
    if (!t_stepping) return;
    Records& r = records();
    Held held;
    for (const auto& owner : setlists) {
        r.speculative.insert(owner.get());
        r.objects.try_emplace(owner.get(), Owner{owner, {}, false});
    }
    for (const auto& owner : composers) {
        r.speculative.insert(owner.get());
        r.objects.try_emplace(owner.get(), Owner{{}, owner, true});
    }
    refresh(r);
}

bool is_ahead(const void* owner) {
    Records& r = records();
    if (!r.any.load(std::memory_order_acquire)) return false;
    Held held;
    return speculative(r, owner);
}

bool hold(const std::string& line) {
    if (!t_stepping) return false;
    const Key holder = container();
    if (holder == nullptr) return false;
    Records& r = records();
    Held held;
    r.events[holder].push_back({nullptr, line, false});
    refresh(r);
    return true;
}

void used(const void* owner) { use(owner, true); }

bool undo(const void* owner) {
    Records& r = records();
    // a step authors nothing, so nothing it does undoes a freeze.
    if (t_stepping || !r.any.load(std::memory_order_acquire)) return false;
    // what an undone freeze compiled, let go of once the lock is out.
    struct Compiled {
        std::shared_ptr<const SetlistAccess::Definition> definition;
        std::shared_ptr<DirectAuto> direct;
    };
    std::vector<Compiled> compiled;
    // the states undone, released once the lock is out too.
    std::vector<std::shared_ptr<SetlistAccess::AuthorState>> setlists;
    std::vector<std::shared_ptr<ComposerAccess::AuthorState>> composers;
    {
        Held held;
        if (!speculative(r, owner)) return false;
        std::unordered_set<Key> seen;
        std::vector<Key> pending{owner};
        std::vector<DefinitionRef> roots;
        while (!pending.empty()) {
            const Key next = pending.back();
            pending.pop_back();
            if (!seen.insert(next).second) continue;
            if (!r.speculative.contains(next)) continue;
            // held now, so a helper letting go of its last reference cannot
            // free it under the undo; one already freed has nothing to undo.
            const auto found = r.objects.find(next);
            if (found == r.objects.end()) continue;
            if (found->second.route) {
                auto state = found->second.composer.lock();
                if (!state) continue;
                composers.push_back(std::move(state));
            } else {
                auto state = found->second.setlist.lock();
                if (!state) continue;
                setlists.push_back(std::move(state));
            }
            r.speculative.erase(next);
            take_roots(r, next, &roots);
            if (auto up = r.parents.find(next); up != r.parents.end()) {
                pending.insert(pending.end(), up->second.begin(), up->second.end());
            }
        }
        for (const DefinitionRef& root : roots) {
            if (auto definition = root.lock()) compiled.push_back({definition, nullptr});
        }
        for (Key each : seen) {
            r.events.erase(each);
            take_roots(r, each, nullptr);
            forget_edges(r, each);
        }
        for (const auto& each : composers) {
            each->frozen.reset();
            restore(r, each);
            drop_object(r, each.get());
        }
        for (const auto& each : setlists) {
            compiled.push_back({std::move(each->frozen), std::move(each->direct)});
            each->frozen.reset();
            each->direct.reset();
        }
        refresh(r);
    }
    for (Compiled& each : compiled) {
        each.direct.reset();
        if (each.definition) forget_scheduled_root(each.definition.get());
    }
    return true;
}

void undo_all() {
    Records& r = records();
    if (t_stepping || !r.any.load(std::memory_order_acquire)) return;
    std::vector<Key> keys;
    {
        Held held;
        keys.assign(r.speculative.begin(), r.speculative.end());
    }
    for (Key key : keys) undo(key);
}

void keeps_root(const void* route,
                const std::shared_ptr<const SetlistAccess::Definition>& definition) {
    if (!t_stepping || !definition) return;
    Records& r = records();
    Held held;
    if (!r.speculative.contains(route)) return;
    r.roots[route].emplace_back(definition.get(), definition);
    r.kept.insert(definition.get());
    refresh(r);
}

void released(const void* route) noexcept {
    Records& r = records();
    if (!r.any.load(std::memory_order_acquire)) return;
    try {
        std::vector<DefinitionRef> roots;
        {
            Held held;
            if (!r.speculative.contains(route)) return;
            take_roots(r, route, &roots);
            refresh(r);
        }
        forget_roots(roots);
    } catch (...) {
        // the root stays cached, as a used route's does.
    }
}

void gone(SetlistAccess::AuthorState* owner) noexcept {
    Records& r = records();
    // what start() runs, freed off the loop once pre-planning has run: a step
    // may have made it, and a use since leaves it made. Freed on the loop, or
    // under the lock, it is freed in place.
    const std::thread::id loop = g_loop.load(std::memory_order_acquire);
    if (owner->direct && !t_locked && loop != std::thread::id{} &&
        std::this_thread::get_id() != loop) {
        try {
            Held held;
            r.parked.push_back(std::move(owner->direct));
            refresh(r);
        } catch (...) {
            // freed here with the state.
        }
    }
    if (!r.any.load(std::memory_order_acquire)) return;
    // read in the state's destructor, while what it froze is still held.
    freed(owner, owner->frozen);
}

void drain() {
    g_loop.store(std::this_thread::get_id(), std::memory_order_release);
    Records& r = records();
    if (!r.any.load(std::memory_order_acquire)) return;
    std::vector<std::shared_ptr<DirectAuto>> parked;
    {
        Held held;
        parked.swap(r.parked);
        refresh(r);
    }
}

void gone(const ComposerAccess::AuthorState* owner) noexcept { freed(owner, nullptr); }

std::size_t edges_for_testing() {
    Held held;
    std::size_t edges = 0;
    for (const auto& [parent, children] : records().children) edges += children.size();
    return edges;
}

std::size_t ahead_for_testing() {
    Held held;
    return records().speculative.size();
}

std::size_t records_for_testing() {
    Held held;
    return records().objects.size();
}

void reset_for_testing() {
    Records& r = records();
    // freed once the lock is out, as `drain` frees them.
    std::vector<std::shared_ptr<DirectAuto>> parked;
    Held held;
    parked.swap(r.parked);
    r.objects.clear();
    r.speculative.clear();
    r.children.clear();
    r.parents.clear();
    r.events.clear();
    r.before.clear();
    r.roots.clear();
    r.kept.clear();
    refresh(r);
}

}  // namespace tempo::detail::freeze_ahead

namespace tempo {

Setlist::AuthorState::~AuthorState() { detail::freeze_ahead::gone(this); }

Composer::AuthorState::~AuthorState() { detail::freeze_ahead::gone(this); }

}  // namespace tempo
