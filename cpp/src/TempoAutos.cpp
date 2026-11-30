#include "tempo/TempoAutos.h"
#include "internal/ConsoleLines.h"
#include "tempo/detail/Console.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <exception>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "internal/AutoFingerprint.h"
#include "internal/AutoRegistry.h"
#include "internal/Background.h"
#include "internal/CalibrationAccess.h"
#include "internal/ComposerAccess.h"
#include "internal/DirectRuns.h"
#include "internal/DirectScheduler.h"
#include "internal/FreezeAhead.h"
#include "internal/RouteSteps.h"
#include "internal/SetlistAccess.h"
#include "tempo/Composer.h"
#include "tempo/Facade.h"
#include "tempo/Setlist.h"
#include "tempo/TempoCalibration.h"

namespace tempo {

TempoAutos::Filter TempoAutos::Filter::setlists() const {
    Filter result = *this;
    result.setlists_ = true;
    return result;
}

TempoAutos::Filter TempoAutos::Filter::composers() const {
    Filter result = *this;
    result.composers_ = true;
    return result;
}

TempoAutos::Filter TempoAutos::Filter::named(const std::string& regex) const {
    Filter result = *this;
    result.named_ = std::make_shared<const std::regex>(regex);
    return result;
}

void TempoAutos::register_auto(Auto& routine) { detail::AutoRegistry::register_auto(nullptr, routine); }

void TempoAutos::register_auto(const std::string& name, Auto& routine) {
    detail::AutoRegistry::register_auto(&name, routine);
}

void TempoAutos::auto_register(bool enabled) { detail::AutoRegistry::auto_register(enabled); }

std::vector<std::string> TempoAutos::names() { return detail::AutoRegistry::names(); }

Auto* TempoAutos::get(std::string_view name) { return detail::AutoRegistry::get(name); }

std::vector<Auto*> TempoAutos::all() { return detail::AutoRegistry::all(); }

Auto* TempoAutos::selected() { return detail::AutoRegistry::selected(); }

void TempoAutos::pre_plan(std::function<Auto*()> pick) {
    detail::AutoRegistry::pre_plan(std::move(pick));
}

void TempoAutos::reset_for_testing() { detail::AutoRegistry::reset_for_testing(); }

}  // namespace tempo

namespace tempo::detail {
namespace {

struct Entry {
    std::string name;
    Auto* routine;
    // registered by hand: auto-registration turned off keeps it.
    bool kept;
    // a waiting auto whose clash a freeze has already said.
    bool reported = false;
};

struct Chooser {
    const void* identity;
    ChooserPort port;
    TempoAutos::Filter filter;
    std::vector<std::string> options;
    // robot code owns it and its options are found by name (`populate`).
    bool populated = false;
};

using Source = std::shared_ptr<const std::function<Auto*()>>;
using Check = std::shared_ptr<const std::function<bool()>>;
using Clock = std::shared_ptr<const std::function<double()>>;

/// the registry's state. Never destroyed, so an auto destroyed during static
/// destruction still finds it.
struct State {
    std::recursive_mutex mutex;
    std::vector<Entry> entries;
    // autos made or registered under a name another auto holds, waiting to be
    // compared with it by content. Listed nowhere.
    std::vector<Entry> pending;
    // whether the robot has been seen enabled since the program started; never
    // cleared.
    std::atomic<bool> enabled_once{false};
    // the names whose clash the console has printed.
    std::vector<std::string> reported_names;
    std::vector<Chooser> choosers;
    // the name each auto was made with, registered or not.
    std::vector<std::pair<const Auto*, std::string>> own_names;
    bool auto_register = true;
    Check installed_disabled;
    Check test_disabled;
    Clock test_clock;
    // whether the helper threads are idle, for a test; helpers_idle() otherwise.
    Check test_helpers_idle;
    // the pick Tempo pre-plans and where it comes from. Shared, so a loop takes
    // it without copying what it captured.
    Source source;
    // whether robot code named the source with `pre_plan`, whose pick warms
    // whatever `PlanningConfigs::warm_while_disabled` says.
    bool explicit_source = false;
    Auto* pinned = nullptr;
    // the pick whose pre-planning failed, when it last failed, and whether its
    // notice has printed.
    Auto* failed = nullptr;
    double failed_at = 0.0;
    // the pick the last pre-planning loop warmed.
    Auto* warmed_pick = nullptr;
    // how many loops of Tempo::update() have pre-planned, how many the
    // scheduler's last loop had seen, and whether the scheduler's loop has
    // run: a scheduler loop that follows another with no Tempo::update()
    // between them stands in for it.
    std::uint64_t update_ticks = 0;
    std::uint64_t update_ticks_seen = 0;
    bool scheduler_ticked = false;
    // the autos registered when the first pre-planning loop ran, in
    // registration order, that later loops have yet to freeze and build ahead
    // of their pick; unset until that loop. An auto registered later freezes as
    // it is picked, since robot code may still be writing it. Kept at each
    // auto's address as it moves; one destroyed leaves.
    std::optional<std::vector<Auto*>> ahead;
    // every Setlist and Composer alive, registered or not, so a pick that has
    // been destroyed is never read.
    std::unordered_set<const Auto*> live;
};

State& state() {
    static State* registry = new State();
    return *registry;
}

// set while this thread compares autos, whose freezes then compare nothing.
thread_local bool g_resolving = false;
// set while a freeze ahead of a pick runs, whose build a later loop starts.
thread_local bool g_deferring_builds = false;

/// how long a pick whose pre-planning failed waits before it is tried again.
constexpr double kRetryS = 1.0;

double now_s(const State& s) {
    if (s.test_clock) return (*s.test_clock)();
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool blank(const std::string& name) {
    return std::all_of(name.begin(), name.end(), [](char ch) {
        return std::isspace(static_cast<unsigned char>(ch)) != 0;
    });
}

Entry* find(State& s, std::string_view name) {
    for (Entry& entry : s.entries) {
        if (entry.name == name) return &entry;
    }
    return nullptr;
}

const std::string* own_name(State& s, const Auto* routine) {
    for (const auto& [owner, name] : s.own_names) {
        if (owner == routine) return &name;
    }
    return nullptr;
}

void remember_name(State& s, const Auto* routine, const std::string& name) {
    for (auto& [owner, known] : s.own_names) {
        if (owner == routine) {
            known = name;
            return;
        }
    }
    s.own_names.emplace_back(routine, name);
}

bool has_kept_name(State& s, const Auto* routine) {
    return std::any_of(s.entries.begin(), s.entries.end(), [routine](const Entry& entry) {
        return entry.routine == routine && entry.kept;
    });
}

bool registered(State& s, const Auto* routine) {
    return std::any_of(s.entries.begin(), s.entries.end(),
                       [routine](const Entry& entry) { return entry.routine == routine; });
}

void prune_choosers(State& s) {
    std::erase_if(s.choosers, [](const Chooser& chooser) {
        return chooser.port.alive && !chooser.port.alive();
    });
}

bool lists(const Chooser& chooser, const std::string& name) {
    return std::find(chooser.options.begin(), chooser.options.end(), name) !=
           chooser.options.end();
}

/// refuse to move `routine` off the entries it registered itself under when a
/// chooser lists one of them.
void require_unlisted(State& s, const Auto* routine) {
    prune_choosers(s);
    for (const Entry& entry : s.entries) {
        if (entry.routine != routine || entry.kept) continue;
        for (const Chooser& chooser : s.choosers) {
            if (lists(chooser, entry.name)) {
                throw std::logic_error(AutoRegistry::renamed_after_chooser(entry.name));
            }
        }
    }
}

/// warm and pin the root `pick`'s next start runs. Only a Setlist or a
/// Composer pre-plans; any other auto warms nothing. Both reach the auto
/// state they keep, so a loop builds nothing new for a pick already warmed.
void warm(Auto& pick) {
    if (auto* setlist = dynamic_cast<Setlist*>(&pick)) {
        pre_plan_auto(SetlistAccess::direct_auto(*setlist));
    } else if (auto* route = dynamic_cast<Composer*>(&pick)) {
        pre_plan_auto(ComposerAccess::direct_auto(*route));
    }
}

/// make the command `schedule()` runs for `pick` ahead of its schedule
/// (`prepare_scheduled_auto`).
void prepare_scheduled(Auto& pick) {
    std::shared_ptr<DirectAuto> made;
    if (auto* setlist = dynamic_cast<Setlist*>(&pick)) {
        made = SetlistAccess::made_direct_auto(*setlist);
    } else if (auto* route = dynamic_cast<Composer*>(&pick)) {
        made = ComposerAccess::made_direct_auto(*route);
    }
    // an auto not frozen yet has no root: the loop that warms it freezes it
    if (made) prepare_scheduled_auto(made);
}

/// whether `pick`'s pre-planning is complete. An auto robot code wrote itself
/// has nothing for Tempo to plan, so it never is.
bool pre_planned(Auto& pick) {
    if (auto* setlist = dynamic_cast<Setlist*>(&pick)) {
        return pre_planned_auto(SetlistAccess::direct_auto(*setlist));
    }
    if (auto* route = dynamic_cast<Composer*>(&pick)) {
        return pre_planned_auto(ComposerAccess::direct_auto(*route));
    }
    return false;
}

/// whether the active config has Tempo build registered autos ahead and warm
/// the pick while disabled (`PlanningConfigs::warm_while_disabled`); true
/// before Tempo is configured.
bool warms_while_disabled() {
    return !Tempo::is_ready() || Tempo::config().warm_while_disabled;
}

/// build the runtimes of the run `routine`'s next start begins on the
/// background helper, with no plans, where it is frozen and its drivetrain is
/// bound; an auto that cannot be built now is built by its warm-up or its
/// start instead. Nothing is built ahead where the config turns warming while
/// disabled off.
void prebuild(Auto& routine) {
    if (g_deferring_builds || !warms_while_disabled()) return;
    try {
        if (!auto_frozen(routine)) return;
        if (auto* setlist = dynamic_cast<Setlist*>(&routine)) {
            prebuild_auto(SetlistAccess::direct_auto(*setlist));
        } else if (auto* route = dynamic_cast<Composer*>(&routine)) {
            prebuild_auto(ComposerAccess::direct_auto(*route));
        }
    } catch (...) {
        // nothing is built ahead; the auto's warm-up or start builds what it needs.
    }
}

/// freeze `routine`, a Setlist or a Composer, as its first pre-plan would. A
/// registered auto's freeze builds its runtimes ahead (`AutoRegistry::frozen`).
void freeze(Auto& routine) {
    if (auto* setlist = dynamic_cast<Setlist*>(&routine)) {
        SetlistAccess::freeze(*setlist);
    } else if (auto* route = dynamic_cast<Composer*>(&routine)) {
        ComposerAccess::freeze(*route);
    }
}

/// take one step ahead of a pick for the next auto registered before the
/// first pre-planning loop: freeze it, as its first pick would, or, frozen,
/// compile its root and start building its runtimes. A first pick of it then
/// warms a compiled root whose runtimes are already being built; one that froze
/// inside another, such as a named Composer a Setlist drives, is built ahead
/// too, and one already built finds nothing left to build. A freeze and a
/// compile each hold a loop, and on a roboRIO together overran one
/// (2026-10-28). There the compile is most of a first pick: the WPILib adapter
/// pays about 5.5 ms for each command it composes into a WPILib group, which
/// records a stack trace for it, against 1.5 ms for the freeze of a two-route
/// Setlist (2026-10-29). So a loop takes one step, only once `pick` is
/// pre-planned, so its own plans never queue behind these builds, only while
/// the helper threads are idle, so no step competes with another's builds, and
/// never on a loop that warms a new pick. The auto is used on this loop, the thread its
/// owner moves and destroys it on, as the pick is. What a step freezes stays
/// the step's until robot code uses it (`freeze_ahead`). Java and Python freeze
/// ahead the same way.
void freeze_one_ahead(Auto& pick) {
    State& s = state();
    Check idle;
    {
        std::scoped_lock lock(s.mutex);
        if (!s.ahead || s.ahead->empty()) return;
        idle = s.test_helpers_idle;
    }
    if (!(idle ? (*idle)() : helpers_idle())) return;
    // the pick's own plans first: a freeze starts builds they would queue behind.
    bool ready = false;
    try {
        ready = pre_planned(pick);
    } catch (...) {
        // a pick that cannot say how it stands leaves the others to their picks.
    }
    if (!ready) return;
    while (true) {
        Auto* next = nullptr;
        {
            std::scoped_lock lock(s.mutex);
            if (s.ahead->empty()) return;
            next = s.ahead->front();
            s.ahead->erase(s.ahead->begin());
            // the pick is warmed already, and an auto no longer registered is
            // no pick's.
            if (next == &pick || !registered(s, next)) continue;
        }
        try {
            if (!auto_frozen(*next)) {
                // the freeze alone this loop; its build on a later one.
                g_deferring_builds = true;
                try {
                    freeze(*next);
                } catch (...) {
                    g_deferring_builds = false;
                    throw;
                }
                g_deferring_builds = false;
                // an auto Tempo did not build has nothing to freeze or build.
                if (!auto_frozen(*next)) continue;
                std::scoped_lock lock(s.mutex);
                s.ahead->insert(s.ahead->begin(), next);
                return;
            }
            prebuild(*next);
        } catch (...) {
            // the auto's pick freezes it again and reports why it cannot.
        }
        return;
    }
}

void unpin() {
    State& s = state();
    bool had = false;
    {
        std::scoped_lock lock(s.mutex);
        had = s.pinned != nullptr;
        s.pinned = nullptr;
        s.failed = nullptr;
        // the next disabled loop warms its pick as new.
        s.warmed_pick = nullptr;
    }
    if (had) WarmSelection::unpin_all();
}

void watch_scheduler_loop() {
    on_scheduler_loop_start([] { AutoRegistry::tick(false); });
}

void offer(Chooser& chooser, const std::string& name, Auto* routine) {
    if (lists(chooser, name)) return;
    if (chooser.populated && !AutoRegistry::has_command(routine)) return;
    if (!AutoRegistry::accepts(chooser.filter, name, routine)) return;
    chooser.options.push_back(name);
    chooser.port.add_option(name, routine);
}

bool enabled_once(State& s);

/// list `routine` under `name`, or, when another auto holds the name, set it
/// aside to be compared with that one.
void add(State& s, const std::string& name, Auto& routine, bool kept) {
    if (Entry* existing = find(s, name)) {
        if (existing->routine == &routine) {
            existing->kept = existing->kept || kept;
            return;
        }
        for (Entry& waiting : s.pending) {
            if (waiting.name == name && waiting.routine == &routine) {
                waiting.kept = waiting.kept || kept;
                return;
            }
        }
        s.pending.push_back(Entry{name, &routine, kept});
        enabled_once(s);
        return;
    }
    s.entries.push_back(Entry{name, &routine, kept});
    prune_choosers(s);
    for (Chooser& chooser : s.choosers) offer(chooser, name, &routine);
}

/// the content of `routine`, empty when it has none or cannot be read.
std::optional<std::string> content(Auto& routine) {
    try {
        return auto_fingerprint(routine);
    } catch (const std::exception&) {
        return std::nullopt;
    }
}

/// whether `routine` is frozen by robot code's own use, not only by a step
/// ahead of a pick.
bool robot_frozen(const Auto& routine) {
    if (!auto_frozen(routine)) return false;
    if (const auto* setlist = dynamic_cast<const Setlist*>(&routine)) {
        return !freeze_ahead::is_ahead(SetlistAccess::author_state(*setlist));
    }
    if (const auto* route = dynamic_cast<const Composer*>(&routine)) {
        return !freeze_ahead::is_ahead(ComposerAccess::author_state(*route));
    }
    return true;
}

/// who compares the autos waiting under a taken name.
enum class Compare { AtFreeze, OnLoop, ByCall };

/// whether the robot is disabled; true where nothing reads the driver station.
bool robot_disabled(State& s) {
    Check disabled;
    {
        std::scoped_lock lock(s.mutex);
        disabled = s.test_disabled ? s.test_disabled : s.installed_disabled;
    }
    if (!disabled) return true;
    try {
        return (*disabled)();
    } catch (const std::exception&) {
        return true;
    }
}

/// whether the robot has been enabled since the program started, as far as the
/// registry has seen: it looks on every robot loop, as an auto is made under a
/// taken name, at a freeze and at each call that reads the registry, and a
/// route or auto that starts says so (`AutoRegistry::auto_started`).
bool enabled_once(State& s) {
    if (!s.enabled_once.load() && !robot_disabled(s)) s.enabled_once.store(true);
    return s.enabled_once.load();
}

/// print the clash under `name`, the first time the name clashes.
void report_clash(State& s, const std::string& name) {
    {
        std::scoped_lock lock(s.mutex);
        if (std::find(s.reported_names.begin(), s.reported_names.end(), name) !=
            s.reported_names.end()) {
            return;
        }
        s.reported_names.push_back(name);
    }
    ::tempo::detail::console_err(AutoRegistry::duplicate_name_kept(name));
}

/// compare every waiting auto that `involves` names with the auto holding its
/// name, freezing both, or, at a freeze, only a pair that has frozen already.
/// Same content drops the waiting auto, keeping the holder when the waiting
/// one was registered by hand. Different content drops it and throws on the
/// first such pair only `ByCall`, from the calls robot code makes, until the
/// robot is first enabled: a throw there is seen as the robot starts up. A
/// pre-planning loop (`OnLoop`), and a call once the robot has been enabled,
/// throw nothing, since a throw out of the robot loop or out of `DisabledInit`
/// between autonomous and teleop ends the robot program: they print the clash
/// once for the name, drop the waiting auto and leave the name with the
/// first. A freeze prints a clash the same way and the auto waits on.
void resolve(const std::function<bool(const Entry&, const Auto*)>& involves, Compare how) {
    if (g_resolving) return;
    struct Guard {
        Guard() { g_resolving = true; }
        ~Guard() { g_resolving = false; }
    } guard;
    const bool at_freeze = how == Compare::AtFreeze;
    State& s = state();
    enabled_once(s);
    for (;;) {
        Entry waiting{};
        Auto* holder = nullptr;
        bool found = false;
        {
            std::scoped_lock lock(s.mutex);
            for (const Entry& candidate : s.pending) {
                const Entry* held = find(s, candidate.name);
                if (held == nullptr) continue;
                if (!involves(candidate, held->routine)) continue;
                if (at_freeze &&
                    (candidate.reported ||
                     !(robot_frozen(*candidate.routine) && robot_frozen(*held->routine)))) {
                    continue;
                }
                waiting = candidate;
                holder = held->routine;
                found = true;
                break;
            }
            if (!found) {
                // a waiting auto whose holder is gone takes the name.
                std::vector<Entry> orphans;
                std::erase_if(s.pending, [&](const Entry& candidate) {
                    if (find(s, candidate.name) != nullptr) return false;
                    orphans.push_back(candidate);
                    return true;
                });
                for (const Entry& orphan : orphans) {
                    add(s, orphan.name, *orphan.routine, orphan.kept);
                }
                if (orphans.empty()) return;
                continue;
            }
        }
        // fingerprints freeze, and a freeze may call back here.
        const std::optional<std::string> held_content = content(*holder);
        const std::optional<std::string> waiting_content = content(*waiting.routine);
        const bool same = held_content && waiting_content && *held_content == *waiting_content;
        const bool refuse = !same && how == Compare::ByCall && !enabled_once(s);
        {
            std::scoped_lock lock(s.mutex);
            const auto at = std::find_if(s.pending.begin(), s.pending.end(), [&](const Entry& e) {
                return e.name == waiting.name && e.routine == waiting.routine;
            });
            if (at == s.pending.end()) continue;
            if (!same && at_freeze) {
                at->reported = true;
            } else {
                s.pending.erase(at);
                if (refuse) throw std::logic_error(AutoRegistry::duplicate_name(waiting.name));
                if (same && waiting.kept) {
                    if (Entry* held = find(s, waiting.name)) held->kept = true;
                }
            }
        }
        if (!same) report_clash(s, waiting.name);
    }
}

/// compare every waiting auto with the one holding its name, for a call robot
/// code makes.
void resolve_all() {
    resolve([](const Entry&, const Auto*) { return true; }, Compare::ByCall);
}

}  // namespace

const char* const AutoRegistry::kUnnamed =
    "[Tempo] this auto has no name; start the Composer with Composer.named(...) or register it with a"
    " name";
const char* const AutoRegistry::kBlankName = "[Tempo] an auto name must not be blank";
const char* const AutoRegistry::kDefaultNotRegistered =
    "[Tempo] a chooser's default must be a registered auto";
const char* const AutoRegistry::kAutoRegisterAfterChooser =
    "[Tempo] auto registration was turned off after a chooser was built; turn it off before"
    " building one";

std::string AutoRegistry::duplicate_name(const std::string& name) {
    return "[Tempo] two different autos are named \"" + name +
           "\"; build it once or rename one";
}

std::string AutoRegistry::duplicate_name_kept(const std::string& name) {
    return "[Tempo] two different autos are named \"" + name +
           "\"; the first one keeps the name. Build the auto once or rename one";
}

std::string AutoRegistry::pre_plan_failed(const std::string& name, const std::string& reason) {
    return "[Tempo] could not pre-plan the auto \"" + name + "\": " + reason;
}

std::string AutoRegistry::renamed_after_chooser(const std::string& name) {
    return "[Tempo] the auto \"" + name +
           "\" is already on a chooser; give it its final name before building one";
}

bool AutoRegistry::accepts(const TempoAutos::Filter& filter, const std::string& name,
                           const Auto* routine) {
    if (filter.setlists_ || filter.composers_) {
        const bool setlist = dynamic_cast<const Setlist*>(routine) != nullptr;
        const bool composer = dynamic_cast<const Composer*>(routine) != nullptr;
        if (!((filter.setlists_ && setlist) || (filter.composers_ && composer))) return false;
    }
    return !filter.named_ || std::regex_match(name, *filter.named_);
}

void AutoRegistry::require_name(const std::string& name) {
    if (blank(name)) throw std::invalid_argument(kBlankName);
}

void AutoRegistry::declared(const std::string& name, Auto& routine) {
    require_name(name);
    State& s = state();
    std::scoped_lock lock(s.mutex);
    if (!s.auto_register || has_kept_name(s, &routine)) {
        remember_name(s, &routine, name);
        return;
    }
    add(s, name, routine, false);
    remember_name(s, &routine, name);
}

void AutoRegistry::frozen(const Auto& routine) {
    if (g_resolving) return;
    // a step ahead of a pick compares nothing, since robot code never asked for its freeze.
    if (!freeze_ahead::in_step()) {
        resolve([&routine](const Entry& waiting, const Auto* holder) {
            return waiting.routine == &routine || holder == &routine;
        }, Compare::AtFreeze);
    }
    Auto* registered = nullptr;
    {
        State& s = state();
        std::scoped_lock lock(s.mutex);
        for (const Entry& entry : s.entries) {
            if (entry.routine == &routine) registered = entry.routine;
        }
    }
    if (registered != nullptr) prebuild(*registered);
}

void AutoRegistry::prebuild_all() {
    // a step froze under the config and pack just replaced; robot code's
    // freeze reads the ones it is configured with.
    freeze_ahead::undo_all();
    std::vector<Auto*> routines;
    {
        State& s = state();
        std::scoped_lock lock(s.mutex);
        for (const Entry& entry : s.entries) routines.push_back(entry.routine);
    }
    for (Auto* routine : routines) prebuild(*routine);
}

void AutoRegistry::moved(const Auto* from, Auto* to) noexcept {
    if (from == to) return;
    State& s = state();
    std::scoped_lock lock(s.mutex);
    for (auto& [owner, name] : s.own_names) {
        if (owner == from) owner = to;
    }
    if (s.pinned == from) s.pinned = to;
    if (s.failed == from) s.failed = to;
    if (s.warmed_pick == from) s.warmed_pick = to;
    if (s.ahead) std::replace(s.ahead->begin(), s.ahead->end(), const_cast<Auto*>(from), to);
    for (Entry& waiting : s.pending) {
        if (waiting.routine == from) waiting.routine = to;
    }
    for (std::size_t i = 0; i < s.entries.size(); ++i) {
        if (s.entries[i].routine != from) continue;
        s.entries[i].routine = to;
        for (Chooser& chooser : s.choosers) {
            // a populated chooser's option finds its auto by name.
            if (chooser.populated) continue;
            if (chooser.port.alive && !chooser.port.alive()) continue;
            if (!lists(chooser, s.entries[i].name)) continue;
            try {
                // a chooser that moves a re-added option to the end gets every
                // later option again, so its order stays the registry's.
                bool from_here = false;
                for (const std::string& option : chooser.options) {
                    from_here = from_here || option == s.entries[i].name;
                    if (!from_here) continue;
                    if (const Entry* listed = find(s, option)) {
                        chooser.port.add_option(option, listed->routine);
                    }
                }
            } catch (...) {
                // the option keeps the old address; nothing else can be done
                // from a move.
            }
        }
    }
}

void AutoRegistry::born(const Auto* routine) noexcept {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    try {
        s.live.insert(routine);
    } catch (...) {
        // a pick at an address never recorded is ignored, which is safe.
    }
}

void AutoRegistry::gone(const Auto* routine) noexcept {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    s.live.erase(routine);
    std::erase_if(s.entries, [routine](const Entry& entry) { return entry.routine == routine; });
    std::erase_if(s.pending, [routine](const Entry& entry) { return entry.routine == routine; });
    std::erase_if(s.own_names, [routine](const auto& entry) { return entry.first == routine; });
    if (s.pinned == routine) s.pinned = nullptr;
    if (s.failed == routine) s.failed = nullptr;
    if (s.warmed_pick == routine) s.warmed_pick = nullptr;
    if (s.ahead) std::erase(*s.ahead, routine);
}

void AutoRegistry::register_auto(const std::string* given, Auto& routine) {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    std::string name;
    if (given == nullptr) {
        const std::string* known = own_name(s, &routine);
        if (known == nullptr) throw std::invalid_argument(kUnnamed);
        name = *known;
    } else {
        name = *given;
    }
    require_name(name);
    if (Entry* existing = find(s, name); existing && existing->routine == &routine) {
        existing->kept = true;
        return;
    }
    const bool moves = std::any_of(s.entries.begin(), s.entries.end(), [&](const Entry& e) {
        return e.routine == &routine && !e.kept;
    });
    if (moves) require_unlisted(s, &routine);
    std::erase_if(s.entries, [&routine](const Entry& entry) {
        return entry.routine == &routine && !entry.kept;
    });
    add(s, name, routine, true);
}

void AutoRegistry::auto_register(bool enabled) {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    if (!enabled) {
        prune_choosers(s);
        for (const Entry& entry : s.entries) {
            if (entry.kept) continue;
            for (const Chooser& chooser : s.choosers) {
                if (lists(chooser, entry.name)) {
                    throw std::logic_error(kAutoRegisterAfterChooser);
                }
            }
        }
        std::erase_if(s.entries, [](const Entry& entry) { return !entry.kept; });
        std::erase_if(s.pending, [](const Entry& entry) { return !entry.kept; });
    }
    s.auto_register = enabled;
}

std::vector<std::string> AutoRegistry::names() {
    resolve_all();
    State& s = state();
    std::scoped_lock lock(s.mutex);
    std::vector<std::string> result;
    for (const Entry& entry : s.entries) result.push_back(entry.name);
    return result;
}

Auto* AutoRegistry::get(std::string_view name) {
    resolve_all();
    State& s = state();
    std::scoped_lock lock(s.mutex);
    const Entry* entry = find(s, name);
    return entry ? entry->routine : nullptr;
}

std::vector<Auto*> AutoRegistry::all() {
    resolve_all();
    State& s = state();
    std::scoped_lock lock(s.mutex);
    std::vector<Auto*> result;
    for (const Entry& entry : s.entries) result.push_back(entry.routine);
    return result;
}

std::string AutoRegistry::name_of(const Auto* routine) {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    for (const Entry& entry : s.entries) {
        if (entry.routine == routine) return entry.name;
    }
    return {};
}

void AutoRegistry::chooser(const void* identity, ChooserPort port, Auto* default_auto,
                           const TempoAutos::Filter& filter) {
    if (!port.add_option || !port.set_default || !port.selected) {
        throw std::invalid_argument("[Tempo] a chooser port needs add, default and selection");
    }
    resolve_all();
    {
        State& s = state();
        std::scoped_lock lock(s.mutex);
        Chooser made{identity, std::move(port), filter, {}};
        if (default_auto != nullptr) {
            const std::string name = name_of(default_auto);
            if (name.empty()) throw std::invalid_argument(kDefaultNotRegistered);
            made.options.push_back(name);
            made.port.set_default(name, default_auto);
        }
        for (const Entry& entry : s.entries) offer(made, entry.name, entry.routine);
        prune_choosers(s);
        s.source = std::make_shared<const std::function<Auto*()>>(made.port.selected);
        s.explicit_source = false;
        s.choosers.push_back(std::move(made));
    }
    watch_scheduler_loop();
}

void AutoRegistry::populate(const void* identity, ChooserPort port) {
    if (!port.add_option || !port.selected) {
        throw std::invalid_argument("[Tempo] a chooser port needs add and selection");
    }
    {
        State& s = state();
        std::scoped_lock lock(s.mutex);
        prune_choosers(s);
        const auto known = std::find_if(s.choosers.begin(), s.choosers.end(),
                                        [identity](const Chooser& chooser) {
                                            return chooser.populated &&
                                                   chooser.identity == identity;
                                        });
        if (known != s.choosers.end()) return;
        Chooser made{identity, std::move(port), all_filter(), {}, true};
        for (const Entry& entry : s.entries) offer(made, entry.name, entry.routine);
        s.source = std::make_shared<const std::function<Auto*()>>(made.port.selected);
        s.explicit_source = false;
        s.choosers.push_back(std::move(made));
    }
    watch_scheduler_loop();
}

Auto* AutoRegistry::holder(std::string_view name) {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    const Entry* entry = find(s, name);
    return entry ? entry->routine : nullptr;
}

bool AutoRegistry::has_command(const Auto* routine) {
    return dynamic_cast<const Setlist*>(routine) != nullptr ||
           dynamic_cast<const Composer*>(routine) != nullptr ||
           dynamic_cast<const TempoCalibration::Routine*>(routine) != nullptr;
}

CommandTarget AutoRegistry::command_target(std::string_view name) {
    Auto* routine = holder(name);
    if (auto* setlist = dynamic_cast<Setlist*>(routine)) {
        return {SetlistAccess::direct_auto(*setlist), nullptr};
    }
    if (auto* route = dynamic_cast<Composer*>(routine)) {
        return {ComposerAccess::direct_auto(*route), nullptr};
    }
    if (auto* calibration = dynamic_cast<TempoCalibration::Routine*>(routine)) {
        return {nullptr, CalibrationAccess::step(*calibration)};
    }
    throw std::logic_error("[Tempo] it is no longer registered");
}

void AutoRegistry::picked(const void* identity) {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    prune_choosers(s);
    for (const Chooser& chooser : s.choosers) {
        if (chooser.identity == identity && !chooser.populated) {
            s.source = std::make_shared<const std::function<Auto*()>>(chooser.port.selected);
            s.explicit_source = false;
            return;
        }
    }
}

void AutoRegistry::pre_plan(std::function<Auto*()> pick) {
    if (!pick) throw std::invalid_argument("[Tempo] a pre-plan pick is required here; got none");
    resolve_all();
    {
        State& s = state();
        std::scoped_lock lock(s.mutex);
        s.source = std::make_shared<const std::function<Auto*()>>(std::move(pick));
        s.explicit_source = true;
    }
    watch_scheduler_loop();
}

Auto* AutoRegistry::selected() {
    Source current;
    {
        State& s = state();
        std::scoped_lock lock(s.mutex);
        current = s.source;
    }
    return current ? (*current)() : nullptr;
}

void AutoRegistry::tick(bool from_update) {
    freeze_ahead::drain();
    State& s = state();
    Source current;
    Check disabled;
    bool explicit_source = false;
    {
        std::scoped_lock lock(s.mutex);
        current = s.source;
        explicit_source = s.explicit_source;
        disabled = s.test_disabled ? s.test_disabled : s.installed_disabled;
    }
    enabled_once(s);
    bool stands_in = false;
    {
        std::scoped_lock lock(s.mutex);
        if (from_update) {
            ++s.update_ticks;
        } else {
            stands_in = s.scheduler_ticked && s.update_ticks == s.update_ticks_seen;
            s.scheduler_ticked = true;
            s.update_ticks_seen = s.update_ticks;
        }
    }
    if (!current) return;
    if (!disabled || !(*disabled)() || !(explicit_source || warms_while_disabled())) {
        unpin();
        return;
    }
    bool beside_update = false;
    bool waiting = false;
    {
        std::scoped_lock lock(s.mutex);
        waiting = !s.pending.empty();
    }
    // a loop never throws a name clash: it prints it and the first auto keeps
    // the name.
    if (waiting) resolve([](const Entry&, const Auto*) { return true; }, Compare::OnLoop);
    Auto* pick = (*current)();
    bool retry = false;
    {
        std::scoped_lock lock(s.mutex);
        if (!s.ahead) {
            s.ahead.emplace();
            for (const Entry& entry : s.entries) s.ahead->push_back(entry.routine);
        }
        // a Setlist or Composer destroyed while a chooser still lists it is
        // never read; an auto robot code wrote itself is known by registering.
        if (pick != nullptr && !s.live.contains(pick) && !registered(s, pick)) pick = nullptr;
        if (pick != s.pinned) {
            if (s.pinned != nullptr) WarmSelection::unpin_all();
            s.pinned = pick;
            s.failed = nullptr;
            // a pick warmed again only counts on loops it stayed picked.
            s.warmed_pick = nullptr;
        }
        if (pick == nullptr) return;
        // the start root is warmed on the loop that runs it, once per loop: the
        // scheduler's for a robot whose starts schedule, Tempo::update()'s
        // otherwise, or the scheduler's in its place on a robot that never
        // calls Tempo::update().
        if (starts_scheduled() == from_update) {
            if (from_update) return;
            beside_update = !stands_in;
        }
        if (!beside_update && pick == s.failed) {
            if (now_s(s) - s.failed_at < kRetryS) return;
            retry = true;
        }
    }
    if (stands_in && !starts_scheduled()) {
        // schedule() runs a command of its own for a drivetrain bound without
        // its subsystem, which takes over what the other root warmed. On a
        // robot that never calls Tempo::update() an auto can only be scheduled,
        // so that command is made here. Beside Tempo::update() it is left to a
        // schedule: making it composes the auto's commands into WPILib groups,
        // which a robot that starts its autos never asked for.
        try {
            prepare_scheduled(*pick);
        } catch (const std::exception&) {
            // the schedule makes the command and reports why it cannot
        }
    }
    if (beside_update) return;
    bool again = false;
    try {
        warm(*pick);
        std::scoped_lock lock(s.mutex);
        if (s.failed == pick) s.failed = nullptr;
        // a pick this loop warmed again, not for the first time: the loop may
        // have room to freeze another auto ahead of its pick.
        again = pick == s.warmed_pick;
        s.warmed_pick = pick;
    } catch (const std::exception& failure) {
        {
            std::scoped_lock lock(s.mutex);
            s.failed = pick;
            s.failed_at = now_s(s);
        }
        if (!retry) {
            const std::string name = name_of(pick);
            ::tempo::detail::console_err(pre_plan_failed(name.empty() ? "?" : name, failure.what()));
        }
        return;
    }
    // a config that does not build autos ahead takes no steps ahead either.
    if (!again || !warms_while_disabled()) return;
    const freeze_ahead::Stepping step;
    freeze_one_ahead(*pick);
}

void AutoRegistry::auto_started() { state().enabled_once.store(true); }

void AutoRegistry::install_disabled_source(std::function<bool()> disabled) {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    s.installed_disabled =
        disabled ? std::make_shared<const std::function<bool()>>(std::move(disabled)) : nullptr;
}

std::vector<std::string> AutoRegistry::pending_for_testing() {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    std::vector<std::string> names;
    for (const Entry& waiting : s.pending) names.push_back(waiting.name);
    return names;
}

std::vector<std::string> AutoRegistry::options_for_testing(const void* identity) {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    for (const Chooser& chooser : s.choosers) {
        if (chooser.identity == identity) return chooser.options;
    }
    return {};
}

Auto* AutoRegistry::pinned_for_testing() {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    return s.pinned;
}

void AutoRegistry::set_disabled_for_testing(std::function<bool()> disabled) {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    s.test_disabled =
        disabled ? std::make_shared<const std::function<bool()>>(std::move(disabled)) : nullptr;
}

void AutoRegistry::set_helpers_idle_for_testing(std::function<bool()> idle) {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    s.test_helpers_idle =
        idle ? std::make_shared<const std::function<bool()>>(std::move(idle)) : nullptr;
}

void AutoRegistry::set_clock_for_testing(std::function<double()> clock) {
    State& s = state();
    std::scoped_lock lock(s.mutex);
    s.test_clock =
        clock ? std::make_shared<const std::function<double()>>(std::move(clock)) : nullptr;
}

void AutoRegistry::reset_for_testing() {
    {
        State& s = state();
        std::scoped_lock lock(s.mutex);
        s.entries.clear();
        s.pending.clear();
        s.reported_names.clear();
        s.enabled_once.store(false);
        s.own_names.clear();
        s.choosers.clear();
        s.auto_register = true;
        s.source = nullptr;
        s.explicit_source = false;
        s.pinned = nullptr;
        s.update_ticks = 0;
        s.update_ticks_seen = 0;
        s.scheduler_ticked = false;
        s.failed = nullptr;
        s.failed_at = 0.0;
        s.warmed_pick = nullptr;
        s.ahead.reset();
        s.test_disabled = nullptr;
        s.test_clock = nullptr;
        s.test_helpers_idle = nullptr;
    }
    freeze_ahead::reset_for_testing();
    WarmSelection::unpin_all();
}

}  // namespace tempo::detail
