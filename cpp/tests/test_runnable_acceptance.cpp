// every method tests/fixtures/api/runnableAcceptance.json lists takes each form
// it lists: a command, a callable done once, a callable answering bool that is
// waited on, and a start and end pair. The table below makes each call; its
// set of calls is checked against the fixture's, so a method added to one and
// not the other fails here. The Java and Python suites read the same fixture.

#include <gtest/gtest.h>

#include <fstream>
#include <functional>
#include <map>
#include <regex>
#include <set>
#include <string>
#include <tuple>
#include <type_traits>

#include <nlohmann/json.hpp>

#include "setlist_harness.h"
#include "internal/ComposerAccess.h"
#include "internal/NativeHooks.h"

/// a command of a binding, as the WPILib adapter's `CommandPtr` is one.
struct ProbeCommand {};

namespace tempo::detail {
template <>
struct SetlistStepAdapter<ProbeCommand> {
    static OpaqueRunnable convert(ProbeCommand) {
        static setlist_test::FakeCommand command{"probe step"};
        return SetlistAccess::make_opaque(std::make_shared<int>(0), command.handle(),
                                          std::vector<const void*>{}, false);
    }
};
}  // namespace tempo::detail

// a captureless lambda is a hook callable on every compiler, though MSVC can
// convert one to `CommandHandle` (`void*`) through its function pointer.
static_assert(tempo::detail::NativeHookCallable<decltype([] {})>);
static_assert(tempo::detail::NativeWaitCallable<decltype([] { return true; })>);
static_assert(tempo::detail::NativeHookCallable<void (*)()>);
static_assert(!tempo::detail::NativeHookCallable<tempo::CommandHandle>);
static_assert(!tempo::detail::NativeHookCallable<std::nullptr_t>);

namespace {

using Key = std::tuple<std::string, std::string, std::string>;
using setlist_test::FakeCommand;

class RunnableAcceptanceTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

nlohmann::json fixture() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/runnableAcceptance.json");
    EXPECT_TRUE(file.good()) << "tests/fixtures/api/runnableAcceptance.json is missing";
    return nlohmann::json::parse(file);
}

tempo::Composer leg() { return tempo::Composer::start_at(1.0, 1.0, 0.0).to(3.0, 1.0); }

/// a Setlist whose last step is a drive, which the run's commands follow.
tempo::Setlist driving(tempo::Composer& path) {
    tempo::Setlist setlist = tempo::Setlist::named("probe");
    setlist.drive(path);
    return setlist;
}

FakeCommand g_command{"probe"};
/// a Setlist with no drive, which a hook runs in place.
tempo::Setlist piece() { return tempo::Setlist().then([] {}); }
tempo::CommandHandle command() { return g_command.handle(); }
void once() {}
bool wait() { return true; }

std::map<Key, std::function<void()>> calls() {
    std::map<Key, std::function<void()>> table;
    auto add = [&table](std::string owner, std::string method, std::string form,
                        std::function<void()> call) {
        table.emplace(Key{std::move(owner), std::move(method), std::move(form)}, std::move(call));
    };
    const tempo::Condition half = tempo::Condition::progress(0.5);
    auto start = [] {};
    auto end = [] {};

    add("Composer", "run_before", "command", [] { leg().run_before(command()); });
    add("Composer", "run_before", "runnable", [] { leg().run_before(once); });
    add("Composer", "run_before", "booleanSupplier", [] { leg().run_before(wait); });
    add("Composer", "run@window", "command", [] { leg().run(0, 1, command()); });
    add("Composer", "run@window", "runnable", [] { leg().run(0, 1, [] {}); });
    add("Composer", "run@window", "window", [=] { leg().run(0, 1, start, end); });
    add("Composer", "run@fraction", "command", [] { leg().run(0.5, command()); });
    add("Composer", "run@fraction", "runnable", [] { leg().run(0.5, [] {}); });
    add("Composer", "run_after", "command", [] { leg().run_after(command()); });
    add("Composer", "run_after", "runnable", [] { leg().run_after([] {}); });
    add("Composer", "run_after", "booleanSupplier", [] { leg().run_after([] { return true; }); });
    add("Composer", "run", "command", [=] { leg().run(half, command()); });
    add("Composer", "run", "runnable", [=] { leg().run(half, [] {}); });
    add("Composer", "run_on_failure", "command", [] { leg().run_on_failure(command()); });
    add("Composer", "run_on_failure", "runnable", [] { leg().run_on_failure([] {}); });
    add("Composer", "arrive_with", "command", [] { leg().arrive_with(command()); });
    const tempo::Condition state = tempo::Condition::match_time(1.0);
    add("Composer", "finally_do", "runnable", [] { leg().finally_do([] {}); });
    add("Composer", "run_while", "command", [=] { leg().run_while(state, command()); });
    add("Composer", "run_while", "runnable", [=] { leg().run_while(state, [] {}); });
    add("Composer", "run_while", "window", [=] { leg().run_while(state, start, end); });
    add("Composer", "run_while", "setlist", [=] { leg().run_while(state, piece()); });
    add("Composer", "run_before", "setlist", [] { leg().run_before(piece()); });
    add("Composer", "run@window", "setlist", [] { leg().run(0, 1, piece()); });
    add("Composer", "run@fraction", "setlist", [] { leg().run(0.5, piece()); });
    add("Composer", "run_after", "setlist", [] { leg().run_after(piece()); });
    add("Composer", "run", "setlist", [=] { leg().run(half, piece()); });

    auto setlist = [](const std::function<void(tempo::Setlist&)>& verb) {
        auto path = leg();
        auto list = driving(path);
        verb(list);
    };
    add("Setlist", "run_before", "command", [=] { setlist([](auto& s) { s.run_before(command()); }); });
    add("Setlist", "run_before", "runnable", [=] { setlist([](auto& s) { s.run_before([] {}); }); });
    add("Setlist", "run_before", "booleanSupplier",
        [=] { setlist([](auto& s) { s.run_before([] { return true; }); }); });
    add("Setlist", "run@window", "command", [=] { setlist([](auto& s) { s.run(0, 1, command()); }); });
    add("Setlist", "run@window", "runnable", [=] { setlist([](auto& s) { s.run(0, 1, [] {}); }); });
    add("Setlist", "run@window", "window",
        [=] { setlist([](auto& s) { s.run(0, 1, [] {}, [] {}); }); });
    add("Setlist", "run@fraction", "command", [=] { setlist([](auto& s) { s.run(0.5, command()); }); });
    add("Setlist", "run@fraction", "runnable", [=] { setlist([](auto& s) { s.run(0.5, [] {}); }); });
    add("Setlist", "run_after", "command", [=] { setlist([](auto& s) { s.run_after(command()); }); });
    add("Setlist", "run_after", "runnable", [=] { setlist([](auto& s) { s.run_after([] {}); }); });
    add("Setlist", "run_after", "booleanSupplier",
        [=] { setlist([](auto& s) { s.run_after([] { return true; }); }); });
    add("Setlist", "run", "command",
        [=] { setlist([=](auto& s) { s.run(tempo::Condition::match_time(1.0), command()); }); });
    add("Setlist", "run", "runnable",
        [=] { setlist([=](auto& s) { s.run(tempo::Condition::match_time(1.0), [] {}); }); });
    add("Setlist", "run_on_failure", "command",
        [=] { setlist([](auto& s) { s.run_on_failure(command()); }); });
    add("Setlist", "run_on_failure", "runnable",
        [=] { setlist([](auto& s) { s.run_on_failure([] {}); }); });

    add("Setlist", "run_while", "command",
        [=] { setlist([=](auto& s) { s.run_while(state, command()); }); });
    add("Setlist", "run_while", "runnable", [=] { setlist([=](auto& s) { s.run_while(state, [] {}); }); });
    add("Setlist", "run_while", "window",
        [=] { setlist([=](auto& s) { s.run_while(state, [] {}, [] {}); }); });
    add("Setlist", "run_while", "setlist", [=] { setlist([=](auto& s) { s.run_while(state, piece()); }); });
    add("Setlist", "run_before", "setlist", [=] { setlist([](auto& s) { s.run_before(piece()); }); });
    add("Setlist", "run@window", "setlist", [=] { setlist([](auto& s) { s.run(0, 1, piece()); }); });
    add("Setlist", "run@fraction", "setlist", [=] { setlist([](auto& s) { s.run(0.5, piece()); }); });
    add("Setlist", "run_after", "setlist", [=] { setlist([](auto& s) { s.run_after(piece()); }); });
    add("Setlist", "run", "setlist",
        [=] { setlist([=](auto& s) { s.run(tempo::Condition::match_time(1.0), piece()); }); });
    add("Setlist", "then", "setlist", [] { tempo::Setlist::named("s").then(piece()); });
    add("Setlist", "finally_do", "runnable", [] { tempo::Setlist::named("s").finally_do([] {}); });

    auto opaque = [] { return ProbeCommand{}; };
    add("Setlist", "then", "command", [=] { tempo::Setlist::named("s").then(opaque()); });
    add("Setlist", "then", "runnable", [] { tempo::Setlist::named("s").then([] {}); });
    add("Setlist", "sequence", "command", [=] { auto p = leg(); tempo::Setlist::named("s").sequence(p, opaque()); });
    add("Setlist", "sequence", "runnable", [] { auto p = leg(); tempo::Setlist::named("s").sequence(p, [] {}); });
    add("Setlist", "parallel", "command", [=] { auto p = leg(); tempo::Setlist::named("s").parallel(p, opaque()); });
    add("Setlist", "parallel", "runnable", [] { auto p = leg(); tempo::Setlist::named("s").parallel(p, [] {}); });
    add("Setlist", "race", "command", [=] { auto p = leg(); tempo::Setlist::named("s").race(p, opaque()); });
    add("Setlist", "race", "runnable", [] { auto p = leg(); tempo::Setlist::named("s").race(p, [] {}); });
    add("Setlist", "deadline", "command", [=] { auto p = leg(); tempo::Setlist::named("s").deadline(opaque(), p); });
    add("Setlist", "deadline", "runnable", [] { auto p = leg(); tempo::Setlist::named("s").deadline([] {}, p); });
    add("Setlist", "when", "command", [=] { tempo::Setlist::named("s").when([] { return true; }, opaque()); });
    add("Setlist", "when", "runnable", [] { tempo::Setlist::named("s").when([] { return true; }, [] {}); });
    add("Setlist", "otherwise", "command",
        [=] { auto p = leg(); tempo::Setlist::named("s").when([] { return true; }, p).otherwise(opaque()); });
    add("Setlist", "otherwise", "runnable",
        [] { auto p = leg(); tempo::Setlist::named("s").when([] { return true; }, p).otherwise([] {}); });

    auto step = [](const std::function<void(tempo::DriveStep&)>& verb) {
        auto path = leg();
        auto drive = tempo::Step::drive(path);
        verb(drive);
    };
    add("DriveStep", "run_before", "command", [=] { step([](auto& s) { s.run_before(command()); }); });
    add("DriveStep", "run_before", "runnable", [=] { step([](auto& s) { s.run_before([] {}); }); });
    add("DriveStep", "run_before", "booleanSupplier",
        [=] { step([](auto& s) { s.run_before([] { return true; }); }); });
    add("DriveStep", "run@window", "command", [=] { step([](auto& s) { s.run(0, 1, command()); }); });
    add("DriveStep", "run@window", "runnable", [=] { step([](auto& s) { s.run(0, 1, [] {}); }); });
    add("DriveStep", "run@window", "window",
        [=] { step([](auto& s) { s.run(0, 1, [] {}, [] {}); }); });
    add("DriveStep", "run@fraction", "command", [=] { step([](auto& s) { s.run(0.5, command()); }); });
    add("DriveStep", "run@fraction", "runnable", [=] { step([](auto& s) { s.run(0.5, [] {}); }); });
    add("DriveStep", "run_after", "command", [=] { step([](auto& s) { s.run_after(command()); }); });
    add("DriveStep", "run_after", "runnable", [=] { step([](auto& s) { s.run_after([] {}); }); });
    add("DriveStep", "run_after", "booleanSupplier",
        [=] { step([](auto& s) { s.run_after([] { return true; }); }); });
    add("DriveStep", "run", "command",
        [=] { step([=](auto& s) { s.at(1).run(tempo::Condition::progress(0.5), command()); }); });
    add("DriveStep", "run", "runnable",
        [=] { step([=](auto& s) { s.at(1).run(tempo::Condition::progress(0.5), [] {}); }); });
    add("DriveStep", "run_on_failure", "command",
        [=] { step([](auto& s) { s.run_on_failure(command()); }); });
    add("DriveStep", "run_on_failure", "runnable",
        [=] { step([](auto& s) { s.run_on_failure([] {}); }); });
    add("DriveStep", "run_while", "command", [=] { step([=](auto& s) { s.run_while(state, command()); }); });
    add("DriveStep", "run_while", "runnable", [=] { step([=](auto& s) { s.run_while(state, [] {}); }); });
    add("DriveStep", "run_while", "window",
        [=] { step([=](auto& s) { s.run_while(state, [] {}, [] {}); }); });
    add("DriveStep", "run_while", "setlist", [=] { step([=](auto& s) { s.run_while(state, piece()); }); });
    add("DriveStep", "run_before", "setlist", [=] { step([](auto& s) { s.run_before(piece()); }); });
    add("DriveStep", "run@window", "setlist", [=] { step([](auto& s) { s.run(0, 1, piece()); }); });
    add("DriveStep", "run@fraction", "setlist", [=] { step([](auto& s) { s.run(0.5, piece()); }); });
    add("DriveStep", "run_after", "setlist", [=] { step([](auto& s) { s.run_after(piece()); }); });
    add("DriveStep", "run", "setlist",
        [=] { step([=](auto& s) { s.at(1).run(tempo::Condition::progress(0.5), piece()); }); });
    return table;
}

TEST_F(RunnableAcceptanceTest, EveryListedMethodTakesEveryListedForm) {
    const nlohmann::json json = fixture();
    // the forms C++ has no spelling of: Java's command factories, and the
    // declared factory, since a C++ callable that returns a command does not
    // compile (tests/compile_fail/hook_returns_command.cpp).
    std::set<std::string> skipped;
    for (const char* list : {"javaOnlyForms", "cppSkipsForms"}) {
        if (!json.contains(list)) continue;
        for (const auto& form : json.at(list)) skipped.insert(form.get<std::string>());
    }
    std::set<Key> expected;
    for (const auto& method : json.at("methods")) {
        for (const auto& form : method.at("accepts")) {
            if (skipped.count(form.get<std::string>()) != 0) continue;
            // a run entry is told apart by what it takes before its hook.
            std::string name = method.at("cpp").get<std::string>();
            if (method.contains("lead")) name += "@" + method.at("lead").get<std::string>();
            expected.insert({method.at("owner").get<std::string>(), name,
                             form.get<std::string>()});
        }
    }
    const auto table = calls();
    std::set<Key> covered;
    for (const auto& [key, call] : table) covered.insert(key);
    EXPECT_EQ(covered, expected);
    for (const auto& [key, call] : table) {
        EXPECT_NO_THROW(call()) << std::get<0>(key) << "." << std::get<1>(key) << " with a "
                                << std::get<2>(key);
    }
}

TEST_F(RunnableAcceptanceTest, ABoolAnswerIsAWaitAndAnyOtherCallableIsDoneOnce) {
    const nlohmann::json names = fixture().at("hookNames");
    auto path = leg();
    path.run_before([] {})
        .run(0, 1, [] {}, [] {})
        .run_after([] { return false; })
        .run(tempo::Condition::progress(0.5), [] { return true; });
    const auto definition = tempo::detail::ComposerAccess::freeze(path);
    const tempo::detail::CommandOps ops = tempo::detail::effective_command_ops();
    std::map<std::string, std::vector<std::string>> kinds;
    for (const auto& hook : tempo::detail::ComposerAccess::hooks(definition)) {
        ASSERT_TRUE(tempo::detail::is_native_hook(hook.command));
        EXPECT_TRUE(ops.requirements(hook.command).empty()) << "a native hook requires nothing";
        kinds[hook.kind].push_back(ops.name(hook.command));
    }
    EXPECT_EQ(kinds["run_before"], (std::vector<std::string>{names.at("runnable").get<std::string>()}));
    EXPECT_EQ(kinds["run_after"], (std::vector<std::string>{names.at("booleanSupplier").get<std::string>()}));
    // the window, then the point: a callable answering bool is a wait only where
    // waiting is offered.
    EXPECT_EQ(kinds["run"],
              (std::vector<std::string>{names.at("window").get<std::string>(), names.at("runnable").get<std::string>()}));
}

TEST_F(RunnableAcceptanceTest, AHandleFromTheFactoriesCarriesABoundEffect) {
    const tempo::CommandHandle deploy = tempo::hooks::once([] {});
    tempo::Tempo::extensions().define("arm", tempo::RobotExtension::none());
    tempo::Tempo::commands().bind("deploy", deploy, tempo::CommandEffect::set("arm"));
    EXPECT_TRUE(tempo::Tempo::commands().effect_for(deploy).has_value());
    EXPECT_FALSE(tempo::Tempo::commands().effect_for(tempo::hooks::once([] {})).has_value());
    EXPECT_THROW(tempo::hooks::once(nullptr), std::invalid_argument);
    EXPECT_THROW(tempo::hooks::until(nullptr), std::invalid_argument);
}

/// every Composer, Setlist and DriveStep method in the C++ surface that takes a
/// command handle, a callable hook or a step is one the fixture lists, so a hook
/// method added to the headers without a row fails here.
TEST_F(RunnableAcceptanceTest, EveryCommandTakingMethodOfTheSurfaceIsListed) {
    std::set<std::pair<std::string, std::string>> listed;
    // held for the loop: a range over a member of the temporary fixture() returns would
    // outlive it.
    const nlohmann::json table = fixture();
    for (const auto& method : table.at("methods")) {
        listed.insert({method.at("owner").get<std::string>(), method.at("cpp").get<std::string>()});
    }
    std::ifstream surface(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/cpp.txt");
    ASSERT_TRUE(surface.good()) << "tests/fixtures/api/cpp.txt is missing";
    const std::regex declaration(
        R"(^(Composer|Setlist)\.h :: (Composer|Setlist|DriveStep)&{0,2} (\w+)\((.*)\).*$)");
    const std::regex takes_command(
        R"(CommandHandle|F&& f|Start&& on_start|Command&& command|Steps&&|Member&& step|Leader&& leader|const Setlist& setlist|std::function<void\(\)> action)");
    std::set<std::pair<std::string, std::string>> found;
    std::string line;
    while (std::getline(surface, line)) {
        std::smatch match;
        if (!std::regex_match(line, match, declaration)) continue;
        if (!std::regex_search(match[4].str(), takes_command)) continue;
        found.insert({match[2].str(), match[3].str()});
    }
    EXPECT_FALSE(found.empty());
    for (const auto& method : found) {
        EXPECT_TRUE(listed.count(method) != 0)
            << method.first << "." << method.second
            << " takes a command but tests/fixtures/api/runnableAcceptance.json does not list it";
    }
}

TEST_F(RunnableAcceptanceTest, ComposerAndSetlistAreAutos) {
    const std::set<std::string> members = {"schedule", "start", "is_finished", "cancel", "warmup"};
    const nlohmann::json table = fixture();
    for (const auto& method : table.at("autoMethods").at("cpp")) {
        EXPECT_TRUE(members.count(method.get<std::string>()) != 0) << method;
    }
    static_assert(std::is_base_of_v<tempo::Auto, tempo::Composer>);
    static_assert(std::is_base_of_v<tempo::Auto, tempo::Setlist>);
    using Schedule = void (tempo::Auto::*)();
    using Finished = bool (tempo::Auto::*)() const;
    [[maybe_unused]] Schedule schedule = &tempo::Auto::schedule;
    [[maybe_unused]] Schedule start = &tempo::Auto::start;
    [[maybe_unused]] Finished finished = &tempo::Auto::is_finished;
    [[maybe_unused]] Schedule cancel = &tempo::Auto::cancel;
    [[maybe_unused]] Schedule warmup = &tempo::Auto::warmup;
}

}  // namespace
