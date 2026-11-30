// the auto registry's scenarios and refusals, read from the table the Java and
// Python bindings replay as well, so all three register, refuse and list the
// same autos. A chooser here is a stand-in over the registry's chooser port,
// which the WPILib adapter fills with the season's SendableChooser; its options
// are read through the registry's options seam, as Java reads them. Mirrors
// Java TempoAutosRegistryTest.

#include <gtest/gtest.h>

#include <exception>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "fake_chooser.h"
#include "internal/AutoRegistry.h"
#include "setlist_harness.h"
#include "test_time.h"
#include "tempo/TempoAutos.h"
#include "tempo/TempoCalibration.h"
#include "geometry.h"

namespace {

using tempo::TempoAutos;
using tempo::detail::AutoRegistry;

nlohmann::json table() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/autoRegistry.json");
    if (!file.good()) throw std::runtime_error("tests/fixtures/api/autoRegistry.json is missing");
    return nlohmann::json::parse(file);
}

/// the class this binding throws for a table error kind, from
/// tests/fixtures/api/setlistMessages.json errorKinds.
const std::type_info& kind(const std::string& error) {
    if (error == "argument") return typeid(std::invalid_argument);
    if (error == "state") return typeid(std::logic_error);
    throw std::invalid_argument("no C++ class for error kind " + error);
}

}  // namespace


namespace {

using auto_registry_test::FakeChooser;

class AutoRegistryTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }

    static std::unique_ptr<tempo::Composer> route(const char* name = nullptr) {
        auto made = name ? tempo::Composer::named(name).start_at(0, 0, 0)
                         : tempo::Composer::start_at(0, 0, 0);
        return std::make_unique<tempo::Composer>(std::move(made).to(Translation2d{1, 0}));
    }

    static std::vector<std::string> strings(const nlohmann::json& array) {
        return array.get<std::vector<std::string>>();
    }

    /// the table's route `id`: from (0, 0) facing 0 to its point.
    static tempo::Composer table_route(const nlohmann::json& routes, const std::string& id,
                                       const nlohmann::json& name = nullptr) {
        const auto& to = routes.at(id);
        auto made = name.is_null() ? tempo::Composer::start_at(0, 0, 0)
                                  : tempo::Composer::named(name.get<std::string>()).start_at(0, 0, 0);
        return std::move(made).to(Translation2d{to.at(0).get<double>(), to.at(1).get<double>()});
    }

    static void replay(const nlohmann::json& messages, const nlohmann::json& routes,
                       const nlohmann::json& steps) {
        std::map<std::string, std::unique_ptr<tempo::Auto>> autos;
        std::map<std::string, std::unique_ptr<FakeChooser>> choosers;
        for (const auto& step : steps) {
            const std::string op = step.at("op");
            std::function<void()> action;
            if (op == "setlist") {
                action = [&] {
                    auto made = std::make_unique<tempo::Setlist>(tempo::Setlist::named(step.at("name").get<std::string>()));
                    if (!step.value("empty", false)) {
                        made->drive(table_route(routes, step.value("route", "a")));
                    }
                    autos[step.at("id")] = std::move(made);
                };
            } else if (op == "composer") {
                action = [&] {
                    auto made = std::make_unique<tempo::Composer>(
                        table_route(routes, step.value("route", "a"), step.value("name", nlohmann::json())));
                    autos[step.at("id")] = std::move(made);
                };
            } else if (op == "register") {
                action = [&] {
                    tempo::Auto& routine = *autos.at(step.at("id"));
                    if (step.contains("as")) {
                        TempoAutos::register_auto(step.at("as").get<std::string>(), routine);
                    } else {
                        TempoAutos::register_auto(routine);
                    }
                };
            } else if (op == "autoRegister") {
                action = [&] { TempoAutos::auto_register(step.at("enabled").get<bool>()); };
            } else if (op == "names") {
                action = [&] {
                    const std::vector<std::string> names = TempoAutos::names();
                    if (step.contains("expect")) EXPECT_EQ(names, strings(step.at("expect")));
                };
            } else if (op == "get") {
                action = [&] {
                    tempo::Auto* found = TempoAutos::get(step.at("name").get<std::string>());
                    if (step.at("expect").is_null()) {
                        EXPECT_EQ(found, nullptr);
                    } else {
                        EXPECT_EQ(found, autos.at(step.at("expect")).get());
                    }
                };
            } else if (op == "chooser") {
                action = [&] {
                    tempo::Auto* default_auto =
                        step.contains("default") ? autos.at(step.at("default")).get() : nullptr;
                    TempoAutos::Filter filter = AutoRegistry::all_filter();
                    if (step.contains("filter")) {
                        const auto& wanted = step.at("filter");
                        std::function<TempoAutos::Filter(TempoAutos::Filter)> only =
                            [&wanted](auto chosen) {
                                if (wanted.contains("setlists")) chosen = chosen.setlists();
                                if (wanted.contains("composers")) chosen = chosen.composers();
                                if (wanted.contains("named")) {
                                    chosen = chosen.named(wanted.at("named").get<std::string>());
                                }
                                return chosen;
                            };
                        filter = only(filter);
                    }
                    auto chooser = std::make_unique<FakeChooser>();
                    auto_registry_test::build(*chooser, default_auto, filter);
                    choosers[step.at("id")] = std::move(chooser);
                };
            } else if (op == "options") {
                action = [&] {
                    EXPECT_EQ(AutoRegistry::options_for_testing(choosers.at(step.at("id")).get()),
                              strings(step.at("expect")));
                };
            } else if (op == "robot") {
                action = [&] {
                    const bool enabled = step.at("enabled");
                    AutoRegistry::set_disabled_for_testing([enabled] { return !enabled; });
                };
            } else {
                FAIL() << "unknown op " << op;
            }
            if (step.contains("error")) {
                const auto& expected = messages.at(step.at("error").get<std::string>());
                const std::string name =
                    step.contains("errorName") ? step.at("errorName").get<std::string>()
                    : step.contains("as")      ? step.at("as").get<std::string>()
                    : step.contains("name")    ? step.at("name").get<std::string>()
                                               : std::string();
                std::string message = expected.at("message");
                const auto at = message.find("{name}");
                if (at != std::string::npos) message.replace(at, 6, name);
                try {
                    action();
                    ADD_FAILURE() << "expected a refusal: " << step.dump();
                } catch (const std::exception& error) {
                    EXPECT_EQ(typeid(error), kind(expected.at("error"))) << step.dump();
                    EXPECT_EQ(std::string(error.what()), message) << step.dump();
                }
            } else {
                SCOPED_TRACE(step.dump());
                action();
            }
        }
    }
};

TEST_F(AutoRegistryTest, MessagesMatchTheSharedTable) {
    const auto messages = table().at("messages");
    const std::map<std::string, std::string> cpp{
        {"duplicateName", AutoRegistry::duplicate_name("{name}")},
        {"duplicateNameKept", AutoRegistry::duplicate_name_kept("{name}")},
        {"unnamed", AutoRegistry::kUnnamed},
        {"blankName", AutoRegistry::kBlankName},
        {"defaultNotRegistered", AutoRegistry::kDefaultNotRegistered},
        {"autoRegisterAfterChooser", AutoRegistry::kAutoRegisterAfterChooser},
        {"prePlanFailed", AutoRegistry::pre_plan_failed("{name}", "{reason}")},
        {"renamedAfterChooser", AutoRegistry::renamed_after_chooser("{name}")},
    };
    ASSERT_EQ(messages.size(), cpp.size());
    for (const auto& [key, text] : cpp) {
        ASSERT_TRUE(messages.contains(key)) << key;
        EXPECT_EQ(messages.at(key).at("message").get<std::string>(), text) << key;
    }
}

TEST_F(AutoRegistryTest, ReplaysEveryScenarioOfTheSharedTable) {
    const auto shared = table();
    for (const auto& scenario : shared.at("scenarios")) {
        SCOPED_TRACE(scenario.at("name").get<std::string>());
        TempoAutos::reset_for_testing();
        replay(shared.at("messages"), shared.at("routes"), scenario.at("steps"));
    }
}

TEST_F(AutoRegistryTest, ANameWaitsForAValidStartAndBuildsIndependentRoutes) {
    const auto builder = tempo::Composer::named("Taxi");
    EXPECT_TRUE(TempoAutos::names().empty());
    EXPECT_THROW(builder.start_at(-100, 0, 0), std::invalid_argument);
    EXPECT_TRUE(TempoAutos::names().empty());
    auto first = builder.start_at(0, 0, 0).to(1, 0);
    auto second = builder.start_at(Pose2d{0, 0, 0}).to(1, 0);
    EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Taxi"});
    EXPECT_EQ(TempoAutos::get("Taxi"), &first);
    auto moved = std::move(first);
    EXPECT_EQ(TempoAutos::get("Taxi"), &moved);
}

TEST_F(AutoRegistryTest, ABlankNameIsRefusedBeforeARouteExists) {
    for (const char* name : {"", " ", "\t", "\n"}) {
        try {
            tempo::Composer::named(name);
            FAIL() << "blank name accepted";
        } catch (const std::invalid_argument& error) {
            EXPECT_EQ(std::string(error.what()), AutoRegistry::kBlankName);
        }
    }
    EXPECT_TRUE(TempoAutos::names().empty());
}

TEST_F(AutoRegistryTest, EveryNamedPointToPointFormKeepsTheLiveStart) {
    using Builder = tempo::Composer::NamedBuilder;
    const Pose2d pose{1, 1, 0.4};
    const Translation2d point{1, 1};
    const auto bias = tempo::Bias::Toward(0.0, 0.5);
    const std::vector<std::function<tempo::Composer(const Builder&)>> forms{
        [&](const auto& b) { return b.to(pose); },
        [&](const auto& b) { return b.to(point); },
        [](const auto& b) { return b.to(1, 1); },
        [](const auto& b) { return b.to(1, 1, 0.4); },
        [&](const auto& b) { return b.to(pose, bias); },
        [&](const auto& b) { return b.to(point, bias); },
        [&](const auto& b) { return b.to(1, 1, bias); },
        [&](const auto& b) { return b.to(1, 1, 0.4, bias); },
        [&](const auto& b) { return b.to([&] { return std::optional<Pose2d>{pose}; }); },
        [&](const auto& b) { return b.to([&] { return std::optional<Translation2d>{point}; }); },
    };
    for (std::size_t i = 0; i < forms.size(); ++i) {
        const std::string name = "Live " + std::to_string(i);
        auto route = forms[i](tempo::Composer::named(name));
        EXPECT_EQ(TempoAutos::get(name), &route);
        route.reset_odometry(true);
        try {
            tempo::detail::ComposerAccess::freeze(route);
            FAIL() << "live start accepted an odometry reset";
        } catch (const std::logic_error& error) {
            EXPECT_NE(std::string(error.what()).find("no start pose"), std::string::npos);
        }
    }
}

TEST_F(AutoRegistryTest, ARegisteredAutoFollowsItsMoves) {
    tempo::Setlist moved = tempo::Setlist::named("Left").wait(tempo_test::Seconds{0.1});
    EXPECT_EQ(TempoAutos::get("Left"), &moved);
    FakeChooser chooser;
    auto_registry_test::build(chooser, nullptr);
    tempo::Setlist again = std::move(moved);
    EXPECT_EQ(TempoAutos::get("Left"), &again);
    EXPECT_EQ(chooser.options.at("Left"), &again) << "the chooser's option follows the move";
    tempo::Composer taxi = tempo::Composer::named("Taxi").start_at(0, 0, 0).to(1.0, 0.0);
    EXPECT_EQ(TempoAutos::get("Taxi"), &taxi);
    EXPECT_EQ(chooser.options.at("Taxi"), &taxi);
}

TEST_F(AutoRegistryTest, AnAutoLeavesTheRegistryAsItIsDestroyed) {
    {
        tempo::Setlist left = tempo::Setlist::named("Left");
        EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Left"});
    }
    EXPECT_TRUE(TempoAutos::names().empty());
    EXPECT_NO_THROW(tempo::Setlist::named("Left")) << "the name is free again";
}

TEST_F(AutoRegistryTest, RegisteringAComposerUnderAnotherNameMovesItsEntry) {
    auto taxi = route("Taxi");
    TempoAutos::register_auto("Taxi Fast", *taxi);
    EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Taxi Fast"});
    TempoAutos::register_auto("Taxi Fast", *taxi);
    EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Taxi Fast"});
}

TEST_F(AutoRegistryTest, AFrozenComposerRefusesMoreLegs) {
    auto taxi = route();
    tempo::detail::ComposerAccess::freeze(*taxi);
    EXPECT_THROW(taxi->to(2, 0), std::logic_error);
    EXPECT_TRUE(TempoAutos::names().empty());
}

TEST_F(AutoRegistryTest, AllListsTheAutosInRegistrationOrder) {
    tempo::Setlist left = tempo::Setlist::named("Left");
    auto taxi = route("Taxi");
    EXPECT_EQ(TempoAutos::all(), (std::vector<tempo::Auto*>{&left, taxi.get()}));
}

TEST_F(AutoRegistryTest, InternalSetlistsNeverRegister) {
    auto taxi = route();
    tempo::detail::SetlistAccess::unregistered("Taxi");
    tempo::detail::ComposerAccess::direct_auto(*taxi);
    EXPECT_TRUE(TempoAutos::names().empty());
}

TEST_F(AutoRegistryTest, AChooserFilterTakesAnInvalidPatternAsARegexError) {
    EXPECT_THROW(AutoRegistry::all_filter().named("("), std::regex_error);
}

/// a Setlist named `name` driving from (0, 0) to (`x`, 0).
std::unique_ptr<tempo::Setlist> setlist_to(const std::string& name, double x) {
    auto made = std::make_unique<tempo::Setlist>(tempo::Setlist::named(name));
    made->drive(tempo::Composer::start_at(0, 0, 0).to(Translation2d{x, 0}));
    return made;
}

/// `call` throws std::logic_error with the duplicate-name refusal for `name`.
void refuses_duplicate(const std::string& name, const std::function<void()>& call) {
    try {
        call();
        ADD_FAILURE() << "expected a refusal of two autos named " << name;
    } catch (const std::logic_error& error) {
        EXPECT_EQ(std::string(error.what()), AutoRegistry::duplicate_name(name));
    }
}

// a second auto under a name waits until the registry is read, and reading it
// any way compares the two: the same content is dropped, different content is
// refused once and leaves the first auto listed.
TEST_F(AutoRegistryTest, ASameNameAutoIsComparedByContentWhenTheRegistryIsRead) {
    auto first = setlist_to("Left", 1.0);
    auto again = setlist_to("Left", 1.0);
    EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Left"});
    EXPECT_EQ(TempoAutos::get("Left"), first.get());

    auto other = setlist_to("Left", 2.0);
    refuses_duplicate("Left", [] { TempoAutos::get("Left"); });
    EXPECT_EQ(TempoAutos::get("Left"), first.get()) << "refused once, then forgotten";

    auto third = setlist_to("Left", 3.0);
    refuses_duplicate("Left", [] { TempoAutos::all(); });
    auto fourth = setlist_to("Left", 4.0);
    auto_registry_test::FakeChooser chooser;
    refuses_duplicate("Left", [&chooser] { auto_registry_test::build(chooser, nullptr); });
    EXPECT_EQ(TempoAutos::all(), std::vector<tempo::Auto*>{first.get()});
}

// a Composer named before its legs are written is compared only once both
// autos have frozen, so naming never freezes a route still being authored.
TEST_F(AutoRegistryTest, AFreezeComparesOnlyWhenBothAutosHaveFrozen) {
    auto first = std::make_unique<tempo::Composer>(tempo::Composer::named("Taxi").start_at(0, 0, 0));
    auto second = std::make_unique<tempo::Composer>(tempo::Composer::named("Taxi").start_at(0, 0, 0));
    first->to(Translation2d{1, 0});
    tempo::detail::ComposerAccess::freeze(*first);
    EXPECT_FALSE(second->is_frozen()) << "the other auto is still being authored";
    EXPECT_NO_THROW(second->to(Translation2d{2, 0}));
    // a freeze, which may come while the robot is enabled, prints the clash
    // once and leaves it to the next read of the registry.
    const std::string notice = AutoRegistry::duplicate_name_kept("Taxi") + "\n";
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_NO_THROW(tempo::detail::ComposerAccess::freeze(*second));
        AutoRegistry::frozen(*first);
        AutoRegistry::frozen(*second);
    });
    EXPECT_EQ(printed, notice) << "said once";
    refuses_duplicate("Taxi", [] { TempoAutos::names(); });
    EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Taxi"});
}

TEST_F(AutoRegistryTest, AFreezeOfBothDropsTheSameContent) {
    auto first = setlist_to("Left", 1.0);
    auto again = setlist_to("Left", 1.0);
    tempo::detail::SetlistAccess::freeze(*first);
    EXPECT_NO_THROW(tempo::detail::SetlistAccess::freeze(*again));
    TempoAutos::auto_register(false);
    EXPECT_TRUE(TempoAutos::names().empty()) << "nothing waited to be compared";
}

// registering by hand an auto the same as the one holding its name keeps the
// holder through auto-registration turned off.
TEST_F(AutoRegistryTest, ASameContentRegisteredByHandKeepsTheHolder) {
    auto first = setlist_to("Left", 1.0);
    auto again = setlist_to("Copy", 1.0);
    TempoAutos::register_auto("Left", *again);
    EXPECT_EQ(TempoAutos::get("Left"), first.get());
    TempoAutos::auto_register(false);
    EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Left"});
}

TEST_F(AutoRegistryTest, AWaitingAutoTakesTheNameWhenTheHolderIsDestroyed) {
    auto first = setlist_to("Left", 1.0);
    auto other = setlist_to("Left", 2.0);
    first.reset();
    EXPECT_EQ(TempoAutos::get("Left"), other.get());
}

TEST_F(AutoRegistryTest, AnAutoRobotCodeWroteMatchesNothing) {
    struct Custom final : tempo::Auto {
        void schedule() override {}
        void start() override {}
        bool is_finished() const override { return false; }
        void cancel() override {}
        void warmup() override {}
    } one, two;
    TempoAutos::register_auto("Library", one);
    TempoAutos::register_auto("Library", two);
    refuses_duplicate("Library", [] { TempoAutos::names(); });
}

/// a one-leg route named `name`.
std::unique_ptr<tempo::Composer> route_named(const std::string& name) {
    auto made = std::make_unique<tempo::Composer>(
        tempo::Composer::named(name).start_at(0, 0, 0).to(Translation2d{1, 0}));
    return made;
}

int g_hits = 0;
void hit_once() { ++g_hits; }
void hit_twice() { g_hits += 2; }

/// a route built by one function, with hooks written as captureless lambdas.
std::unique_ptr<tempo::Composer> route_with_lambdas() {
    auto made = route_named("Taxi");
    made->run_before([] { ++g_hits; });
    made->run_after([] { return g_hits > 0; });
    made->run(0, 1, [] {}, [] {});
    return made;
}

// two autos built from the same code whose hooks are captureless lambdas do
// the same thing, and the second is dropped.
TEST_F(AutoRegistryTest, AutosBuiltFromTheSameCapturelessLambdasAreTheSame) {
    auto first = route_with_lambdas();
    auto again = route_with_lambdas();
    EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Taxi"});
    EXPECT_EQ(TempoAutos::get("Taxi"), first.get());
}

// a hook whose callable holds state, a function pointer, a command object, an
// end condition or a run check may differ between two autos whatever their
// types say, so autos that differ only there are refused.
TEST_F(AutoRegistryTest, AutosDifferingOnlyInWhatAHookHoldsAreRefused) {
    {
        // one lambda type, two captured values.
        auto capturing = [](const std::string& name, int step) {
            auto made = route_named(name);
            made->run_before([step] { g_hits += step; });
            return made;
        };
        auto first = capturing("Captured", 1);
        auto second = capturing("Captured", 2);
        refuses_duplicate("Captured", [] { TempoAutos::names(); });
    }
    {
        auto first = route_named("Pointer");
        first->run_before(&hit_once);
        auto second = route_named("Pointer");
        second->run_before(&hit_twice);
        refuses_duplicate("Pointer", [] { TempoAutos::names(); });
    }
    {
        int a = 0, b = 0;
        auto first = route_named("Command");
        first->run_before(static_cast<tempo::CommandHandle>(&a));
        auto second = route_named("Command");
        second->run_before(static_cast<tempo::CommandHandle>(&b));
        refuses_duplicate("Command", [] { TempoAutos::names(); });
    }
    {
        auto first = route_named("Ends");
        first->end_when([] { return g_hits > 3; });
        auto second = route_named("Ends");
        second->end_when([] { return g_hits > 4; });
        refuses_duplicate("Ends", [] { TempoAutos::names(); });
    }
    {
        auto first = route_named("Check");
        first->run(tempo::Condition::when([] { return g_hits > 1; }), [] {});
        auto second = route_named("Check");
        second->run(tempo::Condition::when([] { return g_hits > 2; }), [] {});
        refuses_duplicate("Check", [] { TempoAutos::names(); });
    }
    {
        auto first = std::make_unique<tempo::Composer>(
            tempo::Composer::named("Reset").start_at(0, 0, 0).reset_odometry(true).to(Translation2d{1, 0}));
        auto second = route_named("Reset");
        refuses_duplicate("Reset", [] { TempoAutos::names(); });
    }
}

// the same Setlist step run twice from one function is a command object each
// time, so two Setlists built that way are told apart.
TEST_F(AutoRegistryTest, SetlistsRunningDistinctCommandObjectsAreRefused) {
    int a = 0, b = 0;
    auto first = setlist_to("Left", 1.0);
    first->wait(tempo_test::Seconds{0.1});
    tempo::detail::SetlistAccess::run(
        *first, tempo::detail::SetlistAccess::make_opaque(std::make_shared<int>(0), &a,
                                                          std::vector<const void*>{}, false));
    auto second = setlist_to("Left", 1.0);
    second->wait(tempo_test::Seconds{0.1});
    tempo::detail::SetlistAccess::run(
        *second, tempo::detail::SetlistAccess::make_opaque(std::make_shared<int>(0), &b,
                                                           std::vector<const void*>{}, false));
    refuses_duplicate("Left", [] { TempoAutos::names(); });
}

TEST_F(AutoRegistryTest, PrePlanningComparesWaitingAutos) {
    auto first = setlist_to("Left", 1.0);
    auto other = setlist_to("Left", 2.0);
    refuses_duplicate("Left", [&first] {
        TempoAutos::pre_plan([&first]() -> tempo::Auto* { return first.get(); });
    });
}

/// an auto robot code wrote itself, which has no command to list.
struct LibraryAuto final : tempo::Auto {
    void schedule() override {}
    void start() override {}
    bool is_finished() const override { return false; }
    void cancel() override {}
    void warmup() override {}
};

// a populated chooser lists Setlists, Composers and calibration routines in
// registration order, skips an auto that is not a command, and freezes nothing.
TEST_F(AutoRegistryTest, PopulateListsCommandsInOrderAndFreezesNothing) {
    auto left = setlist_to("Left", 1.0);
    auto taxi = route_named("Taxi");
    LibraryAuto library;
    TempoAutos::register_auto("Library", library);
    auto calibrate = tempo::TempoCalibration::translation();
    FakeChooser chooser;
    auto_registry_test::populate(chooser);
    EXPECT_EQ(AutoRegistry::options_for_testing(&chooser),
              (std::vector<std::string>{"Left", "Taxi", calibrate.name()}));
    EXPECT_FALSE(taxi->is_frozen());
    EXPECT_FALSE(tempo::detail::SetlistAccess::frozen(*left));
    EXPECT_NO_THROW(taxi->to(Translation2d{2, 0})) << "the route is still being written";
}

// two autos waiting on one name are compared by a freeze, which populate never
// makes: they stay waiting.
TEST_F(AutoRegistryTest, PopulateComparesNoWaitingAuto) {
    auto first = setlist_to("Left", 1.0);
    auto other = setlist_to("Left", 2.0);
    FakeChooser chooser;
    EXPECT_NO_THROW(auto_registry_test::populate(chooser));
    EXPECT_EQ(AutoRegistry::pending_for_testing(), std::vector<std::string>{"Left"});
    EXPECT_FALSE(tempo::detail::SetlistAccess::frozen(*first));
    EXPECT_FALSE(tempo::detail::SetlistAccess::frozen(*other));
}

TEST_F(AutoRegistryTest, PopulatingTwiceAddsNothingTwice) {
    auto left = setlist_to("Left", 1.0);
    auto right = setlist_to("Right", 2.0);
    FakeChooser chooser;
    auto_registry_test::populate(chooser);
    const int adds = chooser.adds;
    auto_registry_test::populate(chooser);
    EXPECT_EQ(chooser.adds, adds);
    EXPECT_EQ(AutoRegistry::options_for_testing(&chooser),
              (std::vector<std::string>{"Left", "Right"}));
}

// a default robot code set on the chooser stays and can name an auto.
TEST_F(AutoRegistryTest, APopulatedChooserKeepsTheDefaultRobotCodeSet) {
    auto left = setlist_to("Left", 1.0);
    auto right = setlist_to("Right", 2.0);
    FakeChooser chooser;
    chooser.default_name = "Right";
    auto_registry_test::populate(chooser);
    EXPECT_EQ(chooser.default_name, "Right");
    EXPECT_EQ(AutoRegistry::selected(), right.get());
    EXPECT_EQ(AutoRegistry::options_for_testing(&chooser),
              (std::vector<std::string>{"Left", "Right"}));
}

TEST_F(AutoRegistryTest, AutosRegisteredLaterJoinAPopulatedChooser) {
    auto left = setlist_to("Left", 1.0);
    FakeChooser chooser;
    auto_registry_test::populate(chooser);
    auto later = route_named("Later");
    LibraryAuto library;
    TempoAutos::register_auto("Library", library);
    EXPECT_EQ(AutoRegistry::options_for_testing(&chooser),
              (std::vector<std::string>{"Left", "Later"}));
    EXPECT_FALSE(later->is_frozen());
}

// a populated chooser has no listener of Tempo's, so a change reported under
// its identity moves the pre-plan source nowhere.
TEST_F(AutoRegistryTest, PickedIgnoresAPopulatedChooser) {
    auto left = setlist_to("Left", 1.0);
    auto right = setlist_to("Right", 2.0);
    FakeChooser populated;
    auto_registry_test::populate(populated);
    FakeChooser built;
    auto_registry_test::build(built, left.get());
    EXPECT_EQ(AutoRegistry::selected(), left.get());
    populated.pick("Right");
    EXPECT_EQ(AutoRegistry::selected(), left.get()) << "the newest chooser stays the source";
}

// the options of a populated chooser find their auto by name, so a move adds
// nothing to it and leaves a team's own options where they are.
TEST_F(AutoRegistryTest, AMoveLeavesAPopulatedChooserAlone) {
    auto left = setlist_to("Left", 1.0);
    auto right = setlist_to("Right", 2.0);
    FakeChooser chooser;
    auto_registry_test::populate(chooser);
    const int adds = chooser.adds;
    tempo::Setlist moved = std::move(*left);
    EXPECT_EQ(chooser.adds, adds);
    EXPECT_EQ(AutoRegistry::holder("Left"), &moved);
    left.reset();
    EXPECT_EQ(AutoRegistry::holder("Left"), &moved) << "the moved-from Setlist's end took the name";
}

TEST_F(AutoRegistryTest, ADestroyedAutoLeavesItsNameEmpty) {
    auto left = setlist_to("Left", 1.0);
    FakeChooser chooser;
    auto_registry_test::populate(chooser);
    left.reset();
    EXPECT_EQ(AutoRegistry::holder("Left"), nullptr);
    EXPECT_THROW(AutoRegistry::command_target("Left"), std::logic_error);
}

// a name on a populated chooser counts as listed.
TEST_F(AutoRegistryTest, APopulatedNameCountsAsListed) {
    auto left = setlist_to("Left", 1.0);
    FakeChooser chooser;
    auto_registry_test::populate(chooser);
    EXPECT_THROW(TempoAutos::auto_register(false), std::logic_error);
    EXPECT_THROW(TempoAutos::register_auto("Renamed", *left), std::logic_error);
}

}  // namespace
