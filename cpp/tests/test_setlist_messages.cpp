// the refusals a Setlist's authoring verbs and its freeze give, and the
// freeze's console notices, read from the table the Java and Python bindings
// are tested against as well: all three say the same thing and throw the class
// the table's error kind names. A step of the wrong type is refused by the
// compiler here. Mirrors Java SetlistMessagesTest.

#include <gtest/gtest.h>

#include <exception>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <vector>

#include <nlohmann/json.hpp>

#include "internal/DirectScheduler.h"
#include "setlist_harness.h"
#include "test_time.h"

namespace {

/// a command step that may hold nothing, as a moved-from WPILib CommandPtr does.
struct NullableStep {
    setlist_test::FakeCommand* command = nullptr;
};

}  // namespace

template <>
struct tempo::detail::SetlistStepAdapter<NullableStep> {
    static OpaqueRunnable convert(NullableStep&& step) {
        return SetlistAccess::make_opaque(std::make_shared<int>(0), step.command,
                                          std::vector<const void*>{}, false);
    }
    static bool missing(const NullableStep& step) { return step.command == nullptr; }
};

namespace {

using Access = tempo::detail::SetlistAccess;
using setlist_test::capture_stderr;
using setlist_test::FakeCommand;
using setlist_test::Harness;
using setlist_test::Subsystem;

class SetlistMessagesTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        harness_ = std::make_unique<Harness>(std::vector<const Subsystem*>{&intake_, &shooter_});
        std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/setlistMessages.json");
        ASSERT_TRUE(file.good()) << "tests/fixtures/api/setlistMessages.json is missing";
        table_ = nlohmann::json::parse(file);
        call_time_ = table_.at("callTime");
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    const nlohmann::json& entry(const std::string& key) const { return call_time_.at(key); }

    /// the class this binding throws for a table error kind.
    static const std::type_info& kind(const std::string& error) {
        if (error == "argument" || error == "missing") return typeid(std::invalid_argument);
        if (error == "state") return typeid(std::logic_error);
        throw std::invalid_argument("no C++ class for error kind " + error);
    }

    /// `call` throws exactly the class of `entry`'s kind, with `message`.
    static void refuses(const nlohmann::json& entry, const std::string& message,
                        const std::function<void()>& call) {
        const std::type_info& expected = kind(entry.at("error").get<std::string>());
        try {
            call();
            ADD_FAILURE() << "expected: " << message;
        } catch (const std::exception& error) {
            EXPECT_EQ(typeid(error), expected) << "for " << message;
            EXPECT_EQ(std::string(error.what()), message);
        }
    }

    static void refuses(const nlohmann::json& entry, const std::function<void()>& call) {
        refuses(entry, entry.at("message").get<std::string>(), call);
    }

    /// the refusal of a group or branch member that holds nothing: the table's
    /// step-type text ending in "null", thrown as an argument error. Every
    /// other wrong member type is refused by the compiler.
    nlohmann::json null_member() const {
        return {{"message", entry("stepTypePrefix").at("message").get<std::string>() + "null"},
                {"error", "argument"}};
    }

    /// the refusal of any edit to a frozen Setlist.
    const nlohmann::json& frozen_edit() const { return call_time_.at("frozen"); }

    static tempo::Composer route() { return tempo::Composer::start_at(1, 2, 0).to(3, 2); }

    static tempo::Composer path(const nlohmann::json& item) {
        const auto& start = item.at("start");
        auto composer =
            tempo::Composer::start_at(start.at(0).get<double>(), start.at(1).get<double>(), 0);
        for (const auto& target : item.at("targets")) {
            composer.to(target.at(0).get<double>(), target.at(1).get<double>());
        }
        return composer;
    }

    tempo::detail::OpaqueRunnable opaque(FakeCommand& command) {
        return Access::make_opaque(std::make_shared<int>(0), &command,
                                   std::vector<const void*>{}, false);
    }

    Subsystem intake_{"Intake"};
    Subsystem shooter_{"Shooter"};
    nlohmann::json table_;
    nlohmann::json call_time_;
    FakeCommand command_{"command"};
    std::unique_ptr<Harness> harness_;
};

// a Setlist or a one-route auto run before Setlist::configure(...) bound a
// drivetrain names the missing call in this binding's spelling.
TEST_F(SetlistMessagesTest, ARunBeforeConfigureNamesTheMissingCall) {
    const nlohmann::json& entry = table_.at("use").at("unconfigured");
    const std::string message = entry.at("message").at("cpp").get<std::string>();
    tempo::detail::reset_direct_scheduler_for_testing();
    tempo::Setlist setlist = tempo::Setlist::named("Unbound");
    setlist.drive(route());
    refuses(entry, message, [&] { setlist.schedule(); });
    tempo::Composer one = route();
    refuses(entry, message, [&] { one.schedule(); });
}

// a query refused for want of a scheduler port is refused under the port's
// lock, and the refusal releases it: the same query is refused again on the
// same thread, and a port installed afterwards answers. A build without
// unwinding (MSVC without /EHsc) keeps the lock, and std::mutex then throws
// "resource deadlock would occur" from every later call on this thread.
TEST_F(SetlistMessagesTest, ARefusedQueryLeavesTheSchedulerPortUsable) {
    const nlohmann::json& entry = table_.at("use").at("unconfigured");
    const std::string message = entry.at("message").at("cpp").get<std::string>();
    tempo::detail::reset_direct_scheduler_for_testing();
    tempo::Setlist setlist = tempo::Setlist::named("Unbound query");
    setlist.drive(route());
    Access::freeze(setlist);
    refuses(entry, message, [&] { (void)setlist.is_scheduled(); });
    refuses(entry, message, [&] { (void)setlist.is_scheduled(); });
    tempo::detail::install_direct_scheduler(
        {[](std::shared_ptr<const void>, tempo::detail::RunnableKind,
            tempo::detail::OccurrenceResetPolicy) {},
         [](const void*) {}, [](const void*) { return false; }, {}});
    EXPECT_FALSE(setlist.is_scheduled());
    tempo::detail::reset_direct_scheduler_for_testing();
}

// the table's kinds map to the classes this binding throws.
TEST_F(SetlistMessagesTest, TheErrorKindsNameCppClasses) {
    const auto& kinds = table_.at("errorKinds");
    EXPECT_EQ(kinds.size(), 4u);
    EXPECT_EQ(kinds.at("argument").at("cpp"), "std::invalid_argument");
    EXPECT_EQ(kinds.at("state").at("cpp"), "std::logic_error");
    EXPECT_EQ(kinds.at("missing").at("cpp"), "std::invalid_argument");
    EXPECT_EQ(kinds.at("type").at("cpp"), "refused at compile time");
}

TEST_F(SetlistMessagesTest, ARunsCommandsFollowADrive) {
    tempo::CommandHandle command = command_.handle();
    refuses(entry("noDrive"), [&] { tempo::Setlist::named("no drive").run(0, 1, command); });
    refuses(entry("noDrive"), [&] { tempo::Setlist::named("no drive").at(1); });
    refuses(entry("noDrive"),
            [&] { tempo::Setlist::named("after wait").wait(tempo_test::Seconds{1}).run(0.5, command); });
    refuses(entry("noDrive"), [&] {
        auto list = tempo::Setlist::named("after a nested run");
        list.then(tempo::Setlist::named("nested"));
        list.run_after(command);
    });
}

// a verb's missing argument is named only once its Setlist has a drive to add it
// to. C++ takes a give-up time as a double, which cannot be missing, so the order
// is pinned on the verbs that can take a missing argument: a null command and an
// empty end check.
TEST_F(SetlistMessagesTest, ARunsCommandWithNoDriveNamesTheDriveFirst) {
    refuses(entry("noDrive"), [] { tempo::Setlist::named("no drive").run(0, 1, nullptr); });
    refuses(entry("noDrive"),
            [] { tempo::Setlist::named("no drive").end_when(std::function<bool()>{}); });
}

TEST_F(SetlistMessagesTest, AFrozenSetlistTakesNoMoreSteps) {
    auto frozen = tempo::Setlist::named("frozen");
    Access::run(frozen, opaque(command_));
    Access::freeze(frozen);
    auto path = route();
    refuses(entry("frozen"), [&] { Access::run(frozen, opaque(command_)); });
    refuses(entry("frozen"), [&] { frozen.drive(path); });
    refuses(entry("frozen"), [&] { frozen.wait(tempo_test::Seconds{1}); });
    refuses(entry("frozen"), [&] { frozen.parallel(route(), route()); });
}

TEST_F(SetlistMessagesTest, AWaitIsFiniteAndNotNegative) {
    refuses(entry("waitDuration"), [] { tempo::Setlist::named("w").wait(tempo_test::Seconds{-0.01}); });
    refuses(entry("waitDuration"),
            [] { tempo::Setlist::named("w").wait(tempo_test::Seconds{std::numeric_limits<double>::quiet_NaN()}); });
    refuses(entry("waitDuration"),
            [] { tempo::Setlist::named("w").wait(tempo_test::Seconds{std::numeric_limits<double>::infinity()}); });
}

TEST_F(SetlistMessagesTest, WaypointsCountFromOne) {
    refuses(entry("atFromOne"), [] { tempo::Setlist::named("at").drive(route()).at(0); });
    refuses(entry("atFromOne"), [] { tempo::Step::drive(route()).at(0); });
}

TEST_F(SetlistMessagesTest, AConditionOnOneLegNeedsALeg) {
    tempo::CommandHandle command = command_.handle();
    const std::map<std::string, tempo::Condition> conditions{
        {"remaining", tempo::Condition::remaining(1.0)},
        {"passed", tempo::Condition::passed("x")},
        {"entered", tempo::Condition::entered("x")},
        {"exited", tempo::Condition::exited("x")}};
    const auto& expected = call_time_.at("legOnlyCondition");
    ASSERT_EQ(expected.size(), conditions.size());
    for (const auto& [name, item] : expected.items()) {
        const tempo::Condition& condition = conditions.at(name);
        refuses(item, [&] { tempo::Setlist::named("whole").drive(route()).run(condition, command); });
        refuses(item, [&] { tempo::Step::drive(route()).run(condition, command); });
    }
    refuses(entry("always"), [&] {
        tempo::Setlist::named("always").drive(route()).run(tempo::Condition::always(), command);
    });
    refuses(entry("always"), [&] {
        tempo::Setlist::named("always leg").drive(route()).at(1).run(tempo::Condition::always(),
                                                                   command);
    });
    // progress on the whole run is a fraction of the whole drive's path distance.
    EXPECT_NO_THROW(
        tempo::Setlist::named("whole").drive(route()).run(tempo::Condition::progress(0.5), command));
    EXPECT_NO_THROW(tempo::Step::drive(route()).run(tempo::Condition::progress(0.5), command));
}

TEST_F(SetlistMessagesTest, OtherwiseFollowsWhen) {
    refuses(entry("otherwiseAfterWhen"), [&] { tempo::Setlist::named("o").otherwise(opaque(command_)); });
    refuses(entry("otherwiseAfterWhen"), [&] {
        auto list = tempo::Setlist::named("o");
        list.when([] { return true; }, opaque(command_)).wait(tempo_test::Seconds{1}).otherwise(
            opaque(command_));
    });
    refuses(entry("otherwiseAfterWhen"), [&] {
        auto list = tempo::Setlist::named("o");
        list.when([] { return true; }, opaque(command_)).otherwise(opaque(command_))
            .otherwise(opaque(command_));
    });
}

TEST_F(SetlistMessagesTest, WhenTakesAMatchTimeOrAWhenCondition) {
    const std::map<std::string, tempo::Condition> conditions{
        {"progress", tempo::Condition::progress(0.5)},
        {"remaining", tempo::Condition::remaining(1.0)},
        {"passed", tempo::Condition::passed("x")},
        {"entered", tempo::Condition::entered("x")},
        {"exited", tempo::Condition::exited("x")},
        {"inside", tempo::Condition::inside("x")},
        {"near", tempo::Condition::near(1.0, 1.0, 2.0).and_([] { return true; })},
        {"always", tempo::Condition::always()}};
    const auto& expected = call_time_.at("whenCondition");
    ASSERT_EQ(expected.size(), conditions.size());
    for (const auto& [name, item] : expected.items()) {
        const tempo::Condition& condition = conditions.at(name);
        refuses(item, [&] { tempo::Setlist::named("w").when(condition, route()); });
    }
}

// a condition error comes before the frozen check, as every binding orders them.
TEST_F(SetlistMessagesTest, AFrozenSetlistStillNamesABadCondition) {
    auto frozen = tempo::Setlist::named("frozen");
    Access::run(frozen, opaque(command_));
    Access::freeze(frozen);
    refuses(call_time_.at("whenCondition").at("progress"), [&] {
        frozen.when(tempo::Condition::progress(0.5), opaque(command_));
    });
    refuses(entry("whenMissingCheck"), [&] {
        frozen.when(std::function<bool()>{}, opaque(command_));
    });
    refuses(null_member(), [&] { frozen.when([] { return true; }, NullableStep{}); });
    refuses(null_member(), [&] { frozen.parallel(route(), NullableStep{}); });
    refuses(entry("runMissing"), [&] { frozen.then(NullableStep{}); });
    refuses(frozen_edit(), [&] { frozen.when([] { return true; }, opaque(command_)); });
}

// a pass the verb refuses leaves the step as it was: it can still take commands.
TEST_F(SetlistMessagesTest, ARefusedPassLeavesTheStepEditable) {
    tempo::CommandHandle command = command_.handle();
    FakeCommand other{"other"};
    auto frozen = tempo::Setlist::named("frozen");
    Access::run(frozen, opaque(command_));
    Access::freeze(frozen);
    auto step = tempo::Step::drive(route());
    refuses(frozen_edit(), [&] { frozen.parallel(step, opaque(other)); });
    refuses(null_member(), [&] { tempo::Setlist::named("x").parallel(step, NullableStep{}); });
    refuses(null_member(), [&] { tempo::Setlist::named("x").deadline(NullableStep{}, step); });
    refuses(frozen_edit(), [&] { frozen.when([] { return true; }, step); });
    refuses(entry("whenMissingCheck"), [&] {
        tempo::Setlist::named("x").when(std::function<bool()>{}, step);
    });
    refuses(call_time_.at("whenCondition").at("progress"), [&] {
        tempo::Setlist::named("x").when(tempo::Condition::progress(0.5), step);
    });
    refuses(entry("otherwiseAfterWhen"), [&] { tempo::Setlist::named("x").otherwise(step); });
    EXPECT_NO_THROW(step.run(0, 1, command));
    tempo::Setlist::named("taken").parallel(step, opaque(other));
    refuses(entry("stepLocked"), [&] { step.run_after(command); });
}

// a missing argument is refused in the same words by every binding that can
// take one. A path is taken by reference and a condition and a give-up time by
// value, so pathMissing, conditionMissing and giveUpMissing have no C++ call.
TEST_F(SetlistMessagesTest, AMissingArgumentIsNamed) {
    for (const char* key : {"pathMissing", "conditionMissing", "giveUpMissing"}) {
        EXPECT_TRUE(call_time_.contains(key)) << key;
    }
    refuses(entry("blankName"), [] { tempo::Setlist::named(""); });
    refuses(entry("blankName"), [] { tempo::Setlist::named(" "); });
    auto driving = tempo::Setlist::named("c");
    driving.drive(route());
    refuses(entry("commandMissing"), [&] { driving.run_before(nullptr); });
    refuses(entry("commandMissing"), [&] { driving.run(0, 1, nullptr); });
    refuses(entry("commandMissing"), [&] { driving.run_after(nullptr); });
    refuses(entry("commandMissing"), [&] { driving.run_on_failure(nullptr); });
    refuses(entry("commandMissing"), [&] {
        driving.run(tempo::Condition::match_time(1), nullptr);
    });
    refuses(entry("commandMissing"), [] { tempo::Step::drive(route()).run(0, 1, nullptr); });
    refuses(entry("checkMissing"), [&] { driving.end_when({}); });
    refuses(entry("checkMissing"), [] { tempo::Step::drive(route()).end_when(nullptr); });
    refuses(entry("runMissing"), [] { tempo::Setlist::named("r").then(NullableStep{}); });
    refuses(null_member(), [] { tempo::Setlist::named("m").parallel(route(), NullableStep{}); });
    refuses(null_member(), [] { tempo::Setlist::named("m").when([] { return true; }, NullableStep{}); });
    refuses(null_member(), [&] {
        auto list = tempo::Setlist::named("m");
        list.when([] { return true; }, opaque(command_)).otherwise(NullableStep{});
    });
}

TEST_F(SetlistMessagesTest, ACheckAndAPredicateMustBeGiven) {
    refuses(entry("whenMissingCheck"), [&] {
        tempo::Setlist::named("m").when(std::function<bool()>{}, opaque(command_));
    });
    refuses(entry("whenMissingCheck"), [&] { tempo::Setlist::named("m").when(nullptr, route()); });
    refuses(entry("conditionMissingPredicate"), [] { tempo::Condition::when({}); });
    refuses(entry("conditionMissingPredicate"), [&] {
        tempo::Setlist::named("whole").drive(route()).run(tempo::Condition::when({}),
                                                      command_.handle());
    });
}

TEST_F(SetlistMessagesTest, AGiveUpTimeIsPositive) {
    refuses(entry("giveUp"), [] { tempo::Setlist::named("g").drive(route()).give_up_after(0); });
    refuses(entry("giveUp"), [] { tempo::Step::drive(route()).at(1).give_up_after(std::nan("")); });
}

TEST_F(SetlistMessagesTest, AStepOnceInAnAutoTakesNoMoreCommands) {
    tempo::CommandHandle command = command_.handle();
    FakeCommand other{"other"};
    auto step = tempo::Step::drive(route()).run(0, 1, command);
    auto first = tempo::Setlist::named("first");
    first.parallel(step, opaque(other));
    refuses(entry("stepLocked"), [&] { step.run_after(command); });
    refuses(entry("stepLocked"), [&] { step.at(1); });
    auto again = tempo::Setlist::named("again");
    EXPECT_NO_THROW(again.race(step, opaque(other)));
    auto branched = tempo::Step::drive(route());
    auto branch = tempo::Setlist::named("branch");
    branch.when([] { return true; }, branched);
    refuses(entry("stepLocked"), [&] { branched.run(0.5, command); });
}

TEST_F(SetlistMessagesTest, AWaypointThePathDoesNotHaveFailsTheFreezeNamingThePathAndItsWaypoints) {
    tempo::CommandHandle command = command_.handle();
    for (const auto& item : table_.at("freeze").at("atOutOfRange")) {
        auto composer = path(item);
        const int leg = item.at("at").get<int>();
        auto list = tempo::Setlist::named("legs");
        list.drive(composer).at(leg).run(0, 1, command);
        refuses(item, [&] { Access::freeze(list); });
        EXPECT_FALSE(composer.is_frozen()) << "a refused freeze froze the path";
        FakeCommand other{"other"};
        auto grouped = tempo::Setlist::named("grouped");
        grouped.parallel(tempo::Step::drive(composer).at(leg).run_after(command), opaque(other));
        refuses(item, [&] { Access::freeze(grouped); });
    }
}

// the console line a scope's recovery and run_after sharing a subsystem print at freeze.
TEST_F(SetlistMessagesTest, ARecoveryAndARunAfterSharingASubsystemAreNamedAtFreeze) {
    const std::map<std::string, const Subsystem*> subsystems{{"Intake", &intake_},
                                                             {"Shooter", &shooter_}};
    for (const auto& item : table_.at("freezeNotices").at("recoveryAfterShared")) {
        std::vector<const void*> requirements;
        for (const auto& name : item.at("subsystems")) {
            requirements.push_back(subsystems.at(name.get<std::string>()));
        }
        FakeCommand recovery{item.at("recovery").get<std::string>(), requirements};
        FakeCommand after{item.at("after").get<std::string>(), requirements};
        auto composer = path(item);
        auto list = tempo::Setlist::named("notice");
        list.drive(composer);
        if (item.at("scope") == "leg") list.at(item.at("leg").get<int>());
        list.run_on_failure(recovery.handle()).run_after(after.handle());
        const std::string console = capture_stderr([&] { Access::freeze(list); });
        EXPECT_EQ(console, item.at("message").get<std::string>() + "\n");
    }
}

}  // namespace
