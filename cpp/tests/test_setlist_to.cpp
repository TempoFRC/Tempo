// the to(...) step of a Setlist: Setlist::to(target) and Step::to(target) drive
// one leg from wherever the robot is to a target, as drive(Tempo::to(target))
// does. The cases, the fields and the messages are
// tests/fixtures/api/setlistTo.json, which the Java and Python suites read too.
// Mirrors Java SetlistToTest.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "setlist_harness.h"
#include "geometry.h"

namespace {

using setlist_test::distance;
using setlist_test::FakeCommand;
using setlist_test::Harness;
using Access = tempo::detail::SetlistAccess;
using json = nlohmann::json;

class FakeDefinition final {};

/// a fixture number, which spells the non-finite values as strings.
double number(const json& value) {
    if (!value.is_string()) return value.get<double>();
    const std::string text = value.get<std::string>();
    if (text == "NaN") return std::numeric_limits<double>::quiet_NaN();
    const double infinity = std::numeric_limits<double>::infinity();
    return text == "Infinity" ? infinity : -infinity;
}

Pose2d pose(const json& values) {
    return Pose2d{number(values[0]), number(values[1]),
                  values.size() > 2 ? number(values[2]) : 0.0};
}

Translation2d point(const json& values) { return {number(values[0]), number(values[1])}; }

/// add the to step for a target of two numbers (a point) or three (a pose).
void to(tempo::Setlist& setlist, const json& target) {
    if (target.size() > 2) {
        setlist.to(pose(target));
    } else {
        setlist.to(number(target[0]), number(target[1]));
    }
}

/// a command that finishes on its first loop and runs `on_start` as it starts. The harness
/// runs commands through FakeCommand handles, so hooks here are fakes, not callables.
FakeCommand once(std::function<void()> on_start) {
    FakeCommand command{"once", {}, 0};
    command.on_initialize = std::move(on_start);
    return command;
}

/// `command` as a group member.
tempo::detail::OpaqueRunnable member(FakeCommand& command) {
    return Access::make_opaque(std::make_shared<FakeDefinition>(), &command,
                               command.requirements, false);
}

std::string replaced(std::string text, const std::string& slot, const std::string& with) {
    text.replace(text.find(slot), slot.size(), with);
    return text;
}

class SetlistToTest : public ::testing::Test {
protected:
    void SetUp() override {
        std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/setlistTo.json");
        ASSERT_TRUE(file.good()) << "tests/fixtures/api/setlistTo.json is missing";
        table_ = json::parse(file);
        tolerance_ = table_["toleranceM"].get<double>();
        heading_tolerance_ = table_["headingToleranceRad"].get<double>();
        use("rotational", "BLUE");
    }
    /// configure Tempo on the fixture's pack `name` for `alliance`, with a fresh harness.
    void use(const std::string& name, const std::string& alliance) {
        harness_.reset();
        std::string pack;
        for (const auto& line : table_["packs"][name]) pack += line.get<std::string>() + "\n";
        tempo::detail::RobotConfig config;
        config.robot_radius_m = table_["robotRadiusM"].get<double>();
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(pack));
        tempo::Tempo::configure(config);
        alliance_ = alliance == "RED" ? tempo::Alliance::Red : tempo::Alliance::Blue;
        tempo::detail::alliance_source_for_testing([this] { return alliance_; });
        harness_ = std::make_unique<Harness>();
    }
    void use(const json& scenario) {
        use(scenario["pack"].get<std::string>(), scenario["alliance"].get<std::string>());
        h().place(pose(scenario["livePose"]));
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    void expect_facing(double expected) {
        const double error = h().pose().heading_rad - expected;
        EXPECT_NEAR(std::atan2(std::sin(error), std::cos(error)), 0.0, heading_tolerance_);
    }

    json table_;
    double tolerance_ = 0.0;
    double heading_tolerance_ = 0.0;
    tempo::Alliance alliance_ = tempo::Alliance::Blue;
    std::unique_ptr<Harness> harness_;
};

TEST_F(SetlistToTest, EveryFormDrivesFromTheLivePoseToItsTarget) {
    const Pose2d live = pose(table_["formsLivePose"]);
    for (const auto& form : table_["forms"]) {
        SCOPED_TRACE(form["name"].get<std::string>());
        const auto& target = form["target"];
        const double x = number(target[0]);
        const double y = number(target[1]);
        const double heading = target.size() > 2 ? number(target[2]) : 0.0;
        const std::optional<tempo::Bias> bias = form.contains("bias")
            ? std::optional<tempo::Bias>(tempo::Bias::Toward(form["bias"][0].get<double>(),
                                                             form["bias"][1].get<double>()))
            : std::nullopt;
        const std::string kind = form["form"].get<std::string>();
        for (const bool in_group : {false, true}) {
            SCOPED_TRACE(in_group ? "Step::to" : "Setlist::to");
            int reads = 0;
            FakeCommand beside = once([] {});
            tempo::Setlist setlist;
            std::optional<tempo::DriveStep> step;
            if (kind == "pose") {
                const Pose2d at{x, y, heading};
                if (in_group) step = bias ? tempo::Step::to(at, *bias) : tempo::Step::to(at);
                else if (bias) setlist.to(at, *bias);
                else setlist.to(at);
            } else if (kind == "point") {
                const Translation2d at{x, y};
                if (in_group) step = bias ? tempo::Step::to(at, *bias) : tempo::Step::to(at);
                else if (bias) setlist.to(at, *bias);
                else setlist.to(at);
            } else if (kind == "xy") {
                if (in_group) step = bias ? tempo::Step::to(x, y, *bias) : tempo::Step::to(x, y);
                else if (bias) setlist.to(x, y, *bias);
                else setlist.to(x, y);
            } else if (kind == "xyHeading") {
                if (in_group) {
                    step = bias ? tempo::Step::to(x, y, heading, *bias)
                                : tempo::Step::to(x, y, heading);
                } else if (bias) {
                    setlist.to(x, y, heading, *bias);
                } else {
                    setlist.to(x, y, heading);
                }
            } else if (kind == "poseSupplier") {
                auto supplier = [&reads, x, y, heading] {
                    ++reads;
                    return std::optional<Pose2d>(Pose2d{x, y, heading});
                };
                if (in_group) step = tempo::Step::to(supplier);
                else setlist.to(supplier);
            } else if (kind == "pointSupplier") {
                auto supplier = [&reads, x, y] {
                    ++reads;
                    return std::optional<Translation2d>(Translation2d{x, y});
                };
                if (in_group) step = tempo::Step::to(supplier);
                else setlist.to(supplier);
            } else {
                FAIL() << "unknown form " << kind;
            }
            h().place(live);
            if (in_group) {
                setlist.sequence(*step, member(beside));
                h().run_top_steps(setlist, 20.0);
            } else {
                h().run_steps(setlist, 20.0);
            }
            EXPECT_LE(distance(h().pose(), point(form["expected"])), tolerance_);
            expect_facing(form["expectedHeading"].get<double>());
            if (form.contains("reads")) EXPECT_EQ(reads, form["reads"].get<int>());
        }
    }
}

TEST_F(SetlistToTest, ATargetThatIsNotFiniteOrOffTheFieldIsRefusedAtTheCall) {
    for (const auto& refusal : table_["refusals"]) {
        SCOPED_TRACE(refusal["name"].get<std::string>());
        const auto& target = refusal["target"];
        const auto& expected = table_["messages"][refusal["message"].get<std::string>()];
        EXPECT_EQ(expected["error"], "argument");
        for (const bool in_group : {false, true}) {
            try {
                const double x = number(target[0]);
                const double y = number(target[1]);
                tempo::Setlist setlist;
                if (target.size() > 2) {
                    if (in_group) (void)tempo::Step::to(x, y, number(target[2]));
                    else setlist.to(x, y, number(target[2]));
                } else if (in_group) {
                    (void)tempo::Step::to(x, y);
                } else {
                    setlist.to(x, y);
                }
                FAIL() << "the target was accepted";
            } catch (const std::invalid_argument& error) {
                const std::string text = error.what();
                if (expected.contains("message")) {
                    EXPECT_EQ(text, replaced(expected["message"].get<std::string>(), "{value}",
                                             refusal["value"].get<std::string>()));
                } else {
                    for (const auto& part : expected["contains"]) {
                        std::string wanted = part.get<std::string>();
                        if (wanted.find("{axis}") != std::string::npos) {
                            wanted = replaced(wanted, "{axis}", refusal["axis"].get<std::string>());
                        }
                        EXPECT_NE(text.find(wanted), std::string::npos) << text;
                    }
                }
            }
        }
    }
}

TEST_F(SetlistToTest, ASetlistOfToStepsAndRoutesJoinsByTheSharedRule) {
    const auto& sequence = table_["sequence"];
    use(sequence);
    const Pose2d live = h().pose();
    tempo::Setlist setlist;
    for (const auto& step : sequence["steps"]) {
        if (step.contains("to")) {
            to(setlist, step["to"]);
        } else {
            const auto& route = step["route"];
            setlist.drive(tempo::Composer::start_at(pose(route["start"]))
                              .to(number(route["to"][0]), number(route["to"][1])));
        }
    }
    h().run_steps(setlist, 20.0);
    EXPECT_EQ(sequence["firstPlanStart"], "livePose");
    std::optional<Pose2d> first;
    for (const auto& tick : h().ticks) {
        if (tick.reference) {
            first = tick.reference;
            break;
        }
    }
    ASSERT_TRUE(first.has_value());
    EXPECT_LT(distance(*first, {live.x_m, live.y_m}), 0.05) << "the first plan starts at the robot";
    EXPECT_EQ(h().resets.size(), sequence["resets"].get<std::size_t>());
    for (std::size_t i = 0; i < sequence["steps"].size(); ++i) {
        SCOPED_TRACE("step " + std::to_string(i));
        const auto& step = sequence["steps"][i];
        const auto last = h().last_pose(i);
        ASSERT_TRUE(last.has_value());
        EXPECT_LE(distance(*last, point(step["end"])), tolerance_);
        bool connected = false;
        for (const auto& tick : h().ticks) connected = connected || (tick.step == i && tick.connecting);
        EXPECT_EQ(connected, step["connects"].get<bool>());
    }
}

TEST_F(SetlistToTest, AToStepTakesTheCommandsOfADrive) {
    const auto& hooks = table_["hooks"];
    use(hooks);
    std::vector<std::string> events;
    auto record = [&events](std::string name) {
        return once([&events, name] { events.push_back(name); });
    };
    FakeCommand before = record("runBefore");
    FakeCommand half = record("run 0.5");
    FakeCommand after = record("runAfter");
    FakeCommand quarter = record("at(1) run 0.25");
    FakeCommand leg_after = record("at(1) runAfter");
    tempo::Setlist setlist;
    to(setlist, hooks["to"]);
    setlist.run_before(before.handle())
        .run(0.5, half.handle())
        .run_after(after.handle())
        .at(1)
            .run(0.25, quarter.handle())
            .run_after(leg_after.handle());
    h().run_steps(setlist, 20.0);
    EXPECT_EQ(events, hooks["events"].get<std::vector<std::string>>());
    EXPECT_LE(distance(h().pose(), point(hooks["end"])), tolerance_);
}

TEST_F(SetlistToTest, AToStepHasOneWaypoint) {
    const auto& expected = table_["messages"]["atOutOfRange"];
    EXPECT_EQ(expected["error"], "argument");
    tempo::Setlist setlist;
    FakeCommand after = once([] {});
    setlist.to(6.0, 3.0).at(2).run_after(after.handle());
    try {
        (void)Access::freeze(setlist);
        FAIL() << "a waypoint past the step's one was accepted";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()), expected["message"].get<std::string>());
    }
}

TEST_F(SetlistToTest, ATargetWithNoRouteIsSkippedWithItsRecovery) {
    const auto& no_route = table_["noRoute"];
    use(no_route);
    const Pose2d live = h().pose();
    int recoveries = 0;
    int after = 0;
    FakeCommand recover = once([&recoveries] { ++recoveries; });
    FakeCommand then = once([&after] { ++after; });
    tempo::Setlist setlist;
    to(setlist, no_route["to"]);
    setlist.run_on_failure(recover.handle()).run_after(then.handle());
    to(setlist, no_route["next"]);
    h().run_steps(setlist, 20.0);
    EXPECT_EQ(recoveries, no_route["recoveries"].get<int>());
    EXPECT_EQ(after, 0);
    const auto skipped = h().last_pose(0);
    ASSERT_TRUE(skipped.has_value());
    EXPECT_LE(distance(*skipped, {live.x_m, live.y_m}), no_route["movesM"].get<double>());
    EXPECT_LE(distance(h().pose(), point(no_route["end"])), tolerance_);
}

TEST_F(SetlistToTest, AToStepGivesUpAfterItsTime) {
    const auto& give_up = table_["giveUp"];
    use(give_up);
    int recoveries = 0;
    int after = 0;
    FakeCommand recover = once([&recoveries] { ++recoveries; });
    FakeCommand then = once([&after] { ++after; });
    tempo::Setlist setlist;
    to(setlist, give_up["to"]);
    setlist.give_up_after(give_up["giveUpAfterS"].get<double>())
        .run_on_failure(recover.handle())
        .run_after(then.handle());
    h().run_steps(setlist, 20.0);
    EXPECT_EQ(recoveries, give_up["recoveries"].get<int>());
    EXPECT_EQ(after, 0);
    EXPECT_GE(distance(h().pose(), point(give_up["to"])), give_up["shortByAtLeastM"].get<double>());
}

TEST_F(SetlistToTest, AFixedTargetMirrorsOnceOnRed) {
    for (const auto& flip : table_["flips"]) {
        SCOPED_TRACE(flip["name"].get<std::string>());
        use(flip);
        tempo::Setlist setlist;
        to(setlist, flip["to"]);
        h().run_steps(setlist, 20.0);
        EXPECT_LE(distance(h().pose(), point(flip["expected"])), tolerance_);
        expect_facing(flip["expectedHeading"].get<double>());
        EXPECT_TRUE(h().resets.empty());
    }
}

TEST_F(SetlistToTest, AToStepIsAMemberOfAGroup) {
    for (const auto& group : table_["groups"]) {
        SCOPED_TRACE(group["name"].get<std::string>());
        h().place(pose(group["livePose"]));
        FakeCommand companion{"companion", {}, group["companion"] == "ends at once" ? 0 : -1};
        auto step = tempo::Step::to(number(group["to"][0]), number(group["to"][1]));
        tempo::Setlist setlist;
        if (group["group"] == "deadline") setlist.deadline(step, member(companion));
        else setlist.parallel(step, member(companion));
        h().run_top_steps(setlist, 20.0);
        EXPECT_LE(distance(h().pose(), point(group["end"])), tolerance_);
        ASSERT_FALSE(companion.events.empty());
        EXPECT_EQ(companion.events.back(),
                  group["companionInterrupted"].get<bool>() ? "interrupted" : "finished");
    }
}

}  // namespace
