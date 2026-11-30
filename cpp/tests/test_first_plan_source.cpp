// what the core's first leg drove, as each binding reports it: the warm-up's
// plan where the robot stands within the arrival tolerance of the start, and a
// live plan naming why otherwise, in the words and cases of
// tests/fixtures/api/firstPlanSource.json, which Java and Python read too.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <chrono>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>

#include "setlist_harness.h"

namespace {

using json = nlohmann::json;
using Policy = tempo::detail::OccurrenceResetPolicy;
using setlist_test::Harness;
using tempo::detail::RouteCommandCore;
using tempo::detail::WarmSelection;

json fixture() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/firstPlanSource.json");
    EXPECT_TRUE(file.good()) << "tests/fixtures/api/firstPlanSource.json is missing";
    return json::parse(file);
}

TEST(FirstPlanSource, TheLabelsAreTheFixturesWords) {
    const json labels = fixture()["labels"];
    EXPECT_EQ(tempo::first_plan_label(0), nullptr);
    for (const auto& [code, words] : labels.items()) {
        const char* label = tempo::first_plan_label(std::stoi(code));
        ASSERT_NE(label, nullptr) << code;
        EXPECT_EQ(std::string(label), words.get<std::string>()) << code;
    }
    EXPECT_EQ(tempo::first_plan_label(static_cast<int>(labels.size()) + 1), nullptr);
}

class FirstPlanSourceTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = fixture()["route"]["footprintCircleM"].get<double>();
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>();
        WarmSelection::reset_for_testing();
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    // start `command` and drive until its first leg does: it reports the words
    // of `source`.
    void starts_on(RouteCommandCore& command, const json& f, int source,
                   const std::string& name) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        command.initialize();
        while (!command.plan_source()) {
            ASSERT_LT(std::chrono::steady_clock::now(), deadline) << name << ": the first leg starts";
            command.execute();
            harness_->t += 0.02;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        const std::string want = f["labels"][std::to_string(source)];
        EXPECT_EQ(command.plan_source(), want) << name;
        command.end(true);
        EXPECT_EQ(command.plan_source(), want) << name << ": still reported after the run";
    }

    // the fixture's route, warmed until its plans have landed, as a standalone
    // command, with the robot at its start.
    std::unique_ptr<RouteCommandCore> warmed_route(const json& f) {
        const json& route = f["route"];
        const double sx = route["start"][0], sy = route["start"][1], sh = route["start"][2];
        auto composer = tempo::Composer::start_at(sx, sy, sh);
        composer.origin_alliance(tempo::Alliance::Neutral);
        composer.to(route["to"][0].get<double>(), route["to"][1].get<double>());
        auto definition = tempo::detail::ComposerAccess::freeze(composer);
        auto command = harness_->standalone([definition] {
            auto runtime = tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
            tempo::detail::ComposerAccess::robot_planning(*runtime, 0.0015);
            return runtime;
        });
        harness_->place({sx, sy, sh});
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        command->warmup();
        command->settle_warmup();
        while (!command->warm_progress().ready) {
            EXPECT_LT(std::chrono::steady_clock::now(), deadline) << "the warm-up lands";
            if (std::chrono::steady_clock::now() >= deadline) break;
            command->warmup();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return command;
    }

    std::unique_ptr<Harness> harness_;
};

TEST_F(FirstPlanSourceTest, TheCommandReportsWhatTheCoreDrove) {
    const json f = fixture();
    const json& route = f["route"];
    const double sx = route["start"][0], sy = route["start"][1], sh = route["start"][2];
    for (const json& c : f["cases"]) {
        const std::string name = c["name"];
        auto composer = tempo::Composer::start_at(sx, sy, sh);
        composer.origin_alliance(tempo::Alliance::Neutral);
        if (c.contains("avoid")) {
            for (const json& r : c["avoid"]) {
                composer.avoid(tempo::Region::rectangle(r[0].get<double>(), r[1].get<double>(),
                                                        r[2].get<double>(), r[3].get<double>()));
            }
        }
        composer.to(route["to"][0].get<double>(), route["to"][1].get<double>());
        auto definition = tempo::detail::ComposerAccess::freeze(composer);
        auto command = harness_->standalone([definition] {
            auto runtime = tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
            tempo::detail::ComposerAccess::robot_planning(*runtime, 0.0015);
            return runtime;
        });
        harness_->place({sx + c["offset"][0].get<double>(), sy + c["offset"][1].get<double>(),
                         sh + c["offset"][2].get<double>()});
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        if (c.contains("authoredRoute") && !c["authoredRoute"].get<bool>()) {
            // as on a robot: the loop never waits for the helper's plans
            command->waits_for_builds_for_testing(false);
            const json& rest = c["disabled"][0]["offset"];
            harness_->place({sx + rest[0].get<double>(), sy + rest[1].get<double>(),
                             sh + rest[2].get<double>()});
            const int want = c["livePlans"].get<int>();
            const std::string console = setlist_test::capture_stderr([&] {
                while (true) {
                    if (std::chrono::steady_clock::now() >= deadline) {
                        ADD_FAILURE() << name << ": the pose is planned from";
                        break;
                    }
                    command->warmup();
                    harness_->t += f["loopS"].get<double>();
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    // a helper asking again for the authored plan holds the
                    // runtime meanwhile
                    if (!command->holds_warmed() || command->live_plans_asked() < want) continue;
                    EXPECT_EQ(command->live_plans_asked(), want) << name;
                    const auto progress = command->warm_progress();
                    if (progress.plans_asked > 0 &&
                        progress.plans_landed == progress.plans_asked) {
                        EXPECT_FALSE(progress.ready) << name << ": no plan from the authored start";
                        break;
                    }
                }
            });
            int said = 0;
            std::istringstream lines(console);
            for (std::string line; std::getline(lines, line);) {
                said += line.find("no path was found") != std::string::npos ? 1 : 0;
            }
            EXPECT_EQ(said, c["noRouteLines"].get<int>()) << name << ": " << console;
            harness_->place({sx + c["offset"][0].get<double>(), sy + c["offset"][1].get<double>(),
                             sh + c["offset"][2].get<double>()});
            starts_on(*command, f, c["source"].get<int>(), name);
            continue;
        }
        if (c["warm"].get<bool>()) {
            command->warmup();
            command->settle_warmup();
            while (!command->warm_progress().ready) {
                ASSERT_LT(std::chrono::steady_clock::now(), deadline) << name << ": the warm-up lands";
                command->warmup();
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }
        if (c.contains("disabled")) {
            for (const json& step : c["disabled"]) {
                harness_->place({sx + step["offset"][0].get<double>(),
                                 sy + step["offset"][1].get<double>(),
                                 sh + step["offset"][2].get<double>()});
                const double until = harness_->t + step["s"].get<double>() - 1e-9;
                while (harness_->t < until) {
                    do {
                        ASSERT_LT(std::chrono::steady_clock::now(), deadline)
                            << name << ": the plans land";
                        command->warmup();
                        if (!command->warm_progress().ready) {
                            std::this_thread::sleep_for(std::chrono::milliseconds(1));
                        }
                    } while (!command->warm_progress().ready);
                    harness_->t += f["loopS"].get<double>();
                }
            }
            EXPECT_EQ(command->live_plans_asked(), c["livePlans"].get<int>()) << name;
            harness_->place({sx + c["offset"][0].get<double>(), sy + c["offset"][1].get<double>(),
                             sh + c["offset"][2].get<double>()});
        } else {
            EXPECT_EQ(command->live_plans_asked(), 0) << name;
        }
        starts_on(*command, f, c["source"].get<int>(), name);
    }
}

double part(const json& named, double value) {
    if (named.is_null()) return value;
    const std::string word = named.get<std::string>();
    if (word == "nan") return std::numeric_limits<double>::quiet_NaN();
    if (word == "inf") return std::numeric_limits<double>::infinity();
    EXPECT_EQ(word, "-inf");
    return -std::numeric_limits<double>::infinity();
}

// a drivetrain that reports a pose that is not finite, as one may before it
// knows where it is, has nothing planned from it and nothing thrown, and a
// robot then standing at the start drives the warmed plan.
TEST_F(FirstPlanSourceTest, APoseThatIsNotFinitePlansNothingAndThrowsNothing) {
    const json f = fixture();
    const json& start = f["route"]["start"];
    const double sx = start[0], sy = start[1], sh = start[2];
    ASSERT_EQ(f["notFinitePoses"].size(), 10u);
    for (const json& bad : f["notFinitePoses"]) {
        auto command = warmed_route(f);
        harness_->place({part(bad[0], sx), part(bad[1], sy), part(bad[2], sh)});
        const double until = harness_->t + f["notFiniteS"].get<double>();
        while (harness_->t < until) {
            EXPECT_NO_THROW(command->warmup()) << bad;
            harness_->t += f["loopS"].get<double>();
        }
        EXPECT_EQ(command->live_plans_asked(), 0) << bad;
        EXPECT_GT(command->live_poses_reported(), 0) << bad << ": passed to the core";
        harness_->place({sx, sy, sh});
        starts_on(*command, f, 1, bad.dump());
    }
}

// once the core says a pose is settled the warm-up passes it on once in
// `everyLoops` loops, and again on the loop it moves.
TEST_F(FirstPlanSourceTest, ASettledPoseIsNotReportedAgainUntilItMoves) {
    const json f = fixture();
    const json& settled = f["settled"];
    EXPECT_EQ(tempo::detail::ComposerAccess::settled_within_m, settled["withinM"].get<double>());
    EXPECT_EQ(tempo::detail::ComposerAccess::settled_within_rad,
              settled["withinRad"].get<double>());
    EXPECT_EQ(tempo::detail::ComposerAccess::settled_every_loops,
              settled["everyLoops"].get<int>());
    EXPECT_EQ(tempo::detail::ComposerAccess::settled_read_every_loops,
              settled["readEveryLoops"].get<int>());
    const json& start = f["route"]["start"];
    const double sx = start[0], sy = start[1], sh = start[2];
    auto command = warmed_route(f);
    harness_->place({sx, sy + 0.30, sh});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    // until the plan from the pose has landed and the core has called the pose
    // settled
    int before = -1;
    while (before != command->live_poses_reported() || !command->warm_progress().ready ||
           command->live_plans_asked() == 0) {
        ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "the pose settles";
        before = command->live_poses_reported();
        command->warmup();
        harness_->t += f["loopS"].get<double>();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const int loops = settled["loops"], every = settled["everyLoops"];
    for (int loop = 0; loop < loops; ++loop) {
        command->warmup();
        harness_->t += f["loopS"].get<double>();
    }
    const int reported = command->live_poses_reported() - before;
    EXPECT_GE(reported, loops / every - 1);
    EXPECT_LE(reported, loops / every + 1);
    EXPECT_EQ(command->live_plans_asked(), 1);
    harness_->place({sx + 2.0 * settled["withinM"].get<double>(), sy + 0.30, sh});
    before = command->live_poses_reported();
    for (int loop = 0; loop < settled["readEveryLoops"].get<int>(); ++loop) {
        command->warmup();
        harness_->t += f["loopS"].get<double>();
    }
    EXPECT_EQ(command->live_poses_reported(), before + 1) << "a moved pose is reported";
    command->end(true);
}

// only a route that may start its run and keeps the robot's own pose is planned
// from where the robot rests: one that resets odometry, and one a Setlist
// reaches after another route, plan from the authored start alone, however
// long the robot rests off it.
TEST_F(FirstPlanSourceTest, ARouteThatResetsOrCannotBeFirstPlansFromItsStartAlone) {
    const json f = fixture();
    const json& route = f["route"];
    const double sx = route["start"][0], sy = route["start"][1], sh = route["start"][2];
    for (const bool resets : {true, false}) {
        auto composer = tempo::Composer::start_at(sx, sy, sh);
        composer.origin_alliance(tempo::Alliance::Neutral);
        composer.reset_odometry(resets);
        composer.to(route["to"][0].get<double>(), route["to"][1].get<double>());
        auto definition = tempo::detail::ComposerAccess::freeze(composer);
        auto command = harness_->standalone([definition] {
            auto runtime = tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
            tempo::detail::ComposerAccess::robot_planning(*runtime, 0.0015);
            return runtime;
        });
        if (!resets) command->set_reset(false);
        harness_->place({sx, sy + 0.30, sh});
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        command->warmup();
        command->settle_warmup();
        while (!command->warm_progress().ready) {
            ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "the warm-up lands";
            command->warmup();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        for (int loop = 0; loop < 150; ++loop) {
            command->warmup();
            harness_->t += 0.02;
        }
        EXPECT_EQ(command->live_plans_asked(), 0) << (resets ? "resets odometry" : "cannot be first");
        EXPECT_EQ(command->warm_progress().plans_asked, 1);
        command->end(true);
    }
}

}  // namespace
