// a route's warm-up says, while the robot is disabled, which of its plans
// found no route: one line a planning group, once however long the warm-up
// goes on, in the words and cases of tests/fixtures/api/noRouteWarning.json,
// which Java and Python read too.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "setlist_harness.h"

namespace {

using json = nlohmann::json;
using Policy = tempo::detail::OccurrenceResetPolicy;
using setlist_test::Harness;
using tempo::detail::RouteCommandCore;
using tempo::detail::WarmSelection;

json fixture() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/noRouteWarning.json");
    EXPECT_TRUE(file.good()) << "tests/fixtures/api/noRouteWarning.json is missing";
    return json::parse(file);
}

// the lines of `console` that report a plan with no route, in print order.
std::vector<std::string> reported(const std::string& console) {
    std::vector<std::string> lines;
    std::istringstream in(console);
    for (std::string line; std::getline(in, line);) {
        if (line.find("no path was found") != std::string::npos) lines.push_back(line);
    }
    return lines;
}

class NoRouteWarningTest : public ::testing::Test {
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

    // warm `command` on the loop for `seconds`, and return what it printed.
    static std::string warm_for(RouteCommandCore& command, double seconds) {
        return setlist_test::capture_stderr([&] {
            const auto until = std::chrono::steady_clock::now() +
                               std::chrono::duration<double>(seconds);
            while (std::chrono::steady_clock::now() < until) {
                command.warmup();
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
    }

    // warm `command` until it has printed `want` lines, or is ready where it
    // is to print none, and return the lines.
    static std::vector<std::string> warm_until(RouteCommandCore& command, std::size_t want,
                                               const std::string& name) {
        std::vector<std::string> lines;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        while (lines.size() < want || (want == 0 && !command.warm_progress().ready)) {
            EXPECT_LT(std::chrono::steady_clock::now(), deadline) << name << ": the warm-up lands";
            if (std::chrono::steady_clock::now() >= deadline) break;
            for (std::string& line : reported(warm_for(command, 0.05))) {
                lines.push_back(std::move(line));
            }
        }
        return lines;
    }

    // the fixture's route with the legs of case `c`, as a standalone command.
    std::unique_ptr<RouteCommandCore> command_for(const json& f, const json& c) {
        const json& route = f["route"];
        const double sx = route["start"][0], sy = route["start"][1], sh = route["start"][2];
        auto composer = tempo::Composer::start_at(sx, sy, sh);
        composer.origin_alliance(tempo::Alliance::Neutral);
        composer.avoid(tempo::Region::rectangle(route["avoid"][0].get<double>(),
                                                route["avoid"][1].get<double>(),
                                                route["avoid"][2].get<double>(),
                                                route["avoid"][3].get<double>()));
        for (const json& leg : c["legs"]) {
            composer.to(leg["to"][0].get<double>(), leg["to"][1].get<double>());
            composer.arrival(leg["stop"].get<bool>() ? tempo::Arrival::Stop()
                                                     : tempo::Arrival::Through());
        }
        auto definition = tempo::detail::ComposerAccess::freeze(composer);
        auto command = harness_->standalone([definition] {
            auto runtime = tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
            tempo::detail::ComposerAccess::robot_planning(*runtime, 0.0015);
            return runtime;
        });
        command->set_name(f["auto"].get<std::string>());
        harness_->place({sx, sy, sh});
        return command;
    }

    static std::vector<std::string> sorted(std::vector<std::string> lines) {
        std::sort(lines.begin(), lines.end());
        return lines;
    }

    std::unique_ptr<Harness> harness_;
};

TEST_F(NoRouteWarningTest, TheWarmUpSaysOnceWhichPlansFoundNoRoute) {
    const json f = fixture();
    for (const json& c : f["cases"]) {
        const std::string name = c["name"];
        auto command = command_for(f, c);
        const std::vector<std::string> want = sorted(c["lines"].get<std::vector<std::string>>());
        EXPECT_EQ(sorted(warm_until(*command, want.size(), name)), want) << name;
        // long enough for the warm-up to ask for a failed first plan again
        EXPECT_TRUE(reported(warm_for(*command, 1.3)).empty())
            << name << ": a line was printed again";
        // a runtime built afresh says it again, once
        command->drop_warmup();
        EXPECT_EQ(sorted(warm_until(*command, want.size(), name)), want)
            << name << ": built afresh";
    }
}

TEST_F(NoRouteWarningTest, ARunAskingAheadOfTheRoutesStartReadsAndPrintsNothing) {
    const json f = fixture();
    for (const json& c : f["cases"]) {
        if (c["name"] != f["enabledCase"]) continue;
        const std::string name = c["name"];
        auto command = command_for(f, c);
        // a running Setlist asks ahead for a later route on its enabled loops
        command->waits_for_builds_for_testing(false);
        int asked = 0;
        const std::string enabled = setlist_test::capture_stderr([&] {
            const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
            while (std::chrono::steady_clock::now() < until) {
                asked += command->plan_ahead_of_start() ? 1 : 0;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
        ASSERT_GT(asked, 0) << name << ": the run asked ahead for the route";
        ASSERT_TRUE(command->holds_warmup()) << name << ": a runtime was built ahead";
        EXPECT_TRUE(reported(enabled).empty()) << name << ": printed on an enabled loop";
        // each group is given once a runtime, so the lines the disabled
        // warm-up now prints were not read before
        const std::vector<std::string> want = sorted(c["lines"].get<std::vector<std::string>>());
        ASSERT_FALSE(want.empty());
        EXPECT_EQ(sorted(warm_until(*command, want.size(), name)), want) << name;
    }
}

}  // namespace
