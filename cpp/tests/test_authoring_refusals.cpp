#include <gtest/gtest.h>
#include <fstream>
#include <typeinfo>
#include "tempo/Tempo.h"
#include "internal/Authoring.h"
#include "internal/BuildInputs.h"
#include "internal/ComposerAccess.h"
#include "geometry.h"

namespace {
nlohmann::json fixture() {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/authoringRefusals.json");
    return nlohmann::json::parse(input);
}
}

TEST(AuthoringRefusalsTest, SharedTypesAndMessages) {
    const auto data = fixture();
    std::string text;
    for (const auto& line : data["pack"]) text += line.get<std::string>() + "\n";
    auto pack = tempo::GamePack::from_toml(text);
    for (const auto& row : data["cases"]) {
        SCOPED_TRACE(row["name"].get<std::string>());
        try {
            tempo::detail::authoring_query(row["request"], pack.handle());
            FAIL() << "query accepted a refused route";
        } catch (const std::exception& error) {
            const auto expected = data["types"][row["codes"][0].get<std::string>()]["cpp"];
            if (expected == "std::invalid_argument") {
                EXPECT_EQ(typeid(error), typeid(std::invalid_argument));
            } else {
                ASSERT_EQ(expected, "std::logic_error");
                EXPECT_EQ(typeid(error), typeid(std::logic_error));
            }
            EXPECT_EQ(error.what(), row["messages"]["cpp"].get<std::string>());
        }
    }
}

TEST(AuthoringRefusalsTest, EmptyEndFunctionClearsAnExistingCheck) {
    tempo::detail::RobotConfig config;
    tempo::Tempo::configure(config);
    auto route = tempo::Composer::start_at(1., 2., 0.).to(3., 2.)
        .end_when([] { return true; }).end_when(std::function<bool()>{});
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    EXPECT_TRUE(tempo::detail::ComposerAccess::segments(definition)[0].until.empty());
    tempo::Tempo::reset_for_testing();
}

TEST(AuthoringRefusalsTest, FreezeChecksCoordinatesAuthoredBeforeAPack) {
    const auto data = fixture();
    std::string text;
    for (const auto& line : data["pack"]) text += line.get<std::string>() + "\n";
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.5;
    for (bool bad_start : {true, false}) {
        tempo::Tempo::reset_for_testing();
        auto inputs = std::make_shared<tempo::detail::BuildInputs>();
        inputs->config = std::make_shared<tempo::detail::RobotConfig>(config);
        auto route = [&] {
            tempo::detail::BuildScope scope(inputs);
            return tempo::Composer::start_at(bad_start ? 25. : 1., 1., 0.).to(25., 2.);
        }();
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(text));
        tempo::Tempo::configure(config);
        try {
            tempo::detail::ComposerAccess::freeze(route);
            FAIL() << "freeze accepted an off-field coordinate";
        } catch (const std::invalid_argument& error) {
            EXPECT_EQ(std::string(error.what()).find(std::string("route ")
                + (bad_start ? "start pose" : "target") + " x = 25.0 m"), 0u);
        }
        EXPECT_FALSE(route.is_frozen());
    }
    tempo::Tempo::reset_for_testing();
}

TEST(AuthoringRefusalsTest, ARouteAuthoredBeforeTheConfigIsAppliedThrowsNamingApply) {
    tempo::Tempo::reset_for_testing();
    const std::string expected =
        "[Tempo] no config is applied yet; call Tempo::configure(...) first";
    for (const auto& read : {std::function<void()>([] { tempo::Composer::start_at(1., 1., 0.); }),
                             std::function<void()>([] { tempo::Tempo::to(2., 1.); }),
                             std::function<void()>([] { tempo::Tempo::config(); }),
                             std::function<void()>([] { tempo::Tempo::pack(); })}) {
        try {
            read();
            FAIL() << "a read answered with no config";
        } catch (const std::logic_error& error) {
            EXPECT_EQ(error.what(), expected);
        }
    }
}
