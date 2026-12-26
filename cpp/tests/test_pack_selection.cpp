#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>
#include "tempo/Tempo.h"
#include "internal/FieldPrebake.h"
#include "internal/LiveConfig.h"
#include "internal/PackSelection.h"
#include "geometry.h"

namespace {
struct SelectionDirectory {
    std::filesystem::path previous = std::filesystem::current_path();
    std::filesystem::path root = std::filesystem::temp_directory_path() /
        ("tempo-pack-selection-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    SelectionDirectory() { std::filesystem::create_directories(root); }
    ~SelectionDirectory() {
        tempo::Tempo::reset_for_testing();
        std::filesystem::current_path(previous);
        std::filesystem::remove_all(root);
    }
};

TEST(PackSelection, SharedSelectionMatrix) {
    std::ifstream input(std::filesystem::path(TEMPO_REPO_ROOT) / "tests/fixtures/api/packSelection.json");
    const auto fixture = nlohmann::json::parse(input);
    SelectionDirectory temporary;
    const auto default_width = tempo::Tempo::bundled_game_pack().field_width_m();
    const auto named_width = tempo::GamePack::bundled(tempo::GamePacks::all()[0].id).field_width_m();
    int index = 0;
    for (const auto& c : fixture.at("cases")) {
        SCOPED_TRACE(c.at("name").get<std::string>());
        tempo::Tempo::reset_for_testing();
        const auto project = temporary.root / std::to_string(index++);
        const auto directory = project / "src/main/deploy/tempo";
        std::filesystem::create_directories(directory);
        for (const auto& [name, kind] : c.at("files").items()) {
            // the fixture's names are UTF-8, which a narrow string is not on Windows
            const auto path = directory / std::filesystem::path(std::u8string(name.begin(), name.end()));
            if (kind == "directory") std::filesystem::create_directory(path);
            else std::ofstream(path) << (kind == "valid" ? fixture.at("pack").get<std::string>() : "not = [valid");
        }
        std::filesystem::current_path(project);
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.1;
        const auto explicit_pack = c.at("explicit").get<std::string>();
        if (explicit_pack == "enum") config.bundled_pack = tempo::GamePacks::all()[0].id;
        if (explicit_pack == "custom") config.selected_game_pack = std::make_shared<tempo::GamePack>(tempo::GamePack::from_toml(fixture.at("customPack").get<std::string>()));
        if (explicit_pack == "installed") tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(fixture.at("customPack").get<std::string>()));
        if (explicit_pack == "none") {
            std::vector<std::string> warnings;
            try {
                tempo::detail::load_active_pack(
                    project / "src/main/deploy",
                    [&warnings](const std::string& warning) { warnings.push_back(warning); });
            } catch (const std::runtime_error&) {
                // the refusal is compared below
            }
            const auto expected = c.at("warning").is_null()
                ? std::vector<std::string>{}
                : std::vector<std::string>{c.at("warning").get<std::string>()};
            EXPECT_EQ(warnings, expected);
        }
        if (!c.at("error").is_null()) {
            try {
                tempo::Tempo::configure(config);
                FAIL() << "selection should fail";
            } catch (const std::runtime_error& error) {
                if (c.at("error") != "parse") EXPECT_EQ(error.what(), c.at("error").get<std::string>());
            }
        } else {
            tempo::Tempo::configure(config);
            const auto expected = c.at("expected").get<std::string>();
            EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(), expected == "deploy" ? 6.0 : expected == "custom" ? 7.0 : expected == "named" ? named_width : default_width);
        }
    }
}

TEST(PackSelection, RegisteredIdsSelectTheirOwnResources) {
    for (const auto& entry : tempo::GamePacks::all()) {
        auto by_enum = tempo::GamePack::bundled(entry.id);
        auto by_id = tempo::GamePack::bundled(entry.pack_id);
        EXPECT_EQ(tempo::GamePacks::from_id(entry.pack_id), entry.id);
        EXPECT_DOUBLE_EQ(by_enum.field_width_m(), by_id.field_width_m());
        EXPECT_DOUBLE_EQ(by_enum.field_length_m(), by_id.field_length_m());
    }
    EXPECT_THROW(tempo::GamePack::bundled("../unknown"), std::invalid_argument);
}

// a WPILib pose goes to Tempo as it is, so the pack uses the origin of that WPILib:
// the field center with +X toward blue from 2027 beta 1 on, the blue corner before it.
TEST(PackSelection, TheBundledPacksUseThePoseOriginOfTheirWpilib) {
    for (const auto& entry : tempo::GamePacks::all()) {
        EXPECT_EQ(tempo::GamePack::bundled(entry.id).is_rotationally_symmetric(), TEMPO_PACK_CENTER != 0)
            << entry.pack_id;
    }
    EXPECT_EQ(tempo::Tempo::bundled_game_pack().is_rotationally_symmetric(), TEMPO_PACK_CENTER != 0);
    // the middle of the blue hub, 4.63 m from the blue wall
    const auto pack = tempo::GamePack::bundled(tempo::GamePacks::kRebuilt2026);
    const Translation2d center{3.643, 0.0};
    const Translation2d corner{4.6275, 4.0345};
    EXPECT_EQ(pack.point_in_obstacle(center, tempo::Alliance::Blue), TEMPO_PACK_CENTER != 0);
    EXPECT_EQ(pack.point_in_obstacle(corner, tempo::Alliance::Blue), TEMPO_PACK_CENTER == 0);
}

class ConfigGamePack : public ::testing::Test {
protected:
    static constexpr auto kShipped = tempo::GamePacks::kCrescendo2024;

    void TearDown() override {
        tempo::detail::set_prebake_field_for_testing({});
        tempo::Tempo::reset_for_testing();
    }

    static std::string fixture_text(const char* key) {
        std::ifstream input(std::filesystem::path(TEMPO_REPO_ROOT) / "tests/fixtures/api/packSelection.json");
        return nlohmann::json::parse(input).at(key).get<std::string>();
    }
    static tempo::GamePack six_wide() { return tempo::GamePack::from_toml(fixture_text("pack")); }
    static tempo::GamePack seven_wide() { return tempo::GamePack::from_toml(fixture_text("customPack")); }
    static tempo::TempoConfig robot() {
        return tempo::TempoConfig{}
            .with_mecanum(tempo::MecanumConfigs{})
            .with_footprint(tempo::RobotFootprint::circle(0.1))
            .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints{}));
    }
    static tempo::detail::RobotConfig read(const tempo::TempoConfig& config) {
        return tempo::detail::resolve(config);
    }
    static double shipped_width() { return tempo::GamePack::bundled(kShipped).field_width_m(); }
};

TEST_F(ConfigGamePack, AShippedPackIsLoadedWhenTheConfigIsInstalled) {
    const auto config = robot().with_game_pack(kShipped);
    EXPECT_EQ(kShipped, read(config).bundled_pack);
    EXPECT_EQ(read(config).selected_game_pack, nullptr) << "a shipped pack is loaded on configure";
    EXPECT_FALSE(tempo::Tempo::is_ready());
    tempo::Tempo::configure(config);
    EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(), shipped_width());
}

TEST_F(ConfigGamePack, ALoadedPackIsOneTempoOwnsOnceConfigured) {
    std::weak_ptr<tempo::GamePack> owner;
    {
        const auto config = robot().with_game_pack(seven_wide());
        const auto resolved = read(config);
        ASSERT_NE(resolved.selected_game_pack, nullptr);
        EXPECT_FALSE(resolved.bundled_pack.has_value());
        owner = resolved.selected_game_pack;
        tempo::Tempo::configure(config);
        EXPECT_EQ(&tempo::Tempo::pack(), resolved.selected_game_pack.get());
    }
    EXPECT_FALSE(owner.expired());
    EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(), 7.0);
}

TEST_F(ConfigGamePack, ThePackMeansTheSameFirstMiddleAndLast) {
    const auto plain = read(robot());
    const auto limits = tempo::LimitsConfigs::of(tempo::TrajectoryConstraints{});
    const auto outline = tempo::RobotFootprint::circle(0.1);
    for (const auto& config :
         {read(tempo::TempoConfig{}.with_game_pack(kShipped).with_mecanum(tempo::MecanumConfigs{})
                   .with_footprint(outline).with_limits(limits)),
          read(tempo::TempoConfig{}.with_mecanum(tempo::MecanumConfigs{}).with_footprint(outline)
                   .with_game_pack(kShipped).with_limits(limits)),
          read(robot().with_game_pack(kShipped))}) {
        EXPECT_EQ(kShipped, config.bundled_pack);
        EXPECT_EQ(config.selected_game_pack, nullptr);
        EXPECT_TRUE(tempo::detail::same_route_inputs(plain, config));
    }
    for (const auto& config :
         {read(tempo::TempoConfig{}.with_game_pack(seven_wide()).with_mecanum(tempo::MecanumConfigs{})
                   .with_footprint(outline).with_limits(limits)),
          read(tempo::TempoConfig{}.with_mecanum(tempo::MecanumConfigs{}).with_footprint(outline)
                   .with_game_pack(seven_wide()).with_limits(limits)),
          read(robot().with_game_pack(seven_wide()))}) {
        ASSERT_NE(config.selected_game_pack, nullptr);
        EXPECT_FALSE(config.bundled_pack.has_value());
        EXPECT_DOUBLE_EQ(config.selected_game_pack->field_width_m(), 7.0);
        EXPECT_TRUE(tempo::detail::same_route_inputs(plain, config));
    }
}

TEST_F(ConfigGamePack, TheLastPackGivenWinsInEveryMix) {
    const auto shipped_then_loaded =
        read(robot().with_game_pack(kShipped).with_game_pack(seven_wide()));
    EXPECT_FALSE(shipped_then_loaded.bundled_pack.has_value());
    ASSERT_NE(shipped_then_loaded.selected_game_pack, nullptr);
    EXPECT_DOUBLE_EQ(shipped_then_loaded.selected_game_pack->field_width_m(), 7.0);

    const auto loaded_then_shipped =
        read(robot().with_game_pack(seven_wide()).with_game_pack(kShipped));
    EXPECT_EQ(kShipped, loaded_then_shipped.bundled_pack);
    EXPECT_EQ(loaded_then_shipped.selected_game_pack, nullptr);

    const auto shipped_twice =
        read(robot().with_game_pack(tempo::GamePacks::kRebuilt2026).with_game_pack(kShipped));
    EXPECT_EQ(kShipped, shipped_twice.bundled_pack);

    const auto loaded_twice = read(robot().with_game_pack(seven_wide()).with_game_pack(six_wide()));
    ASSERT_NE(loaded_twice.selected_game_pack, nullptr);
    EXPECT_DOUBLE_EQ(loaded_twice.selected_game_pack->field_width_m(), 6.0);
}

TEST_F(ConfigGamePack, AnEmptyPackIsRefusedOnItsOwnCall) {
    auto given = seven_wide();
    const auto kept = std::move(given);
    tempo::TempoConfig config = robot();
    EXPECT_THROW(config.with_game_pack(std::move(given)), std::invalid_argument);
    EXPECT_DOUBLE_EQ(kept.field_width_m(), 7.0);
    EXPECT_EQ(read(config).selected_game_pack, nullptr) << "the refused call changed nothing";
}

TEST_F(ConfigGamePack, APackAloneNeedsADrivetrain) {
    const auto refused = [](const tempo::TempoConfig& config) {
        try {
            (void)tempo::detail::resolve(config);
            ADD_FAILURE() << "a config with no drivetrain was accepted";
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find("needs one drivetrain"), std::string::npos)
                << error.what();
        }
    };
    refused(tempo::TempoConfig{}.with_game_pack(kShipped));
    refused(tempo::TempoConfig{}.with_game_pack(seven_wide()));
    refused(tempo::TempoConfig{}
                .with_footprint(tempo::RobotFootprint::circle(0.1))
                .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints{}))
                .with_game_pack(kShipped));
}

TEST_F(ConfigGamePack, ACopyChangedLaterKeepsThePack) {
    const auto supply = [] { return 0.2; };
    const auto shipped = robot().with_game_pack(kShipped);
    const auto changed = [](tempo::TempoConfig copy, auto&& change) {
        change(copy);
        return copy;
    };
    const auto tolerance = [](tempo::TempoConfig& c) { c.with_tolerance(0.2, 0.1); };
    const auto margin = [](tempo::TempoConfig& c) { c.with_obstacle_margin(0.2); };
    const auto live_margin = [&](tempo::TempoConfig& c) { c.with_obstacle_margin(supply); };
    const auto live_tolerance = [&](tempo::TempoConfig& c) { c.with_tolerance(supply, supply); };
    const auto rebuilt = [](const tempo::detail::RobotConfig& config) {
        return config.live->build(config.live->settings->sample());
    };
    for (const auto& derived :
         {read(changed(shipped, tolerance)), read(changed(shipped, margin)),
          read(changed(shipped, live_margin)), read(changed(shipped, live_tolerance))}) {
        EXPECT_EQ(kShipped, derived.bundled_pack);
        EXPECT_EQ(derived.selected_game_pack, nullptr);
    }
    EXPECT_EQ(kShipped, rebuilt(read(changed(shipped, live_margin))).bundled_pack);

    const auto loaded = robot().with_game_pack(seven_wide());
    const auto pack = read(loaded).selected_game_pack;
    for (const auto& derived :
         {read(changed(loaded, tolerance)), read(changed(loaded, margin)),
          read(changed(loaded, live_margin)), read(changed(loaded, live_tolerance))}) {
        EXPECT_EQ(derived.selected_game_pack, pack);
        EXPECT_FALSE(derived.bundled_pack.has_value());
    }
    EXPECT_EQ(rebuilt(read(changed(loaded, live_margin))).selected_game_pack, pack);
}

TEST_F(ConfigGamePack, ALiveRebuildKeepsTheActivePack) {
    double margin = 0.2;
    const auto config = robot().with_game_pack(seven_wide())
                            .with_obstacle_margin([&margin] { return margin; });
    tempo::Tempo::configure(config);
    const tempo::GamePack* const active = &tempo::Tempo::pack();
    margin = 0.3;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_DOUBLE_EQ(tempo::Tempo::config().obstacle_margin_m, 0.3);
    EXPECT_EQ(&tempo::Tempo::pack(), active);
    EXPECT_EQ(tempo::Tempo::config().selected_game_pack.get(), active);
}

TEST_F(ConfigGamePack, AConfigAppliedAgainKeepsTheActivePack) {
    const auto shipped = robot().with_game_pack(kShipped);
    tempo::Tempo::configure(shipped);
    const tempo::GamePack* const parsed = &tempo::Tempo::pack();
    tempo::Tempo::configure(shipped);
    EXPECT_EQ(&tempo::Tempo::pack(), parsed);

    tempo::Tempo::reset_for_testing();
    tempo::Tempo::configure(robot().with_game_pack(seven_wide()));
    const tempo::GamePack* const loaded = &tempo::Tempo::pack();
    tempo::Tempo::configure(robot().with_game_pack(seven_wide()));
    EXPECT_EQ(&tempo::Tempo::pack(), loaded) << "the same TOML keeps what was built on it";
}

TEST_F(ConfigGamePack, APackReplacedAndAppliedAgainStaysOpen) {
    const auto first = robot().with_game_pack(seven_wide());
    const auto second = robot().with_game_pack(six_wide());
    const auto first_pack = read(first).selected_game_pack;
    const auto second_pack = read(second).selected_game_pack;
    tempo::Tempo::configure(first);
    tempo::Tempo::configure(second);
    EXPECT_DOUBLE_EQ(first_pack->field_width_m(), 7.0)
        << "the config shares ownership of the pack it holds";

    tempo::Tempo::configure(first);
    EXPECT_EQ(&tempo::Tempo::pack(), first_pack.get());
    EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(), 7.0);
    EXPECT_DOUBLE_EQ(second_pack->field_width_m(), 6.0);

    tempo::Tempo::configure(second);
    EXPECT_EQ(&tempo::Tempo::pack(), second_pack.get());
    EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(), 6.0);
}

TEST_F(ConfigGamePack, ALoadedPackAppliedTwiceInARowIsReused) {
    const auto config = robot().with_game_pack(seven_wide());
    tempo::Tempo::configure(config);
    tempo::Tempo::configure(config);
    EXPECT_EQ(&tempo::Tempo::pack(), read(config).selected_game_pack.get());
    EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(), 7.0);
}

TEST_F(ConfigGamePack, TheFieldBakesOnThePackInTheConfig) {
    std::vector<void*> baked;
    tempo::detail::set_prebake_field_for_testing(
        [&baked](void* pack, uint8_t, double, const double*, uint32_t, uint8_t, uint64_t) -> int32_t {
            baked.push_back(pack);
            return 0;
        });
    tempo::Tempo::configure(robot().with_game_pack(seven_wide()));
    void* const handle = tempo::Tempo::pack().handle();
    EXPECT_EQ(baked, (std::vector<void*>{handle, handle})) << "once for each alliance";
}

TEST_F(ConfigGamePack, APackInTheConfigWinsOverTheTestSeam) {
    tempo::Tempo::use_game_pack_for_testing(six_wide());
    tempo::Tempo::configure(robot().with_game_pack(seven_wide()));
    EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(), 7.0);
    tempo::Tempo::configure(robot().with_game_pack(kShipped));
    EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(), shipped_width());
    tempo::Tempo::configure(robot());
    EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(), 6.0)
        << "a config with no pack reads the seam";
}

TEST_F(ConfigGamePack, WithNoPackTempoUsesTheSeamThenDeployThenTheBundledPack) {
    SelectionDirectory temporary;
    const auto config = robot();
    const auto deployed = temporary.root / "deployed";
    std::filesystem::create_directories(deployed / "src/main/deploy/tempo");
    std::ofstream(deployed / "src/main/deploy/tempo/game.toml") << fixture_text("customPack");
    std::filesystem::current_path(deployed);

    tempo::Tempo::use_game_pack_for_testing(six_wide());
    tempo::Tempo::configure(config);
    EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(), 6.0);

    tempo::Tempo::reset_for_testing();
    tempo::Tempo::configure(config);
    EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(), 7.0);

    tempo::Tempo::reset_for_testing();
    const auto empty = temporary.root / "empty";
    std::filesystem::create_directories(empty);
    std::filesystem::current_path(empty);
    tempo::Tempo::configure(config);
    EXPECT_DOUBLE_EQ(tempo::Tempo::pack().field_width_m(),
                     tempo::Tempo::bundled_game_pack().field_width_m());
}
}  // namespace
