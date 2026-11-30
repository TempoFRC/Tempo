// the optional `is_red_alliance` argument of `Tempo::configure`: every form
// that takes it, what a later configure without it reads, its refusals, and a
// route build on a helper thread reading the check it captured. The overloads
// of `tempo::wpi::configure` compile against each season's WPILib headers in
// wpilib_configure_probe.cpp.

#include <gtest/gtest.h>

#include <cstddef>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>

#include "geometry.h"
#include "internal/AllianceSource.h"
#include "internal/BuildInputs.h"
#include "internal/ComposerAccess.h"
#include "setlist_harness.h"
#include "tempo/Facade.h"
#include "tempo/TempoConfig.h"

namespace {

using tempo::Alliance;
using tempo::Tempo;
using tempo::detail::AllianceCheck;
using tempo::detail::live_alliance;

bool answers_red() { return true; }
bool answers_blue() { return false; }

struct NotACheck {};

static_assert(std::is_constructible_v<AllianceCheck, bool (&)()>);
static_assert(std::is_constructible_v<AllianceCheck, bool (*)()>);
static_assert(std::is_constructible_v<AllianceCheck, std::function<bool()>>);
static_assert(std::is_constructible_v<AllianceCheck, std::function<bool()>&>);
static_assert(std::is_constructible_v<AllianceCheck, std::nullptr_t>);
// `{}` and `{this}` in the check's position belong to the requirements.
static_assert(!std::is_default_constructible_v<AllianceCheck>);
static_assert(!std::is_constructible_v<AllianceCheck, NotACheck*>);
static_assert(!std::is_constructible_v<AllianceCheck, tempo::GamePack>);

tempo::detail::RobotConfig plain_config() {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.4;
    return config;
}

tempo::GamePack pack() { return tempo::GamePack::from_toml(setlist_test::kPack); }

tempo::detail::RobotConfig packed_config() {
    tempo::detail::RobotConfig config = plain_config();
    config.selected_game_pack = std::make_shared<tempo::GamePack>(pack());
    return config;
}

void configure_drive(const tempo::detail::RobotConfig& config) {
    Tempo::configure([] { return Pose2d{}; }, [](const Pose2d&) {},
                     &tempo_test::no_measured_speeds, [](const ChassisSpeeds&) {}, config);
}

template <class Check>
void configure_drive(const tempo::detail::RobotConfig& config, Check&& is_red_alliance) {
    Tempo::configure([] { return Pose2d{}; }, [](const Pose2d&) {},
                     &tempo_test::no_measured_speeds, [](const ChassisSpeeds&) {}, config,
                     std::forward<Check>(is_red_alliance));
}

// whether a route authored for `origin` runs mirrored.
bool mirrors(Alliance origin) {
    auto route = tempo::Composer::start_at(2.0, 10.0, 0.0)
                     .origin_alliance(origin)
                     .to(Translation2d{10.0, 10.0});
    auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
    (void)GA::runtime_start_pose(*runtime);
    return runtime->is_flipped();
}

// the alliance a build on a helper thread reads from `inputs`.
Alliance read_on_helper(std::shared_ptr<const tempo::detail::BuildInputs> inputs) {
    Alliance answer = Alliance::Neutral;
    std::thread helper([&] {
        tempo::detail::BuildScope scope(std::move(inputs));
        answer = live_alliance();
    });
    helper.join();
    return answer;
}

class ConfigureAlliance : public ::testing::Test {
protected:
    // a fallback no check answers, so a read of it is unmistakable.
    static void use_neutral_fallback() {
        tempo::detail::alliance_fallback([] { return Alliance::Neutral; });
    }

    void TearDown() override { Tempo::reset_for_testing(); }
};

TEST_F(ConfigureAlliance, TrueIsRedAndFalseIsBlueEachTimeItIsRead) {
    bool red = true;
    Tempo::configure(plain_config(), [&red] { return red; });
    EXPECT_EQ(live_alliance(), Alliance::Red);
    red = false;
    EXPECT_EQ(live_alliance(), Alliance::Blue);
}

TEST_F(ConfigureAlliance, ItNeedsNoOtherSetupOnTheCoreConfigure) {
    EXPECT_FALSE(tempo::detail::alliance_fallback());
    Tempo::configure(plain_config(), [] { return true; });
    EXPECT_EQ(live_alliance(), Alliance::Red);
}

TEST_F(ConfigureAlliance, TheConfigOnlyFormReadsTheFallback) {
    use_neutral_fallback();
    Tempo::configure(plain_config());
    EXPECT_EQ(live_alliance(), Alliance::Neutral);
}

TEST_F(ConfigureAlliance, TheConfigAndCheckFormReadsTheCheck) {
    use_neutral_fallback();
    Tempo::configure(plain_config(), answers_red);
    EXPECT_EQ(live_alliance(), Alliance::Red);
}

TEST_F(ConfigureAlliance, AConfigWithAPackReadsTheCheckOrTheFallback) {
    use_neutral_fallback();
    Tempo::configure(packed_config(), answers_red);
    EXPECT_EQ(live_alliance(), Alliance::Red);
    Tempo::configure(packed_config());
    EXPECT_EQ(live_alliance(), Alliance::Neutral);
}

TEST_F(ConfigureAlliance, TheDrivetrainFormsReadTheCheckOrTheFallback) {
    use_neutral_fallback();
    Tempo::use_game_pack_for_testing(pack());
    configure_drive(plain_config(), answers_red);
    EXPECT_EQ(live_alliance(), Alliance::Red);
    configure_drive(plain_config());
    EXPECT_EQ(live_alliance(), Alliance::Neutral);
}

TEST_F(ConfigureAlliance, AFunctionAPointerALambdaAndAStdFunctionAreChecks) {
    Tempo::configure(plain_config(), answers_red);
    EXPECT_EQ(live_alliance(), Alliance::Red);

    bool (*const pointer)() = answers_blue;
    Tempo::configure(plain_config(), pointer);
    EXPECT_EQ(live_alliance(), Alliance::Blue);

    bool red = true;
    Tempo::configure(plain_config(), [&red] { return red; });
    EXPECT_EQ(live_alliance(), Alliance::Red);

    std::function<bool()> function = answers_blue;
    Tempo::configure(plain_config(), function);
    EXPECT_EQ(live_alliance(), Alliance::Blue);
    EXPECT_TRUE(function) << "an lvalue check is copied";

    Tempo::configure(plain_config(), std::function<bool()>(answers_red));
    EXPECT_EQ(live_alliance(), Alliance::Red);
}

TEST_F(ConfigureAlliance, ASecondConfigureWithoutOneReadsTheFallbackAgain) {
    use_neutral_fallback();
    Tempo::configure(plain_config(), answers_red);
    EXPECT_EQ(live_alliance(), Alliance::Red);
    Tempo::configure(plain_config());
    EXPECT_EQ(live_alliance(), Alliance::Neutral);

    Tempo::configure(plain_config(), answers_red);
    Tempo::configure(packed_config());
    EXPECT_EQ(live_alliance(), Alliance::Neutral);

    Tempo::configure(plain_config(), answers_red);
    configure_drive(plain_config());
    EXPECT_EQ(live_alliance(), Alliance::Neutral);
}

TEST_F(ConfigureAlliance, WithNoFallbackASecondConfigureAnswersBlue) {
    Tempo::configure(plain_config(), answers_red);
    Tempo::configure(plain_config());
    EXPECT_EQ(live_alliance(), Alliance::Blue);
}

TEST_F(ConfigureAlliance, ALiveConfigRebuildKeepsIt) {
    double speed = 3.0;
    const auto config =
        tempo::TempoConfig{}
            .with_mecanum(tempo::MecanumConfigs{})
            .with_footprint(tempo::RobotFootprint::circle(0.2))
            .with_limits(tempo::LimitsConfigs{}.max_velocity([&] { return speed; }).max_acceleration(4.0))
            .with_game_pack(pack());
    Tempo::configure(config, answers_red);
    speed = 2.5;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(Tempo::config().constraints.max_velocity_mps, 2.5);
    EXPECT_EQ(live_alliance(), Alliance::Red);
}

TEST_F(ConfigureAlliance, ATestsSourceAnswersFirst) {
    Tempo::configure(plain_config(), answers_red);
    tempo::detail::alliance_source_for_testing([] { return Alliance::Blue; });
    EXPECT_EQ(live_alliance(), Alliance::Blue);
}

TEST_F(ConfigureAlliance, ARouteMirrorsWhenTheCheckIsOnTheOtherAlliance) {
    Tempo::configure(packed_config(), answers_red);
    EXPECT_TRUE(mirrors(Alliance::Blue));
    EXPECT_FALSE(mirrors(Alliance::Red));
    EXPECT_FALSE(mirrors(Alliance::Neutral));

    Tempo::configure(packed_config(), answers_blue);
    EXPECT_FALSE(mirrors(Alliance::Blue));
    EXPECT_TRUE(mirrors(Alliance::Red));
    EXPECT_FALSE(mirrors(Alliance::Neutral));
}

TEST_F(ConfigureAlliance, AnEmptyCheckIsRefusedBeforeAnythingIsInstalled) {
    bool (*const null_pointer)() = nullptr;
    const std::function<bool()> empty;

    EXPECT_THROW(Tempo::configure(plain_config(), null_pointer), std::invalid_argument);
    EXPECT_THROW(Tempo::configure(plain_config(), empty), std::invalid_argument);
    EXPECT_THROW(Tempo::configure(plain_config(), nullptr), std::invalid_argument);
    EXPECT_THROW(Tempo::configure(packed_config(), null_pointer), std::invalid_argument);
    EXPECT_THROW(Tempo::configure(packed_config(), empty), std::invalid_argument);
    EXPECT_THROW(Tempo::configure(packed_config(), nullptr), std::invalid_argument);
    EXPECT_THROW(configure_drive(plain_config(), null_pointer), std::invalid_argument);
    EXPECT_THROW(configure_drive(plain_config(), empty), std::invalid_argument);
    EXPECT_THROW(configure_drive(plain_config(), nullptr), std::invalid_argument);

    EXPECT_FALSE(Tempo::is_ready());
}

TEST_F(ConfigureAlliance, ARefusedCheckLeavesTheInstalledSetupInPlace) {
    tempo::detail::RobotConfig installed = packed_config();
    installed.robot_radius_m = 0.55;
    Tempo::configure(installed, answers_red);

    const std::function<bool()> empty;
    EXPECT_THROW(Tempo::configure(plain_config(), empty), std::invalid_argument);
    EXPECT_THROW(Tempo::configure(packed_config(), empty), std::invalid_argument);
    EXPECT_THROW(configure_drive(plain_config(), empty), std::invalid_argument);

    EXPECT_EQ(Tempo::config().robot_radius_m, 0.55);
    EXPECT_EQ(live_alliance(), Alliance::Red);
}

TEST_F(ConfigureAlliance, TheRefusalNamesTheArgument) {
    try {
        Tempo::configure(plain_config(), std::function<bool()>{});
        FAIL() << "an empty check was accepted";
    } catch (const std::invalid_argument& refused) {
        EXPECT_NE(std::string(refused.what()).find("is_red_alliance"), std::string::npos)
            << refused.what();
    }
}

TEST_F(ConfigureAlliance, AnEmptyDrivetrainCallbackStillInstallsNothing) {
    const std::function<Pose2d()> no_pose;
    EXPECT_THROW(Tempo::configure(no_pose, [](const Pose2d&) {}, &tempo_test::no_measured_speeds,
                                  [](const ChassisSpeeds&) {}, plain_config(), answers_red),
                 std::invalid_argument);
    EXPECT_FALSE(Tempo::is_ready());
}

TEST_F(ConfigureAlliance, AHelperBuildKeepsTheCheckItStartedWith) {
    use_neutral_fallback();
    Tempo::configure(packed_config(), answers_red);
    const auto inputs = tempo::detail::capture_build_inputs();

    Tempo::configure(packed_config(), answers_blue);
    EXPECT_EQ(live_alliance(), Alliance::Blue);
    EXPECT_EQ(read_on_helper(inputs), Alliance::Red);

    Tempo::configure(packed_config());
    EXPECT_EQ(live_alliance(), Alliance::Neutral);
    EXPECT_EQ(read_on_helper(inputs), Alliance::Red);
}

TEST_F(ConfigureAlliance, AHelperBuildStartedWithoutOneKeepsTheFallback) {
    use_neutral_fallback();
    Tempo::configure(packed_config());
    const auto inputs = tempo::detail::capture_build_inputs();

    Tempo::configure(packed_config(), answers_red);
    EXPECT_EQ(live_alliance(), Alliance::Red);
    EXPECT_EQ(read_on_helper(inputs), Alliance::Neutral);
}

TEST_F(ConfigureAlliance, ANestedCaptureKeepsTheBuildsCheck) {
    Tempo::configure(packed_config(), answers_red);
    const auto outer = tempo::detail::capture_build_inputs();
    Tempo::configure(packed_config(), answers_blue);

    std::shared_ptr<const tempo::detail::BuildInputs> nested;
    {
        tempo::detail::BuildScope scope(outer);
        nested = tempo::detail::capture_build_inputs();
    }
    EXPECT_EQ(read_on_helper(nested), Alliance::Red);
}

}  // namespace
