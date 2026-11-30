// rotation_target and aim_target authoring: argument refusals and the
// differential-drivetrain freeze refusals read tests/fixtures/api/rotationMessages.json,
// as the Java and Python suites do; each aim_target form's aim in the route JSON;
// and overload resolution for live targets written as lambdas.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

#include "test_access.h"
#include "tempo/Tempo.h"
#include "tempo/TempoConfig.h"
#include "internal/ComposerAccess.h"
#include "geometry.h"

namespace {

using tempo::Composer;
using tempo::Condition;
using nlohmann::json;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

constexpr const char* kPack = R"toml(
[meta]
name = "Open"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"

[[field.zones]]
id = "shootingZone"
type = "rectangle"
minM = [6.0, 1.0]
maxM = [9.0, 7.0]

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [8.0, 4.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

const json& messages() {
    static const json table = [] {
        std::ifstream file(std::string(TEMPO_REPO_ROOT)
                           + "/tests/fixtures/api/rotationMessages.json");
        EXPECT_TRUE(file.good()) << "tests/fixtures/api/rotationMessages.json is missing";
        return json::parse(file);
    }();
    return table;
}

/// the fixture message `group.name` with each `{key}` replaced by its value.
std::string message(const std::string& group, const std::string& name,
                    std::initializer_list<std::pair<std::string, std::string>> values = {}) {
    std::string text = messages().at(group).at(name).at("message").get<std::string>();
    for (const auto& [key, value] : values) {
        const std::string slot = "{" + key + "}";
        for (auto at = text.find(slot); at != std::string::npos; at = text.find(slot)) {
            text.replace(at, slot.size(), value);
        }
    }
    return text;
}

template <typename Error, typename F>
void expect_refusal(F&& call, const std::string& expected) {
    try {
        call();
        FAIL() << "accepted; expected: " << expected;
    } catch (const Error& error) {
        EXPECT_EQ(std::string(error.what()), expected);
    }
}

class RotationTargetsTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.3;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }

    static Composer leg() { return Composer::start_at(2.0, 4.0, 0.0).to(12.0, 4.0); }

    /// the first leg's `aims` in the route JSON the core receives.
    static json aims_of(Composer route) {
        auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
        const json segments =
            json::parse(*tempo::TempoAutoTestAccess::route_json(*runtime))["segments"];
        return segments[0].contains("aims") ? segments[0]["aims"] : json::array();
    }

    static tempo::Control tank() {
        return tempo::ControlTestAccess::of_base(tempo::Control::Base::Differential, 0.0, 0.6);
    }
};

TEST_F(RotationTargetsTest, TheErrorKindsAreTheOnesTheFixtureNames) {
    EXPECT_EQ(messages().at("errorKinds").at("argument").at("cpp"), "std::invalid_argument");
    EXPECT_EQ(messages().at("errorKinds").at("state").at("cpp"), "std::logic_error");
    for (const auto& [name, entry] : messages().at("authoring").items()) {
        EXPECT_EQ(entry.at("error"), "argument") << name;
    }
    for (const auto& [name, entry] : messages().at("freeze").items()) {
        EXPECT_EQ(entry.at("error"), "state") << name;
    }
}

TEST_F(RotationTargetsTest, ARotationTargetRefusesAPositionOffTheLeg) {
    for (const auto& [value, spelled] : std::initializer_list<std::pair<double, std::string>>{
             {1.5, "1.5"}, {-0.25, "-0.25"}, {2.0, "2.0"}, {kNaN, "NaN"}}) {
        expect_refusal<std::invalid_argument>(
            [value] { leg().rotation_target(value, 1.0); },
            message("authoring", "targetPosition", {{"value", spelled}}));
    }
}

TEST_F(RotationTargetsTest, ARotationTargetRefusesANonFiniteHeading) {
    for (const auto& [value, spelled] : std::initializer_list<std::pair<double, std::string>>{
             {kNaN, "NaN"}, {kInf, "Infinity"}, {-kInf, "-Infinity"}}) {
        expect_refusal<std::invalid_argument>(
            [value] { leg().rotation_target(0.5, value); },
            message("authoring", "targetHeading", {{"value", spelled}}));
    }
}

TEST_F(RotationTargetsTest, ATurnRateMustBePositiveAndFinite) {
    for (const auto& [value, spelled] : std::initializer_list<std::pair<double, std::string>>{
             {0.0, "0.0"}, {-1.0, "-1.0"}, {kInf, "Infinity"}, {kNaN, "NaN"}}) {
        const std::string expected = message("authoring", "turnRate", {{"value", spelled}});
        expect_refusal<std::invalid_argument>(
            [value] { leg().rotation_target(0.5, 1.0, value); }, expected);
        expect_refusal<std::invalid_argument>(
            [value] { leg().aim_target(Translation2d{8.0, 4.0}, value); }, expected);
        expect_refusal<std::invalid_argument>(
            [value] { leg().aim_target(0.5, Translation2d{8.0, 4.0}, value); }, expected);
        expect_refusal<std::invalid_argument>(
            [value] { leg().aim_target(0.2, 0.6, Translation2d{8.0, 4.0}, value); }, expected);
        expect_refusal<std::invalid_argument>(
            [value] { leg().aim_target(Condition::always(), Translation2d{8.0, 4.0}, value); },
            expected);
    }
}

TEST_F(RotationTargetsTest, RotationTargetsStackAsKeyframes) {
    auto route = leg().rotation_target(0.25, 1.0).rotation_target(0.75, -1.0, 2.0);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
    const auto& keyframes = runtime->segments_view()[0].rotation.keyframes;
    ASSERT_EQ(keyframes.size(), 2u);
    EXPECT_EQ(keyframes[0], (tempo::detail::HeadingSpec::Keyframe{0.25, 1.0, std::nullopt}));
    EXPECT_EQ(keyframes[1], (tempo::detail::HeadingSpec::Keyframe{0.75, -1.0, 2.0}));
    EXPECT_TRUE(runtime->segments_view()[0].aims.empty());
}

TEST_F(RotationTargetsTest, AnAimPositionIsAFractionOfTheLeg) {
    const Translation2d hub{8.0, 4.0};
    expect_refusal<std::invalid_argument>(
        [&] { leg().aim_target(1.5, hub); },
        message("authoring", "aimPosition", {{"value", "1.5"}}));
    expect_refusal<std::invalid_argument>(
        [&] { leg().aim_target(-0.25, 0.5, hub); },
        message("authoring", "aimPosition", {{"value", "-0.25"}}));
    expect_refusal<std::invalid_argument>(
        [&] { leg().aim_target(0.25, 1.5, hub); },
        message("authoring", "aimPosition", {{"value", "1.5"}}));
    expect_refusal<std::invalid_argument>(
        [&] { leg().aim_target(kNaN, hub); },
        message("authoring", "aimPosition", {{"value", "NaN"}}));
}

TEST_F(RotationTargetsTest, AnAimWindowStartsBeforeItEnds) {
    const Translation2d hub{8.0, 4.0};
    expect_refusal<std::invalid_argument>(
        [&] { leg().aim_target(0.6, 0.4, hub); },
        message("authoring", "aimWindow", {{"from", "0.6"}, {"to", "0.4"}}));
    expect_refusal<std::invalid_argument>(
        [&] { leg().aim_target(0.5, 0.5, hub); },
        message("authoring", "aimWindow", {{"from", "0.5"}, {"to", "0.5"}}));
}

TEST_F(RotationTargetsTest, ConditionsThatTimeACommandCannotStartAnAim) {
    const Translation2d hub{8.0, 4.0};
    const json& rejected =
        messages().at("authoring").at("aimCondition").at("rejected").at("cpp");
    const std::vector<Condition> conditions{Condition::progress(0.5), Condition::remaining(1.0),
                                            Condition::match_time(3.0)};
    ASSERT_EQ(rejected.size(), conditions.size());
    for (std::size_t i = 0; i < conditions.size(); ++i) {
        expect_refusal<std::invalid_argument>(
            [&] { leg().aim_target(conditions[i], hub); },
            message("authoring", "aimCondition", {{"kind", rejected[i].get<std::string>()}}));
    }
}

TEST_F(RotationTargetsTest, EachAimTargetFormSerializesItsAim) {
    const Translation2d hub{8.0, 6.0};
    const Pose2d hub_pose{8.0, 6.0, 1.0};
    const std::function<std::optional<Translation2d>()> live_point = [] {
        return std::optional<Translation2d>(Translation2d{1.0, 1.0});
    };
    const std::function<std::optional<double>()> live_heading = [] {
        return std::optional<double>(0.5);
    };
    const json point = {{"kind", "TOWARD_POINT"}, {"x", 8.0}, {"y", 6.0}};
    const auto with = [](json aim, const json& more) {
        aim.update(more);
        return aim;
    };
    const auto whole = json{{"atFraction", 0.0}};

    EXPECT_EQ(aims_of(leg().aim_target(hub)), json::array({with(point, whole)}));
    EXPECT_EQ(aims_of(leg().aim_target(hub_pose)), json::array({with(point, whole)}));
    EXPECT_EQ(aims_of(leg().aim_target(live_point)),
              json::array({with({{"kind", "TOWARD_SUPPLIER"}}, whole)}));
    EXPECT_EQ(aims_of(leg().aim_target(live_heading)),
              json::array({with({{"kind", "SUPPLIED_HEADING"}}, whole)}));
    EXPECT_EQ(aims_of(leg().aim_target(hub, 3.0)),
              json::array({with(point, {{"atFraction", 0.0}, {"turnRateRadS", 3.0}})}));

    EXPECT_EQ(aims_of(leg().aim_target(0.4, hub)),
              json::array({with(point, {{"atFraction", 0.4}})}));
    EXPECT_EQ(aims_of(leg().aim_target(0.4, live_heading, 2.0)),
              json::array({json{{"kind", "SUPPLIED_HEADING"}, {"atFraction", 0.4},
                                {"turnRateRadS", 2.0}}}));

    EXPECT_EQ(aims_of(leg().aim_target(0.2, 0.7, hub)),
              json::array({with(point, {{"atFraction", 0.2}, {"untilFraction", 0.7}})}));
    EXPECT_EQ(aims_of(leg().aim_target(0.2, 0.7, hub_pose, 1.5)),
              json::array({with(point, {{"atFraction", 0.2}, {"untilFraction", 0.7},
                                        {"turnRateRadS", 1.5}})}));
    EXPECT_EQ(aims_of(leg().aim_target(0.2, 1.0, hub)),
              json::array({with(point, {{"atFraction", 0.2}})}))
        << "a window to 1 runs to the end of the leg and carries no untilFraction";

    EXPECT_EQ(aims_of(leg().aim_target(Condition::entered("shootingZone"), hub)),
              json::array({with(point, {{"conditionKind", "ENTERED"},
                                        {"conditionName", "shootingZone"}})}));
    EXPECT_EQ(aims_of(leg().aim_target(Condition::always(), live_point, 4.0)),
              json::array({json{{"kind", "TOWARD_SUPPLIER"}, {"conditionKind", "ALWAYS"},
                                {"turnRateRadS", 4.0}}}));
}

TEST_F(RotationTargetsTest, AWholeLegAimReplacesTheWaypointHeadingAndAnEarlierWholeLegAim) {
    auto route = Composer::start_at(2.0, 4.0, 0.0)
                     .to(12.0, 4.0, 1.0)
                     .aim_target(Translation2d{1.0, 1.0})
                     .aim_target(0.5, Translation2d{2.0, 2.0})
                     .aim_target(Translation2d{3.0, 3.0});
    auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
    const auto& segment = runtime->segments_view()[0];
    EXPECT_TRUE(segment.rotation.keyframes.empty());
    ASSERT_EQ(segment.aims.size(), 2u);
    EXPECT_DOUBLE_EQ(segment.aims[0].point()->x_m, 2.0);
    EXPECT_DOUBLE_EQ(segment.aims[1].point()->x_m, 3.0);
}

TEST_F(RotationTargetsTest, LambdasPickTheirLiveTargetByWhatTheyReturn) {
    const auto kind_of = [](Composer route) {
        return aims_of(std::move(route))[0].at("kind").get<std::string>();
    };
    EXPECT_EQ(kind_of(leg().aim_target([] { return Translation2d{1.0, 2.0}; })), "TOWARD_SUPPLIER");
    EXPECT_EQ(kind_of(leg().aim_target([] { return std::optional<Translation2d>(); })),
              "TOWARD_SUPPLIER");
    EXPECT_EQ(kind_of(leg().aim_target([] { return 0.5; })), "SUPPLIED_HEADING");
    EXPECT_EQ(kind_of(leg().aim_target([] { return std::optional<double>(0.5); })),
              "SUPPLIED_HEADING");
    EXPECT_EQ(kind_of(leg().aim_target(0.3, [] { return 0.5; })), "SUPPLIED_HEADING");
    EXPECT_EQ(kind_of(leg().aim_target(0.3, 0.6, [] { return Translation2d{1.0, 2.0}; }, 2.0)),
              "TOWARD_SUPPLIER");
    EXPECT_EQ(kind_of(leg().aim_target(Condition::always(), [] { return 0.5; }, 2.0)),
              "SUPPLIED_HEADING");
    EXPECT_EQ(kind_of(leg().aim_target([] { return Translation2d{1.0, 2.0}; }, 2.0)),
              "TOWARD_SUPPLIER");
}

TEST_F(RotationTargetsTest, AnEmptyLiveTargetIsRefused) {
    EXPECT_THROW(leg().aim_target(std::function<std::optional<Translation2d>()>{}),
                 std::invalid_argument);
    EXPECT_THROW(leg().aim_target(0.5, std::function<std::optional<double>()>{}),
                 std::invalid_argument);
}

TEST_F(RotationTargetsTest, ADifferentialLegRefusesARotationTargetAtFreeze) {
    auto route = Composer::start_at(2.0, 4.0, 0.0);
    route.to(6.0, 4.0).to(12.0, 4.0).control(tank()).rotation_target(0.5, 1.0);
    expect_refusal<std::logic_error>(
        [&] { (void)tempo::detail::ComposerAccess::new_runtime(route); },
        message("freeze", "tankRotationTarget", {{"leg", "2"}}));
}

TEST_F(RotationTargetsTest, ADifferentialLegRefusesAnAimTargetAtFreeze) {
    auto route = Composer::start_at(2.0, 4.0, 0.0);
    route.control(tank()).to(6.0, 4.0).aim_target(0.2, 0.6, Translation2d{8.0, 1.0});
    expect_refusal<std::logic_error>(
        [&] { (void)tempo::detail::ComposerAccess::new_runtime(route); },
        message("freeze", "tankAimTarget", {{"leg", "1"}}));
}

TEST_F(RotationTargetsTest, ARotationTargetIsNamedBeforeAnAimTargetOnOneLeg) {
    auto route = Composer::start_at(2.0, 4.0, 0.0);
    route.control(tank()).to(6.0, 4.0).aim_target(Translation2d{8.0, 1.0}).rotation_target(0.5, 1.0);
    expect_refusal<std::logic_error>(
        [&] { (void)tempo::detail::ComposerAccess::new_runtime(route); },
        message("freeze", "tankRotationTarget", {{"leg", "1"}}));
}

TEST_F(RotationTargetsTest, ADifferentialRobotRefusesAnAimOnAStandardControlLeg) {
    tempo::Tempo::reset_for_testing();
    const auto side = tempo::TankSideConfigs{}.motor(tempo::DcMotor::kraken_x60_foc()).ratio(8.45)
                          .motor_count(2).wheel_radius(0.0762).stator_current_limit(60.0);
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    tempo::Tempo::configure(
        tempo::TempoConfig{}
            .with_tank(tempo::TankConfigs{}.left(side).right(side).top_speed(5.5).track_width(0.6))
            .with_mass(55.0)
            .with_footprint(tempo::RobotFootprint::circle(0.3))
            .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints::defaults()))
            .with_pid(8.0, 6.0));
    auto aimed = Composer::start_at(2.0, 4.0, 0.0);
    aimed.to(6.0, 4.0).aim_target(Translation2d{8.0, 1.0});
    expect_refusal<std::logic_error>(
        [&] { (void)tempo::detail::ComposerAccess::new_runtime(aimed); },
        message("freeze", "tankAimTarget", {{"leg", "1"}}));

    // a waypoint heading stays allowed where the robot stops.
    auto headed = Composer::start_at(2.0, 4.0, 0.0);
    headed.to(6.0, 4.0, 0.0).arrival(tempo::Arrival::Stop()).to(Pose2d{10.0, 4.0, 0.0});
    auto runtime = tempo::detail::ComposerAccess::new_runtime(headed);
    ASSERT_EQ(runtime->segments_view().size(), 2u);
    EXPECT_FALSE(runtime->segments_view()[0].rotation.keyframes.empty());
    EXPECT_NO_THROW(GA::tick(*runtime, Pose2d{2.0, 4.0, 0.0}, 0.0));
    EXPECT_TRUE(tempo::TempoAutoTestAccess::native_engaged(*runtime))
        << "the core accepted the route";
}

TEST_F(RotationTargetsTest, AWaypointHeadingOnADifferentialLegIsAcceptedWhereItStops) {
    auto route = Composer::start_at(2.0, 4.0, 0.0);
    route.control(tank())
        .to(6.0, 4.0, 0.0).arrival(tempo::Arrival::Stop())
        .to(9.0, 4.0, 0.0).arrival(tempo::Arrival::pause(0.5))
        .to(12.0, 4.0, 0.0);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
    EXPECT_EQ(runtime->segment_count(), 3);
    EXPECT_NO_THROW(GA::tick(*runtime, Pose2d{2.0, 4.0, 0.0}, 0.0));
    EXPECT_TRUE(tempo::TempoAutoTestAccess::native_engaged(*runtime));
}

TEST_F(RotationTargetsTest, ADifferentialLegKeepsNoWaypointHeadingItDrivesThrough) {
    // the first leg carries speed into the second, so its heading can never be met.
    auto through = Composer::start_at(2.0, 4.0, 0.0);
    through.control(tank()).to(6.0, 4.0, 0.0).to(12.0, 4.0, 0.0);
    expect_refusal<std::logic_error>(
        [&] { (void)tempo::detail::ComposerAccess::new_runtime(through); },
        message("freeze", "tankWaypointHeading", {{"leg", "1"}}));

    // a pose target is a waypoint heading too.
    auto posed = Composer::start_at(2.0, 4.0, 0.0);
    posed.control(tank()).to(6.0, 4.0).to(Pose2d{9.0, 4.0, 0.0}).to(12.0, 4.0);
    expect_refusal<std::logic_error>(
        [&] { (void)tempo::detail::ComposerAccess::new_runtime(posed); },
        message("freeze", "tankWaypointHeading", {{"leg", "2"}}));

    // a holonomic leg in the same place keeps its heading.
    auto holonomic = Composer::start_at(2.0, 4.0, 0.0);
    holonomic.to(6.0, 4.0, 1.0).to(12.0, 4.0, 0.0);
    EXPECT_NO_THROW((void)tempo::detail::ComposerAccess::new_runtime(holonomic));
}

// the leg after an arrive_with leg always starts from a stop, so the
// arrive_with leg keeps its waypoint heading.
TEST_F(RotationTargetsTest, ATankWaypointHeadingOnAnArriveWithLegIsAccepted) {
    int align = 0;
    auto route = Composer::start_at(2.0, 4.0, 0.0);
    route.control(tank()).to(6.0, 4.0, 0.0).arrive_with(&align).to(12.0, 4.0);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
    EXPECT_EQ(runtime->segment_count(), 2);
    EXPECT_FALSE(runtime->segments_view()[0].rotation.keyframes.empty());
    const json segments =
        json::parse(*tempo::TempoAutoTestAccess::route_json(*runtime))["segments"];
    EXPECT_TRUE(segments[0].contains("arriveWith"));
}

TEST_F(RotationTargetsTest, ARotationTargetIsNamedBeforeAWaypointHeadingOnATankLeg) {
    auto route = Composer::start_at(2.0, 4.0, 0.0);
    route.control(tank()).to(6.0, 4.0, 0.0).rotation_target(0.5, 1.0).to(12.0, 4.0);
    expect_refusal<std::logic_error>(
        [&] { (void)tempo::detail::ComposerAccess::new_runtime(route); },
        message("freeze", "tankRotationTarget", {{"leg", "1"}}));
}

TEST_F(RotationTargetsTest, PositionIsCheckedBeforeHeadingAndHeadingBeforeRate) {
    expect_refusal<std::invalid_argument>(
        [] { leg().rotation_target(1.5, kNaN, -1.0); },
        message("authoring", "targetPosition", {{"value", "1.5"}}));
    expect_refusal<std::invalid_argument>(
        [] { leg().rotation_target(0.5, kNaN, -1.0); },
        message("authoring", "targetHeading", {{"value", "NaN"}}));
    // an empty live target is named only after the position it would arm at.
    expect_refusal<std::invalid_argument>(
        [] { leg().aim_target(1.5, std::function<std::optional<double>()>{}, -1.0); },
        message("authoring", "aimPosition", {{"value", "1.5"}}));
    expect_refusal<std::invalid_argument>(
        [] { leg().aim_target(0.6, 0.4, std::function<std::optional<Translation2d>()>{}); },
        message("authoring", "aimWindow", {{"from", "0.6"}, {"to", "0.4"}}));
}

}  // namespace
