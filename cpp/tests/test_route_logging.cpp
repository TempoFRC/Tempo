// what a route command hands the logging consumers `tempo::TempoLogging`
// installed: nothing without them, the per-loop items every loop, the path
// only when the core's plan key says another plan stands, the core's events as
// they happen, and the state when it changes. The logging surface is checked
// against tests/fixtures/api/logging.json, which Java and Python read too.
// Mirrors Java RouteLoggingTest and TempoLoggingTest.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include "console_capture.h"

#include <cmath>
#include <fstream>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "internal/ConsoleSettings.h"
#include "internal/RouteLog.h"
#include "setlist_harness.h"
#include "tempo/TempoLogging.h"
#include "geometry.h"

namespace {

using Phase = tempo::TempoAuto::Phase;
using Policy = tempo::detail::OccurrenceResetPolicy;
using setlist_test::Harness;
using tempo::TempoLogging;
using tempo::detail::RouteCommandCore;

constexpr const char* kPack = R"toml(
[meta]
name = "RouteLogging"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
[[field.obstacles]]
id = "pillar"
type = "rectangle"
minM = [9.0, 1.0]
maxM = [10.0, 2.0]
alliance = "neutral"
[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

nlohmann::json table() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/logging.json");
    return nlohmann::json::parse(file);
}

/// every value a sink was given, in order, as key and text.
class RecordingSink final : public tempo::TempoLogSink {
public:
    struct Entry {
        std::string key;
        std::string value;
        std::size_t poses = 0;
    };
    std::vector<Entry> entries;

    void number(const std::string& key, double value) override {
        entries.push_back({key, std::to_string(value)});
    }
    void text(const std::string& key, const std::string& value) override {
        entries.push_back({key, value});
    }
    void flag(const std::string& key, bool value) override {
        entries.push_back({key, value ? "true" : "false"});
    }

    std::vector<std::string> keys() const {
        std::vector<std::string> out;
        for (const Entry& entry : entries) {
            if (std::find(out.begin(), out.end(), entry.key) == out.end()) out.push_back(entry.key);
        }
        return out;
    }
    const Entry* last(const std::string& key) const {
        for (auto it = entries.rbegin(); it != entries.rend(); ++it) {
            if (it->key == key) return &*it;
        }
        return nullptr;
    }

private:
    void pose(const std::string& key, const tempo::detail::Pose2d&) override {
        entries.push_back({key, "", 1});
    }
    void poses(const std::string& key, const std::vector<tempo::detail::Pose2d>& value) override {
        entries.push_back({key, "", value.size()});
    }
};

std::string camel(TempoLogging::Item item) {
    static const char* names[] = {
        "pose", "plannedPose", "path", "target", "error", "speeds", "plannedSpeeds",
        "replans", "connects", "giveUps", "commands", "rotationEvents", "arrivals",
        "warnings", "state", "zones", "timing", "prePlan", "calibration",
    };
    return names[static_cast<int>(item)];
}

class TempoLoggingTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.4;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>();
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    /// a standalone route command over `route`, named "Rig".
    std::unique_ptr<RouteCommandCore> command(tempo::Composer& route) {
        auto definition = tempo::detail::ComposerAccess::freeze(route);
        auto core = h().standalone([definition] {
            return tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
        });
        core->set_name("Rig");
        return core;
    }

    /// up to `count` loops of a started route command, as the scheduler runs it directly.
    void loops(RouteCommandCore& command, int count) {
        h().scheduler.direct = true;
        for (int i = 0; i < count && !command.is_finished(); ++i) {
            h().scheduler.begin_loop();
            command.execute();
            h().scheduler.loop();
            h().advance();
        }
        h().scheduler.direct = false;
    }

    static tempo::Composer straight() {
        auto route = tempo::Composer::start_at(2, 10, 0).reset_odometry(true);
        route.to(16.0, 10.0);
        return route;
    }

    std::unique_ptr<Harness> harness_;
};

TEST_F(TempoLoggingTest, TheItemsAndNamesAreTheFixtures) {
    const auto fixture = table();
    ASSERT_EQ(fixture.at("items").size(), static_cast<std::size_t>(TempoLogging::kItems));
    for (int i = 0; i < TempoLogging::kItems; ++i) {
        EXPECT_EQ(fixture.at("items")[i].at("name").get<std::string>(),
                  camel(static_cast<TempoLogging::Item>(i)));
    }
    auto names = [&fixture](const char* key) {
        return fixture.at(key).get<std::vector<std::string>>();
    };
    std::vector<std::string> reasons;
    for (int i = 0; i < 5; ++i) {
        reasons.emplace_back(tempo::to_string(static_cast<tempo::TempoReplan::Reason>(i)));
    }
    EXPECT_EQ(reasons, names("replanReasons"));
    std::vector<std::string> causes;
    for (int i = 0; i < 5; ++i) {
        causes.emplace_back(tempo::to_string(static_cast<tempo::TempoGiveUp::Cause>(i)));
    }
    EXPECT_EQ(causes, names("giveUpCauses"));
    std::vector<std::string> codes;
    for (int i = 0; i < 12; ++i) {
        codes.emplace_back(tempo::to_string(static_cast<tempo::TempoWarning::Code>(i)));
    }
    EXPECT_EQ(codes, names("warningCodes"));
    EXPECT_EQ(std::vector<std::string>{std::string(
                  tempo::to_string(tempo::TempoRotationEvent::Kind::Aim))},
              names("rotationKinds"));
    std::vector<std::string> kinds;
    for (int i = 0; i < 5; ++i) {
        kinds.emplace_back(tempo::to_string(static_cast<tempo::TempoZone::Kind>(i)));
    }
    EXPECT_EQ(kinds, names("zoneKinds"));
    std::vector<std::string> phases;
    for (int i = 0; i <= static_cast<int>(Phase::HandedOff); ++i) {
        phases.emplace_back(tempo::to_string(static_cast<Phase>(i)));
    }
    EXPECT_EQ(phases, names("phases"));
    EXPECT_EQ(fixture.at("frameLength").get<uint32_t>(), tempo::detail::RouteLog::kFrameLen);
    EXPECT_EQ(fixture.at("eventLength").get<uint32_t>(), tempo::detail::RouteLog::kEventLen);
}

TEST_F(TempoLoggingTest, EverythingWritesTheFixturesKeysForEveryItem) {
    auto sink = std::make_shared<RecordingSink>();
    TempoLogging::everything("Auto/Tempo/", sink).apply();
    const auto wiring = tempo::detail::active_log_wiring();
    EXPECT_EQ(wiring->mask, (1u << TempoLogging::kItems) - 1);
    const auto& c = wiring->consumers;
    const Pose2d pose{1, 2, 0.5};
    const std::vector<std::function<void()>> feed = {
        [&] { c.pose(pose); },
        [&] { c.planned_pose(pose); },
        [&] { c.path({pose, pose}); },
        [&] { c.target(pose); },
        [&] { c.error({0.1, 0.2, 0.3}); },
        [&] { c.speeds({1, 2, 3}); },
        [&] { c.planned_speeds({1, 2, 3}); },
        [&] { c.replans({0, tempo::TempoReplan::Reason::OffPath, true, 0.4}); },
        [&] {
            tempo::TempoConnect connect;
            connect.step = 1;
            GA::from(connect) = pose;
            GA::to(connect) = pose;
            c.connects(connect);
        },
        [&] {
            tempo::TempoGiveUp give_up;
            give_up.cause = tempo::TempoGiveUp::Cause::Timeout;
            GA::pose(give_up) = pose;
            c.give_ups(give_up);
        },
        [&] { c.commands({"Intake", 0}); },
        [&] { c.rotation_events({0, tempo::TempoRotationEvent::Kind::Aim, 0, 1.0}); },
        [&] { c.arrivals({0, true, 0.01, 0.02}); },
        [&] { c.warnings({tempo::TempoWarning::Code::Coast, "line"}); },
        [&] { c.state({"Auto", 0, 1, Phase::Driving}); },
        [&] {
            tempo::TempoZone zone;
            zone.kind = tempo::TempoZone::Kind::Obstacle;
            zone.name = "hub";
            GA::outline(zone) = {{0, 0}, {1, 0}};
            c.zones({zone});
        },
        [&] { c.timing({0.001, 0.002, 1, 0.0}); },
        [&] { c.pre_plan({"Auto", true, 3, 3}); },
        [&] {
            tempo::TempoCalibrationResult result;
            result.routine = "rotation";
            c.calibration(result);
        },
    };
    const auto fixture = table();
    for (int i = 0; i < TempoLogging::kItems; ++i) {
        sink->entries.clear();
        feed[i]();
        std::vector<std::string> expected;
        for (const auto& key : fixture.at("items")[i].at("keys")) {
            std::string name = key[0].get<std::string>();
            const auto at = name.find("<i>");
            if (at != std::string::npos) name.replace(at, 3, "0");
            expected.push_back("Auto/Tempo/" + name);
        }
        std::vector<std::string> keys = sink->keys();
        std::sort(expected.begin(), expected.end());
        std::sort(keys.begin(), keys.end());
        EXPECT_EQ(keys, expected) << camel(static_cast<TempoLogging::Item>(i));
    }
}

TEST_F(TempoLoggingTest, AnItemGivenTwoConsumersRunsBothAndExceptKeepsItOffTheSink) {
    std::vector<std::string> calls;
    auto sink = std::make_shared<RecordingSink>();
    TempoLogging::everything("P", sink)
        .except({TempoLogging::Item::Pose})
        .pose([&calls](const Pose2d&) { calls.push_back("first"); })
        .pose([&calls](const Pose2d&) { calls.push_back("second"); })
        .apply();
    tempo::detail::active_log_wiring()->consumers.pose(Pose2d{});
    EXPECT_EQ(calls, (std::vector<std::string>{"first", "second"}));
    EXPECT_TRUE(sink->entries.empty());
    TempoLogging::off();
    EXPECT_EQ(tempo::detail::active_log_wiring()->mask, 0u);
    EXPECT_THROW(TempoLogging::everything("P", nullptr), std::invalid_argument);
}

TEST_F(TempoLoggingTest, DroppedEventsAreSaidOnceInAFewSecondsAsTheirCountGrows) {
    auto log = tempo::detail::RouteLog::for_testing();
    ::tempo::testing::capture_stderr();
    for (long long count : {0LL, 3LL, 3LL, 5LL, 5LL}) log->note_dropped(count);
    const std::string printed = ::tempo::testing::captured_stderr();
    std::size_t lines = 0;
    for (std::size_t at = printed.find("[Tempo] logging dropped"); at != std::string::npos;
         at = printed.find("[Tempo] logging dropped", at + 1)) {
        ++lines;
    }
    EXPECT_EQ(lines, 1u) << printed;
    EXPECT_NE(printed.find("dropped 3 events"), std::string::npos) << printed;
    EXPECT_EQ(log->dropped(), 5);
}

TEST_F(TempoLoggingTest, WithNothingAppliedTheCoreLogsNothing) {
    std::vector<Pose2d> seen;
    TempoLogging::pose([&seen](const Pose2d& p) { seen.push_back(p); }).apply();
    TempoLogging::off();
    auto route = straight();
    auto rig = command(route);
    h().place({2, 10, 0});
    rig->initialize();
    loops(*rig, 30);
    EXPECT_TRUE(seen.empty());
    double frame[20];
    const int read = tempo::detail::ComposerAccess::read_log(*rig->runtime(), 0.5, frame, 20,
                                                             nullptr, 0, nullptr, 0);
    EXPECT_EQ(read, 0);
    for (int i = 1; i < 20; ++i) EXPECT_TRUE(std::isnan(frame[i])) << "slot " << i;
    rig->end(true);
}

TEST_F(TempoLoggingTest, PerLoopItemsArriveEveryLoopAndThePathOnlyWhenThePlanChanges) {
    int poses = 0;
    int speeds = 0;
    int planned = 0;
    std::vector<std::vector<Pose2d>> paths;
    TempoLogging::pose([&poses](const Pose2d&) { ++poses; })
        .speeds([&speeds](const ChassisSpeeds&) { ++speeds; })
        .planned_pose([&planned](const Pose2d&) { ++planned; })
        .path([&paths](const std::vector<Pose2d>& p) { paths.push_back(p); })
        .apply();
    auto route = straight();
    auto rig = command(route);
    h().place({2, 10, 0});
    rig->initialize();
    loops(*rig, 60);
    EXPECT_EQ(poses, 60);
    EXPECT_EQ(speeds, 60);
    EXPECT_GE(planned, 55) << "the planned pose arrives while the leg drives";
    ASSERT_EQ(paths.size(), 1u) << "one path while one plan stands";
    EXPECT_EQ(paths[0].size(), 250u);
    EXPECT_NEAR(paths[0][0].x_m, 2.0, 1e-9);
    rig->end(true);
    h().place({2, 10, 0});
    rig->initialize();
    loops(*rig, 1);
    EXPECT_EQ(paths.size(), 2u) << "a new run hands the path over again";
    rig->end(true);
}

// a run whose first loop holds the robot at rest before its plan drives hands
// the consumer zero planned speeds there, so a dashboard key never shows the
// speeds of the run cancelled before it while the state already names the new
// run.
TEST_F(TempoLoggingTest, ALoopHeldBeforeThePlanDrivesHandsOverZeroPlannedSpeeds) {
    std::vector<tempo::detail::RobotSpeeds> planned;
    std::vector<tempo::TempoState> states;
    TempoLogging::planned_speeds([&planned](const ChassisSpeeds& s) { planned.push_back(s); })
        .state([&states](const tempo::TempoState& s) { states.push_back(s); })
        .apply();
    auto cancelled_route = straight();
    auto cancelled = command(cancelled_route);
    h().place({2, 10, 0});
    cancelled->initialize();
    loops(*cancelled, 60);
    cancelled->end(true);
    ASSERT_FALSE(planned.empty());
    EXPECT_GT(std::hypot(planned.back().vx_mps, planned.back().vy_mps), 1.0)
        << "the cancelled run was planned at speed";

    setlist_test::FakeCommand spin_up;
    spin_up.name = "SpinUp";
    spin_up.finish_after = 1;
    auto route = tempo::Composer::start_at(2, 10, 0).reset_odometry(true);
    route.to(16.0, 10.0).run_before(spin_up.handle());
    auto rig = command(route);
    h().place({2, 10, 0});
    rig->initialize();
    std::size_t heard = planned.size();
    loops(*rig, 1);
    ASSERT_FALSE(states.empty());
    EXPECT_EQ(states.back().phase, Phase::PreBlocking);
    ASSERT_EQ(planned.size(), heard + 1) << "the held loop hands planned speeds over";
    EXPECT_EQ(planned.back().vx_mps, 0.0);
    EXPECT_EQ(planned.back().vy_mps, 0.0);
    EXPECT_EQ(planned.back().omega_rad_ps, 0.0);
    for (int i = 0; i < 30; ++i) {
        heard = planned.size();
        loops(*rig, 1);
        ASSERT_EQ(planned.size(), heard + 1) << "planned speeds arrive every loop";
    }
    EXPECT_EQ(states.back().phase, Phase::Driving);
    rig->end(true);
}

TEST_F(TempoLoggingTest, ALegThatEndsReportsItsArrivalAndTheStateFollowsThePhases) {
    std::vector<tempo::TempoArrival> arrivals;
    std::vector<tempo::TempoState> states;
    TempoLogging::arrivals([&arrivals](const tempo::TempoArrival& a) { arrivals.push_back(a); })
        .state([&states](const tempo::TempoState& s) { states.push_back(s); })
        .apply();
    auto route = tempo::Composer::start_at(2, 10, 0).reset_odometry(true);
    route.to(6.0, 10.0).to(6.0, 13.0);
    auto rig = command(route);
    h().place({2, 10, 0});
    rig->initialize();
    loops(*rig, 2000);
    ASSERT_FALSE(arrivals.empty());
    EXPECT_EQ(arrivals.back().leg, 1);
    EXPECT_TRUE(arrivals.back().reached);
    EXPECT_LT(arrivals.back().translation_error_m, 0.05);
    ASSERT_FALSE(states.empty());
    EXPECT_EQ(states.front(), (tempo::TempoState{"Rig", 0, 0, Phase::Driving}));
    bool second = false;
    for (std::size_t i = 0; i < states.size(); ++i) {
        second = second || states[i].waypoint == 1;
        if (i > 0) {
            EXPECT_FALSE(states[i] == states[i - 1]) << "a state is handed over once";
        }
    }
    EXPECT_TRUE(second);
    rig->end(true);
}

TEST_F(TempoLoggingTest, ARouteInterruptedMidLegEndsItsStateCancelled) {
    std::vector<tempo::TempoState> states;
    TempoLogging::state([&states](const tempo::TempoState& s) { states.push_back(s); }).apply();
    auto route = tempo::Composer::start_at(2, 10, 0).reset_odometry(true);
    route.to(14.0, 10.0);
    auto rig = command(route);
    h().place({2, 10, 0});
    rig->initialize();
    loops(*rig, 20);
    ASSERT_FALSE(states.empty());
    EXPECT_EQ(states.back().phase, Phase::Driving);
    rig->end(true);
    EXPECT_EQ(states.back(), (tempo::TempoState{"Rig", 0, 0, Phase::Cancelled}));
    const std::size_t heard = states.size();
    rig->end(true);
    EXPECT_EQ(states.size(), heard) << "a cancel is handed over once";
}

TEST_F(TempoLoggingTest, ARouteThatFinishesEndsItsStateDoneNotCancelled) {
    std::vector<tempo::TempoState> states;
    TempoLogging::state([&states](const tempo::TempoState& s) { states.push_back(s); }).apply();
    auto route = tempo::Composer::start_at(2, 10, 0).reset_odometry(true);
    route.to(6.0, 10.0);
    auto rig = command(route);
    h().place({2, 10, 0});
    rig->initialize();
    loops(*rig, 2000);
    ASSERT_TRUE(rig->is_finished());
    rig->end(false);
    ASSERT_FALSE(states.empty());
    EXPECT_EQ(states.back().phase, Phase::Done);
}

TEST_F(TempoLoggingTest, ALegThatRunsOutOfTimeGivesUp) {
    std::vector<tempo::TempoGiveUp> give_ups;
    TempoLogging::give_ups([&give_ups](const tempo::TempoGiveUp& g) { give_ups.push_back(g); })
        .apply();
    auto route = tempo::Composer::start_at(2, 10, 0).reset_odometry(true);
    route.to(16.0, 10.0).give_up_after(0.5);
    auto rig = command(route);
    h().place({2, 10, 0});
    rig->initialize();
    loops(*rig, 200);
    ASSERT_EQ(give_ups.size(), 1u);
    EXPECT_EQ(give_ups[0].cause, tempo::TempoGiveUp::Cause::Timeout);
    ASSERT_TRUE(GA::pose(give_ups[0]).has_value());
    EXPECT_FALSE(std::isnan(GA::pose(give_ups[0])->x_m));
    rig->end(true);
}

TEST_F(TempoLoggingTest, AStartedHookIsACommandEvent) {
    std::vector<tempo::TempoCommandEvent> commands;
    TempoLogging::commands([&commands](const tempo::TempoCommandEvent& e) {
        commands.push_back(e);
    }).apply();
    setlist_test::FakeCommand score;
    score.name = "Score";
    score.finish_after = 1;
    auto route = tempo::Composer::start_at(2, 10, 0).reset_odometry(true);
    route.to(6.0, 10.0).run_after(score.handle());
    auto rig = command(route);
    h().place({2, 10, 0});
    rig->initialize();
    loops(*rig, 2000);
    EXPECT_EQ(commands, (std::vector<tempo::TempoCommandEvent>{{"Score", 0}}));
    rig->end(true);
}

TEST_F(TempoLoggingTest, TheZonesAreTheLegsAndArriveOnceALeg) {
    std::vector<std::vector<tempo::TempoZone>> zones;
    TempoLogging::zones([&zones](const std::vector<tempo::TempoZone>& z) { zones.push_back(z); })
        .apply();
    auto route = straight();
    auto rig = command(route);
    h().place({2, 10, 0});
    rig->initialize();
    loops(*rig, 20);
    ASSERT_EQ(zones.size(), 1u);
    ASSERT_EQ(zones[0].size(), 1u);
    EXPECT_EQ(zones[0][0].kind, tempo::TempoZone::Kind::Obstacle);
    EXPECT_EQ(zones[0][0].name, "pillar");
    ASSERT_EQ(GA::outline(zones[0][0]).size(), 4u);
    EXPECT_EQ(GA::outline(zones[0][0])[0].x_m, 9.0);
    rig->end(true);
}

TEST_F(TempoLoggingTest, ErrorAndTimingArriveEachLoopWhileDriving) {
    int errors = 0;
    std::vector<tempo::TempoTiming> timings;
    TempoLogging::error([&errors](const tempo::Transform2d&) { ++errors; })
        .timing([&timings](const tempo::TempoTiming& t) { timings.push_back(t); })
        .apply();
    auto route = straight();
    auto rig = command(route);
    h().place({2, 10, 0});
    rig->initialize();
    loops(*rig, 30);
    EXPECT_GE(errors, 25);
    ASSERT_EQ(timings.size(), 30u);
    EXPECT_GT(timings.back().core_tick_s, 0.0);
    EXPECT_LT(timings.back().core_tick_s, 1.0);
    EXPECT_GE(timings.back().route_tick_s, timings.back().core_tick_s);
    rig->end(true);
}

TEST_F(TempoLoggingTest, EverythingThroughARouteWritesItsKeysAndLeavesTimingOut) {
    auto sink = std::make_shared<RecordingSink>();
    int timings = 0;
    TempoLogging::everything("Auto/Tempo", sink)
        .except({TempoLogging::Item::Timing})
        .timing([&timings](const tempo::TempoTiming&) { ++timings; })
        .apply();
    auto route = straight();
    auto rig = command(route);
    h().place({2, 10, 0});
    rig->initialize();
    loops(*rig, 30);
    const auto keys = sink->keys();
    for (const char* key : {"Auto/Tempo/Pose", "Auto/Tempo/PlannedPose", "Auto/Tempo/Path",
                            "Auto/Tempo/Target", "Auto/Tempo/Error/X",
                            "Auto/Tempo/Speeds/Vx", "Auto/Tempo/PlannedSpeeds/Omega",
                            "Auto/Tempo/State/Phase", "Auto/Tempo/Zones/0"}) {
        EXPECT_NE(std::find(keys.begin(), keys.end(), key), keys.end()) << key;
    }
    for (const auto& key : keys) EXPECT_EQ(key.rfind("Auto/Tempo/Timing/", 0), std::string::npos);
    EXPECT_EQ(timings, 30) << "a consumer added on top still runs";
    ASSERT_NE(sink->last("Auto/Tempo/State/Phase"), nullptr);
    EXPECT_EQ(sink->last("Auto/Tempo/State/Phase")->value, "driving");
    EXPECT_EQ(sink->last("Auto/Tempo/Zones/Names")->value, "obstacle:pillar");
    EXPECT_EQ(sink->last("Auto/Tempo/Zones/0")->poses, 5u) << "the outline is closed";
    rig->end(true);
}

TEST_F(TempoLoggingTest, ASetlistConnectingDriveIsLoggedWithItsStep) {
    std::vector<tempo::TempoConnect> connects;
    std::vector<tempo::TempoState> states;
    TempoLogging::connects([&connects](const tempo::TempoConnect& c) { connects.push_back(c); })
        .state([&states](const tempo::TempoState& s) { states.push_back(s); })
        .apply();
    auto first = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    first.to(4.0, 2.0);
    auto second = tempo::Composer::start_at(4, 4, 0).reset_odometry(true);
    second.to(6.0, 4.0);
    auto list = tempo::Setlist::named("connect");
    list.drive(first).drive(second);
    h().place({2, 2, 0});
    h().run_steps(list, 20.0);
    ASSERT_EQ(connects.size(), 1u);
    EXPECT_EQ(connects[0].step, 1);
    EXPECT_NEAR(GA::to(connects[0]).x_m, 4.0, 1e-9);
    EXPECT_NEAR(GA::to(connects[0]).y_m, 4.0, 1e-9);
    ASSERT_FALSE(states.empty());
    EXPECT_EQ(states.front().auto_name, "connect");
    EXPECT_EQ(states.front().step, 0);
    EXPECT_EQ(states.back().step, 1);
}

TEST_F(TempoLoggingTest, ThePrePlanConsumerHearsEachChangeOnceAndWarmingLogsNothingElse) {
    std::vector<tempo::TempoPrePlan> heard;
    int poses = 0;
    TempoLogging::pre_plan([&heard](const tempo::TempoPrePlan& p) { heard.push_back(p); })
        .pose([&poses](const Pose2d&) { ++poses; })
        .apply();
    auto route = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    route.to(6.0, 2.0);
    auto rig = command(route);
    h().place({2, 2, 0});
    rig->warmup_selected();
    rig->settle_warmup();
    for (int i = 0; i < 5; ++i) rig->warmup_selected();
    ASSERT_FALSE(heard.empty());
    EXPECT_EQ(heard.back(), (tempo::TempoPrePlan{"Rig", true, 1, 1}));
    for (std::size_t i = 1; i < heard.size(); ++i) {
        EXPECT_FALSE(heard[i] == heard[i - 1]) << "each change is heard once";
    }
    EXPECT_EQ(poses, 0) << "warming a route ticks nothing";
}

}  // namespace

namespace {

// a route whose second leg, planned on its own for its other limits, turns
// back on the first, a corner it cannot carry speed through, and whose limits
// exceed Speed::Full: a core warning and a line the binding prints.
tempo::Composer corner_route(double y) {
    auto route = tempo::Composer::start_at(2, y, 0).reset_odometry(true);
    route.limits(100, 100, 100).to(6.0, y).arrival(tempo::Arrival::through(0.8));
    route.limits(90, 90, 2.0).to(2.5, y);
    return route;
}

}  // namespace

TEST_F(TempoLoggingTest, ASilencedWarningPrintsNothingAndItsEventStillArrives) {
    using Code = tempo::TempoWarning::Code;
    std::vector<tempo::TempoWarning> warnings;
    TempoLogging::warnings([&warnings](const tempo::TempoWarning& w) { warnings.push_back(w); })
        .apply();
    TempoLogging::silence(Code::Arrival, true);
    TempoLogging::silence_console(true);
    EXPECT_EQ(tempo::detail::console_core_settings(),
              (nlohmann::json{{"quiet", true}, {"silenced", {"planWait", "arrival"}}}));
    auto run = [this](double y) {
        auto route = corner_route(y);
        ::tempo::testing::capture_stderr();
        auto rig = command(route);
        h().place({2, y, 0});
        rig->initialize();
        loops(*rig, 5);
        rig->end(true);
        return ::tempo::testing::captured_stderr();
    };
    const std::string quiet = run(5.0);
    TempoLogging::silence_console(false);
    TempoLogging::silence(Code::Arrival, false);
    EXPECT_EQ(quiet.find("[Tempo]"), std::string::npos) << quiet;
    bool heard = false;
    for (const auto& w : warnings) {
        heard |= w.code == Code::Arrival &&
                 w.message.find("carries no speed into leg 2") != std::string::npos;
    }
    EXPECT_TRUE(heard);
    EXPECT_EQ(tempo::detail::console_core_settings(),
              (nlohmann::json{{"quiet", false}, {"silenced", {"planWait"}}}));
    EXPECT_NE(run(12.0).find("asks for more than this drivetrain's Speed.FULL"), std::string::npos);
    TempoLogging::off();
}


namespace {

// the text of the warnings the core has queued for `runtime` at `now_s`.
std::string queued_warnings(tempo::TempoAuto& runtime, double now_s) {
    std::vector<uint8_t> text(4096, 0);
    std::vector<double> events(16 * 8, 0.0);
    tempo::detail::ComposerAccess::read_log(runtime, now_s, nullptr, 0, events.data(), 16,
                                            text.data(), static_cast<uint32_t>(text.size()));
    return std::string(text.begin(), text.end());
}

}  // namespace

// a route with no start pose, pre-planned from where the robot is parked,
// whose first leg gives up after a time and so ends its own plan: the corner
// at that leg's end turns 180 degrees from the parked pose, a start a
// Setlist's later route never drives from. The core says nothing of it until
// the route's first tick, and says it then, where the route does start from
// that pose. The same route from an authored start says it as it is built.
// Mirrors the Java aLiveStartHoldsTheFirstCornersAdviceUntilTheRouteTicks.
TEST_F(TempoLoggingTest, ALiveStartHoldsTheFirstCornersAdviceUntilTheRouteTicks) {
    using tempo::detail::ComposerAccess;
    constexpr uint32_t kWarnings = 1U << 13;
    const tempo::detail::Pose2d parked{6.0, 14.0, std::numbers::pi};

    tempo::Composer path = tempo::Tempo::to(3.0, 14.0).give_up_after(2.0).to(5.5, 14.0);
    auto live = ComposerAccess::new_replay_runtime(path);
    ASSERT_TRUE(ComposerAccess::awaits_live_start(*live));
    ComposerAccess::start_from(*live, parked);
    ComposerAccess::set_log_mask(*live, kWarnings);
    ComposerAccess::warm_step(*live);
    const std::string before = queued_warnings(*live, 0.0);
    EXPECT_EQ(before.find("carries no speed"), std::string::npos) << before;
    GA::tick(*live, parked, 0.0);
    const std::string after = queued_warnings(*live, 0.0);
    EXPECT_NE(after.find("carries no speed into leg 2"), std::string::npos) << after;

    auto authored = tempo::Composer::start_at(6.0, 14.0, std::numbers::pi);
    authored.to(3.0, 14.0).give_up_after(2.0).to(5.5, 14.0);
    auto fixed = ComposerAccess::new_replay_runtime(authored);
    ComposerAccess::set_log_mask(*fixed, kWarnings);
    ComposerAccess::warm_step(*fixed);
    const std::string built = queued_warnings(*fixed, 0.0);
    EXPECT_NE(built.find("carries no speed into leg 2"), std::string::npos) << built;
}
