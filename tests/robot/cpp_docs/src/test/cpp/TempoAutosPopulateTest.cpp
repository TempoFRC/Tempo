// `TempoAutos::populate` on the season's stock chooser of commands, under the
// real WPILib command scheduler and simulated driver station.

#include <chrono>
#include <cstdio>
#include <deque>
#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <frc/geometry/Pose2d.h>
#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/SimHooks.h>
#include <frc/smartdashboard/SendableChooser.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc2/command/CommandHelper.h>
#include <frc2/command/CommandPtr.h>
#include <frc2/command/CommandScheduler.h>
#include <frc2/command/Commands.h>
#include <frc2/command/SubsystemBase.h>
#include <gtest/gtest.h>
#include <networktables/NetworkTableInstance.h>

#include "ConsoleCapture.h"
#include "../../../../../../cpp/src/internal/AutoRegistry.h"
#include "../../../../../../cpp/src/internal/CalibrationAccess.h"
#include "../../../../../../cpp/src/internal/DirectRuns.h"
#include "../../../../../../cpp/src/internal/RouteSteps.h"
#include "../../../../../../cpp/src/wpi/internal/AutoOptions.h"
#include "../../../../../../cpp/src/wpi/internal/DirectCommandRetention.h"
#include "tempo/Setlist.h"
#include "tempo/Tempo.h"
#include "tempo/TempoAutos.h"
#include "tempo/TempoCalibration.h"
#include "tempo/wpi/Setlist.h"
#include "tempo/wpi/TempoAutos.h"

namespace {

using Chooser = frc::SendableChooser<frc2::Command*>;
using tempo::detail::AutoRegistry;
using tempo::wpi::TempoAutos;

/// fill `chooser` after robot code made `routine`, by name, its default.
void populate_with_default(Chooser& chooser, tempo::Auto& routine) {
    chooser.SetDefaultOption(AutoRegistry::name_of(&routine), nullptr);
    TempoAutos::populate(chooser);
}

class TestSubsystem final : public frc2::SubsystemBase {};

/// an auto robot code wrote itself, which has no command to list.
class LibraryAuto final : public tempo::Auto {
public:
    void schedule() override {}
    void start() override {}
    bool is_finished() const override { return false; }
    void cancel() override {}
    void warmup() override {}
};

/// runs `inner` as part of itself, the way a composition does, and also
/// requires `extra`.
class ForwardCommand final : public frc2::CommandHelper<frc2::Command, ForwardCommand> {
public:
    ForwardCommand(frc2::Command* inner, frc2::Subsystem* extra) : inner_(inner) {
        AddRequirements(inner_->GetRequirements());
        AddRequirements(extra);
    }
    void Initialize() override { inner_->Initialize(); }
    void Execute() override { inner_->Execute(); }
    bool IsFinished() override { return inner_->IsFinished(); }
    void End(bool interrupted) override { inner_->End(interrupted); }

private:
    frc2::Command* inner_;
};

/// a mechanism command that finishes after `execute_limit` executes, or never
/// when it is negative.
class MechanismCommand final : public frc2::CommandHelper<frc2::Command, MechanismCommand> {
public:
    MechanismCommand(frc2::Subsystem* requirement, int execute_limit)
        : execute_limit_(execute_limit) {
        AddRequirements(requirement);
    }
    void Initialize() override { execute_count = 0; }
    void Execute() override { ++execute_count; }
    bool IsFinished() override { return execute_limit_ >= 0 && execute_count >= execute_limit_; }
    void End(bool interrupted) override {
        if (interrupted) {
            ++interrupted_end_count;
        } else {
            ++natural_end_count;
        }
    }

    int execute_count = 0;
    int natural_end_count = 0;
    int interrupted_end_count = 0;

private:
    int execute_limit_;
};

/// a step that runs until something ends it, counting its starts and interrupts.
class CountedStep final : public frc2::CommandHelper<frc2::Command, CountedStep> {
public:
    CountedStep(int* starts, int* interrupts) : starts_(starts), interrupts_(interrupts) {}
    void Initialize() override { ++*starts_; }
    void End(bool interrupted) override {
        if (interrupted) ++*interrupts_;
    }

private:
    int* starts_;
    int* interrupts_;
};

/// the robot clock paused for a test and stepped 20 ms before each scheduler loop.
class SteppedTiming final {
public:
    SteppedTiming() { frc::sim::PauseTiming(); }
    ~SteppedTiming() { frc::sim::ResumeTiming(); }
    SteppedTiming(const SteppedTiming&) = delete;
    SteppedTiming& operator=(const SteppedTiming&) = delete;

    void run() {
        frc::sim::StepTiming(units::second_t{0.02});
        frc2::CommandScheduler::GetInstance().Run();
    }
};

/// what the scheduler's execute and finish callbacks do for the running test.
/// WPILib keeps a callback for the life of the process, so one pair is registered
/// and each test sets what it does and clears it.
struct SchedulerCallbacks {
    std::function<void(const frc2::Command&)> executed;
    std::function<void(const frc2::Command&)> finished;
};

SchedulerCallbacks& scheduler_callbacks() {
    static SchedulerCallbacks* callbacks = [] {
        auto* made = new SchedulerCallbacks();
        auto& scheduler = frc2::CommandScheduler::GetInstance();
        scheduler.OnCommandExecute([made](const frc2::Command& command) {
            if (made->executed) made->executed(command);
        });
        scheduler.OnCommandFinish([made](const frc2::Command& command) {
            if (made->finished) made->finished(command);
        });
        return made;
    }();
    return *callbacks;
}

const frc::Pose2d kOpenFloor{2_m, 2_m, 0_rad};

tempo::Composer named_route(const char* name) {
    return tempo::Composer::named(name)
        .start_at(kOpenFloor)
        .reset_odometry(true)
        .to(frc::Translation2d{3_m, 2_m});
}

/// a route the robot, whose pose never moves, cannot drive: it gives up after
/// 0.1 s and starts `recover`.
tempo::Composer stalled_route(frc2::Command* recover) {
    auto path = tempo::Composer::start_at(kOpenFloor);
    path.to(frc::Translation2d{3_m, 2_m}).give_up_after(0.1).run_on_failure(recover);
    return path;
}

class TempoAutosPopulateTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig core_config;
        core_config.constraints = {5.0, 6.0, 7.0, 0.0, 0.0};
        core_config.robot_radius_m = 0.46;
        tempo::Tempo::configure(core_config);
        auto& scheduler = frc2::CommandScheduler::GetInstance();
        scheduler.CancelAll();
        scheduler.Run();
        tempo::wpi::Setlist::reset_for_testing();
        set_enabled(true);
    }
    void TearDown() override {
        scheduler_callbacks() = {};
        output_action_ = nullptr;
        auto& scheduler = frc2::CommandScheduler::GetInstance();
        scheduler.CancelAll();
        scheduler.Run();
        tempo::wpi::Setlist::reset_for_testing();
        scheduler.Run();
        // the report of a calibration that ended is written off the robot loop;
        // reading a result waits for it, so none outlives its test.
        (void)tempo::TempoCalibration::translation().result();
        frc::sim::DriverStationSim::ResetData();
        frc::sim::DriverStationSim::NotifyNewData();
    }

    static void set_enabled(bool enabled) {
        frc::sim::DriverStationSim::SetEnabled(enabled);
        frc::sim::DriverStationSim::NotifyNewData();
    }

    /// bind `drive`, whose pose stays at `kOpenFloor`, counting what it is told.
    void bind(frc2::Subsystem* drive) {
        frc2::Requirements requirements;
        if (drive != nullptr) requirements = frc2::Requirements{drive};
        tempo::wpi::Setlist::configure(
            std::move(requirements), [] { return kOpenFloor; }, [](const frc::Pose2d&) {},
            [this](const frc::ChassisSpeeds& speeds) {
                if (output_action_) output_action_();
                if (output_throws_) throw std::runtime_error("the drivetrain output failed");
                ++commands_;
                if (speeds.vx.value() == 0.0 && speeds.vy.value() == 0.0 &&
                    speeds.omega.value() == 0.0) {
                    ++zeros_;
                }
            });
    }

    /// a chooser that outlives the test body, as `populate` asks of a robot's.
    Chooser& make_chooser() { return choosers_.emplace_back(); }

    /// publish `chooser` under this test's name.
    static std::string publish(Chooser& chooser) {
        const std::string key =
            ::testing::UnitTest::GetInstance()->current_test_info()->name();
        frc::SmartDashboard::PutData(key, &chooser);
        frc::SmartDashboard::UpdateValues();
        return key;
    }

    /// pick `name` on the chooser published under `key`, as a dashboard does.
    static void pick(const std::string& key, const std::string& name) {
        nt::NetworkTableInstance::GetDefault()
            .GetTable("SmartDashboard")
            ->GetSubTable(key)
            ->GetEntry("selected")
            .SetString(name);
        frc::SmartDashboard::UpdateValues();
    }

    static std::set<std::string> dashboard_options(const std::string& key) {
        frc::SmartDashboard::UpdateValues();
        const auto options = nt::NetworkTableInstance::GetDefault()
                                 .GetTable("SmartDashboard")
                                 ->GetSubTable(key)
                                 ->GetEntry("options")
                                 .GetStringArray({});
        return {options.begin(), options.end()};
    }

    /// run disabled loops until the pick is pinned and its root's plans are in.
    static tempo::detail::RootRunCore* warm(frc2::Command* option, tempo::Auto& pick) {
        auto& scheduler = frc2::CommandScheduler::GetInstance();
        for (int i = 0; i < 2000; ++i) {
            scheduler.Run();
            if (AutoRegistry::pinned_for_testing() == &pick) {
                auto* root = tempo::wpi::internal::auto_option_root_for_testing(option);
                if (root != nullptr && root->warm_progress().ready) return root;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return nullptr;
    }

    int commands_ = 0;
    int zeros_ = 0;
    bool output_throws_ = false;
    // run on every drivetrain output, before it is counted.
    std::function<void()> output_action_;
    std::deque<Chooser> choosers_;
};

TEST_F(TempoAutosPopulateTest, OptionsListInRegistrationOrderBesideATeamsOwnCommand) {
    TestSubsystem drive;
    bind(&drive);
    auto left = tempo::Setlist::named("Left").wait(std::chrono::duration<double>(0.1));
    auto taxi = named_route("Taxi");
    auto calibrate = tempo::TempoCalibration::translation();
    LibraryAuto library;
    tempo::TempoAutos::register_auto("Library", library);

    Chooser& chooser = make_chooser();
    TempoAutos::populate(chooser);
    auto own = frc2::cmd::None();
    chooser.AddOption("Drive forward", own.get());

    EXPECT_EQ(AutoRegistry::options_for_testing(&chooser),
              (std::vector<std::string>{"Left", "Taxi", calibrate.name()}));
    const std::string key = publish(chooser);
    EXPECT_EQ(dashboard_options(key),
              (std::set<std::string>{"Left", "Taxi", calibrate.name(), "Drive forward"}));
    EXPECT_EQ(chooser.GetSelected(), nullptr) << "no default was given";
}

TEST_F(TempoAutosPopulateTest, PopulateFreezesNothingAndARouteStaysEditable) {
    TestSubsystem drive;
    bind(&drive);
    auto taxi = tempo::Composer::named("Taxi").start_at(kOpenFloor);
    auto list = tempo::Setlist::named("List");
    Chooser& chooser = make_chooser();
    TempoAutos::populate(chooser);
    EXPECT_FALSE(taxi.is_frozen());
    EXPECT_NO_THROW(taxi.to(frc::Translation2d{3_m, 2_m}));
    EXPECT_NO_THROW(list.wait(std::chrono::duration<double>(0.1)));
    EXPECT_FALSE(taxi.is_frozen());
}

TEST_F(TempoAutosPopulateTest, SchedulingAnOptionRunsTheAutoAndHoldsTheDrivetrain) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    bind(&drive);
    auto taxi = named_route("Taxi");
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, taxi);
    frc2::Command* option = chooser.GetSelected();
    ASSERT_NE(option, nullptr);
    EXPECT_EQ(option->GetName(), "Taxi");
    EXPECT_FALSE(taxi.is_frozen()) << "reading the name froze the route";

    scheduler.Schedule(option);
    EXPECT_TRUE(scheduler.IsScheduled(option));
    EXPECT_TRUE(taxi.is_frozen());
    EXPECT_EQ(scheduler.Requiring(&drive), option);
    for (int i = 0; i < 5; ++i) timing.run();
    EXPECT_TRUE(scheduler.IsScheduled(option));
    EXPECT_GT(commands_, 0) << "the auto never drove";

    scheduler.Cancel(option);
    EXPECT_EQ(scheduler.Requiring(&drive), nullptr);
}

// the requirements a composition reads resolve the root, and the option runs
// inside it with no second schedule that would interrupt the group.
TEST_F(TempoAutosPopulateTest, AnOptionInAGroupThatRequiresTheDrivetrainRuns) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    TestSubsystem arm;
    bind(&drive);
    auto taxi = named_route("Taxi");
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, taxi);
    frc2::Command* option = chooser.GetSelected();

    ForwardCommand forward(option, &arm);
    EXPECT_TRUE(forward.HasRequirement(&drive)) << "the composition read no requirement";
    auto group = frc2::cmd::Sequence(frc2::cmd::RunOnce([] {}, {&drive}),
                                     std::move(forward).ToPtr());
    scheduler.Schedule(group);
    for (int i = 0; i < 6; ++i) timing.run();

    EXPECT_TRUE(group.IsScheduled()) << "the auto interrupted its own group";
    EXPECT_FALSE(scheduler.IsScheduled(option));
    EXPECT_EQ(scheduler.Requiring(&drive), group.get());
    EXPECT_GT(commands_, 0) << "the auto never drove";
    scheduler.Cancel(group);
    EXPECT_FALSE(group.IsScheduled());
}

TEST_F(TempoAutosPopulateTest, PickingAnOptionPrePlansItAndTheRunAdoptsTheWarmedPlan) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    TestSubsystem drive;
    bind(&drive);
    auto first = named_route("First");
    auto taxi = named_route("Taxi");
    Chooser& chooser = make_chooser();
    TempoAutos::populate(chooser);
    const std::string key = publish(chooser);

    set_enabled(false);
    scheduler.Run();
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), nullptr) << "nothing is picked yet";
    pick(key, "Taxi");
    frc2::Command* option = chooser.GetSelected();
    ASSERT_NE(option, nullptr);
    EXPECT_EQ(tempo::TempoAutos::selected(), &taxi);
    tempo::detail::RootRunCore* root = warm(option, taxi);
    ASSERT_NE(root, nullptr) << "the pick never finished pre-planning";
    ASSERT_FALSE(root->upcoming_routes().empty());
    tempo::detail::RouteCommandCore* route = root->upcoming_routes().front();
    const std::size_t roots = tempo::wpi::internal::setlist_roots_alive_for_testing();

    set_enabled(true);
    scheduler.Run();
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), nullptr) << "enabling unpins the pick";
    scheduler.Schedule(option);
    EXPECT_EQ(tempo::wpi::internal::auto_option_root_for_testing(option), root)
        << "the option runs another root than the one pre-planning warmed";
    EXPECT_EQ(tempo::wpi::internal::setlist_roots_alive_for_testing(), roots)
        << "the option compiled a root of its own";
    for (int i = 0; i < 3; ++i) scheduler.Run();
    EXPECT_EQ(route->plan_source(), std::optional<std::string>("warm-adopted plan"));
    scheduler.Cancel(option);
}

TEST_F(TempoAutosPopulateTest, ANonTempoPickPlansNothing) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    TestSubsystem drive;
    bind(&drive);
    auto taxi = named_route("Taxi");
    Chooser& chooser = make_chooser();
    TempoAutos::populate(chooser);
    auto own = frc2::cmd::None();
    chooser.AddOption("Drive forward", own.get());
    const std::string key = publish(chooser);

    set_enabled(false);
    pick(key, "Drive forward");
    EXPECT_EQ(chooser.GetSelected(), own.get());
    for (int i = 0; i < 5; ++i) scheduler.Run();
    EXPECT_EQ(tempo::TempoAutos::selected(), nullptr);
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), nullptr);
    EXPECT_FALSE(taxi.is_frozen());
}

TEST_F(TempoAutosPopulateTest, TheTeamsOwnChangeListenerStillFires) {
    TestSubsystem drive;
    bind(&drive);
    auto left = tempo::Setlist::named("Left").wait(std::chrono::duration<double>(0.1));
    auto right = tempo::Setlist::named("Right").wait(std::chrono::duration<double>(0.1));
    Chooser& chooser = make_chooser();
    std::vector<frc2::Command*> heard;
    chooser.OnChange([&heard](frc2::Command* command) { heard.push_back(command); });
    TempoAutos::populate(chooser);
    TempoAutos::populate(chooser);
    const std::string key = publish(chooser);
    pick(key, "Right");
    ASSERT_EQ(heard.size(), 1u) << "populate replaced the team's listener";
    EXPECT_EQ(heard.front(), chooser.GetSelected());
    EXPECT_EQ(tempo::TempoAutos::selected(), &right);
}

TEST_F(TempoAutosPopulateTest, TheChoosersOwnDefaultStaysAndCanNameAnAuto) {
    TestSubsystem drive;
    bind(&drive);
    auto left = tempo::Setlist::named("Left").wait(std::chrono::duration<double>(0.1));
    auto right = tempo::Setlist::named("Right").wait(std::chrono::duration<double>(0.1));
    Chooser& chooser = make_chooser();
    chooser.SetDefaultOption("Right", nullptr);
    TempoAutos::populate(chooser);
    ASSERT_NE(chooser.GetSelected(), nullptr);
    EXPECT_EQ(chooser.GetSelected()->GetName(), "Right");
    EXPECT_EQ(tempo::TempoAutos::selected(), &right);

    auto do_nothing = frc2::cmd::None();
    Chooser& own = make_chooser();
    own.SetDefaultOption("Do nothing", do_nothing.get());
    TempoAutos::populate(own);
    EXPECT_EQ(own.GetSelected(), do_nothing.get());
    EXPECT_EQ(tempo::TempoAutos::selected(), nullptr);
}

TEST_F(TempoAutosPopulateTest, PopulatingTwiceAddsNothingTwice) {
    TestSubsystem drive;
    bind(&drive);
    auto left = tempo::Setlist::named("Left").wait(std::chrono::duration<double>(0.1));
    Chooser& chooser = make_chooser();
    TempoAutos::populate(chooser);
    TempoAutos::populate(chooser);
    EXPECT_EQ(AutoRegistry::options_for_testing(&chooser), std::vector<std::string>{"Left"});
    auto later = tempo::Setlist::named("Later").wait(std::chrono::duration<double>(0.1));
    EXPECT_EQ(AutoRegistry::options_for_testing(&chooser),
              (std::vector<std::string>{"Left", "Later"}));
    const std::string key = publish(chooser);
    EXPECT_EQ(dashboard_options(key), (std::set<std::string>{"Left", "Later"}));
}

TEST_F(TempoAutosPopulateTest, AnAutoThatCannotFreezeDoesNotThrowOutOfTheScheduler) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    bind(&drive);
    auto broken = tempo::Setlist::named("Broken");
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, broken);
    frc2::Command* option = chooser.GetSelected();
    ASSERT_NE(option, nullptr);

    tempo_test::ConsoleCapture capture(stderr);
    EXPECT_NO_THROW(scheduler.Schedule(option));
    EXPECT_EQ(scheduler.Requiring(&drive), nullptr) << "a failed option holds the drivetrain";
    EXPECT_GT(zeros_, 0) << "the drivetrain was not stopped";
    EXPECT_NO_THROW(timing.run());
    EXPECT_FALSE(scheduler.IsScheduled(option)) << "a failed option did not finish at once";

    const int stops = zeros_;
    EXPECT_NO_THROW(scheduler.Schedule(option));
    EXPECT_NO_THROW(timing.run());
    EXPECT_FALSE(scheduler.IsScheduled(option));
    EXPECT_GT(zeros_, stops) << "the next schedule did not try again";
    const std::string printed = capture.finish();
    const std::string line = "[Tempo] the auto \"Broken\" ended:";
    const std::size_t at = printed.find(line);
    ASSERT_NE(at, std::string::npos) << printed;
    EXPECT_EQ(printed.find(line, at + 1), std::string::npos) << "printed more than once";

    broken.drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 2_m}));
    scheduler.Schedule(option);
    EXPECT_TRUE(scheduler.IsScheduled(option));
    EXPECT_EQ(scheduler.Requiring(&drive), option) << "the fixed auto did not run";
    scheduler.Cancel(option);
}

// finishing a run frees exactly what it held: a command another owner took
// after a failed run keeps its subsystem.
TEST_F(TempoAutosPopulateTest, AFailedRunFreesNothingItDidNotHold) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    bind(&drive);
    auto broken = tempo::Setlist::named("Broken");
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, broken);
    frc2::Command* option = chooser.GetSelected();

    tempo_test::ConsoleCapture capture(stderr);
    scheduler.Schedule(option);
    MechanismCommand holder(&drive, -1);
    scheduler.Schedule(&holder);
    broken.drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 2_m}));
    timing.run();
    capture.finish();
    EXPECT_FALSE(scheduler.IsScheduled(option));
    EXPECT_EQ(scheduler.Requiring(&drive), &holder) << "the failed run freed another's subsystem";
    scheduler.Cancel(&holder);
}

TEST_F(TempoAutosPopulateTest, RecoveriesStillRunningHandOffToTails) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    TestSubsystem intake;
    bind(&drive);
    MechanismCommand clear(&intake, -1);
    auto path = stalled_route(&clear);
    auto list = tempo::Setlist::named("Recovery");
    list.drive(path);
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, list);
    frc2::Command* option = chooser.GetSelected();
    timing.run();
    timing.run();
    const std::size_t tails = tempo::wpi::internal::recovery_tails_alive_for_testing();

    scheduler.Schedule(option);
    for (int i = 0; i < 100 && scheduler.IsScheduled(option); ++i) timing.run();
    ASSERT_FALSE(scheduler.IsScheduled(option)) << "the auto's steps never finished";

    frc2::Command* tail = scheduler.Requiring(&intake);
    ASSERT_NE(tail, nullptr) << "the recovery did not go on in a tail";
    EXPECT_NE(tail, option);
    EXPECT_EQ(scheduler.Requiring(&drive), nullptr) << "the drivetrain is still held";
    EXPECT_EQ(tempo::wpi::internal::recovery_tails_alive_for_testing(), tails + 1);
    const int executed = clear.execute_count;
    for (int i = 0; i < 3; ++i) timing.run();
    EXPECT_EQ(clear.execute_count, executed + 3) << "the tail stopped running the recovery";
    scheduler.Cancel(tail);
    EXPECT_EQ(clear.interrupted_end_count, 1);
    timing.run();
}

// inside a larger command the root runs its recoveries to the end itself.
TEST_F(TempoAutosPopulateTest, InsideAGroupRecoveriesRunToTheEnd) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    TestSubsystem intake;
    TestSubsystem arm;
    bind(&drive);
    MechanismCommand clear(&intake, 30);
    auto path = stalled_route(&clear);
    auto list = tempo::Setlist::named("Recovery");
    list.drive(path);
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, list);
    frc2::Command* option = chooser.GetSelected();
    timing.run();
    timing.run();
    const std::size_t tails = tempo::wpi::internal::recovery_tails_alive_for_testing();

    ForwardCommand forward(option, &arm);
    auto group = std::move(forward).ToPtr();
    scheduler.Schedule(group);
    for (int i = 0; i < 200 && group.IsScheduled(); ++i) {
        timing.run();
        EXPECT_EQ(tempo::wpi::internal::recovery_tails_alive_for_testing(), tails);
    }
    EXPECT_FALSE(group.IsScheduled()) << "the group never finished";
    EXPECT_EQ(clear.natural_end_count, 1) << "the recovery did not run to its end";
}

TEST_F(TempoAutosPopulateTest, AnOptionFollowsItsAutoAsItMoves) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    TestSubsystem drive;
    bind(&drive);
    auto first = tempo::Setlist::named("First").wait(std::chrono::duration<double>(0.1));
    auto list = tempo::Setlist::named("Moving");
    list.drive(named_route("Inner"));
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, list);
    frc2::Command* option = chooser.GetSelected();

    tempo::Setlist moved = std::move(list);
    EXPECT_EQ(chooser.GetSelected(), option) << "a move changed the chooser's value";
    EXPECT_EQ(tempo::TempoAutos::selected(), &moved);
    tempo::Setlist again = std::move(moved);
    EXPECT_EQ(tempo::TempoAutos::selected(), &again);

    scheduler.Schedule(option);
    EXPECT_EQ(scheduler.Requiring(&drive), option);
    scheduler.Cancel(option);
}

TEST_F(TempoAutosPopulateTest, ADestroyedAutoIsNeverRead) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    TestSubsystem drive;
    bind(&drive);
    auto doomed = std::make_unique<tempo::Setlist>(tempo::Setlist::named("Doomed"));
    doomed->drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 2_m}));
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, *doomed);
    frc2::Command* option = chooser.GetSelected();
    doomed.reset();

    EXPECT_EQ(chooser.GetSelected(), option);
    EXPECT_EQ(tempo::TempoAutos::selected(), nullptr);
    set_enabled(false);
    for (int i = 0; i < 3; ++i) scheduler.Run();
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), nullptr);
    set_enabled(true);

    tempo_test::ConsoleCapture capture(stderr);
    EXPECT_NO_THROW(scheduler.Schedule(option));
    EXPECT_EQ(scheduler.Requiring(&drive), nullptr);
    EXPECT_NO_THROW(scheduler.Run());
    const std::string printed = capture.finish();
    EXPECT_NE(printed.find("[Tempo] the auto \"Doomed\" ended: it is no longer registered"),
              std::string::npos)
        << printed;
    EXPECT_FALSE(scheduler.IsScheduled(option));
}

// an option belongs to its name, so an auto built again under it takes over.
TEST_F(TempoAutosPopulateTest, AnAutoRebuiltUnderTheNameTakesOverTheOption) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    TestSubsystem drive;
    bind(&drive);
    auto first = std::make_unique<tempo::Setlist>(tempo::Setlist::named("Rebuilt"));
    first->drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 2_m}));
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, *first);
    frc2::Command* option = chooser.GetSelected();
    first.reset();

    auto again = tempo::Setlist::named("Rebuilt");
    again.drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 3_m}));
    EXPECT_EQ(chooser.GetSelected(), option);
    EXPECT_EQ(tempo::TempoAutos::selected(), &again);
    EXPECT_EQ(AutoRegistry::options_for_testing(&chooser), std::vector<std::string>{"Rebuilt"});
    scheduler.Schedule(option);
    EXPECT_EQ(scheduler.Requiring(&drive), option);
    scheduler.Cancel(option);
}

TEST_F(TempoAutosPopulateTest, AnAutoDestroyedWhileItsOptionRunsEndsCleanly) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    bind(&drive);
    auto doomed = std::make_unique<tempo::Setlist>(tempo::Setlist::named("Doomed"));
    doomed->drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 2_m}));
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, *doomed);
    frc2::Command* option = chooser.GetSelected();
    scheduler.Schedule(option);
    timing.run();
    doomed.reset();
    timing.run();
    scheduler.Cancel(option);
    EXPECT_EQ(scheduler.Requiring(&drive), nullptr);
    timing.run();
}

// the option and `schedule()` run one root, so one starting ends the other,
// with or without a drivetrain subsystem for the scheduler to arbitrate.
TEST_F(TempoAutosPopulateTest, AScheduleAndAnOptionNeverRunTheRootTogether) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    for (const bool with_subsystem : {true, false}) {
        TestSubsystem drive;
        bind(with_subsystem ? &drive : nullptr);
        auto list = tempo::Setlist::named(with_subsystem ? "Held" : "Free");
        list.drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 2_m}));
        Chooser& chooser = make_chooser();
        populate_with_default(chooser, list);
        frc2::Command* option = chooser.GetSelected();

        scheduler.Schedule(option);
        timing.run();
        list.schedule();
        EXPECT_FALSE(scheduler.IsScheduled(option)) << "schedule() left the option running";
        EXPECT_TRUE(list.is_scheduled());
        timing.run();

        scheduler.Schedule(option);
        EXPECT_TRUE(scheduler.IsScheduled(option));
        EXPECT_FALSE(list.is_scheduled()) << "the option left schedule()'s run going";
        timing.run();
        scheduler.Cancel(option);
        timing.run();
    }
}

TEST_F(TempoAutosPopulateTest, ACalibrationOptionRunsItsRoutineAndHoldsTheDrivetrain) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    TestSubsystem drive;
    bind(&drive);
    auto calibrate = tempo::TempoCalibration::translation();
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, calibrate);
    frc2::Command* option = chooser.GetSelected();
    ASSERT_NE(option, nullptr);
    EXPECT_EQ(option->GetName(), calibrate.name());

    scheduler.Schedule(option);
    EXPECT_TRUE(scheduler.IsScheduled(option));
    EXPECT_EQ(scheduler.Requiring(&drive), option);
    scheduler.Cancel(option);
    EXPECT_EQ(scheduler.Requiring(&drive), nullptr);
}

// a run that fails as it starts held what the scheduler recorded for it, and
// its end frees that.
TEST_F(TempoAutosPopulateTest, ARunThatFailsAsItStartsFreesTheDrivetrain) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    bind(&drive);
    auto calibrate = tempo::TempoCalibration::translation();
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, calibrate);
    frc2::Command* option = chooser.GetSelected();
    tempo::detail::reset_autos_for_testing();

    tempo_test::ConsoleCapture capture(stderr);
    EXPECT_NO_THROW(scheduler.Schedule(option));
    EXPECT_EQ(scheduler.Requiring(&drive), option);
    EXPECT_NO_THROW(timing.run());
    const std::string printed = capture.finish();
    EXPECT_NE(printed.find("ended: wire the drivetrain"), std::string::npos) << printed;
    EXPECT_FALSE(scheduler.IsScheduled(option));
    EXPECT_EQ(scheduler.Requiring(&drive), nullptr) << "the failed start kept the drivetrain";
}

// a command made while the auto could not freeze holds none of the auto's
// subsystems, so the auto refuses to drive under it. The option scheduled on
// its own reads the requirements again and runs.
TEST_F(TempoAutosPopulateTest, ACommandMadeBeforeTheAutoCouldFreezeDoesNotDrive) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    TestSubsystem arm;
    bind(&drive);
    drive.SetDefaultCommand(frc2::cmd::Idle({&drive}));
    frc2::Command* idle = drive.GetDefaultCommand();
    auto late = tempo::Setlist::named("Late");
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, late);
    frc2::Command* option = chooser.GetSelected();

    ForwardCommand forward(option, &arm);
    EXPECT_FALSE(forward.HasRequirement(&drive));
    auto group = std::move(forward).ToPtr();
    late.drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 2_m}));
    timing.run();
    ASSERT_EQ(scheduler.Requiring(&drive), idle);

    const int driven = commands_ - zeros_;
    tempo_test::ConsoleCapture capture(stderr);
    EXPECT_NO_THROW(scheduler.Schedule(group));
    for (int i = 0; i < 3; ++i) EXPECT_NO_THROW(timing.run());
    const std::string printed = capture.finish();
    EXPECT_NE(printed.find("[Tempo] the auto \"Late\" ended: the command around this auto was"
                           " made before the auto could freeze, so it does not hold the auto's"
                           " subsystems; make it once the auto is complete"),
              std::string::npos)
        << printed;
    EXPECT_FALSE(group.IsScheduled()) << "the refused run did not finish at once";
    EXPECT_EQ(commands_ - zeros_, driven) << "the auto drove without holding the drivetrain";
    EXPECT_EQ(scheduler.Requiring(&drive), idle) << "the default command lost the drivetrain";

    scheduler.Schedule(option);
    EXPECT_EQ(scheduler.Requiring(&drive), option) << "the direct schedule was refused too";
    for (int i = 0; i < 3; ++i) timing.run();
    EXPECT_GT(commands_ - zeros_, driven) << "the direct schedule never drove";
    scheduler.Cancel(option);
}

// a calibration whose drivetrain output throws ends inside its option: the
// scheduler frees the drivetrain, and the next schedule runs again.
TEST_F(TempoAutosPopulateTest, ACalibrationFailureStaysInsideTheScheduler) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    bind(&drive);
    auto calibrate = tempo::TempoCalibration::translation();
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, calibrate);
    frc2::Command* option = chooser.GetSelected();
    const std::string line = "[Tempo] the auto \"" + calibrate.name() +
                             "\" ended: it threw the drivetrain output failed";

    scheduler.Schedule(option);
    ASSERT_EQ(scheduler.Requiring(&drive), option);
    output_throws_ = true;
    {
        tempo_test::ConsoleCapture capture(stderr);
        EXPECT_NO_THROW(timing.run()) << "a failed execute reached the robot loop";
        const std::string printed = capture.finish();
        EXPECT_NE(printed.find(line), std::string::npos) << printed;
    }
    EXPECT_FALSE(scheduler.IsScheduled(option));
    EXPECT_EQ(scheduler.Requiring(&drive), nullptr) << "the failed run kept the drivetrain";

    output_throws_ = false;
    scheduler.Schedule(option);
    ASSERT_EQ(scheduler.Requiring(&drive), option) << "the next schedule did not run";
    EXPECT_NO_THROW(timing.run());
    EXPECT_TRUE(scheduler.IsScheduled(option));

    output_throws_ = true;
    {
        tempo_test::ConsoleCapture capture(stderr);
        EXPECT_NO_THROW(scheduler.Cancel(option)) << "a failed end reached the robot loop";
        const std::string printed = capture.finish();
        EXPECT_NE(printed.find(line), std::string::npos) << printed;
    }
    output_throws_ = false;
    EXPECT_FALSE(scheduler.IsScheduled(option));
    EXPECT_EQ(scheduler.Requiring(&drive), nullptr);
}

// WPILib refuses to schedule a command a composition holds, so one chooser's
// option in a group leaves another chooser's free to run the same auto. The two
// share one root, so the second ends the first run whether or not the scheduler
// sees a shared subsystem.
TEST_F(TempoAutosPopulateTest, EachChooserHasItsOwnOptionCommands) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    for (const bool holds_drive : {true, false}) {
        TestSubsystem drive;
        TestSubsystem arm;
        bind(&drive);
        int starts = 0;
        int interrupts = 0;
        auto list = tempo::Setlist::named(holds_drive ? "Held" : "Free");
        list.then(CountedStep(&starts, &interrupts).ToPtr());
        if (holds_drive) {
            list.drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 2_m}));
        }
        Chooser& first = make_chooser();
        Chooser& second = make_chooser();
        populate_with_default(first, list);
        populate_with_default(second, list);
        frc2::Command* composed = first.GetSelected();
        frc2::Command* direct = second.GetSelected();
        ASSERT_NE(composed, direct);

        composed->SetComposed(true);
        ForwardCommand group(composed, &arm);
        scheduler.Schedule(&group);
        timing.run();
        ASSERT_EQ(starts, 1);

        EXPECT_NO_THROW(scheduler.Schedule(direct));
        EXPECT_TRUE(scheduler.IsScheduled(direct));
        EXPECT_EQ(starts, 2);
        EXPECT_EQ(interrupts, 1) << "the second run started over a live first run";
        timing.run();
        EXPECT_FALSE(scheduler.IsScheduled(&group)) << "the group outlived its run";
        EXPECT_TRUE(scheduler.IsScheduled(direct)) << "the group's end stopped the other option";
        EXPECT_EQ(interrupts, 1);
        scheduler.Cancel(direct);
        EXPECT_EQ(interrupts, 2);
        timing.run();
    }
}

// a callback that starts one option over another during the scheduler's loop
// leaves the first one cancelled. The scheduler still asks it whether it has
// finished and, if so, frees what it answers, which is now the second's.
TEST_F(TempoAutosPopulateTest, AnOptionCancelledInTheLoopFreesNothingOfTheNext) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    bind(&drive);
    drive.SetDefaultCommand(frc2::cmd::Idle({&drive}));
    frc2::Command* idle = drive.GetDefaultCommand();
    auto taxi = named_route("Taxi");
    Chooser& first = make_chooser();
    Chooser& second = make_chooser();
    populate_with_default(first, taxi);
    populate_with_default(second, taxi);
    frc2::Command* cancelled = first.GetSelected();
    frc2::Command* next = second.GetSelected();
    scheduler.Schedule(cancelled);

    bool started = false;
    scheduler_callbacks().executed = [&](const frc2::Command& command) {
        if (&command != cancelled || started) return;
        started = true;
        scheduler.Schedule(next);
    };
    timing.run();
    ASSERT_TRUE(started);
    EXPECT_FALSE(scheduler.IsScheduled(cancelled));
    EXPECT_TRUE(scheduler.IsScheduled(next));
    EXPECT_EQ(scheduler.Requiring(&drive), next) << "the cancelled option freed the drivetrain";
    timing.run();
    EXPECT_FALSE(scheduler.IsScheduled(idle)) << "the default command ran beside the option";
    EXPECT_EQ(scheduler.Requiring(&drive), next);

    scheduler.Cancel(next);
    scheduler.Schedule(cancelled);
    EXPECT_EQ(scheduler.Requiring(&drive), cancelled) << "the next schedule read no requirements";
    scheduler.Cancel(cancelled);
}

// a finish callback that starts another option on the same subsystem leaves
// that subsystem with the new option.
TEST_F(TempoAutosPopulateTest, AnOptionFinishingFreesNothingOfTheOneItsCallbackStarted) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    bind(&drive);
    auto first_auto = tempo::Setlist::named("First");
    first_auto.then(MechanismCommand(&drive, 2).ToPtr());
    auto next_auto = named_route("Next");
    Chooser& first = make_chooser();
    Chooser& second = make_chooser();
    populate_with_default(first, first_auto);
    populate_with_default(second, next_auto);
    frc2::Command* finishing = first.GetSelected();
    frc2::Command* next = second.GetSelected();

    scheduler_callbacks().finished = [&](const frc2::Command& command) {
        if (&command == finishing) scheduler.Schedule(next);
    };
    scheduler.Schedule(finishing);
    for (int i = 0; i < 20 && scheduler.IsScheduled(finishing); ++i) timing.run();
    ASSERT_FALSE(scheduler.IsScheduled(finishing)) << "the first auto never finished";
    EXPECT_TRUE(scheduler.IsScheduled(next));
    EXPECT_EQ(scheduler.Requiring(&drive), next) << "the finished option freed the drivetrain";
    scheduler.Cancel(next);
}

// an output callback can cancel the option and then throw: the run is already
// ended by the time the failure reaches the option.
TEST_F(TempoAutosPopulateTest, ACalibrationCancelledByItsFailingOutputEndsOnce) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    bind(&drive);
    auto calibrate = tempo::TempoCalibration::translation();
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, calibrate);
    frc2::Command* option = chooser.GetSelected();
    scheduler.Schedule(option);
    ASSERT_EQ(scheduler.Requiring(&drive), option);

    bool armed = true;
    output_action_ = [&] {
        if (!armed) return;
        armed = false;
        scheduler.Cancel(option);
        throw std::runtime_error("the drivetrain output failed");
    };
    tempo_test::ConsoleCapture capture(stderr);
    EXPECT_NO_THROW(timing.run());
    const std::string printed = capture.finish();
    EXPECT_FALSE(armed);
    EXPECT_NE(printed.find("ended: it threw the drivetrain output failed"), std::string::npos)
        << printed;
    EXPECT_FALSE(scheduler.IsScheduled(option));
    EXPECT_EQ(scheduler.Requiring(&drive), nullptr);

    scheduler.Schedule(option);
    EXPECT_EQ(scheduler.Requiring(&drive), option) << "the next schedule did not run";
    scheduler.Cancel(option);
}

// an output callback that only cancels the option ends the run under the
// calibration's own tick, which then touches nothing of that run.
TEST_F(TempoAutosPopulateTest, ACalibrationCancelledByItsOutputStopsTouchingItsRun) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem drive;
    bind(&drive);
    auto calibrate = tempo::TempoCalibration::translation();
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, calibrate);
    frc2::Command* option = chooser.GetSelected();
    for (int run = 0; run < 50; ++run) {
        scheduler.Schedule(option);
        ASSERT_TRUE(scheduler.IsScheduled(option));
        bool armed = true;
        output_action_ = [&] {
            if (!armed) return;
            armed = false;
            scheduler.Cancel(option);
        };
        EXPECT_NO_THROW(timing.run());
        output_action_ = nullptr;
        EXPECT_FALSE(scheduler.IsScheduled(option));
        EXPECT_EQ(scheduler.Requiring(&drive), nullptr);
    }
}

// with no subsystem for the scheduler to arbitrate, one calibration's options
// on two choosers still run it one at a time.
TEST_F(TempoAutosPopulateTest, CalibrationOptionsOnTwoChoosersHandOverTheRun) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    bind(nullptr);
    auto calibrate = tempo::TempoCalibration::translation();
    Chooser& first_chooser = make_chooser();
    Chooser& second_chooser = make_chooser();
    populate_with_default(first_chooser, calibrate);
    populate_with_default(second_chooser, calibrate);
    frc2::Command* first = first_chooser.GetSelected();
    frc2::Command* second = second_chooser.GetSelected();

    scheduler.Schedule(first);
    timing.run();
    scheduler.Schedule(second);
    EXPECT_FALSE(scheduler.IsScheduled(first)) << "both options run one calibration";
    EXPECT_TRUE(scheduler.IsScheduled(second));

    scheduler.Cancel(first);
    const int outputs = commands_;
    timing.run();
    EXPECT_TRUE(scheduler.IsScheduled(second)) << "ending the first ended the second's run";
    EXPECT_GT(commands_, outputs) << "the second option's calibration stopped driving";
    scheduler.Cancel(second);
    EXPECT_FALSE(scheduler.IsScheduled(second));
}

// the routine's own schedule() and start() run the same step as its option, so
// each takes the run from the other.
TEST_F(TempoAutosPopulateTest, ACalibrationOptionAndTheRoutinesOwnRunsHandOver) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    bind(nullptr);
    auto calibrate = tempo::TempoCalibration::translation();
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, calibrate);
    frc2::Command* option = chooser.GetSelected();

    calibrate.schedule();
    timing.run();
    scheduler.Schedule(option);
    EXPECT_TRUE(calibrate.is_finished()) << "the option left schedule()'s run going";
    EXPECT_TRUE(scheduler.IsScheduled(option));

    calibrate.schedule();
    EXPECT_FALSE(scheduler.IsScheduled(option)) << "schedule() left the option running";
    EXPECT_FALSE(calibrate.is_finished());
    calibrate.cancel();

    scheduler.Schedule(option);
    calibrate.start();
    EXPECT_FALSE(scheduler.IsScheduled(option)) << "start() left the option running";
    EXPECT_FALSE(calibrate.is_finished());
    calibrate.cancel();
    EXPECT_TRUE(calibrate.is_finished());

    calibrate.start();
    scheduler.Schedule(option);
    EXPECT_TRUE(calibrate.is_finished()) << "the option left start()'s run going";
    scheduler.Cancel(option);
}

// with no subsystem for the scheduler to arbitrate, a routine's start() and
// schedule() each end the run the other began.
TEST_F(TempoAutosPopulateTest, ACalibrationRoutineHasOneRunAtATime) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    bind(nullptr);
    auto calibrate = tempo::TempoCalibration::translation();
    const auto step = tempo::detail::CalibrationAccess::step(calibrate);
    int executed = 0;
    scheduler_callbacks().executed = [&](const frc2::Command& command) {
        if (command.GetName() == calibrate.name()) ++executed;
    };

    calibrate.start();
    ASSERT_FALSE(tempo::detail::step_finished(*step));
    calibrate.schedule();
    EXPECT_TRUE(tempo::detail::step_finished(*step)) << "schedule() left the direct run going";
    EXPECT_FALSE(calibrate.is_finished());
    calibrate.cancel();
    EXPECT_TRUE(calibrate.is_finished());
    EXPECT_TRUE(tempo::detail::step_finished(*step)) << "update() still serves the ended run";

    calibrate.schedule();
    timing.run();
    ASSERT_EQ(executed, 1);
    calibrate.start();
    EXPECT_FALSE(tempo::detail::step_finished(*step));
    timing.run();
    EXPECT_EQ(executed, 1) << "start() left the scheduled run going";
    calibrate.cancel();
    EXPECT_TRUE(calibrate.is_finished());
}

// a run that takes the calibration from inside `Tempo::update()` keeps it: the
// direct run ends at once, and nothing left over from that loop ends the new run.
TEST_F(TempoAutosPopulateTest, ARunTakingACalibrationInsideAnUpdateKeepsIt) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    bind(nullptr);
    auto calibrate = tempo::TempoCalibration::translation();
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, calibrate);
    frc2::Command* option = chooser.GetSelected();
    const auto step = tempo::detail::CalibrationAccess::step(calibrate);

    for (const bool through_option : {false, true}) {
        calibrate.start();
        bool armed = true;
        output_action_ = [&] {
            if (!armed) return;
            armed = false;
            if (through_option) {
                scheduler.Schedule(option);
            } else {
                calibrate.schedule();
            }
        };
        tempo::Tempo::update();
        output_action_ = nullptr;
        ASSERT_FALSE(armed);
        EXPECT_TRUE(tempo::detail::step_finished(*step)) << "the direct run is still registered";

        const int outputs = commands_;
        timing.run();
        EXPECT_GT(commands_, outputs) << "the run that took over was left inert";
        if (through_option) {
            EXPECT_TRUE(scheduler.IsScheduled(option));
            scheduler.Cancel(option);
        } else {
            EXPECT_FALSE(calibrate.is_finished());
            calibrate.cancel();
        }
    }
}

// with no subsystem for the scheduler to arbitrate, an option, `schedule()` and
// `start()` of the same auto or of two autos leave one run on the drivetrain:
// the one started last.
TEST_F(TempoAutosPopulateTest, OneAutoRunDrivesWithoutASubsystem) {
    enum class Way { Start, Schedule, Option };
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    bind(nullptr);
    auto setlist_a = tempo::Setlist::named("Setlist A");
    setlist_a.drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 2_m}));
    auto setlist_b = tempo::Setlist::named("Setlist B");
    setlist_b.drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 3_m}));
    auto route_a = named_route("Route A");
    auto route_b = tempo::Composer::named("Route B")
                       .start_at(kOpenFloor)
                       .reset_odometry(true)
                       .to(frc::Translation2d{3_m, 3_m});
    Chooser& chooser = make_chooser();
    TempoAutos::populate(chooser);

    struct Named {
        tempo::Auto* routine;
        std::string name;
    };
    const std::vector<std::pair<Named, Named>> families{
        {{&setlist_a, "Setlist A"}, {&setlist_b, "Setlist B"}},
        {{&route_a, "Route A"}, {&route_b, "Route B"}}};
    const auto begin = [&](Way way, const Named& target) {
        if (way == Way::Start) {
            target.routine->start();
        } else if (way == Way::Schedule) {
            target.routine->schedule();
        } else {
            scheduler.Schedule(tempo::wpi::internal::auto_option(&chooser, target.name));
        }
    };
    const auto loop = [&] {
        tempo::Tempo::update();
        timing.run();
    };
    const auto end_all = [&](const std::pair<Named, Named>& family) {
        for (const Named* each : {&family.first, &family.second}) {
            scheduler.Cancel(tempo::wpi::internal::auto_option(&chooser, each->name));
            each->routine->cancel();
        }
        tempo::Tempo::stop();
        timing.run();
    };
    const auto outputs_over_three_loops = [&] {
        const int before = commands_;
        for (int i = 0; i < 3; ++i) loop();
        return commands_ - before;
    };

    const std::vector<Way> ways{Way::Start, Way::Schedule, Way::Option};
    for (const auto& family : families) {
        for (const Way way : ways) {
            begin(way, family.first);
            loop();
            ASSERT_EQ(outputs_over_three_loops(), 3) << family.first.name << " alone, way "
                                                     << static_cast<int>(way);
            end_all(family);
        }
        for (const Way first : ways) {
            for (const Way second : ways) {
                for (const bool other_auto : {false, true}) {
                    if (first == second && !other_auto) continue;
                    begin(first, family.first);
                    loop();
                    begin(second, other_auto ? family.second : family.first);
                    EXPECT_EQ(outputs_over_three_loops(), 3)
                        << family.first.name << ": way " << static_cast<int>(first)
                        << " then way " << static_cast<int>(second)
                        << (other_auto ? " of the other auto" : " of the same auto");
                    end_all(family);
                }
            }
        }
    }
}

// a Setlist with no route leaves the drivetrain alone, so it keeps running
// beside an auto that drives, in either order.
TEST_F(TempoAutosPopulateTest, AnAutoThatDoesNotDriveRunsBesideOneThatDoes) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    TestSubsystem lights;
    bind(nullptr);
    auto quiet = tempo::Setlist::named("Lights");
    quiet.then(MechanismCommand(&lights, -1).ToPtr());
    auto driver = named_route("Driver");
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, quiet);
    frc2::Command* option = chooser.GetSelected();

    scheduler.Schedule(option);
    driver.start();
    tempo::Tempo::update();
    timing.run();
    EXPECT_TRUE(scheduler.IsScheduled(option)) << "a start ended an auto that does not drive";
    EXPECT_FALSE(driver.is_finished());
    scheduler.Cancel(option);

    scheduler.Schedule(option);
    tempo::Tempo::update();
    timing.run();
    EXPECT_FALSE(driver.is_finished()) << "an auto that does not drive ended the one that does";
    EXPECT_TRUE(scheduler.IsScheduled(option));
    scheduler.Cancel(option);
    tempo::Tempo::stop();
}

// an auto with no route that `start()` runs leaves the drivetrain alone, so a
// driving auto through an option or `schedule()` runs beside it, whichever
// started first. Its own option still takes its run, and so does another
// `start()`.
TEST_F(TempoAutosPopulateTest, AStartedAutoWithNoRouteRunsBesideAScheduledDriver) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    bind(nullptr);
    int starts = 0;
    int interrupts = 0;
    auto quiet = tempo::Setlist::named("Lights");
    quiet.then(CountedStep(&starts, &interrupts).ToPtr());
    auto driver = named_route("Driver");
    Chooser& chooser = make_chooser();
    TempoAutos::populate(chooser);
    frc2::Command* driver_option = tempo::wpi::internal::auto_option(&chooser, "Driver");
    frc2::Command* quiet_option = tempo::wpi::internal::auto_option(&chooser, "Lights");
    const auto loop = [&] {
        tempo::Tempo::update();
        timing.run();
    };
    const auto end_all = [&] {
        scheduler.Cancel(driver_option);
        scheduler.Cancel(quiet_option);
        driver.cancel();
        quiet.cancel();
        tempo::Tempo::stop();
        timing.run();
        starts = 0;
        interrupts = 0;
    };

    for (const bool through_option : {true, false}) {
        for (const bool quiet_first : {true, false}) {
            const std::string order = std::string(through_option ? "option" : "schedule()") +
                                      (quiet_first ? " after start()" : " before start()");
            const auto begin_driver = [&] {
                if (through_option) {
                    scheduler.Schedule(driver_option);
                } else {
                    driver.schedule();
                }
            };
            if (quiet_first) {
                quiet.start();
                loop();
                begin_driver();
            } else {
                begin_driver();
                loop();
                quiet.start();
            }
            const int outputs = commands_;
            for (int i = 0; i < 3; ++i) loop();
            EXPECT_EQ(interrupts, 0) << order << ": the auto with no route was ended";
            EXPECT_EQ(starts, 1) << order;
            EXPECT_FALSE(quiet.is_finished()) << order;
            EXPECT_EQ(commands_ - outputs, 3) << order << ": the driver's outputs over 3 loops";
            end_all();
        }
    }

    // a start of it still waiting for the loop in progress survives a driver too.
    driver.start();
    bool armed = true;
    output_action_ = [&] {
        if (!armed) return;
        armed = false;
        quiet.start();
        scheduler.Schedule(driver_option);
    };
    tempo::Tempo::update();
    output_action_ = nullptr;
    ASSERT_FALSE(armed);
    EXPECT_EQ(starts, 1) << "the waiting start of the auto with no route was dropped";
    EXPECT_FALSE(quiet.is_finished());
    EXPECT_TRUE(scheduler.IsScheduled(driver_option));
    end_all();

    quiet.start();
    scheduler.Schedule(quiet_option);
    EXPECT_EQ(interrupts, 1) << "its own option left the started run going";
    EXPECT_EQ(starts, 2);
    end_all();

    quiet.start();
    driver.start();
    EXPECT_EQ(interrupts, 1) << "a second start() left the first running";
    EXPECT_TRUE(quiet.is_finished());
    end_all();
}

// a calibration command written as a step of an auto runs inside that auto's
// run, so starting it leaves the auto going.
TEST_F(TempoAutosPopulateTest, ACalibrationCommandInsideAnAutoLeavesTheAutoRunning) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    bind(nullptr);
    auto calibrate = tempo::TempoCalibration::translation();
    auto parent = tempo::Setlist::named("Parent");
    parent.then(tempo::wpi::command(calibrate));
    parent.drive(tempo::Composer::start_at(kOpenFloor).to(frc::Translation2d{3_m, 2_m}));
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, parent);
    frc2::Command* option = chooser.GetSelected();

    scheduler.Schedule(option);
    int before = commands_;
    for (int i = 0; i < 3; ++i) timing.run();
    EXPECT_TRUE(scheduler.IsScheduled(option)) << "the step ended the auto it runs in";
    EXPECT_GT(commands_, before);
    scheduler.Cancel(option);

    parent.start();
    before = commands_;
    for (int i = 0; i < 3; ++i) tempo::Tempo::update();
    EXPECT_FALSE(parent.is_finished()) << "the step ended the auto it runs in";
    EXPECT_GT(commands_, before);
    parent.cancel();
}

// every pair of ways to run one calibration, in each order: the later run
// takes over, the earlier one is left neither scheduled nor stuck, a group that
// lost its run goes on, and every native run is ended and reports once.
TEST_F(TempoAutosPopulateTest, OneCalibrationRunHoweverItStarts) {
    enum class Way { Start, Schedule, Option, Command, Group };
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    SteppedTiming timing;
    bind(nullptr);
    auto calibrate = tempo::TempoCalibration::translation();
    const auto step = tempo::detail::CalibrationAccess::step(calibrate);
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, calibrate);
    frc2::Command* option = chooser.GetSelected();
    auto command = tempo::wpi::command(calibrate);
    int after_group = 0;
    auto group = frc2::cmd::Sequence(tempo::wpi::command(calibrate),
                                     frc2::cmd::RunOnce([&after_group] { ++after_group; }));
    std::set<const frc2::Command*> seen;
    const std::string name = calibrate.name();
    scheduler_callbacks().executed = [&seen, &name](const frc2::Command& executed) {
        if (executed.GetName() == name) seen.insert(&executed);
    };
    const auto begin = [&](Way way) {
        switch (way) {
            case Way::Start: calibrate.start(); break;
            case Way::Schedule: calibrate.schedule(); break;
            case Way::Option: scheduler.Schedule(option); break;
            case Way::Command: scheduler.Schedule(command); break;
            case Way::Group: scheduler.Schedule(group); break;
        }
    };
    const auto loop = [&] {
        tempo::Tempo::update();
        timing.run();
    };
    const auto end_all = [&] {
        scheduler.Cancel(option);
        scheduler.Cancel(command);
        scheduler.Cancel(group);
        calibrate.cancel();
        tempo::Tempo::stop();
        timing.run();
    };

    tempo_test::ConsoleCapture capture(stdout);
    calibrate.start();
    calibrate.cancel();
    int runs = 1;
    const std::vector<Way> ways{Way::Start, Way::Schedule, Way::Option, Way::Command, Way::Group};
    for (const Way first : ways) {
        for (const Way second : ways) {
            if (first == second) continue;
            const std::string pair = "way " + std::to_string(static_cast<int>(first)) +
                                     " then way " + std::to_string(static_cast<int>(second));
            const int groups = after_group;
            begin(first);
            loop();
            begin(second);
            runs += 2;
            for (int i = 0; i < 2; ++i) loop();
            seen.clear();
            const int outputs = commands_;
            loop();
            EXPECT_EQ(seen.size(), second == Way::Start || second == Way::Group ? 0u : 1u)
                << pair << ": the commands still running the calibration";
            EXPECT_EQ(commands_ - outputs, 1) << pair << ": the drive outputs of one loop";
            EXPECT_EQ(tempo::detail::step_finished(*step), second != Way::Start) << pair;
            EXPECT_EQ(scheduler.IsScheduled(group.get()), second == Way::Group) << pair;
            EXPECT_EQ(after_group - groups, first == Way::Group ? 1 : 0)
                << pair << ": the group that lost its run did not go on";
            end_all();
        }
    }
    (void)calibrate.result();
    const std::string printed = capture.finish();
    // the capture holds GoogleTest's own lines for the failures above.
    if (HasFailure()) std::cout << printed;
    int reports = 0;
    const std::string line = "Calibration stopped";
    for (std::size_t at = printed.find(line); at != std::string::npos;
         at = printed.find(line, at + 1)) {
        ++reports;
    }
    EXPECT_EQ(reports, runs) << "a native run was replaced without being ended";
}

// WPILib cancels a command being freed without reaching its `End`, so the next
// run ends the native calibration that command left behind.
TEST_F(TempoAutosPopulateTest, TheNextRunEndsACalibrationWhoseCommandWasFreed) {
    SteppedTiming timing;
    bind(nullptr);
    auto calibrate = tempo::TempoCalibration::translation();
    tempo_test::ConsoleCapture capture(stdout);
    {
        auto command = tempo::wpi::command(calibrate);
        frc2::CommandScheduler::GetInstance().Schedule(command);
        timing.run();
    }
    calibrate.start();
    tempo::Tempo::update();
    calibrate.cancel();
    (void)calibrate.result();
    const std::string printed = capture.finish();
    int reports = 0;
    const std::string line = "Calibration stopped";
    for (std::size_t at = printed.find(line); at != std::string::npos;
         at = printed.find(line, at + 1)) {
        ++reports;
    }
    EXPECT_EQ(reports, 2) << "the freed command's native run was replaced without being ended";
}

TEST_F(TempoAutosPopulateTest, AResetClearsARunningOption) {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    TestSubsystem drive;
    bind(&drive);
    auto taxi = named_route("Taxi");
    Chooser& chooser = make_chooser();
    populate_with_default(chooser, taxi);
    frc2::Command* option = chooser.GetSelected();
    scheduler.Schedule(option);
    ASSERT_TRUE(scheduler.IsScheduled(option));

    tempo::wpi::Setlist::reset_for_testing();
    EXPECT_EQ(scheduler.Requiring(&drive), nullptr);
    EXPECT_EQ(tempo::TempoAutos::selected(), nullptr)
        << "a freed option still answers for its auto";
    EXPECT_NO_THROW(scheduler.Run());
}

}  // namespace
