#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <frc/DriverStation.h>
#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/SimHooks.h>
#include <frc/event/EventLoop.h>
#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/StructTopic.h>
#include <frc2/command/CommandHelper.h>
#include <frc2/command/CommandPtr.h>
#include <frc2/command/CommandScheduler.h>
#include <frc2/command/Commands.h>
#include <frc2/command/SubsystemBase.h>
#include <frc2/command/button/Trigger.h>
#include <gtest/gtest.h>
#include <wpi/StackTrace.h>

#include "ConsoleCapture.h"
#include "tempo/Setlist.h"
#include "tempo/Tempo.h"
#include "../../../../../../cpp/src/internal/AllianceSource.h"
#include "../../../../../../cpp/src/internal/AutoRegistry.h"
#include "../../../../../../cpp/src/internal/DirectRuns.h"
#include "tempo/wpi/TempoLogging.h"
#include "../../../../../../cpp/src/internal/ComposerAccess.h"
#include "../../../../../../cpp/src/internal/RouteSteps.h"
#include "../../../../../../cpp/src/internal/SetlistAccess.h"
#include "../../../../../../cpp/src/wpi/internal/DirectCommandRetention.h"
#include "../../../../../../cpp/src/wpi/internal/SegmentFailureWatchdog.h"
#include "tempo/wpi/Setlist.h"
#include "tempo/wpi/TempoAutos.h"
#include "tempo/wpi/TempoCommand.h"

namespace {

class ContractCommand final
    : public frc2::CommandHelper<frc2::Command, ContractCommand> {
 public:
  ContractCommand(bool runs_disabled, InterruptionBehavior interruption,
                  frc2::Subsystem* requirement = nullptr)
      : runs_disabled_(runs_disabled), interruption_(interruption) {
    if (requirement) AddRequirements(requirement);
  }

  bool RunsWhenDisabled() const override { return runs_disabled_; }
  InterruptionBehavior GetInterruptionBehavior() const override {
    return interruption_;
  }

 private:
  bool runs_disabled_;
  InterruptionBehavior interruption_;
};

class TestSubsystem final : public frc2::SubsystemBase {
 public:
  TestSubsystem() = default;
};

class CallbackSubsystem final : public frc2::Subsystem {
 public:
  CallbackSubsystem(std::function<void()> periodic,
                    std::function<void()> simulation_periodic)
      : periodic_(std::move(periodic)),
        simulation_periodic_(std::move(simulation_periodic)) {}

  void Periodic() override {
    ++periodic_count;
    if (periodic_) periodic_();
  }

  void SimulationPeriodic() override {
    ++simulation_periodic_count;
    if (simulation_periodic_) simulation_periodic_();
  }

  int periodic_count = 0;
  int simulation_periodic_count = 0;

 private:
  std::function<void()> periodic_;
  std::function<void()> simulation_periodic_;
};

class SchedulerEnableGuard final {
 public:
  SchedulerEnableGuard() = default;
  ~SchedulerEnableGuard() {
    frc2::CommandScheduler::GetInstance().Enable();
  }

  SchedulerEnableGuard(const SchedulerEnableGuard&) = delete;
  SchedulerEnableGuard& operator=(const SchedulerEnableGuard&) = delete;
};

class SchedulerActionCommand final
    : public frc2::CommandHelper<frc2::Command, SchedulerActionCommand> {
 public:
  explicit SchedulerActionCommand(
      std::function<void()> action, frc2::Subsystem* requirement = nullptr,
      InterruptionBehavior interruption = InterruptionBehavior::kCancelSelf)
      : action_(std::move(action)), interruption_(interruption) {
    if (requirement) AddRequirements(requirement);
  }

  void Execute() override {
    if (ran_) return;
    ran_ = true;
    action_();
  }
  bool RunsWhenDisabled() const override { return true; }
  InterruptionBehavior GetInterruptionBehavior() const override {
    return interruption_;
  }

 private:
  std::function<void()> action_;
  InterruptionBehavior interruption_;
  bool ran_ = false;
};

class SchedulerPollingCommand final
    : public frc2::CommandHelper<frc2::Command, SchedulerPollingCommand> {
 public:
  SchedulerPollingCommand(std::function<void()> action,
                          frc2::Subsystem* requirement,
                          InterruptionBehavior interruption)
      : action_(std::move(action)), interruption_(interruption) {
    AddRequirements(requirement);
  }

  void Execute() override { action_(); }
  bool RunsWhenDisabled() const override { return true; }
  InterruptionBehavior GetInterruptionBehavior() const override {
    return interruption_;
  }

 private:
  std::function<void()> action_;
  InterruptionBehavior interruption_;
};

class LifecycleActionCommand final
    : public frc2::CommandHelper<frc2::Command, LifecycleActionCommand> {
 public:
  LifecycleActionCommand(std::function<void()> initialize,
                         std::function<void()> execute,
                         std::function<void(bool)> end)
      : initialize_(std::move(initialize)),
        execute_(std::move(execute)),
        end_(std::move(end)) {}

  void Initialize() override {
    executed_ = false;
    initialize_();
  }
  void Execute() override {
    execute_();
    executed_ = true;
  }
  bool IsFinished() override { return executed_; }
  void End(bool interrupted) override { end_(interrupted); }
  bool RunsWhenDisabled() const override { return true; }

 private:
  std::function<void()> initialize_;
  std::function<void()> execute_;
  std::function<void(bool)> end_;
  bool executed_ = false;
};

class FiniteNativeCommand final
    : public frc2::CommandHelper<frc2::Command, FiniteNativeCommand> {
 public:
  FiniteNativeCommand(int* initialize_count, int* natural_end_count,
                      int* interrupted_end_count, int execute_limit = 1)
      : initialize_count_(initialize_count),
        natural_end_count_(natural_end_count),
        interrupted_end_count_(interrupted_end_count),
        execute_limit_(execute_limit) {}

  void Initialize() override {
    ++*initialize_count_;
    execute_count_ = 0;
  }
  void Execute() override { ++execute_count_; }
  bool IsFinished() override { return execute_count_ >= execute_limit_; }
  void End(bool interrupted) override {
    if (interrupted) ++*interrupted_end_count_;
    else ++*natural_end_count_;
  }
  bool RunsWhenDisabled() const override { return true; }

 private:
  int* initialize_count_;
  int* natural_end_count_;
  int* interrupted_end_count_;
  int execute_limit_;
  int execute_count_ = 0;
};

/// a mechanism command that runs until something ends it, counting its lifecycle.
class HeldCommand final : public frc2::CommandHelper<frc2::Command, HeldCommand> {
 public:
  explicit HeldCommand(frc2::Subsystem* requirement) { AddRequirements(requirement); }

  void Initialize() override { ++initialize_count; }
  void End(bool interrupted) override {
    if (interrupted) ++interrupted_end_count;
  }

  int initialize_count = 0;
  int interrupted_end_count = 0;
};

/// a default command that counts how often the scheduler starts it.
class DefaultCommand final : public frc2::CommandHelper<frc2::Command, DefaultCommand> {
 public:
  DefaultCommand(frc2::Subsystem* requirement, int* starts) : starts_(starts) {
    AddRequirements(requirement);
  }

  void Initialize() override { ++*starts_; }

 private:
  int* starts_;
};

/// a mechanism command that finishes after `execute_limit` executes, or never
/// when it is negative, counting its lifecycle. One built with `cancel_incoming`
/// refuses a newcomer on its subsystem; one built with `runs_disabled` keeps
/// running while the robot is disabled.
class MechanismCommand final : public frc2::CommandHelper<frc2::Command, MechanismCommand> {
 public:
  MechanismCommand(frc2::Subsystem* requirement, int execute_limit,
                   bool cancel_incoming = false, bool runs_disabled = false)
      : execute_limit_(execute_limit), cancel_incoming_(cancel_incoming),
        runs_disabled_(runs_disabled) {
    AddRequirements(requirement);
  }

  InterruptionBehavior GetInterruptionBehavior() const override {
    return cancel_incoming_ ? InterruptionBehavior::kCancelIncoming
                            : InterruptionBehavior::kCancelSelf;
  }
  bool RunsWhenDisabled() const override { return runs_disabled_; }

  void Initialize() override {
    ++initialize_count;
    execute_count = 0;
  }
  void Execute() override { ++execute_count; }
  bool IsFinished() override { return execute_limit_ >= 0 && execute_count >= execute_limit_; }
  void End(bool interrupted) override {
    if (interrupted) ++interrupted_end_count;
    else ++natural_end_count;
  }

  int initialize_count = 0;
  int execute_count = 0;
  int natural_end_count = 0;
  int interrupted_end_count = 0;

 private:
  int execute_limit_;
  bool cancel_incoming_;
  bool runs_disabled_;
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

/// open floor in the blue alliance zone, clear of the field's elements.
const frc::Pose2d kOpenFloor{2_m, 2_m, 0_rad};

/// a one-leg route from `kOpenFloor` that the robot, whose pose never moves,
/// cannot drive: the leg gives up after 0.1 s and starts `recover`.
tempo::Composer stalled_route(frc2::Command* recover) {
  auto path = tempo::Composer::start_at(kOpenFloor);
  path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}}).give_up_after(0.1).run_on_failure(recover);
  return path;
}

/// `stalled_route` with a second leg that gives up the same way and starts `second`.
tempo::Composer twice_stalled_route(frc2::Command* first, frc2::Command* second) {
  auto path = stalled_route(first);
  path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{3.0}}).give_up_after(0.1).run_on_failure(second);
  return path;
}

class FailureEvents final {
 public:
  void tick(int segment, bool stalled, std::optional<double> timeout_s,
            double elapsed_s, bool fallback) {
    if (!watchdog_.ShouldFire(segment, stalled, timeout_s, elapsed_s)) return;
    if (fallback) events_.push_back("fallback");
    events_.push_back("failed");
  }

  const std::vector<std::string>& events() const { return events_; }

 private:
  tempo::wpi::internal::SegmentFailureWatchdog watchdog_;
  std::vector<std::string> events_;
};

struct RecoverySchedulerHookCounts {
  std::size_t initialize_count = 0;
  std::size_t execute_count = 0;
  std::size_t finish_count = 0;
};

std::string read_source(const std::filesystem::path& path) {
  std::ifstream input(path);
  EXPECT_TRUE(input.good()) << path;
  std::ostringstream contents;
  contents << input.rdbuf();
  return contents.str();
}

std::string neutralize_cpp(const std::string& source) {
  std::string clean = source;
  enum class State { Code, LineComment, BlockComment, String };
  State state = State::Code;
  char quote = '\0';
  for (std::size_t i = 0; i < source.size(); ++i) {
    const char c = source[i];
    const char next = i + 1 < source.size() ? source[i + 1] : '\0';
    if (state == State::Code && c == '/' && next == '/') {
      clean[i] = clean[i + 1] = ' ';
      ++i;
      state = State::LineComment;
    } else if (state == State::Code && c == '/' && next == '*') {
      clean[i] = clean[i + 1] = ' ';
      ++i;
      state = State::BlockComment;
    } else if (state == State::Code && (c == '"' || c == '\'')) {
      quote = c;
      clean[i] = ' ';
      state = State::String;
    } else if (state == State::LineComment) {
      if (c == '\n') state = State::Code;
      else clean[i] = ' ';
    } else if (state == State::BlockComment) {
      if (c == '*' && next == '/') {
        clean[i] = clean[i + 1] = ' ';
        ++i;
        state = State::Code;
      } else if (c != '\n') {
        clean[i] = ' ';
      }
    } else if (state == State::String) {
      clean[i] = c == '\n' ? '\n' : ' ';
      if (c == '\\' && next != '\0') {
        clean[++i] = next == '\n' ? '\n' : ' ';
      } else if (c == quote) {
        state = State::Code;
      }
    }
  }
  return clean;
}

std::string function_body(const std::string& source,
                          const std::string& signature) {
  const std::size_t signature_pos = source.find(signature);
  EXPECT_NE(signature_pos, std::string::npos) << signature;
  if (signature_pos == std::string::npos) return {};
  const std::size_t open = source.find('{', signature_pos);
  EXPECT_NE(open, std::string::npos) << signature;
  if (open == std::string::npos) return {};
  int depth = 0;
  for (std::size_t i = open; i < source.size(); ++i) {
    if (source[i] == '{') ++depth;
    if (source[i] == '}' && --depth == 0) return source.substr(open, i - open + 1);
  }
  ADD_FAILURE() << "unbalanced function body: " << signature;
  return {};
}

class SetlistAdapterTest : public ::testing::Test {
 protected:
  void SetUp() override {
    // a leg's Speed level is a fraction of the live config's limits, resolved
    // when the leg is composed, so the core has to be configured before any
    // Composer below reaches its first to(...). The bundled pack comes with
    // this one-argument overload.
    tempo::detail::RobotConfig core_config;
    core_config.constraints = {5.0, 6.0, 7.0, 0.0, 0.0};
    core_config.robot_radius_m = 0.46;
    tempo::Tempo::configure(core_config);

    auto& scheduler = frc2::CommandScheduler::GetInstance();
    scheduler.CancelAll();
    scheduler.Run();
    tempo::wpi::Setlist::reset_for_testing();
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::NotifyNewData();
    // these tests make several Setlists under one name.
    tempo::TempoAutos::auto_register(false);
  }
  void TearDown() override {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    scheduler.CancelAll();
    scheduler.Run();
    tempo::wpi::Setlist::reset_for_testing();
    scheduler.Run();
    scheduler.Run();
    frc::sim::DriverStationSim::ResetData();
    frc::sim::DriverStationSim::NotifyNewData();
  }

  /// bind `drive`, whose pose reads `pose` whatever it is told to do.
  static void configure(frc2::Subsystem* drive = nullptr,
                        const frc::Pose2d& pose = {}) {
    frc2::Requirements requirements;
    if (drive) requirements = frc2::Requirements{drive};
    const frc::Pose2d fixed = pose;
    tempo::wpi::Setlist::configure(
        std::move(requirements), [fixed] { return fixed; },
        [](const frc::Pose2d&) {}, [](const frc::ChassisSpeeds&) {});
  }
};

TEST_F(SetlistAdapterTest, DeferredDriveMetadataResolvesAfterConfigure) {
  TestSubsystem drive;
  auto list = tempo::wpi::Setlist::named("Deferred");
  list.then(ContractCommand(false, frc2::Command::InterruptionBehavior::kCancelSelf,
                            &drive)
                .ToPtr());
  configure(&drive);

  auto definition = tempo::detail::SetlistAccess::freeze(list);
  const auto& requirements = tempo::detail::SetlistAccess::requirements(
      tempo::detail::SetlistAccess::metadata(*definition));
  ASSERT_TRUE(requirements.has_value());
  EXPECT_NE(std::find(requirements->begin(), requirements->end(),
                      tempo::detail::SetlistAccess::drive_requirement_token()),
            requirements->end());
}

TEST_F(SetlistAdapterTest, NestedDriveCommandsKeepSetlistRequirements) {
  TestSubsystem drive;
  configure(&drive);
  auto child = tempo::Setlist::named("child");
  child.then(ContractCommand(false, frc2::Command::InterruptionBehavior::kCancelSelf,
                             &drive)
                 .ToPtr());
  auto conflict = tempo::Setlist::named("conflict");
  conflict.parallel(
      child, ContractCommand(false, frc2::Command::InterruptionBehavior::kCancelSelf,
                             &drive)
                 .ToPtr());
  EXPECT_THROW((void)tempo::wpi::Setlist::command(conflict), std::invalid_argument);
  auto alias = tempo::Setlist::named("alias");
  alias.parallel(child, child);
  EXPECT_THROW((void)tempo::wpi::Setlist::command(alias), std::invalid_argument);
  auto repeated = tempo::Setlist::named("repeat");
  repeated.then(child).then(child);
  auto command = tempo::wpi::Setlist::command(repeated);
  EXPECT_TRUE(command.get()->HasRequirement(&drive));
}

// a route hook that needs a subsystem, followed by a step that needs it too.
// The auto requires the subsystem for its whole run and runs the hook itself,
// so the hook cannot cancel it through the scheduler.
TEST_F(SetlistAdapterTest, RouteHookAndLaterStepOnOneSubsystemBothRun) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive);
  HeldCommand spin(&intake);
  int stowed = 0;
  // a zero-length leg completes within its first ticks without driving.
  auto composer = tempo::Composer::start_at(0.0, 0.0, 0.0)
                      .to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}})
                      .run(0, 1, &spin);
  auto list = tempo::Setlist::named("Spin then stow");
  list.drive(composer).then(
      SchedulerActionCommand([&] { ++stowed; }, &intake).ToPtr().Until([&] {
        return stowed > 0;
      }));
  auto command = tempo::wpi::Setlist::command(list);
  EXPECT_TRUE(command.get()->HasRequirement(&intake));
  EXPECT_TRUE(command.get()->HasRequirement(&drive));

  scheduler.Schedule(command);
  for (int i = 0; i < 50 && command.IsScheduled(); ++i) scheduler.Run();

  EXPECT_FALSE(command.IsScheduled());
  EXPECT_EQ(stowed, 1);
  EXPECT_EQ(spin.initialize_count, 1);
  EXPECT_EQ(spin.interrupted_end_count, 1);
  EXPECT_FALSE(scheduler.IsScheduled(&spin));
}

// a cancel reaches every route of a Setlist compiled to frc2's groups, a route
// a link starts across a nested Setlist's boundary included: the route before
// it starts it on the loop it ends, before frc2's sequence reaches the nested
// Setlist.
TEST_F(SetlistAdapterTest, ACancelReachesRoutesStartedAcrossANestedSetlist) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  TestSubsystem drive;
  configure(&drive);
  for (const std::string cancel_at : {"brief", "last"}) {
    int brief_ends = 0;
    int last_ends = 0;
    bool started = false;
    // zero-length legs: each completes within its first ticks
    auto stay = [] {
      return tempo::Composer::start_at(0.0, 0.0, 0.0).to(
          frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}});
    };
    auto first = stay();
    auto brief = stay();
    brief.finally_do([&] { ++brief_ends; });
    auto last = stay();
    last.finally_do([&] { ++last_ends; });
    tempo::Setlist nested;
    nested.drive(brief)
        .run_before([&] { started = started || cancel_at == "brief"; })
        .end_when([] { return true; })
        .drive(last)
        .run_before([&] { started = started || cancel_at == "last"; });
    auto list = tempo::Setlist::named("nested cancel " + cancel_at);
    list.drive(first).then(nested);
    auto command = tempo::wpi::Setlist::command(list);
    scheduler.Schedule(command);
    for (int i = 0; i < 200 && command.IsScheduled() && !started; ++i) scheduler.Run();
    ASSERT_TRUE(started) << cancel_at << " never started";
    scheduler.Cancel(command);
    scheduler.Run();
    EXPECT_FALSE(command.IsScheduled());
    EXPECT_EQ(brief_ends, 1) << cancel_at;
    EXPECT_EQ(last_ends, cancel_at == "last" ? 1 : 0) << cancel_at;
  }
}

// one route as a command of its own: a teleop button's drive. A route with no
// start pose starts where the robot is; a supplier with no target ends the
// command without throwing.
TEST_F(SetlistAdapterTest, OneRouteIsACommandOfItsOwn) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  TestSubsystem drive;
  configure(&drive);
  auto command = tempo::wpi::command(tempo::Tempo::to(0.0, 0.0));
  EXPECT_TRUE(command.get()->HasRequirement(&drive));
  scheduler.Schedule(command);
  for (int i = 0; i < 2000 && command.IsScheduled(); ++i) {
    scheduler.Run();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_FALSE(command.IsScheduled()) << "the zero-length drive ends";

  auto supplied = tempo::wpi::command(
      tempo::Tempo::to([] { return frc::Pose2d{}; }));
  scheduler.Schedule(supplied);
  for (int i = 0; i < 2000 && supplied.IsScheduled(); ++i) {
    scheduler.Run();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_FALSE(supplied.IsScheduled()) << "a supplied target is driven to";

  auto failing = tempo::wpi::command(
      tempo::Tempo::to([] { return std::optional<frc::Translation2d>(); }));
  scheduler.Schedule(failing);
  EXPECT_NO_THROW(scheduler.Run());
  EXPECT_FALSE(failing.IsScheduled()) << "a supplier with no target ends the drive";
}

TEST_F(SetlistAdapterTest, DisabledAggregateUsesLogicalAnd) {
  configure();
  auto list = tempo::Setlist::named("Disabled AND");
  list.parallel(
      ContractCommand(true, frc2::Command::InterruptionBehavior::kCancelSelf).ToPtr(),
      ContractCommand(false, frc2::Command::InterruptionBehavior::kCancelSelf).ToPtr());
  auto command = tempo::wpi::Setlist::command(list);
  frc2::Command* root = command.get();
  ASSERT_NE(root, nullptr);
  EXPECT_FALSE(root->RunsWhenDisabled());
  EXPECT_EQ(root->GetInterruptionBehavior(),
            frc2::Command::InterruptionBehavior::kCancelSelf);
}

TEST_F(SetlistAdapterTest, InterruptionAggregateUsesCancelIncomingDominance) {
  configure();
  auto list = tempo::Setlist::named("Cancel incoming");
  list.parallel(
      ContractCommand(true, frc2::Command::InterruptionBehavior::kCancelSelf).ToPtr(),
      ContractCommand(true, frc2::Command::InterruptionBehavior::kCancelIncoming).ToPtr(),
      ContractCommand(true, frc2::Command::InterruptionBehavior::kCancelSelf).ToPtr());
  auto command = tempo::wpi::Setlist::command(list);
  frc2::Command* root = command.get();
  ASSERT_NE(root, nullptr);
  EXPECT_TRUE(root->RunsWhenDisabled());
  EXPECT_EQ(root->GetInterruptionBehavior(),
            frc2::Command::InterruptionBehavior::kCancelIncoming);
}

TEST_F(SetlistAdapterTest, AllEnabledCancelSelfAggregateControl) {
  configure();
  auto list = tempo::Setlist::named("All enabled control");
  list.parallel(
      ContractCommand(true, frc2::Command::InterruptionBehavior::kCancelSelf).ToPtr(),
      ContractCommand(true, frc2::Command::InterruptionBehavior::kCancelSelf).ToPtr());
  auto command = tempo::wpi::Setlist::command(list);
  frc2::Command* root = command.get();
  ASSERT_NE(root, nullptr);
  EXPECT_TRUE(root->RunsWhenDisabled());
  EXPECT_EQ(root->GetInterruptionBehavior(),
            frc2::Command::InterruptionBehavior::kCancelSelf);
}

TEST_F(SetlistAdapterTest, FrozenParentRejectsBeforeConsumingCommandPtr) {
  configure();
  auto list = tempo::Setlist::named("Frozen adapter parent");
  list.then(ContractCommand(
                true, frc2::Command::InterruptionBehavior::kCancelSelf)
                .ToPtr());
  tempo::detail::SetlistAccess::freeze(list);
  auto candidate = ContractCommand(
                       true, frc2::Command::InterruptionBehavior::kCancelSelf)
                       .ToPtr();
  EXPECT_THROW(list.then(std::move(candidate)), std::logic_error);
  EXPECT_TRUE(candidate);
}

TEST_F(SetlistAdapterTest, StallWithoutTimeoutAdvancesExactlyOnce) {
  FailureEvents policy;

  policy.tick(0, true, std::nullopt,
              std::numeric_limits<double>::quiet_NaN(), true);
  policy.tick(0, true, std::nullopt,
              std::numeric_limits<double>::quiet_NaN(), true);

  EXPECT_EQ(policy.events(), (std::vector<std::string>{"fallback", "failed"}));
}

TEST_F(SetlistAdapterTest, TimeoutWithoutStallAdvancesExactlyOnce) {
  FailureEvents policy;

  policy.tick(0, false, 2.0, 1.99, false);
  policy.tick(0, false, 2.0, 2.0, false);
  policy.tick(0, false, 2.0, 3.0, false);
  policy.tick(1, false, 2.0, 2.0, false);

  EXPECT_EQ(policy.events(), (std::vector<std::string>{"failed", "failed"}));
}

TEST_F(SetlistAdapterTest, NeitherStallNorTimeoutDoesNotAdvance) {
  FailureEvents policy;

  policy.tick(0, false, std::nullopt,
              std::numeric_limits<double>::quiet_NaN(), true);
  policy.tick(0, false, 5.0, 4.99, true);

  EXPECT_TRUE(policy.events().empty());
}

TEST_F(SetlistAdapterTest, DirectAndNestedRoutesShareUniversalWatchdog) {
  auto root = std::filesystem::path(__FILE__).parent_path();
  for (int i = 0; i < 6; ++i) root = root.parent_path();

  const std::string setlist_source = neutralize_cpp(
      read_source(root / "cpp/src/wpi/Setlist.cpp"));
  // a route inside a Setlist: the core assembles its Composer node through the
  // route compiler, and the adapter runs the step as a RouteStepCommand. A
  // route scheduled on its own runs a RouteCommandCore too.
  const std::string parts_body = function_body(setlist_source, "wpilib_tree_parts(");
  const std::string direct_body = function_body(
      setlist_source, "DirectRunnable compile_runnable");
  EXPECT_NE(parts_body.find("std::make_unique<RouteStepCommand>"), std::string::npos);
  EXPECT_NE(direct_body.find("RunnableKind::Composer"), std::string::npos);
  EXPECT_NE(direct_body.find("detail::RouteCommandCore"), std::string::npos);
  const std::string assembly_source = neutralize_cpp(
      read_source(root / "cpp/src/internal/TreeAssembly.h"));
  const std::string node_body = function_body(assembly_source, "Built assemble_node");
  EXPECT_NE(node_body.find("Kind::Composer"), std::string::npos);
  EXPECT_NE(node_body.find("compiler.compile"), std::string::npos);

  const std::string command_source = neutralize_cpp(
      read_source(root / "cpp/src/wpi/TempoCommand.cpp"));
  const std::string execute_body = function_body(
      command_source, "void TempoCommand::Execute");
  EXPECT_NE(execute_body.find("core_->execute"), std::string::npos);
  const std::string steps_source = neutralize_cpp(
      read_source(root / "cpp/src/internal/RouteSteps.cpp"));
  const std::string core_execute_body = function_body(
      steps_source, "void RouteCommandCore::execute");
  EXPECT_NE(core_execute_body.find("execution_->tick"), std::string::npos);
  const std::string execution_header = neutralize_cpp(
      read_source(root / "cpp/src/internal/RouteExecution.h"));
  const std::string execution_source = neutralize_cpp(
      read_source(root / "cpp/src/internal/RouteExecution.cpp"));
  const std::string tick_body = function_body(
      execution_source, "RobotSpeeds RouteExecution::tick");
  EXPECT_NE(execution_header.find("SegmentFailureWatchdog"), std::string::npos);
  EXPECT_NE(tick_body.find("route.wedged()"), std::string::npos);
  EXPECT_NE(tick_body.find("watchdog_.ShouldFire"), std::string::npos);
}

TEST_F(SetlistAdapterTest,
       DeferredDirectComposerRetentionSurvivesScheduleQueryCancelReschedule) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  TestSubsystem drive;
  configure(&drive);
  // a zero-length leg completes on its first tick, allowing the rounds below
  // to observe direct-command scheduling and completion without driving.
  auto composer = tempo::Composer::start_at(0.0, 0.0, 0.0)
                      .to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}});

  constexpr int kRounds = 8;
  int rounds = 0;
  bool all_queries_correct = true;
  std::size_t max_retained = 0;
  auto blocker = SchedulerPollingCommand(
                     [&] {
                       if (rounds >= kRounds ||
                           tempo::wpi::internal::
                                   direct_command_retained_count_for_testing() != 0) {
                         return;
                       }
                       composer.schedule();
                       all_queries_correct &= composer.is_scheduled();
                       composer.cancel();
                       all_queries_correct &= !composer.is_scheduled();
                       composer.schedule();
                       all_queries_correct &= composer.is_scheduled();
                       ++rounds;
                     },
                     &drive,
                     frc2::Command::InterruptionBehavior::kCancelIncoming)
                     .ToPtr();
  scheduler.Schedule(blocker);

  for (int turn = 0; turn < 64 && (rounds < kRounds ||
                                   tempo::wpi::internal::
                                           direct_command_retained_count_for_testing() != 0);
       ++turn) {
    scheduler.Run();
    max_retained = std::max(
        max_retained,
        tempo::wpi::internal::direct_command_retained_count_for_testing());
  }

  EXPECT_EQ(rounds, kRounds);
  EXPECT_TRUE(all_queries_correct);
  EXPECT_LE(max_retained, 2u);
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);
  blocker.Cancel();
  scheduler.Run();
}

TEST_F(SetlistAdapterTest,
       DeferredDirectSetlistRetentionSurvivesScheduleQueryCancelReschedule) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  configure();
  int initialize_count = 0;
  int natural_end_count = 0;
  int interrupted_end_count = 0;
  auto list = tempo::Setlist::named("Deferred command lifecycle");
  list.then(FiniteNativeCommand(&initialize_count, &natural_end_count,
                                &interrupted_end_count)
                .ToPtr());

  bool after_schedule = false;
  bool after_cancel = true;
  bool after_reschedule = false;
  auto requester = SchedulerActionCommand([&] {
                     list.schedule();
                     after_schedule = list.is_scheduled();
                     list.cancel();
                     after_cancel = list.is_scheduled();
                     list.schedule();
                     after_reschedule = list.is_scheduled();
                   }).ToPtr();
  scheduler.Schedule(requester);
  scheduler.Run();

  EXPECT_TRUE(after_schedule);
  EXPECT_FALSE(after_cancel);
  EXPECT_TRUE(after_reschedule);
  EXPECT_EQ(initialize_count, 2);
  EXPECT_EQ(interrupted_end_count, 1);
  EXPECT_EQ(natural_end_count, 0);
  EXPECT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);

  requester.Cancel();
  scheduler.Run();
  scheduler.Run();
  EXPECT_EQ(natural_end_count, 1);
  EXPECT_EQ(interrupted_end_count, 1);
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);

  configure();
  std::size_t retained_immediately_after_reset = 0;
  auto resetter = SchedulerActionCommand([&] {
                   list.schedule();
                   EXPECT_TRUE(list.is_scheduled());
                   tempo::wpi::Setlist::reset_for_testing();
                   retained_immediately_after_reset =
                       tempo::wpi::internal::
                           direct_command_retained_count_for_testing();
                 }).ToPtr();
  scheduler.Schedule(resetter);
  scheduler.Run();

  EXPECT_GT(retained_immediately_after_reset, 0u);
  resetter.Cancel();
  scheduler.Run();
  scheduler.Run();
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);
}

TEST_F(SetlistAdapterTest, DisabledDirectScheduleRetainsUntilEnableDrain) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SchedulerEnableGuard enable_guard;
  configure();
  auto list = tempo::Setlist::named("Disabled direct schedule");
  list.then(ContractCommand(
                true, frc2::Command::InterruptionBehavior::kCancelSelf)
                .ToPtr());

  scheduler.Disable();
  list.schedule();
  ASSERT_TRUE(list.is_scheduled());
  const std::size_t retained_while_disabled =
      tempo::wpi::internal::direct_command_retained_count_for_testing();
  ASSERT_GT(retained_while_disabled, 0u);

  scheduler.Run();
  EXPECT_TRUE(list.is_scheduled());
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(),
            retained_while_disabled);

  scheduler.Enable();
  scheduler.Run();
  EXPECT_FALSE(list.is_scheduled());
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);
}

TEST_F(SetlistAdapterTest, ResetKeepsDefaultOutputHistoryForNewRoutes) {
  configure();
  tempo::wpi::Setlist::reset_for_testing();
  auto listing = tempo::Setlist::named("Reset history").drive(
      tempo::Composer::start_at(kOpenFloor).to(3.0, 2.0));
  tempo::detail::SetlistAccess::freeze(listing);
  const auto direct = tempo::detail::SetlistAccess::direct_auto(listing);
  tempo::detail::prebuild_auto(direct);
  auto* root = tempo::detail::direct_root_for_testing(*direct);
  ASSERT_NE(root, nullptr);
  ASSERT_EQ(root->upcoming_routes().size(), 1u);
  // Reset clears the drive callbacks; a pending hold reaches that refusal
  // with a valid empty command history.
  EXPECT_THROW(root->upcoming_routes().front()->hold_at_rest(), std::bad_function_call);
  root->upcoming_routes().front()->discard_upcoming();
}

TEST_F(SetlistAdapterTest, DisabledPendingResetRetainsUntilEnableDrain) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SchedulerEnableGuard enable_guard;
  configure();
  auto list = tempo::Setlist::named("Disabled pending reset");
  list.then(ContractCommand(
                true, frc2::Command::InterruptionBehavior::kCancelSelf)
                .ToPtr());

  scheduler.Disable();
  list.schedule();
  ASSERT_TRUE(list.is_scheduled());
  ASSERT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);

  tempo::wpi::Setlist::reset_for_testing();
  EXPECT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);
  EXPECT_THROW(list.is_scheduled(), std::logic_error);

  configure();
  EXPECT_FALSE(list.is_scheduled());
  EXPECT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);

  scheduler.Enable();
  scheduler.Run();
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);
}

TEST_F(SetlistAdapterTest, RequirementRejectionCleanupCancelAllStillReaps) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  TestSubsystem drive;
  configure(&drive);
  // a zero-length leg completes on its first tick, allowing the rounds below
  // to observe direct-command scheduling and completion without driving.
  auto composer = tempo::Composer::start_at(0.0, 0.0, 0.0)
                      .to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}});

  auto blocker = SchedulerPollingCommand(
                     [] {}, &drive,
                     frc2::Command::InterruptionBehavior::kCancelIncoming)
                     .ToPtr();
  bool query_during_request = false;
  std::size_t retained_during_request = 0;
  auto requester = SchedulerActionCommand([&] {
                     composer.schedule();
                     query_during_request = composer.is_scheduled();
                     retained_during_request = tempo::wpi::internal::
                         direct_command_retained_count_for_testing();
                   }).ToPtr();
  scheduler.Schedule(blocker);
  scheduler.Schedule(requester);
  scheduler.Run();

  ASSERT_TRUE(query_during_request);
  ASSERT_GT(retained_during_request, 0u);
  ASSERT_TRUE(scheduler.IsScheduled(blocker));
  scheduler.CancelAll();
  EXPECT_TRUE(composer.is_scheduled());
  EXPECT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);

  scheduler.Run();
  EXPECT_FALSE(composer.is_scheduled());
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);
}

TEST_F(SetlistAdapterTest, NaturalCompletionCleanupCancelAllStillReaps) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  configure();
  int initialize_count = 0;
  int natural_end_count = 0;
  int interrupted_end_count = 0;
  auto list = tempo::Setlist::named("Natural completion cleanup cancellation");
  list.then(FiniteNativeCommand(&initialize_count, &natural_end_count,
                                &interrupted_end_count, 2)
                .ToPtr());

  list.schedule();
  ASSERT_TRUE(list.is_scheduled());
  scheduler.Run();
  ASSERT_TRUE(list.is_scheduled());
  ASSERT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);
  scheduler.Run();

  ASSERT_EQ(initialize_count, 1);
  ASSERT_EQ(natural_end_count, 1);
  ASSERT_EQ(interrupted_end_count, 0);
  ASSERT_FALSE(list.is_scheduled());
  ASSERT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);

  scheduler.CancelAll();
  EXPECT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);

  scheduler.Run();
  EXPECT_EQ(natural_end_count, 1);
  EXPECT_EQ(interrupted_end_count, 0);
  EXPECT_FALSE(list.is_scheduled());
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);
}

TEST_F(SetlistAdapterTest, NoSchedulerOwnedCleanupAccumulatesAcrossAdversarialCycles) {
  auto root = std::filesystem::path(__FILE__).parent_path();
  for (int i = 0; i < 6; ++i) root = root.parent_path();
  const std::string source = neutralize_cpp(
      read_source(root / "cpp/src/wpi/Setlist.cpp"));
  EXPECT_EQ(source.find("CleanupCommand"), std::string::npos);
  EXPECT_EQ(source.find("enqueue_cleanup"), std::string::npos);
  EXPECT_EQ(source.find("SetDefaultCommand"), std::string::npos);
  const std::size_t raw_schedule =
      source.find("Schedule(active->command.get())");
  EXPECT_NE(raw_schedule, std::string::npos);
  EXPECT_EQ(raw_schedule, source.rfind("Schedule(active->command.get())"));

  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SchedulerEnableGuard enable_guard;
  constexpr int kRounds = 8;
  std::size_t max_retained = 0;

  auto disabled = tempo::Setlist::named("Repeated disabled reset");
  disabled.then(ContractCommand(
                    true, frc2::Command::InterruptionBehavior::kCancelSelf)
                    .ToPtr());
  configure();
  for (int round = 0; round < kRounds; ++round) {
    scheduler.Disable();
    disabled.schedule();
    EXPECT_TRUE(disabled.is_scheduled());
    max_retained = std::max(
        max_retained,
        tempo::wpi::internal::direct_command_retained_count_for_testing());
    tempo::wpi::Setlist::reset_for_testing();
    EXPECT_THROW(disabled.is_scheduled(), std::logic_error);
    configure();
    EXPECT_FALSE(disabled.is_scheduled());
    scheduler.Enable();
    scheduler.Run();
    EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(),
              0u);
  }

  TestSubsystem drive;
  configure(&drive);
  // a zero-length leg completes on its first tick, allowing the rounds below
  // to observe direct-command scheduling and completion without driving.
  auto composer = tempo::Composer::start_at(0.0, 0.0, 0.0)
                      .to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}});
  for (int round = 0; round < kRounds; ++round) {
    auto blocker = SchedulerPollingCommand(
                       [] {}, &drive,
                       frc2::Command::InterruptionBehavior::kCancelIncoming)
                       .ToPtr();
    scheduler.Schedule(blocker);
    composer.schedule();
    EXPECT_TRUE(composer.is_scheduled());
    max_retained = std::max(
        max_retained,
        tempo::wpi::internal::direct_command_retained_count_for_testing());
    scheduler.CancelAll();
    EXPECT_TRUE(composer.is_scheduled());
    scheduler.Run();
    EXPECT_FALSE(composer.is_scheduled());
    EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(),
              0u);
  }

  int initialize_count = 0;
  int natural_end_count = 0;
  int interrupted_end_count = 0;
  auto finite = tempo::Setlist::named("Repeated natural completion");
  finite.then(FiniteNativeCommand(&initialize_count, &natural_end_count,
                                  &interrupted_end_count)
                  .ToPtr());
  configure();
  for (int round = 0; round < kRounds; ++round) {
    finite.schedule();
    EXPECT_TRUE(finite.is_scheduled());
    max_retained = std::max(
        max_retained,
        tempo::wpi::internal::direct_command_retained_count_for_testing());
    scheduler.Run();
    EXPECT_FALSE(finite.is_scheduled());
    EXPECT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(),
              0u);
    scheduler.CancelAll();
    scheduler.Run();
    EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(),
              0u);
  }
  EXPECT_LE(max_retained, 1u);
  EXPECT_EQ(initialize_count, kRounds);
  EXPECT_EQ(natural_end_count, kRounds);
  EXPECT_EQ(interrupted_end_count, 0);
}

TEST_F(SetlistAdapterTest, ReaperReregistersAfterUnregisterAllSubsystems) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SchedulerEnableGuard enable_guard;
  auto list = tempo::Setlist::named("Reaper registration recovery");
  list.then(ContractCommand(
                true, frc2::Command::InterruptionBehavior::kCancelSelf)
                .ToPtr());
  configure();
  scheduler.Run();
  tempo::wpi::internal::reset_direct_command_recovery_stats_for_testing();

  // once external code removes every subsystem and disables then
  // cancels the scheduler, no callback-free execution mechanism remains.
  // Retain the raw owner until an enabled Tempo boundary requests repair.
  scheduler.UnregisterAllSubsystems();
  scheduler.Disable();
  list.schedule();
  ASSERT_TRUE(list.is_scheduled());
  ASSERT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(),
            0u);
  scheduler.CancelAll();
  EXPECT_TRUE(list.is_scheduled());

  scheduler.Enable();
  const auto before =
      tempo::wpi::internal::direct_command_recovery_stats_for_testing();
  EXPECT_TRUE(list.is_scheduled());  // explicit enabled Tempo boundary
  scheduler.Run();
  const auto after_registration =
      tempo::wpi::internal::direct_command_recovery_stats_for_testing();
  EXPECT_EQ(after_registration.execute_count, before.execute_count + 1);
  EXPECT_TRUE(list.is_scheduled());
  EXPECT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(),
            0u);
  scheduler.Run();
  EXPECT_FALSE(list.is_scheduled());
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);

  // Registration repair requested from configure also remains a command-phase
  // operation and does not require a default/custom EventLoop binding.
  scheduler.UnregisterAllSubsystems();
  const auto before_configure =
      tempo::wpi::internal::direct_command_recovery_stats_for_testing();
  configure();
  scheduler.Run();
  EXPECT_EQ(tempo::wpi::internal::direct_command_recovery_stats_for_testing()
                .execute_count,
            before_configure.execute_count + 1);

  int initialize_count = 0;
  int natural_end_count = 0;
  int interrupted_end_count = 0;
  auto finite = tempo::Setlist::named("Lifecycle completion recovery");
  finite.then(FiniteNativeCommand(&initialize_count, &natural_end_count,
                                  &interrupted_end_count, 2)
                  .ToPtr());
  configure();
  finite.schedule();
  scheduler.Run();
  ASSERT_TRUE(finite.is_scheduled());
  scheduler.UnregisterAllSubsystems();
  scheduler.Run();
  EXPECT_FALSE(finite.is_scheduled());
  EXPECT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);
  scheduler.Run();
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);
  EXPECT_EQ(initialize_count, 1);
  EXPECT_EQ(natural_end_count, 1);
  EXPECT_EQ(interrupted_end_count, 0);
}

TEST_F(SetlistAdapterTest,
       PeriodicDirectApisDeferReaperRegistrationToCommandBoundary) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  int initialize_count = 0;
  int natural_end_count = 0;
  int interrupted_end_count = 0;
  auto list = tempo::Setlist::named("Periodic direct API matrix");
  list.then(FiniteNativeCommand(&initialize_count, &natural_end_count,
                                &interrupted_end_count, 64)
                .ToPtr());
  int probe_initialize_count = 0;
  int probe_natural_end_count = 0;
  int probe_interrupted_end_count = 0;
  auto probe = tempo::Setlist::named("Periodic cleanup boundary probe");
  probe.then(FiniteNativeCommand(&probe_initialize_count,
                                 &probe_natural_end_count,
                                 &probe_interrupted_end_count, 64)
                 .ToPtr());
  // a zero-length leg completes on its first tick, allowing the rounds below
  // to observe direct-command scheduling and completion without driving.
  auto composer = tempo::Composer::start_at(0.0, 0.0, 0.0)
                      .to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}});

  int round = 0;
  std::array<bool, 8> observed{};
  auto direct_action = [&] {
    switch (round) {
      case 0:
        configure();
        observed[round] = tempo::wpi::Setlist::is_configured();
        break;
      case 1:
        composer.schedule();
        observed[round] = composer.is_scheduled();
        break;
      case 2:
        observed[round] = !composer.is_scheduled();
        break;
      case 3:
        composer.cancel();
        observed[round] = !composer.is_scheduled();
        break;
      case 4:
        list.schedule();
        observed[round] = list.is_scheduled();
        break;
      case 5:
        observed[round] = list.is_scheduled();
        break;
      case 6:
        list.cancel();
        observed[round] = !list.is_scheduled();
        break;
      case 7:
        tempo::wpi::Setlist::reset_for_testing();
        configure();
        observed[round] = tempo::wpi::Setlist::is_configured();
        break;
    }
    probe.schedule();
    probe.cancel();
    ++round;
  };

  auto adversary =
      std::make_unique<CallbackSubsystem>(direct_action, std::function<void()>{});
  auto peer = std::make_unique<CallbackSubsystem>(std::function<void()>{},
                                                   std::function<void()>{});

  std::array<std::size_t, 8> retained_after{};
  for (int i = 0; i < 8; ++i) {
    scheduler.UnregisterAllSubsystems();
    scheduler.RegisterSubsystem(adversary.get());
    scheduler.RegisterSubsystem(peer.get());
    scheduler.Run();
    retained_after[i] =
        tempo::wpi::internal::direct_command_retained_count_for_testing();
  }

  EXPECT_EQ(round, 8);
  EXPECT_TRUE(std::all_of(observed.begin(), observed.end(),
                          [](bool value) { return value; }));
  EXPECT_EQ(adversary->periodic_count, 8);
  EXPECT_EQ(adversary->simulation_periodic_count, 8);
  EXPECT_EQ(peer->periodic_count, 8);
  EXPECT_EQ(peer->simulation_periodic_count, 8);
  EXPECT_EQ(initialize_count, 1);
  EXPECT_EQ(natural_end_count, 0);
  EXPECT_EQ(interrupted_end_count, 1);
  EXPECT_EQ(probe_initialize_count, 8);
  EXPECT_EQ(probe_natural_end_count, 0);
  EXPECT_EQ(probe_interrupted_end_count, 8);
  EXPECT_EQ(retained_after[0], 1u);
  EXPECT_GT(retained_after[3], 0u);
  EXPECT_GT(retained_after[6], 0u);

  scheduler.UnregisterAllSubsystems();
  scheduler.Enable();
  (void)list.is_scheduled();
  scheduler.Run();
  scheduler.Run();
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(),
            0u);
}

TEST_F(SetlistAdapterTest,
       SimulationPeriodicDirectApisDeferReaperRegistrationToCommandBoundary) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  int initialize_count = 0;
  int natural_end_count = 0;
  int interrupted_end_count = 0;
  auto list = tempo::Setlist::named("SimulationPeriodic direct API matrix");
  list.then(FiniteNativeCommand(&initialize_count, &natural_end_count,
                                &interrupted_end_count, 64)
                .ToPtr());
  int probe_initialize_count = 0;
  int probe_natural_end_count = 0;
  int probe_interrupted_end_count = 0;
  auto probe =
      tempo::Setlist::named("SimulationPeriodic cleanup boundary probe");
  probe.then(FiniteNativeCommand(&probe_initialize_count,
                                 &probe_natural_end_count,
                                 &probe_interrupted_end_count, 64)
                 .ToPtr());
  // a zero-length leg completes on its first tick, allowing the rounds below
  // to observe direct-command scheduling and completion without driving.
  auto composer = tempo::Composer::start_at(0.0, 0.0, 0.0)
                      .to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}});

  int round = 0;
  std::array<bool, 8> observed{};
  auto direct_action = [&] {
    switch (round) {
      case 0:
        configure();
        observed[round] = tempo::wpi::Setlist::is_configured();
        break;
      case 1:
        composer.schedule();
        observed[round] = composer.is_scheduled();
        break;
      case 2:
        observed[round] = !composer.is_scheduled();
        break;
      case 3:
        composer.cancel();
        observed[round] = !composer.is_scheduled();
        break;
      case 4:
        list.schedule();
        observed[round] = list.is_scheduled();
        break;
      case 5:
        observed[round] = list.is_scheduled();
        break;
      case 6:
        list.cancel();
        observed[round] = !list.is_scheduled();
        break;
      case 7:
        tempo::wpi::Setlist::reset_for_testing();
        configure();
        observed[round] = tempo::wpi::Setlist::is_configured();
        break;
    }
    probe.schedule();
    probe.cancel();
    ++round;
  };

  auto adversary = std::make_unique<CallbackSubsystem>(
      std::function<void()>{}, direct_action);
  auto peer = std::make_unique<CallbackSubsystem>(std::function<void()>{},
                                                   std::function<void()>{});

  std::array<std::size_t, 8> retained_after{};
  for (int i = 0; i < 8; ++i) {
    scheduler.UnregisterAllSubsystems();
    scheduler.RegisterSubsystem(adversary.get());
    scheduler.RegisterSubsystem(peer.get());
    scheduler.Run();
    retained_after[i] =
        tempo::wpi::internal::direct_command_retained_count_for_testing();
  }

  EXPECT_EQ(round, 8);
  EXPECT_TRUE(std::all_of(observed.begin(), observed.end(),
                          [](bool value) { return value; }));
  EXPECT_EQ(adversary->periodic_count, 8);
  EXPECT_EQ(adversary->simulation_periodic_count, 8);
  EXPECT_EQ(peer->periodic_count, 8);
  EXPECT_EQ(peer->simulation_periodic_count, 8);
  EXPECT_EQ(initialize_count, 1);
  EXPECT_EQ(natural_end_count, 0);
  EXPECT_EQ(interrupted_end_count, 1);
  EXPECT_EQ(probe_initialize_count, 8);
  EXPECT_EQ(probe_natural_end_count, 0);
  EXPECT_EQ(probe_interrupted_end_count, 8);
  EXPECT_EQ(retained_after[0], 1u);
  EXPECT_GT(retained_after[3], 0u);
  EXPECT_GT(retained_after[6], 0u);

  scheduler.UnregisterAllSubsystems();
  scheduler.Enable();
  (void)composer.is_scheduled();
  scheduler.Run();
  scheduler.Run();
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(),
            0u);
}

TEST_F(SetlistAdapterTest,
       RecoveryCommandRestoresSubsystemAfterUnregisterAndLoopClear) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  int initialize_count = 0;
  int natural_end_count = 0;
  int interrupted_end_count = 0;
  auto list = tempo::Setlist::named("Recovery loop independence");
  list.then(FiniteNativeCommand(&initialize_count, &natural_end_count,
                                &interrupted_end_count, 64)
                .ToPtr());

  configure();
  scheduler.Run();
  tempo::wpi::internal::reset_direct_command_recovery_stats_for_testing();

  frc::EventLoop custom_loop;
  bool trigger_value = false;
  bool initialize_query = false;
  bool execute_query = false;
  bool end_query = true;
  auto boundary = LifecycleActionCommand(
                      [&] {
                        list.schedule();
                        initialize_query = list.is_scheduled();
                      },
                      [&] { execute_query = list.is_scheduled(); },
                      [&](bool) {
                        list.cancel();
                        end_query = list.is_scheduled();
                      })
                      .ToPtr();
  frc2::Trigger(&custom_loop, [&] { return trigger_value; })
      .OnTrue(boundary.get());

  auto peer = std::make_unique<CallbackSubsystem>(std::function<void()>{},
                                                   std::function<void()>{});
  scheduler.UnregisterAllSubsystems();
  scheduler.RegisterSubsystem(peer.get());
  scheduler.SetActiveButtonLoop(&custom_loop);
  trigger_value = true;
  const auto before =
      tempo::wpi::internal::direct_command_recovery_stats_for_testing();
  scheduler.Run();

  EXPECT_TRUE(initialize_query);
  EXPECT_TRUE(execute_query);
  EXPECT_FALSE(end_query);
  EXPECT_EQ(initialize_count, 1);
  EXPECT_EQ(natural_end_count, 0);
  EXPECT_EQ(interrupted_end_count, 1);
  EXPECT_EQ(peer->periodic_count, 1);
  EXPECT_EQ(peer->simulation_periodic_count, 1);
  EXPECT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(),
            0u);
  EXPECT_EQ(tempo::wpi::internal::direct_command_recovery_stats_for_testing()
                .execute_count,
            before.execute_count + 1);

  custom_loop.Clear();
  scheduler.SetActiveButtonLoop(scheduler.GetDefaultButtonLoop());
  scheduler.GetDefaultButtonLoop()->Clear();
  scheduler.UnregisterAllSubsystems();
  scheduler.RegisterSubsystem(peer.get());
  const auto before_explicit_boundary =
      tempo::wpi::internal::direct_command_recovery_stats_for_testing();
  EXPECT_FALSE(list.is_scheduled());  // explicit later Tempo boundary
  scheduler.Run();
  EXPECT_EQ(peer->periodic_count, 2);
  EXPECT_EQ(peer->simulation_periodic_count, 2);
  EXPECT_GT(tempo::wpi::internal::direct_command_retained_count_for_testing(),
            0u);
  const auto after_explicit_boundary =
      tempo::wpi::internal::direct_command_recovery_stats_for_testing();
  EXPECT_EQ(after_explicit_boundary.execute_count,
            before_explicit_boundary.execute_count + 1);
  EXPECT_EQ(after_explicit_boundary.natural_end_count,
            before_explicit_boundary.natural_end_count + 1);
  EXPECT_EQ(after_explicit_boundary.interrupted_end_count,
            before_explicit_boundary.interrupted_end_count);

  scheduler.Run();
  EXPECT_EQ(peer->periodic_count, 3);
  EXPECT_EQ(peer->simulation_periodic_count, 3);
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(),
            0u);

  const auto quiescent =
      tempo::wpi::internal::direct_command_recovery_stats_for_testing();
  for (int idle = 0; idle < 2; ++idle) {
    scheduler.Run();
    const auto after_idle =
        tempo::wpi::internal::direct_command_recovery_stats_for_testing();
    EXPECT_EQ(after_idle.execute_count, quiescent.execute_count);
    EXPECT_EQ(after_idle.natural_end_count, quiescent.natural_end_count);
    EXPECT_EQ(after_idle.interrupted_end_count,
              quiescent.interrupted_end_count);
  }
  EXPECT_EQ(peer->periodic_count, 5);
  EXPECT_EQ(peer->simulation_periodic_count, 5);
}

TEST_F(SetlistAdapterTest,
       RecoveryCommandQuiescesAfterNaturalCompletionUntilNextTempoBoundary) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  // SetUp's reset boundary intentionally leaves one recovery occurrence
  // queued. Complete it before installing process-lifetime observer hooks so
  // this test counts only the configure boundary it owns.
  scheduler.Run();
  auto hook_counts = std::make_shared<RecoverySchedulerHookCounts>();
  const void* recovery_identity =
      tempo::wpi::internal::direct_command_recovery_identity_for_testing();
  scheduler.OnCommandInitialize([hook_counts, recovery_identity](
                                    const frc2::Command& command) {
    if (&command == recovery_identity) ++hook_counts->initialize_count;
  });
  scheduler.OnCommandExecute([hook_counts, recovery_identity](
                                 const frc2::Command& command) {
    if (&command == recovery_identity) ++hook_counts->execute_count;
  });
  scheduler.OnCommandFinish([hook_counts, recovery_identity](
                                const frc2::Command& command) {
    if (&command == recovery_identity) ++hook_counts->finish_count;
  });

  tempo::wpi::internal::reset_direct_command_recovery_stats_for_testing();
  configure();
  scheduler.Run();

  const auto first_stats =
      tempo::wpi::internal::direct_command_recovery_stats_for_testing();
  ASSERT_EQ(first_stats.execute_count, 1u);
  ASSERT_EQ(first_stats.natural_end_count, 1u);
  ASSERT_EQ(first_stats.interrupted_end_count, 0u);
  ASSERT_EQ(hook_counts->initialize_count, 1u);
  ASSERT_EQ(hook_counts->execute_count, 1u);
  ASSERT_EQ(hook_counts->finish_count, 1u);

  for (int idle = 0; idle < 4; ++idle) {
    scheduler.Run();
    const auto after_idle =
        tempo::wpi::internal::direct_command_recovery_stats_for_testing();
    EXPECT_EQ(after_idle.execute_count, first_stats.execute_count);
    EXPECT_EQ(after_idle.natural_end_count, first_stats.natural_end_count);
    EXPECT_EQ(after_idle.interrupted_end_count,
              first_stats.interrupted_end_count);
    EXPECT_EQ(hook_counts->initialize_count, 1u);
    EXPECT_EQ(hook_counts->execute_count, 1u);
    EXPECT_EQ(hook_counts->finish_count, 1u);
  }

  configure();  // explicit later Tempo boundary
  scheduler.Run();
  const auto second_stats =
      tempo::wpi::internal::direct_command_recovery_stats_for_testing();
  ASSERT_EQ(second_stats.execute_count, 2u);
  ASSERT_EQ(second_stats.natural_end_count, 2u);
  ASSERT_EQ(second_stats.interrupted_end_count, 0u);
  ASSERT_EQ(hook_counts->initialize_count, 2u);
  ASSERT_EQ(hook_counts->execute_count, 2u);
  ASSERT_EQ(hook_counts->finish_count, 2u);

  for (int idle = 0; idle < 2; ++idle) {
    scheduler.Run();
    const auto after_idle =
        tempo::wpi::internal::direct_command_recovery_stats_for_testing();
    EXPECT_EQ(after_idle.execute_count, second_stats.execute_count);
    EXPECT_EQ(after_idle.natural_end_count, second_stats.natural_end_count);
    EXPECT_EQ(after_idle.interrupted_end_count,
              second_stats.interrupted_end_count);
    EXPECT_EQ(hook_counts->initialize_count, 2u);
    EXPECT_EQ(hook_counts->execute_count, 2u);
    EXPECT_EQ(hook_counts->finish_count, 2u);
  }
}

TEST_F(SetlistAdapterTest,
       ActiveRunDisableCancelAllPreservesOwnersInBothOrders) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SchedulerEnableGuard enable_guard;
  configure();
  scheduler.Run();

  using CancelOrder =
      tempo::wpi::internal::DirectCommandCancelOrderForTesting;
  using CancelEvent = tempo::wpi::internal::DirectCommandCancelTraceEvent;
  const std::array<CancelOrder, 2> orders{
      CancelOrder::RecoveryFirst, CancelOrder::LifecycleFirst};

  for (std::size_t index = 0; index < orders.size(); ++index) {
    SCOPED_TRACE(index);
    int initialize_count = 0;
    int natural_end_count = 0;
    int interrupted_end_count = 0;
    auto list = tempo::Setlist::named(
        index == 0 ? "Active Run recovery-first"
                   : "Active Run lifecycle-first");
    list.then(FiniteNativeCommand(&initialize_count, &natural_end_count,
                                  &interrupted_end_count, 64)
                  .ToPtr());
    tempo::wpi::internal::reset_direct_command_cancel_trace_for_testing();
    auto adversary = SchedulerActionCommand([&, order = orders[index]] {
                       // if command iteration reaches recovery first, natural
                       // completion correctly quiesces it. Request one fresh
                       // bounded occurrence at this explicit Tempo boundary
                       // before forcing the chosen interrupted order.
                       EXPECT_TRUE(list.is_scheduled());
                       scheduler.Disable();
                       tempo::wpi::internal::
                           cancel_direct_commands_in_order_for_testing(order);
                       scheduler.CancelAll();
                     }).ToPtr();
    scheduler.Schedule(adversary);
    // keep recovery pending until the adversary executes. With natural
    // completion now quiescent, scheduling the adversary first is what makes
    // both explicit cancellation orders exercise interrupted recovery.
    list.schedule();
    ASSERT_TRUE(list.is_scheduled());
    scheduler.Run();

    const auto trace =
        tempo::wpi::internal::direct_command_cancel_trace_for_testing();
    ASSERT_GE(trace.size, 2u);
    if (orders[index] == CancelOrder::RecoveryFirst) {
      EXPECT_EQ(trace.events[0], CancelEvent::Recovery);
      EXPECT_EQ(trace.events[1], CancelEvent::Lifecycle);
    } else {
      EXPECT_EQ(trace.events[0], CancelEvent::Lifecycle);
      EXPECT_EQ(trace.events[1], CancelEvent::Recovery);
    }
    EXPECT_EQ(initialize_count, 1);
    EXPECT_EQ(natural_end_count, 0);
    EXPECT_EQ(interrupted_end_count, 1);
    EXPECT_FALSE(list.is_scheduled());
    EXPECT_GT(
        tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);

    scheduler.Enable();
    scheduler.Run();
    EXPECT_FALSE(list.is_scheduled());
    EXPECT_EQ(
        tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u);
  }
}

// the auto's steps finish while a recovery still runs. The root ends and
// schedules a tail that holds only the recovery's subsystem; the scheduler
// takes the tail up after its loop and before it returns default commands, so
// the drivetrain's default command runs at once and the intake's waits for the
// recovery.
TEST_F(SetlistAdapterTest, RecoveryTailTakesItsSubsystemsBeforeDefaultCommands) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive, kOpenFloor);
  int drive_defaults = 0;
  int intake_defaults = 0;
  drive.SetDefaultCommand(DefaultCommand(&drive, &drive_defaults).ToPtr());
  intake.SetDefaultCommand(DefaultCommand(&intake, &intake_defaults).ToPtr());
  MechanismCommand recover(&intake, 10);
  auto path = stalled_route(&recover);
  auto list = tempo::Setlist::named("Recovering");
  list.drive(path);
  auto command = tempo::wpi::Setlist::command(list);
  EXPECT_TRUE(command.get()->HasRequirement(&intake));

  scheduler.Schedule(command);
  for (int i = 0; i < 100 && command.IsScheduled(); ++i) timing.run();
  ASSERT_FALSE(command.IsScheduled()) << "the auto's steps never finished";

  EXPECT_EQ(command.get()->GetName(), "Recovering") << "the root is not named after its Setlist";
  frc2::Command* tail = scheduler.Requiring(&intake);
  ASSERT_NE(tail, nullptr) << "no tail holds the recovery's subsystem";
  EXPECT_EQ(tail->GetName(), recover.GetName());
  EXPECT_FALSE(tail->HasRequirement(&drive));
  EXPECT_EQ(drive_defaults, 1) << "the drivetrain's default command waits on the recovery";
  EXPECT_EQ(intake_defaults, 0) << "the intake's default command took it before the tail";
  EXPECT_EQ(recover.initialize_count, 1);
  EXPECT_EQ(recover.natural_end_count, 0) << "the recovery ended with the auto";

  for (int i = 0; i < 50 && scheduler.IsScheduled(tail); ++i) timing.run();
  EXPECT_EQ(recover.initialize_count, 1) << "the tail started the recovery again";
  EXPECT_EQ(recover.natural_end_count, 1);
  EXPECT_EQ(recover.interrupted_end_count, 0);
  EXPECT_EQ(intake_defaults, 1) << "the intake's default command returns once the tail ends";
  scheduler.CancelAll();
  scheduler.Run();
}

TEST_F(SetlistAdapterTest, TheDrivetrainIsFreeOnceTheRootFinishesWithARecoveryRunning) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive, kOpenFloor);
  MechanismCommand recover(&intake, -1);
  auto path = stalled_route(&recover);
  auto list = tempo::Setlist::named("Holding");
  list.drive(path);
  auto command = tempo::wpi::Setlist::command(list);

  scheduler.Schedule(command);
  for (int i = 0; i < 100 && command.IsScheduled(); ++i) timing.run();
  ASSERT_FALSE(command.IsScheduled()) << "the auto's steps never finished";
  frc2::Command* tail = scheduler.Requiring(&intake);
  ASSERT_NE(tail, nullptr);

  int driven = 0;
  auto next = SchedulerActionCommand([&] { ++driven; }, &drive).ToPtr();
  scheduler.Schedule(next);
  const int executed = recover.execute_count;
  for (int i = 0; i < 3; ++i) timing.run();
  EXPECT_EQ(driven, 1) << "a drive command could not start after the auto";
  EXPECT_TRUE(scheduler.IsScheduled(tail)) << "the drive command took the recovery's place";
  EXPECT_EQ(recover.initialize_count, 1);
  EXPECT_EQ(recover.interrupted_end_count, 0);
  EXPECT_EQ(recover.execute_count, executed + 3) << "the tail stopped running the recovery";

  scheduler.CancelAll();
  EXPECT_EQ(recover.interrupted_end_count, 1) << "cancelling the tail ends the recovery";
  scheduler.Run();
}

TEST_F(SetlistAdapterTest, TheRootAndItsLeavesRunThroughTheirCores) {
  auto root = std::filesystem::path(__FILE__).parent_path();
  for (int i = 0; i < 6; ++i) root = root.parent_path();
  const std::string setlist_source = neutralize_cpp(
      read_source(root / "cpp/src/wpi/Setlist.cpp"));
  // the root's loop, its recovery tail and its early-end cleanup live in
  // RootRunCore, which ctest drives; the adapter command forwards, and hands a
  // tail to the scheduler.
  const std::string root_command = function_body(
      setlist_source, "class FreshRootCommand");
  EXPECT_NE(root_command.find("detail::RootRunCore"), std::string::npos);
  EXPECT_NE(root_command.find("detail::HandOffCommand"), std::string::npos);
  EXPECT_NE(root_command.find("owner_.is_finished()"), std::string::npos);
  EXPECT_NE(root_command.find("owner_.end("), std::string::npos);
  EXPECT_EQ(root_command.find("run_->"), std::string::npos)
      << "the root adapter runs the auto's recoveries itself";
  const std::string leaf = function_body(setlist_source, "class DelegatingCommand");
  EXPECT_NE(leaf.find("detail::CommandLeafCore"), std::string::npos);
  EXPECT_NE(leaf.find("leaf_->initialize()"), std::string::npos);
  const std::string lifecycle = function_body(setlist_source, "class LifecycleCommand");
  EXPECT_NE(lifecycle.find("identity_->wrapper = this"), std::string::npos)
      << "a direct schedule's wrapper does not tell the command inside that it runs directly";
  EXPECT_EQ(setlist_source.find("dynamic_cast"), std::string::npos)
      << "the adapter tells wrappers apart by type rather than by who scheduled them";
  const std::string compile = function_body(setlist_source, "compile_definition(");
  EXPECT_NE(compile.find("detail::assemble_tree"), std::string::npos)
      << "the adapter assembles the tree itself instead of through the core";

  const std::string steps_source = neutralize_cpp(
      read_source(root / "cpp/src/internal/RouteSteps.cpp"));
  const std::string finished = function_body(
      steps_source, "bool RootRunCore::run_finished");
  EXPECT_NE(finished.find("runs_directly"), std::string::npos);
  const std::string ended = function_body(steps_source, "void RootRunCore::end_run");
  EXPECT_NE(ended.find("close()"), std::string::npos)
      << "an ended root leaves its run open to the steps still on the stack";
  const std::string finished_end = function_body(steps_source, "void RootRunCore::finish_end");
  EXPECT_NE(finished_end.find("schedule_tail"), std::string::npos);
  EXPECT_NE(finished_end.find("discard_upcoming"), std::string::npos);
}

// the auto's steps finish while two recoveries run; each goes on in its own
// tail. A driver command on one subsystem ends that recovery alone, its tail is
// freed on the next loop, and an operator command on the subsystem of a
// recovery that refuses interruption does not start.
TEST_F(SetlistAdapterTest, SetlistScheduleHandsEachRecoveryToItsOwnTail) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  TestSubsystem leds;
  configure(&drive, kOpenFloor);
  MechanismCommand clear(&intake, -1);
  MechanismCommand flash(&leds, -1, true);
  auto path = twice_stalled_route(&clear, &flash);
  auto list = tempo::Setlist::named("Two recoveries");
  list.drive(path);
  // two loops register the reaper and free what earlier tests left behind.
  timing.run();
  timing.run();
  const std::size_t tails_before = tempo::wpi::internal::recovery_tails_alive_for_testing();

  list.schedule();
  for (int i = 0; i < 100 && list.is_scheduled(); ++i) timing.run();
  ASSERT_FALSE(list.is_scheduled()) << "the auto's steps never finished";

  frc2::Command* intake_tail = scheduler.Requiring(&intake);
  frc2::Command* leds_tail = scheduler.Requiring(&leds);
  ASSERT_NE(intake_tail, nullptr);
  ASSERT_NE(leds_tail, nullptr);
  EXPECT_NE(intake_tail, leds_tail) << "the recoveries share one tail";
  EXPECT_EQ(intake_tail->GetName(), clear.GetName());
  EXPECT_FALSE(intake_tail->HasRequirement(&leds));
  EXPECT_FALSE(intake_tail->HasRequirement(&drive));
  EXPECT_EQ(leds_tail->GetInterruptionBehavior(),
            frc2::Command::InterruptionBehavior::kCancelIncoming);
  EXPECT_EQ(scheduler.Requiring(&drive), nullptr) << "the drivetrain is still held";
  EXPECT_EQ(tempo::wpi::internal::recovery_tails_alive_for_testing(), tails_before + 2);

  auto driver = SchedulerPollingCommand([] {}, &intake,
                                        frc2::Command::InterruptionBehavior::kCancelSelf)
                    .ToPtr();
  scheduler.Schedule(driver);
  EXPECT_TRUE(driver.IsScheduled());
  EXPECT_EQ(clear.interrupted_end_count, 1) << "the driver command left the recovery running";
  EXPECT_EQ(flash.interrupted_end_count, 0) << "the other recovery ended too";
  EXPECT_EQ(scheduler.Requiring(&leds), leds_tail);
  timing.run();
  EXPECT_EQ(tempo::wpi::internal::recovery_tails_alive_for_testing(), tails_before + 1)
      << "the interrupted tail was never freed";

  auto operator_command =
      SchedulerPollingCommand([] {}, &leds, frc2::Command::InterruptionBehavior::kCancelSelf)
          .ToPtr();
  scheduler.Schedule(operator_command);
  EXPECT_FALSE(operator_command.IsScheduled()) << "the operator command took the lights";
  EXPECT_EQ(scheduler.Requiring(&leds), leds_tail);

  scheduler.CancelAll();
  EXPECT_EQ(flash.interrupted_end_count, 1);
  timing.run();
  EXPECT_EQ(tempo::wpi::internal::recovery_tails_alive_for_testing(), tails_before);
}

TEST_F(SetlistAdapterTest, ComposerScheduleHandsItsRecoveryToATail) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive, kOpenFloor);
  MechanismCommand recover(&intake, -1);
  auto path = stalled_route(&recover);

  path.schedule();
  for (int i = 0; i < 100 && path.is_scheduled(); ++i) timing.run();
  ASSERT_FALSE(path.is_scheduled()) << "the route never gave up";
  frc2::Command* tail = scheduler.Requiring(&intake);
  ASSERT_NE(tail, nullptr) << "the recovery ended with its route";
  EXPECT_EQ(tail->GetName(), recover.GetName());
  EXPECT_FALSE(tail->HasRequirement(&drive));
  EXPECT_EQ(scheduler.Requiring(&drive), nullptr) << "the drivetrain is still held";
  EXPECT_EQ(recover.initialize_count, 1);
  EXPECT_EQ(recover.interrupted_end_count, 0);

  scheduler.CancelAll();
  EXPECT_EQ(recover.interrupted_end_count, 1) << "cancelling the tail ends the recovery";
  timing.run();
}

// a root handed to the scheduler to own ends as a natural finish when it hands
// its recoveries off, so the scheduler frees it.
TEST_F(SetlistAdapterTest, ARootTheSchedulerOwnsIsFreedWhenItHandsOff) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive, kOpenFloor);
  MechanismCommand recover(&intake, -1);
  auto path = stalled_route(&recover);
  auto list = tempo::Setlist::named("Owned");
  list.drive(path);
  const std::size_t roots_before = tempo::wpi::internal::setlist_roots_alive_for_testing();
  scheduler.Schedule(tempo::wpi::Setlist::command(list));
  EXPECT_EQ(tempo::wpi::internal::setlist_roots_alive_for_testing(), roots_before + 1);
  for (int i = 0; i < 100 && recover.initialize_count == 0; ++i) timing.run();
  for (int i = 0; i < 100 &&
                  tempo::wpi::internal::setlist_roots_alive_for_testing() > roots_before;
       ++i) {
    timing.run();
  }
  EXPECT_EQ(tempo::wpi::internal::setlist_roots_alive_for_testing(), roots_before)
      << "the scheduler kept the root it owns after the hand-off";
  frc2::Command* tail = scheduler.Requiring(&intake);
  ASSERT_NE(tail, nullptr);
  EXPECT_EQ(recover.interrupted_end_count, 0);
  scheduler.CancelAll();
  timing.run();
}

// a decorator is a command around the auto, so the auto runs its recoveries to
// the end inside it and hands nothing off.
TEST_F(SetlistAdapterTest, ADecoratedRootKeepsItsRecoveriesUntilTheyFinish) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive, kOpenFloor);
  MechanismCommand recover(&intake, 10);
  auto path = stalled_route(&recover);
  auto list = tempo::Setlist::named("Decorated");
  list.drive(path);
  const std::vector<std::function<frc2::CommandPtr(frc2::CommandPtr)>> decorators{
      [](frc2::CommandPtr command) { return std::move(command).WithName("Named"); },
      [](frc2::CommandPtr command) { return std::move(command).FinallyDo([] {}); },
      [](frc2::CommandPtr command) { return std::move(command).IgnoringDisable(true); },
  };
  for (std::size_t d = 0; d < decorators.size(); ++d) {
    const int finished_before = recover.natural_end_count;
    auto command = decorators[d](tempo::wpi::Setlist::command(list));
    scheduler.Schedule(command);
    bool handed_off = false;
    for (int i = 0; i < 100 && command.IsScheduled(); ++i) {
      timing.run();
      frc2::Command* owner = scheduler.Requiring(&intake);
      handed_off = handed_off || (owner != nullptr && owner != command.get());
    }
    EXPECT_FALSE(command.IsScheduled()) << "decorator " << d << ": the auto never finished";
    EXPECT_FALSE(handed_off) << "decorator " << d << ": the recovery left the auto";
    EXPECT_EQ(recover.natural_end_count, finished_before + 1)
        << "decorator " << d << ": the auto finished before its recovery";
  }
  scheduler.CancelAll();
  timing.run();
}

// a route command built by hand schedules its hooks on its own; one on a
// subsystem the Setlist around it holds would cancel the auto, so it is
// skipped with a line naming the auto, and the auto runs on.
TEST_F(SetlistAdapterTest, AHandBuiltRouteInASetlistSkipsAHookOnASubsystemTheSetlistHolds) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  TestSubsystem drive;
  TestSubsystem intake;
  intake.SetName("Intake");
  configure(&drive);
  HeldCommand spin(&intake);
  spin.SetName("spin");
  int stowed = 0;
  // a zero-length leg completes within its first ticks without driving.
  auto path = tempo::Composer::start_at(0.0, 0.0, 0.0)
                  .to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}})
                  .run(0, 1, &spin);
  auto definition = tempo::detail::ComposerAccess::freeze(path);
  tempo::TempoCommand hand_built(
      frc2::Requirements{&drive}, [] { return frc::Pose2d{}; }, [](const frc::Pose2d&) {},
      [](const frc::ChassisSpeeds&) {},
      [definition] {
        return tempo::detail::ComposerAccess::new_runtime(
            definition, tempo::detail::OccurrenceResetPolicy::Authored);
      });
  auto list = tempo::Setlist::named("Hand built in an auto");
  list.then(std::move(hand_built).ToPtr())
      .then(SchedulerActionCommand([&] { ++stowed; }, &intake).ToPtr().Until([&] {
        return stowed > 0;
      }));
  auto command = tempo::wpi::Setlist::command(list);
  EXPECT_TRUE(command.get()->HasRequirement(&intake));

  tempo_test::ConsoleCapture stderr_capture(stderr);
  scheduler.Schedule(command);
  bool cancelled = false;
  for (int i = 0; i < 50 && command.IsScheduled(); ++i) {
    scheduler.Run();
    cancelled = cancelled || (!command.IsScheduled() && stowed == 0);
  }
  const std::string console = stderr_capture.finish();

  EXPECT_FALSE(cancelled) << "the hook cancelled the auto";
  EXPECT_EQ(stowed, 1) << "the step after the route never ran";
  EXPECT_EQ(spin.initialize_count, 0) << "the hook ran";
  EXPECT_NE(console.find("[Tempo] hook command 'spin' requires Intake, which"
                         " 'Hand built in an auto' holds; skipped"),
            std::string::npos)
      << console;
}

// once the steps finish, each tail is a command of its own: the disable between
// autonomous and teleop ends it unless its recovery runs while disabled.
TEST_F(SetlistAdapterTest, TheDisableEndsATailUnlessItsRecoveryRunsDisabled) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  TestSubsystem leds;
  configure(&drive, kOpenFloor);
  MechanismCommand clear(&intake, -1);
  MechanismCommand flash(&leds, -1, false, true);
  auto path = twice_stalled_route(&clear, &flash);
  auto list = tempo::Setlist::named("Into the disable");
  list.drive(path);
  auto command = tempo::wpi::Setlist::command(list);

  scheduler.Schedule(command);
  for (int i = 0; i < 100 && command.IsScheduled(); ++i) timing.run();
  ASSERT_FALSE(command.IsScheduled()) << "the auto's steps never finished";
  frc2::Command* intake_tail = scheduler.Requiring(&intake);
  frc2::Command* leds_tail = scheduler.Requiring(&leds);
  ASSERT_NE(intake_tail, nullptr);
  ASSERT_NE(leds_tail, nullptr);
  EXPECT_FALSE(intake_tail->RunsWhenDisabled());
  EXPECT_TRUE(leds_tail->RunsWhenDisabled());

  frc::sim::DriverStationSim::SetEnabled(false);
  frc::sim::DriverStationSim::NotifyNewData();
  timing.run();
  EXPECT_EQ(clear.interrupted_end_count, 1)
      << "the disable left running a recovery that does not run disabled";
  EXPECT_EQ(scheduler.Requiring(&intake), nullptr);
  EXPECT_EQ(flash.interrupted_end_count, 0) << "the disable ended a recovery that runs disabled";
  EXPECT_EQ(scheduler.Requiring(&leds), leds_tail);
  scheduler.CancelAll();
  timing.run();
}

// a hand-built route's recovery takes over from its own run hook: both
// are commands the route scheduled, so neither is skipped for the other.
TEST_F(SetlistAdapterTest, AHandBuiltRoutesRecoveryTakesOverFromItsHook) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  intake.SetName("Intake");
  configure(&drive, kOpenFloor);
  HeldCommand spin(&intake);
  spin.SetName("spin");
  MechanismCommand recover(&intake, 5);
  auto path = tempo::Composer::start_at(kOpenFloor);
  path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}})
      .run(0.0, &spin)
      .give_up_after(0.1)
      .run_on_failure(&recover);
  auto definition = tempo::detail::ComposerAccess::freeze(path);
  const frc::Pose2d fixed{kOpenFloor.Translation(), frc::Rotation2d{}};
  auto command = tempo::TempoCommand(
                     frc2::Requirements{&drive}, [fixed] { return fixed; },
                     [](const frc::Pose2d&) {}, [](const frc::ChassisSpeeds&) {},
                     [definition] {
                       return tempo::detail::ComposerAccess::new_runtime(
                           definition, tempo::detail::OccurrenceResetPolicy::Authored);
                     })
                     .ToPtr();

  tempo_test::ConsoleCapture stderr_capture(stderr);
  scheduler.Schedule(command);
  for (int i = 0; i < 100 && (command.IsScheduled() || scheduler.IsScheduled(&recover)); ++i) {
    timing.run();
  }
  const std::string console = stderr_capture.finish();

  EXPECT_FALSE(command.IsScheduled()) << "the route never gave up";
  EXPECT_EQ(spin.initialize_count, 1);
  EXPECT_EQ(spin.interrupted_end_count, 1) << "the recovery did not take over from the hook";
  EXPECT_EQ(recover.initialize_count, 1) << "the recovery never started";
  EXPECT_EQ(recover.natural_end_count, 1);
  EXPECT_EQ(console.find("skipped"), std::string::npos) << console;
}

// a hook a hand-built route scheduled gives way to later route hooks only while
// that schedule runs: the scheduler's finish callback ends it. Run again by an
// operator, the same command holds its subsystem like any other, and a later
// hand-built route's hook on it is skipped.
TEST_F(SetlistAdapterTest, AHookRunAgainByAnOperatorIsHeldLikeAnyOtherCommand) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  intake.SetName("Intake");
  configure(&drive, kOpenFloor);
  MechanismCommand spin(&intake, 5);
  spin.SetName("spin");
  HeldCommand grab(&intake);
  grab.SetName("grab");
  const frc::Pose2d fixed{kOpenFloor.Translation(), frc::Rotation2d{}};
  auto hand_built = [fixed, &drive](tempo::Composer& path) {
    auto definition = tempo::detail::ComposerAccess::freeze(path);
    return tempo::TempoCommand(
               frc2::Requirements{&drive}, [fixed] { return fixed; }, [](const frc::Pose2d&) {},
               [](const frc::ChassisSpeeds&) {},
               [definition] {
                 return tempo::detail::ComposerAccess::new_runtime(
                     definition, tempo::detail::OccurrenceResetPolicy::Authored);
               })
        .ToPtr();
  };
  auto first_path = tempo::Composer::start_at(kOpenFloor);
  first_path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}}).run(0, 1, &spin).give_up_after(0.3);
  auto second_path = tempo::Composer::start_at(kOpenFloor);
  second_path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}}).run(0, 1, &grab).give_up_after(0.1);
  auto first = hand_built(first_path);
  auto second = hand_built(second_path);

  tempo_test::ConsoleCapture stderr_capture(stderr);
  scheduler.Schedule(first);
  for (int i = 0; i < 100 && first.IsScheduled(); ++i) timing.run();
  const bool first_ended = !first.IsScheduled();
  const int spin_natural_ends = spin.natural_end_count;
  scheduler.Schedule(&spin);
  scheduler.Schedule(second);
  for (int i = 0; i < 100 && second.IsScheduled(); ++i) timing.run();
  const std::string console = stderr_capture.finish();

  EXPECT_TRUE(first_ended) << "the first route never gave up";
  EXPECT_EQ(spin_natural_ends, 1) << "the hook did not finish in its route's run";
  EXPECT_EQ(grab.initialize_count, 0) << "the hook took the operator's subsystem";
  EXPECT_EQ(spin.interrupted_end_count, 0) << "the operator's command was interrupted";
  EXPECT_NE(console.find("[Tempo] hook command 'grab' requires Intake, which 'spin' holds;"
                         " skipped"),
            std::string::npos)
      << console;
  scheduler.Cancel(&spin);
}

// two hooks fired on one loop on one subsystem, the first refusing
// interruption: the scheduler refuses the second, so it never counts as the
// route's. An operator running it later runs a command like any other, which a
// later hand-built hook on that subsystem does not take over.
TEST_F(SetlistAdapterTest, AHookTheSchedulerRefusedIsHeldWhenAnOperatorRunsIt) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  intake.SetName("Intake");
  configure(&drive, kOpenFloor);
  MechanismCommand hold(&intake, -1, /*cancel_incoming=*/true);
  hold.SetName("hold");
  MechanismCommand spin(&intake, -1);
  spin.SetName("spin");
  HeldCommand grab(&intake);
  grab.SetName("grab");
  const frc::Pose2d fixed{kOpenFloor.Translation(), frc::Rotation2d{}};
  auto hand_built = [fixed, &drive](tempo::Composer& path) {
    auto definition = tempo::detail::ComposerAccess::freeze(path);
    return tempo::TempoCommand(
               frc2::Requirements{&drive}, [fixed] { return fixed; }, [](const frc::Pose2d&) {},
               [](const frc::ChassisSpeeds&) {},
               [definition] {
                 return tempo::detail::ComposerAccess::new_runtime(
                     definition, tempo::detail::OccurrenceResetPolicy::Authored);
               })
        .ToPtr();
  };
  int loops = 0;
  auto first_path = tempo::Composer::start_at(kOpenFloor);
  first_path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}})
      .run(tempo::Condition::when([&loops] { return loops >= 3; }), &hold)
      .run(tempo::Condition::when([&loops] { return loops >= 3; }), &spin)
      .give_up_after(0.3);
  auto second_path = tempo::Composer::start_at(kOpenFloor);
  second_path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}}).run(0, 1, &grab).give_up_after(0.1);
  auto first = hand_built(first_path);
  auto second = hand_built(second_path);

  tempo_test::ConsoleCapture stderr_capture(stderr);
  scheduler.Schedule(first);
  for (; loops < 100 && first.IsScheduled(); ++loops) timing.run();
  const bool first_ended = !first.IsScheduled();
  const int spin_starts_in_route = spin.initialize_count;
  scheduler.Schedule(&spin);
  scheduler.Schedule(second);
  for (int i = 0; i < 100 && second.IsScheduled(); ++i) timing.run();
  const std::string console = stderr_capture.finish();

  EXPECT_TRUE(first_ended) << "the first route never gave up";
  EXPECT_EQ(hold.initialize_count, 1) << "the first hook did not start";
  EXPECT_EQ(hold.interrupted_end_count, 1) << "the first hook did not end with its route";
  EXPECT_EQ(spin_starts_in_route, 0) << "the scheduler started the refused hook";
  EXPECT_EQ(spin.initialize_count, 1) << "the operator's command did not start";
  EXPECT_EQ(grab.initialize_count, 0) << "the hook took the operator's subsystem";
  EXPECT_EQ(spin.interrupted_end_count, 0) << "the operator's command was interrupted";
  EXPECT_NE(console.find("[Tempo] hook command 'grab' requires Intake, which 'spin' holds;"
                         " skipped"),
            std::string::npos)
      << console;
  scheduler.Cancel(&spin);
}

// Tempo registers its reaper whenever it asks for it: with a direct schedule,
// a cancel, each is_scheduled() and every hook a hand-built route schedules.
// frc2 prints a warning for a subsystem registered twice, so every one of those
// stays quiet, and one made after the scheduler dropped every subsystem gets
// the reaper back, which then reaps the finished direct schedule.
TEST_F(SetlistAdapterTest, TempoRegistersItsReaperQuietly) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive, kOpenFloor);
  HeldCommand spin(&intake);
  auto list = tempo::Setlist::named("Quiet registration");
  list.then(ContractCommand(true, frc2::Command::InterruptionBehavior::kCancelSelf).ToPtr());
  const frc::Pose2d fixed{kOpenFloor.Translation(), frc::Rotation2d{}};
  auto path = tempo::Composer::start_at(kOpenFloor);
  path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}}).run(0, 1, &spin).give_up_after(0.1);
  auto definition = tempo::detail::ComposerAccess::freeze(path);
  auto route = tempo::TempoCommand(
                   frc2::Requirements{&drive}, [fixed] { return fixed; },
                   [](const frc::Pose2d&) {}, [](const frc::ChassisSpeeds&) {},
                   [definition] {
                     return tempo::detail::ComposerAccess::new_runtime(
                         definition, tempo::detail::OccurrenceResetPolicy::Authored);
                   })
                   .ToPtr();
  // the reaper's first registration, which no warning follows.
  EXPECT_FALSE(list.is_scheduled());
  timing.run();

  tempo_test::ConsoleCapture stdout_capture(stdout);
  for (int i = 0; i < 5; ++i) {
    EXPECT_FALSE(list.is_scheduled());
    timing.run();
  }
  list.schedule();
  timing.run();
  list.cancel();
  timing.run();
  scheduler.Schedule(route);
  for (int i = 0; i < 50 && route.IsScheduled(); ++i) timing.run();
  const bool route_ended = !route.IsScheduled();
  scheduler.UnregisterAllSubsystems();
  list.schedule();
  timing.run();
  list.cancel();
  timing.run();
  timing.run();
  const std::string out = stdout_capture.finish();

  EXPECT_TRUE(route_ended) << "the hand-built route never gave up";
  EXPECT_EQ(spin.initialize_count, 1) << "the route's hook never started";
  EXPECT_EQ(out.find("Tried to register an already-registered subsystem"), std::string::npos)
      << out;
  EXPECT_FALSE(list.is_scheduled());
  EXPECT_EQ(tempo::wpi::internal::direct_command_retained_count_for_testing(), 0u)
      << "the reaper did not run after every subsystem was unregistered";
}

// a race that ends a hand-built route on the loop its hook fires: the scheduler
// starts the hook at once, and the route cancels it as it ends, so nothing is
// left running.
TEST_F(SetlistAdapterTest, ARaceEndingAHandBuiltRouteOnItsHooksLoopLeavesNothingScheduled) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive);
  HeldCommand spin(&intake);
  int loops = 0;
  auto path = tempo::Composer::start_at(0.0, 0.0, 0.0);
  path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{0.0}})
      .run(tempo::Condition::when([&loops] { return loops >= 3; }), &spin);
  auto definition = tempo::detail::ComposerAccess::freeze(path);
  auto hand_built = tempo::TempoCommand(
                        frc2::Requirements{&drive}, [] { return frc::Pose2d{}; },
                        [](const frc::Pose2d&) {}, [](const frc::ChassisSpeeds&) {},
                        [definition] {
                          return tempo::detail::ComposerAccess::new_runtime(
                              definition, tempo::detail::OccurrenceResetPolicy::Authored);
                        })
                        .ToPtr();
  auto race = std::move(hand_built).RaceWith(frc2::cmd::WaitUntil([&loops] { return loops >= 3; }));

  scheduler.Schedule(race);
  for (; loops < 50 && race.IsScheduled(); ++loops) scheduler.Run();

  EXPECT_EQ(loops, 4) << "the race did not end on the hook's loop";
  EXPECT_EQ(spin.initialize_count, 1) << "the hook fired on the route's last loop never started";
  EXPECT_EQ(spin.interrupted_end_count, 1) << "the hook did not end with its route";
  EXPECT_FALSE(scheduler.IsScheduled(&spin)) << "the hook outlived its route";
  EXPECT_EQ(scheduler.Requiring(&intake), nullptr);
}

// a route holding at rest before its leg commands the same zero setpoint every
// loop, and the speeds consumer TempoLogging installed hears each of them, as
// WPILib ChassisSpeeds, once per loop.
TEST_F(SetlistAdapterTest, ASetpointHeldConstantIsLoggedEachLoop) {
  SteppedTiming timing;
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive, kOpenFloor);
  HeldCommand hold(&intake);
  const frc::Pose2d fixed{kOpenFloor.Translation(), frc::Rotation2d{}};
  auto path = tempo::Composer::start_at(kOpenFloor);
  path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}}).run_before(&hold);
  auto definition = tempo::detail::ComposerAccess::freeze(path);
  auto route = tempo::TempoCommand(
                   frc2::Requirements{&drive}, [fixed] { return fixed; },
                   [](const frc::Pose2d&) {}, [](const frc::ChassisSpeeds&) {},
                   [definition] {
                     return tempo::detail::ComposerAccess::new_runtime(
                         definition, tempo::detail::OccurrenceResetPolicy::Authored);
                   })
                   .ToPtr();
  std::vector<frc::ChassisSpeeds> logged;
  tempo::wpi::TempoLogging::speeds(
      [&logged](const frc::ChassisSpeeds& speeds) { logged.push_back(speeds); })
      .apply();

  frc2::CommandScheduler::GetInstance().Schedule(route);
  for (int loop = 0; loop < 20; ++loop) timing.run();
  route.Cancel();
  tempo::wpi::TempoLogging::off();
  int held = 0;
  for (const auto& speeds : logged) {
    if (speeds.vx.value() == 0.0 && speeds.vy.value() == 0.0) ++held;
  }
  EXPECT_EQ(hold.initialize_count, 1) << "the route never held for its hook";
  EXPECT_EQ(logged.size(), 20u) << "the setpoint is logged once a loop";
  EXPECT_GE(held, 15) << "the route never held one setpoint over several loops";
}

TEST_F(SetlistAdapterTest, BlankNameMatrixIsRejectedAtAuthoringTime) {
  constexpr std::array<const char*, 4> invalid_names{"", "   ", "\t", "\n"};
  for (const char* name : invalid_names) {
    EXPECT_THROW(tempo::wpi::Setlist::named(name), std::invalid_argument) << name;
  }
}

/// bind `drive` to a pose that an odometry reset moves and nothing else does,
/// recording each reset.
std::shared_ptr<std::vector<frc::Pose2d>> configure_tracking(frc2::Subsystem* drive,
                                                              const frc::Pose2d& start) {
  auto pose = std::make_shared<frc::Pose2d>(start);
  auto resets = std::make_shared<std::vector<frc::Pose2d>>();
  tempo::wpi::Setlist::configure(
      frc2::Requirements{drive}, [pose] { return *pose; },
      [pose, resets](const frc::Pose2d& at) {
        *pose = at;
        resets->push_back(at);
      },
      [](const frc::ChassisSpeeds&) {});
  return resets;
}

/// a route that resets odometry to `start` and ends there: a zero-length leg
/// completes within its first ticks without driving.
tempo::Composer standing_route(const frc::Pose2d& start) {
  return tempo::Composer::start_at(start).reset_odometry(true).to(start.Translation());
}

/// schedule `command` and run the scheduler until it ends or `loops` pass.
void run_to_end(frc2::CommandPtr& command, int loops = 300) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  scheduler.Schedule(command);
  for (int i = 0; i < loops && command.IsScheduled(); ++i) scheduler.Run();
}

// a branch checks once as the auto reaches it and runs one side; the side
// that runs is the auto's first route and resets odometry by its own setting.
TEST_F(SetlistAdapterTest, WhenRunsTheSideItsCheckPicksUnderTheScheduler) {
  for (const bool check : {true, false}) {
    TestSubsystem drive;
    auto resets = configure_tracking(&drive, frc::Pose2d{});
    auto yes = standing_route(kOpenFloor);
    auto no = standing_route(frc::Pose2d{units::meter_t{3.0}, units::meter_t{2.0}, frc::Rotation2d{units::radian_t{0.0}}});
    auto list = tempo::Setlist::named("pick");
    list.when([check] { return check; }, yes).otherwise(no);
    auto command = tempo::wpi::Setlist::command(list);
    run_to_end(command);
    EXPECT_FALSE(command.IsScheduled()) << "check " << check;
    ASSERT_EQ(resets->size(), 1u) << "check " << check;
    EXPECT_EQ(resets->front().X().value(), check ? kOpenFloor.X().value() : 3.0);
  }
}

// with no otherwise a false check runs nothing, yet the auto holds what the
// unrun side needs for its whole run.
TEST_F(SetlistAdapterTest, AFalseCheckWithoutOtherwiseRunsNothingUnderTheScheduler) {
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive);
  int ran = 0;
  auto list = tempo::Setlist::named("nothing");
  list.when([] { return false; }, frc2::cmd::RunOnce([&ran] { ++ran; }, {&intake}));
  auto command = tempo::wpi::Setlist::command(list);
  EXPECT_TRUE(command.get()->HasRequirement(&intake));
  run_to_end(command);
  EXPECT_FALSE(command.IsScheduled());
  EXPECT_EQ(ran, 0);
}

// the check is made when the auto reaches it, after the steps before it ran.
TEST_F(SetlistAdapterTest, TheCheckIsMadeWhenTheAutoReachesIt) {
  TestSubsystem drive;
  configure(&drive);
  bool has_coral = false;
  int scored = 0;
  int searched = 0;
  auto list = tempo::Setlist::named("checked late");
  list.then(frc2::cmd::RunOnce([&has_coral] { has_coral = true; }))
      .when([&has_coral] { return has_coral; }, frc2::cmd::RunOnce([&scored] { ++scored; }))
      .otherwise(frc2::cmd::RunOnce([&searched] { ++searched; }));
  auto command = tempo::wpi::Setlist::command(list);
  run_to_end(command);
  EXPECT_FALSE(command.IsScheduled());
  EXPECT_EQ(scored, 1);
  EXPECT_EQ(searched, 0);
}

// a path run with its own commands in each kind of group: a whole-run
// window in a sequence, run_after in a parallel group, run_before in a
// race, and a leg's run_after under a deadline.
TEST_F(SetlistAdapterTest, StepDriveCarriesItsCommandsThroughEveryGroupUnderTheScheduler) {
  TestSubsystem drive;
  TestSubsystem intake;
  TestSubsystem shooter;
  auto resets = configure_tracking(&drive, kOpenFloor);
  MechanismCommand spin(&intake, -1);
  MechanismCommand after(&intake, 3);
  MechanismCommand before(&intake, 3);
  MechanismCommand leg_after(&intake, 3);
  auto route = standing_route(kOpenFloor);
  int fed = 0;
  auto list = tempo::Setlist::named("groups");
  list.sequence(tempo::Step::drive(route).run(0, 1, &spin),
                frc2::cmd::RunOnce([&fed] { ++fed; }, {&shooter}))
      .parallel(tempo::Step::drive(route).run_after(&after),
                frc2::cmd::RunOnce([&fed] { ++fed; }, {&shooter}))
      .race(tempo::Step::drive(route).run_before(&before), frc2::cmd::Run([] {}, {&shooter}))
      .deadline(tempo::Step::drive(route).at(1).run_after(&leg_after),
                frc2::cmd::Run([] {}, {&shooter}));
  auto command = tempo::wpi::Setlist::command(list);
  EXPECT_TRUE(command.get()->HasRequirement(&intake));
  EXPECT_TRUE(command.get()->HasRequirement(&shooter));
  run_to_end(command);
  EXPECT_FALSE(command.IsScheduled());
  EXPECT_EQ(spin.initialize_count, 1);
  EXPECT_EQ(spin.interrupted_end_count, 1) << "the window ends with its run";
  EXPECT_EQ(after.natural_end_count, 1);
  EXPECT_EQ(before.natural_end_count, 1);
  EXPECT_EQ(leg_after.natural_end_count, 1);
  EXPECT_EQ(fed, 2);
  EXPECT_EQ(resets->size(), 1u) << "only the first route to start resets odometry";
}

// a nested Setlist runs in place, as a step of its own and as a group member.
TEST_F(SetlistAdapterTest, NestedSetlistsRunInPlaceUnderTheScheduler) {
  TestSubsystem drive;
  TestSubsystem intake;
  auto resets = configure_tracking(&drive, kOpenFloor);
  int nested_ran = 0;
  int inline_ran = 0;
  int beside = 0;
  auto nested = tempo::Setlist::named("nested");
  nested.drive(standing_route(kOpenFloor))
      .then(frc2::cmd::RunOnce([&nested_ran] { ++nested_ran; }));
  auto list = tempo::Setlist::named("outer");
  list.drive(standing_route(kOpenFloor))
      .then(nested)
      .parallel(tempo::Setlist::named("inline").then(
                    frc2::cmd::RunOnce([&inline_ran] { ++inline_ran; }, {&intake})),
                frc2::cmd::RunOnce([&beside] { ++beside; }));
  auto command = tempo::wpi::Setlist::command(list);
  run_to_end(command);
  EXPECT_FALSE(command.IsScheduled());
  EXPECT_EQ(nested_ran, 1);
  EXPECT_EQ(inline_ran, 1);
  EXPECT_EQ(beside, 1);
  EXPECT_EQ(resets->size(), 1u) << "the nested Setlist's route is not the auto's first";
}

// a whole-run window gives way to a leg's run_before on its subsystem and stays
// ended.
TEST_F(SetlistAdapterTest, AWholeRunWindowGivesWayToALegsRunBeforeUnderTheScheduler) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive);
  MechanismCommand spin(&intake, -1);
  MechanismCommand deploy(&intake, 5);
  // zero-length legs complete within their first ticks without driving.
  auto route = tempo::Composer::start_at(0.0, 0.0, 0.0);
  route.to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}});
  route.to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}});
  route.to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}});
  auto list = tempo::Setlist::named("Spin through the deploy");
  list.drive(route).run(0, 1, &spin).at(2).run_before(&deploy);
  auto command = tempo::wpi::Setlist::command(list);

  scheduler.Schedule(command);
  for (int i = 0; i < 100 && command.IsScheduled(); ++i) scheduler.Run();

  EXPECT_FALSE(command.IsScheduled());
  EXPECT_EQ(deploy.natural_end_count, 1);
  EXPECT_EQ(spin.initialize_count, 1) << "the window started again";
  EXPECT_EQ(spin.interrupted_end_count, 1);
}

// a whole-run window on the subsystem the last leg's run_after needs has ended
// by then and does not start again once that command finishes: the route is
// done by then.
TEST_F(SetlistAdapterTest, AWholeRunWindowDoesNotStartAgainAfterTheLastLegsRunAfter) {
  TestSubsystem drive;
  TestSubsystem roller;
  configure(&drive);
  MechanismCommand spin(&roller, -1);
  MechanismCommand stow(&roller, 5);
  auto route = tempo::Composer::start_at(0.0, 0.0, 0.0);
  route.to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}});
  route.to(frc::Translation2d{units::meter_t{0.0}, units::meter_t{0.0}});
  auto list = tempo::Setlist::named("Stow at the end");
  list.drive(route).run(0, 1, &spin).at(2).run_after(&stow);
  auto command = tempo::wpi::Setlist::command(list);
  run_to_end(command, 100);
  EXPECT_FALSE(command.IsScheduled());
  EXPECT_EQ(stow.natural_end_count, 1) << "the last leg's run_after never ran";
  EXPECT_EQ(spin.initialize_count, 1)
      << "the window started again after the last leg's run_after";
}

// a CommandPtr that holds nothing is refused with the text every binding
// shares, and a pass refused for it leaves a step editable.
TEST_F(SetlistAdapterTest, AnEmptyCommandPtrIsRefusedAndLeavesTheStepEditable) {
  TestSubsystem drive;
  TestSubsystem intake;
  configure(&drive);
  MechanismCommand spin(&intake, -1);
  auto empty = [] {
    frc2::CommandPtr command = frc2::cmd::None();
    frc2::CommandPtr taken = std::move(command);
    return command;
  };
  auto refuses = [](const std::string& message, const std::function<void()>& call) {
    try {
      call();
      ADD_FAILURE() << "expected: " << message;
    } catch (const std::invalid_argument& error) {
      EXPECT_EQ(std::string(error.what()), message);
    }
  };
  const std::string null_member =
      "[Tempo] a Setlist step is a Composer path, a command, an action, a Setlist or"
      " Step.drive(path); got null";
  auto step = tempo::Step::drive(standing_route(kOpenFloor));
  refuses(null_member, [&] { tempo::Setlist::named("x").parallel(step, empty()); });
  refuses(null_member, [&] { tempo::Setlist::named("x").when([] { return true; }, empty()); });
  refuses("[Tempo] a command or a Setlist is required here; got none",
          [&] { tempo::Setlist::named("x").then(empty()); });
  EXPECT_NO_THROW(step.run(0, 1, &spin));
  tempo::Setlist::named("taken").parallel(step, frc2::cmd::None());
  EXPECT_THROW(step.run_after(&spin), std::logic_error);
}

// the first route the auto starts resets odometry by its own setting,
// whichever route it is: here the route after a branch that ran nothing.
TEST_F(SetlistAdapterTest, OdometryResetsAtTheFirstRouteTheAutoStartsThroughABranch) {
  TestSubsystem drive;
  auto resets = configure_tracking(&drive, frc::Pose2d{});
  auto skipped = standing_route(kOpenFloor);
  auto after = standing_route(frc::Pose2d{units::meter_t{3.0}, units::meter_t{2.0}, frc::Rotation2d{units::radian_t{0.0}}});
  auto list = tempo::Setlist::named("skip");
  list.when([] { return false; }, skipped).drive(after);
  auto command = tempo::wpi::Setlist::command(list);
  run_to_end(command);
  EXPECT_FALSE(command.IsScheduled());
  ASSERT_EQ(resets->size(), 1u);
  EXPECT_EQ(resets->front().X().value(), 3.0);
  EXPECT_EQ(resets->front().Y().value(), 2.0);
}

/// bind `drive` to a pose that an odometry reset moves and nothing else does,
/// recording every speed the drive is commanded in `outputs`.
std::shared_ptr<frc::Pose2d> configure_recording(frc2::Subsystem* drive,
                                                 std::vector<frc::ChassisSpeeds>* outputs) {
  auto pose = std::make_shared<frc::Pose2d>();
  tempo::wpi::Setlist::configure(
      frc2::Requirements{drive}, [pose] { return *pose; },
      [pose](const frc::Pose2d& at) { *pose = at; },
      [outputs](const frc::ChassisSpeeds& speeds) { outputs->push_back(speeds); });
  return pose;
}

/// the alliance the simulated driver station reports, as the auto's alliance
/// source, for one test.
class DriverStationAlliance final {
 public:
  DriverStationAlliance() {
    tempo::detail::alliance_source_for_testing([] {
      const auto alliance = frc::DriverStation::GetAlliance();
      return alliance && *alliance == frc::DriverStation::Alliance::kRed
                 ? tempo::Alliance::Red
                 : tempo::Alliance::Blue;
    });
  }
  ~DriverStationAlliance() { tempo::detail::alliance_source_for_testing({}); }
  DriverStationAlliance(const DriverStationAlliance&) = delete;
  DriverStationAlliance& operator=(const DriverStationAlliance&) = delete;

  static void set(HAL_AllianceStationID station) {
    frc::sim::DriverStationSim::SetAllianceStationId(station);
    frc::sim::DriverStationSim::NotifyNewData();
  }
};

// the chooser hands out a Command*. tempo::wpi::warmup warms the command a
// Setlist hands out and a hand-built route command, and leaves any other
// command alone, a decorated auto included: the decorator, WithName among
// them, is not Tempo's.
TEST_F(SetlistAdapterTest, WarmupReachesTheCommandsTempoHandsOut) {
  TestSubsystem drive;
  configure(&drive, kOpenFloor);
  auto path = tempo::Composer::start_at(kOpenFloor).reset_odometry(true);
  path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}});
  auto list = tempo::Setlist::named("Warm");
  list.drive(path);
  auto root = tempo::wpi::Setlist::command(list);
  EXPECT_TRUE(tempo::wpi::warmup(root.get()));
  EXPECT_NE(dynamic_cast<tempo::wpi::Warmable*>(root.get()), nullptr);
  auto decorated = tempo::wpi::Setlist::command(list).WithTimeout(units::second_t{15.0});
  EXPECT_FALSE(tempo::wpi::warmup(decorated.get()));
  auto renamed = tempo::wpi::Setlist::command(list).WithName("Renamed");
  EXPECT_FALSE(tempo::wpi::warmup(renamed.get()));
  EXPECT_EQ(root.get()->GetName(), "Warm") << "the Setlist's command carries its name";
  auto none = frc2::cmd::None();
  EXPECT_FALSE(tempo::wpi::warmup(none.get()));
  EXPECT_FALSE(tempo::wpi::warmup(nullptr));

  auto definition = tempo::detail::ComposerAccess::freeze(path);
  const frc::Pose2d fixed{kOpenFloor.Translation(), frc::Rotation2d{}};
  auto hand_built = tempo::TempoCommand(
                        frc2::Requirements{&drive}, [fixed] { return fixed; },
                        [](const frc::Pose2d&) {}, [](const frc::ChassisSpeeds&) {},
                        [definition] {
                          return tempo::detail::ComposerAccess::new_runtime(
                              definition, tempo::detail::OccurrenceResetPolicy::Authored);
                        })
                        .ToPtr();
  EXPECT_TRUE(tempo::wpi::warmup(hand_built.get()));
}

namespace {

std::atomic<int> g_stack_traces{0};
std::thread::id g_traced_thread;

/// counts the traces the thread under test records.
std::string counting_stack_trace(int offset) {
  if (std::this_thread::get_id() == g_traced_thread) ++g_stack_traces;
  return wpi::GetStackTraceDefault(offset + 1);
}

/// counts this thread's stack traces while it lives.
class StackTraceCount final {
 public:
  StackTraceCount() {
    g_traced_thread = std::this_thread::get_id();
    g_stack_traces = 0;
    wpi::SetGetStackTraceImpl(&counting_stack_trace);
  }
  ~StackTraceCount() { wpi::SetGetStackTraceImpl(nullptr); }
  int traces() const { return g_stack_traces.load(); }
  StackTraceCount(const StackTraceCount&) = delete;
  StackTraceCount& operator=(const StackTraceCount&) = delete;
};

}  // namespace

// WPILib records a stack trace for each command a group or wrapper composes
// and for each CommandPtr moved from, and on a roboRIO each trace costs
// milliseconds of the loop that compiles. A Setlist's tree is built in place,
// so a compile records one trace per group member, and one for the group a
// nested Setlist's finally_do wraps, and none for anything else.
TEST_F(SetlistAdapterTest, ACompileRecordsAStackTraceOnlyForEachGroupMember) {
  TestSubsystem drive;
  configure(&drive, kOpenFloor);
  auto path = tempo::Composer::start_at(kOpenFloor);
  path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}});
  tempo::Setlist nested;
  nested.wait(units::second_t{0.1}).wait(units::second_t{0.1}).finally_do([] {});
  auto list = tempo::Setlist::named("Traces");
  list.drive(path)
      .parallel(frc2::cmd::None(), frc2::cmd::None())
      .race(frc2::cmd::None(), frc2::cmd::None())
      .deadline(frc2::cmd::None(), frc2::cmd::None())
      .wait(units::second_t{0.1})
      .then(nested);
  int traces = 0;
  {
    StackTraceCount count;
    auto root = tempo::wpi::Setlist::command(list);
    traces = count.traces();
  }
  // the outer sequence's six members, two each in the parallel, race and
  // deadline groups, the nested Setlist's two waits and the group its
  // finally_do wraps.
  EXPECT_EQ(traces, 15);
}

// warming never changes what the robot does. Under the scheduler an auto
// warmed from the disabled loop, a when/otherwise first so both sides plan
// ahead, commands exactly what the same auto commands cold, whichever side its
// check picks; the side that runs resets odometry, and a warmup while the auto
// runs changes nothing.
TEST_F(SetlistAdapterTest, AWarmedAutoCommandsWhatAColdOneDoesUnderTheScheduler) {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  for (const bool pick : {true, false}) {
    SteppedTiming timing;
    TestSubsystem drive;
    std::vector<frc::ChassisSpeeds> outputs;
    auto pose = configure_recording(&drive, &outputs);
    auto yes = tempo::Composer::start_at(kOpenFloor).reset_odometry(true);
    yes.to(frc::Translation2d{units::meter_t{4.0}, units::meter_t{2.0}});
    auto no = tempo::Composer::start_at(2.0, 3.0, 0.0).reset_odometry(true);
    no.to(frc::Translation2d{units::meter_t{4.0}, units::meter_t{3.0}});
    auto list = tempo::Setlist::named("Warm or cold");
    list.when([pick] { return pick; }, yes).otherwise(no);
    auto root = tempo::wpi::Setlist::command(list);

    auto run = [&](bool warm) {
      outputs.clear();
      *pose = frc::Pose2d{};
      if (warm) {
        for (int i = 0; i < 3; ++i) EXPECT_TRUE(tempo::wpi::warmup(root.get()));
      }
      scheduler.Schedule(root);
      EXPECT_TRUE(root.IsScheduled());
      for (int i = 0; i < 25 && root.IsScheduled(); ++i) {
        if (i == 10) tempo::wpi::warmup(root.get());
        timing.run();
      }
      const frc::Pose2d reset = *pose;
      root.Cancel();
      return std::make_pair(outputs, reset);
    };
    const auto [cold, cold_reset] = run(false);
    const auto [warm, warm_reset] = run(true);
    ASSERT_FALSE(cold.empty()) << "pick " << pick;
    ASSERT_EQ(warm.size(), cold.size()) << "pick " << pick;
    for (std::size_t i = 0; i < warm.size(); ++i) {
      EXPECT_NEAR(warm[i].vx.value(), cold[i].vx.value(), 1e-9) << "pick " << pick << " loop " << i;
      EXPECT_NEAR(warm[i].vy.value(), cold[i].vy.value(), 1e-9) << "pick " << pick << " loop " << i;
      EXPECT_NEAR(warm[i].omega.value(), cold[i].omega.value(), 1e-9)
          << "pick " << pick << " loop " << i;
    }
    EXPECT_EQ(warm_reset.Y().value(), pick ? 2.0 : 3.0) << "the side the check picked ran";
    EXPECT_EQ(cold_reset.Y().value(), warm_reset.Y().value());
  }
}

// a runtime warmed for one alliance is rebuilt by the next warmup once the
// driver station reports the other, and never driven.
TEST_F(SetlistAdapterTest, AWarmedAutoRebuildsForTheAllianceTheDriverStationReports) {
  TestSubsystem drive;
  configure(&drive, kOpenFloor);
  DriverStationAlliance alliance;
  DriverStationAlliance::set(HAL_AllianceStationID_kBlue1);
  auto path = tempo::Composer::start_at(kOpenFloor).reset_odometry(true);
  path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}});
  auto list = tempo::Setlist::named("Alliance");
  list.drive(path);
  auto root = tempo::wpi::Setlist::command(list);

  // a disabled loop's calls go on until the state a step waits for holds,
  // within a bound that only guards against a build that never lands. In the
  // replay planning mode this suite runs in, a call builds and lands on the
  // loop itself; elsewhere it builds on a helper and a later call takes it in.
  std::string said;
  const auto warm_until = [&root, &said](const std::function<bool()>& reached) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!reached() && std::chrono::steady_clock::now() < deadline) {
      tempo_test::ConsoleCapture stderr_capture(stderr);
      tempo::wpi::warmup(root.get());
      said += stderr_capture.finish();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return reached();
  };
  const std::string discarded = "[Tempo] warm runtime discarded: resolved alliance changed";

  const std::size_t before_blue = tempo::detail::warm_runtimes_landed_for_testing();
  ASSERT_TRUE(warm_until([before_blue] {
    return tempo::detail::warm_runtimes_landed_for_testing() > before_blue;
  })) << "the blue build never landed: " << said;
  EXPECT_EQ(said.find("warm runtime discarded"), std::string::npos) << said;

  // the next warm-up finds the landed blue runtime against a red alliance,
  // discards it, and builds another, which may land in the same call.
  const std::size_t before_red = tempo::detail::warm_runtimes_landed_for_testing();
  DriverStationAlliance::set(HAL_AllianceStationID_kRed1);
  said.clear();
  ASSERT_TRUE(warm_until([&said, &discarded] { return said.find(discarded) != std::string::npos; }))
      << "the blue runtime was never discarded for red: " << said;
  EXPECT_TRUE(warm_until([before_red] {
    return tempo::detail::warm_runtimes_landed_for_testing() > before_red;
  })) << "the red build never landed";
}

// a warmed auto that never runs frees its root and everything the warmup
// built when it is destroyed.
TEST_F(SetlistAdapterTest, AWarmedAutoDestroyedUnusedFreesItsRoot) {
  TestSubsystem drive;
  configure(&drive, kOpenFloor);
  auto path = tempo::Composer::start_at(kOpenFloor).reset_odometry(true);
  path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}});
  auto list = tempo::Setlist::named("Unused");
  list.drive(path);
  const std::size_t roots_before = tempo::wpi::internal::setlist_roots_alive_for_testing();
  {
    auto root = tempo::wpi::Setlist::command(list);
    EXPECT_TRUE(tempo::wpi::warmup(root.get()));
    EXPECT_EQ(tempo::wpi::internal::setlist_roots_alive_for_testing(), roots_before + 1);
  }
  EXPECT_EQ(tempo::wpi::internal::setlist_roots_alive_for_testing(), roots_before);
}

// a Tempo chooser is the season's stock SendableChooser of the registered
// autos: no default unless one is given and no "None" option, later autos join
// it, a filter narrows it, and an option follows its auto as the auto moves.
TEST(TempoAutosChooserTest, AChooserIsAStockChooserOfTheRegisteredAutos) {
  tempo::detail::RobotConfig core_config;
  core_config.robot_radius_m = 0.46;
  tempo::Tempo::configure(core_config);
  auto left = tempo::Setlist::named("Comp Left").wait(std::chrono::duration<double>(0.1));
  auto taxi = tempo::Composer::named("Comp Taxi")
      .start_at(frc::Pose2d{units::meter_t{1.6}, units::meter_t{6.5}, units::radian_t{0.0}})
      .to(3.3, 4.0);
  std::shared_ptr<tempo::wpi::AutoChooser> every = tempo::wpi::TempoAutos::chooser();
  EXPECT_EQ(every->GetSelected(), nullptr);
  auto with_default = tempo::wpi::TempoAutos::chooser(left);
  EXPECT_EQ(with_default->GetSelected(), &left);
  EXPECT_EQ(tempo::TempoAutos::selected(), &left);
  auto setlists = tempo::wpi::TempoAutos::chooser(
      [](auto only) { return only.setlists().named("Comp.*"); });
  EXPECT_EQ(tempo::detail::AutoRegistry::options_for_testing(every.get()),
            (std::vector<std::string>{"Comp Left", "Comp Taxi"}));
  EXPECT_EQ(tempo::detail::AutoRegistry::options_for_testing(setlists.get()),
            std::vector<std::string>{"Comp Left"});
  auto practice = tempo::Setlist::named("Practice").wait(std::chrono::duration<double>(0.1));
  EXPECT_EQ(tempo::detail::AutoRegistry::options_for_testing(every.get()),
            (std::vector<std::string>{"Comp Left", "Comp Taxi", "Practice"}));
  tempo::Setlist moved = std::move(left);
  EXPECT_EQ(with_default->GetSelected(), &moved) << "the default option follows the move";
  tempo::Composer stray = tempo::Composer::start_at(1.6, 6.5, 0.0).to(3.3, 4.0);
  EXPECT_THROW(tempo::wpi::TempoAutos::chooser(stray), std::invalid_argument);
  tempo::Tempo::reset_for_testing();
}

// the scheduler's loop pre-plans the pick while the robot is disabled and the
// pick still schedules and runs as an ordinary auto once enabled.
TEST_F(SetlistAdapterTest, TheSchedulerLoopPrePlansThePickAndThePickStillRuns) {
  tempo::TempoAutos::auto_register(true);
  TestSubsystem drive;
  configure(&drive, kOpenFloor);
  auto path = tempo::Composer::start_at(kOpenFloor).reset_odometry(true);
  path.to(frc::Translation2d{units::meter_t{3.0}, units::meter_t{2.0}});
  auto list = tempo::Setlist::named("Picked").drive(path);
  auto chooser = tempo::wpi::TempoAutos::chooser(list);
  frc::sim::DriverStationSim::SetEnabled(false);
  frc::sim::DriverStationSim::NotifyNewData();
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  for (int i = 0; i < 5; ++i) scheduler.Run();
  EXPECT_EQ(tempo::detail::AutoRegistry::pinned_for_testing(), &list);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  scheduler.Run();
  EXPECT_EQ(tempo::detail::AutoRegistry::pinned_for_testing(), nullptr);
  chooser->GetSelected()->schedule();
  EXPECT_TRUE(list.is_scheduled());
  scheduler.Run();
  list.schedule();
  EXPECT_TRUE(list.is_scheduled()) << "scheduled again, the one root runs again";
  list.cancel();
  EXPECT_FALSE(list.is_scheduled());
}

}  // namespace
