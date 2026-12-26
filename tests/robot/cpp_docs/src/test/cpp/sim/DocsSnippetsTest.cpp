// every C++ snippet on the docs site, compiled into a robot and run under the
// WPILib HAL simulation. Each snippet sits between a `docs-snippet:` marker
// naming its page and a `docs-snippet-end` marker, as the page prints it; the
// lines around it supply the names the page assumes. A marker may appear more
// than once for one snippet when its lines belong in different scopes; the
// parts are read in order. DocsSnippets.EverySnippetIsCurrent compares the
// marked text with the pages and fails on a snippet that changed on its page,
// and on one with no test here and no reason in kExcused.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <fmt/core.h>
#include <frc/DataLogManager.h>
#include <frc/Threads.h>
#include <frc/Timer.h>
#include <frc/filter/SlewRateLimiter.h>
#include <frc/geometry/Pose2d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/kinematics/DifferentialDriveKinematics.h>
#include <frc/kinematics/MecanumDriveKinematics.h>
#include <frc/kinematics/SwerveModulePosition.h>
#include <frc/smartdashboard/SendableChooser.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc2/command/CommandPtr.h>
#include <frc2/command/Commands.h>
#include <gtest/gtest.h>
#include <networktables/BooleanTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/StringTopic.h>
#include <networktables/StructArrayTopic.h>
#include <networktables/StructTopic.h>
#include <units/acceleration.h>
#include <units/length.h>
#include <wpi/DataLog.h>
#include <wpi/DataLogReader.h>
#include <wpi/MemoryBuffer.h>

#include <tempo/Angles.h>
#include <tempo/Arrival.h>
#include <tempo/Bias.h>
#include <tempo/Composer.h>
#include <tempo/Condition.h>
#include <tempo/Control.h>
#include <tempo/CurveStyle.h>
#include <tempo/Field.h>
#include <tempo/GamePacks.h>
#include <tempo/Rates.h>
#include <tempo/Region.h>
#include <tempo/Replanner.h>
#include <tempo/RobotFootprint.h>
#include <tempo/Setlist.h>
#include <tempo/Speed.h>
#include <tempo/SwerveModules.h>
#include <tempo/Tempo.h>
#include <tempo/TempoCalibration.h>
#include <tempo/TempoConfig.h>
#include <tempo/Terrain.h>
#include <tempo/WheelTread.h>
#include <tempo/sim/SimRun.h>
#include <tempo/wpi/Bindings.h>
#include <tempo/wpi/Geometry.h>
#include <tempo/wpi/Setlist.h>
#include <tempo/wpi/TempoAutos.h>
#include <tempo/wpi/TempoLogging.h>

#include "../../../../../../../cpp/src/internal/AllianceSource.h"
#include "../ConsoleCapture.h"
#include "DocsRobot.h"
#include "RobotSim.h"

namespace {

using namespace units::literals;
using tempo_docs::DocsOptions;
using tempo_docs::DocsRobot;
using tempo_docs::Goal;
using tempo_sim::DriverStation;
using tempo_sim::RobotSim;

/// how one autonomous run of a snippet's robot went.
struct Outcome {
  bool finished = false;
  frc::Pose2d end;
  tempo_sim::TempoLog log;
};

/// run robot R's auto from disabled to its end on `station`.
template <class R>
Outcome run_auto(HAL_AllianceStationID station = HAL_AllianceStationID_kBlue1,
                 double timeout_s = 30.0) {
  Outcome outcome;
  DriverStation::station(station);
  outcome.log.apply();
  RobotSim<R> sim;
  sim.loops(10);
  tempo::Auto* routine = sim.robot().scheduled_auto();
  EXPECT_NE(routine, nullptr) << "the snippet built nothing to run";
  if (routine == nullptr) return outcome;
  DriverStation::autonomous();
  sim.loops(1);
  EXPECT_TRUE(tempo_sim::scheduled(routine)) << "autonomous did not schedule the snippet's auto";
  outcome.finished = sim.until([routine] { return !tempo_sim::scheduled(routine); }, timeout_s);
  outcome.end = sim.robot().drive.GetPose();
  DriverStation::disable();
  sim.loops(2);
  return outcome;
}

/// a snippet's auto runs to its end with every leg arriving and none giving up.
template <class R>
void expect_runs(HAL_AllianceStationID station = HAL_AllianceStationID_kBlue1) {
  const Outcome outcome = run_auto<R>(station);
  EXPECT_TRUE(outcome.finished) << "the auto did not finish";
  for (const auto& give_up : outcome.log.give_ups) {
    ADD_FAILURE() << "leg " << give_up.leg << " gave up: " << tempo::to_string(give_up.cause);
  }
  for (const auto& warning : outcome.log.warnings) {
    if (warning.code == tempo::TempoWarning::Code::CrossingFailed ||
        warning.code == tempo::TempoWarning::Code::LegGaveUp) {
      ADD_FAILURE() << warning.message;
    }
  }
  EXPECT_FALSE(outcome.log.arrivals.empty()) << "no leg arrived";
  for (const auto& arrival : outcome.log.arrivals) {
    EXPECT_TRUE(arrival.reached) << "leg " << arrival.leg << " ended "
                                 << arrival.translation_error_m << " m from its target";
  }
}

// the robot the guides configure. A snippet's "the rest of the config" comment
// stands for these calls.
tempo::TempoConfig with_guide_body(tempo::TempoConfig config) {
  config.with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
      .with_mass(55.0)
      .with_frame(0.71, 0.71)
      .with_bumpers(tempo::BumperConfigs{}.thickness(0.09));
  return config;
}

tempo::TempoConfig with_guide_robot(tempo::TempoConfig config) {
  config.with_module(tempo::SwerveModules::SDS::MK4i(
      tempo::SwerveModules::SdsMk4iGear::L2, tempo::DcMotor::kraken_x60_foc(), 60.0));
  return with_guide_body(std::move(config));
}

tempo::TempoConfig guide_robot() { return with_guide_robot(tempo::TempoConfig{}); }

// the docs pages, read from this checkout.
const std::filesystem::path kDocsRoot = tempo_docs::repo_root() / "website/src/content/docs";

/// snippets with no test here, each with the reason.
struct Excused {
  const char* page;
  const char* first_line;
  const char* reason;
};
const std::vector<Excused> kExcused = {
    {"getting-started/first-auto.mdx", "// class members, after approach_",
     "uses WPILib 2027's names, and this suite builds on WPILib 2026"},
    {"robot-code/swerve-drive.mdx", "auto const config = tempo::TempoConfig{}",
     "reads a team's Tuner X TunerConstants and Phoenix 6's GetModuleLocations(), and this suite "
     "has no Phoenix 6; examples/cpp/2026/ctre_swerve builds the same config"},
    {"gui/export.mdx",
     "decltype(TempoPaths::create(MakeIntake, MakeSpinUp)) m_autos = TempoPaths::create(MakeIntake, MakeSpinUp);",
     "names TempoPaths.h, the autos file Tempo's GUI writes into a team's project, and this suite "
     "has no generated project"},
};

std::vector<std::string> split_lines(const std::string& text) {
  std::vector<std::string> lines;
  std::istringstream in(text);
  for (std::string line; std::getline(in, line);) lines.push_back(line);
  return lines;
}

std::string trim(const std::string& text) {
  const auto first = text.find_first_not_of(" \t\r");
  if (first == std::string::npos) return {};
  const auto last = text.find_last_not_of(" \t\r");
  return text.substr(first, last - first + 1);
}

/// a snippet's lines as compared: no includes, no using-directives and no
/// blank lines, which belong to the file a snippet lands in rather than to
/// its code, trailing space dropped and the common indent removed.
std::vector<std::string> normalize(const std::vector<std::string>& lines) {
  std::vector<std::string> kept;
  for (const auto& raw : lines) {
    const std::string line = raw.substr(0, raw.find_last_not_of(" \t\r") + 1);
    const std::string bare = trim(line);
    if (bare.empty() || bare.rfind("#include", 0) == 0 || bare.rfind("using namespace", 0) == 0) {
      continue;
    }
    kept.push_back(line);
  }
  std::size_t indent = std::string::npos;
  for (const auto& line : kept) indent = std::min(indent, line.find_first_not_of(' '));
  for (auto& line : kept) line = line.substr(indent == std::string::npos ? 0 : indent);
  return kept;
}

std::string join(const std::vector<std::string>& lines) {
  std::string out;
  for (const auto& line : lines) out += line + "\n";
  return out;
}

std::string read_text(const std::filesystem::path& path) {
  std::ifstream in(path);
  std::ostringstream text;
  text << in.rdbuf();
  return text.str();
}

/// every ```cpp block on every page, normalized, keyed by page.
std::map<std::string, std::vector<std::string>> docs_snippets() {
  std::map<std::string, std::vector<std::string>> pages;
  for (const auto& entry : std::filesystem::recursive_directory_iterator(kDocsRoot)) {
    if (entry.path().extension() != ".mdx") continue;
    const std::string page = std::filesystem::relative(entry.path(), kDocsRoot).generic_string();
    const auto lines = split_lines(read_text(entry.path()));
    for (std::size_t i = 0; i < lines.size(); ++i) {
      if (trim(lines[i]).rfind("```cpp", 0) != 0) continue;
      std::vector<std::string> block;
      for (++i; i < lines.size() && trim(lines[i]).rfind("```", 0) != 0; ++i) {
        block.push_back(lines[i]);
      }
      pages[page].push_back(join(normalize(block)));
    }
  }
  return pages;
}

/// the snippets marked in this file: (page, text), one per marker key, its
/// parts normalized one by one and joined in file order.
std::vector<std::pair<std::string, std::string>> marked_snippets() {
  const auto lines = split_lines(read_text(__FILE__));
  std::vector<std::string> order;
  std::map<std::string, std::string> texts;
  const std::string open = "// docs-snippet: ";
  for (std::size_t i = 0; i < lines.size(); ++i) {
    const std::string bare = trim(lines[i]);
    if (bare.rfind(open, 0) != 0) continue;
    const std::string key = bare.substr(open.size());
    std::vector<std::string> part;
    for (++i; i < lines.size() && trim(lines[i]) != "// docs-snippet-end"; ++i) {
      part.push_back(lines[i]);
    }
    if (!texts.count(key)) order.push_back(key);
    texts[key] += join(normalize(part));
  }
  std::vector<std::pair<std::string, std::string>> snippets;
  for (const auto& key : order) snippets.emplace_back(key.substr(0, key.find(' ')), texts[key]);
  return snippets;
}

// each marked snippet is still on its page as written, and each snippet on a
// page is marked here or excused.
TEST(DocsSnippetsCurrent, EverySnippetIsCurrent) {
  ASSERT_TRUE(std::filesystem::is_directory(kDocsRoot)) << std::filesystem::absolute(kDocsRoot);
  const auto pages = docs_snippets();
  const auto marked = marked_snippets();
  ASSERT_FALSE(marked.empty());
  for (const auto& [page, text] : marked) {
    const auto found = pages.find(page);
    ASSERT_NE(found, pages.end()) << "no C++ snippet on " << page;
    EXPECT_NE(std::find(found->second.begin(), found->second.end(), text), found->second.end())
        << "this snippet is no longer on " << page << ":\n" << text;
  }
  for (const auto& [page, blocks] : pages) {
    for (const auto& block : blocks) {
      const bool tested = std::any_of(marked.begin(), marked.end(), [&](const auto& snippet) {
        return snippet.first == page && snippet.second == block;
      });
      const std::string first = split_lines(block).empty() ? "" : split_lines(block).front();
      const bool excused = std::any_of(kExcused.begin(), kExcused.end(), [&](const Excused& e) {
        return page == e.page && first == e.first_line;
      });
      EXPECT_TRUE(tested || excused) << "a C++ snippet on " << page << " has no test:\n" << block;
    }
  }
}

class DocsSnippets : public ::testing::Test {
 protected:
  void SetUp() override { tempo_sim::reset_process_state(); }
  void TearDown() override { tempo_sim::reset_process_state(); }
};

// getting-started/first-auto.mdx: the route and the chooser in a RobotContainer,
// run by the command-based template's Robot.
namespace first_auto {

class RobotContainer {
 public:
  RobotContainer();
  frc2::Command* GetAutonomousCommand();

  // docs-snippet: getting-started/first-auto.mdx route
  const frc::Pose2d START_CENTER{7.58_m, 4.03_m, 180_deg};
  const frc::Pose2d REEF_G{5.77_m, 4.03_m, 180_deg};

  tempo::Composer approach_ = tempo::Composer::named("Center approach").start_at(START_CENTER)
      .origin_alliance(tempo::Alliance::Blue)
      .reset_odometry(true)
      .to(REEF_G);
  // docs-snippet-end

  tempo_docs::Superstructure superstructure;

  // docs-snippet: getting-started/first-auto.mdx setlist
  // members, after approach_
  tempo::Composer back_ = tempo::Composer::start_at(REEF_G)
      .origin_alliance(tempo::Alliance::Blue)
      .to(START_CENTER);

  tempo::Setlist scoreAndBack_ = tempo::Setlist::named("Score and back")
      .drive(approach_)
      .then(superstructure.ScoreL4())
      .drive(back_);
  // docs-snippet-end

  // docs-snippet: getting-started/first-auto.mdx chooser
  // members, after approach_
  frc::SendableChooser<frc2::Command*> autos_;
  // docs-snippet-end
};

RobotContainer::RobotContainer() {
  // docs-snippet: getting-started/first-auto.mdx chooser
  // once at startup
  tempo::wpi::TempoAutos::populate(autos_);
  frc::SmartDashboard::PutData("Auto", &autos_);
  // docs-snippet-end
}

// docs-snippet: getting-started/first-auto.mdx chooser
frc2::Command* RobotContainer::GetAutonomousCommand() {
    return autos_.GetSelected();
}
// docs-snippet-end

class Robot final : public DocsRobot {
 public:
  void Author() override {}
  void AutonomousInit() override {
    m_autonomousCommand = container.GetAutonomousCommand();
    if (m_autonomousCommand) {
      frc2::CommandScheduler::GetInstance().Schedule(m_autonomousCommand);
    }
  }
  void TeleopInit() override {
    if (m_autonomousCommand) {
      m_autonomousCommand->Cancel();
    }
  }

  RobotContainer container;
  frc2::Command* m_autonomousCommand = nullptr;
};

}  // namespace first_auto

// the guide's robot drives to branch G on either alliance from the chooser's
// pick, and teleop cancels it.
TEST_F(DocsSnippets, FirstAutoRobotRunsTheChoosersPick) {
  for (const auto station : {HAL_AllianceStationID_kBlue2, HAL_AllianceStationID_kRed2}) {
    tempo_sim::reset_process_state();
    DriverStation::station(station);
    RobotSim<first_auto::Robot> sim;
    sim.loops(3);
    tempo_sim::pick_auto("Center approach");
    sim.loops(7);
    DriverStation::autonomous();
    frc2::Command* chosen = sim.robot().container.autos_.GetSelected();
    ASSERT_NE(chosen, nullptr) << "the dashboard pick reached the chooser";
    sim.loops(2);
    ASSERT_EQ(sim.robot().m_autonomousCommand, chosen) << "AutonomousInit ran the chooser's pick";
    ASSERT_TRUE(chosen->IsScheduled());
    ASSERT_TRUE(sim.until([chosen] { return !chosen->IsScheduled(); }, 20.0));
    const frc::Pose2d reef_g{5.77_m, 4.03_m, 180_deg};
    const frc::Pose2d expected = tempo_sim::is_red(station)
        ? frc::Pose2d{units::meter_t{17.548} - reef_g.X(), units::meter_t{8.052} - reef_g.Y(), 0_deg}
        : reef_g;
    EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), expected), 0.1)
        << tempo_sim::station_name(station);
    DriverStation::disable();
    sim.loops(2);
    DriverStation::autonomous();
    sim.loops(5);
    EXPECT_TRUE(chosen->IsScheduled());
    DriverStation::teleop();
    sim.loops(1);
    EXPECT_FALSE(chosen->IsScheduled()) << "teleop cancels the auto";
  }
}

// the guide's Setlist drives to branch G, runs its command and drives back to the start.
TEST_F(DocsSnippets, FirstAutoSetlistScoresAndDrivesBack) {
  RobotSim<first_auto::Robot> sim;
  sim.loops(3);
  tempo_sim::pick_auto("Score and back");
  sim.loops(7);
  DriverStation::autonomous();
  sim.loops(2);
  frc2::Command* chosen = sim.robot().m_autonomousCommand;
  ASSERT_NE(chosen, nullptr) << "the dashboard pick reached AutonomousInit";
  ASSERT_TRUE(chosen->IsScheduled());
  bool reached_reef = false;
  ASSERT_TRUE(sim.until([&] {
    reached_reef = reached_reef ||
        tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{5.77_m, 4.03_m}) < 0.1;
    return !chosen->IsScheduled();
  }, 30.0));
  EXPECT_TRUE(reached_reef) << "the auto never reached branch G";
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{7.58_m, 4.03_m}),
            0.1);
}

// getting-started/installation.mdx: the verification line prints false before configuration.
namespace install {

class Robot final : public frc::TimedRobot {
 public:
  Robot() {
    // docs-snippet: getting-started/installation.mdx
    // Robot.cpp: first line of the constructor.
    fmt::print("Tempo ready: {}\n", tempo::Tempo::is_ready());
    // docs-snippet-end
  }
};

}  // namespace install

TEST_F(DocsSnippets, InstallVerificationPrintsNotReady) {
  tempo_test::ConsoleCapture stdout_capture(stdout);
  { install::Robot robot; }
  const std::string printed = stdout_capture.finish();
  EXPECT_NE(printed.find("Tempo ready: false"), std::string::npos) << printed;
}

// getting-started/robot-setup.mdx and the configuration reference: the swerve the
// guides configure applies and leaves Tempo ready.
namespace robot_setup {
// docs-snippet: getting-started/robot-setup.mdx
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_module(tempo::SwerveModules::SDS::MK4i(
        tempo::SwerveModules::SdsMk4iGear::L2, tempo::DcMotor::kraken_x60_foc(), 60.0))
    .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
    .with_mass(55.0)
    .with_frame(0.71, 0.71)
    .with_bumpers(tempo::BumperConfigs{}.thickness(0.09));
// docs-snippet-end
}  // namespace robot_setup

namespace tempo_config_swerve {
// docs-snippet: reference/api/tempo-config.mdx swerve
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_module(tempo::SwerveModules::SDS::MK4i(
        tempo::SwerveModules::SdsMk4iGear::L2, tempo::DcMotor::kraken_x60_foc(), 60.0))
    .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
    .with_mass(55.0)
    .with_frame(0.71, 0.71)
    .with_bumpers(tempo::BumperConfigs{}.thickness(0.09));
// docs-snippet-end
}  // namespace tempo_config_swerve

namespace game_packs_page {
// docs-snippet: concepts/game-packs.mdx
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    // ... the rest of the config
    .with_game_pack(tempo::GamePacks::kRebuilt2026);
// docs-snippet-end
}  // namespace game_packs_page

namespace tempo_config_pack {
// docs-snippet: reference/api/tempo-config.mdx pack
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    // ... the rest of the config
    .with_game_pack(tempo::GamePacks::kRebuilt2026);
// docs-snippet-end
}  // namespace tempo_config_pack

namespace game_pack_bundled {
// docs-snippet: reference/api/game-pack.mdx bundled
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    // ... the rest of the config
    .with_game_pack(tempo::GamePacks::kRebuilt2026);
// docs-snippet-end
}  // namespace game_pack_bundled

namespace tempo_config_tolerances {
// docs-snippet: reference/api/tempo-config.mdx tolerances
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    // ... the rest of the config
    .with_tolerance(0.05, 0.05);  // m, rad
// docs-snippet-end
}  // namespace tempo_config_tolerances

namespace tempo_config_margin {
// docs-snippet: reference/api/tempo-config.mdx margin
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    // ... the rest of the config
    .with_obstacle_margin(0.12);
// docs-snippet-end
}  // namespace tempo_config_margin

TEST_F(DocsSnippets, RobotSetupConfigurationApplies) {
  tempo::Tempo::configure(robot_setup::kConfig);
  EXPECT_TRUE(tempo::Tempo::is_ready());
  EXPECT_GT(tempo::Tempo::config().constraints.max_velocity_mps, 3.0);
  tempo::Tempo::reset_for_testing();
  tempo::Tempo::configure(tempo_config_swerve::kConfig);
  EXPECT_TRUE(tempo::Tempo::is_ready());
  EXPECT_GT(tempo::Tempo::pack().field_length_m(), 16.0);
  tempo::Tempo::reset_for_testing();
  tempo::Tempo::configure(with_guide_robot(game_packs_page::kConfig));
  EXPECT_TRUE(tempo::Tempo::pack().has_element("hub"));
  tempo::Tempo::configure(with_guide_robot(tempo_config_pack::kConfig));
  {
    using game_pack_bundled::kConfig;
    // docs-snippet: reference/api/game-pack.mdx bundled
    auto pack = tempo::GamePack::bundled(tempo::GamePacks::kRebuilt2026);
    // docs-snippet-end
    tempo::Tempo::configure(with_guide_robot(kConfig));
    EXPECT_TRUE(pack.has_element("hub"));
  }
  tempo::Tempo::configure(with_guide_robot(tempo_config_tolerances::kConfig));
  EXPECT_DOUBLE_EQ(tempo::Tempo::config().default_translation_tolerance_m, 0.05);
  tempo::Tempo::configure(with_guide_robot(tempo_config_margin::kConfig));
  EXPECT_TRUE(tempo::Tempo::is_ready());
}

// index.mdx: the home page's auto to branch G.
struct IndexScoreG final : DocsRobot {
  void Author() override {
    // docs-snippet: index.mdx
    frc2::CommandPtr score = superstructure.ScoreL4();

    auto scoreG = tempo::Composer
        ::start_at(tempo::wpilib::Pose2d{
            tempo::wpilib::units::meter_t{7.58},
            tempo::wpilib::units::meter_t{4.03},
            tempo::wpilib::units::degree_t{180}})
        .reset_odometry(true)
        .origin_alliance(tempo::Alliance::Blue)
        .speed(tempo::Speed::Full)
        .to(5.77, 3.86, tempo::angles::deg(180))
        .run_after(score.get());
    // docs-snippet-end
    score_owner_ = std::move(score);
    run(std::move(scoreG));
  }
  frc2::CommandPtr score_owner_ = frc2::cmd::None();
};

TEST_F(DocsSnippets, IndexAutoRunsOnBothAlliances) {
  expect_runs<IndexScoreG>(HAL_AllianceStationID_kBlue1);
  tempo_sim::reset_process_state();
  expect_runs<IndexScoreG>(HAL_AllianceStationID_kRed1);
}

// concepts/alliance-flip.mdx and reference/api/alliance.mdx: the blue route runs
// mirrored on red, and a source the robot installs replaces the Driver
// Station's.
struct AllianceFlipApproach final : DocsRobot {
  void Author() override {
    // docs-snippet: concepts/alliance-flip.mdx route
    const frc::Pose2d START_CENTER{7.58_m, 4.03_m, 180_deg};
    const frc::Pose2d REEF_G{5.77_m, 4.03_m, 180_deg};

    auto approach = tempo::Composer::start_at(START_CENTER)
        .origin_alliance(tempo::Alliance::Blue)
        .to(REEF_G);
    // docs-snippet-end
    approach.reset_odometry(true);
    run(std::move(approach));
  }
};

struct AllianceReference final : DocsRobot {
  void Author() override {
    // docs-snippet: reference/api/alliance.mdx route
    auto route = tempo::Composer::start_at(START_CENTER)
        .origin_alliance(tempo::Alliance::Blue)  // or Alliance::Red, Alliance::Neutral
        .to(REEF_G);
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, AllianceFlipRoutesMirrorOnRed) {
  const Outcome red = run_auto<AllianceFlipApproach>(HAL_AllianceStationID_kRed3);
  EXPECT_TRUE(red.finished);
  // the page's table: REEF_G on red is (11.778, 4.022) facing 0 degrees.
  EXPECT_LT(tempo_sim::distance(red.end, frc::Translation2d{11.778_m, 4.022_m}), 0.1);
  tempo_sim::reset_process_state();
  expect_runs<AllianceReference>(HAL_AllianceStationID_kRed1);
}

// the util a team's own alliance logic stands in for on these pages.
struct AllianceFlipUtil {
  static bool ShouldFlip() { return true; }
};

// a drivetrain whose configure call is the one these pages show.
class AllianceDrive final : public frc2::SubsystemBase {
 public:
  frc::Pose2d GetPose() const { return {}; }
  void ResetPose(const frc::Pose2d&) {}
  std::optional<frc::ChassisSpeeds> GetRobotRelativeSpeeds() const { return frc::ChassisSpeeds{}; }
  void RunVelocity(const frc::ChassisSpeeds&) {}

  void ConfigureForGuide(const tempo::TempoConfig& kConfig) {
    // docs-snippet: concepts/alliance-flip.mdx source
    tempo::wpi::configure(
        [this] { return GetPose(); },
        [this](const frc::Pose2d& pose) { ResetPose(pose); },
        [this] { return GetRobotRelativeSpeeds(); },
        [this](const frc::ChassisSpeeds& speeds) { RunVelocity(speeds); },
        kConfig,
        AllianceFlipUtil::ShouldFlip,
        {this});
    // docs-snippet-end
  }

  void ConfigureForReference(const tempo::TempoConfig& kConfig) {
    // docs-snippet: reference/api/alliance.mdx source
    tempo::wpi::configure(
        [this] { return GetPose(); },
        [this](const frc::Pose2d& pose) { ResetPose(pose); },
        [this] { return GetRobotRelativeSpeeds(); },
        [this](const frc::ChassisSpeeds& speeds) { RunVelocity(speeds); },
        kConfig,
        AllianceFlipUtil::ShouldFlip,
        {this});
    // docs-snippet-end
  }
};

TEST_F(DocsSnippets, TheConfigureAllianceCheckReplacesTheDriverStation) {
  const tempo::TempoConfig kConfig = guide_robot();
  {
    AllianceDrive drive;
    drive.ConfigureForGuide(kConfig);
    EXPECT_EQ(tempo::detail::live_alliance(), tempo::Alliance::Red);
  }
  tempo_sim::reset_process_state();
  {
    AllianceDrive drive;
    drive.ConfigureForReference(kConfig);
    EXPECT_EQ(tempo::detail::live_alliance(), tempo::Alliance::Red);
  }
  tempo_sim::reset_process_state();
  // docs-snippet: concepts/alliance-flip.mdx test
  tempo::Tempo::configure(kConfig, [] { return true; });
  // docs-snippet-end
  EXPECT_EQ(tempo::detail::live_alliance(), tempo::Alliance::Red);
}

// robot-code/auto-chooser.mdx: the chooser robot, whole.
namespace auto_chooser {

class Robot final : public DocsRobot {
 public:
  void Author() override {
    tempo::Composer route = tempo::Composer::named("Taxi").start_at(START_CENTER)
        .origin_alliance(tempo::Alliance::Blue).reset_odometry(true).to(REEF_G);
    keep(std::move(route));
  }
  void RobotInit() override;
  void AutonomousInit() override;
  void TeleopInit() override;
  tempo::Auto* scheduled_auto() const { return auto_; }
  std::shared_ptr<tempo::wpi::AutoChooser> autos_;
  tempo::Auto* auto_ = nullptr;
};

// docs-snippet: robot-code/auto-chooser.mdx robot
// Members: std::shared_ptr<tempo::wpi::AutoChooser> autos_; tempo::Auto* auto_ = nullptr;
void Robot::RobotInit() {
    // docs-snippet-end
    Author();
    // docs-snippet: robot-code/auto-chooser.mdx robot
    autos_ = tempo::wpi::TempoAutos::chooser();
    frc::SmartDashboard::PutData("Auto", autos_.get());
}

void Robot::AutonomousInit() {
    auto_ = autos_->GetSelected();
    if (auto_) auto_->schedule();
}

void Robot::TeleopInit() {
    if (auto_) auto_->cancel();
}
// docs-snippet-end

}  // namespace auto_chooser

TEST_F(DocsSnippets, AutoChooserRobotRunsTheDashboardPick) {
  RobotSim<auto_chooser::Robot> sim;
  sim.loops(3);
  tempo_sim::pick_auto("Taxi");
  sim.loops(5);
  DriverStation::autonomous();
  sim.loops(2);
  ASSERT_NE(sim.robot().auto_, nullptr) << "the dashboard pick reached AutonomousInit";
  auto* taxi = sim.robot().auto_;
  ASSERT_TRUE(sim.until([taxi] { return !tempo_sim::scheduled(taxi); }, 20.0));
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{5.77_m, 4.03_m}),
            0.1);
}

// robot-code/auto-chooser.mdx: a team's own chooser of commands.
namespace own_chooser {

class Robot final : public DocsRobot {
 public:
  void Author() override {
    tempo::Composer route = tempo::Composer::named("Taxi").start_at(START_CENTER)
        .origin_alliance(tempo::Alliance::Blue).reset_odometry(true).to(REEF_G);
    keep(std::move(route));
  }
  void RobotInit() override {
    Author();
    // docs-snippet: robot-code/auto-chooser.mdx own chooser
    // members: frc::SendableChooser<frc2::Command*> autos_;
    //          frc2::CommandPtr doNothing_ = frc2::cmd::None();
    autos_.SetDefaultOption("Do nothing", doNothing_.get());
    tempo::wpi::TempoAutos::populate(autos_);
    frc::SmartDashboard::PutData("Auto", &autos_);
    // docs-snippet-end
  }
  void AutonomousInit() override {
    chosen_ = autos_.GetSelected();
    if (chosen_) frc2::CommandScheduler::GetInstance().Schedule(chosen_);
  }
  frc::SendableChooser<frc2::Command*> autos_;
  frc2::CommandPtr doNothing_ = frc2::cmd::None();
  frc2::Command* chosen_ = nullptr;
};

}  // namespace own_chooser

TEST_F(DocsSnippets, AutoChooserPopulateRunsThePickFromATeamsChooser) {
  RobotSim<own_chooser::Robot> sim;
  sim.loops(3);
  tempo_sim::pick_auto("Taxi");
  sim.loops(5);
  DriverStation::autonomous();
  sim.loops(2);
  frc2::Command* chosen = sim.robot().chosen_;
  ASSERT_NE(chosen, nullptr) << "the dashboard pick reached AutonomousInit";
  ASSERT_TRUE(sim.until([chosen] { return !chosen->IsScheduled(); }, 20.0));
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{5.77_m, 4.03_m}),
            0.1);
}

TEST_F(DocsSnippets, AutoChooserFiltersNarrowTheOptions) {
  tempo::Tempo::configure(guide_robot());
  auto left = tempo::Setlist::named("Comp Left").wait(units::second_t{0.1});
  auto taxi = tempo::Composer::named("Comp Taxi").start_at(1.6, 6.5, 0.0).to(3.3, 4.0);
  auto practice = tempo::Setlist::named("Practice").wait(units::second_t{0.1});
  std::vector<std::shared_ptr<tempo::wpi::AutoChooser>> made;
  const auto options = [](const std::shared_ptr<tempo::wpi::AutoChooser>& chooser) {
    frc::SmartDashboard::PutData("Filtered", chooser.get());
    frc::SmartDashboard::UpdateValues();
    return nt::NetworkTableInstance::GetDefault()
        .GetTable("SmartDashboard")
        ->GetSubTable("Filtered")
        ->GetEntry("options")
        .GetStringArray({});
  };
  // docs-snippet: robot-code/auto-chooser.mdx filters
  tempo::wpi::TempoAutos::chooser([](auto only) { return only.setlists(); });
  tempo::wpi::TempoAutos::chooser([](auto only) { return only.composers(); });
  tempo::wpi::TempoAutos::chooser([](auto only) { return only.setlists().named("Comp.*"); });
  // docs-snippet-end
  EXPECT_EQ(options(tempo::wpi::TempoAutos::chooser([](auto only) { return only.setlists(); })),
            (std::vector<std::string>{"Comp Left", "Practice"}));
  EXPECT_EQ(options(tempo::wpi::TempoAutos::chooser([](auto only) { return only.composers(); })),
            std::vector<std::string>{"Comp Taxi"});
  EXPECT_EQ(options(tempo::wpi::TempoAutos::chooser(
                [](auto only) { return only.setlists().named("Comp.*"); })),
            std::vector<std::string>{"Comp Left"});
  {
    auto twoPiece = tempo::Setlist::named("Two Piece").wait(units::second_t{0.1});
    // docs-snippet: reference/api/tempo-autos.mdx chooser
    auto autos = tempo::wpi::TempoAutos::chooser();
    auto withDefault = tempo::wpi::TempoAutos::chooser(twoPiece);
    auto competition = tempo::wpi::TempoAutos::chooser(
        [](auto only) { return only.setlists().named("Comp.*"); });
    // docs-snippet-end
    EXPECT_EQ(withDefault->GetSelected(), &twoPiece);
    EXPECT_EQ(options(competition), std::vector<std::string>{"Comp Left"});
  }
  tempo::TempoAutos::reset_for_testing();
  {
    auto twoPiece = tempo::Setlist::named("Two Piece").wait(units::second_t{0.1});
    auto taxiRoute = tempo::Composer::start_at(1.6, 6.5, 0.0).to(3.3, 4.0);
    // docs-snippet: reference/api/tempo-autos.mdx register
    tempo::TempoAutos::auto_register(false);
    tempo::TempoAutos::register_auto(twoPiece);
    tempo::TempoAutos::register_auto("Taxi", taxiRoute);
    // docs-snippet-end
    EXPECT_EQ(tempo::TempoAutos::names(), (std::vector<std::string>{"Two Piece", "Taxi"}));
  }
}

// robot-code/scheduling.mdx: the scheduled robot, the robot without the scheduler,
// and warm-up from a chooser of the robot's own.
namespace scheduling_scheduled {

class Robot final : public DocsRobot {
 public:
  void Author() override {
    left_coral.drive(keep(tempo::Composer::start_at(START_CENTER)
                              .origin_alliance(tempo::Alliance::Blue).reset_odometry(true)
                              .to(REEF_G)));
  }
  void AutonomousInit() override;
  void TeleopInit() override;
  tempo::Setlist left_coral = tempo::Setlist::named("Left coral");
};

// docs-snippet: robot-code/scheduling.mdx scheduled
void Robot::AutonomousInit() { left_coral.schedule(); }
void Robot::TeleopInit() { left_coral.cancel(); }
// docs-snippet-end

}  // namespace scheduling_scheduled

namespace scheduling_unscheduled {

class Robot final : public DocsRobot {
 public:
  Robot() : DocsRobot(DocsOptions{true, false}) {}
  void Author() override {
    left_coral.drive(keep(tempo::Composer::start_at(START_CENTER)
                              .origin_alliance(tempo::Alliance::Blue).reset_odometry(true)
                              .to(REEF_G)));
  }
  void RobotPeriodic() override;
  void AutonomousInit() override;
  void TeleopInit() override;
  void DisabledInit() override;
  tempo::Setlist left_coral = tempo::Setlist::named("Left coral");
};

// docs-snippet: robot-code/scheduling.mdx unscheduled
void Robot::RobotPeriodic() { tempo::Tempo::update(); }
void Robot::AutonomousInit() { left_coral.start(); }
void Robot::TeleopInit() { left_coral.cancel(); }
void Robot::DisabledInit() { tempo::Tempo::stop(); }
// docs-snippet-end

}  // namespace scheduling_unscheduled

namespace scheduling_own_chooser {

class Robot final : public DocsRobot {
 public:
  void Author() override {
    left_coral.drive(keep(tempo::Composer::start_at(START_CENTER)
                              .origin_alliance(tempo::Alliance::Blue).reset_odometry(true)
                              .to(REEF_G)));
    chooser_.SetDefaultOption("Left coral", &left_coral);
  }
  void DisabledPeriodic() override;
  void AutonomousInit() override { chooser_.GetSelected()->schedule(); }
  frc::SendableChooser<tempo::Auto*> chooser_;
  tempo::Setlist left_coral = tempo::Setlist::named("Left coral");
};

// docs-snippet: robot-code/scheduling.mdx warmup
void Robot::DisabledPeriodic() {
    if (tempo::Auto* selected = chooser_.GetSelected()) selected->warmup();
}
// docs-snippet-end

}  // namespace scheduling_own_chooser

TEST_F(DocsSnippets, SchedulingRobotsRunTheirAutos) {
  {
    RobotSim<scheduling_scheduled::Robot> sim;
    sim.loops(5);
    auto& left_coral = sim.robot().left_coral;
    // docs-snippet: robot-code/scheduling.mdx poses
    std::optional<frc::Pose2d> start = left_coral.get_start_pose<frc::Pose2d>();
    std::optional<frc::Pose2d> end = left_coral.get_end_pose<frc::Pose2d>();
    // docs-snippet-end
    ASSERT_TRUE(start.has_value());
    ASSERT_TRUE(end.has_value());
    EXPECT_LT(tempo_sim::distance(*start, frc::Translation2d{7.58_m, 4.03_m}), 1e-6);
    EXPECT_LT(tempo_sim::distance(*end, frc::Translation2d{5.77_m, 4.03_m}), 1e-6);
    EXPECT_NEAR(std::abs(start->Rotation().Degrees().value()), 180.0, 1e-6);
    EXPECT_NEAR(std::abs(end->Rotation().Degrees().value()), 180.0, 1e-6);
    DriverStation::autonomous();
    sim.loops(2);
    ASSERT_TRUE(sim.robot().left_coral.is_scheduled());
    ASSERT_TRUE(sim.until([&] { return !sim.robot().left_coral.is_scheduled(); }, 20.0));
    EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{5.77_m, 4.03_m}),
              0.1);
  }
  tempo_sim::reset_process_state();
  {
    RobotSim<scheduling_unscheduled::Robot> sim;
    sim.loops(5);
    DriverStation::autonomous();
    sim.loops(2);
    EXPECT_FALSE(sim.robot().left_coral.is_finished()) << "start() began a run";
    ASSERT_TRUE(sim.until([&] { return sim.robot().left_coral.is_finished(); }, 20.0));
    EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{5.77_m, 4.03_m}),
              0.1);
    // a disable mid-run stops it through DisabledInit.
    DriverStation::disable();
    sim.loops(2);
    DriverStation::autonomous();
    sim.seconds(0.3);
    ASSERT_FALSE(sim.robot().left_coral.is_finished());
    DriverStation::disable();
    sim.loops(2);
    EXPECT_TRUE(sim.robot().left_coral.is_finished()) << "Tempo::stop() ended the run";
  }
  tempo_sim::reset_process_state();
  {
    tempo_sim::TempoLog log;
    log.apply();
    RobotSim<scheduling_own_chooser::Robot> sim;
    ASSERT_TRUE(sim.until([&] { return !log.pre_plans.empty() && log.pre_plans.back().ready; }, 5.0))
        << "warmup() from DisabledPeriodic pre-planned the pick";
    DriverStation::autonomous();
    sim.loops(2);
    ASSERT_TRUE(sim.until([&] { return !sim.robot().left_coral.is_scheduled(); }, 20.0));
    EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{5.77_m, 4.03_m}),
              0.1);
  }
}

// robot-code/arrive-with.mdx: the align command takes the last stretch.
struct ArriveWithFraction final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_CENTER).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/arrive-with.mdx fraction
    // align_ and release_ are stored frc2::CommandPtr members.
    route.to(REEF_G)
        .arrive_with(0.85, align_.get())   // the align drives the last 15%
        .run_after(release_.get());
    // docs-snippet-end
    run(std::move(route));
  }
};

struct ArriveWithArrival final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_CENTER).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/arrive-with.mdx arrival
    route.to(REEF_G)
        .arrive_with(align_.get())
        .run_after(release_.get());
    // docs-snippet-end
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, ArriveWithHandsTheDriveToTheAlign) {
  {
    RobotSim<ArriveWithFraction> sim;
    sim.loops(5);
    DriverStation::autonomous();
    sim.loops(1);
    auto* routine = sim.robot().scheduled_auto();
    ASSERT_TRUE(sim.until([routine] { return !tempo_sim::scheduled(routine); }, 20.0));
    EXPECT_GE(sim.robot().align_loops, 10) << "the align ran its 0.3 s";
  }
  tempo_sim::reset_process_state();
  {
    RobotSim<ArriveWithArrival> sim;
    sim.loops(5);
    DriverStation::autonomous();
    sim.loops(1);
    auto* routine = sim.robot().scheduled_auto();
    ASSERT_TRUE(sim.until([routine] { return !tempo_sim::scheduled(routine); }, 20.0));
    EXPECT_GE(sim.robot().align_loops, 10) << "the align ran its 0.3 s";
    EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{5.77_m, 4.03_m}),
              0.1);
  }
}

// robot-code/conditions.mdx.
struct ConditionsTriggers final : DocsRobot {
  void Author() override {
    intake.Preload();
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/conditions.mdx triggers
    // prepare_, red_ and green_ are stored frc2::CommandPtr members.
    route.to(REEF_KR)
        .run(tempo::Condition::remaining(1.0), prepare_.get())
        // seconds since the auto started
        .run(tempo::Condition::match_time(1.0), red_.get())
        .run_while(tempo::Condition::near(REEF_KR, 1.5_m) && tempo::Condition::when(
                       [this] { return intake.HasPiece(); }),
            green_.get());
    // docs-snippet-end
    run(std::move(route));
  }
};

struct ConditionsProgress final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/conditions.mdx progress
    route.to(REEF_KR)
        .run(tempo::Condition::progress(0.2), stow_.get())        // 20% of the path
        .run(tempo::Condition::remaining(1.0), prepare_.get());  // 1 m of path left
    // docs-snippet-end
    run(std::move(route));
  }
};

// the REEFSCAPE 2025 pack with the [[regions]] TOML blocks `page` adds to it.
tempo::GamePack teaching_pack_with_regions_of(const std::string& page) {
  std::string toml = read_text(tempo_docs::teaching_pack_path()) + "\n";
  const auto lines = split_lines(read_text(kDocsRoot / page));
  for (std::size_t i = 0; i < lines.size(); ++i) {
    if (trim(lines[i]) != "```toml" || i + 1 >= lines.size() ||
        trim(lines[i + 1]) != "[[regions]]") {
      continue;
    }
    for (++i; i < lines.size() && trim(lines[i]).rfind("```", 0) != 0; ++i) toml += lines[i] + "\n";
    toml += "\n";
  }
  return tempo::GamePack::from_toml(toml);
}

struct ConditionsPassed final : DocsRobot {
  void Author() override {
    tempo::Tempo::use_game_pack_for_testing(teaching_pack_with_regions_of("robot-code/conditions.mdx"));
    auto route = tempo::Composer::start_at(START_CENTER).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/conditions.mdx passed
    route.to(REEF_G)
        .to(STATION_LEFT)
            .run(tempo::Condition::passed("reef"), stow_.get())                         // level with the reef
            .run(tempo::Condition::entered("stationApproach"), intakeCommand_.get());  // crossing in
    // docs-snippet-end
    run(std::move(route));
  }
};

struct ConditionsWhen final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/conditions.mdx when
    route.to(STATION_LEFT)
        .run(tempo::Condition::when([this] { return intake.HasPiece(); }), stow_.get());
    // docs-snippet-end
    run(std::move(route));
  }
};

struct ConditionsCombined final : DocsRobot {
  void Author() override {
    tempo::Tempo::use_game_pack_for_testing(teaching_pack_with_regions_of("robot-code/conditions.mdx"));
    intake.Preload();
    // docs-snippet: robot-code/conditions.mdx combined
    tempo::Condition ready_to_score = tempo::Condition::near(REEF_KR, 1.5_m)
        && tempo::Condition::when([this] { return intake.HasPiece(); });
    tempo::Condition near_reef = tempo::Condition::near(REEF_IR, 1.5_m)
        || tempo::Condition::near(REEF_KR, 1.5_m);
    tempo::Condition at_station = tempo::Condition::inside("stationApproach");
    tempo::Condition away_from_station = !at_station;
    // docs-snippet-end
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    route.to(REEF_KR).run(ready_to_score, prepare_.get()).run(away_from_station, stow_.get())
        .run(near_reef, red_.get());
    route.to(STATION_LEFT).run(at_station, intakeCommand_.get());
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, ConditionsPageRoutesRun) {
  const Outcome triggers = run_auto<ConditionsTriggers>();
  EXPECT_TRUE(triggers.finished);
  EXPECT_TRUE(triggers.log.started("PrepareL4")) << "remaining(1.0) fired";
  tempo_sim::reset_process_state();
  const Outcome progress = run_auto<ConditionsProgress>();
  EXPECT_TRUE(progress.log.started("Stow"));
  EXPECT_TRUE(progress.log.started("PrepareL4"));
  tempo_sim::reset_process_state();
  const Outcome passed = run_auto<ConditionsPassed>();
  EXPECT_TRUE(passed.finished);
  EXPECT_TRUE(passed.log.started("Stow")) << "passed(reef) fired";
  EXPECT_TRUE(passed.log.started("IntakeCommand")) << "entered(stationApproach) fired";
  tempo_sim::reset_process_state();
  expect_runs<ConditionsWhen>();
  tempo_sim::reset_process_state();
  const Outcome combined = run_auto<ConditionsCombined>();
  EXPECT_TRUE(combined.finished);
  EXPECT_TRUE(combined.log.give_ups.empty());
  EXPECT_TRUE(combined.log.started("PrepareL4")) << "ready_to_score fired";
  EXPECT_TRUE(combined.log.started("Stow")) << "away_from_station fired";
  EXPECT_TRUE(combined.log.started("IntakeCommand")) << "at_station fired";
  EXPECT_TRUE(combined.log.started("SolidRed")) << "near_reef fired";
}

// the triggers block raises the elevator with 1 m left and lights the LEDs
// green near the branch with the preloaded coral.
TEST_F(DocsSnippets, ConditionsTriggersPrepareAndLightTheLeds) {
  const Outcome outcome = run_auto<ConditionsTriggers>();
  EXPECT_TRUE(outcome.finished);
  EXPECT_TRUE(outcome.log.give_ups.empty());
  EXPECT_TRUE(outcome.log.started("PrepareL4")) << "remaining(1.0) fired";
  EXPECT_TRUE(outcome.log.started("SolidGreen")) << "near && has piece held";
}

// robot-code/extensions.mdx.
struct ExtensionsRoute final : DocsRobot {
  void Author() override {
    const frc::Pose2d start = START_LEFT;
    const frc::Translation2d open_field{6.5_m, 6.6_m};
    const frc::Translation2d pickup{2.5_m, 6.6_m};
    const frc::Translation2d staging{2.5_m, 5.6_m};
    auto route =
    // docs-snippet: robot-code/extensions.mdx route
    tempo::Composer::start_at(start)
        .to(open_field)                                      // frame and bumpers only
        .to(pickup)
            .extension(tempo::RobotExtension::front(0.35))   // intake out from this leg on
        .to(staging)
            .extension(tempo::RobotExtension::none());       // stowed again from here
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct ExtensionsBindings final : DocsRobot {
  void Author() override {
    frc2::Command* deployIntake = deploy_.get();
    frc2::Command* stowIntake = stow_.get();
    frc2::Command* scoreArm = score_.get();
    // docs-snippet: robot-code/extensions.mdx bindings
    tempo::Tempo::extensions()
        .define("IntakeOut", tempo::RobotExtension::front(0.35))
        .define("ArmBack",   tempo::RobotExtension::back(0.28));

    tempo::Tempo::commands()
        .bind("deployIntake", deployIntake, tempo::CommandEffect::set("IntakeOut"))
        .bind("stowIntake",   stowIntake,   tempo::CommandEffect::clear())
        .bind("scoreArm",     scoreArm,     tempo::CommandEffect::while_running("ArmBack"));
    // docs-snippet-end
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    route.to(6.5, 6.6).run_before(deployIntake).to(2.5, 6.6).run_after(stowIntake);
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, ExtensionsPageRoutesRun) {
  expect_runs<ExtensionsRoute>();
  tempo_sim::reset_process_state();
  expect_runs<ExtensionsBindings>();
}

// robot-code/fail-cases.mdx.
struct FailCasesGiveUp final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/fail-cases.mdx give-up
    // recover_ is a stored frc2::CommandPtr from superstructure.Recover().
    route.to(STATION_LEFT)
        .give_up_after(2.0)                                   // 2 s to drive and plan
        .end_when([this] { return intake.HasPiece(); })       // stop short once loaded
        .run_on_failure(recover_.get());
    // docs-snippet-end
    run(std::move(route));
  }
};

struct FailCasesBounded final : DocsRobot {
  void Author() override {
    left_coral.drive(keep(tempo::Composer::start_at(START_LEFT)
                                .origin_alliance(tempo::Alliance::Blue).reset_odometry(true)
                                .to(REEF_IR)));
    // docs-snippet: robot-code/fail-cases.mdx bounded
    auto bounded = tempo::Setlist::named("Bounded left coral")
        .race(frc2::cmd::Wait(14.5_s), left_coral);
    // docs-snippet-end
    run(std::move(bounded));
  }
  tempo::Setlist left_coral = tempo::Setlist();
};

struct FailCasesCycle final : DocsRobot {
  void Author() override {
    tempo::Composer& to_station = keep(tempo::Composer::start_at(START_LEFT)
                                           .origin_alliance(tempo::Alliance::Blue)
                                           .reset_odometry(true).to(STATION_LEFT));
    // docs-snippet: robot-code/fail-cases.mdx cycle
    auto cycle = tempo::Setlist::named("Cycle")
        .drive(to_station)
            .give_up_after(4.0)
            .run_on_failure(recover_.get());
    // docs-snippet-end
    run(std::move(cycle));
  }
};

TEST_F(DocsSnippets, FailCasesPageRoutesRun) {
  // the leg either arrives within its 2 s or gives up and starts the recovery.
  const Outcome give_up = run_auto<FailCasesGiveUp>();
  EXPECT_TRUE(give_up.finished);
  EXPECT_EQ(give_up.log.give_ups.empty(), !give_up.log.started("Recover"));
  EXPECT_FALSE(give_up.log.arrivals.empty());
  tempo_sim::reset_process_state();
  const Outcome bounded = run_auto<FailCasesBounded>();
  EXPECT_TRUE(bounded.finished) << "the race ends with the auto or the 14.5 s wait, whichever is first";
  tempo_sim::reset_process_state();
  expect_runs<FailCasesCycle>();
}

// robot-code/followers.mdx.
struct FollowersStandard final : DocsRobot {
  void Author() override {
    // docs-snippet: robot-code/followers.mdx standard
    auto route = tempo::Composer::start_at(START_LEFT)
        .control(tempo::Control::standard())
        .to(REEF_IR)
        .to(STATION_LEFT);
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct FollowersCustom final : DocsRobot {
  void Author() override {
    // docs-snippet: robot-code/followers.mdx custom
    auto route = tempo::Composer::start_at(START_LEFT)
        .control(tempo::Control::custom([](const tempo::ControlContext& ctx) {
            constexpr double kx = 4.0, ky = 4.0;
            const frc::Pose2d robot = tempo::wpi::robot_pose(ctx);
            const frc::Pose2d setpoint = tempo::wpi::setpoint_pose(ctx);
            double vx = ctx.setpoint_vx_mps + kx * (setpoint.X() - robot.X()).value();
            double vy = ctx.setpoint_vy_mps + ky * (setpoint.Y() - robot.Y()).value();
            double c = std::cos(-robot.Rotation().Radians().value());
            double s = std::sin(-robot.Rotation().Radians().value());
            return frc::ChassisSpeeds{units::meters_per_second_t{vx * c - vy * s},
                                      units::meters_per_second_t{vx * s + vy * c},
                                      tempo::wpi::suggested(ctx).omega};
        }))
        .to(REEF_IR);
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct FollowersFilter final : DocsRobot {
  // docs-snippet: robot-code/followers.mdx filter
  // Members of the class that builds the route. The filter below reaches them through this.
  frc::SlewRateLimiter<units::meters_per_second> vxLimiter{3.0_mps_sq};   // m/s^2
  frc::SlewRateLimiter<units::meters_per_second> vyLimiter{3.0_mps_sq};
  // docs-snippet-end

  void Author() override {
    // docs-snippet: robot-code/followers.mdx filter
    auto route = tempo::Composer::start_at(START_LEFT)
        .control(tempo::Control::standard().then_filter([this](frc::ChassisSpeeds s) {
            s.vx = vxLimiter.Calculate(s.vx);
            s.vy = vyLimiter.Calculate(s.vy);
            return s;
        }))
        .limits(3.5, 3.0, 6.0)   // m/s, m/s^2, m/s^2 centripetal
        .to(REEF_IR);
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, FollowersPageRoutesRun) {
  expect_runs<FollowersStandard>();
  tempo_sim::reset_process_state();
  expect_runs<FollowersCustom>();
  tempo_sim::reset_process_state();
  const Outcome filtered = run_auto<FollowersFilter>();
  EXPECT_TRUE(filtered.finished);
  // the leg's acceleration limit matches the limiter's, so every loop's change
  // in vx and vy stays within 3 m/s^2, the stop at REEF_IR included
  ASSERT_FALSE(filtered.log.speeds.empty());
  for (std::size_t i = 1; i < filtered.log.speeds.size(); ++i) {
    const auto& before = filtered.log.speeds[i - 1];
    const auto& after = filtered.log.speeds[i];
    EXPECT_LE(std::abs((after.vx - before.vx).value()), 3.0 * 0.02 + 1e-6) << "loop " << i;
    EXPECT_LE(std::abs((after.vy - before.vy).value()), 3.0 * 0.02 + 1e-6) << "loop " << i;
  }
}

// the page's slew-rate filtered route ends at REEF_IR.
TEST_F(DocsSnippets, FollowersFilterEndsAtTheTarget) {
  const Outcome filtered = run_auto<FollowersFilter>();
  EXPECT_TRUE(filtered.finished);
  EXPECT_LT(tempo_sim::distance(filtered.end, frc::Translation2d{5.13_m, 5.14_m}), 0.10);
}

// robot-code/headings.mdx. The open-floor start these routes leave from is clear of
// the reef and the barge post of the REEFSCAPE 2025 pack.
const frc::Pose2d kOpenFloor{6.3_m, 1.5_m, 0_deg};

struct HeadingsWaypoints final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(kOpenFloor).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/headings.mdx waypoints
    route.to(6.5, 4.0);                                   // no heading
    route.to(8.0, 2.0, tempo::angles::deg(90));           // arrive facing 90 deg
    route.to(frc::Pose2d{5.77_m, 4.03_m, 180_deg});      // the pose's heading
    // docs-snippet-end
    run(std::move(route));
  }
};

struct HeadingsBias final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/headings.mdx bias
    route.to(1.13, 7.00, tempo::angles::deg(126), tempo::Bias::Toward(126_deg, 0.6_m));
    // docs-snippet-end
    run(std::move(route));
  }
};

struct HeadingsRotationTargets final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(kOpenFloor).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/headings.mdx rotation-targets
    route.to(7.5, 4.0)
        .rotation_target(0.3, tempo::angles::deg(45))
        .rotation_target(0.8, tempo::angles::deg(90));
    // docs-snippet-end
    run(std::move(route));
  }
};

struct HeadingsLocks final : DocsRobot {
  void Author() override {
    const frc::Pose2d start = kOpenFloor;
    const frc::Translation2d gap_entry{7.5_m, 1.5_m};
    const frc::Translation2d gap_exit{9.5_m, 1.5_m};
    const frc::Translation2d destination{10.5_m, 3.0_m};
    auto route =
    // docs-snippet: robot-code/headings.mdx locks
    tempo::Composer::start_at(start)
        .to(gap_entry)
            .rotation_lock(0.5)    // hold the heading from halfway to gap_entry
        .to(gap_exit)
        .to(destination)
            .rotation_key(0.3);    // turn again from 30% of the way to destination
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct HeadingsAim final : DocsRobot {
  void Author() override {
    const auto start = [] {
      return tempo::Composer::start_at(kOpenFloor).origin_alliance(tempo::Alliance::Blue)
          .reset_odometry(true);
    };
    auto whole_leg = start();
    auto from_halfway = start();
    auto window = start();
    auto near_reef = start();
    // docs-snippet: robot-code/headings.mdx aim
    const frc::Translation2d REEF_CENTER{4.489_m, 4.026_m};

    whole_leg.to(7.5, 4.0).aim_target(REEF_CENTER);            // whole leg
    from_halfway.to(7.5, 4.0).aim_target(0.5, REEF_CENTER);    // from halfway to the end
    window.to(7.5, 4.0).aim_target(0.2, 0.6, REEF_CENTER);     // 20% to 60%, then the planned heading
    near_reef.to(7.5, 4.0).aim_target(tempo::Condition::near(REEF_CENTER, 4_m), REEF_CENTER);  // within 4 m
    // docs-snippet-end
    // Every form plans; the robot drives the whole-leg aim.
    for (auto* route : {&from_halfway, &window, &near_reef}) keep(std::move(*route)).warmup();
    run(std::move(whole_leg));
  }
};

/// a vision estimate and a shot solver for the supplied aims.
struct RobotState {
  std::optional<frc::Translation2d> ReefTarget() const { return frc::Translation2d{4.489_m, 4.026_m}; }
  std::optional<double> TargetAngleRad() const { return std::numbers::pi; }
};

struct HeadingsSuppliedAim final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(kOpenFloor).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/headings.mdx supplied
    // Face the vision-estimated reef center.
    route.to(7.5, 4.0)
        .aim_target([&]() -> std::optional<frc::Translation2d> {
            return robotState.ReefTarget();
        });

    // Hold the shot solver's heading from 60% of the way.
    route.to(7.5, 4.0)
        .aim_target(0.6, [&]() -> std::optional<double> {
            return robotState.TargetAngleRad();
        });
    // docs-snippet-end
    run(std::move(route));
  }
  RobotState robotState;
};

struct HeadingsRates final : DocsRobot {
  void Author() override {
    const frc::Translation2d REEF_CENTER{4.489_m, 4.026_m};
    auto route = tempo::Composer::start_at(kOpenFloor).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/headings.mdx rates
    // Face 90 deg by halfway, turning at most 180 deg/s.
    route.to(7.5, 4.0)
        .rotation_target(0.5, tempo::angles::deg(90), tempo::rates::deg_per_sec(180));
    // Track the reef center, turning at most 270 deg/s.
    route.to(7.5, 4.0)
        .aim_target(REEF_CENTER, tempo::rates::deg_per_sec(270));
    // docs-snippet-end
    run(std::move(route));
  }
};

struct HeadingsFacingTravel final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(kOpenFloor).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/headings.mdx facing-travel
    // Drive nose-first along the path, then face -60 deg to score.
    route.to(6.0, 2.0)
            .facing_travel()
        .to(3.85, 5.14, tempo::angles::deg(-60));
    // docs-snippet-end
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, HeadingsWaypointHeadings) {
  const Outcome outcome = run_auto<HeadingsWaypoints>();
  EXPECT_TRUE(outcome.finished);
  EXPECT_TRUE(outcome.log.give_ups.empty());
  EXPECT_LT(tempo_sim::heading_error(outcome.end.Rotation(), frc::Rotation2d{180_deg}), 0.06);
}
TEST_F(DocsSnippets, HeadingsBias) { expect_runs<HeadingsBias>(); }
TEST_F(DocsSnippets, HeadingsRotationTargets) { expect_runs<HeadingsRotationTargets>(); }
TEST_F(DocsSnippets, HeadingsRotationLocksAndKeys) { expect_runs<HeadingsLocks>(); }
// the pose at which leg `leg`'s first aim started, if it did.
std::optional<frc::Pose2d> aim_start(const tempo_sim::TempoLog& log, int leg) {
  for (std::size_t i = 0; i < log.rotations.size(); ++i) {
    if (log.rotations[i].leg == leg) return log.rotation_poses[i];
  }
  return std::nullopt;
}

// each aim form plans on its own route, and the whole-leg aim starts on its leg.
TEST_F(DocsSnippets, HeadingsAimTargets) {
  const Outcome outcome = run_auto<HeadingsAim>();
  EXPECT_TRUE(outcome.finished);
  EXPECT_TRUE(outcome.log.give_ups.empty());
  EXPECT_TRUE(aim_start(outcome.log, 0).has_value()) << "the whole-leg aim started";
}

// the page's near aim on a leg that starts 6.5 m from the reef center.
struct HeadingsNearAim final : DocsRobot {
  void Author() override {
    const frc::Translation2d REEF_CENTER{4.489_m, 4.026_m};
    auto route = tempo::Composer::start_at(11.0, 4.0, tempo::angles::deg(180))
        .origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    route.to(7.5, 4.0).aim_target(tempo::Condition::near(REEF_CENTER, 4_m), REEF_CENTER);  // within 4 m
    run(std::move(route));
  }
};

// the near aim waits until the robot is within 4 m of the reef center.
TEST_F(DocsSnippets, HeadingsNearAimWaitsForTheDistance) {
  const Outcome outcome = run_auto<HeadingsNearAim>();
  EXPECT_TRUE(outcome.finished);
  EXPECT_TRUE(outcome.log.give_ups.empty());
  const auto pose = aim_start(outcome.log, 0);
  ASSERT_TRUE(pose.has_value()) << "the near aim started";
  const frc::Translation2d reef{4.489_m, 4.026_m};
  EXPECT_GT(tempo_sim::distance(*pose, frc::Translation2d{11.0_m, 4.0_m}), 1.5)
      << "the aim started after the leg did";
  EXPECT_LT(pose->Translation().Distance(reef).value(), 4.1) << "within 4 m";
}
TEST_F(DocsSnippets, HeadingsSuppliedAims) { expect_runs<HeadingsSuppliedAim>(); }
TEST_F(DocsSnippets, HeadingsTurnRates) { expect_runs<HeadingsRates>(); }
TEST_F(DocsSnippets, HeadingsFacingTravel) { expect_runs<HeadingsFacingTravel>(); }

// robot-code/hooks-and-triggers.mdx.
struct HooksRoute final : DocsRobot {
  void Author() override {
    // docs-snippet: robot-code/hooks-and-triggers.mdx route
    // prepare_, score_ and intakeCommand_ are frc2::CommandPtr members that outlive the route.
    tempo::Composer route = tempo::Composer::start_at(START_LEFT)
        .to(REEF_IR)
            .run(0.6, prepare_.get())                     // from 60% of the drive, keeps driving
            .run_after(score_.get())                      // stopped at the reef; robot waits
        .to(STATION_LEFT)
            .run(0.5, intakeCommand_.get())
            .wait_until([this] { return intake.HasPiece(); }, 1.5_s)  // stopped; up to 1.5 s
        .finally_do([this] { superstructure.SetGoal(Goal::Stow); });
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct HooksOrder final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/hooks-and-triggers.mdx order
    route.to(STATION_LEFT)
            .run_after(intakeCommand_.get())  // 1: at the station
        .to(REEF_KR)
            .run_before(stow_.get())          // 2: still at the station
            .run_after(score_.get())          // 3: at REEF_KR
            .run_after(stow_again_.get());    // 4: starts as score_ ends
    // docs-snippet-end
    run(std::move(route));
  }
};

struct HooksWindows final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/hooks-and-triggers.mdx windows
    route.to(STATION_LEFT)
        .run(0, 1, intakeCommand_.get())     // whole drive, ended at arrival
        .run(0.2, 0.9,                       // set a goal at 20%, clear it at 90%
            [this] { intake.SetGoal(Goal::Deploy); },
            [this] { intake.SetGoal(Goal::Stow); });
    // docs-snippet-end
    run(std::move(route));
  }
};

/// a superstructure that reaches a goal on the tenth check after it is set.
class SlowSuperstructure final : public frc2::SubsystemBase {
 public:
  void SetGoal(Goal goal) {
    goal_ = goal;
    checks_ = 0;
  }
  bool AtGoal() { return ++checks_ >= 10; }
  frc2::CommandPtr ShootCommand() {
    return RunOnce([this] { shot_at_goal = checks_ >= 10; }).WithName("ShootCommand");
  }
  Goal goal() const { return goal_; }
  bool shot_at_goal = false;

 private:
  Goal goal_ = Goal::Stow;
  int checks_ = 0;
};

struct HooksLambdas final : DocsRobot {
  SlowSuperstructure superstructure;
  frc2::CommandPtr shoot_ = superstructure.ShootCommand();

  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/hooks-and-triggers.mdx lambdas
    // shoot_ is a stored frc2::CommandPtr from superstructure.ShootCommand().
    route.to(NET_SHOT)
        .run_after([this] { superstructure.SetGoal(Goal::Net); })
        .wait_until([this] { return superstructure.AtGoal(); }, 2_s)
        .run_after(shoot_.get());
    // docs-snippet-end
    run(std::move(route));
  }
};

struct HooksRunWhile final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/hooks-and-triggers.mdx run-while
    // intakeCommand_ is a stored frc2::CommandPtr from intake.IntakeCommand().
    route.to(REEF_KR)
        .run_while(tempo::Condition::near(REEF_KR, 1.5_m),
            [this] { superstructure.SetGoal(Goal::L4); },
            [this] { superstructure.SetGoal(Goal::Stow); })
        .to(STATION_LEFT)
        .run_while(tempo::Condition::near(STATION_LEFT, 1.0_m), intakeCommand_.get());
    // docs-snippet-end
    run(std::move(route));
  }
};

struct HooksSetlistHook final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/hooks-and-triggers.mdx setlist
    tempo::Setlist shot = tempo::Setlist()
        .then([this] { superstructure.SetGoal(Goal::Net); })
        .wait_until([this] { return superstructure.IsShooting(); })
        .wait(1.5_s)
        .finally_do([this] { superstructure.SetGoal(Goal::Stow); });

    route.to(NET_SHOT).run_after(shot)   // stopped at the net
        .to(REEF_G).run(0.8, shot);      // from 80% of the next drive
    // docs-snippet-end
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, HooksPageRoutesRun) {
  const Outcome route = run_auto<HooksRoute>();
  EXPECT_TRUE(route.finished);
  EXPECT_TRUE(route.log.started("PrepareL4"));
  EXPECT_TRUE(route.log.started("ScoreL4"));
  EXPECT_TRUE(route.log.started("IntakeCommand"));
  tempo_sim::reset_process_state();
  expect_runs<HooksOrder>();
  tempo_sim::reset_process_state();
  expect_runs<HooksWindows>();
  tempo_sim::reset_process_state();
  const Outcome run_while = run_auto<HooksRunWhile>();
  EXPECT_TRUE(run_while.finished);
  EXPECT_TRUE(run_while.log.give_ups.empty());
  EXPECT_TRUE(run_while.log.started("IntakeCommand")) << "near(STATION_LEFT) held";
}

TEST_F(DocsSnippets, HooksLambdasShootOnceAtTheGoal) {
  tempo_sim::TempoLog log;
  log.apply();
  RobotSim<HooksLambdas> sim;
  sim.loops(5);
  DriverStation::autonomous();
  sim.loops(1);
  auto* routine = sim.robot().scheduled_auto();
  ASSERT_TRUE(sim.until([routine] { return !tempo_sim::scheduled(routine); }, 20.0));
  EXPECT_EQ(sim.robot().superstructure.goal(), Goal::Net);
  EXPECT_TRUE(log.started("ShootCommand"));
  EXPECT_TRUE(sim.robot().superstructure.shot_at_goal) << "the shot waited for the goal";
}

TEST_F(DocsSnippets, HooksSetlistAsAHook) {
  RobotSim<HooksSetlistHook> sim;
  sim.loops(5);
  DriverStation::autonomous();
  sim.loops(1);
  auto* routine = sim.robot().scheduled_auto();
  ASSERT_TRUE(sim.until([routine] { return !tempo_sim::scheduled(routine); }, 25.0));
  EXPECT_EQ(sim.robot().superstructure.goal(), Goal::Stow);
  EXPECT_GE(sim.robot().superstructure.goals_set, 4) << "the shot ran twice";
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{5.77_m, 4.03_m}),
            0.1);
}

// robot-code/junctions-and-presets.mdx.
struct JunctionsPresets final : DocsRobot {
  void Author() override {
    const frc::Pose2d START = START_LEFT;
    const frc::Translation2d MIDFIELD{6.5_m, 6.6_m};
    const frc::Pose2d SCORING_POSE = REEF_IR;
    const frc::Pose2d INTAKE_STATION = STATION_LEFT;
    auto route =
    // docs-snippet: robot-code/junctions-and-presets.mdx presets
    // score_ is a stored frc2::CommandPtr.
    tempo::Composer::start_at(START)
        .origin_alliance(tempo::Alliance::Blue)
        .to(MIDFIELD)                     // Full and Through, the defaults
        .speed(tempo::Speed::Careful)
        .to(SCORING_POSE)                 // this leg drives at Careful
            .arrival(tempo::Arrival::pause(0.3))
            .run_after(score_.get())
        .speed(tempo::Speed::Full)
        .to(INTAKE_STATION)
            .arrival(tempo::Arrival::Stop());
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct JunctionsLimits final : DocsRobot {
  void Author() override {
    const frc::Pose2d SCORING_POSE = REEF_IR;
    const frc::Pose2d INTAKE_STATION = STATION_LEFT;
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/junctions-and-presets.mdx limits
    // 3.5 m/s, 4.0 m/s^2, 6.0 m/s^2 centripetal from the next leg on.
    route.limits(3.5, 4.0, 6.0)
        .to(SCORING_POSE)
        // Also cap turning at 3 rad/s and 6 rad/s^2.
        .limits(3.5, 4.0, 6.0, 3.0, 6.0)
        .to(INTAKE_STATION);
    // docs-snippet-end
    // docs-snippet: robot-code/junctions-and-presets.mdx within
    route.to(INTAKE_STATION)
        .arrive_within(0.02, 1.5 * std::numbers::pi / 180.0);
    // docs-snippet-end
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, JunctionsAndPresetsRoutesRun) {
  const Outcome presets = run_auto<JunctionsPresets>();
  EXPECT_TRUE(presets.finished);
  EXPECT_TRUE(presets.log.give_ups.empty());
  EXPECT_TRUE(presets.log.started("ScoreL4"));
  tempo_sim::reset_process_state();
  const Outcome limits = run_auto<JunctionsLimits>();
  EXPECT_TRUE(limits.finished);
  EXPECT_TRUE(limits.log.give_ups.empty());
  double fastest = 0.0;
  for (const auto& speeds : limits.log.speeds) {
    fastest = std::max(fastest, std::hypot(speeds.vx.value(), speeds.vy.value()));
  }
  EXPECT_LE(fastest, 3.5 + 0.1) << "the legs keep to 3.5 m/s";
}

// robot-code/live-tuning.mdx: limits read from NetworkTables apply to the next run.
struct LiveTuning final : DocsRobot {
  // docs-snippet: robot-code/live-tuning.mdx
  // Members, so they outlive the config.
  static nt::DoubleEntry Tunable(std::string_view key, double initial) {
      auto entry = nt::NetworkTableInstance::GetDefault().GetDoubleTopic(key).GetEntry(initial);
      entry.Set(initial);  // publish the starting value
      return entry;
  }
  nt::DoubleEntry translationKp = Tunable("/Tempo/Tuning/TranslationKp", 8.0);
  nt::DoubleEntry rotationKp = Tunable("/Tempo/Tuning/RotationKp", 6.0);
  nt::DoubleEntry maxSpeed = Tunable("/Tempo/Tuning/MaxSpeed", 4.0);  // m/s
  // docs-snippet-end

  void Author() override {
    // docs-snippet: robot-code/live-tuning.mdx
    // Runs once at startup, in place of the fixed-value config.
    auto config = tempo::TempoConfig{}
        // ... the rest of the config
        .with_pid([this] { return translationKp.Get(); },
                  [this] { return rotationKp.Get(); })
        .with_limits(tempo::LimitsConfigs{}.max_velocity([this] { return maxSpeed.Get(); }));
    // docs-snippet-end
    tempo::Tempo::configure(with_guide_robot(config));
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true).to(STATION_LEFT);
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, LiveTuningChangesTheNextRun) {
  RobotSim<LiveTuning> sim;
  const auto top_speed = [&] {
    tempo_sim::TempoLog log;
    log.apply();
    sim.loops(5);
    DriverStation::autonomous();
    sim.loops(1);
    auto* routine = sim.robot().scheduled_auto();
    EXPECT_TRUE(sim.until([routine] { return !tempo_sim::scheduled(routine); }, 25.0));
    DriverStation::disable();
    sim.loops(5);
    double fastest = 0.0;
    for (const auto& speeds : log.speeds) {
      fastest = std::max(fastest, std::hypot(speeds.vx.value(), speeds.vy.value()));
    }
    return fastest;
  };
  const double tuned_four = top_speed();
  EXPECT_LE(tuned_four, 4.0 + 0.1);
  EXPECT_GT(tuned_four, 3.0);
  nt::NetworkTableInstance::GetDefault().GetEntry("/Tempo/Tuning/MaxSpeed").SetDouble(2.0);
  sim.loops(10);
  const double tuned_two = top_speed();
  EXPECT_LE(tuned_two, 2.0 + 0.1) << "the next run keeps to the tuned 2 m/s";
}

// robot-code/logging-sink.mdx and reference/api/tempo-logging.mdx: the consumers
// and the three sinks, each fed by a run.
// docs-snippet: robot-code/logging-sink.mdx networktables
class NetworkTablesSink final : public tempo::wpi::TempoLogSink {
public:
    void pose(const std::string& key, const frc::Pose2d& value) override {
        auto [it, added] = poses_.try_emplace(key);
        if (added) it->second = nt_.GetStructTopic<frc::Pose2d>(Topic(key)).Publish();
        it->second.Set(value);
    }
    void poses(const std::string& key, const std::vector<frc::Pose2d>& value) override {
        auto [it, added] = paths_.try_emplace(key);
        if (added) it->second = nt_.GetStructArrayTopic<frc::Pose2d>(Topic(key)).Publish();
        it->second.Set(value);
    }
    void number(const std::string& key, double value) override {
        auto [it, added] = numbers_.try_emplace(key);
        if (added) it->second = nt_.GetDoubleTopic(Topic(key)).Publish();
        it->second.Set(value);
    }
    void text(const std::string& key, const std::string& value) override {
        auto [it, added] = texts_.try_emplace(key);
        if (added) it->second = nt_.GetStringTopic(Topic(key)).Publish();
        it->second.Set(value);
    }
    void flag(const std::string& key, bool value) override {
        auto [it, added] = flags_.try_emplace(key);
        if (added) it->second = nt_.GetBooleanTopic(Topic(key)).Publish();
        it->second.Set(value);
    }

private:
    // "Tempo/Pose" -> "/Tempo/Pose"
    static std::string Topic(const std::string& key) {
        return key.starts_with('/') ? key : "/" + key;
    }

    nt::NetworkTableInstance nt_ = nt::NetworkTableInstance::GetDefault();
    std::map<std::string, nt::StructPublisher<frc::Pose2d>> poses_;
    std::map<std::string, nt::StructArrayPublisher<frc::Pose2d>> paths_;
    std::map<std::string, nt::DoublePublisher> numbers_;
    std::map<std::string, nt::StringPublisher> texts_;
    std::map<std::string, nt::BooleanPublisher> flags_;
};
// docs-snippet-end

// docs-snippet: robot-code/logging-sink.mdx smartdashboard
class SmartDashboardSink final : public tempo::wpi::TempoLogSink {
public:
    void pose(const std::string& key, const frc::Pose2d& value) override {
        frc::SmartDashboard::PutNumberArray(key, Flat({value}));
    }
    void poses(const std::string& key, const std::vector<frc::Pose2d>& value) override {
        frc::SmartDashboard::PutNumberArray(key, Flat(value));
    }
    void number(const std::string& key, double value) override {
        frc::SmartDashboard::PutNumber(key, value);
    }
    void text(const std::string& key, const std::string& value) override {
        frc::SmartDashboard::PutString(key, value);
    }
    void flag(const std::string& key, bool value) override {
        frc::SmartDashboard::PutBoolean(key, value);
    }

private:
    static std::vector<double> Flat(const std::vector<frc::Pose2d>& poses) {
        std::vector<double> out;
        for (const auto& pose : poses) {
            out.push_back(pose.X().value());
            out.push_back(pose.Y().value());
            out.push_back(pose.Rotation().Degrees().value());
        }
        return out;
    }
};
// docs-snippet-end

// docs-snippet: robot-code/logging-sink.mdx datalog
class DataLogSink final : public tempo::wpi::TempoLogSink {
public:
    void pose(const std::string& key, const frc::Pose2d& value) override {
        auto [it, added] = poses_.try_emplace(key, log_, key);
        it->second.Append(value);
    }
    void poses(const std::string& key, const std::vector<frc::Pose2d>& value) override {
        auto [it, added] = paths_.try_emplace(key, log_, key);
        it->second.Append(value);
    }
    void number(const std::string& key, double value) override {
        auto [it, added] = numbers_.try_emplace(key, log_, key);
        it->second.Append(value);
    }
    void text(const std::string& key, const std::string& value) override {
        auto [it, added] = texts_.try_emplace(key, log_, key);
        it->second.Append(value);
    }
    void flag(const std::string& key, bool value) override {
        auto [it, added] = flags_.try_emplace(key, log_, key);
        it->second.Append(value);
    }

private:
    wpi::log::DataLog& log_ = frc::DataLogManager::GetLog();
    std::map<std::string, wpi::log::StructLogEntry<frc::Pose2d>> poses_;
    std::map<std::string, wpi::log::StructArrayLogEntry<frc::Pose2d>> paths_;
    std::map<std::string, wpi::log::DoubleLogEntry> numbers_;
    std::map<std::string, wpi::log::StringLogEntry> texts_;
    std::map<std::string, wpi::log::BooleanLogEntry> flags_;
};
// docs-snippet-end

/// a route from the left start to the left station, logged as `install` says.
template <class Install>
struct LoggedRoute final : DocsRobot {
  void Author() override {
    Install{}();
    run(tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
            .reset_odometry(true).to(STATION_LEFT));
  }
};

struct InstallConsumers {
  void operator()() const {
    // docs-snippet: robot-code/logging-sink.mdx consumers
    tempo::wpi::TempoLogging::pose([](const frc::Pose2d& pose) {
        frc::SmartDashboard::PutNumber("Tempo/X", pose.X().value());
    }).warnings([](const tempo::TempoWarning& warning) {
        std::puts(warning.message.c_str());
    }).apply();
    // docs-snippet-end
  }
};

struct InstallNetworkTables {
  void operator()() const {
    // docs-snippet: robot-code/logging-sink.mdx everything
    tempo::wpi::TempoLogging::everything("Tempo", std::make_shared<NetworkTablesSink>())
        .except({tempo::wpi::TempoLogging::Item::Timing})
        .apply();
    // docs-snippet-end
  }
};

struct InstallSmartDashboard {
  void operator()() const {
    auto sink = std::make_shared<SmartDashboardSink>();
    // docs-snippet: reference/api/tempo-logging.mdx
    tempo::wpi::TempoLogging::everything("Tempo", sink)
        .except({tempo::wpi::TempoLogging::Item::Timing})
        .warnings([](const tempo::TempoWarning& warning) { std::puts(warning.message.c_str()); })
        .apply();
    // docs-snippet-end
  }
};

struct InstallDataLog {
  void operator()() const {
    tempo::wpi::TempoLogging::everything("Tempo", std::make_shared<DataLogSink>()).apply();
  }
};

TEST_F(DocsSnippets, LoggingConsumersAndSinksReceiveTheRun) {
  const auto number = [](const std::string& key) {
    return nt::NetworkTableInstance::GetDefault().GetEntry(key).GetDouble(-1.0);
  };
  {
    const Outcome outcome = run_auto<LoggedRoute<InstallConsumers>>();
    EXPECT_TRUE(outcome.finished);
    EXPECT_NEAR(number("/SmartDashboard/Tempo/X"), 1.13, 0.1) << "the pose consumer ran";
  }
  tempo_sim::reset_process_state();
  {
    const Outcome outcome = run_auto<LoggedRoute<InstallNetworkTables>>();
    EXPECT_TRUE(outcome.finished);
    auto pose = nt::NetworkTableInstance::GetDefault()
                    .GetStructTopic<frc::Pose2d>("/Tempo/Pose")
                    .Subscribe(frc::Pose2d{});
    EXPECT_NEAR(pose.Get().X().value(), 1.13, 0.1) << "the NetworkTables sink published the pose";
  }
  tempo_sim::reset_process_state();
  {
    const Outcome outcome = run_auto<LoggedRoute<InstallSmartDashboard>>();
    EXPECT_TRUE(outcome.finished);
    const auto pose = nt::NetworkTableInstance::GetDefault()
                          .GetEntry("/SmartDashboard/Tempo/Pose")
                          .GetDoubleArray({});
    ASSERT_EQ(pose.size(), 3u) << "the SmartDashboard sink put the pose";
    EXPECT_NEAR(pose[0], 1.13, 0.1);
  }
  tempo_sim::reset_process_state();
  {
    const auto directory =
        std::filesystem::temp_directory_path() / tempo_sim::unique_name("tempo-sim-datalog-");
    std::filesystem::create_directories(directory);
    frc::DataLogManager::Start(directory.string());
    const Outcome outcome = run_auto<LoggedRoute<InstallDataLog>>();
    EXPECT_TRUE(outcome.finished);
    // the log's writer thread writes what the run appended some time after it
    // is asked to flush, in wall time. Read the file back, flushing again until
    // the sink's pose records are in it, for the entries the sink started under
    // Tempo's prefix and the poses it appended.
    std::set<std::string> tempo_entries;
    int pose_records = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (pose_records == 0 && std::chrono::steady_clock::now() < deadline) {
      frc::DataLogManager::GetLog().Flush();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      tempo_entries.clear();
      pose_records = 0;
      for (const auto& file : std::filesystem::directory_iterator(directory)) {
        auto buffer = wpi::MemoryBuffer::GetFile(file.path().string());
        if (!buffer) continue;
        wpi::log::DataLogReader reader{std::move(*buffer)};
        if (!reader) continue;
        std::map<int, std::string> names;
        for (const auto& record : reader) {
          wpi::log::StartRecordData start;
          if (record.IsStart() && record.GetStartData(&start)) {
            names[start.entry] = std::string(start.name);
            if (start.name.starts_with("Tempo/")) tempo_entries.insert(std::string(start.name));
          } else if (!record.IsControl() && names[record.GetEntry()] == "Tempo/Pose") {
            ++pose_records;
          }
        }
      }
    }
    frc::DataLogManager::Stop();
    EXPECT_TRUE(tempo_entries.count("Tempo/Pose")) << "the DataLog sink started Tempo/Pose";
    EXPECT_GT(pose_records, 10) << "the DataLog sink appended the run's poses";
    std::filesystem::remove_all(directory);
  }
}

// robot-code/mecanum-drive.mdx: a mecanum drivetrain configured and bound in its
// own constructor, and its wheel-speed RunVelocity.
class MecanumDrive final : public frc2::SubsystemBase {
 public:
  MecanumDrive();
  void Periodic() override { sim_.Periodic(); }
  frc::Pose2d GetPose() const { return sim_.GetPose(); }
  void ResetPose(const frc::Pose2d& pose) { sim_.ResetPose(pose); }
  frc::ChassisSpeeds GetRobotRelativeSpeeds() const { return sim_.GetRobotRelativeSpeeds(); }
  void RunVelocity(const frc::ChassisSpeeds& speeds) { sim_.RunVelocity(speeds); }

 private:
  tempo_sim::SimDrive sim_{false};
};

namespace mecanum_page {
// docs-snippet: robot-code/mecanum-drive.mdx config
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_mecanum(tempo::MecanumConfigs{}
        .strafe_efficiency(0.75)   // measured; default 0.8
        .wheel_offsets({{0.28, 0.27}, {0.28, -0.27}, {-0.28, 0.27}, {-0.28, -0.27}}))  // FL, FR, BL, BR
    .with_limits(tempo::LimitsConfigs{}
        .max_velocity(3.8)         // m/s, measured forward speed
        .max_acceleration(3.0))    // m/s^2
    .with_frame(0.71, 0.71)
    .with_bumpers(tempo::BumperConfigs{}.thickness(0.09));
// docs-snippet-end
}  // namespace mecanum_page

MecanumDrive::MecanumDrive() {
  using mecanum_page::kConfig;
  // docs-snippet: robot-code/mecanum-drive.mdx config
  tempo::wpi::configure(
      [this] { return GetPose(); },
      [this](const frc::Pose2d& pose) { ResetPose(pose); },
      [this] { return GetRobotRelativeSpeeds(); },
      [this](const frc::ChassisSpeeds& speeds) { RunVelocity(speeds); },
      kConfig,
      {this});
  // docs-snippet-end
}

struct MecanumRobot final : DocsRobot {
  MecanumDrive mecanum;
  void Author() override {
    // docs-snippet: robot-code/mecanum-drive.mdx route
    constexpr double kDeg = std::numbers::pi / 180.0;

    auto route = tempo::Composer::start_at(7.58, 5.85, 180 * kDeg)
        .origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true)
        .to(5.13, 5.14, -120 * kDeg)   // REEF_IR: turns 60 deg on the way
        .to(2.5, 6.2)                  // no heading: turns to face along the leg
        .to(1.13, 7.00, 126 * kDeg);   // STATION_LEFT

    frc2::CommandPtr autoCommand = tempo::wpi::command(route);
    // docs-snippet-end
    command_ = std::move(autoCommand);
  }
  void AutonomousInit() override { frc2::CommandScheduler::GetInstance().Schedule(command_); }
  frc2::CommandPtr command_ = frc2::cmd::None();
};

struct MecanumWheels {
  units::meters_per_second_t front_left, front_right, back_left, back_right;
  void SetFrontLeftVelocity(units::meters_per_second_t v) { front_left = v; }
  void SetFrontRightVelocity(units::meters_per_second_t v) { front_right = v; }
  void SetBackLeftVelocity(units::meters_per_second_t v) { back_left = v; }
  void SetBackRightVelocity(units::meters_per_second_t v) { back_right = v; }

  // docs-snippet: robot-code/mecanum-drive.mdx kinematics
  frc::MecanumDriveKinematics kinematics{
      frc::Translation2d{0.28_m, 0.27_m}, frc::Translation2d{0.28_m, -0.27_m},
      frc::Translation2d{-0.28_m, 0.27_m}, frc::Translation2d{-0.28_m, -0.27_m}};

  void RunVelocity(const frc::ChassisSpeeds& speeds) {
      auto wheels = kinematics.ToWheelSpeeds(speeds);
      wheels.Desaturate(3.8_mps);   // scales all four together if one is over
      SetFrontLeftVelocity(wheels.frontLeft);
      SetFrontRightVelocity(wheels.frontRight);
      SetBackLeftVelocity(wheels.rearLeft);
      SetBackRightVelocity(wheels.rearRight);
  }
  // docs-snippet-end
};

TEST_F(DocsSnippets, MecanumRobotRunsTheRoute) {
  RobotSim<MecanumRobot> sim;
  sim.loops(5);
  EXPECT_EQ(tempo::Tempo::config().drivetrain_type, tempo::DrivetrainType::Mecanum);
  DriverStation::autonomous();
  sim.loops(2);
  ASSERT_TRUE(sim.robot().command_.IsScheduled());
  ASSERT_TRUE(sim.until([&] { return !sim.robot().command_.IsScheduled(); }, 20.0));
  EXPECT_LT(tempo_sim::distance(sim.robot().mecanum.GetPose(), frc::Translation2d{1.13_m, 7.00_m}),
            0.1);
  MecanumWheels wheels;
  wheels.RunVelocity(frc::ChassisSpeeds{6_mps, 0_mps, 0_rad_per_s});
  EXPECT_NEAR(wheels.front_left.value(), 3.8, 1e-9) << "desaturated to 3.8 m/s";
}

// robot-code/calibration.mdx: a CTRE drivetrain's calibration auto on a chooser of
// commands, and the same auto on a robot without the scheduler.
namespace calibration_ctre {

/// the part of a Phoenix 6 swerve drivetrain the snippet reads.
struct CtreDrivetrain {
  struct State {
    std::vector<frc::SwerveModulePosition> ModulePositions{4};
  };
  State GetState() const { return {}; }
};

struct Robot final : DocsRobot {
  CtreDrivetrain drivetrain_;
  frc::SendableChooser<frc2::Command*> autoChooser_;
  // docs-snippet: robot-code/calibration.mdx ctre
  // Members, declared after the drivetrain.
  tempo::TempoCalibration::Routine calibrate_ = tempo::TempoCalibration::all()
      .module_positions([this] { return drivetrain_.GetState().ModulePositions; });
  std::optional<frc2::CommandPtr> calibrateCommand_;
  // docs-snippet-end
  void Author() override {
    // docs-snippet: robot-code/calibration.mdx ctre
    // Runs once at startup, after tempo::wpi::configure(...).
    calibrateCommand_ = tempo::wpi::command(calibrate_);
    autoChooser_.AddOption("Calibrate", calibrateCommand_->get());  // a SendableChooser<frc2::Command*>
    // docs-snippet-end
  }
};

}  // namespace calibration_ctre

namespace calibration_unscheduled {

class Robot final : public DocsRobot {
 public:
  Robot() : DocsRobot(DocsOptions{true, false}) {}
  void Author() override {}
  void RobotPeriodic() override;
  void AutonomousInit() override;
  void TeleopInit() override;
  void DisabledInit() override;
  tempo::TempoCalibration::Routine calibrate_ = tempo::TempoCalibration::rotation();
};

// docs-snippet: robot-code/calibration.mdx unscheduled
void Robot::AutonomousInit() { calibrate_.start(); }
void Robot::RobotPeriodic() { tempo::Tempo::update(); }
void Robot::TeleopInit() { calibrate_.cancel(); }
void Robot::DisabledInit() { tempo::Tempo::stop(); }
// docs-snippet-end

}  // namespace calibration_unscheduled

namespace calibration_top_speed {

struct Robot final : DocsRobot {
  frc::SendableChooser<frc2::Command*> autoChooser_;
  // docs-snippet: robot-code/calibration.mdx top-speed
  // Members, declared after the drivetrain.
  tempo::TempoCalibration::Routine topSpeed_ = tempo::TempoCalibration::top_speed().space(9.0);
  std::optional<frc2::CommandPtr> topSpeedCommand_;
  // docs-snippet-end
  void Author() override {
    // docs-snippet: robot-code/calibration.mdx top-speed
    // Runs once at startup, after tempo::wpi::configure(...).
    topSpeedCommand_ = tempo::wpi::command(topSpeed_);
    autoChooser_.AddOption("Calibrate top speed", topSpeedCommand_->get());
    // docs-snippet-end
  }
};

}  // namespace calibration_top_speed

TEST_F(DocsSnippets, CalibrationAutosGoOnAChooserOfCommandsAndRunWithoutTheScheduler) {
  {
    RobotSim<calibration_ctre::Robot> sim;
    sim.loops(2);
    ASSERT_TRUE(sim.robot().calibrateCommand_.has_value());
    EXPECT_TRUE(sim.robot().calibrateCommand_->get()->HasRequirement(&sim.robot().drive))
        << "the command requires the drivetrain bound before it";
    EXPECT_EQ(tempo::TempoAutos::get("Tempo Calibration: All"), &sim.robot().calibrate_);
    EXPECT_FALSE(sim.robot().calibrate_.result().has_value()) << "nothing ran without a pick";
  }
  tempo_sim::reset_process_state();
  {
    RobotSim<calibration_unscheduled::Robot> sim;
    sim.loops(5);
    DriverStation::autonomous();
    sim.loops(5);
    EXPECT_FALSE(sim.robot().calibrate_.is_finished()) << "start() began a run";
    DriverStation::disable();
    sim.loops(2);
    EXPECT_TRUE(sim.robot().calibrate_.is_finished()) << "Tempo::stop() ended it";
    ASSERT_TRUE(sim.robot().calibrate_.result().has_value());
  }
  tempo_sim::reset_process_state();
  {
    RobotSim<calibration_top_speed::Robot> sim;
    sim.loops(2);
    EXPECT_EQ(tempo::TempoAutos::get("Tempo Calibration: Top Speed"), &sim.robot().topSpeed_);
  }
}

namespace calibration_saved {
// docs-snippet: robot-code/calibration.mdx saved
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    // ... the rest of the config
    .with_measured(tempo::MeasuredConfigs::saved());
// docs-snippet-end
}  // namespace calibration_saved

namespace calibration_pasted {
// docs-snippet: robot-code/calibration.mdx pasted
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_module(tempo::SwerveModules::SDS::MK4i(
            tempo::SwerveModules::SdsMk4iGear::L2, tempo::DcMotor::kraken_x60_foc(), 60.0)
        .wheel_radius(0.05031))   // from "Set this on the module"
    // ... the rest of the config
    .with_measured(tempo::MeasuredConfigs{}
        .max_velocity(3.943)
        .max_acceleration(8.101)
        // ... the rest of the calls from the report
        .acceleration_at(0.952, 8.101));
// docs-snippet-end
}  // namespace calibration_pasted

TEST_F(DocsSnippets, MeasuredLimitsConfigPart) {
  // docs-snippet: reference/api/measured-limits.mdx
  auto measured = tempo::MeasuredConfigs{}
      .max_velocity(3.943)              // m/s
      .max_acceleration(8.101)          // m/s^2
      .acceleration_at(0.952, 8.101)    // m/s, m/s^2
      .acceleration_at(2.230, 5.884)
      .max_deceleration(8.919)          // m/s^2
      .max_angular_velocity(11.0)       // rad/s
      .max_angular_acceleration(37.117) // rad/s^2
      .lag(0.078)                       // s
      .steering_lag(0.055)              // s
      .turning_at(0.639, 9.126, 34.485) // m/s, rad/s, rad/s^2
      .turning_at(1.859, 5.738, 16.613);
  // docs-snippet-end
  EXPECT_DOUBLE_EQ(measured.max_velocity_mps(), 3.943);
  EXPECT_DOUBLE_EQ(measured.steering_lag_s(), 0.055);
  EXPECT_EQ(measured.acceleration().size(), 2u);
  tempo::Tempo::configure(with_guide_robot(calibration_saved::kConfig));
  tempo::Tempo::configure(with_guide_body(calibration_pasted::kConfig));
  EXPECT_DOUBLE_EQ(tempo::Tempo::config().module_config->wheel_radius_m(), 0.05031);
  EXPECT_DOUBLE_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 3.943);
  tempo::Tempo::configure(guide_robot().with_measured(measured));
  EXPECT_DOUBLE_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 3.943);
}

// robot-code/point-to-point.mdx.
struct Reef {
  std::optional<frc::Pose2d> NearestBranch(const frc::Pose2d&) const {
    return frc::Pose2d{5.77_m, 3.86_m, 180_deg};
  }
};

struct PointToPointButtons final : DocsRobot {
  frc2::CommandXboxController& driver_ = driver;
  tempo_sim::SimDrive& drive_ = drive;
  Reef reef_;
  void Author() override {
    // docs-snippet: robot-code/point-to-point.mdx button
    driver_.A().WhileTrue(tempo::wpi::command(tempo::Tempo::to(BRANCH_G)));
    // docs-snippet-end
    // docs-snippet: robot-code/point-to-point.mdx supplier
    driver_.RightBumper().WhileTrue(tempo::wpi::command(tempo::Tempo::to([this] {
        return reef_.NearestBranch(drive_.GetPose());
    })));
    // docs-snippet-end
  }
};

TEST_F(DocsSnippets, PointToPointButtonsDriveToTheBranch) {
  for (const int button : {1, 6}) {  // A, then the right bumper
    tempo_sim::reset_process_state();
    RobotSim<PointToPointButtons> sim;
    frc::sim::DriverStationSim::SetJoystickButtonCount(0, 10);
    sim.robot().drive.ResetPose(frc::Pose2d{7.0_m, 1.5_m, 0_deg});
    DriverStation::teleop();
    sim.loops(2);
    frc::sim::DriverStationSim::SetJoystickButton(0, button, true);
    frc::sim::DriverStationSim::NotifyNewData();
    sim.seconds(5.0);
    EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{5.77_m, 3.86_m}),
              0.1)
        << "button " << button;
    frc::sim::DriverStationSim::SetJoystickButton(0, button, false);
    frc::sim::DriverStationSim::NotifyNewData();
    sim.loops(2);
  }
}

struct PointToPointTolerance final : DocsRobot {
  void Author() override {
    auto route =
    // docs-snippet: robot-code/point-to-point.mdx tolerance
    tempo::Tempo::to(BRANCH_G)
        .arrive_within(0.03, 2.0 * std::numbers::pi / 180.0)
        .give_up_after(3.0);
    // docs-snippet-end
    drive.ResetPose(frc::Pose2d{7.0_m, 1.5_m, 0_deg});
    run(std::move(route));
  }
};

struct PointToPointSetlist final : DocsRobot {
  tempo_docs::Superstructure& superstructure_ = superstructure;
  void Author() override {
    tempo::Composer to_reef = tempo::Composer::start_at(START_LEFT)
        .origin_alliance(tempo::Alliance::Blue).reset_odometry(true).to(REEF_IR);
    // docs-snippet: robot-code/point-to-point.mdx setlist
    tempo::Setlist two_piece = tempo::Setlist::named("Two Piece")
        .drive(to_reef)
        .then(superstructure_.ScoreL4())
        .drive(tempo::Tempo::to(CORAL_STATION))
        .then(superstructure_.Intake());
    // docs-snippet-end
    run(std::move(two_piece));
  }
};

TEST_F(DocsSnippets, PointToPointRoutesRun) {
  const Outcome tolerance = run_auto<PointToPointTolerance>();
  EXPECT_TRUE(tolerance.finished);
  EXPECT_LT(tempo_sim::distance(tolerance.end, frc::Translation2d{5.77_m, 3.86_m}), 0.05);
  tempo_sim::reset_process_state();
  const Outcome setlist = run_auto<PointToPointSetlist>();
  EXPECT_TRUE(setlist.finished);
  EXPECT_TRUE(setlist.log.connects.empty()) << "the point-to-point step starts where the robot is";
  EXPECT_LT(tempo_sim::distance(setlist.end, frc::Translation2d{1.13_m, 7.00_m}), 0.1);
}

// Replanning settings on the robot and on one leg.
struct ReplanningRoute final : DocsRobot {
  void Author() override {
    {
      auto replanning = tempo::ReplanningConfigs{}.opening_first(true);
      tempo::Tempo::configure(guide_robot().with_replanning(replanning));
    }
    {
      auto replanning = tempo::ReplanningConfigs{}.mode(tempo::ReplanMode::NewPath);
      EXPECT_EQ(tempo::ReplanMode::NewPath, replanning.mode());
    }
    auto route = tempo::Composer::start_at(START_LEFT)
        .to(REEF_IR)
        .to(STATION_LEFT)
            .replanning(tempo::ReplanningConfigs{}.drift(0.5))
        .to(REEF_KR)
            .replanning(std::nullopt);            // back to the robot's settings
    route.preplan_ahead(1);
    route.reset_odometry(true);
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, ReplanningRouteRuns) { expect_runs<ReplanningRoute>(); }

// robot-code/setlists.mdx.
struct SetlistsRoutes : DocsRobot {
  tempo::Composer& route(const frc::Pose2d& from, const frc::Pose2d& to, bool reset = false) {
    return keep(tempo::Composer::start_at(from).origin_alliance(tempo::Alliance::Blue)
                    .reset_odometry(reset).to(to));
  }
};

struct SetlistsLeftCoral final : SetlistsRoutes {
  void Author() override {
    tempo::Composer& to_reef_ir = route(START_LEFT, REEF_IR, true);
    tempo::Composer& to_station = route(REEF_IR, STATION_LEFT);
    // docs-snippet: robot-code/setlists.mdx left-coral
    // intakeCommand_ is a stored frc2::CommandPtr member; a run's commands borrow it.
    tempo::Setlist left_coral = tempo::Setlist::named("Left coral")
        .drive(to_reef_ir)                              // to_reef_ir sets reset_odometry(true)
        .then(superstructure.ScoreL4())
        .drive(to_station)
            .run(0, 1, intakeCommand_.get())            // for this run of to_station only
        .then(intake.IntakeCommand().WithTimeout(1.5_s));
    // docs-snippet-end
    run(std::move(left_coral));
  }
};

struct SetlistsScoreAndLeave final : SetlistsRoutes {
  void Author() override {
    tempo::Composer& to_reef_ir = route(START_LEFT, REEF_IR, true);
    // docs-snippet: robot-code/setlists.mdx score-and-leave
    // intakeCommand_ is a stored frc2::CommandPtr member.
    tempo::Setlist score_and_leave = tempo::Setlist::named("Score and leave")
        .drive(to_reef_ir)
        .then(superstructure.ScoreL4())
        .to(STATION_LEFT)
            .run(0.5, intakeCommand_.get());
    // docs-snippet-end
    run(std::move(score_and_leave));
  }
};

struct SetlistsStationCycle final : SetlistsRoutes {
  void Author() override {
    tempo::Composer& to_station = route(REEF_IR, STATION_LEFT, true);
    tempo::Composer& station_to_kr = route(STATION_LEFT, REEF_KR);
    // docs-snippet: robot-code/setlists.mdx station-cycle
    auto station_cycle = tempo::Setlist::named("Station cycle")
        .deadline(tempo::Step::drive(to_station).at(1).run(0.75, intakeCommand_.get()),
                  superstructure.Stow())
        .parallel(station_to_kr, superstructure.PrepareL4())
        .then(superstructure.ScoreL4());
    // docs-snippet-end
    run(std::move(station_cycle));
  }
};

struct SetlistsGroundIntake final : SetlistsRoutes {
  void Author() override {
    const frc::Pose2d pickup{2.4_m, 5.6_m, 180_deg};
    tempo::Composer& to_reef_ir = route(START_LEFT, REEF_IR, true);
    tempo::Composer& ir_to_pickup = route(REEF_IR, pickup);
    tempo::Composer& pickup_to_kr = route(pickup, REEF_KR);
    tempo::Composer& pickup_to_station = route(pickup, STATION_LEFT);
    // docs-snippet: robot-code/setlists.mdx ground-intake
    // prepare_ and intakeCommand_ are stored frc2::CommandPtr members.
    auto has_piece = [this] { return intake.HasPiece(); };

    tempo::Setlist score_from_pickup = tempo::Setlist()
        .drive(pickup_to_kr).run(0, 1, prepare_.get())
        .then(superstructure.ScoreL4());

    tempo::Setlist ground_intake = tempo::Setlist::named("Ground intake left")
        .drive(to_reef_ir).then(superstructure.ScoreL4())
        .drive(ir_to_pickup).run(0, 1, intakeCommand_.get()).end_when(has_piece)
        .when(has_piece, score_from_pickup)
        .otherwise(pickup_to_station);
    // docs-snippet-end
    run(std::move(ground_intake));
  }
};

struct SetlistsGroundCycle final : SetlistsRoutes {
  void Author() override {
    tempo::Composer& ir_to_kr = keep(tempo::Composer::start_at(REEF_IR)
                                         .origin_alliance(tempo::Alliance::Blue)
                                         .reset_odometry(true)
                                         .to(6.4, 6.6).to(2.4, 6.0).to(REEF_KR));
    // docs-snippet: robot-code/setlists.mdx ground-cycle
    // stow_, deploy_, intakeCommand_ and score_ are stored frc2::CommandPtr members.
    auto ground_cycle = tempo::Setlist::named("Ground cycle")
        .drive(ir_to_kr)
            .run(0, 1, stow_.get())                   // the whole run
            .at(2)
                .run_before(deploy_.get())            // the drive to waypoint 2
                .run(0.75, intakeCommand_.get())
                .end_when([this] { return intake.HasPiece(); })
            .at(3)
                .run_after(score_.get());
    // docs-snippet-end
    run(std::move(ground_cycle));
  }
};

TEST_F(DocsSnippets, SetlistsPageAutosRun) {
  const Outcome left = run_auto<SetlistsLeftCoral>();
  EXPECT_TRUE(left.finished);
  EXPECT_TRUE(left.log.give_ups.empty());
  EXPECT_TRUE(left.log.started("IntakeCommand"));
  tempo_sim::reset_process_state();
  const Outcome leave = run_auto<SetlistsScoreAndLeave>();
  EXPECT_TRUE(leave.finished);
  EXPECT_TRUE(leave.log.give_ups.empty());
  EXPECT_TRUE(leave.log.started("IntakeCommand"));
  EXPECT_LT(tempo_sim::distance(leave.end, frc::Translation2d{1.13_m, 7.00_m}), 0.1);
  tempo_sim::reset_process_state();
  const Outcome cycle = run_auto<SetlistsStationCycle>();
  EXPECT_TRUE(cycle.finished);
  EXPECT_TRUE(cycle.log.give_ups.empty());
  EXPECT_LT(tempo_sim::distance(cycle.end, frc::Translation2d{3.85_m, 5.14_m}), 0.1);
  tempo_sim::reset_process_state();
  const Outcome ground = run_auto<SetlistsGroundIntake>();
  EXPECT_TRUE(ground.finished);
  // the intake picks up a piece as it starts, so the pickup leg ends there and
  // the when() side scores from the pickup.
  EXPECT_LT(tempo_sim::distance(ground.end, frc::Translation2d{3.85_m, 5.14_m}), 0.1);
  tempo_sim::reset_process_state();
  const Outcome ground_cycle = run_auto<SetlistsGroundCycle>();
  EXPECT_TRUE(ground_cycle.finished);
  EXPECT_TRUE(ground_cycle.log.started("ScoreL4"));
}

// robot-code/stay-within.mdx.
struct StayWithinKeepIns final : DocsRobot {
  void Author() override {
    const frc::Translation2d park_target{9.25_m, 5.0_m};
    const frc::Translation2d reef_orbit{3.20_m, 4.03_m};
    const frc::Translation2d target{7.5_m, 4.5_m};
    auto park_route = tempo::Composer::start_at(frc::Pose2d{8.3_m, 5.0_m, 0_deg})
        .origin_alliance(tempo::Alliance::Blue).reset_odometry(true);
    auto reef_route = tempo::Composer::start_at(frc::Pose2d{5.80_m, 3.0_m, 90_deg})
        .origin_alliance(tempo::Alliance::Blue).reset_odometry(true);
    auto local_route = tempo::Composer::start_at(frc::Pose2d{6.5_m, 3.5_m, 0_deg})
        .origin_alliance(tempo::Alliance::Blue).reset_odometry(true);
    // docs-snippet: robot-code/stay-within.mdx keep-ins
    // Inside a rectangle beside the barge post.
    park_route.to(park_target)
        .stay_within(tempo::Region::rectangle(7.8, 4.4, 9.8, 6.0));

    // Inside the reef's bounding box grown by 1.0 m.
    reef_route.to(reef_orbit)
        .stay_within(tempo::Region::zone(tempo::Zone::named("reef")).grown_by(1.0));

    // Inside both a rectangle and a circle.
    local_route.to(target)
        .stay_within(tempo::Region::rectangle(6.0, 2.0, 8.0, 6.0))
        .stay_within(tempo::Region::circle(7.0, 4.0, 1.2));
    // docs-snippet-end
    // the reef route drives halfway around the reef, from below its right
    // face to its left face, inside the 1.0 m margin.
    tempo::Setlist all = tempo::Setlist::named("Keep-ins");
    all.drive(keep(std::move(park_route)));
    all.drive(keep(std::move(reef_route)));
    all.drive(keep(std::move(local_route)));
    run(std::move(all));
  }
};

struct StayWithinAvoid final : DocsRobot {
  void Author() override {
    const frc::Pose2d start = kOpenFloor;
    auto route =
    // docs-snippet: robot-code/stay-within.mdx avoid
    tempo::Composer::start_at(start)
        .avoid(tempo::Region::circle(6.0, 4.0, 0.8))   // clear of a partner's path
        .to(8.0, 2.0)
        .to(8.0, 6.0);
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct StayWithinIgnore final : DocsRobot {
  void Author() override {
    tempo::Tempo::use_game_pack_for_testing(teaching_pack_with_regions_of("robot-code/stay-within.mdx"));
    const frc::Pose2d start = kOpenFloor;
    auto route =
    // docs-snippet: robot-code/stay-within.mdx ignore
    tempo::Composer::start_at(start)
        .ignore(tempo::Zone::named("protectedZone"))   // this route may cross it
        .to(7.0, 1.0);
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, StayWithinKeepIns) { expect_runs<StayWithinKeepIns>(); }
TEST_F(DocsSnippets, StayWithinAvoid) { expect_runs<StayWithinAvoid>(); }
// runs R's auto and fails if it named an avoid zone its pack does not declare.
template <class R>
void expect_runs_with_declared_zones() {
  tempo_test::ConsoleCapture stderr_capture(stderr);
  expect_runs<R>();
  const std::string err = stderr_capture.finish();
  EXPECT_EQ(err.find("declares no avoid zone"), std::string::npos) << err;
}

TEST_F(DocsSnippets, StayWithinIgnore) { expect_runs_with_declared_zones<StayWithinIgnore>(); }

// robot-code/swerve-drive.mdx.
namespace swerve_page {
// docs-snippet: robot-code/swerve-drive.mdx modules
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_module(tempo::SwerveModules::SDS::MK4i(
        tempo::SwerveModules::SdsMk4iGear::L2, tempo::DcMotor::kraken_x60_foc(), 60.0))
    .with_mass(55.0)  // kg, bumpers and battery included
    .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}});
// docs-snippet-end
}  // namespace swerve_page

namespace swerve_turning {
// docs-snippet: robot-code/swerve-drive.mdx turning
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    // ... the rest of the config
    .with_limits(tempo::LimitsConfigs{}
        .max_angular_velocity(tempo::rates::deg_per_sec(450))
        .max_angular_acceleration(12.0))   // rad/s^2
    .with_lag(0.020);                      // s
// docs-snippet-end
}  // namespace swerve_turning

TEST_F(DocsSnippets, SwerveDriveConfigurations) {
  // docs-snippet: robot-code/swerve-drive.mdx kraken
  auto kraken = tempo::DcMotor::kraken_x60();  // Kraken X60 without FOC
  // docs-snippet-end
  EXPECT_LT(kraken.stall_torque_nm, tempo::DcMotor::kraken_x60_foc().stall_torque_nm);
  // docs-snippet: robot-code/swerve-drive.mdx module
  auto module = tempo::SwerveModules::SDS::MK5n(
          tempo::SwerveModules::SdsMk5Gear::R2, tempo::DcMotor::kraken_x60_foc(), 60.0)
      .tread(tempo::WheelTread::Colson)
      .ratio(5.62)            // a ratio not in SdsMk5Gear
      .wheel_radius(0.0495)   // measured on a worn 4 in wheel, m
      .top_speed(5.1);        // measured wheel speed at 12 V, m/s
  // docs-snippet-end
  // docs-snippet: robot-code/swerve-drive.mdx supply
  auto limited = tempo::SwerveModules::SDS::MK4i(
      tempo::SwerveModules::SdsMk4iGear::L3, tempo::DcMotor::kraken_x60_foc(), 120.0, 50.0);  // amps
  // docs-snippet-end
  EXPECT_EQ(limited.supply_current_limit_a(), std::optional<double>(50.0));
  tempo::Tempo::configure(swerve_page::kConfig);
  tempo_test::ConsoleCapture stdout_capture(stdout);
  // docs-snippet: robot-code/swerve-drive.mdx limits
  // after tempo::wpi::configure(...)
  auto limits = tempo::Tempo::config().constraints;
  std::cout << limits.max_velocity_mps << " m/s, " << limits.max_acceleration_mps2 << " m/s^2\n";
  // docs-snippet-end
  const std::string printed = stdout_capture.finish();
  EXPECT_NE(printed.find(" m/s, "), std::string::npos);
  EXPECT_GT(limits.max_velocity_mps, 3.0);
  tempo::Tempo::configure(with_guide_robot(swerve_turning::kConfig));
  EXPECT_NEAR(tempo::Tempo::config().max_angular_velocity_rad_s, 450.0 * std::numbers::pi / 180.0, 1e-9);
  tempo::Tempo::configure(with_guide_body(tempo::TempoConfig{}.with_module(module)));
  EXPECT_LE(tempo::Tempo::config().constraints.max_velocity_mps, 5.1);
}

// robot-code/terrain.mdx, on the bundled REBUILT 2026 field.
struct TerrainRobot : DocsRobot {
  TerrainRobot() : DocsRobot(DocsOptions{false, true}) {}
};

struct TerrainCross final : TerrainRobot {
  void Author() override {
    // docs-snippet: robot-code/terrain.mdx cross
    auto bump_cross = tempo::Composer::start_at(2.0, 5.55, 0.0)
        .origin_alliance(tempo::Alliance::Blue)
        .to(3.30, 5.55)
            .arrival(tempo::Arrival::through(0.8))     // at most 80% speed into the bump
        .to(5.60, 5.55)
            .cross(tempo::Terrain::named("bumpLeft"))  // this leg may drive over it
        .to(7.00, 4.50);                               // no cross(): routed around terrain
    // docs-snippet-end
    bump_cross.reset_odometry(true);
    run(std::move(bump_cross));
  }
};

struct TerrainTargets final : TerrainRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(2.0, 5.55, 0.0).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: robot-code/terrain.mdx targets
    // Cross 0.3 m in from the nearest edge, on a leg whose line misses the bump.
    auto deeper = tempo::Terrain::named("bumpLeft").crossing_depth(0.3);

    // Cross through the bump's center, facing +X the whole way over.
    auto centered = tempo::Terrain::named("bumpLeft").target(4.63, 5.56, 0.0);

    // Either one goes in a leg's cross(...).
    route.to(5.60, 5.55).cross(centered);
    // docs-snippet-end
    (void)deeper;
    run(std::move(route));
  }
};

namespace terrain_page {
// docs-snippet: robot-code/terrain.mdx speeds
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    // ... the rest of the config
    .with_terrain(tempo::TerrainConfigs{}
        .default_cap(1.5)            // m/s inside any crossed terrain
        .cap("bumpLeft", 2.0));      // m/s on this bump
// docs-snippet-end
}  // namespace terrain_page

struct TerrainSpeeds final : TerrainRobot {
  void Author() override {
    tempo::Tempo::configure(with_guide_robot(terrain_page::kConfig));
    auto route = tempo::Composer::start_at(2.0, 5.55, 0.0).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    route.to(5.60, 5.55).cross(tempo::Terrain::named("bumpLeft"));
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, TerrainCrossings) {
  expect_runs<TerrainCross>();
  tempo_sim::reset_process_state();
  const Outcome targets = run_auto<TerrainTargets>();
  EXPECT_TRUE(targets.finished);
  EXPECT_LT(tempo_sim::distance(targets.end, frc::Translation2d{5.60_m, 5.55_m}), 0.05);
  tempo_sim::reset_process_state();
  const Outcome speeds = run_auto<TerrainSpeeds>();
  EXPECT_TRUE(speeds.finished);
  EXPECT_TRUE(speeds.log.give_ups.empty());
  // on the bump (x 4.061 to 5.19) the robot keeps to the bump's 2 m/s.
  ASSERT_EQ(speeds.log.speeds.size(), speeds.log.poses.size());
  for (std::size_t i = 0; i < speeds.log.poses.size(); ++i) {
    const double x = speeds.log.poses[i].X().value();
    if (x > 4.2 && x < 5.0) {
      EXPECT_LE(std::hypot(speeds.log.speeds[i].vx.value(), speeds.log.speeds[i].vy.value()), 2.0 + 0.1)
          << "at x " << x;
    }
  }
}

// the targeted crossing ends its leg without a Cause::Crossing give-up.
TEST_F(DocsSnippets, TerrainTargetCrossingEndsWithoutGivingUp) {
  expect_runs<TerrainTargets>();
}

// reference/api/composer.mdx: a .cross() applies to the leg it follows.
struct ComposerBumpCross final : TerrainRobot {
  void Author() override {
    // docs-snippet: reference/api/composer.mdx bump
    auto bump_cross = tempo::Composer::start_at(2.0, 5.55, 0.0)
        .to(3.30, 5.55)                                // leg 1
        .to(5.60, 5.55)                                // leg 2
            .cross(tempo::Terrain::named("bumpLeft"))  // applies to leg 2
        .to(7.00, 4.50);                               // leg 3
    // docs-snippet-end
    bump_cross.reset_odometry(true);
    run(std::move(bump_cross));
  }
};

TEST_F(DocsSnippets, ComposerCrossAppliesToItsLeg) { expect_runs<ComposerBumpCross>(); }

// robot-code/logging-sink.mdx: silencing the console leaves the warnings consumer
// and the route itself unchanged.
TEST_F(DocsSnippets, SilencedConsoleStillRuns) {
  // docs-snippet: robot-code/logging-sink.mdx silence
  tempo::wpi::TempoLogging::silence(tempo::TempoWarning::Code::PlanWait, false);
  tempo::wpi::TempoLogging::silence(tempo::TempoWarning::Code::CrossingFailed, true);
  // docs-snippet-end
  tempo::wpi::TempoLogging::silence_console(true);
  expect_runs<TerrainCross>();
  tempo::wpi::TempoLogging::silence(tempo::TempoWarning::Code::PlanWait, true);
  tempo::wpi::TempoLogging::silence(tempo::TempoWarning::Code::CrossingFailed, false);
  tempo::wpi::TempoLogging::silence_console(false);
}

// robot-code/testing-autos.mdx: the page's gtest fixture and test, as written.
// docs-snippet: robot-code/testing-autos.mdx fixture
class AutoTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::Tempo::reset_for_testing();
        tempo::Tempo::configure(kConfig, [] { return false; });
    }
// docs-snippet-end
  // the config the page's SetUp reads, and the cleanup between tests.
  const tempo::TempoConfig kConfig = guide_robot();
  void TearDown() override { tempo_sim::reset_process_state(); }
// docs-snippet: robot-code/testing-autos.mdx fixture
};

TEST_F(AutoTest, DrivesOneLeg) {
    auto route = tempo::Composer::start_at(1.5, 6.5, 0.0)
        .origin_alliance(tempo::Alliance::Blue)
        .to(3.0, 6.0);

    auto run = tempo::SimRun::of(std::move(route));
    run.go();
}
// docs-snippet-end

TEST_F(AutoTest, AssertionsAndRealism) {
  {
    auto route = tempo::Composer::start_at(1.5, 6.5, 0.0)
        .origin_alliance(tempo::Alliance::Blue)
        .to(3.0, 6.0);
    // docs-snippet: robot-code/testing-autos.mdx assert
    auto run = tempo::SimAssert::that(std::move(route))
        .finishes_within(5.0)
        .stays_within(0.15)
        .ends_within(0.05)
        .check();

    const frc::Pose2d end = tempo::wpi::final_pose(run);
    EXPECT_LE(end.Translation().Distance(frc::Translation2d{3.0_m, 6.0_m}).value(), 0.05);
    // docs-snippet-end
  }
  {
    auto route = tempo::Composer::start_at(1.5, 6.5, 0.0)
        .origin_alliance(tempo::Alliance::Blue)
        .to(3.0, 6.0);
    // docs-snippet: robot-code/testing-autos.mdx realism
    auto run = tempo::SimRun::of(std::move(route));
    run.with_realism(tempo::Realism::typical()).go();

    auto custom = tempo::Realism::none()
        .motor_lag_tau(0.10)
        .accel_limit(6.0)
        .odometry_noise(0.002, 0.001)
        .loop_jitter(0.002)
        .with_seed(1234);
    // docs-snippet-end
    EXPECT_LT(tempo::wpi::final_pose(run).Translation().Distance(frc::Translation2d{3.0_m, 6.0_m}).value(),
              0.15);
    auto again = tempo::Composer::start_at(1.5, 6.5, 0.0)
        .origin_alliance(tempo::Alliance::Blue)
        .to(3.0, 6.0);
    auto custom_run = tempo::SimRun::of(std::move(again));
    custom_run.with_realism(custom).go();
    EXPECT_LT(tempo::wpi::final_pose(custom_run).Translation().Distance(frc::Translation2d{3.0_m, 6.0_m}).value(),
              0.15);
  }
}

// getting-started/wpilib-wiring.mdx.
class WiredDrive final : public frc2::SubsystemBase {
 public:
  WiredDrive();
  void Periodic() override { sim_.Periodic(); }
  frc::Pose2d GetPose() const { return sim_.GetPose(); }
  void ResetPose(const frc::Pose2d& pose) { sim_.ResetPose(pose); }
  void RunVelocity(const frc::ChassisSpeeds& speeds) { sim_.RunVelocity(speeds); }
  std::optional<frc::ChassisSpeeds> GetRobotRelativeSpeeds() const {
    ++speeds_read_;
    return sim_.GetRobotRelativeSpeeds();
  }
  int speeds_read() const { return speeds_read_; }

 private:
  tempo_sim::SimDrive sim_{false};
  mutable int speeds_read_ = 0;
};

WiredDrive::WiredDrive() {
  const tempo::TempoConfig kConfig = guide_robot();
  // docs-snippet: getting-started/wpilib-wiring.mdx drive
  // Once at startup, before any route is built.
  tempo::wpi::configure(
      [this] { return GetPose(); },
      [this](const frc::Pose2d& pose) { ResetPose(pose); },
      [this] { return GetRobotRelativeSpeeds(); },
      [this](const frc::ChassisSpeeds& speeds) { RunVelocity(speeds); },
      kConfig,
      {this});
  // docs-snippet-end
}

struct WiredRobot final : DocsRobot {
  WiredDrive wired;
  void Author() override {
    run(tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
            .reset_odometry(true).to(REEF_IR));
  }
};

struct UnscheduledWiring final : DocsRobot {
  UnscheduledWiring() : DocsRobot(DocsOptions{true, false}) {}
  void Author() override {
    left_coral.drive(keep(tempo::Composer::start_at(START_LEFT)
                              .origin_alliance(tempo::Alliance::Blue).reset_odometry(true)
                              .to(REEF_IR)));
  }
  void RobotPeriodic() override { tempo::Tempo::update(); }
  void AutonomousInit() override { left_coral.start(); }
  tempo::Setlist left_coral = tempo::Setlist::named("Unscheduled");
};

TEST_F(DocsSnippets, WpilibWiringDrivesTheRobot) {
  {
    RobotSim<WiredRobot> sim;
    sim.loops(5);
    DriverStation::autonomous();
    sim.loops(1);
    auto* routine = sim.robot().scheduled_auto();
    ASSERT_TRUE(sim.until([routine] { return !tempo_sim::scheduled(routine); }, 20.0));
    EXPECT_LT(tempo_sim::distance(sim.robot().wired.GetPose(), frc::Translation2d{5.13_m, 5.14_m}), 0.1);
    EXPECT_GT(sim.robot().wired.speeds_read(), 0) << "Tempo read the measured speeds";
  }
  tempo_sim::reset_process_state();
  {
    RobotSim<UnscheduledWiring> sim;
    sim.loops(5);
    DriverStation::autonomous();
    sim.loops(2);
    ASSERT_TRUE(sim.until([&] { return sim.robot().left_coral.is_finished(); }, 20.0));
    EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{5.13_m, 5.14_m}), 0.1);
  }
}

TEST_F(DocsSnippets, WpilibWiringThreadPriority) {
  // a thread of its own, so the test runner keeps its scheduling.
  std::thread([] {
    // docs-snippet: getting-started/wpilib-wiring.mdx priority
    // Robot.cpp: last line of the constructor or RobotInit().
    frc::SetCurrentThreadPriority(true, 99);
    // docs-snippet-end
  }).join();
  std::thread([] {
    // docs-snippet: robot-code/scheduling.mdx priority
    // Robot.cpp: last line of the constructor or RobotInit().
    frc::SetCurrentThreadPriority(true, 99);
    // docs-snippet-end
  }).join();
}

// robot-code/writing-routines.mdx.
struct WritingRoutinesWhole final : DocsRobot {
  std::vector<frc2::CommandPtr> owners_;
  void Author() override {
    // docs-snippet: robot-code/writing-routines.mdx whole
    const frc::Pose2d START_LEFT{7.58_m, 5.85_m, 180_deg};
    const frc::Pose2d REEF_IR{5.13_m, 5.14_m, -120_deg};
    const frc::Pose2d REEF_KR{3.85_m, 5.14_m, -60_deg};
    const frc::Pose2d STATION_LEFT{1.13_m, 7.00_m, 126_deg};

    // Composer borrows these pointers: keep every owner alive while the route can run.
    frc2::CommandPtr score_preload = superstructure.ScoreL4();
    frc2::CommandPtr collect_coral = intake.IntakeCommand();
    frc2::CommandPtr score_second = superstructure.ScoreL4();
    frc2::CommandPtr collect_again = intake.IntakeCommand();

    auto routine = tempo::Composer::start_at(START_LEFT);
    routine
        .origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true)
        .arrival(tempo::Arrival::Stop());

    routine.to(REEF_IR)
        .run_after(score_preload.get());

    routine.speed(tempo::Speed::Careful).to(STATION_LEFT)
        .arrive_within(0.02, 1.5 * std::numbers::pi / 180.0)
        .run_after(collect_coral.get());

    routine.speed(tempo::Speed::Full).to(REEF_KR)
        .run_after(score_second.get());

    routine.speed(tempo::Speed::Careful).to(STATION_LEFT)
        .run_after(collect_again.get());
    // docs-snippet-end
    owners_.push_back(std::move(score_preload));
    owners_.push_back(std::move(collect_coral));
    owners_.push_back(std::move(score_second));
    owners_.push_back(std::move(collect_again));
    run(std::move(routine));
  }
};

const frc::Pose2d START{2.0_m, 1.5_m, 0_deg};

struct WritingRoutinesBias final : DocsRobot {
  void Author() override {
    // docs-snippet: robot-code/writing-routines.mdx bias
    auto routine = tempo::Composer::start_at(START);
    // Pass (5.0, 3.0) traveling toward 30 deg, with a 0.8 m reach.
    routine.to(5.0, 3.0, tempo::Bias::Toward(30_deg, 0.8_m))
        .to(8.0, 3.0)
        // Arrive at (8.0, 6.0) facing 90 deg, coming in from below.
        .to(8.0, 6.0, std::numbers::pi / 2, tempo::Bias::Toward(std::numbers::pi / 2, 0.5));
    // docs-snippet-end
    routine.reset_odometry(true);
    run(std::move(routine));
  }
};

struct WritingRoutinesStartBias final : DocsRobot {
  void Author() override {
    // docs-snippet: robot-code/writing-routines.mdx start-bias
    // Pull away traveling 20 deg below the x axis.
    auto routine = tempo::Composer::start_at(START, tempo::Bias::Toward(-20_deg, 0.6_m))
        .to(5.0, 3.0);
    // docs-snippet-end
    routine.reset_odometry(true);
    run(std::move(routine));
  }
};

struct WritingRoutinesCurves final : DocsRobot {
  void Author() override {
    auto route =
    // docs-snippet: robot-code/writing-routines.mdx curves
    tempo::Composer::start_at(START_LEFT)
        .curve(tempo::CurveStyle::Straight)   // default for every leg from here
        .to(REEF_IR)
        .to(STATION_LEFT)
        .to(REEF_KR)
            .curve(tempo::CurveStyle::Smooth);  // this leg and later ones curve again
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct WritingRoutinesLoop final : DocsRobot {
  void Author() override {
    // docs-snippet: robot-code/writing-routines.mdx loop
    auto route = tempo::Composer::start_at(START_LEFT);
    for (const auto& waypoint : std::array{REEF_IR, STATION_LEFT, REEF_KR, STATION_LEFT}) {
        route.to(waypoint);
    }
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, WritingRoutinesWhole) { expect_runs<WritingRoutinesWhole>(); }
TEST_F(DocsSnippets, WritingRoutinesBias) { expect_runs<WritingRoutinesBias>(); }
TEST_F(DocsSnippets, WritingRoutinesStartBias) { expect_runs<WritingRoutinesStartBias>(); }
TEST_F(DocsSnippets, WritingRoutinesCurves) { expect_runs<WritingRoutinesCurves>(); }
TEST_F(DocsSnippets, WritingRoutinesLoop) { expect_runs<WritingRoutinesLoop>(); }

TEST_F(DocsSnippets, WritingRoutinesSimRun) {
  tempo::Tempo::configure(
      guide_robot().with_game_pack(tempo::GamePack::load(tempo_docs::teaching_pack_path())));
  const tempo_docs::Poses poses;
  auto routine = tempo::Composer::start_at(poses.START_LEFT).origin_alliance(tempo::Alliance::Blue)
      .to(poses.REEF_IR);
  // docs-snippet: robot-code/writing-routines.mdx simrun
  auto run = tempo::SimRun::of(std::move(routine));
  run.go();
  auto end = tempo::wpi::final_pose(run);
  // docs-snippet-end
  EXPECT_LT(end.Translation().Distance(poses.REEF_IR.Translation()).value(), 0.1);
}

// robot-code/differential-drive.mdx: a differential drivetrain configured and
// bound in its own constructor.
class DifferentialDrive final : public frc2::SubsystemBase {
 public:
  DifferentialDrive();
  void Periodic() override { sim_.Periodic(); }
  frc::Pose2d GetPose() const { return sim_.GetPose(); }
  void ResetPose(const frc::Pose2d& pose) { sim_.ResetPose(pose); }
  frc::ChassisSpeeds GetRobotRelativeSpeeds() const { return sim_.GetRobotRelativeSpeeds(); }
  void RunVelocity(const frc::ChassisSpeeds& speeds) { sim_.RunVelocity(speeds); }
  double largest_sideways_mps() const { return sim_.largest_sideways_mps; }

 private:
  tempo_sim::SimDrive sim_{true};
};

namespace differential_page {
// docs-snippet: robot-code/differential-drive.mdx config
inline const tempo::TankSideConfigs kSide = tempo::TankSideConfigs{}
    .motor(tempo::DcMotor::kraken_x60_foc())  // One motor
    .ratio(8.45)                              // Gear reduction
    .motor_count(2)                           // Motors per side
    .wheel_radius(0.0762)                     // Wheel radius in meters
    .stator_current_limit(60.0);              // Current limit per motor in amps

inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_tank(tempo::TankConfigs{}
        .left(kSide)
        .right(kSide)
        .top_speed(5.2)                       // m/s
        .track_width(0.6))                    // m
    .with_mass(54.0)                          // Kilograms, including battery and bumpers
    .with_frame(0.71, 0.71)
    .with_bumpers(tempo::BumperConfigs{}.thickness(0.09));
// docs-snippet-end
}  // namespace differential_page

DifferentialDrive::DifferentialDrive() {
  using differential_page::kConfig;
  // docs-snippet: robot-code/differential-drive.mdx config
  tempo::wpi::configure(
      [this] { return GetPose(); },
      [this](const frc::Pose2d& pose) { ResetPose(pose); },
      [this] { return GetRobotRelativeSpeeds(); },
      [this](const frc::ChassisSpeeds& speeds) { RunVelocity(speeds); },
      kConfig,
      {this});
  // docs-snippet-end
}

struct DifferentialRobot final : DocsRobot {
  DifferentialDrive tank;
  void Author() override {
    run(tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
            .reset_odometry(true).to(REEF_IR));
  }
};

struct TankWheels {
  units::meters_per_second_t left, right;
  void SetLeftVelocity(units::meters_per_second_t v) { left = v; }
  void SetRightVelocity(units::meters_per_second_t v) { right = v; }

  // docs-snippet: robot-code/differential-drive.mdx kinematics
  frc::DifferentialDriveKinematics kinematics{units::meter_t{0.6}};

  void RunVelocity(const frc::ChassisSpeeds& speeds) {
      auto wheels = kinematics.ToWheelSpeeds(speeds);
      SetLeftVelocity(wheels.left);
      SetRightVelocity(wheels.right);
  }
  // docs-snippet-end
};

TEST_F(DocsSnippets, DifferentialDriveRunsTheRoute) {
  RobotSim<DifferentialRobot> sim;
  sim.loops(5);
  EXPECT_TRUE(tempo::Tempo::config().is_differential());
  DriverStation::autonomous();
  sim.loops(1);
  auto* routine = sim.robot().scheduled_auto();
  ASSERT_TRUE(sim.until([routine] { return !tempo_sim::scheduled(routine); }, 30.0));
  EXPECT_EQ(sim.robot().tank.largest_sideways_mps(), 0.0);
  EXPECT_LT(tempo_sim::distance(sim.robot().tank.GetPose(), frc::Translation2d{5.13_m, 5.14_m}), 0.15);
  TankWheels wheels;
  wheels.RunVelocity(frc::ChassisSpeeds{1_mps, 0_mps, 1_rad_per_s});
  EXPECT_NEAR(wheels.left.value(), 0.7, 1e-9);
  EXPECT_NEAR(wheels.right.value(), 1.3, 1e-9);
}

// gui pages: the command and sensor markers, plus the generated auto and poses.
struct GuiCommands final : DocsRobot {
  tempo_docs::Intake& intakeSubsystem = intake;
  // docs-snippet: gui/export.mdx
  TEMPO_COMMAND Score() {
      return superstructure.ScoreL4();
  }

  TEMPO_SENSOR hasPiece = [this] { return intakeSubsystem.HasPiece(); };
  // docs-snippet-end
  frc2::CommandPtr score_ = frc2::cmd::None();
  void Author() override {
    score_ = Score();
    run(tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
            .reset_odometry(true).to(REEF_IR).run_after(score_.get()).end_when(hasPiece));
  }
};

struct GuiExport final : TerrainRobot {
  frc2::CommandPtr makeShoot() { return superstructure.ScoreL4(); }
  void Author() override {
    auto depotToHub = tempo::Composer
        ::start_at(tempo::wpilib::Pose2d{tempo::wpilib::units::meter_t{1.18}, tempo::wpilib::units::meter_t{6.004}, tempo::wpilib::units::radian_t{0}})
        .reset_odometry(true)
        .origin_alliance(tempo::Alliance::Blue)
        .to(2.584, 5.202)
        .to(3.19, 3.2, tempo::Bias::Toward(2.738_rad, 1.683_m))
            .aim_target(0.2, tempo::wpilib::Translation2d{tempo::wpilib::units::meter_t{4.63}, tempo::wpilib::units::meter_t{4.03}});

    auto hubAndShoot = tempo::Setlist::named("Hub and shoot");
    hubAndShoot.drive(depotToHub);
    auto shootCommand = makeShoot();
    hubAndShoot.then(std::move(shootCommand));
    keep(std::move(depotToHub));
    run(std::move(hubAndShoot));
  }
};

#pragma once

// Field poses in meters, blue-alliance origin.
namespace FieldPoses {
inline const frc::Translation2d kHubCenter{units::meter_t{4.63}, units::meter_t{4.03}};
inline const frc::Pose2d kHubShot{units::meter_t{3.19}, units::meter_t{3.2}, units::radian_t{0.785}};
}

TEST_F(DocsSnippets, GuiGeneratedCode) {
  expect_runs<GuiCommands>();
  tempo_sim::reset_process_state();
  const Outcome exported = run_auto<GuiExport>();
  EXPECT_TRUE(exported.finished);
  EXPECT_TRUE(exported.log.give_ups.empty());
  EXPECT_LT(tempo_sim::distance(exported.end, FieldPoses::kHubShot.Translation()), 0.1);
}

// reference/api/bias.mdx.
struct BiasReference final : DocsRobot {
  void Author() override {
    // docs-snippet: reference/api/bias.mdx
    auto route = tempo::Composer::start_at(7.58, 5.85, tempo::angles::deg(180),
            tempo::Bias::Toward(180_deg, 1.0_m))
        .to(6.20, 4.00, tempo::Bias::Toward(-90_deg, 0.8_m))
        .to(5.13, 5.14, tempo::angles::deg(-120));
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, BiasReferenceRoute) { expect_runs<BiasReference>(); }

// reference/api/composer.mdx.
struct ComposerNamed final : DocsRobot {
  void Author() override {
    // docs-snippet: reference/api/composer.mdx named
    auto approach = tempo::Composer::named("Approach").start_at(7.58, 5.85, tempo::angles::deg(180))
        .origin_alliance(tempo::Alliance::Blue)
        .to(5.13, 5.14, tempo::angles::deg(-120));
    approach.schedule();
    // docs-snippet-end
    approach.cancel();
    drive.ResetPose(frc::Pose2d{7.58_m, 5.85_m, 180_deg});
    run(std::move(approach));
  }
};

struct ComposerZones final : DocsRobot {
  void Author() override {
    tempo::Tempo::use_game_pack_for_testing(teaching_pack_with_regions_of("reference/api/composer.mdx"));
    // inside the page's protectedZone, which the route turns on with `allow`:
    // the route drives out of it.
    const frc::Pose2d start = kOpenFloor;
    const frc::Translation2d target{2.0_m, 1.5_m};
    auto route =
    // docs-snippet: reference/api/composer.mdx zones
    tempo::Composer::start_at(start)
        .ignore(tempo::Zone::named("stagingArea"))      // pack zone, off for this route
        .allow(tempo::Zone::named("protectedZone"))     // pack zone, obeyed on this route
        .avoid(tempo::Region::circle(2.0, 4.03, 0.6))   // custom region
        .to(target);
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct ComposerBias final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: reference/api/composer.mdx bias
    route.to(6.20, 4.00, tempo::Bias::Toward(tempo::angles::deg(-90), 0.8))
        .to(5.13, 5.14, tempo::angles::deg(-120));
    // docs-snippet-end
    run(std::move(route));
  }
};

struct ComposerLocks final : DocsRobot {
  void Author() override {
    const frc::Pose2d start = kOpenFloor;
    const frc::Translation2d trench_entry{7.5_m, 1.5_m};
    const frc::Translation2d trench_exit{9.5_m, 1.5_m};
    const frc::Translation2d destination{10.5_m, 3.0_m};
    auto route =
    // docs-snippet: reference/api/composer.mdx locks
    tempo::Composer::start_at(start)
        .to(trench_entry)
            .rotation_lock(0.5)
        .to(trench_exit)
        .to(destination)
            .rotation_key(0.3);
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct ComposerCross final : TerrainRobot {
  void Author() override {
    const frc::Pose2d start{2.0_m, 5.55_m, 0_deg};
    const frc::Translation2d target{5.9_m, 5.55_m};
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(R"toml([meta]
name = "Ramp test field"
year = 2026
version = 1

[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"
symmetry = "rotational"

[[terrain]]
id = "practiceRamp"
shape = "rectangle"
minM = [4.061, 4.633]
maxM = [5.19, 6.485]
)toml"));
    tempo::Tempo::configure(guide_robot());
    // docs-snippet: reference/api/composer.mdx cross
    auto crossing = tempo::Composer::start_at(start)
        .to(target)
        .cross(tempo::Terrain::named("practiceRamp"));
    // docs-snippet-end
    crossing.reset_odometry(true);
    run(std::move(crossing));
  }
};

TEST_F(DocsSnippets, ComposerReferenceRoutes) {
  expect_runs<ComposerNamed>();
  tempo_sim::reset_process_state();
  expect_runs_with_declared_zones<ComposerZones>();
  tempo_sim::reset_process_state();
  expect_runs<ComposerBias>();
  tempo_sim::reset_process_state();
  expect_runs<ComposerLocks>();
  tempo_sim::reset_process_state();
  expect_runs<ComposerCross>();
}

// reference/api/condition.mdx and rotation-targeting.mdx.
struct ConditionReference final : DocsRobot {
  void Author() override {
    const frc::Pose2d start = START_LEFT;
    // docs-snippet: reference/api/condition.mdx
    // the hook commands are stored members; each run borrows its pointer.
    const frc::Translation2d reefCenter{4.489_m, 4.026_m};

    auto route = tempo::Composer::start_at(start)
        .to(5.13, 5.14)
            .run(tempo::Condition::progress(0.25), stow_.get())
            .run(tempo::Condition::remaining(1.0), prepare_l4_.get())
            .run_while(tempo::Condition::near(reefCenter, 2.0)
                           && tempo::Condition::when([this] { return intake.HasPiece(); }),
                green_.get())
            // seconds since the auto started
            .run(tempo::Condition::match_time(13.0), release_.get());
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct RotationTargeting final : DocsRobot {
  void Author() override {
    // docs-snippet: reference/api/rotation-targeting.mdx route
    const frc::Translation2d reefCenter{4.489_m, 4.026_m};

    auto route = tempo::Composer::start_at(7.58, 5.85, tempo::angles::deg(180))
        .to(5.13, 5.14, tempo::angles::deg(-120))            // waypoint heading
            .rotation_target(0.5, tempo::angles::deg(-135))
        .to(2.70, 4.03)
            .aim_target(0.3, 0.8, reefCenter)
        .to(3.30, 2.60)
            .aim_target(tempo::Condition::passed("reef"), reefCenter);  // from passing the reef to the leg's end
    // docs-snippet-end
    // docs-snippet: reference/api/rotation-targeting.mdx rate
    route.rotation_target(0.5, tempo::angles::deg(90), tempo::rates::deg_per_sec(180));
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, ConditionAndRotationReferenceRoutes) {
  const Outcome conditions = run_auto<ConditionReference>();
  EXPECT_TRUE(conditions.finished);
  EXPECT_TRUE(conditions.log.give_ups.empty());
  EXPECT_TRUE(conditions.log.started("Stow"));
  tempo_sim::reset_process_state();
  const Outcome rotation = run_auto<RotationTargeting>();
  EXPECT_TRUE(rotation.finished);
  EXPECT_TRUE(rotation.log.give_ups.empty()) << "a leg of the page's route gave up";
  EXPECT_EQ(rotation.log.arrivals.size(), 3u) << "every leg of the page's route arrived";
  // the third leg runs from (2.70, 4.03) to (3.30, 2.60); the reef's center
  // projects onto it about 0.70 m along its 1.55 m.
  const auto pose = aim_start(rotation.log, 2);
  ASSERT_TRUE(pose.has_value()) << "the passed(reef) aim started";
  const double along = tempo_sim::distance(*pose, frc::Translation2d{2.70_m, 4.03_m});
  EXPECT_GT(along, 0.4) << "the aim started partway along the leg";
}

// the condition reference's PrepareL4 hook starts once 1 m of the leg to
// REEF_IR is left.
TEST_F(DocsSnippets, ConditionReferenceStartsPrepareL4) {
  const Outcome conditions = run_auto<ConditionReference>();
  EXPECT_TRUE(conditions.finished);
  EXPECT_TRUE(conditions.log.started("PrepareL4")) << "remaining(1.0) fired";
}

// the page's first leg, to (5.13, 5.14) facing -120 degrees with a -135
// degree rotation target at its halfway point, ends with the guides' 0.89 m
// robot pressed against the reef. It plans and drives, with no give-up.
TEST_F(DocsSnippets, RotationTargetingFirstLegDrives) { expect_runs<RotationTargeting>(); }

// reference/api/configuration.mdx and the pages of each config it lists.
namespace configuration_page {
// docs-snippet: reference/api/configuration.mdx everything
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_module(tempo::SwerveModules::SDS::MK4i(
        tempo::SwerveModules::SdsMk4iGear::L2, tempo::DcMotor::kraken_x60_foc(), 60.0))
    .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
    .with_mass(55.0)
    .with_frame(0.71, 0.71)
    .with_bumpers(tempo::BumperConfigs{}.thickness(0.09))
    .with_limits(tempo::LimitsConfigs{}.max_velocity(4.0))
    .with_replanning(tempo::ReplanningConfigs{}.drift(tempo::Sensitivity::High))
    .with_pid(8.0, 6.0)
    .with_terrain(tempo::TerrainConfigs{}.cap("bumpLeft", 2.0))
    .with_planning(tempo::PlanningConfigs{}.preplan_ahead(2))
    .with_tolerance(0.05, 0.05);
// docs-snippet-end
}  // namespace configuration_page

namespace configuration_units {
// docs-snippet: reference/api/configuration.mdx units
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_module(tempo::SwerveModules::SDS::MK4i(
        tempo::SwerveModules::SdsMk4iGear::L2, tempo::DcMotor::kraken_x60_foc(), 60_A))
    .with_mass(125_lb)
    .with_frame(28_in, 28_in)
    .with_tolerance(0.05, 3_deg);
// docs-snippet-end
}  // namespace configuration_units

namespace drivetrain_mecanum {
// docs-snippet: reference/api/drivetrain.mdx mecanum
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_mecanum(tempo::MecanumConfigs{}
        .strafe_efficiency(0.8)
        .margin(0.1)
        .wheel_offsets({{0.28, 0.27}, {0.28, -0.27},      // FL, FR
                        {-0.28, 0.27}, {-0.28, -0.27}}))  // BL, BR
    .with_limits(tempo::LimitsConfigs{}.max_velocity(4.0).max_acceleration(3.0))
    .with_frame(0.66, 0.71)
    .with_bumpers(tempo::BumperConfigs{}.thickness(0.09));
// docs-snippet-end
}  // namespace drivetrain_mecanum

namespace drivetrain_tank {
// docs-snippet: reference/api/drivetrain.mdx tank
inline const tempo::TankSideConfigs kSide = tempo::TankSideConfigs{}
    .motor(tempo::DcMotor::kraken_x60_foc())
    .motor_count(2)
    .ratio(8.45)
    .wheel_radius(0.0762)
    .stator_current_limit(60.0);

inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_tank(tempo::TankConfigs{}.left(kSide).right(kSide).top_speed(5.2).track_width(0.6))
    .with_mass(50.0)  // kg
    .with_frame(0.71, 0.71);
// docs-snippet-end
}  // namespace drivetrain_tank

namespace footprint_frame {
// docs-snippet: reference/api/footprint.mdx footprint
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    // ... the rest of the config
    .with_frame(0.60, 0.70)                    // width (Y), length (X), meters
    .with_bumpers(tempo::BumperConfigs{}
        .thickness(0.075)
        .front_thickness(0.08)
        .chamfer_corners(0.10)
        .round_corner(tempo::Corner::BackLeft, 0.05));
// docs-snippet-end
}  // namespace footprint_frame

namespace footprint_outline {
// docs-snippet: reference/api/footprint.mdx outline
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    // ... the rest of the config
    .with_footprint(tempo::RobotFootprint::hexagon(0.40));
// docs-snippet-end
}  // namespace footprint_outline

TEST_F(DocsSnippets, ConfigurationReferenceParts) {
  {
    tempo::Tempo::configure(configuration_page::kConfig);
    const auto& applied = tempo::Tempo::config();
    EXPECT_DOUBLE_EQ(applied.constraints.max_velocity_mps, 4.0);
    EXPECT_DOUBLE_EQ(applied.gains.translation.kp, 8.0);
    EXPECT_EQ(applied.terrain.cap_for("bumpLeft"), std::optional<double>(2.0));
    EXPECT_EQ(applied.preplan_ahead, 2);
  }
  {
    tempo::TempoConfig units = configuration_units::kConfig;
    units.with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}});
    tempo::Tempo::configure(units);
    EXPECT_NEAR(tempo::Tempo::config().robot_mass_kg, 56.699, 1e-3);
  }
  {
    // docs-snippet: reference/api/drivetrain.mdx module
    auto preset = tempo::SwerveModules::SDS::MK5n(
            tempo::SwerveModules::SdsMk5Gear::R2, tempo::DcMotor::kraken_x60_foc(), 80_A, 60_A)
        .wheel_radius(1.95_in)
        .top_speed(4.62);

    auto custom = tempo::ModuleConfigs{}
        .wheel_radius(0.0495)
        .motor(tempo::DcMotor::kraken_x60_foc())
        .ratio(6.03)
        .stator_current_limit(80.0);
    // docs-snippet-end
    EXPECT_EQ(preset.supply_current_limit_a(), std::optional<double>(60.0));
    tempo::Tempo::configure(with_guide_body(tempo::TempoConfig{}.with_module(custom)));
    EXPECT_TRUE(tempo::Tempo::is_ready());
  }
  {
    tempo::Tempo::configure(drivetrain_mecanum::kConfig);
    EXPECT_EQ(tempo::Tempo::config().drivetrain_type, tempo::DrivetrainType::Mecanum);
  }
  {
    tempo::Tempo::configure(drivetrain_tank::kConfig);
    EXPECT_TRUE(tempo::Tempo::config().is_differential());
  }
  for (const auto& outline : {footprint_frame::kConfig, footprint_outline::kConfig}) {
    tempo::TempoConfig config = outline;
    config.with_module(tempo::SwerveModules::SDS::MK4i(
               tempo::SwerveModules::SdsMk4iGear::L2, tempo::DcMotor::kraken_x60_foc(), 60.0))
        .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
        .with_mass(55.0);
    tempo::Tempo::configure(config);
    EXPECT_GT(tempo::Tempo::config().robot_radius_m, 0.2);
  }
}

// reference/api/follow-mode.mdx, path-follower.mdx and segment.mdx.
class MyController {
 public:
  frc::ChassisSpeeds compute(const tempo::ControlContext& ctx) {
    ++computed;
    return tempo::wpi::suggested(ctx);
  }
  void reset(const tempo::ControlContext&) { ++resets; }
  void end(bool) { ++ends; }
  int computed = 0;
  int resets = 0;
  int ends = 0;
};

// counts the calls the follow-mode route makes to its custom follower.
int follow_mode_follower_calls = 0;

struct FollowMode final : DocsRobot {
  void Author() override {
    const frc::Pose2d start = START_LEFT;
    const frc::Pose2d pickup = STATION_LEFT;
    const frc::Pose2d score = REEF_KR;
    const tempo::PathFollower follower{[](const tempo::ControlContext& ctx) {
        ++follow_mode_follower_calls;
        return tempo::wpi::suggested(ctx);
    }};
    // docs-snippet: reference/api/follow-mode.mdx
    auto route = tempo::Composer::start_at(start)
        .to(pickup)
            .control(tempo::Control::custom(follower))
        .to(score)
            .control(tempo::Control::standard());
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct PathFollowerReference final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: reference/api/path-follower.mdx custom
    auto follower = tempo::Control::custom([](const tempo::ControlContext& ctx) {
        constexpr double kx = 4.0, ky = 4.0;
        const frc::Pose2d robot = tempo::wpi::robot_pose(ctx);
        const frc::Pose2d setpoint = tempo::wpi::setpoint_pose(ctx);
        double vx = ctx.setpoint_vx_mps + kx * (setpoint.X() - robot.X()).value();
        double vy = ctx.setpoint_vy_mps + ky * (setpoint.Y() - robot.Y()).value();
        double c = std::cos(-robot.Rotation().Radians().value());
        double s = std::sin(-robot.Rotation().Radians().value());
        return frc::ChassisSpeeds{units::meters_per_second_t{vx * c - vy * s},
                                  units::meters_per_second_t{vx * s + vy * c},
                                  tempo::wpi::suggested(ctx).omega};
    });
    route.control(follower);
    // docs-snippet-end
    route.to(REEF_IR);
    run(std::move(route));
  }
};

struct PathFollowerFactory final : DocsRobot {
  void Author() override {
    auto route = tempo::Composer::start_at(START_LEFT).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    // docs-snippet: reference/api/path-follower.mdx factory
    route.control(tempo::Control::custom([] {
        auto controller = std::make_shared<MyController>();
        return tempo::PathFollower{
            [controller](const auto& ctx) { return controller->compute(ctx); },
            [controller](const auto& ctx) { controller->reset(ctx); },
            [controller](bool interrupted) { controller->end(interrupted); }
        };
    }));
    // docs-snippet-end
    route.to(REEF_IR);
    run(std::move(route));
  }
};

struct SegmentLimits final : DocsRobot {
  void Author() override {
    const frc::Pose2d start = START_LEFT;
    const frc::Translation2d a{6.5_m, 6.6_m};
    const frc::Translation2d b{2.5_m, 6.6_m};
    const frc::Pose2d c = STATION_LEFT;
    // docs-snippet: reference/api/segment.mdx speed
    auto route = tempo::Composer::start_at(start)
        .limits(3.5, 4.0, 6.0)
        .to(a)
        .to(b)
        .speed(tempo::Speed::Careful)
        .to(c);
    // docs-snippet-end
    // docs-snippet: reference/api/segment.mdx constraints
    tempo::TrajectoryConstraints limits{3.5, 4.0, 6.0, 0.0, 0.0};
    tempo::TrajectoryConstraints turn_limited{3.5, 4.0, 6.0, 0.0, 0.0, 12.0, 4.0, 8.0};
    route.limits(turn_limited);
    // docs-snippet-end
    (void)limits;
    route.to(REEF_KR);
    route.reset_odometry(true);
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, FollowerAndSegmentReferenceRoutes) {
  follow_mode_follower_calls = 0;
  expect_runs<FollowMode>();
  EXPECT_GT(follow_mode_follower_calls, 0) << "the leg to pickup runs the custom follower";
  tempo_sim::reset_process_state();
  expect_runs<PathFollowerReference>();
  tempo_sim::reset_process_state();
  expect_runs<PathFollowerFactory>();
  tempo_sim::reset_process_state();
  expect_runs<SegmentLimits>();
}

// reference/api/game-pack.mdx, mirroring.mdx and formats/game-pack-toml.mdx.
TEST_F(DocsSnippets, GamePackQueriesAndMirroring) {
  // the queries page samples the bundled REBUILT 2026 pack.
  tempo::Tempo::configure(guide_robot().with_game_pack(tempo::GamePacks::kRebuilt2026));
  auto pack = tempo::GamePack::bundled(tempo::GamePacks::kRebuilt2026);
  // docs-snippet: reference/api/game-pack.mdx queries
  double length = pack.field_length_m();
  bool has_hub = tempo::Tempo::pack().has_element("hub");
  bool blocked = pack.point_in_obstacle(frc::Translation2d{4.63_m, 4.03_m}, tempo::Alliance::Blue);
  bool in_zone = pack.point_in_zone(frc::Translation2d{8.27_m, 6.0_m}, "neutralZone");
  // docs-snippet-end
  EXPECT_DOUBLE_EQ(length, 16.541);
  EXPECT_TRUE(has_hub);
  EXPECT_TRUE(blocked) << "the point is inside the hub";
  EXPECT_TRUE(in_zone);
  EXPECT_FALSE(pack.point_in_zone(frc::Translation2d{8.27_m, 6.0_m}, "stationApproach"))
      << "a region id of another pack is unknown here";
  // the mirroring page works its example on the REEFSCAPE 2025 pack.
  tempo::Tempo::configure(
      guide_robot().with_game_pack(tempo::GamePack::load(tempo_docs::teaching_pack_path())));
  // docs-snippet: reference/api/mirroring.mdx
  // (13.059, 4.026) on the REEFSCAPE 2025 pack
  frc::Translation2d red_reef = tempo::Field::mirror(frc::Translation2d{4.489_m, 4.026_m});
  frc::Pose2d red_pose = tempo::Field::mirror(frc::Pose2d{3.21_m, 4.03_m, 0_deg});
  frc::Translation2d center = tempo::wpi::field_center();
  // docs-snippet-end
  EXPECT_NEAR(red_reef.X().value(), 17.548 - 4.489, 1e-9);
  EXPECT_NEAR(red_pose.Rotation().Degrees().value(), 180.0, 1e-9);
  EXPECT_NEAR(center.X().value(), 8.774, 1e-9);
}

/// the sample pack printed on reference/formats/game-pack-toml.mdx.
std::string format_page_sample_pack() {
  const auto lines = split_lines(read_text(kDocsRoot / "reference/formats/game-pack-toml.mdx"));
  std::string toml;
  bool inside = false;
  for (const auto& line : lines) {
    if (!inside && trim(line) == "```toml") {
      inside = true;
      continue;
    }
    if (inside && trim(line).rfind("```", 0) == 0) break;
    if (inside) toml += line + "\n";
  }
  return toml;
}

struct FormatPageCrossing final : DocsRobot {
  void Author() override {
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(format_page_sample_pack()));
    tempo::Tempo::configure(guide_robot());
    auto crossing = tempo::Composer::start_at(9.0, 2.0, 0.0)
        .to(12.0, 2.0).cross(tempo::Terrain::named("practiceRamp").crossing_depth(3 * 0.0254))
        .to(9.0, 6.0);
    crossing.reset_odometry(true);
    run(std::move(crossing));
  }
};

// the first leg crosses practiceRamp (x 10.0 to 11.2, y 3.0 to 5.0); the second
// has no cross() and its straight line passes over the ramp, so it goes around.
TEST_F(DocsSnippets, FormatPageSamplePackAndCrossing) {
  const Outcome outcome = run_auto<FormatPageCrossing>();
  EXPECT_TRUE(outcome.finished);
  EXPECT_TRUE(outcome.log.give_ups.empty());
  EXPECT_LT(tempo_sim::distance(outcome.end, frc::Translation2d{9.0_m, 6.0_m}), 0.05);
  const auto on_ramp = [](const frc::Pose2d& pose) {
    const double x = pose.X().value();
    const double y = pose.Y().value();
    return x > 10.0 && x < 11.2 && y > 3.0 && y < 5.0;
  };
  bool crossed = false;
  bool second_leg = false;
  for (const auto& pose : outcome.log.poses) {
    if (!second_leg) {
      crossed = crossed || on_ramp(pose);
      second_leg = tempo_sim::distance(pose, frc::Translation2d{12.0_m, 2.0_m}) < 0.05;
    } else {
      EXPECT_FALSE(on_ramp(pose)) << "at " << pose.X().value() << ", " << pose.Y().value();
    }
  }
  EXPECT_TRUE(crossed) << "the first leg never drove onto the ramp";
  EXPECT_TRUE(second_leg) << "the robot never reached the first waypoint";
}

// reference/api/limits.mdx.
namespace gains_page {
// docs-snippet: reference/api/gains.mdx gains
inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    // ... the rest of the config
    .with_pid(tempo::PidConstants{8.0, 0.0, 0.0},    // translation kP, kI, kD
              tempo::PidConstants{6.0, 0.0, 0.0});   // rotation kP, kI, kD
// docs-snippet-end
}  // namespace gains_page

TEST_F(DocsSnippets, LimitsReferenceParts) {
  // docs-snippet: reference/api/limits.mdx trajectories
  auto limits = tempo::LimitsConfigs{}
      .max_velocity(4.5)
      .max_acceleration(3.0)
      .max_centripetal(5.0);
  // docs-snippet-end
  // docs-snippet: reference/api/replanning.mdx replanning
  auto replanning = tempo::ReplanningConfigs{}
      .drift(tempo::Sensitivity::High)      // or Sensitivity::Low, or 0.4 (meters)
      .rate(8.0)                            // Hz
      .blend(0.3)                           // s
      .opening_first(true);

  tempo::ReplanningConfigs::off();          // never replan
  // docs-snippet-end
  // docs-snippet: reference/api/terrain.mdx terrain
  auto terrain = tempo::TerrainConfigs{}
      .default_cap(1.5)             // m/s inside any crossed terrain
      .cap("bumpLeft", 0.8);        // per-id override
  // docs-snippet-end
  // docs-snippet: reference/api/planning.mdx planning
  auto planning = tempo::PlanningConfigs{}
      .warm_while_disabled(true)
      .preplan_ahead(2);
  // docs-snippet-end
  tempo::Tempo::configure(with_guide_robot(gains_page::kConfig)
                              .with_limits(limits)
                              .with_replanning(replanning)
                              .with_terrain(terrain)
                              .with_planning(planning));
  const auto& config = tempo::Tempo::config();
  EXPECT_DOUBLE_EQ(config.constraints.max_velocity_mps, 4.5);
  EXPECT_DOUBLE_EQ(config.constraints.max_acceleration_mps2, 3.0);
}

// reference/api/replanner.mdx: a teleop replanner ticked from the robot loop.
struct ReplannerRobot final : DocsRobot {
  ReplannerRobot() : DocsRobot(DocsOptions{false, true}) {}
  void Author() override {}
  void TeleopInit() override {
    drive.ResetPose(frc::Pose2d{1.5_m, 6.5_m, 0_deg});
    // docs-snippet: reference/api/replanner.mdx build
    auto replanner = tempo::Replanner::build(
        tempo::Tempo::pack(), tempo::Tempo::config(),
        tempo::Alliance::Blue,
        std::nullopt,                                // end heading (rad): hold the start heading
        drive.GetPose(),
        frc::Translation2d{3.0_m, 6.0_m},            // target on the bundled 2026 field
        frc::Timer::GetTimestamp().value());
    // docs-snippet-end
    replanner_.emplace(std::move(replanner));
  }
  void TeleopPeriodic() override {
    auto& replanner = *replanner_;
    // docs-snippet: reference/api/replanner.mdx tick
    frc::ChassisSpeeds speeds = tempo::wpi::tick(
        replanner, drive.GetPose(), frc::Timer::GetTimestamp().value());
    drive.RunVelocity(speeds);
    // docs-snippet-end
  }
  std::optional<tempo::Replanner> replanner_;
};

TEST_F(DocsSnippets, ReplannerDrivesTheRobotInTeleop) {
  RobotSim<ReplannerRobot> sim;
  sim.loops(3);
  DriverStation::teleop();
  sim.seconds(4.0);
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{3.0_m, 6.0_m}), 0.1);
}

// reference/api/setlist.mdx.
struct SetlistReference final : SetlistsRoutes {
  void Author() override {
    tempo::Composer& approach = route(START_LEFT, REEF_IR, true);
    // docs-snippet: reference/api/setlist.mdx command
    auto match = tempo::Setlist::named("Left coral approach")
        .drive(approach)
        .wait(units::second_t{0.25})
        .then(superstructure.ScoreL4());
    auto match_auto = tempo::wpi::Setlist::command(match);
    // docs-snippet-end
    command_ = std::move(match_auto);
    setlists_.push_back(std::make_unique<tempo::Setlist>(std::move(match)));
  }
  void AutonomousInit() override { frc2::CommandScheduler::GetInstance().Schedule(command_); }
  frc2::CommandPtr command_ = frc2::cmd::None();
};

struct SetlistReferenceCycle final : SetlistsRoutes {
  void Author() override {
    tempo::Composer& ir_to_station = route(REEF_IR, STATION_LEFT, true);
    tempo::Composer& station_to_kr = route(STATION_LEFT, REEF_KR);
    // docs-snippet: reference/api/setlist.mdx cycle
    auto station_cycle = tempo::Setlist::named("Left station cycle")
        .deadline(tempo::Step::drive(ir_to_station).at(1)
                      .run(tempo::Condition::progress(0.75), intakeCommand_.get()),
                  superstructure.Stow())
        .parallel(tempo::Setlist().drive(station_to_kr), superstructure.PrepareL4())
        .then(superstructure.ScoreL4());
    // docs-snippet-end
    run(std::move(station_cycle));
  }
};

struct SetlistReferenceGround final : SetlistsRoutes {
  void Author() override {
    tempo::Composer& ir_to_kr = keep(tempo::Composer::start_at(REEF_IR)
                                         .origin_alliance(tempo::Alliance::Blue)
                                         .reset_odometry(true)
                                         .to(6.4, 6.6).to(2.4, 6.0).to(REEF_KR));
    // docs-snippet: reference/api/setlist.mdx ground
    // the commands are stored members; a run's commands borrow their pointers.
    auto ground_cycle = tempo::Setlist::named("Ground cycle")
        .drive(ir_to_kr)
            .run(0, 1, stow_.get())
            .at(2)
                .run_before(deploy_.get())
                .run(tempo::Condition::progress(0.75), intakeCommand_.get())
                .end_when([this] { return intake.HasPiece(); })
            .at(3)
                .run_after(score_l4_.get());
    // docs-snippet-end
    run(std::move(ground_cycle));
  }
};

TEST_F(DocsSnippets, SetlistReferenceAutosRun) {
  {
    RobotSim<SetlistReference> sim;
    sim.loops(5);
    DriverStation::autonomous();
    sim.loops(2);
    ASSERT_TRUE(sim.robot().command_.IsScheduled());
    ASSERT_TRUE(sim.until([&] { return !sim.robot().command_.IsScheduled(); }, 20.0));
    EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), frc::Translation2d{5.13_m, 5.14_m}), 0.1);
  }
  tempo_sim::reset_process_state();
  expect_runs<SetlistReferenceCycle>();
  tempo_sim::reset_process_state();
  const Outcome ground = run_auto<SetlistReferenceGround>();
  EXPECT_TRUE(ground.finished);
  EXPECT_TRUE(ground.log.started("ScoreL4"));
}

// reference/api/simulation.mdx.
TEST_F(DocsSnippets, SimulationReference) {
  tempo::Tempo::configure(
      guide_robot().with_game_pack(tempo::GamePack::load(tempo_docs::teaching_pack_path())));
  {
    // docs-snippet: reference/api/simulation.mdx run
    auto route = tempo::Composer::start_at(7.58, 5.85, tempo::angles::deg(180))
        .to(5.13, 5.14, tempo::angles::deg(-120));
    auto run = tempo::SimRun::of(std::move(route));   // C++ moves the route in
    run.go();
    frc::Pose2d finalPose = tempo::wpi::final_pose(run);
    // docs-snippet-end
    EXPECT_LT(finalPose.Translation().Distance(frc::Translation2d{5.13_m, 5.14_m}).value(), 0.1);
  }
  {
    // docs-snippet: reference/api/simulation.mdx assert
    // The first example moved its route into the SimRun, so this one builds another.
    auto route = tempo::Composer::start_at(7.58, 5.85, tempo::angles::deg(180))
        .to(5.13, 5.14, tempo::angles::deg(-120));
    tempo::SimAssert::that(std::move(route))
        .finishes_within(5.0)        // s
        .stays_within(0.15)          // m
        .ends_within(0.05)           // m
        .check();
    // docs-snippet-end
  }
  {
    // docs-snippet: reference/api/simulation.mdx realism
    // A freshly built route, as above.
    auto route = tempo::Composer::start_at(7.58, 5.85, tempo::angles::deg(180))
        .to(5.13, 5.14, tempo::angles::deg(-120));
    auto run = tempo::SimRun::of(std::move(route));
    run.with_realism(tempo::Realism::typical().with_seed(7)).go();
    // docs-snippet-end
    EXPECT_LT(tempo::wpi::final_pose(run).Translation().Distance(frc::Translation2d{5.13_m, 5.14_m}).value(),
              0.15);
  }
}

// reference/api/tempo.mdx.
struct TempoReferenceDrive final : frc2::SubsystemBase {
  TempoReferenceDrive() {
    const tempo::TempoConfig kConfig = guide_robot();
    // docs-snippet: reference/api/tempo.mdx config
    tempo::wpi::configure(
        [this] { return GetPose(); },
        [this](const frc::Pose2d& pose) { ResetPose(pose); },
        [this] { return GetRobotRelativeSpeeds(); },
        [this](const frc::ChassisSpeeds& speeds) { RunVelocity(speeds); },
        kConfig,
        {this});
    bool ready = tempo::Tempo::is_ready();
    tempo::GamePack& field = tempo::Tempo::pack();
    // docs-snippet-end
    ready_after_configure = ready;
    field_length_m = field.field_length_m();
  }
  void Periodic() override { sim.Periodic(); }
  frc::Pose2d GetPose() const { return sim.GetPose(); }
  void ResetPose(const frc::Pose2d& pose) { sim.ResetPose(pose); }
  frc::ChassisSpeeds GetRobotRelativeSpeeds() const { return sim.GetRobotRelativeSpeeds(); }
  void RunVelocity(const frc::ChassisSpeeds& speeds) { sim.RunVelocity(speeds); }
  tempo_sim::SimDrive sim{false};
  bool ready_after_configure = false;
  double field_length_m = 0.0;
};

struct TempoReferenceRobot final : DocsRobot {
  TempoReferenceDrive reference_drive;
  void Author() override {
    // docs-snippet: reference/api/tempo.mdx to
    driver.A().WhileTrue(tempo::wpi::command(tempo::Tempo::to(REEF_G)));
    // docs-snippet-end
  }
};

TEST_F(DocsSnippets, TempoReferenceDriveAndButton) {
  RobotSim<TempoReferenceRobot> sim;
  EXPECT_TRUE(sim.robot().reference_drive.ready_after_configure);
  EXPECT_GT(sim.robot().reference_drive.field_length_m, 16.0);
  frc::sim::DriverStationSim::SetJoystickButtonCount(0, 10);
  sim.robot().reference_drive.ResetPose(frc::Pose2d{7.0_m, 1.5_m, 0_deg});
  DriverStation::teleop();
  sim.loops(2);
  frc::sim::DriverStationSim::SetJoystickButton(0, 1, true);
  frc::sim::DriverStationSim::NotifyNewData();
  sim.seconds(5.0);
  EXPECT_LT(tempo_sim::distance(sim.robot().reference_drive.GetPose(), frc::Translation2d{5.77_m, 4.03_m}),
            0.1)
      << "the drive bound through the reference's call carried the button's drive";
}

TEST_F(DocsSnippets, TempoReferenceTestConfiguration) {
  const tempo::TempoConfig kConfig = guide_robot();
  const std::string PACK_PATH = tempo_docs::teaching_pack_path();
  // docs-snippet: reference/api/tempo.mdx testing
  tempo::Tempo::reset_for_testing();
  tempo::Tempo::configure(tempo::TempoConfig{kConfig}.with_game_pack(tempo::GamePack::load(PACK_PATH)));
  // docs-snippet-end
  EXPECT_TRUE(tempo::Tempo::pack().has_element("reef"));
}

// reference/index.mdx: the headers a robot includes.
// docs-snippet: reference/index.mdx
#include <tempo/Tempo.h>
#include <tempo/wpi/Setlist.h>
#include <tempo/wpi/TempoAutos.h>
// docs-snippet-end

// robot-code/inspecting-a-running-auto.mdx: consumers that put a route's
// phase, leg, give-ups and arrivals on SmartDashboard.
struct InstallInspecting {
  void operator()() const {
    // docs-snippet: robot-code/inspecting-a-running-auto.mdx
    tempo::wpi::TempoLogging::state([](const tempo::TempoState& state) {
        frc::SmartDashboard::PutString("Auto/Phase", std::string{tempo::to_string(state.phase)});
        frc::SmartDashboard::PutNumber("Auto/Leg", state.waypoint);
    }).give_ups([](const tempo::TempoGiveUp& giveUp) {
        frc::SmartDashboard::PutString("Auto/GiveUp",
            "leg " + std::to_string(giveUp.leg) + " " + std::string{tempo::to_string(giveUp.cause)});
    }).arrivals([](const tempo::TempoArrival& arrival) {
        frc::SmartDashboard::PutBoolean("Auto/Reached", arrival.reached);
    }).apply();
    // docs-snippet-end
  }
};

TEST_F(DocsSnippets, InspectingConsumersReportTheRun) {
  const Outcome outcome = run_auto<LoggedRoute<InstallInspecting>>();
  EXPECT_TRUE(outcome.finished);
  auto table = nt::NetworkTableInstance::GetDefault().GetTable("SmartDashboard");
  EXPECT_EQ(table->GetEntry("Auto/Phase").GetString(""), "done") << "the state consumer ran";
  EXPECT_EQ(table->GetEntry("Auto/Leg").GetDouble(-1.0), 0.0);
  EXPECT_TRUE(table->GetEntry("Auto/Reached").GetBoolean(false)) << "the arrivals consumer ran";
  EXPECT_FALSE(table->GetEntry("Auto/GiveUp").Exists()) << "no leg gave up";
}

// reference/api/junction.mdx and regions.mdx.
struct JunctionReference final : DocsRobot {
  void Author() override {
    const frc::Pose2d start = START_LEFT;
    const frc::Translation2d a{6.5_m, 6.6_m};
    const frc::Translation2d b{2.5_m, 6.6_m};
    const frc::Pose2d c = STATION_LEFT;
    auto route =
    // docs-snippet: reference/api/junction.mdx
    tempo::Composer::start_at(start)
        .to(a)
            .arrival(tempo::Arrival::through(0.9))    // carry up to 90 percent
        .to(b)
            .arrival(tempo::Arrival::pause(0.5))      // stop, wait 0.5 s
        .to(c)
            .arrival(tempo::Arrival::Stop());
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

struct RegionsReference final : TerrainRobot {
  void Author() override {
    const frc::Pose2d start{6.0_m, 1.0_m, 180_deg};
    // docs-snippet: reference/api/regions.mdx
    auto route = tempo::Composer::start_at(start)
        .avoid(tempo::Region::circle(8.27, 4.03, 0.6))           // whole route
        .to(7.50, 2.00)
            .stay_within(tempo::Zone::named("neutralZone"))      // this leg
        .to(3.00, 5.50)
            .cross(tempo::Terrain::named("bumpLeft").target(4.63, 5.56, 0.0));
    // docs-snippet-end
    route.reset_odometry(true);
    run(std::move(route));
  }
};

TEST_F(DocsSnippets, JunctionAndRegionsReferenceRoutes) {
  expect_runs<JunctionReference>();
  tempo_sim::reset_process_state();
  expect_runs<RegionsReference>();
}

}  // namespace
