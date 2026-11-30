#include <cstdlib>
#include <stdexcept>
#include <string>

#include <WPILibVersion.h>
#include <frc2/command/CommandHelper.h>
#include <frc2/command/Commands.h>
#include <gtest/gtest.h>

#include "ConsoleCapture.h"
#include "tempo/Setlist.h"
#include "tempo/wpi/Setlist.h"
#include "tempo/wpi/TempoAutos.h"

namespace {

bool mismatched_wpilib = false;

class MetadataProbe final
    : public frc2::CommandHelper<frc2::Command, MetadataProbe> {
 public:
  bool RunsWhenDisabled() const override {
    std::_Exit(2);
  }

  InterruptionBehavior GetInterruptionBehavior() const override {
    std::_Exit(3);
  }
};

}  // namespace

// GNU ld's --wrap swaps the robot's GetWPILibVersion for one this test
// controls; build.gradle passes it, and defines this macro, on Linux only.
#ifdef TEMPO_TEST_WRAPS_WPILIB_VERSION
extern "C" const char* __real__Z16GetWPILibVersionv();

extern "C" const char* __wrap__Z16GetWPILibVersionv() {
  return mismatched_wpilib ? "2027.0.0-alpha-7" : __real__Z16GetWPILibVersionv();
}

TEST(WpilibVersionGuardDeathTest, ThenRefusesBeforeReadingCommandMetadata) {
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  ASSERT_EXIT(
      {
        mismatched_wpilib = true;
        for (int attempt = 0; attempt < 2; ++attempt) {
          try {
            tempo::Setlist::named("refused").then(MetadataProbe().ToPtr());
            std::_Exit(4);
          } catch (const std::runtime_error& error) {
            const std::string message = error.what();
            if (message.find("targets WPILib 2026.2.1") == std::string::npos ||
                message.find("robot runs WPILib 2027.0.0-alpha-7") == std::string::npos) {
              std::_Exit(5);
            }
          }
        }
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}
#else
TEST(WpilibVersionGuardDeathTest, ThenRefusesBeforeReadingCommandMetadata) {
  GTEST_SKIP() << "a mismatched WPILib is simulated with GNU ld's --wrap, which only "
                  "the Linux build links with";
}
#endif

// against the WPILib this program links, the check passes silently: the
// adapter's gated entry points build and print nothing. The run is a fresh
// process, so the check's one-time verdict is this test's own.
TEST(WpilibVersionGuardDeathTest, TheLinkedWpilibPassesQuietly) {
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  ASSERT_EXIT(
      {
        const std::string running = GetWPILibVersion();
        if (running.rfind("2026.", 0) != 0) std::_Exit(2);
        tempo_test::ConsoleCapture stdout_capture(stdout);
        try {
          auto list = tempo::Setlist::named("accepted");
          list.then(frc2::cmd::None());
          auto chooser = tempo::wpi::TempoAutos::chooser();
          if (!chooser) std::_Exit(3);
        } catch (const std::exception&) {
          std::_Exit(4);
        }
        const std::string printed = stdout_capture.finish();
        std::_Exit(printed.find("[Tempo]") == std::string::npos ? 0 : 5);
      },
      ::testing::ExitedWithCode(0), "");
}
