#include <hal/HAL.h>

#include <string_view>

#include "ProcessExit.h"
#include "gtest/gtest.h"
#include "tempo/TempoAutos.h"

namespace {

// clears the auto registry around every test, so autos one test names never
// collide with the next test's.
class ResetAutos final : public ::testing::EmptyTestEventListener {
 public:
  void OnTestStart(const ::testing::TestInfo&) override {
    tempo::TempoAutos::reset_for_testing();
  }
  void OnTestEnd(const ::testing::TestInfo&) override {
    tempo::TempoAutos::reset_for_testing();
  }
};

}  // namespace

int main(int argc, char** argv) {
  HAL_Initialize(500, 0);
  if (argc > 1 && std::string_view(argv[1]) == tempo_test::kExitProbeFlag) {
    return tempo_test::run_exit_probe();
  }
  tempo_test::self_path() = argv[0];
  ::testing::InitGoogleTest(&argc, argv);
  ::testing::UnitTest::GetInstance()->listeners().Append(new ResetAutos);
  return RUN_ALL_TESTS();
}
