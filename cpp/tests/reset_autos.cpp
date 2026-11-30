// clears the auto registry around every test of the binary, so autos one test
// names never collide with the next test's. Mirrors Java ResetAutosExtension.

#include <gtest/gtest.h>

#include "tempo/TempoAutos.h"

namespace {

class ResetAutos final : public ::testing::EmptyTestEventListener {
public:
    void OnTestStart(const ::testing::TestInfo&) override {
        tempo::TempoAutos::reset_for_testing();
    }
    void OnTestEnd(const ::testing::TestInfo&) override {
        tempo::TempoAutos::reset_for_testing();
    }
};

// appended before gtest_main runs the tests; gtest owns and frees the listener.
const bool kRegistered = [] {
    ::testing::UnitTest::GetInstance()->listeners().Append(new ResetAutos);
    return true;
}();

}  // namespace
