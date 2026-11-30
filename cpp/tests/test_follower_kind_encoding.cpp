#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <stdexcept>
#include <utility>

#include "test_access.h"

namespace {

using tempo::Control;
using tempo::ControlTestAccess;

// native codes do not use enum position: differential retains code 2.
constexpr std::array<std::pair<Control::Base, uint8_t>, 2> kExpectedCodes{{
    {Control::Base::Trajectory, 0},
    {Control::Base::Differential, 2},
}};

Control instance_for(Control::Base base) {
    switch (base) {
        case Control::Base::Trajectory: return ControlTestAccess::of_base(base);
        case Control::Base::Differential: return ControlTestAccess::of_base(base, 0.0, 0.6);
    }
    throw std::logic_error("unsupported Control::Base");
}

} // namespace

TEST(FollowerKindEncoding, MatchesNativeMapping) {
    for (const auto& [base, code] : kExpectedCodes) {
        EXPECT_EQ(ControlTestAccess::kind_code(instance_for(base)), code);
    }
}
