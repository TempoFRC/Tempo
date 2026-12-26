// the field prebake Tempo::configure runs: the pack's plan graph for the
// configured robot, baked on both alliances with the outline and avoid mask a
// route sends, so the first auto's runtime and first plan find the field
// indexed. A bake that fails says so and leaves configure working. Mirrors
// Java TempoPrebakeTest and Python test_field_prebake.

#include <gtest/gtest.h>

#include "console_capture.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#ifdef __linux__
#include <sys/resource.h>
#endif

#include "tempo/Tempo.h"
#include "tempo/detail/Native.h"
#include "internal/ComposerAccess.h"
#include "internal/FieldPrebake.h"
#include "geometry.h"

namespace {

/// a small field with one avoid region, enabled by default, so the default
/// avoid mask is not zero.
constexpr const char* kAvoidPack = R"toml(
[meta]
name = "Prebake"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"
fieldCenterM = [8.0, 4.0]

[[obstacles]]
id = "hub"
shape = "rectangle"
minM = [3.0, 3.0]
maxM = [4.0, 5.0]

[[regions]]
id = "allianceZone"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [1.0, 8.0]
effect = "avoid"
)toml";

struct Bake {
    void* pack;
    uint8_t alliance;
    double robot_radius_m;
    std::vector<double> footprint_xy;
    uint8_t plain_circle;
    uint64_t avoid_mask;
};

class FieldPrebakeTest : public ::testing::Test {
protected:
    void TearDown() override {
        tempo::detail::set_prebake_field_for_testing({});
        tempo::Tempo::reset_for_testing();
    }

    /// record every bake configure asks for, answering `status`.
    void record(int32_t status = 0) {
        tempo::detail::set_prebake_field_for_testing(
            [this, status](void* pack, uint8_t alliance, double radius, const double* xy,
                           uint32_t count, uint8_t plain, uint64_t mask) {
                bakes.push_back({pack, alliance, radius,
                                 std::vector<double>(xy, xy + 2 * count), plain, mask});
                return status;
            });
    }

    static tempo::TempoConfig square_robot() {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.622;
        config.footprint_vertices = {{-0.44, -0.44}, {0.44, -0.44}, {0.44, 0.44}, {-0.44, 0.44}};
        return config;
    }

    /// the commands of a route's first `loops` ticks from its start, on the active pack.
    /// The route is over open floor whichever origin the bundled pack measures from.
    static std::vector<tempo::detail::RobotSpeeds> drive_plain_route(int loops) {
        auto route = tempo::Composer::start_at(6.0, 2.0, 0.0);
        route.to(Translation2d{7.4, 2.2});
        auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
        const auto start = GA::runtime_start_pose(*runtime);
        std::vector<tempo::detail::RobotSpeeds> speeds;
        for (int i = 0; i < loops; ++i) speeds.push_back(GA::tick(*runtime, start, 0.02 * i));
        return speeds;
    }

    std::vector<Bake> bakes;
};

TEST_F(FieldPrebakeTest, ConfigureBakesBothAlliancesWithTheOutlineAndMaskARouteSends) {
    record();
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kAvoidPack));
    tempo::Tempo::configure(square_robot());
    ASSERT_EQ(bakes.size(), 2u);
    void* pack = tempo::Tempo::pack().handle();
    const uint64_t mask = tempo::native::symbols().pack_default_avoid_mask(pack);
    EXPECT_NE(mask, 0u);
    for (std::size_t i = 0; i < bakes.size(); ++i) {
        EXPECT_EQ(bakes[i].alliance, i) << "blue first, then red";
        EXPECT_EQ(bakes[i].pack, pack);
        EXPECT_EQ(bakes[i].robot_radius_m, 0.622);
        EXPECT_EQ(bakes[i].footprint_xy,
                  (std::vector<double>{-0.44, -0.44, 0.44, -0.44, 0.44, 0.44, -0.44, 0.44}));
        EXPECT_EQ(bakes[i].plain_circle, 0);
        EXPECT_EQ(bakes[i].avoid_mask, mask);
    }
}

// a config that states only a radius plans with the 32-gon circle of that
// radius, which the core reads as the radius alone.
TEST_F(FieldPrebakeTest, ARadiusOnlyConfigBakesTheCircleARouteSends) {
    record();
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.5;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kAvoidPack));
    tempo::Tempo::configure(config);
    ASSERT_EQ(bakes.size(), 2u);
    for (const Bake& bake : bakes) {
        EXPECT_EQ(bake.footprint_xy.size(), 64u);
        EXPECT_EQ(bake.plain_circle, 1);
        EXPECT_EQ(bake.robot_radius_m, 0.5);
    }
}

TEST_F(FieldPrebakeTest, TheOneArgumentConfigureBakesThePackItActivates) {
    record();
    tempo::Tempo::configure(square_robot());
    ASSERT_EQ(bakes.size(), 2u);
    EXPECT_EQ(bakes[0].pack, tempo::Tempo::pack().handle());
    EXPECT_EQ(bakes[1].pack, tempo::Tempo::pack().handle());
}

// configure starts the core's planning workers from the configuring thread: on
// Linux the urgent worker runs at nice 0, or at this thread's nice where that
// is higher, since a worker cannot lower the nice it starts with. Elsewhere
// the core reads no nice value. The probe runs in a fresh process: the core
// starts its workers once per process, from whichever thread asks first, so a
// test that ran earlier in this one could already have started them.
TEST_F(FieldPrebakeTest, ConfigureStartsThePlanningWorkersFromItsThread) {
#ifdef __linux__
    GTEST_FLAG_SET(death_test_style, "threadsafe");
    EXPECT_EXIT(
        {
            tempo::Tempo::configure(square_robot());
            const auto urgent_nice = tempo::native::symbols().pool_urgent_nice_v1;
            const int own = getpriority(PRIO_PROCESS, 0);
            // a worker reports its nice once it has started
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
            int32_t nice = urgent_nice();
            while (nice == INT32_MIN && std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                nice = urgent_nice();
            }
            std::fprintf(stderr, "own %d, urgent worker %d\n", own, static_cast<int>(nice));
            std::fflush(stderr);
            std::_Exit(nice == std::max(own, 0) ? 0 : 1);
        },
        ::testing::ExitedWithCode(0), "");
#else
    record();
    tempo::Tempo::configure(square_robot());
    EXPECT_EQ(tempo::native::symbols().pool_urgent_nice_v1(), INT32_MIN);
#endif
}

TEST_F(FieldPrebakeTest, TheCoreBakeSucceedsWithoutAConsoleLine) {
    ::tempo::testing::capture_stderr();
    tempo::Tempo::configure(square_robot());
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kAvoidPack));
    tempo::Tempo::configure(square_robot());
    const std::string console = ::tempo::testing::captured_stderr();
    EXPECT_EQ(console.find("prebake"), std::string::npos) << console;
}

// the core refusing the bake prints its reason once, bakes nothing more, and
// leaves Tempo configured: a route still plans and drives.
TEST_F(FieldPrebakeTest, ARefusedBakeSaysWhyAndLeavesConfigureWorking) {
    int calls = 0;
    tempo::detail::set_prebake_field_for_testing(
        [&calls](void*, uint8_t alliance, double radius, const double* xy, uint32_t count,
                 uint8_t plain, uint64_t mask) {
            ++calls;
            // the core's own refusal, reason and all.
            return tempo::native::symbols().auto_prebake_field(nullptr, alliance, radius, xy,
                                                               count, plain, mask);
        });
    ::tempo::testing::capture_stderr();
    EXPECT_NO_THROW(tempo::Tempo::configure(square_robot()));
    const std::string console = ::tempo::testing::captured_stderr();
    EXPECT_EQ(console, "[Tempo] field prebake skipped: pack is null\n");
    EXPECT_EQ(calls, 1);
    ASSERT_TRUE(tempo::Tempo::is_ready());
    const auto speeds = drive_plain_route(5);
    EXPECT_GT(speeds.back().vx_mps, 0.0) << "the route did not drive after a refused bake";
}

TEST_F(FieldPrebakeTest, AThrowingBakeSaysWhyAndLeavesConfigureWorking) {
    tempo::detail::set_prebake_field_for_testing(
        [](void*, uint8_t, double, const double*, uint32_t, uint8_t, uint64_t) -> int32_t {
            throw std::runtime_error("the bake ran out of memory");
        });
    ::tempo::testing::capture_stderr();
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kAvoidPack));
    EXPECT_NO_THROW(tempo::Tempo::configure(square_robot()));
    const std::string console = ::tempo::testing::captured_stderr();
    EXPECT_EQ(console, "[Tempo] field prebake skipped: the bake ran out of memory\n");
    ASSERT_TRUE(tempo::Tempo::is_ready());
    EXPECT_GT(drive_plain_route(5).back().vx_mps, 0.0);
}

// the bake indexes the field ahead of time and changes no plan: a route on a
// baked pack commands exactly what it commands on a pack that was not baked.
TEST_F(FieldPrebakeTest, ABakedPackPlansExactlyAsAnUnbakedOne) {
    tempo::detail::set_prebake_field_for_testing(
        [](void*, uint8_t, double, const double*, uint32_t, uint8_t, uint64_t) { return 0; });
    tempo::Tempo::use_game_pack_for_testing(tempo::Tempo::bundled_game_pack());
    tempo::Tempo::configure(square_robot());
    const auto unbaked = drive_plain_route(50);

    tempo::detail::set_prebake_field_for_testing({});
    tempo::Tempo::use_game_pack_for_testing(tempo::Tempo::bundled_game_pack());
    tempo::Tempo::configure(square_robot());
    const auto baked = drive_plain_route(50);

    ASSERT_EQ(baked.size(), unbaked.size());
    EXPECT_GT(unbaked.back().vx_mps, 0.0);
    for (std::size_t i = 0; i < baked.size(); ++i) {
        EXPECT_EQ(baked[i].vx_mps, unbaked[i].vx_mps) << "loop " << i;
        EXPECT_EQ(baked[i].vy_mps, unbaked[i].vy_mps) << "loop " << i;
        EXPECT_EQ(baked[i].omega_rad_ps, unbaked[i].omega_rad_ps) << "loop " << i;
    }
}

}  // namespace
