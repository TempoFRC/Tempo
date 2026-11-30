// empty blocking phases do not exist: a phase with no commands to await
// advances inside the same tick. Otherwise every hookless segment boundary
// costs two 20 ms loop cycles commanding zero speeds, which at a flow-through
// junction is an ordered stop in the middle of a 70% carry.
#include <gtest/gtest.h>

#include <cmath>

#include "internal/ComposerAccess.h"
#include "tempo/Tempo.h"
#include "tempo/sim/SimRun.h"
#include "geometry.h"

namespace {

class EmptyPhase : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.46;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::load(
            std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/planning/fields/rebuilt2026Legacy.toml"));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

} // namespace

TEST_F(EmptyPhase, HooklessRouteEntersDrivingOnTheFirstTick) {
    auto route = tempo::Composer::start_at(1.5, 6.5, 0)
        .origin_alliance(tempo::Alliance::Blue);
    route.to(2.5, 4.0);
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(route);
    (void)GA::tick(*auto_, Pose2d{1.5, 6.5, 0}, 0.0);
    EXPECT_EQ(auto_->phase(), tempo::TempoAuto::Phase::Driving)
        << "an empty PRE_BLOCKING phase must not survive the tick";
}

TEST_F(EmptyPhase, ARunBeforeStillHoldsTheLegForTheWrapper) {
    int marker = 1;
    auto route = tempo::Composer::start_at(1.5, 6.5, 0)
        .origin_alliance(tempo::Alliance::Blue);
    route.to(2.5, 4.0).run_before(&marker);
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(route);
    (void)GA::tick(*auto_, Pose2d{1.5, 6.5, 0}, 0.0);
    EXPECT_EQ(auto_->phase(), tempo::TempoAuto::Phase::PreBlocking)
        << "a phase with real commands still waits on the wrapper seam";
}

TEST_F(EmptyPhase, FlowThroughBoundaryNeverCommandsAZeroTick) {
    auto route = tempo::Composer::start_at(1.5, 6.5, 0)
        .origin_alliance(tempo::Alliance::Blue)
        .speed(tempo::Speed::Full).to(2.5, 4.0)
        .speed(tempo::Speed::Careful).to(2.5, 1.5);
    tempo::SimRun run = tempo::SimRun::of(std::move(route));
    run.with_realism(tempo::Realism::none());
    run.go();
    int zero_frames = 0;
    for (const auto& f : run.frames()) {
        double norm = std::abs(GA::command(f).vx_mps) + std::abs(GA::command(f).vy_mps)
            + std::abs(GA::command(f).omega_rad_ps);
        if (norm == 0.0) ++zero_frames;
    }
    EXPECT_LE(zero_frames, 2)
        << "expected at most rest-start and completion zeros, saw " << zero_frames;
}
