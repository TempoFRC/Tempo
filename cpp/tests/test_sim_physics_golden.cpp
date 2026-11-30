// pins the shared sim-physics session against the Rust golden trace
// (sim_physics.rs, golden_trace_for_cross_binding_pins), proving this binding
// drives the core integrator rather than a local reimplementation. The same
// constants are pinned in the Java and Python suites; regenerate all four
// together with `cargo run -p tempo-core --example golden_sim_trace` or none.
#include <gtest/gtest.h>

#include "tempo/detail/Native.h"

namespace {

constexpr double kGolden[3][4] = {
    {1.00165723505793025, 2.00186857896494041, 0.500514455242757283, 0.0186015685958026353},
    {1.00183309477598792, 2.00978226351195000, 0.500371451515066679, 0.0379864019616324156},
    {1.00831637420474785, 2.01270013248708191, 0.499300825671771309, 0.0593154145894334156},
};

constexpr double kCommands[3][3] = {
    {1.0, 0.5, 0.25},
    {1.0, 0.5, 0.25},
    {2.0, -0.5, -0.25},
};

} // namespace

TEST(SimPhysicsGolden, ReportedTraceMatchesTheRustGolden) {
    const auto& sym = tempo::native::symbols();
    void* sim = sym.sim_physics_new(1.0, 2.0, 0.5,
                                    0.02, 0.10, 6.0, 0.002, 0.001, 0.002, 42);
    ASSERT_NE(sim, nullptr);
    double out[8] = {};
    for (int i = 0; i < 3; ++i) {
        ASSERT_EQ(sym.sim_physics_step(
                      sim, kCommands[i][0], kCommands[i][1], kCommands[i][2], out), 1);
        EXPECT_NEAR(out[3], kGolden[i][0], 1e-12) << "reported x, step " << i;
        EXPECT_NEAR(out[4], kGolden[i][1], 1e-12) << "reported y, step " << i;
        EXPECT_NEAR(out[5], kGolden[i][2], 1e-12) << "reported heading, step " << i;
        EXPECT_NEAR(out[6], kGolden[i][3], 1e-12) << "t_s, step " << i;
    }
    sym.sim_physics_free(sim);
}

TEST(SimPhysicsGolden, InvalidParametersReturnNull) {
    const auto& sym = tempo::native::symbols();
    EXPECT_EQ(sym.sim_physics_new(1.0, 2.0, 0.5,
                                  0.02, -1.0, 0.0, 0.0, 0.0, 0.0, 42),
              nullptr);
}
