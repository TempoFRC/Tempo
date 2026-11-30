//! deterministic point-mass physics for headless route simulation (`SimRun`).
//!
//! Java, Python, and C++ share this integrator and its RNG. The same seed
//! and command sequence produce the same frames in every binding.
//!
//! One session per run. Each `step(cmd)`:
//!
//! 1. Draws the effective loop period (Gaussian jitter around the nominal
//!    tick, floored at 5 ms) when jitter is enabled.
//! 2. Rotates the robot-frame command into the field frame at the heading
//!    the tick starts from.
//! 3. Applies first-order motor lag to the commanded chassis speeds when a
//!    lag time-constant is set, otherwise passes them through.
//! 4. Clamps the translational acceleration when a limit is set.
//! 5. Integrates with forward Euler at the heading the tick starts from.
//! 6. Random-walks the reported-pose offset when odometry noise is enabled.
//!
//! the lag and the clamp act on the field-frame velocity, the frame the
//! chassis' inertia lives in. A robot that spins while it holds a constant
//! field velocity is not accelerating, so it drives straight at full speed
//! whatever the spin rate.
//!
//! forward Euler moves each tick along the start-of-tick heading, and the
//! sequencing traces are recorded against it. On a 1 m-radius circle at
//! 3 m/s it is 8.5 mm from an exact constant-twist step after 2 s.
//!
//! the Java, Python and C++ `TempoSimulator` integrators apply the same lag
//! and clamp in the same frame; each binding's suite replays the noise-free
//! field-frame golden trace below through both.
//!
//! the physical ("true") pose and the reported pose (true + accumulated
//! odometry drift) advance together; the reported pose is what the follower
//! under test sees, the true pose is what a match camera would.
//!
//! headings accumulate without wrapping. The per-tick frames the wrappers
//! record carry an unwrapped heading, which `Pose2d::new` would wrap.

use crate::field::Pose2d;
use crate::follower::ChassisSpeeds;
use crate::portable_math::PortableMath;

/// Realism knobs. A zero disables the corresponding effect; all-zero is the
/// perfect integrator.
#[derive(Debug, Clone, Copy)]
pub struct SimPhysicsConfig {
    /// nominal loop period, seconds (the wrappers tick at 0.02).
    pub tick_s: f64,
    /// first-order lag on commanded speeds, seconds. 0 = pass-through.
    pub motor_lag_tau_s: f64,
    /// Translational acceleration clamp, m/s². 0 = unlimited.
    pub accel_limit_mps2: f64,
    /// per-tick random-walk sigma on the reported position, meters.
    pub odom_sigma_xy_m: f64,
    /// per-tick random-walk sigma on the reported heading, radians.
    pub odom_sigma_theta_rad: f64,
    /// Gaussian sigma on the loop period, seconds. 0 = fixed tick.
    pub loop_jitter_sigma_s: f64,
    /// seed for the noise streams. Same seed, same run.
    pub seed: u64,
}

/// the state after one step: where the robot really is, where odometry says
/// it is, the session clock after the step, and the period the step covered.
#[derive(Debug, Clone, Copy)]
pub struct SimStep {
    pub true_pose: Pose2d,
    pub reported_pose: Pose2d,
    pub t_s: f64,
    pub dt_s: f64,
}

/// One simulation session. See the module docs for the per-step pipeline.
pub struct SimPhysics {
    cfg: SimPhysicsConfig,
    true_x: f64,
    true_y: f64,
    true_h: f64,
    odom_dx: f64,
    odom_dy: f64,
    odom_dh: f64,
    /// achieved translational velocity, field frame.
    achieved_vx: f64,
    achieved_vy: f64,
    achieved_omega: f64,
    t_s: f64,
    rng: Pcg32,
    gauss_spare: Option<f64>,
}

impl SimPhysics {
    pub fn new(start: Pose2d, cfg: SimPhysicsConfig) -> Self {
        Self {
            cfg,
            true_x: start.x_m,
            true_y: start.y_m,
            true_h: start.theta_rad,
            odom_dx: 0.0,
            odom_dy: 0.0,
            odom_dh: 0.0,
            achieved_vx: 0.0,
            achieved_vy: 0.0,
            achieved_omega: 0.0,
            t_s: 0.0,
            rng: Pcg32::new(cfg.seed),
            gauss_spare: None,
        }
    }

    /// the pose the follower under test should be handed this tick.
    pub fn reported_pose(&self) -> Pose2d {
        Pose2d {
            x_m: self.true_x + self.odom_dx,
            y_m: self.true_y + self.odom_dy,
            theta_rad: self.true_h + self.odom_dh,
        }
    }

    /// the physical pose (what a match camera would see).
    pub fn true_pose(&self) -> Pose2d {
        Pose2d {
            x_m: self.true_x,
            y_m: self.true_y,
            theta_rad: self.true_h,
        }
    }

    /// Session clock, seconds since the run started.
    pub fn t_s(&self) -> f64 {
        self.t_s
    }

    /// advance one loop period under `cmd` (a robot-frame command).
    ///
    /// a non-finite component commands a stop on that axis. The session
    /// state is the integral of every command it has seen, so one NaN or
    /// infinity would otherwise stay in the pose for the rest of the run
    /// (the acceleration clamp cannot catch it: `dv > max_dv` is false for
    /// NaN). A motor controller handed NaN outputs zero, which is the same
    /// behavior.
    pub fn step(&mut self, cmd: ChassisSpeeds) -> SimStep {
        let finite_or_stop = |value: f64| if value.is_finite() { value } else { 0.0 };
        let cmd = ChassisSpeeds {
            vx_mps: finite_or_stop(cmd.vx_mps),
            vy_mps: finite_or_stop(cmd.vy_mps),
            omega_rad_ps: finite_or_stop(cmd.omega_rad_ps),
        };
        // 1. Effective loop period.
        let mut dt = self.cfg.tick_s;
        if self.cfg.loop_jitter_sigma_s > 0.0 {
            dt = (self.cfg.tick_s + self.gaussian() * self.cfg.loop_jitter_sigma_s).max(0.005);
        }

        // 2. The robot-frame command in the field frame, at the heading the
        // tick starts from.
        let (sin_h, cos_h) = self.true_h.sin_cos_p();
        let cmd_vx = cmd.vx_mps * cos_h - cmd.vy_mps * sin_h;
        let cmd_vy = cmd.vx_mps * sin_h + cmd.vy_mps * cos_h;

        // 3. First-order motor lag.
        let prev_vx = self.achieved_vx;
        let prev_vy = self.achieved_vy;
        if self.cfg.motor_lag_tau_s > 0.0 {
            let alpha = 1.0 - (-dt / self.cfg.motor_lag_tau_s).exp();
            self.achieved_vx += (cmd_vx - self.achieved_vx) * alpha;
            self.achieved_vy += (cmd_vy - self.achieved_vy) * alpha;
            self.achieved_omega += (cmd.omega_rad_ps - self.achieved_omega) * alpha;
        } else {
            self.achieved_vx = cmd_vx;
            self.achieved_vy = cmd_vy;
            self.achieved_omega = cmd.omega_rad_ps;
        }

        // 4. Translational acceleration clamp.
        if self.cfg.accel_limit_mps2 > 0.0 {
            let dvx = self.achieved_vx - prev_vx;
            let dvy = self.achieved_vy - prev_vy;
            let dv = dvx.hypot_p(dvy);
            let max_dv = self.cfg.accel_limit_mps2 * dt;
            if dv > max_dv {
                let k = max_dv / dv;
                self.achieved_vx = prev_vx + dvx * k;
                self.achieved_vy = prev_vy + dvy * k;
            }
        }

        // 5. Forward Euler.
        self.true_x += self.achieved_vx * dt;
        self.true_y += self.achieved_vy * dt;
        self.true_h += self.achieved_omega * dt;

        // 6. Odometry random walk. All three draws happen whenever either
        // sigma is set; the golden trace depends on this order.
        if self.cfg.odom_sigma_xy_m > 0.0 || self.cfg.odom_sigma_theta_rad > 0.0 {
            self.odom_dx += self.gaussian() * self.cfg.odom_sigma_xy_m;
            self.odom_dy += self.gaussian() * self.cfg.odom_sigma_xy_m;
            self.odom_dh += self.gaussian() * self.cfg.odom_sigma_theta_rad;
        }

        self.t_s += dt;
        SimStep {
            true_pose: self.true_pose(),
            reported_pose: self.reported_pose(),
            t_s: self.t_s,
            dt_s: dt,
        }
    }

    /// standard normal via Box-Muller, one spare cached per pair.
    fn gaussian(&mut self) -> f64 {
        if let Some(z) = self.gauss_spare.take() {
            return z;
        }
        // u1 in [MIN_POSITIVE, 1) so ln(u1) is finite; u2 in [0, 1).
        let u1 = (self.rng.next_f64()).max(f64::MIN_POSITIVE);
        let u2 = self.rng.next_f64();
        let r = (-2.0 * u1.ln()).sqrt();
        let (s, c) = (2.0 * std::f64::consts::PI * u2).sin_cos_p();
        self.gauss_spare = Some(r * s);
        r * c
    }
}

/// PCG32 (Melissa O'Neill's pcg32_oneseq): small, seedable, and bit-identical
/// on every platform, so seeded runs reproduce across languages.
struct Pcg32 {
    state: u64,
}

impl Pcg32 {
    const MULT: u64 = 6364136223846793005;
    const INC: u64 = 1442695040888963407;

    fn new(seed: u64) -> Self {
        let mut rng = Self { state: 0 };
        rng.state = rng.state.wrapping_mul(Self::MULT).wrapping_add(Self::INC);
        rng.state = rng.state.wrapping_add(seed);
        rng.state = rng.state.wrapping_mul(Self::MULT).wrapping_add(Self::INC);
        rng
    }

    fn next_u32(&mut self) -> u32 {
        let old = self.state;
        self.state = old.wrapping_mul(Self::MULT).wrapping_add(Self::INC);
        let xorshifted = (((old >> 18) ^ old) >> 27) as u32;
        let rot = (old >> 59) as u32;
        xorshifted.rotate_right(rot)
    }

    /// Uniform in [0, 1) with 53 random bits.
    fn next_f64(&mut self) -> f64 {
        let hi = (self.next_u32() >> 6) as u64; // 26 bits
        let lo = (self.next_u32() >> 5) as u64; // 27 bits
        ((hi << 27) | lo) as f64 * (1.0 / (1u64 << 53) as f64)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    fn pose(x: f64, y: f64, h: f64) -> Pose2d {
        Pose2d {
            x_m: x,
            y_m: y,
            theta_rad: h,
        }
    }

    fn cmd(vx: f64, vy: f64, omega: f64) -> ChassisSpeeds {
        ChassisSpeeds {
            vx_mps: vx,
            vy_mps: vy,
            omega_rad_ps: omega,
        }
    }

    fn perfect() -> SimPhysicsConfig {
        SimPhysicsConfig {
            tick_s: 0.02,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 42,
        }
    }

    #[test]
    fn pcg32_matches_the_oneseq_reference_for_seed_42() {
        let mut rng = Pcg32::new(42);
        let got = [
            rng.next_u32(),
            rng.next_u32(),
            rng.next_u32(),
            rng.next_u32(),
        ];
        assert_eq!(got, [0xc2f5_7bd6, 0x6b07_c4a9, 0x72b7_b29b, 0x4421_5383]);
        let uniform = rng.next_f64();
        assert!((0.0..1.0).contains(&uniform));
    }

    #[test]
    fn gaussian_draws_have_unit_variance_and_zero_mean() {
        let mut sim = SimPhysics::new(pose(0.0, 0.0, 0.0), perfect());
        let n = 100_000;
        let (mut sum, mut sum_sq) = (0.0, 0.0);
        for _ in 0..n {
            let z = sim.gaussian();
            assert!(z.is_finite());
            sum += z;
            sum_sq += z * z;
        }
        let mean = sum / n as f64;
        let variance = sum_sq / n as f64 - mean * mean;
        assert!(mean.abs() < 0.02, "mean {mean}");
        assert!((variance - 1.0).abs() < 0.02, "variance {variance}");
    }

    #[test]
    fn perfect_integrator_is_exact() {
        let mut sim = SimPhysics::new(pose(1.0, 2.0, 0.0), perfect());
        let s = sim.step(cmd(1.0, 0.0, 0.5));
        assert_relative_eq!(s.true_pose.x_m, 1.02);
        assert_relative_eq!(s.true_pose.y_m, 2.0);
        assert_relative_eq!(s.true_pose.theta_rad, 0.01);
        assert_relative_eq!(s.t_s, 0.02);
        assert_relative_eq!(s.dt_s, 0.02);
        // no noise: reported == true.
        assert_relative_eq!(s.reported_pose.x_m, s.true_pose.x_m);
    }

    #[test]
    fn robot_frame_command_rotates_into_field_frame() {
        let mut sim = SimPhysics::new(pose(0.0, 0.0, std::f64::consts::FRAC_PI_2), perfect());
        let s = sim.step(cmd(1.0, 0.0, 0.0));
        // Facing +Y: robot-frame +X drives field +Y.
        assert_relative_eq!(s.true_pose.x_m, 0.0, epsilon = 1e-12);
        assert_relative_eq!(s.true_pose.y_m, 0.02);
    }

    #[test]
    fn heading_accumulates_without_wrapping() {
        let mut sim = SimPhysics::new(pose(0.0, 0.0, 3.0), perfect());
        for _ in 0..20 {
            sim.step(cmd(0.0, 0.0, 1.0));
        }
        // 3.0 + 20 * 0.02 = 3.4 > pi stays unwrapped.
        assert_relative_eq!(sim.true_pose().theta_rad, 3.4);
    }

    #[test]
    fn non_finite_command_is_a_stop_and_never_poisons_the_pose() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut cfg = perfect();
            cfg.motor_lag_tau_s = 0.10;
            cfg.accel_limit_mps2 = 3.0;
            let mut sim = SimPhysics::new(pose(1.0, 2.0, 0.3), cfg);
            sim.step(cmd(1.0, 0.0, 0.0));
            let before = sim.true_pose();
            let poisoned = sim.step(cmd(bad, 0.5, bad));
            assert!(
                poisoned.true_pose.x_m.is_finite()
                    && poisoned.true_pose.y_m.is_finite()
                    && poisoned.true_pose.theta_rad.is_finite()
                    && poisoned.reported_pose.x_m.is_finite(),
                "non-finite command {bad} poisoned the pose"
            );
            // heading command was non-finite: treated as zero, so heading holds.
            assert_relative_eq!(poisoned.true_pose.theta_rad, before.theta_rad);
            // Later finite commands keep integrating from a finite state.
            let recovered = sim.step(cmd(1.0, 0.0, 0.0));
            assert!(recovered.true_pose.x_m.is_finite() && recovered.true_pose.x_m > before.x_m);
        }
    }

    #[test]
    fn motor_lag_is_first_order() {
        let mut cfg = perfect();
        cfg.motor_lag_tau_s = 0.10;
        let mut sim = SimPhysics::new(pose(0.0, 0.0, 0.0), cfg);
        let s = sim.step(cmd(1.0, 0.0, 0.0));
        let alpha = 1.0 - (-0.02f64 / 0.10).exp();
        assert_relative_eq!(s.true_pose.x_m, alpha * 0.02);
    }

    #[test]
    fn accel_clamp_bounds_translational_delta_v() {
        let mut cfg = perfect();
        cfg.accel_limit_mps2 = 6.0;
        let mut sim = SimPhysics::new(pose(0.0, 0.0, 0.0), cfg);
        let s = sim.step(cmd(5.0, 0.0, 0.0));
        // from rest, dv is clamped to 6.0 * 0.02 = 0.12 m/s.
        assert_relative_eq!(s.true_pose.x_m, 0.12 * 0.02);
    }

    /// a robot spinning while it holds a constant field velocity is not
    /// accelerating, so neither the lag nor the clamp may slow it or push it
    /// sideways. The run below, clamp alone and spinning at 2 rad/s, ends at
    /// (5.28, 0) as it does without the spin. The same clamp on the turning
    /// robot-frame velocity ends it at (5.03, 0.88).
    #[test]
    fn spinning_at_a_constant_field_velocity_drives_straight() {
        let drive = |cfg: SimPhysicsConfig, omega: f64| {
            let mut sim = SimPhysics::new(pose(0.0, 0.0, 0.0), cfg);
            let mut max_lateral = 0.0_f64;
            for _ in 0..100 {
                // 3 m/s along field +X, as a robot-frame command.
                let (sin_h, cos_h) = sim.true_pose().theta_rad.sin_cos();
                let s = sim.step(cmd(3.0 * cos_h, -3.0 * sin_h, omega));
                max_lateral = max_lateral.max(s.true_pose.y_m.abs());
            }
            (sim.true_pose().x_m, max_lateral)
        };
        let lag = SimPhysicsConfig {
            motor_lag_tau_s: 0.10,
            ..perfect()
        };
        let clamp = SimPhysicsConfig {
            accel_limit_mps2: 6.0,
            ..perfect()
        };
        let both = SimPhysicsConfig {
            motor_lag_tau_s: 0.10,
            accel_limit_mps2: 6.0,
            ..perfect()
        };
        for cfg in [lag, clamp, both] {
            let (still_x, _) = drive(cfg, 0.0);
            for omega in [2.0, -std::f64::consts::TAU] {
                let (spinning_x, max_lateral) = drive(cfg, omega);
                assert_relative_eq!(spinning_x, still_x, epsilon = 1e-9);
                assert!(max_lateral < 1e-9, "drifted {max_lateral} m sideways");
            }
        }
    }

    /// the sequencing traces replay through a zero-knob session, so without
    /// lag or a clamp the field-frame step must reproduce the robot-frame
    /// Euler step `x += (vx cos h - vy sin h) dt` bit for bit.
    #[test]
    fn without_lag_or_clamp_the_step_is_the_robot_frame_euler_step() {
        let mut sim = SimPhysics::new(pose(1.0, 2.0, 0.7), perfect());
        let (mut x, mut y, mut h) = (1.0_f64, 2.0_f64, 0.7_f64);
        for i in 0..500 {
            let t = i as f64 * 0.37;
            let c = cmd(3.0 * t.sin(), 2.0 * (1.3 * t).cos(), 4.0 * (0.7 * t).sin());
            let s = sim.step(c);
            let (sin_h, cos_h) = h.sin_cos();
            x += (c.vx_mps * cos_h - c.vy_mps * sin_h) * 0.02;
            y += (c.vx_mps * sin_h + c.vy_mps * cos_h) * 0.02;
            h += c.omega_rad_ps * 0.02;
            assert_eq!(s.true_pose.x_m.to_bits(), x.to_bits());
            assert_eq!(s.true_pose.y_m.to_bits(), y.to_bits());
            assert_eq!(s.true_pose.theta_rad.to_bits(), h.to_bits());
        }
    }

    #[test]
    fn same_seed_same_run() {
        let mut cfg = perfect();
        cfg.odom_sigma_xy_m = 0.002;
        cfg.odom_sigma_theta_rad = 0.001;
        cfg.loop_jitter_sigma_s = 0.002;
        cfg.motor_lag_tau_s = 0.10;
        cfg.accel_limit_mps2 = 6.0;
        let mut a = SimPhysics::new(pose(1.0, 1.0, 0.0), cfg);
        let mut b = SimPhysics::new(pose(1.0, 1.0, 0.0), cfg);
        for i in 0..200 {
            let c = cmd(1.0 + (i as f64) * 0.01, 0.2, 0.1);
            let sa = a.step(c);
            let sb = b.step(c);
            assert_eq!(
                sa.reported_pose.x_m.to_bits(),
                sb.reported_pose.x_m.to_bits()
            );
            assert_eq!(sa.t_s.to_bits(), sb.t_s.to_bits());
        }
    }

    #[test]
    fn jitter_floors_the_period_at_five_ms() {
        let mut cfg = perfect();
        cfg.loop_jitter_sigma_s = 1.0; // sigma large enough to force the floor
        let mut sim = SimPhysics::new(pose(0.0, 0.0, 0.0), cfg);
        for _ in 0..100 {
            let s = sim.step(cmd(0.0, 0.0, 0.0));
            assert!(s.dt_s >= 0.005);
        }
    }

    /// the cross-binding golden trace: the same three steps are pinned in the
    /// Java, Python, and C++ suites, which holds every binding to this
    /// integrator. The four traces are regenerated together.
    #[test]
    fn golden_trace_for_cross_binding_pins() {
        let cfg = SimPhysicsConfig {
            tick_s: 0.02,
            motor_lag_tau_s: 0.10,
            accel_limit_mps2: 6.0,
            odom_sigma_xy_m: 0.002,
            odom_sigma_theta_rad: 0.001,
            loop_jitter_sigma_s: 0.002,
            seed: 42,
        };
        let mut sim = SimPhysics::new(pose(1.0, 2.0, 0.5), cfg);
        let s1 = sim.step(cmd(1.0, 0.5, 0.25));
        let s2 = sim.step(cmd(1.0, 0.5, 0.25));
        let s3 = sim.step(cmd(2.0, -0.5, -0.25));
        let got = [
            s1.reported_pose.x_m,
            s1.reported_pose.y_m,
            s1.reported_pose.theta_rad,
            s1.t_s,
            s2.reported_pose.x_m,
            s2.reported_pose.y_m,
            s2.reported_pose.theta_rad,
            s2.t_s,
            s3.reported_pose.x_m,
            s3.reported_pose.y_m,
            s3.reported_pose.theta_rad,
            s3.t_s,
        ];
        let expected = golden_expected();
        for (g, e) in got.iter().zip(expected.iter()) {
            assert_relative_eq!(g, e, epsilon = 1e-12);
        }
    }

    /// the noise-free field-frame golden trace: a constant robot-frame
    /// command while spinning at 3 rad/s, under the lag and the clamp, with
    /// the true pose pinned after every tenth step. The Java, Python and C++
    /// suites replay it through this session and through their own
    /// `TempoSimulator` integrators, which holds those to the same frame.
    #[test]
    fn field_frame_golden_trace_for_binding_simulators() {
        let cfg = SimPhysicsConfig {
            motor_lag_tau_s: 0.10,
            accel_limit_mps2: 6.0,
            ..perfect()
        };
        let mut sim = SimPhysics::new(pose(1.0, 2.0, 0.5), cfg);
        let mut got = Vec::new();
        for step in 1..=50 {
            let s = sim.step(cmd(2.0, 0.5, 3.0));
            if step % 10 == 0 {
                got.extend([s.true_pose.x_m, s.true_pose.y_m, s.true_pose.theta_rad]);
            }
        }
        for (g, e) in got.iter().zip(field_frame_golden_expected().iter()) {
            assert_relative_eq!(g, e, epsilon = 1e-12);
        }
    }

    fn field_frame_golden_expected() -> [f64; 15] {
        [
            1.087_231_998_164_622_1,
            2.097_883_754_627_578_6,
            0.865_676_437_651_821_7,
            1.207_233_377_885_723_6,
            2.402_544_230_708_426_4,
            1.433_964_191_972_418_9,
            1.154_006_156_029_433_7,
            2.783_749_531_728_328_3,
            2.029_672_406_221_328_3,
            0.898_561_263_951_201_2,
            3.077_789_892_653_655,
            2.629_091_576_181_113_3,
            0.522_281_691_299_660_2,
            3.177_707_391_319_217,
            3.229_012_969_383_108,
        ]
    }

    // Regenerate both golden traces with `cargo run -p tempo-core --example
    // golden_sim_trace` and update the four suites together.
    fn golden_expected() -> [f64; 12] {
        [
            1.001_657_235_057_930_3,
            2.001_868_578_964_940_4,
            0.500_514_455_242_757_3,
            0.018_601_568_595_802_635,
            1.001_833_094_775_988,
            2.009_782_263_511_95,
            0.500_371_451_515_066_7,
            0.037_986_401_961_632_416,
            1.008_316_374_204_747_8,
            2.012_700_132_487_082,
            0.499_300_825_671_771_3,
            0.059_315_414_589_433_416,
        ]
    }
}
