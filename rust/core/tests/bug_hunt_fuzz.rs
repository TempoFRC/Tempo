// deterministic fuzz over two runtime-critical surfaces: pack parsing under
// adversarial TOML, and the replanner tick path under adversarial clocks and
// poses. No dependencies: a fixed-seed xorshift PRNG keeps every run
// reproducible, and a failure prints its seed and iteration.
//
// a hand-rolled PRNG plus invariant asserts rather than a fuzzing
// framework; coverage-guided depth would need cargo-fuzz or proptest.

use std::sync::Arc;

use tempo_core::field::{parse_game_pack, Alliance, Point2d};
use tempo_core::follower::{make_follower, FollowerGains, FollowerKind, Pose2d};
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

struct XorShift(u64);

impl XorShift {
    fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
    fn f64_in(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (self.next() as f64 / u64::MAX as f64) * (hi - lo)
    }
    fn chance(&mut self, one_in: u64) -> bool {
        self.next() % one_in == 0
    }
}

fn pack_toml() -> String {
    std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml")
}

/// Thousands of structured mutations of a real pack: parsing either errors or
/// produces a queryable pack. A panic aborts the test process, since this calls
/// the pure parser directly.
#[test]
fn pack_parse_survives_adversarial_toml_mutations() {
    let base = pack_toml();
    let bytes = base.as_bytes();
    let mut rng = XorShift::new(0x7e3a_11c5_9d2f_0001);
    let mut parsed_ok = 0usize;

    for iteration in 0..2500 {
        let mut mutated = bytes.to_vec();
        // 1-4 mutations per iteration, mixing byte-level and structural.
        for _ in 0..(1 + rng.below(4)) {
            match rng.below(6) {
                // flip a byte to a random printable (keeps it valid UTF-8-ish).
                0 => {
                    let at = rng.below(mutated.len());
                    mutated[at] = b' ' + (rng.below(94) as u8);
                }
                // Truncate somewhere.
                1 => {
                    let at = 1 + rng.below(mutated.len() - 1);
                    mutated.truncate(at);
                }
                // Duplicate a random slice (duplicate keys/sections).
                2 => {
                    let a = rng.below(mutated.len());
                    let b = (a + 1 + rng.below(400)).min(mutated.len());
                    let slice = mutated[a..b].to_vec();
                    mutated.extend_from_slice(&slice);
                }
                // replace a digit with an extreme.
                3 => {
                    if let Some(pos) = mutated.iter().position(|c| c.is_ascii_digit()) {
                        let ext: &[u8] = match rng.below(4) {
                            0 => b"999999999999999999999",
                            1 => b"-1",
                            2 => b"0.0000000000000001",
                            _ => b"nan",
                        };
                        mutated.splice(pos..pos + 1, ext.iter().copied());
                    }
                }
                // Insert a stray TOML token.
                4 => {
                    let at = rng.below(mutated.len());
                    let tok: &[u8] = match rng.below(4) {
                        0 => b"\n[[obstacles]]\n",
                        1 => b"\"",
                        2 => b"[field]\n",
                        _ => b"=",
                    };
                    mutated.splice(at..at, tok.iter().copied());
                }
                // Delete a random slice.
                _ => {
                    let a = rng.below(mutated.len());
                    let b = (a + 1 + rng.below(200)).min(mutated.len());
                    mutated.drain(a..b);
                }
            }
            if mutated.is_empty() {
                mutated.push(b'x');
            }
        }
        let text = String::from_utf8_lossy(&mutated).into_owned();
        // the invariant: no panic, and success implies queryable.
        if let Ok(pack) = parse_game_pack(&text) {
            parsed_ok += 1;
            // Touch the query surface a still-valid mutant must survive.
            let c = pack.field_center();
            assert!(
                c.x_m.is_finite() && c.y_m.is_finite(),
                "iteration {iteration}: parsed pack has non-finite center"
            );
            let _ = pack.default_avoid_mask();
            let _ = pack.mirror_point(Point2d::new(1.0, 1.0));
        }
    }
    // the harness must exercise both arms (some mutants still parse).
    assert!(
        parsed_ok > 0,
        "mutation harness never produced a valid pack"
    );
}

fn planned_replanner(pack: Arc<tempo_core::field::GamePack>, end: Point2d) -> Option<Replanner> {
    let gains = FollowerGains::defaults();
    let config = ReplannerConfig {
        pack: pack.clone(),
        alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        robot_footprint: None,
        constraints: TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 6.0,
            max_centripetal_mps2: 7.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        },
        gains,
        heading: tempo_core::rotation::HeadingSpec::hold(0.0),
        end_position: end,
        settings: ReplanSettings::default(),
        avoid_zone_mask: pack.default_avoid_mask(),
        custom_obstacles: Vec::new(),
        keep_in: Vec::new(),
        cross_order: Vec::new(),
        terrain_cross_speed_mps: vec![],
        follower_kind: FollowerKind::Trajectory,
        track_m: 0.6,
        curve_mode: SegmentMode::Smooth,
        via_points: Vec::new(),
        via_speed_caps: Vec::new(),
        leg_curve_modes: Vec::new(),
        boundary_tangents: [None; 2],
        biased_boundaries: [false; 2],
        curve: None,
        follower_latency_s: 0.0,
    };
    let start = Point2d::new(2.0, 4.0);
    let trajectory = Replanner::plan_route(&config, start)?;
    let follower = make_follower(FollowerKind::Trajectory, trajectory, gains, 0.0);
    Some(Replanner::new(follower, config, 0.0))
}

/// Exercise a planned route with adversarial clocks and poses. Every command
/// must be finite so no NaN reaches the drivetrain, and no tick may panic.
/// After valid inputs resume, the replanner must continue tracking the route.
#[test]
fn replanner_tick_path_survives_adversarial_clocks_and_poses() {
    let pack = Arc::new(parse_game_pack(&pack_toml()).expect("parse pack"));

    for seed in 1u64..=12 {
        let mut rng = XorShift::new(0xb0a7_5eed ^ seed.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        let end = Point2d::new(rng.f64_in(6.0, 14.0), rng.f64_in(1.5, 6.5));
        let Some(mut replanner) = planned_replanner(pack.clone(), end) else {
            continue; // unroutable random goal; planning refusal is fine
        };

        // Send adversarial timestamps and poses to the replanner.
        let mut now = 0.0f64;
        let mut pose = Pose2d::new(2.0, 4.0, 0.0);
        for i in 0..400 {
            // Clock: mostly forward jitter, sometimes hostile.
            now += rng.f64_in(0.001, 0.05);
            let tick_now = if rng.chance(23) {
                f64::NAN
            } else if rng.chance(19) {
                now - rng.f64_in(0.0, 5.0) // backwards
            } else if rng.chance(31) {
                now + 1.0e12 // absurd jump (transient)
            } else {
                now
            };
            // Pose: track-ish with teleports/shoves/hostile values.
            pose = if rng.chance(17) {
                Pose2d {
                    x_m: f64::NAN,
                    y_m: pose.y_m,
                    theta_rad: pose.theta_rad,
                }
            } else if rng.chance(11) {
                Pose2d::new(rng.f64_in(-50.0, 50.0), rng.f64_in(-50.0, 50.0), 0.0)
            } else {
                let t = replanner.target_state(now.min(1.0e6)).position;
                Pose2d::new(
                    t.x_m + rng.f64_in(-0.3, 0.3),
                    t.y_m + rng.f64_in(-0.3, 0.3),
                    rng.f64_in(-3.2, 3.2),
                )
            };
            let cmd = replanner.tick(pose, tick_now);
            assert!(
                cmd.vx_mps.is_finite() && cmd.vy_mps.is_finite() && cmd.omega_rad_ps.is_finite(),
                "seed {seed} tick {i}: non-finite command ({}, {}, {}) at now={tick_now}",
                cmd.vx_mps,
                cmd.vy_mps,
                cmd.omega_rad_ps
            );
        }

        // Resume near the plan with a steadily advancing clock and check
        // that the replanner commands finite, nonzero motion toward the goal.
        let resume = replanner.target_state(now).position;
        let mut clean_pose = Pose2d::new(resume.x_m, resume.y_m, 0.0);
        let mut moved = 0.0f64;
        for _ in 0..250 {
            now += 0.02;
            let cmd = replanner.tick(clean_pose, now);
            assert!(
                cmd.vx_mps.is_finite() && cmd.vy_mps.is_finite() && cmd.omega_rad_ps.is_finite(),
                "seed {seed}: non-finite command in the clean phase"
            );
            // integrate the command as a perfect plant.
            clean_pose = Pose2d::new(
                clean_pose.x_m + cmd.vx_mps * 0.02,
                clean_pose.y_m + cmd.vy_mps * 0.02,
                clean_pose.theta_rad,
            );
            moved += (cmd.vx_mps.powi(2) + cmd.vy_mps.powi(2)).sqrt() * 0.02;
            if replanner.is_complete(now) {
                break;
            }
        }
        assert!(
            moved > 0.05 || replanner.is_complete(now),
            "seed {seed}: replanner wedged after the adversarial phase \
             (moved {moved:.3} m, incomplete)"
        );
    }
}
