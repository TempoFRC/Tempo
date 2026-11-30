use std::hint::black_box;
use std::time::Instant;
use tempo_core::output_limit::{bounded, FieldCommand, OutputLimits};
use tempo_core::portable_math::PortableMath;

#[test]
#[ignore = "release microbenchmark; run with --ignored --nocapture"]
fn bounded_call_cost() {
    let mut state = 0x05ee_d246_u64;
    let mut random = || {
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
        (state >> 11) as f64 / ((1_u64 << 53) as f64)
    };
    for extreme in [false, true] {
        let cases: Vec<_> = (0..1024)
            .map(|_| {
                let from = FieldCommand {
                    vx_mps: 10.0 * random() - 5.0,
                    vy_mps: 10.0 * random() - 5.0,
                    omega_rad_s: 0.0,
                };
                let to = FieldCommand {
                    vx_mps: 10.0 * random() - 5.0,
                    vy_mps: 10.0 * random() - 5.0,
                    omega_rad_s: 0.0,
                };
                let limits = OutputLimits {
                    max_speed_mps: 5.0,
                    max_acceleration_mps2: if extreme { 0.001 } else { 1.0 } + random(),
                    max_centripetal_mps2: if extreme { 100.0 } else { 1.0 } + 8.0 * random(),
                    ..OutputLimits::NONE
                };
                (from, to, limits)
            })
            .collect();
        let mut samples = Vec::new();
        for round in 0..8 {
            let start = Instant::now();
            for _ in 0..50 {
                for &(from, to, limits) in &cases {
                    black_box(bounded(
                        black_box(from),
                        black_box(to),
                        black_box(0.02),
                        black_box(limits),
                    ));
                }
            }
            if round > 0 {
                samples.push(start.elapsed().as_nanos() as f64 / (50 * cases.len()) as f64);
            }
        }
        samples.sort_by(f64::total_cmp);
        println!(
            "{}: median {:.1} ns/call, range {:.1}..{:.1}, 7 x 51200 calls",
            if extreme { "anisotropic" } else { "ordinary" },
            samples[3],
            samples[0],
            samples[6]
        );
    }
}

fn cmd(vx: f64, vy: f64, w: f64) -> FieldCommand {
    FieldCommand {
        vx_mps: vx,
        vy_mps: vy,
        omega_rad_s: w,
    }
}

#[test]
#[ignore = "release microbenchmark; run with --ignored --nocapture"]
fn bounded_cost_by_case() {
    let limits = OutputLimits {
        max_speed_mps: 4.0,
        max_acceleration_mps2: 6.0,
        max_centripetal_mps2: 4.0,
        max_angular_velocity_rad_s: 6.0,
        max_angular_acceleration_rad_s2: 12.0,
    };
    let dt = 0.02;
    let cases: Vec<(&str, Vec<(FieldCommand, FieldCommand)>)> = vec![
        (
            "inside",
            (0..1000)
                .map(|i| {
                    let v = 1.0 + (i as f64) * 1e-3;
                    (cmd(v, 0.2, 0.1), cmd(v + 0.05, 0.21, 0.12))
                })
                .collect(),
        ),
        (
            "accel",
            (0..1000)
                .map(|i| {
                    let v = (i as f64) * 3e-3;
                    (cmd(v, 0.0, 0.0), cmd(v + 1.0, 0.0, 0.0))
                })
                .collect(),
        ),
        (
            "turn",
            (0..1000)
                .map(|i| {
                    let a = (i as f64) * 6e-3;
                    (
                        cmd(3.0 * a.cos_p(), 3.0 * a.sin_p(), 1.0),
                        cmd(3.0 * (a + 0.4).cos_p(), 3.0 * (a + 0.4).sin_p(), 1.0),
                    )
                })
                .collect(),
        ),
        (
            "brake-turn",
            (0..1000)
                .map(|i| {
                    let a = (i as f64) * 6e-3;
                    (
                        cmd(3.5 * a.cos_p(), 3.5 * a.sin_p(), 0.0),
                        cmd(0.5 * (a + 1.2).cos_p(), 0.5 * (a + 1.2).sin_p(), 3.0),
                    )
                })
                .collect(),
        ),
    ];
    for (name, pairs) in &cases {
        let mut sink = 0.0;
        for _ in 0..2 {
            for (f, d) in pairs {
                sink += bounded(
                    black_box(*f),
                    black_box(*d),
                    black_box(dt),
                    black_box(limits),
                )
                .vx_mps;
            }
        }
        let reps = 20;
        let t = Instant::now();
        for _ in 0..reps {
            for (f, d) in pairs {
                sink += bounded(
                    black_box(*f),
                    black_box(*d),
                    black_box(dt),
                    black_box(limits),
                )
                .vx_mps;
            }
        }
        let ns = t.elapsed().as_nanos() as f64 / (reps * pairs.len()) as f64;
        println!("LIMITER {name:<10} {ns:9.0} ns/call (sink {sink:.3})");
    }
}
