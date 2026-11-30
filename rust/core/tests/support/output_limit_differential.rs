use super::*;

struct Seeded(u64);

impl Seeded {
    fn bits(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn unit(&mut self) -> f64 {
        (self.bits() >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }

    fn signed(&mut self) -> f64 {
        2.0 * self.unit() - 1.0
    }
}

fn command(x: f64, y: f64, w: f64) -> FieldCommand {
    FieldCommand {
        vx_mps: x,
        vy_mps: y,
        omega_rad_s: w,
    }
}

fn check(from: FieldCommand, desired: FieldCommand, dt: f64, limits: OutputLimits, index: usize) {
    let expected = oracle::bounded(from, desired, dt, limits);
    let actual = bounded(from, desired, dt, limits);
    assert_eq!(
        [actual.vx_mps, actual.vy_mps, actual.omega_rad_s].map(f64::to_bits),
        [expected.vx_mps, expected.vy_mps, expected.omega_rad_s].map(f64::to_bits),
        "case {index}: from={from:?}, desired={desired:?}, dt={dt:?}, limits={limits:?}"
    );
}

fn check_unit_hypot(samples: usize) {
    let mut rng = Seeded(0x3de2_ab19_771c_12e9);
    for index in 0..samples {
        let (x, y) = match index % 4 {
            0 => (f64::from_bits(rng.bits()), f64::from_bits(rng.bits())),
            1 => {
                let x = rng.signed();
                let y = (1.0 - x * x).sqrt();
                (
                    x,
                    f64::from_bits(y.to_bits().wrapping_add(rng.bits() % 33).wrapping_sub(16)),
                )
            }
            2 => (
                f64::from_bits(1.0f64.to_bits() + rng.bits() % 17 - 8),
                f64::from_bits(rng.bits() & ((1u64 << 62) - 1)),
            ),
            _ => {
                let middle = std::f64::consts::FRAC_1_SQRT_2.to_bits();
                (
                    f64::from_bits(middle + rng.bits() % 33 - 16),
                    f64::from_bits(middle + rng.bits() % 33 - 16),
                )
            }
        };
        assert_eq!(
            unit_hypot_cmp(x, y),
            x.hypot_p(y).partial_cmp(&1.0),
            "sample {index}: x={x:?}, y={y:?}",
        );
    }
    for x in [0.0, -0.0, 1.0, -1.0, f64::INFINITY, f64::NAN] {
        for y in [0.0, f64::from_bits(1), 1e-160, 1.0, f64::INFINITY, f64::NAN] {
            assert_eq!(unit_hypot_cmp(x, y), x.hypot_p(y).partial_cmp(&1.0));
        }
    }
}

#[test]
fn unit_hypot_comparison_matches_correct_rounding() {
    check_unit_hypot(100_000);
}

#[test]
#[ignore = "ten million correctly rounded comparisons; run in release"]
fn ten_million_unit_hypot_comparisons_match_correct_rounding() {
    check_unit_hypot(10_000_000);
}

#[test]
fn speed_caps_preserve_requests_on_neighboring_floats() {
    for i in 0..2048 {
        let angle = i as f64 * 0.003;
        let (sin, cos) = angle.sin_cos_p();
        for cap in [1e-101, 1e-99, 0.12, 4.0, 1e99, 1e101] {
            let limits = OutputLimits {
                max_speed_mps: cap,
                ..OutputLimits::NONE
            };
            for offset in -8i64..=8 {
                let radius = f64::from_bits((cap.to_bits() as i64 + offset) as u64);
                check(
                    FieldCommand::ZERO,
                    command(radius * cos, radius * sin, 0.0),
                    0.02,
                    limits,
                    i,
                );
            }
        }
    }
}

#[test]
fn projection_keeps_an_upper_endpoint_that_still_rounds_outside() {
    check(
        command(
            -1.1083123530666806e-284,
            -2.7334772374841846e65,
            -16.96345751489011,
        ),
        command(
            1.0495313164026706e51,
            -4.55360029680236e-139,
            -5.621082237973565,
        ),
        0.03632825124898453,
        OutputLimits {
            max_speed_mps: 4.567999177213552,
            max_acceleration_mps2: 8.11548781721798e-129,
            max_centripetal_mps2: 1.6075638937921704e-68,
            max_angular_velocity_rad_s: 19.315537107083344,
            max_angular_acceleration_rad_s2: 25.121426131433044,
        },
        28784,
    );
}

#[test]
fn projection_preserves_midpoint_overflow_and_the_iteration_ceiling() {
    for (x, y, along, across) in [
        (1.8e154, 0.0, 8e153, 8e153),
        (f64::from_bits(1.0f64.to_bits() + 1), 1e-20, 1.0, 1.0),
        (1e-150, 2e-150, 1e-160, 2e-160),
    ] {
        let (a2, b2) = (along * along, across * across);
        let (ax, by) = (along * x, across * y);
        let (_, high) = bisect(0.0, ax.hypot_p(by), |t| {
            let (px, py) = (ax / (t + a2), by / (t + b2));
            px * px + py * py > 1.0
        });
        let want = (a2 * x / (high + a2), b2 * y / (high + b2));
        let got = nearest_in_ellipse(x, y, along, across, &mut None);
        assert_eq!(
            [got.0.to_bits(), got.1.to_bits()],
            [want.0.to_bits(), want.1.to_bits()],
        );
    }
}

#[test]
fn projection_probes_end_at_the_original_final_pair() {
    let mut rng = Seeded(0x7e1a_93c4_0b5d_2f61);
    let mut adjacent = 0;
    for index in 0..200_000 {
        let along = 0.001 + rng.unit();
        let across = 0.001 + rng.unit();
        let angle = std::f64::consts::PI * rng.signed();
        // loads from barely outside to far outside, where the transition sits
        // from just above zero to near the original endpoint
        let load = 1.0 + 10f64.powf(-12.0 + 13.0 * rng.unit());
        let (x, y) = (load * along * angle.cos_p(), load * across * angle.sin_p());
        let (a2, b2) = (along * along, across * across);
        let (ax, by) = (along * x, across * y);
        let outside = |t: f64| {
            let (px, py) = (ax / (t + a2), by / (t + b2));
            px * px + py * py > 1.0
        };
        let upper = ax.hypot_p(by);
        let (_, high) = bisect(0.0, upper, outside);
        let want = (a2 * x / (high + a2), b2 * y / (high + b2));
        // a cold start and a start from a neighboring fit's root
        let warm = high * (1.0 + 1e-3 * rng.signed());
        for previous in [None, Some(warm)] {
            let got = nearest_in_ellipse(x, y, along, across, &mut previous.clone());
            assert_eq!(
                [got.0.to_bits(), got.1.to_bits()],
                [want.0.to_bits(), want.1.to_bits()],
                "case {index}: x={x:?}, y={y:?}, along={along:?}, across={across:?}, \
                 previous={previous:?}"
            );
            if let Some((low, high)) = nearest_bracket(a2, b2, ax, by, upper, previous, outside) {
                assert!(outside(low) && !outside(high), "case {index}");
                adjacent += usize::from(f64::from_bits(low.to_bits() + 1) == high);
            }
        }
    }
    assert!(adjacent > 100_000, "{adjacent} adjacent brackets");
}

#[test]
fn scale_hint_preserves_nonmonotone_rounded_decisions() {
    let from = command(-1.7345219941145205, 3.2906182701992215, 0.0);
    let step = (0.03614978932376407, -0.1947986322205673);
    let fits = |scale: f64| {
        ellipse_load(
            (
                from.vx_mps + step.0 * scale - from.vx_mps,
                from.vy_mps + step.1 * scale - from.vy_mps,
            ),
            from,
            0.12,
            0.08,
        ) <= 1.0
    };
    assert!(!fits(f64::from_bits(0x3fe2_5dda_fb99_b9be)));
    assert!(fits(f64::from_bits(0x3fe2_5dda_fb99_b9bf)));
    let bracket = scale_bracket(step, from, 0.12, 0.08);
    assert!(bracket.is_some());
    let mut evaluated = 0;
    let hinted = bisect_hint(0.0, 1.0, bracket, |scale| {
        evaluated += 1;
        fits(scale)
    });
    assert_eq!(hinted, bisect(0.0, 1.0, fits));
    assert!(evaluated < 24, "{evaluated} uncertain decisions");
}

#[test]
fn scale_hint_certifies_the_whole_skipped_intervals() {
    let mut rng = Seeded(0x532d_440e_17a9_85bb);
    let mut certified = 0;
    for _ in 0..10_000 {
        let from = command(8.0 * rng.signed(), 8.0 * rng.signed(), 0.0);
        let step = (0.2 * rng.signed(), 0.2 * rng.signed());
        let along = 0.001 + rng.unit();
        let across = 0.001 + rng.unit();
        let fits = |scale: f64| {
            ellipse_load(
                (
                    from.vx_mps + step.0 * scale - from.vx_mps,
                    from.vy_mps + step.1 * scale - from.vy_mps,
                ),
                from,
                along,
                across,
            ) <= 1.0
        };
        if fits(1.0) {
            continue;
        }
        if let Some((low, high)) = scale_bracket(step, from, along, across) {
            certified += 1;
            for i in 0..=64 {
                let fraction = i as f64 / 64.0;
                assert!(fits(low * fraction));
                assert!(!fits(high + (1.0 - high) * fraction));
            }
            assert_eq!(
                bisect_hint(0.0, 1.0, Some((low, high)), fits),
                bisect(0.0, 1.0, fits),
            );
        }
    }
    assert!(certified > 500, "{certified} certified intervals");
    let from = command(1.0, 0.0, 0.0);
    assert!(scale_bracket((-2.0, 0.0), from, 0.1, 0.1).is_none());
    assert!(scale_bracket((0.01, 0.0), from, 1e-100, 1e100).is_none());
}

#[test]
fn million_commands_match_the_exact_oracle() {
    let mut rng = Seeded(0x9d2c_5680_5eed_a179);
    let absent = [0.0, -1.0, f64::INFINITY, f64::NEG_INFINITY, f64::NAN];
    let exceptional = [
        0.0,
        -0.0,
        f64::from_bits(1),
        -f64::from_bits(1),
        f64::MIN_POSITIVE,
        1e-200,
        1e-100,
        1e-12,
        1e100,
        1e200,
        f64::MAX,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NAN,
    ];
    for index in 0..1_000_000 {
        let mut from = command(8.0 * rng.signed(), 8.0 * rng.signed(), 20.0 * rng.signed());
        let mut desired = command(8.0 * rng.signed(), 8.0 * rng.signed(), 20.0 * rng.signed());
        let mut dt = 0.1 * rng.unit();
        let mut limits = OutputLimits {
            max_speed_mps: 0.01 + 10.0 * rng.unit(),
            max_acceleration_mps2: 0.01 + 20.0 * rng.unit(),
            max_centripetal_mps2: 0.01 + 20.0 * rng.unit(),
            max_angular_velocity_rad_s: 20.0 * rng.unit(),
            max_angular_acceleration_rad_s2: 40.0 * rng.unit(),
        };
        match index % 12 {
            0 => {}
            1 => {
                desired.vx_mps = -from.vx_mps;
                desired.vy_mps = -from.vy_mps;
            }
            2 => {
                from = FieldCommand::ZERO;
                let angle = rng.signed() * std::f64::consts::PI;
                let radius = limits.max_acceleration_mps2 * dt;
                let radius = f64::from_bits(
                    radius
                        .to_bits()
                        .wrapping_add(rng.bits() % 17)
                        .wrapping_sub(8),
                );
                desired.vx_mps = radius * angle.cos_p();
                desired.vy_mps = radius * angle.sin_p();
            }
            3 => {
                // The oracle's fitted edge supplies adjacent rounded requests.
                let edge = oracle::bounded(from, desired, dt, limits);
                desired = edge;
                desired.vx_mps = f64::from_bits(
                    edge.vx_mps
                        .to_bits()
                        .wrapping_add(rng.bits() % 9)
                        .wrapping_sub(4),
                );
                desired.vy_mps = f64::from_bits(
                    edge.vy_mps
                        .to_bits()
                        .wrapping_add(rng.bits() % 9)
                        .wrapping_sub(4),
                );
            }
            4 => {
                dt = [0.0, f64::from_bits(1), 1e-200, 1e-100, 1e-16][index / 12 % 5];
            }
            5 => {
                limits.max_acceleration_mps2 = absent[index / 12 % absent.len()];
                limits.max_speed_mps = absent[index / 60 % absent.len()];
                limits.max_angular_acceleration_rad_s2 = absent[index / 300 % absent.len()];
            }
            6 => {
                limits.max_centripetal_mps2 = absent[index / 12 % absent.len()];
                limits.max_angular_velocity_rad_s = absent[index / 60 % absent.len()];
            }
            7 => {
                from.vx_mps = exceptional[index / 12 % exceptional.len()];
                desired.vy_mps = exceptional[index / (12 * exceptional.len()) % exceptional.len()];
                desired.omega_rad_s = exceptional[index / 24 % exceptional.len()];
            }
            8 => {
                from.vx_mps = f64::from_bits(rng.bits());
                from.vy_mps = f64::from_bits(rng.bits());
                desired.vx_mps = f64::from_bits(rng.bits());
                desired.vy_mps = f64::from_bits(rng.bits());
                limits.max_acceleration_mps2 = f64::from_bits(rng.bits());
                limits.max_centripetal_mps2 = f64::from_bits(rng.bits());
            }
            9 => {
                let scale = f64::from_bits((rng.bits() % 1800 + 100) << 52);
                from.vx_mps *= scale;
                from.vy_mps *= scale;
                desired.vx_mps *= scale;
                desired.vy_mps *= scale;
                limits.max_speed_mps *= scale;
                limits.max_acceleration_mps2 *= scale;
                limits.max_centripetal_mps2 *= scale;
            }
            10 => {
                desired.vx_mps = -from.vx_mps + 1e-12 * rng.signed();
                desired.vy_mps = -from.vy_mps + 1e-12 * rng.signed();
            }
            _ => {
                limits.max_centripetal_mps2 = limits.max_acceleration_mps2;
                desired.vx_mps = from.vx_mps;
                desired.vy_mps = from.vy_mps;
            }
        }
        check(from, desired, dt, limits, index);
    }
}
