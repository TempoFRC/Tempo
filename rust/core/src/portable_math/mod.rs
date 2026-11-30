//! Correctly rounded sin, cos, atan2, hypot and acos: the same bits on
//! every target.
//!
//! Headings, swept outlines and follower commands are built from these, and
//! a one-ULP difference in one result can move a route or a command. The
//! platform libm differs by target. On the roboRIO, NI Linux RT ships glibc
//! 2.24, whose sin, cos and atan2 round correctly. The glibc of x86-64
//! hosts and of the SystemCore (2.36 and later) misrounds about one argument
//! in 400 to 900 by one ULP: over the distinct arguments of the leg-start
//! corpus (1.40e6 atan2, 4.7e5 sincos, 2026-10-04) it misrounded 1639 atan2
//! and 1240 sincos results, and the roboRIO's commands differed from
//! x86-64's in every corpus cell whose headings turn. The wasm32 build links
//! Rust's libm port, which differs from both.
//!
//! A correctly rounded result is unique, so these return the same bits on
//! every target and match any other correctly rounded implementation. They
//! are ported from CORE-MATH (<https://core-math.gitlabpages.inria.fr/>,
//! MIT license, rust/core/LICENSES/core-math.txt); each submodule names its
//! source file and authors.
//!
//! Every fused multiply-add rounds once: it is the FMA instruction on
//! aarch64 and on x86-64 built with FMA, and a software routine in `fma`
//! everywhere else, so no platform `fma` (glibc, the UCRT, Apple's libm)
//! takes part. Where a step needs only a product's rounding error, or a
//! product plus a term it cancels exactly, targets without the instruction
//! take Dekker's exact product instead, which gives the same bits for less
//! work. `sqrt`, also used, is correctly rounded by IEEE 754 on every
//! target.
//!
//! Arguments are taken in the default rounding mode, round to nearest.

mod acos;
mod atan2;
mod fma;
mod hypot;
mod sin_cos;

pub use acos::acos;
pub use atan2::atan2;
pub use hypot::hypot;
pub use sin_cos::{cos, sin, sin_cos};

/// `(a * b, the product's rounding error)`, both exact: their sum is the
/// product
#[inline]
pub(crate) fn two_product(a: f64, b: f64) -> (f64, f64) {
    let p = a * b;
    (p, fma::prod_err(a, b, p))
}

/// the functions in method form, named after the `f64` methods with a `_p`
/// suffix: `heading.sin_cos_p()`
pub trait PortableMath {
    /// [`sin`]
    fn sin_p(self) -> f64;
    /// [`cos`]
    fn cos_p(self) -> f64;
    /// [`sin_cos`]
    fn sin_cos_p(self) -> (f64, f64);
    /// [`atan2`] of `self / x`
    fn atan2_p(self, x: f64) -> f64;
    /// [`hypot`]
    fn hypot_p(self, other: f64) -> f64;
    /// [`acos`]
    fn acos_p(self) -> f64;
}

impl PortableMath for f64 {
    #[inline]
    fn sin_p(self) -> f64 {
        sin(self)
    }

    #[inline]
    fn cos_p(self) -> f64 {
        cos(self)
    }

    #[inline]
    fn sin_cos_p(self) -> (f64, f64) {
        sin_cos(self)
    }

    #[inline]
    fn atan2_p(self, x: f64) -> f64 {
        atan2(self, x)
    }

    #[inline]
    fn hypot_p(self, other: f64) -> f64 {
        hypot(self, other)
    }

    #[inline]
    fn acos_p(self) -> f64 {
        acos(self)
    }
}

/// x + y as (sum, error), exact when |x| >= |y| or x is zero
#[inline]
fn fast_two_sum(x: f64, y: f64) -> (f64, f64) {
    let s = x + y;
    let z = s - x;
    (s, y - z)
}

/// x + y as (sum, error), exact for any x and y
#[inline]
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let s = a + b;
    let a_prime = s - b;
    let b_prime = s - a_prime;
    (s, (a - a_prime) + (b - b_prime))
}

/// (xh + xl) + (yh + yl) as (high, low)
#[inline]
fn fast_sum(xh: f64, xl: f64, yh: f64, yl: f64) -> (f64, f64) {
    let (sh, sl) = fast_two_sum(xh, yh);
    (sh, (xl + yl) + sl)
}

/// (xh + xl) (ch + cl) as (high, low)
#[inline]
fn mul_dd(xh: f64, xl: f64, ch: f64, cl: f64) -> (f64, f64) {
    let hi = xh * ch;
    (hi, (xh * cl + xl * ch) + fma::prod_err(xh, ch, hi))
}

/// x rounded to the nearest integer, ties to even, for 0 <= x < 2^51
#[inline]
fn round_even(x: f64) -> f64 {
    const MAGIC: f64 = 6755399441055744.0; // 1.5 2^52
    (x + MAGIC) - MAGIC
}

#[cfg(test)]
mod tests {
    use super::*;

    // Correctly rounded results, from CORE-MATH's C sources and from MPFR at
    // 400 bits, which agree on every row. The first three SIN_COS rows and
    // the first two ATAN2 rows are leg-start corpus arguments that glibc
    // 2.36 and later on x86-64 rounds to the neighboring double and the
    // roboRIO's glibc 2.24 rounds as here. The first two HYPOT rows are
    // corpus arguments that glibc built for FMA (aarch64, x86-64-v3) rounds
    // to the neighboring double. The other rows are hard cases from
    // CORE-MATH's worst-case lists and the edges of each path.

    /// (x, sin x, cos x)
    const SIN_COS: [(u64, u64, u64); 16] = [
        (0x400fdc6dc3182744, 0xbfe7d9cabc00dcd2, 0xbfe555845fd2374f),
        (0x4010e553d1066624, 0xbfec42170e6bdd2b, 0xbfde081f3b004df5),
        (0xc0010bea325300e1, 0xbfeb1c9ed7b0d698, 0xbfe0ffa0549099b1),
        (0x400005023d32fee5, 0x3fed109ad145c88f, 0xbfdac6909aedad7b),
        (0x4814a067fadb1d0f, 0x3fe87e75ff82a439, 0x3fe497a3baaab5fa),
        (0x79e9b96164607eb9, 0x3fea8e054b2cfb65, 0xbfe1db30a9ddeacd),
        (0x3e8c6039eb59ea1f, 0x3e8c6039eb59e9e3, 0x3fefffffffffff37),
        (0x3f30009effd4beda, 0x3f30009efd29c4ac, 0x3fefffffeffec1fc),
        (0x71e0536e14e14755, 0xbfeda7b484381ad7, 0xbfd80c41f4a044e5),
        (0x617f321ffd809901, 0xbfdba1b193fddb4a, 0xbfecdd271b2af9b9),
        (0x502c468a3d9f85f1, 0x3feec36f847ab33f, 0xbfd19e9993387d0f),
        (0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
        (0x8000000000000000, 0x8000000000000000, 0x3ff0000000000000),
        (0x0000000000000001, 0x0000000000000001, 0x3ff0000000000000),
        (0x3ff921fb54442d18, 0x3ff0000000000000, 0x3c91a62633145c07),
        (0x400921fb54442d18, 0x3ca1a62633145c07, 0xbff0000000000000),
    ];

    /// (y, x, atan2(y, x))
    const ATAN2: [(u64, u64, u64); 11] = [
        (0x3ff7c6f70216fc38, 0x4024299645032b20, 0x3fc2bbccac47ae41),
        (0xc0038ce63024c5f3, 0x3febdb1ab31d21e3, 0xbff3a85bf9f59da7),
        (0x433ca90d221f57f3, 0x43417955601ce37d, 0x3fe5fad6f0dd8698),
        (0x43457ae1493a77df, 0x433cc846487b79cf, 0x3fef60494137ea40),
        (0x434146eac189877d, 0x433d29b1ed7cd80e, 0x3febd5785e12d557),
        (0x0000000000000000, 0x8000000000000000, 0x400921fb54442d18),
        (0x8000000000000000, 0x8000000000000000, 0xc00921fb54442d18),
        (0x7ff0000000000000, 0xfff0000000000000, 0x4002d97c7f3321d2),
        (0x4000000000000000, 0x7ff0000000000000, 0x0000000000000000),
        (0x3ff0000000000000, 0x0000000000000000, 0x3ff921fb54442d18),
        (0xbff0000000000000, 0xbff0000000000000, 0xc002d97c7f3321d2),
    ];

    /// (x, y, hypot(x, y))
    const HYPOT: [(u64, u64, u64); 9] = [
        (0xbfaf269a9d53a958, 0xbfb54243e0f42c04, 0x3fba5a9db05162bf),
        (0xbfa19e17496d0320, 0xbfbd666bcf1dd5c0, 0x3fbeb0fcadc93584),
        (0x000e779e1bd4ad3f, 0x0006d568c1f6fbab, 0x0010000000000000),
        (0x3fed6fbfa25ddeeb, 0x3f3e40b2f2709505, 0x3fed6fbfe08cc195),
        (0x3fe75691ab6ddaea, 0x3e8b464c3fae4e37, 0x3fe75691ab6ddbe9),
        (0x4008000000000000, 0x4010000000000000, 0x4014000000000000),
        (0x7fe0000000000000, 0x7fe0000000000000, 0x7fe6a09e667f3bcd),
        (0x7fefffffffffffff, 0x7fefffffffffffff, 0x7ff0000000000000),
        (0x7ff0000000000000, 0x7ff8000000000000, 0x7ff0000000000000),
    ];

    /// (x, acos x)
    const ACOS: [(u64, u64); 9] = [
        (0x3feffffffffffdc0, 0x3e98000000000024),
        (0x3d38cb9676733ae9, 0x3ff921fb54442b8c),
        (0x3e6567b00a8d3130, 0x3ff921fb49905513),
        (0xbd1b2e59d9ccebab, 0x3ff921fb54442d85),
        (0x3fe0000000000000, 0x3ff0c152382d7366),
        (0x3ff0000000000000, 0x0000000000000000),
        (0xbff0000000000000, 0x400921fb54442d18),
        (0x0000000000000000, 0x3ff921fb54442d18),
        (0x8000000000000000, 0x3ff921fb54442d18),
    ];

    #[test]
    fn sin_and_cos_round_correctly() {
        for (x, want_sin, want_cos) in SIN_COS {
            let x = f64::from_bits(x);
            assert_eq!(sin(x).to_bits(), want_sin, "sin({x:e})");
            assert_eq!(cos(x).to_bits(), want_cos, "cos({x:e})");
            let (s, c) = x.sin_cos_p();
            assert_eq!(
                (s.to_bits(), c.to_bits()),
                (want_sin, want_cos),
                "sin_cos({x:e})"
            );
        }
    }

    #[test]
    fn atan2_rounds_correctly() {
        for (y, x, want) in ATAN2 {
            let (y, x) = (f64::from_bits(y), f64::from_bits(x));
            assert_eq!(atan2(y, x).to_bits(), want, "atan2({y:e}, {x:e})");
            assert_eq!(y.atan2_p(x).to_bits(), want, "atan2_p({y:e}, {x:e})");
        }
    }

    #[test]
    fn hypot_rounds_correctly() {
        for (x, y, want) in HYPOT {
            let (x, y) = (f64::from_bits(x), f64::from_bits(y));
            assert_eq!(hypot(x, y).to_bits(), want, "hypot({x:e}, {y:e})");
            assert_eq!(y.hypot_p(x).to_bits(), want, "hypot_p({y:e}, {x:e})");
        }
    }

    #[test]
    fn acos_rounds_correctly() {
        for (x, want) in ACOS {
            let x = f64::from_bits(x);
            assert_eq!(acos(x).to_bits(), want, "acos({x:e})");
            assert_eq!(x.acos_p().to_bits(), want, "acos_p({x:e})");
        }
    }

    #[test]
    fn nan_and_out_of_domain_arguments_give_nan() {
        assert!(sin(f64::NAN).is_nan() && sin(f64::INFINITY).is_nan());
        assert!(cos(f64::NAN).is_nan() && cos(f64::NEG_INFINITY).is_nan());
        let (s, c) = sin_cos(f64::INFINITY);
        assert!(s.is_nan() && c.is_nan());
        assert!(atan2(f64::NAN, 1.0).is_nan() && atan2(1.0, f64::NAN).is_nan());
        assert!(hypot(f64::NAN, 1.0).is_nan());
        assert_eq!(hypot(f64::NEG_INFINITY, 1.0), f64::INFINITY);
        assert!(acos(1.5).is_nan() && acos(f64::NAN).is_nan());
    }

    #[test]
    fn sin_cos_returns_what_sin_and_cos_return() {
        for i in -20_000..=20_000 {
            for x in [
                f64::from(i) * 5.0e-4 + f64::from(i % 7) * 1.0e-9,
                f64::from(i) * 1.0e6 + 0.25,
            ] {
                let (s, c) = sin_cos(x);
                assert_eq!(s.to_bits(), sin(x).to_bits(), "sin({x:e})");
                assert_eq!(c.to_bits(), cos(x).to_bits(), "cos({x:e})");
            }
        }
    }

    #[test]
    fn software_fma_rounds_as_mul_add_does() {
        let mut state = 0x2545_f491_4f6c_dd1du64;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        };
        let mut value = |low: i32, high: i32| {
            let r = next();
            let exponent = low + (r % (high - low + 1) as u64) as i32;
            let mantissa = 1.0 + (next() >> 11) as f64 / (1u64 << 53) as f64;
            let sign = if r & (1 << 40) == 0 { 1.0 } else { -1.0 };
            sign * mantissa * 2f64.powi(exponent)
        };
        for i in 0..300_000 {
            let (a, b, c) = match i % 6 {
                0 => {
                    let (a, b) = (value(-30, 30), value(-30, 30));
                    (a, b, -(a * b))
                }
                1 => {
                    let (a, b) = (value(-30, 30), value(-30, 30));
                    (a, b, -(a * b) * (1.0 + 1e-12))
                }
                2 => (value(-30, 30), value(-30, 30), value(-90, 30)),
                3 => (value(-1074, 1023), value(-1074, 1023), value(-1074, 1023)),
                4 => (value(-540, -500), value(-540, -500), value(-1074, -1000)),
                _ => (value(480, 520), value(480, 520), value(1000, 1023)),
            };
            let want = a.mul_add(b, c);
            let got = fma::fma_soft(a, b, c);
            assert!(
                got.to_bits() == want.to_bits() || (got.is_nan() && want.is_nan()),
                "fma({a:e}, {b:e}, {c:e})"
            );
        }
        for (a, b, c) in [
            (0.0, 3.0, -0.0),
            (-0.0, 3.0, 0.0),
            (1e300, 1e10, -1.0),
            (f64::INFINITY, 2.0, 1.0),
            (f64::INFINITY, 0.0, 1.0),
            (1e300, 1e300, f64::NEG_INFINITY),
            (2.0, f64::NAN, 1.0),
            (5e-324, 0.5, 0.0),
        ] {
            let want = a.mul_add(b, c);
            let got = fma::fma_soft(a, b, c);
            assert!(
                got.to_bits() == want.to_bits() || (got.is_nan() && want.is_nan()),
                "fma({a:e}, {b:e}, {c:e})"
            );
        }
    }
}
