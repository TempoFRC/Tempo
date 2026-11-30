// Correctly rounded sin and cos, ported from CORE-MATH:
// src/binary64/sin/sin.c, Copyright (c) 2022-2026 Paul Zimmermann and
// Tom Hubrecht and Alexei Sibidanov, and the accurate path of
// src/binary64/cos/cos.c, Copyright (c) 2022-2025 Paul Zimmermann and
// Tom Hubrecht. MIT license; see rust/core/LICENSES/core-math.txt.
//
// cos runs sin.c's fast paths at |x| + pi/2, an exact shift of the table
// index (2^13 steps of pi/2^14, or 2^13 of 2^-15 turns) with the same
// reduced argument. This is Tempo's extension: sin.c's fast path evaluated
// at index j+2^13. Upstream's error bound covers sin's path, and the bound's
// terms do not depend on the table index, so it carries over. The extension
// is verified empirically: it agreed with MPFR on 2.25e8 arguments within
// 8 ulps of odd multiples of pi/2 and with CORE-MATH's cos on its 1.09e6
// hard cases (cos.wc). When the rounding test fails, cos.c's accurate path
// decides.

use super::fma::{fma, prod_err};
use super::{fast_sum, mul_dd, round_even};
use std::f64::consts::TAU;

/// (-1)^sbit * r / 2^128 rounded to a double, for r nonzero and its
/// result not subnormal (sin.c `u128_tod`)
fn u128_to_f64(r: u128, sbit: u64) -> f64 {
    let h = (r >> 64) as u64;
    let l = r as u64;
    let sh = if h != 0 {
        u64::from(h.leading_zeros())
    } else {
        64 + u64::from(l.leading_zeros())
    };
    let h = (r >> (75 - sh)) as u64; // the upper 53 nonzero bits
    let rbit = (r >> (74 - sh)) & 1;
    let sgn: f64 = if sbit == 0 {
        1.1102230246251565e-16 // 0x1p-53
    } else {
        -1.1102230246251565e-16
    };
    let v = f64::from_bits(sgn.to_bits() - (sh << 52)); // scaled by 2^-sh
    let a = h as f64 * v;
    let b = a * if rbit != 0 {
        1.1102230246251565e-16 // 0x1p-53
    } else {
        5.551115123125783e-17 // 0x1p-54
    };
    a + b
}

/// the upper 128 bits of the 256-bit product a * b, less the dropped
/// low-by-low term
#[inline]
fn mh_uu(a: u128, b: u128) -> u128 {
    let (ah, al) = (a >> 64, a & u128::from(u64::MAX));
    let (bh, bl) = (b >> 64, b & u128::from(u64::MAX));
    let ahbh = ah * bh;
    let ahbl = ah * bl;
    let albh = al * bh;
    ahbh.wrapping_add((ahbl >> 64).wrapping_add(albh >> 64))
}

/// sin(2 pi r) over 2^128 for 0 <= r < 2^-14, from u = r, u2 = r^2,
/// u2h = floor(u2/2^64) and u4 = r^4 over 2^128 (fixed point)
#[inline]
fn eval_ps(u: u128, u2: u128, u2h: u128, u4: u128) -> u128 {
    let sh = PS[2].wrapping_sub(PS[3].wrapping_mul(u2h));
    let sh = mh_uu(sh, u4);
    let s = mh_uu(PS[1], u2);
    let s = PS[0].wrapping_sub(s).wrapping_add(sh);
    mh_uu(s, u)
}

/// cos(2 pi r) over 2^128 for 0 <= r < 2^-14 (fixed point)
#[inline]
fn eval_pc(u2: u128, u2h: u128, u4: u128) -> u128 {
    let sh = PC[3].wrapping_sub(u2h.wrapping_mul(PC[4]));
    let sh = PC[2].wrapping_sub(mh_uu(sh, u2));
    let s = mh_uu(PC[1], u2);
    PC[0].wrapping_sub(s).wrapping_add(mh_uu(sh, u4))
}

/// for |x| >= 2^31: (j, r) with x/(2pi) mod 1 = j/2^15 + r + s,
/// -2^-16 <= r < 2^-16 and 0 <= s < 2^-67.988
fn reduce_large(x: f64) -> (u64, f64) {
    let bits = x.to_bits();
    let e = ((bits >> 52) & 0x7ff) as i32; // 1054 <= e <= 2046
    let m = (1u64 << 52) | (bits & 0xf_ffff_ffff_ffff);
    let i = ((e - 1011) / 64) as usize;
    let f = ((e - 1011) & 0x3f) as u32;
    let (v0, v1) = if f == 0 {
        (T[i], T[i + 1])
    } else {
        (
            (T[i] << f) | (T[i + 1] >> (64 - f)),
            (T[i + 1] << f) | (T[i + 2] >> (64 - f)),
        )
    };
    let u = u128::from(v1) | (u128::from(v0) << 64);
    let u = u128::from(m).wrapping_mul(u);
    // round r to nearest: 2^112 + 2^59 + 2^52
    let u = u.wrapping_add((1u128 << 112) + 0x0810_0000_0000_0000);
    let t = ((u << 15) >> 75) as f64;
    let r = t * 3.3881317890172014e-21 - 1.52587890625e-05; // 0x1p-68, 0x1p-16
    ((u >> 113) as u64, r)
}

/// for the accurate path: (k, r, neg) with x/(2pi) mod 1 = k/2^13 +
/// r/2^128 + eps, |r/2^128| <= 2^-14, 0 <= eps < 2^-127.999, and neg set
/// when r stands for a negative value
fn reduce_large_acc(x: f64) -> (u64, u128, bool) {
    let bits = x.to_bits();
    let e = ((bits >> 52) & 0x7ff) as i32;
    let m = (1u64 << 52) | (bits & 0xf_ffff_ffff_ffff);
    let i = -1 + (e - 947) / 64;
    let f = ((e - 1011) & 0x3f) as u32;
    let mut v0 = if i >= 0 { T[i as usize] } else { 0 };
    let mut v1 = T[(i + 1) as usize];
    let mut v2 = T[(i + 2) as usize];
    if f != 0 {
        v0 = (v0 << f) | (v1 >> (64 - f));
        v1 = (v1 << f) | (v2 >> (64 - f));
        v2 = (v2 << f) | (T[(i + 3) as usize] >> (64 - f));
    }
    let u = u128::from(v1) | (u128::from(v0) << 64);
    let u = u128::from(m).wrapping_mul(u);
    let v = u128::from(m) * u128::from(v2);
    let u = u.wrapping_add(v >> 64);
    let mut k = (u >> (128 - 13)) as u64;
    let mask: u128 = (0x7_ffff_ffff_ffffu128 << 64) | u128::from(u64::MAX);
    let mut u = u & mask; // the leading 13 bits dropped
    let neg = (u >> 114) != 0;
    if neg {
        k = (k + 1) & ((1 << 13) - 1);
        u = mask + 1 - u;
    }
    (k, u, neg)
}

/// sin(x) for |x| >= 2^-16 to 2^-128 absolute (sin.c `sin_large_accurate`)
#[cold]
#[inline(never)]
fn sin_large_accurate(x: f64) -> f64 {
    crate::pathfinding::plan_probe::count(crate::pathfinding::plan_probe::SIN_COS_ACCURATE, 1);
    let (k, r, neg) = reduce_large_acc(x);
    // 2 pi / 2^3 over 2^128
    const TWOPI: u128 = 0xc90fdaa22168c234_c4c6628b80dc1cd1;
    let r = mh_uu(TWOPI, r << 3);
    let u2 = mh_uu(r, r);
    let u4 = mh_uu(u2, u2);
    let u2h = u2 >> 64;
    let mut sbit = u64::from(x <= 0.0) ^ (k >> 12);
    let i1 = ((k >> 6) & 0x3f) as usize;
    let i2 = (k & 0x3f) as usize;
    let s1 = if i1 <= 32 { S1U[i1] } else { S1U[64 - i1] };
    let c1 = if i1 <= 32 { S1U[32 - i1] } else { S1U[i1 - 32] };
    let s1u = mh_uu(s1, C2U[i2]);
    let t = mh_uu(c1, S2U[i2]);
    let s1u = if i1 < 32 {
        s1u.wrapping_add(t)
    } else {
        s1u.wrapping_sub(t)
    };
    let c1u = mh_uu(c1, C2U[i2]);
    let t = mh_uu(s1, S2U[i2]);
    let c1u = if i1 < 32 {
        c1u.wrapping_sub(t)
    } else {
        c1u.wrapping_add(t)
    };
    let sr = eval_ps(r, u2, u2h, u4);
    let cr = eval_pc(u2, u2h, u4);
    let mut s1u = mh_uu(s1u, cr);
    let c1u = mh_uu(c1u, sr);
    if (i1 < 32) ^ neg {
        s1u = s1u.wrapping_add(c1u);
    } else if s1u < c1u {
        s1u = c1u - s1u;
        sbit ^= 1;
    } else {
        s1u -= c1u;
    }
    u128_to_f64(s1u, sbit)
}

/// sin(x) for |x| < 2^-16 to a relative 2^-112.743 (sin.c
/// `sin_small_accurate`)
#[cold]
#[inline(never)]
fn sin_small_accurate(x: f64) -> f64 {
    crate::pathfinding::plan_probe::count(crate::pathfinding::plan_probe::SIN_COS_ACCURATE, 1);
    const C3H: f64 = -0.16666666666666666; // -0x1.5555555555555p-3
    const C3L: f64 = -9.251854266180608e-18; // -0x1.55554b00de7e8p-57
    const C5: f64 = 0.00833333333327091; // 0x1.111111110848p-7
    let x2h = x * x;
    let x2l = prod_err(x, x, x2h);
    let h = C5 * x2h;
    let h = h + C3L;
    let (h, l) = super::fast_two_sum(C3H, h);
    let (h, l) = mul_dd(h, l, x2h, x2l);
    let (h, l) = mul_dd(h, l, x, 0.0);
    let (h, t) = super::fast_two_sum(x, h);
    h + (l + t)
}

/// the reduced argument for |x| < 2^31: x = j pi/2^14 + r, |r| < 2^-13.339
#[inline]
fn reduce_moderate(ax: f64) -> (f64, f64, i64) {
    const INVPI: f64 = 5215.189175235227; // 0x1.45f306dc9c883p+12, 2^14/pi
    const PIH: f64 = -0.00019174759848570515; // -0x1.921fb54442d18p-13
    const PIL: f64 = -7.474650873702107e-21; // -0x1.1a62633145c07p-67
    let k = round_even(INVPI * ax);
    // ax + k PIH with one rounding: ax + p is exact (Sterbenz, or p = 0)
    let p = k * PIH;
    let rh = (ax + p) + prod_err(k, PIH, p);
    let rl = k * PIL;
    let r = rh + rl;
    (r, r * r, k as i64)
}

/// sin(j pi/2^14 + r) with sign bit sbit, when its rounding is certain
/// (the fast path of sin.c `cr_sin_moderate`)
#[inline]
fn moderate_value(r: f64, r2: f64, j: i64, sbit: u64) -> Option<f64> {
    let sbit = sbit ^ ((j >> 14) & 1) as u64;
    let i1 = ((j >> 7) & 0x7f) as usize;
    let i2 = (j & 0x7f) as usize;
    let (sh, ch) = table_sin_cos(i1, i2);
    let poly_s = r * (1.0 - 0.16666666659950335 * r2); // 0x1.55555553068fp-3
    let poly_c = r2 * (-0.5 + 0.041666666655141404 * r2); // 0x1.55555553bfd3p-5
    let (fh, fl) = (sh.0, sh.1 + sh.0 * poly_c + ch * poly_s);
    const EPS: f64 = 1.0122043719688889e-19; // 0x1.dep-64
    const EPS2: f64 = 2.0244087439377778e-19; // 0x1.dep-63
    let sgn = if sbit == 0 { 1.0 } else { -1.0 };
    let fh = sgn * fh;
    let fl = sgn * fl - EPS;
    let lb = fh + fl;
    let ub = fh + (fl + EPS2);
    if ub == lb {
        Some(lb)
    } else {
        None
    }
}

/// sin(j/2^15 turns + r turns) with sign bit sbit, when its rounding is
/// certain (the fast path of sin.c `cr_sin_large`)
#[inline]
fn large_value(r: f64, r2: f64, j: u64, sbit: u64) -> Option<f64> {
    let sbit = sbit ^ (j >> 14);
    let i1 = ((j >> 7) & 0x7f) as usize;
    let i2 = (j & 0x7f) as usize;
    let (sh, ch) = table_sin_cos(i1, i2);
    // 0x1.921fb54442d18p2, 0x1.4abbcdb6b26d1p5
    let poly_s = r * (TAU - 41.341700961418276 * r2);
    // 0x1.3bd3cc9be45dep4, 0x1.03c1eee483083p6
    let poly_c = r2 * (-19.739208802178716 + 64.93938786554104 * r2);
    let (fh, fl) = (sh.0, sh.1 + sh.0 * poly_c + ch * poly_s);
    let sgn = if sbit == 0 { 1.0 } else { -1.0 };
    let fh = sgn * fh;
    let fl = sgn * fl;
    const EPS: f64 = 1.088437337221776e-19; // 0x1.01p-63
    let lb = fh + (fl - EPS);
    let ub = fh + (fl + EPS);
    if lb == ub {
        Some(lb)
    } else {
        None
    }
}

/// sin(a1 + a2) as a double-double and cos(a1 + a2) as a double, for
/// a1 = i1 pi/2^7 and a2 = i2 pi/2^14
#[inline]
fn table_sin_cos(i1: usize, i2: usize) -> ((f64, f64), f64) {
    let u1 = &U1[i1];
    let u2 = &U2[i2];
    let f = f64::from_bits;
    let (s1h, s1l) = mul_dd(f(u1[0]), f(u1[1]), f(u2[2]), f(u2[3]));
    let (s2h, s2l) = mul_dd(f(u2[0]), f(u2[1]), f(u1[2]), f(u1[3]));
    let s = fast_sum(s1h, s1l, s2h, s2l);
    let c = f(u1[2]) * f(u2[2]) - f(u1[0]) * f(u2[0]);
    (s, c)
}

/// the sine of `x` radians, correctly rounded
pub fn sin(x: f64) -> f64 {
    crate::pathfinding::plan_probe::count(crate::pathfinding::plan_probe::TRIG_CALLS, 1);
    let bits = x.to_bits();
    let au = bits << 1;
    if au <= 0x7cae_26e8_9224_7dec {
        // |x| <= 0x1.7137449123ef6p-26: sin(x) = x - x^3/6 rounds as
        // x - x 2^-54 does
        if au == 0 {
            return x;
        }
        return fma(x, -5.551115123125783e-17, x); // -0x1p-54
    }
    let e = (bits >> 52) & 0x7ff;
    let ax = x.abs();
    if e < 1054 {
        // |x| < 2^31
        let (r, r2, j) = reduce_moderate(ax);
        if let Some(v) = moderate_value(r, r2, j, bits >> 63) {
            return v;
        }
        if ax < 1.52587890625e-05 {
            // 2^-16
            return sin_small_accurate(x);
        }
        return sin_large_accurate(x);
    }
    if e == 0x7ff {
        // NaN for an infinity, and a NaN argument passed through
        return if x.is_nan() { x + x } else { f64::NAN };
    }
    let (j, r) = reduce_large(ax);
    if let Some(v) = large_value(r, r * r, j, u64::from(x <= 0.0)) {
        return v;
    }
    sin_large_accurate(x)
}

/// the cosine of `x` radians, correctly rounded
pub fn cos(x: f64) -> f64 {
    crate::pathfinding::plan_probe::count(crate::pathfinding::plan_probe::TRIG_CALLS, 1);
    let bits = x.to_bits();
    let e = (bits >> 52) & 0x7ff;
    if e == 0x7ff {
        if bits << 1 == 0x7ff << 53 {
            return f64::NAN;
        }
        return x + x;
    }
    let abits = bits & 0x7fff_ffff_ffff_ffff;
    if abits <= 0x3e46_a09e_667f_3bcc {
        // |x| <= 0x1.6a09e667f3bccp-27: 1 - x^2/2 rounds to 1, as
        // 1 - |x| 2^-28 does
        return fma(f64::from_bits(abits), -3.725290298461914e-09, 1.0); // 0x1p-28
    }
    let ax = f64::from_bits(abits);
    if e < 1054 {
        let (r, r2, j) = reduce_moderate(ax);
        if let Some(v) = moderate_value(r, r2, j + (1 << 13), 0) {
            return v;
        }
        return cos_accurate(ax);
    }
    let (j, r) = reduce_large(ax);
    if let Some(v) = large_value(r, r * r, (j + (1 << 13)) & 0x7fff, 0) {
        return v;
    }
    cos_accurate(ax)
}

/// `(sin x, cos x)`, each correctly rounded, from one argument reduction
pub fn sin_cos(x: f64) -> (f64, f64) {
    crate::pathfinding::plan_probe::count(crate::pathfinding::plan_probe::TRIG_CALLS, 1);
    let bits = x.to_bits();
    let e = (bits >> 52) & 0x7ff;
    if e == 0x7ff || bits << 1 <= 0x7cae_26e8_9224_7dec {
        return (sin(x), cos(x));
    }
    let ax = x.abs();
    if e < 1054 {
        let (r, r2, j) = reduce_moderate(ax);
        let s = moderate_value(r, r2, j, bits >> 63).unwrap_or_else(|| {
            if ax < 1.52587890625e-05 {
                sin_small_accurate(x)
            } else {
                sin_large_accurate(x)
            }
        });
        let c = if ax <= 1.0536712127723507e-08 {
            // 0x1.6a09e667f3bccp-27
            cos(x)
        } else {
            moderate_value(r, r2, j + (1 << 13), 0).unwrap_or_else(|| cos_accurate(ax))
        };
        return (s, c);
    }
    let (j, r) = reduce_large(ax);
    let r2 = r * r;
    let s = large_value(r, r2, j, u64::from(x <= 0.0)).unwrap_or_else(|| sin_large_accurate(x));
    let c = large_value(r, r2, (j + (1 << 13)) & 0x7fff, 0).unwrap_or_else(|| cos_accurate(ax));
    (s, c)
}

// cos.c accurate path: 128-bit floating point "dint" arithmetic

/// (-1)^sgn (hi/2^64 + lo/2^128) 2^ex, hi's top bit set unless zero
#[derive(Clone, Copy)]
struct Dint {
    hi: u64,
    lo: u64,
    ex: i64,
    sgn: u64,
}

impl Dint {
    const fn new(hi: u64, lo: u64, ex: i64, sgn: u64) -> Self {
        Dint { hi, lo, ex, sgn }
    }

    fn r(&self) -> u128 {
        (u128::from(self.hi) << 64) | u128::from(self.lo)
    }

    fn set_r(&mut self, r: u128) {
        self.hi = (r >> 64) as u64;
        self.lo = r as u64;
    }
}

const DINT_ZERO: Dint = Dint::new(0, 0, -1076, 0);
/// 2^-11
const DINT_MAGIC: Dint = Dint::new(0x8000_0000_0000_0000, 0, -10, 0);

/// -1, 0 or 1 as |a| <, = or > |b|
fn cmp_dint_abs(a: &Dint, b: &Dint) -> i32 {
    if a.hi == 0 {
        return if b.hi == 0 { 0 } else { -1 };
    }
    if b.hi == 0 {
        return 1;
    }
    match a.ex.cmp(&b.ex) {
        core::cmp::Ordering::Equal => a.r().cmp(&b.r()) as i32,
        other => other as i32,
    }
}

/// a + b, within 2 ulps of the 128-bit result
fn add_dint(a: &Dint, b: &Dint) -> Dint {
    if a.hi | a.lo == 0 {
        return *b;
    }
    let (a, b) = match cmp_dint_abs(a, b) {
        0 => {
            if a.sgn ^ b.sgn != 0 {
                return DINT_ZERO;
            }
            let mut r = *a;
            r.ex += 1;
            return r;
        }
        -1 => (b, a),
        _ => (a, b),
    };
    // |a| > |b|, so a.ex >= b.ex
    let big_a = a.r();
    let mut big_b = b.r();
    let k = (a.ex - b.ex) as u64;
    if k > 0 {
        big_b = if k < 128 { big_b >> k } else { 0 };
    }
    let mut rex = a.ex;
    let c = if a.sgn ^ b.sgn != 0 {
        let mut c = big_a - big_b;
        let ch = (c >> 64) as u64;
        let mut ex = if ch != 0 {
            u64::from(ch.leading_zeros())
        } else {
            64 + u64::from((c as u64).leading_zeros())
        };
        if ex > 0 {
            c = if k == 1 {
                (big_a << ex).wrapping_sub(b.r() << (ex - 1))
            } else {
                (big_a << ex).wrapping_sub(big_b << ex)
            };
            rex -= ex as i64;
            ex = u64::from(((c >> 64) as u64).leading_zeros());
        }
        rex -= ex as i64;
        c << ex
    } else {
        let c = big_a.wrapping_add(big_b);
        if c < big_a {
            rex += 1;
            (1u128 << 127) | (c >> 1)
        } else {
            c
        }
    };
    let mut r = Dint::new(0, 0, rex, a.sgn);
    r.set_r(c);
    r
}

/// a * b, within 6 ulps of the 128-bit result
fn mul_dint(a: &Dint, b: &Dint) -> Dint {
    let bh = u128::from(b.hi);
    let bl = u128::from(b.lo);
    let m1 = u128::from(a.hi) * bl;
    let m2 = u128::from(a.lo) * bh;
    let r = u128::from(a.hi) * bh + (m1 >> 64) + (m2 >> 64);
    let ex = (r >> 127) as u64;
    let mut out = Dint::new(0, 0, a.ex + b.ex + ex as i64 - 1, a.sgn ^ b.sgn);
    out.set_r(r << (1 - ex));
    out
}

/// a * b for b with a zero low word, within 2 ulps
fn mul_dint_21(a: &Dint, b: &Dint) -> Dint {
    let bh = u128::from(b.hi);
    let hi = u128::from(a.hi) * bh;
    let lo = u128::from(a.lo) * bh;
    let r = hi + (lo >> 64);
    let ex = (r >> 127) as u64;
    let mut out = Dint::new(0, 0, a.ex + b.ex + ex as i64 - 1, a.sgn ^ b.sgn);
    out.set_r(r << (1 - ex));
    out
}

/// a nonzero double as a dint, exactly
fn dint_from_f64(b: f64) -> Dint {
    let bits = b.to_bits();
    let e = ((bits >> 52) & 0x7ff) as i64;
    let m = (bits & (u64::MAX >> 12)) + if e != 0 { 1u64 << 52 } else { 0 };
    let e = e - 0x3fe;
    let t = m.leading_zeros();
    Dint::new(
        m << t,
        0,
        e - if t > 11 { i64::from(t) - 12 } else { 0 },
        u64::from(b < 0.0),
    )
}

/// round a in place to the subnormal grid when it lies there
fn subnormalize_dint(a: &mut Dint) {
    if a.ex > -1023 {
        return;
    }
    let ex = (-(1011 + a.ex)) as u32;
    let mut hi = a.hi >> ex;
    let md = (a.hi >> (ex - 1)) & 1;
    let lo = u64::from((a.hi & (u64::MAX >> ex)) != 0 || a.lo != 0);
    hi += if lo != 0 { md } else { hi & md };
    a.hi = hi << ex;
    a.lo = 0;
    if a.hi == 0 {
        a.ex += 1;
        a.hi = 1 << 63;
    }
}

/// a rounded to the nearest double
fn dint_to_f64(a: &mut Dint) -> f64 {
    subnormalize_dint(a);
    let mut r = f64::from_bits((a.hi >> 11) | (0x3ff << 52));
    let mut rd = 0.0;
    if (a.hi >> 10) & 1 != 0 {
        rd += 1.1102230246251565e-16; // 0x1p-53
    }
    if a.hi & 0x3ff != 0 || a.lo != 0 {
        rd += 5.551115123125783e-17; // 0x1p-54
    }
    if a.sgn != 0 {
        rd = -rd;
    }
    r = f64::from_bits(r.to_bits() | (a.sgn << 63));
    r += rd;
    let e;
    if a.ex > -1022 {
        if a.ex > 1024 {
            if a.ex == 1025 {
                r *= 2.0;
                e = f64::from_bits(0x7fe0_0000_0000_0000); // 0x1p+1023
            } else {
                r = f64::MAX;
                e = f64::MAX;
            }
        } else {
            e = f64::from_bits((((a.ex + 1022) & 0x7ff) as u64) << 52);
        }
    } else if a.ex < -1073 {
        if a.ex == -1074 {
            r *= 0.5;
            e = f64::from_bits(1); // 0x1p-1074
        } else {
            r = f64::from_bits(1);
            e = f64::from_bits(1);
        }
    } else {
        e = f64::from_bits(1u64 << (a.ex + 1073));
    }
    r * e
}

/// shift x left until hi's top bit is set (x nonzero)
fn normalize_dint(x: &mut Dint) {
    if x.hi != 0 {
        let cnt = x.hi.leading_zeros();
        if cnt != 0 {
            x.hi = (x.hi << cnt) | (x.lo >> (64 - cnt));
            x.lo <<= cnt;
        }
        x.ex -= i64::from(cnt);
    } else if x.lo != 0 {
        let cnt = x.lo.leading_zeros();
        x.hi = x.lo << cnt;
        x.lo = 0;
        x.ex -= 64 + i64::from(cnt);
    }
}

/// x/(2pi) mod 1, to a relative 2^-126.67, for x normalized
fn reduce_dint(x: &mut Dint) {
    let e = x.ex;
    if e <= 1 {
        // |x| < 2: multiply by T[0]/2^64 + T[1]/2^128
        let u = u128::from(x.hi) * u128::from(T_COS[1]);
        let tiny = u as u64;
        x.lo = (u >> 64) as u64;
        let u = u128::from(x.hi) * u128::from(T_COS[0]);
        x.lo = x.lo.wrapping_add(u as u64);
        x.hi = ((u >> 64) as u64) + u64::from(x.lo < u as u64);
        let before = x.ex;
        normalize_dint(x);
        let shift = before - x.ex;
        if shift != 0 {
            x.lo |= tiny >> (64 - shift);
        }
        return;
    }
    // 2 <= e <= 1024
    let i = if e < 127 {
        0
    } else {
        ((e - 127 + 64 - 1) / 64) as usize
    };
    let hi = u128::from(x.hi);
    let mut c = [0u64; 5];
    let u = hi * u128::from(T_COS[i + 3]);
    c[0] = u as u64;
    c[1] = (u >> 64) as u64;
    let u = hi * u128::from(T_COS[i + 2]);
    c[1] = c[1].wrapping_add(u as u64);
    c[2] = ((u >> 64) as u64) + u64::from(c[1] < u as u64);
    let u = hi * u128::from(T_COS[i + 1]);
    c[2] = c[2].wrapping_add(u as u64);
    c[3] = ((u >> 64) as u64) + u64::from(c[2] < u as u64);
    let u = hi * u128::from(T_COS[i]);
    c[3] = c[3].wrapping_add(u as u64);
    c[4] = ((u >> 64) as u64) + u64::from(c[3] < u as u64);
    let f = e - 64 * i as i64;
    let tiny;
    if f < 64 {
        let f = f as u32;
        x.hi = (c[4] << f) | (c[3] >> (64 - f));
        x.lo = (c[3] << f) | (c[2] >> (64 - f));
        tiny = (c[2] << f) | (c[1] >> (64 - f));
    } else if f == 64 {
        x.hi = c[3];
        x.lo = c[2];
        tiny = c[1];
    } else {
        // 65 <= f <= 127, only for e >= 65
        let g = (f - 64) as u32;
        let u = ((hi * u128::from(T_COS[i + 4])) >> 64) as u64;
        c[0] = c[0].wrapping_add(u);
        let carry = c[0] < u;
        c[1] = c[1].wrapping_add(u64::from(carry));
        c[2] += u64::from(carry && c[1] == 0);
        c[3] += u64::from(carry && c[1] == 0 && c[2] == 0);
        c[4] += u64::from(carry && c[1] == 0 && c[2] == 0 && c[3] == 0);
        x.hi = (c[3] << g) | (c[2] >> (64 - g));
        x.lo = (c[2] << g) | (c[1] >> (64 - g));
        tiny = (c[1] << g) | (c[0] >> (64 - g));
    }
    x.ex = 0;
    normalize_dint(x);
    if x.ex < 0 {
        x.lo |= tiny >> (64 + x.ex);
    }
}

/// i and x' with x = i/2^11 + x', 0 <= x' < 2^-11, for 0 <= x < 1 (exact)
fn reduce2_dint(x: &mut Dint) -> usize {
    if x.ex <= -11 {
        return 0;
    }
    let sh = (64 - 11 - x.ex) as u32;
    let i = (x.hi >> sh) as usize;
    x.hi &= (1u64 << sh) - 1;
    normalize_dint(x);
    i
}

/// sin(2 pi x) for 0 <= x < 2^-11, x2 approximating x^2
fn eval_ps_dint(x: &Dint, x2: &Dint) -> Dint {
    let y = mul_dint_21(x2, &PS_ACC[5]);
    let y = add_dint(&y, &PS_ACC[4]);
    let y = mul_dint(&y, x2);
    let y = add_dint(&y, &PS_ACC[3]);
    let y = mul_dint(&y, x2);
    let y = add_dint(&y, &PS_ACC[2]);
    let y = mul_dint(&y, x2);
    let y = add_dint(&y, &PS_ACC[1]);
    let y = mul_dint(&y, x2);
    let y = add_dint(&y, &PS_ACC[0]);
    mul_dint(&y, x)
}

/// cos(2 pi x) for 0 <= x < 2^-11, x2 approximating x^2
fn eval_pc_dint(x2: &Dint) -> Dint {
    let y = mul_dint_21(x2, &PC_ACC[5]);
    let y = add_dint(&y, &PC_ACC[4]);
    let y = mul_dint(&y, x2);
    let y = add_dint(&y, &PC_ACC[3]);
    let y = mul_dint(&y, x2);
    let y = add_dint(&y, &PC_ACC[2]);
    let y = mul_dint(&y, x2);
    let y = add_dint(&y, &PC_ACC[1]);
    let y = mul_dint(&y, x2);
    add_dint(&y, &PC_ACC[0])
}

/// cos(x) for x > 0x1.6a09e667f3bccp-27, to a relative 2^-122.65 and then
/// rounded (cos.c `cos_accurate`)
#[cold]
#[inline(never)]
fn cos_accurate(x: f64) -> f64 {
    crate::pathfinding::plan_probe::count(crate::pathfinding::plan_probe::SIN_COS_ACCURATE, 1);
    let mut xd = dint_from_f64(x);
    reduce_dint(&mut xd);
    let mut neg = false;
    let mut is_cos = true;
    let mut i = reduce2_dint(&mut xd);
    if i & 0x400 != 0 {
        // pi <= x < 2 pi: cos(x) = -cos(x - pi)
        neg = true;
        i &= 0x3ff;
    }
    if i & 0x200 != 0 {
        // pi/2 <= x < pi: cos(x) = -sin(x - pi/2)
        neg = !neg;
        is_cos = false;
        i &= 0x1ff;
    }
    if i & 0x100 != 0 {
        // pi/4 <= x < pi/2: cos(x) = sin(pi/2 - x)
        is_cos = !is_cos;
        xd.sgn = 1;
        xd = add_dint(&DINT_MAGIC, &xd);
        i = 0x1ff - i;
    }
    let x2 = mul_dint(&xd, &xd);
    let u = eval_pc_dint(&x2);
    let v = eval_ps_dint(&xd, &x2);
    let (u, v) = if !is_cos {
        (mul_dint(&S_ACC[i], &u), mul_dint(&C_ACC[i], &v))
    } else {
        let mut v = mul_dint(&S_ACC[i], &v);
        v.sgn = 1 - v.sgn;
        (mul_dint(&C_ACC[i], &u), v)
    };
    let mut u = add_dint(&u, &v);
    // the error is below 41 ulps of u.lo; arguments where that leaves the
    // rounding open are listed
    let err = 41u64;
    let lo0 = u.lo.wrapping_sub(err);
    let hi0 = u.hi.wrapping_sub(u64::from(lo0 > u.lo));
    let lo1 = u.lo.wrapping_add(err);
    let hi1 = u.hi.wrapping_add(u64::from(lo1 < u.lo));
    if (hi0 >> 10) != (hi1 >> 10) {
        const EXCEPTIONS: [[u64; 3]; 5] = [
            [0x3e88000000000009, 0x3fefffffffffff70, 0x370b56666666666c],
            [0x3e98000000000024, 0x3feffffffffffdc0, 0x376b56666666667e],
            [0x3ea8000000000090, 0x3feffffffffff700, 0x37cb5666666666c4],
            [0x3eb20000000000f3, 0x3fefffffffffebc0, 0x38037642666666fd],
            [0x3eb8000000000240, 0x3fefffffffffdc00, 0x382b5666666667dd],
        ];
        for exception in EXCEPTIONS {
            if x.to_bits() == exception[0] {
                return f64::from_bits(exception[1]) + f64::from_bits(exception[2]);
            }
        }
    }
    if neg {
        u.sgn = 1 - u.sgn;
    }
    dint_to_f64(&mut u)
}

/// 1/(2pi) rounded down, entry i scaled by 2^(64 i): 1/(2pi) ~ sum T[i]/2^(64 i)
/// (sin.c `_T`; entry 19 is zero, as C leaves it)
#[rustfmt::skip]
static T: [u64; 20] = [
    0x0000000000000000, 0x28be60db9391054a, 0x7f09d5f47d4d3770, 0x36d8a5664f10e410,
    0x7f9458eaf7aef158, 0x6dc91b8e909374b8, 0x01924bba82746487, 0x3f877ac72c4a69cf,
    0xba208d7d4baed121, 0x3a671c09ad17df90, 0x4e64758e60d4ce7d, 0x272117e2ef7e4a0e,
    0xc7fe25fff7816603, 0xfbcbc462d6829b47, 0xdb4d9fb3c9f2c26d, 0xd3d18fd9a797fa8b,
    0x5d49eeb1faf97c5e, 0xcf41ce7de294a4ba, 0x9afed7ec47e35742, 0x0000000000000000,
];

/// sin(x) on [0, 2^-11.348): degree 1, 3 and 5 coefficients over 2^128, degree 7
/// over 2^64, odd terms alternating in sign (sin.c `PS`)
#[rustfmt::skip]
static PS: [u128; 4] = [
    0xffffffffffffffff_ffffffffffffc396,
    0x2aaaaaaaaaaaaaaa_aaaaa9646e8f872e,
    0x0222222222222220_467b898367fb1249,
    0x0000000000000000_000d00d00bfff5ee,
];

/// cos(x) on [0, 2^-11.348): degree 0 to 6 coefficients over 2^128, degree 8
/// over 2^64, alternating in sign (sin.c `PC`)
#[rustfmt::skip]
static PC: [u128; 5] = [
    0xffffffffffffffff_ffffffffffffffff,
    0x7fffffffffffffff_fffffffffa998bf0,
    0x0aaaaaaaaaaaaaaa_aaa2caecc94962c7,
    0x005b05b05b05ac1a_642013bc289028b6,
    0x0000000000000000_0001a0193d9a550c,
];

/// sin and cos of j pi/2^7 as double-doubles: [sin hi, sin lo, cos hi, cos lo]
/// (sin.c `U1`)
#[rustfmt::skip]
static U1: [[u64; 4]; 128] = [
    [0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000],
    [0x3f992155f7a3667e, 0xbbfb1d63091a0130, 0x3feffd886084cd0d, 0xbc81354d4556e4cb],
    [0x3fa91f65f10dd814, 0xbc2912bd0d569a90, 0x3feff621e3796d7e, 0xbc6c57bc2e24aa15],
    [0x3fb2d52092ce19f6, 0xbc49a088a8bf6b2c, 0x3fefe9cdad01883a, 0x3c6521ecd0c67e35],
    [0x3fb917a6bc29b42c, 0xbc3e2718d26ed688, 0x3fefd88da3d12526, 0xbc887df6378811c7],
    [0x3fbf564e56a9730e, 0x3c4a2704729ae56d, 0x3fefc26470e19fd3, 0x3c81ec8668ecacee],
    [0x3fc2c8106e8e613a, 0x3c513000a89a11e0, 0x3fefa7557f08a517, 0xbc87a0a8ca13571f],
    [0x3fc5e214448b3fc6, 0x3c6531ff779ddac6, 0x3fef8764fa714ba9, 0x3c7ab256778ffcb6],
    [0x3fc8f8b83c69a60b, 0xbc626d19b9ff8d82, 0x3fef6297cff75cb0, 0x3c7562172a361fd3],
    [0x3fcc0b826a7e4f63, 0xbc1af1439e521935, 0x3fef38f3ac64e589, 0xbc7d7bafb51f72e6],
    [0x3fcf19f97b215f1b, 0xbc642deef11da2c4, 0x3fef0a7efb9230d7, 0x3c752c7adc6b4989],
    [0x3fd111d262b1f677, 0x3c7824c20ab7aa9a, 0x3feed740e7684963, 0x3c7e82c791f59cc2],
    [0x3fd294062ed59f06, 0xbc75d28da2c4612d, 0x3fee9f4156c62dda, 0x3c8760b1e2e3f81e],
    [0x3fd4135c94176601, 0x3c70c97c4afa2518, 0x3fee6288ec48e112, 0xbc616b56f2847754],
    [0x3fd58f9a75ab1fdd, 0xbc1efdc0d58cf620, 0x3fee212104f686e5, 0xbc8014c76c126527],
    [0x3fd7088530fa459f, 0xbc744b19e0864c5d, 0x3feddb13b6ccc23c, 0x3c883c37c6107db3],
    [0x3fd87de2a6aea963, 0xbc672cedd3d5a610, 0x3fed906bcf328d46, 0x3c7457e610231ac2],
    [0x3fd9ef7943a8ed8a, 0x3c66da81290bdbab, 0x3fed4134d14dc93a, 0xbc84ef5295d25af2],
    [0x3fdb5d1009e15cc0, 0x3c65b362cb974183, 0x3feced7af43cc773, 0xbc5e7b6bb5ab58ae],
    [0x3fdcc66e9931c45e, 0x3c56850e59c37f8f, 0x3fec954b213411f5, 0xbc52fb761e946603],
    [0x3fde2b5d3806f63b, 0x3c5e0d891d3c6841, 0x3fec38b2f180bdb1, 0xbc76e0b1757c8d07],
    [0x3fdf8ba4dbf89aba, 0xbc32ec1fc1b776b8, 0x3febd7c0ac6f952a, 0xbc8825a732ac700a],
    [0x3fe073879922ffee, 0xbc8a5a014347406c, 0x3feb728345196e3e, 0xbc8bc69f324e6d61],
    [0x3fe11eb3541b4b23, 0xbc8ef23b69abe4f1, 0x3feb090a58150200, 0xbc8926da300ffcce],
    [0x3fe1c73b39ae68c8, 0x3c8b25dd267f6600, 0x3fea9b66290ea1a3, 0x3c39f630e8b6dac8],
    [0x3fe26d054cdd12df, 0xbc85da743ef3770c, 0x3fea29a7a0462782, 0xbc7128bb015df175],
    [0x3fe30ff7fce17035, 0xbc6efcc626f74a6f, 0x3fe9b3e047f38741, 0xbc830ee286712474],
    [0x3fe3affa292050b9, 0x3c7e3e25e3954964, 0x3fe93a22499263fb, 0x3c83d419a920df0b],
    [0x3fe44cf325091dd6, 0x3c68076a2cfdc6b3, 0x3fe8bc806b151741, 0xbc82c5e12ed1336d],
    [0x3fe4e6cabbe3e5e9, 0x3c63c293edceb327, 0x3fe83b0e0bff976e, 0xbc76f420f8ea3475],
    [0x3fe57d69348ceca0, 0xbc875720992bfbb2, 0x3fe7b5df226aafaf, 0xbc70f537acdf0ad7],
    [0x3fe610b7551d2cdf, 0xbc7251b352ff2a37, 0x3fe72d0837efff96, 0x3c80d4ef0f1d915c],
    [0x3fe6a09e667f3bcd, 0xbc8bdd3413b26456, 0x3fe6a09e667f3bcd, 0xbc8bdd3413b26456],
    [0x3fe72d0837efff96, 0x3c80d4ef0f1d915c, 0x3fe610b7551d2cdf, 0xbc7251b352ff2a37],
    [0x3fe7b5df226aafaf, 0xbc70f537acdf0ad7, 0x3fe57d69348ceca0, 0xbc875720992bfbb2],
    [0x3fe83b0e0bff976e, 0xbc76f420f8ea3475, 0x3fe4e6cabbe3e5e9, 0x3c63c293edceb327],
    [0x3fe8bc806b151741, 0xbc82c5e12ed1336d, 0x3fe44cf325091dd6, 0x3c68076a2cfdc6b3],
    [0x3fe93a22499263fb, 0x3c83d419a920df0b, 0x3fe3affa292050b9, 0x3c7e3e25e3954964],
    [0x3fe9b3e047f38741, 0xbc830ee286712474, 0x3fe30ff7fce17035, 0xbc6efcc626f74a6f],
    [0x3fea29a7a0462782, 0xbc7128bb015df175, 0x3fe26d054cdd12df, 0xbc85da743ef3770c],
    [0x3fea9b66290ea1a3, 0x3c39f630e8b6dac8, 0x3fe1c73b39ae68c8, 0x3c8b25dd267f6600],
    [0x3feb090a58150200, 0xbc8926da300ffcce, 0x3fe11eb3541b4b23, 0xbc8ef23b69abe4f1],
    [0x3feb728345196e3e, 0xbc8bc69f324e6d61, 0x3fe073879922ffee, 0xbc8a5a014347406c],
    [0x3febd7c0ac6f952a, 0xbc8825a732ac700a, 0x3fdf8ba4dbf89aba, 0xbc32ec1fc1b776b8],
    [0x3fec38b2f180bdb1, 0xbc76e0b1757c8d07, 0x3fde2b5d3806f63b, 0x3c5e0d891d3c6841],
    [0x3fec954b213411f5, 0xbc52fb761e946603, 0x3fdcc66e9931c45e, 0x3c56850e59c37f8f],
    [0x3feced7af43cc773, 0xbc5e7b6bb5ab58ae, 0x3fdb5d1009e15cc0, 0x3c65b362cb974183],
    [0x3fed4134d14dc93a, 0xbc84ef5295d25af2, 0x3fd9ef7943a8ed8a, 0x3c66da81290bdbab],
    [0x3fed906bcf328d46, 0x3c7457e610231ac2, 0x3fd87de2a6aea963, 0xbc672cedd3d5a610],
    [0x3feddb13b6ccc23c, 0x3c883c37c6107db3, 0x3fd7088530fa459f, 0xbc744b19e0864c5d],
    [0x3fee212104f686e5, 0xbc8014c76c126527, 0x3fd58f9a75ab1fdd, 0xbc1efdc0d58cf620],
    [0x3fee6288ec48e112, 0xbc616b56f2847754, 0x3fd4135c94176601, 0x3c70c97c4afa2518],
    [0x3fee9f4156c62dda, 0x3c8760b1e2e3f81e, 0x3fd294062ed59f06, 0xbc75d28da2c4612d],
    [0x3feed740e7684963, 0x3c7e82c791f59cc2, 0x3fd111d262b1f677, 0x3c7824c20ab7aa9a],
    [0x3fef0a7efb9230d7, 0x3c752c7adc6b4989, 0x3fcf19f97b215f1b, 0xbc642deef11da2c4],
    [0x3fef38f3ac64e589, 0xbc7d7bafb51f72e6, 0x3fcc0b826a7e4f63, 0xbc1af1439e521935],
    [0x3fef6297cff75cb0, 0x3c7562172a361fd3, 0x3fc8f8b83c69a60b, 0xbc626d19b9ff8d82],
    [0x3fef8764fa714ba9, 0x3c7ab256778ffcb6, 0x3fc5e214448b3fc6, 0x3c6531ff779ddac6],
    [0x3fefa7557f08a517, 0xbc87a0a8ca13571f, 0x3fc2c8106e8e613a, 0x3c513000a89a11e0],
    [0x3fefc26470e19fd3, 0x3c81ec8668ecacee, 0x3fbf564e56a9730e, 0x3c4a2704729ae56d],
    [0x3fefd88da3d12526, 0xbc887df6378811c7, 0x3fb917a6bc29b42c, 0xbc3e2718d26ed688],
    [0x3fefe9cdad01883a, 0x3c6521ecd0c67e35, 0x3fb2d52092ce19f6, 0xbc49a088a8bf6b2c],
    [0x3feff621e3796d7e, 0xbc6c57bc2e24aa15, 0x3fa91f65f10dd814, 0xbc2912bd0d569a90],
    [0x3feffd886084cd0d, 0xbc81354d4556e4cb, 0x3f992155f7a3667e, 0xbbfb1d63091a0130],
    [0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
    [0x3feffd886084cd0d, 0xbc81354d4556e4cb, 0xbf992155f7a3667e, 0x3bfb1d63091a0130],
    [0x3feff621e3796d7e, 0xbc6c57bc2e24aa15, 0xbfa91f65f10dd814, 0x3c2912bd0d569a90],
    [0x3fefe9cdad01883a, 0x3c6521ecd0c67e35, 0xbfb2d52092ce19f6, 0x3c49a088a8bf6b2c],
    [0x3fefd88da3d12526, 0xbc887df6378811c7, 0xbfb917a6bc29b42c, 0x3c3e2718d26ed688],
    [0x3fefc26470e19fd3, 0x3c81ec8668ecacee, 0xbfbf564e56a9730e, 0xbc4a2704729ae56d],
    [0x3fefa7557f08a517, 0xbc87a0a8ca13571f, 0xbfc2c8106e8e613a, 0xbc513000a89a11e0],
    [0x3fef8764fa714ba9, 0x3c7ab256778ffcb6, 0xbfc5e214448b3fc6, 0xbc6531ff779ddac6],
    [0x3fef6297cff75cb0, 0x3c7562172a361fd3, 0xbfc8f8b83c69a60b, 0x3c626d19b9ff8d82],
    [0x3fef38f3ac64e589, 0xbc7d7bafb51f72e6, 0xbfcc0b826a7e4f63, 0x3c1af1439e521935],
    [0x3fef0a7efb9230d7, 0x3c752c7adc6b4989, 0xbfcf19f97b215f1b, 0x3c642deef11da2c4],
    [0x3feed740e7684963, 0x3c7e82c791f59cc2, 0xbfd111d262b1f677, 0xbc7824c20ab7aa9a],
    [0x3fee9f4156c62dda, 0x3c8760b1e2e3f81e, 0xbfd294062ed59f06, 0x3c75d28da2c4612d],
    [0x3fee6288ec48e112, 0xbc616b56f2847754, 0xbfd4135c94176601, 0xbc70c97c4afa2518],
    [0x3fee212104f686e5, 0xbc8014c76c126527, 0xbfd58f9a75ab1fdd, 0x3c1efdc0d58cf620],
    [0x3feddb13b6ccc23c, 0x3c883c37c6107db3, 0xbfd7088530fa459f, 0x3c744b19e0864c5d],
    [0x3fed906bcf328d46, 0x3c7457e610231ac2, 0xbfd87de2a6aea963, 0x3c672cedd3d5a610],
    [0x3fed4134d14dc93a, 0xbc84ef5295d25af2, 0xbfd9ef7943a8ed8a, 0xbc66da81290bdbab],
    [0x3feced7af43cc773, 0xbc5e7b6bb5ab58ae, 0xbfdb5d1009e15cc0, 0xbc65b362cb974183],
    [0x3fec954b213411f5, 0xbc52fb761e946603, 0xbfdcc66e9931c45e, 0xbc56850e59c37f8f],
    [0x3fec38b2f180bdb1, 0xbc76e0b1757c8d07, 0xbfde2b5d3806f63b, 0xbc5e0d891d3c6841],
    [0x3febd7c0ac6f952a, 0xbc8825a732ac700a, 0xbfdf8ba4dbf89aba, 0x3c32ec1fc1b776b8],
    [0x3feb728345196e3e, 0xbc8bc69f324e6d61, 0xbfe073879922ffee, 0x3c8a5a014347406c],
    [0x3feb090a58150200, 0xbc8926da300ffcce, 0xbfe11eb3541b4b23, 0x3c8ef23b69abe4f1],
    [0x3fea9b66290ea1a3, 0x3c39f630e8b6dac8, 0xbfe1c73b39ae68c8, 0xbc8b25dd267f6600],
    [0x3fea29a7a0462782, 0xbc7128bb015df175, 0xbfe26d054cdd12df, 0x3c85da743ef3770c],
    [0x3fe9b3e047f38741, 0xbc830ee286712474, 0xbfe30ff7fce17035, 0x3c6efcc626f74a6f],
    [0x3fe93a22499263fb, 0x3c83d419a920df0b, 0xbfe3affa292050b9, 0xbc7e3e25e3954964],
    [0x3fe8bc806b151741, 0xbc82c5e12ed1336d, 0xbfe44cf325091dd6, 0xbc68076a2cfdc6b3],
    [0x3fe83b0e0bff976e, 0xbc76f420f8ea3475, 0xbfe4e6cabbe3e5e9, 0xbc63c293edceb327],
    [0x3fe7b5df226aafaf, 0xbc70f537acdf0ad7, 0xbfe57d69348ceca0, 0x3c875720992bfbb2],
    [0x3fe72d0837efff96, 0x3c80d4ef0f1d915c, 0xbfe610b7551d2cdf, 0x3c7251b352ff2a37],
    [0x3fe6a09e667f3bcd, 0xbc8bdd3413b26456, 0xbfe6a09e667f3bcd, 0x3c8bdd3413b26456],
    [0x3fe610b7551d2cdf, 0xbc7251b352ff2a37, 0xbfe72d0837efff96, 0xbc80d4ef0f1d915c],
    [0x3fe57d69348ceca0, 0xbc875720992bfbb2, 0xbfe7b5df226aafaf, 0x3c70f537acdf0ad7],
    [0x3fe4e6cabbe3e5e9, 0x3c63c293edceb327, 0xbfe83b0e0bff976e, 0x3c76f420f8ea3475],
    [0x3fe44cf325091dd6, 0x3c68076a2cfdc6b3, 0xbfe8bc806b151741, 0x3c82c5e12ed1336d],
    [0x3fe3affa292050b9, 0x3c7e3e25e3954964, 0xbfe93a22499263fb, 0xbc83d419a920df0b],
    [0x3fe30ff7fce17035, 0xbc6efcc626f74a6f, 0xbfe9b3e047f38741, 0x3c830ee286712474],
    [0x3fe26d054cdd12df, 0xbc85da743ef3770c, 0xbfea29a7a0462782, 0x3c7128bb015df175],
    [0x3fe1c73b39ae68c8, 0x3c8b25dd267f6600, 0xbfea9b66290ea1a3, 0xbc39f630e8b6dac8],
    [0x3fe11eb3541b4b23, 0xbc8ef23b69abe4f1, 0xbfeb090a58150200, 0x3c8926da300ffcce],
    [0x3fe073879922ffee, 0xbc8a5a014347406c, 0xbfeb728345196e3e, 0x3c8bc69f324e6d61],
    [0x3fdf8ba4dbf89aba, 0xbc32ec1fc1b776b8, 0xbfebd7c0ac6f952a, 0x3c8825a732ac700a],
    [0x3fde2b5d3806f63b, 0x3c5e0d891d3c6841, 0xbfec38b2f180bdb1, 0x3c76e0b1757c8d07],
    [0x3fdcc66e9931c45e, 0x3c56850e59c37f8f, 0xbfec954b213411f5, 0x3c52fb761e946603],
    [0x3fdb5d1009e15cc0, 0x3c65b362cb974183, 0xbfeced7af43cc773, 0x3c5e7b6bb5ab58ae],
    [0x3fd9ef7943a8ed8a, 0x3c66da81290bdbab, 0xbfed4134d14dc93a, 0x3c84ef5295d25af2],
    [0x3fd87de2a6aea963, 0xbc672cedd3d5a610, 0xbfed906bcf328d46, 0xbc7457e610231ac2],
    [0x3fd7088530fa459f, 0xbc744b19e0864c5d, 0xbfeddb13b6ccc23c, 0xbc883c37c6107db3],
    [0x3fd58f9a75ab1fdd, 0xbc1efdc0d58cf620, 0xbfee212104f686e5, 0x3c8014c76c126527],
    [0x3fd4135c94176601, 0x3c70c97c4afa2518, 0xbfee6288ec48e112, 0x3c616b56f2847754],
    [0x3fd294062ed59f06, 0xbc75d28da2c4612d, 0xbfee9f4156c62dda, 0xbc8760b1e2e3f81e],
    [0x3fd111d262b1f677, 0x3c7824c20ab7aa9a, 0xbfeed740e7684963, 0xbc7e82c791f59cc2],
    [0x3fcf19f97b215f1b, 0xbc642deef11da2c4, 0xbfef0a7efb9230d7, 0xbc752c7adc6b4989],
    [0x3fcc0b826a7e4f63, 0xbc1af1439e521935, 0xbfef38f3ac64e589, 0x3c7d7bafb51f72e6],
    [0x3fc8f8b83c69a60b, 0xbc626d19b9ff8d82, 0xbfef6297cff75cb0, 0xbc7562172a361fd3],
    [0x3fc5e214448b3fc6, 0x3c6531ff779ddac6, 0xbfef8764fa714ba9, 0xbc7ab256778ffcb6],
    [0x3fc2c8106e8e613a, 0x3c513000a89a11e0, 0xbfefa7557f08a517, 0x3c87a0a8ca13571f],
    [0x3fbf564e56a9730e, 0x3c4a2704729ae56d, 0xbfefc26470e19fd3, 0xbc81ec8668ecacee],
    [0x3fb917a6bc29b42c, 0xbc3e2718d26ed688, 0xbfefd88da3d12526, 0x3c887df6378811c7],
    [0x3fb2d52092ce19f6, 0xbc49a088a8bf6b2c, 0xbfefe9cdad01883a, 0xbc6521ecd0c67e35],
    [0x3fa91f65f10dd814, 0xbc2912bd0d569a90, 0xbfeff621e3796d7e, 0x3c6c57bc2e24aa15],
    [0x3f992155f7a3667e, 0xbbfb1d63091a0130, 0xbfeffd886084cd0d, 0x3c81354d4556e4cb],
];

/// sin and cos of j pi/2^14 as double-doubles: [sin hi, sin lo, cos hi, cos lo]
/// (sin.c `U2`)
#[rustfmt::skip]
static U2: [[u64; 4]; 128] = [
    [0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000],
    [0x3f2921fb51aeb57c, 0xbbca6e1d4916c435, 0x3feffffff621619c, 0xbc87507dbbbd8fe6],
    [0x3f3921fb49ee4ea6, 0x3bde894d744a453e, 0x3fefffffd8858675, 0xbc879f0e54748eab],
    [0x3f42d97c6dc23a75, 0xbbd1c27727253849, 0x3fefffffa72c6e9d, 0x3c7ffa0e2a0e5c29],
    [0x3f4921fb2aecb360, 0x3be876157e566b4c, 0x3fefffff62161a34, 0xbc6136dcb1f9b9c4],
    [0x3f4f6a79d8965eba, 0xbbea2a951670a396, 0x3fefffff09428963, 0x3c82f505fba9c0b0],
    [0x3f52d97c396f8497, 0xbbd45cb4cc3d0fb1, 0x3feffffe9cb1bc62, 0x3c70fe9fa3478ec9],
    [0x3f55fdbb7af33fbb, 0x3bec0c37a5d5101d, 0x3feffffe1c63b373, 0x3c8a50f155e87e56],
    [0x3f5921faaee6472e, 0xbbfee52e284a9df8, 0x3feffffd88586ee6, 0x3c81af64f173ae5b],
    [0x3f5c4639d358815a, 0x3ba0ffa0e86b4dcc, 0x3feffffce08fef16, 0x3c592e420a03bf59],
    [0x3f5f6a78e659d4b6, 0x3bfcb8a9b355ac80, 0x3feffffc250a346a, 0x3c7d099c02280c58],
    [0x3f61475bf2fd13e2, 0xbc04ae6ded9797cc, 0x3feffffb55c73f56, 0x3c8ee2ae1596963a],
    [0x3f62d97b6824b087, 0xbc09dae69dd4f97f, 0x3feffffa72c7105b, 0xbc8564ec4a452371],
    [0x3f646b9ad1abb397, 0xbbfac1b1950e9dc6, 0x3feffff97c09a803, 0xbc7961ec991858f1],
    [0x3f65fdba2e9a1066, 0x3bff1ed8abaaa608, 0x3feffff8718f06e7, 0x3c6793938ee3fc9a],
    [0x3f678fd97df7ba51, 0xbc02f2580c9ba856, 0x3feffff753572dac, 0xbc65df4d689b3227],
    [0x3f6921f8becca4ba, 0x3c02ba407bcab5b2, 0x3feffff621621d02, 0xbc76acfcebc82813],
    [0x3f6ab417f020c310, 0x3be7fb6c9ae3781a, 0x3feffff4dbafd5a6, 0xbc8d017de84ebc3f],
    [0x3f6c463710fc08c9, 0xbbff621bbef801cf, 0x3feffff382405860, 0xbc2f949383d834e0],
    [0x3f6dd85620666965, 0x3be5a1a4ecd8345a, 0x3feffff21513a606, 0x3c7ee48b39cc31cf],
    [0x3f6f6a751d67d871, 0xbc066bdef183ff59, 0x3feffff09429bf7a, 0xbc8cabd3ded13a63],
    [0x3f707e4a038424c1, 0x3c07e6886ed9bec7, 0x3fefffeeff82a5a7, 0x3c86efc1cf23e273],
    [0x3f7147596e27d81f, 0xbc1bbfe9edba714a, 0x3fefffed571e5989, 0x3c8151c0e15503cf],
    [0x3f721068ce230028, 0x3c06ce44ca79798d, 0x3fefffeb9afcdc25, 0x3c632c5af9456b9f],
    [0x3f72d97822f996bc, 0x3c13e5a15ed6aa3e, 0x3fefffe9cb1e2e8d, 0xbc810f44663fd601],
    [0x3f73a2876c2f95c0, 0x3c003f5805a36f7e, 0x3fefffe7e78251de, 0x3c889b8834c8800c],
    [0x3f746b96a948f720, 0xbbe3fbff884c87da, 0x3fefffe5f0294744, 0x3c85e809bdc855fc],
    [0x3f7534a5d9c9b4d0, 0xbc18653d3b3f3bf5, 0x3fefffe3e5130ff5, 0x3c68d94f3d6ca2d6],
    [0x3f75fdb4fd35c8cb, 0xbc14b73d73e9b437, 0x3fefffe1c63fad33, 0x3c8429d08eb02c47],
    [0x3f76c6c413112d15, 0xbc0c66913985b2a8, 0x3fefffdf93af204e, 0xbc74ade22d9f9483],
    [0x3f778fd31adfdbba, 0xbbf03bf7bee2893d, 0x3fefffdd4d616aa0, 0xbc8422710e8c8595],
    [0x3f7858e21425cecf, 0xbc05af2befb31c3c, 0x3fefffdaf3568d90, 0x3c599c62dc3a22ac],
    [0x3f7921f0fe670071, 0x3bfab967fe6b7a9b, 0x3fefffd8858e8a92, 0x3c8359c71883bcf7],
    [0x3f79eaffd9276ac8, 0xbc1558e4e5ccafc7, 0x3fefffd604096326, 0xbc37d6bdd1c1f436],
    [0x3f7ab40ea3eb0803, 0xbbc7fe2a8e15f257, 0x3fefffd36ec718d7, 0xbc75c59ffcfba7e4],
    [0x3f7b7d1d5e35d25d, 0x3c19cfe67f192cd7, 0x3fefffd0c5c7ad3d, 0xbc819d99906d21e9],
    [0x3f7c462c078bc41b, 0x3c19f6db9a6ada3c, 0x3fefffce090b21fc, 0xbc80389138f7e5ef],
    [0x3f7d0f3a9f70d78c, 0xbbea08e48b732df4, 0x3fefffcb389178c4, 0x3c72883b1fe7d578],
    [0x3f7dd84925690709, 0xbc10441c939bd6da, 0x3fefffc8545ab352, 0x3c861157c68f984b],
    [0x3f7ea15798f84cf7, 0xbc1bd41d0fe0c595, 0x3fefffc55c66d36f, 0xbc5ab98d6fcf9cd6],
    [0x3f7f6a65f9a2a3c6, 0xbc1de8c48783f3ae, 0x3fefffc250b5daef, 0xbc813b48657081cd],
    [0x3f8019ba237602f9, 0xbc22479c7145927d, 0x3fefffbf3147cbb3, 0xbc86a078c1216e21],
    [0x3f807e41402c3701, 0xbbc93e58a2a04d27, 0x3fefffbbfe1ca7a8, 0xbc7698b82e41cfae],
    [0x3f80e2c852b5eb46, 0xbc29b8495e4ec41d, 0x3fefffb8b73470c8, 0xbc8bc4e4be396442],
    [0x3f81474f5ad51d17, 0xbc1a0fb850f9330d, 0x3fefffb55c8f2917, 0x3c86af540576eb51],
    [0x3f81abd6584bc9cb, 0x3c221b927d9670cc, 0x3fefffb1ee2cd2a9, 0xbc73ee83959a5f1d],
    [0x3f82105d4adbeec0, 0x3c24e6ed5742dcf7, 0x3fefffae6c0d6f9a, 0xbc7102fd2cb5b720],
    [0x3f8274e43247895a, 0xbc046ca3539434ea, 0x3fefffaad6310214, 0x3c8b8629443a759a],
    [0x3f82d96b0e509703, 0xbc01e9131ff52dc9, 0x3fefffa72c978c4f, 0xbc822cb000328f91],
    [0x3f833df1deb9152d, 0x3c1f5fb935dbf892, 0x3fefffa36f41108b, 0x3c655d1c829905c6],
    [0x3f83a278a3430152, 0xbc02c26d82855518, 0x3fefff9f9e2d9118, 0x3c6102f90f3495e0],
    [0x3f8406ff5bb058f1, 0x3c26e66ff4bcd327, 0x3fefff9bb95d1050, 0x3c87fb680db05f83],
    [0x3f846b8607c31993, 0x3c291d1ac2a2ced6, 0x3fefff97c0cf909b, 0xbc6b418b1f88cf02],
    [0x3f84d00ca73d40c8, 0xbc2fae7469c8dbd1, 0x3fefff93b485146b, 0xbc843e02406fb373],
    [0x3f85349339e0cc25, 0xbbfec016ea8e8f27, 0x3fefff8f947d9e3f, 0xbc42cefd02ebe75c],
    [0x3f859919bf6fb94b, 0xbc11ca7261e51e18, 0x3fefff8b60b930a3, 0x3c797dbe1fdcab90],
    [0x3f85fda037ac05e1, 0xbc2ff59bf4b574ee, 0x3fefff871937ce2f, 0xbc638dae49f0be32],
    [0x3f866226a257af95, 0x3c23cd7a66dfafc8, 0x3fefff82bdf97986, 0xbc6507b1e2913e3b],
    [0x3f86c6acff34b421, 0x3c0b03798bbe7197, 0x3fefff7e4efe3558, 0x3c6ebe425d873a16],
    [0x3f872b334e051144, 0x3c1caf2df425ef35, 0x3fefff79cc460462, 0xbc86c8d94412b92a],
    [0x3f878fb98e8ac4c8, 0xbc2555202816f3a5, 0x3fefff7535d0e96b, 0xbc7c5727ff41299b],
    [0x3f87f43fc087cc7d, 0x3c200a2a3a85d253, 0x3fefff708b9ee748, 0xbc37ff8f5cefe85a],
    [0x3f8858c5e3be2640, 0xbc1ee9c7105192d8, 0x3fefff6bcdb000da, 0xbc665348e4f5cd16],
    [0x3f88bd4bf7efcff3, 0x3c066640846e6109, 0x3fefff66fc04390d, 0x3c877f5704f2756c],
    [0x3f8921d1fcdec784, 0x3c29878ebe836d9d, 0x3fefff62169b92db, 0x3c85dda3c81fbd0d],
    [0x3f898657f24d0aea, 0x3c211d4d1d1806d2, 0x3fefff5d1d761149, 0x3c0e7b86f31e2875],
    [0x3f89eaddd7fc9825, 0xbc15adb5adfd3669, 0x3fefff581093b768, 0xbc83eeee9513ae4c],
    [0x3f8a4f63adaf6d3e, 0xbbff838d8dd726dc, 0x3fefff52eff48855, 0xbc6514532e82de3f],
    [0x3f8ab3e973278849, 0x3c235b145a18353c, 0x3fefff4dbb98873a, 0x3c8857663dc92252],
    [0x3f8b186f2826e765, 0xbc26b3b32921e88c, 0x3fefff48737fb74e, 0xbc5d462b0c1681e7],
    [0x3f8b7cf4cc6f88b8, 0xbc132c6a46235330, 0x3fefff4317aa1bd2, 0xbc86a0039355b637],
    [0x3f8be17a5fc36a75, 0x3c0c404548edfc51, 0x3fefff3da817b814, 0xbc82b464e14730c0],
    [0x3f8c45ffe1e48ad9, 0x3c04060e4bd32e79, 0x3fefff3824c88f6f, 0xbc8ed820f3fe6980],
    [0x3f8caa855294e82b, 0x3bdeca8fa79834de, 0x3fefff328dbca549, 0xbc86ca1af321dc1c],
    [0x3f8d0f0ab19680bd, 0xbbfe9c612f8a4102, 0x3fefff2ce2f3fd15, 0xbc762ccf8bdb122f],
    [0x3f8d738ffeab52ec, 0xbc1c110bc5257c8c, 0x3fefff27246e9a52, 0xbc416d6346f3f55f],
    [0x3f8dd81539955d20, 0xbc2eaf6d880c7f01, 0x3fefff21522c808b, 0x3c7a190e2d2eaf6e],
    [0x3f8e3c9a62169dcb, 0x3c26666333e35e32, 0x3fefff1b6c2db358, 0xbc7f4664a9ad833c],
    [0x3f8ea11f77f1136e, 0xbc17a617506aacb8, 0x3fefff157272365b, 0x3c644ef643864760],
    [0x3f8f05a47ae6bc91, 0xbbf0935bb936be66, 0x3fefff0f64fa0d45, 0xbc7ac9acb9bb8d2d],
    [0x3f8f6a296ab997cb, 0xbc2f2943d8fe7033, 0x3fefff0943c53bd1, 0xbc847399f361d158],
    [0x3f8fceae472ba3bc, 0xbbf3a08b18043960, 0x3fefff030ed3c5c7, 0xbc82504b1dc047e8],
    [0x3f90199987ff6f89, 0x3c38daccef2e2556, 0x3feffefcc625aefb, 0x3c4fbb0dd6af1603],
    [0x3f904bdbe27aa444, 0x3c30c87a06c6956d, 0x3feffef669bafb4e, 0xbc5b5a4e5318177b],
    [0x3f907e1e32e86f72, 0xbc3f40145dde0463, 0x3feffeeff993aeac, 0xbc599db334be163b],
    [0x3f90b0607929d07a, 0x3c2f989b780d54e7, 0x3feffee975afcd0e, 0xbc82df82b9320ecd],
    [0x3f90e2a2b51fc6ce, 0xbc22ca118aaa212f, 0x3feffee2de0f5a78, 0x3c59daa217acc1b0],
    [0x3f9114e4e6ab51e2, 0x3c110d53d5e0ffc5, 0x3feffedc32b25afc, 0xbbfbb89d7b0d4487],
    [0x3f9147270dad7133, 0x3c08769e00e01800, 0x3feffed57398d2b7, 0xbc80bb0db6384cf3],
    [0x3f9179692a072443, 0x3c3d40c977f2fe27, 0x3feffecea0c2c5d2, 0xbc87a22a10e4cb4f],
    [0x3f91abab3b996a9d, 0xbc3e21a2ef2391d3, 0x3feffec7ba303882, 0x3c7b209ec7100e1a],
    [0x3f91dded424543ce, 0x3c22ecdb3d03a70b, 0x3feffec0bfe12f0a, 0x3c78b1483b4090ed],
    [0x3f92102f3debaf6f, 0xbc145a1ea37e10ea, 0x3feffeb9b1d5adb7, 0x3c8d5b363c2f4370],
    [0x3f9242712e6dad1c, 0x3c30317d8ce1d1b9, 0x3feffeb2900db8e4, 0x3c618f6a66301d60],
    [0x3f9274b313ac3c7a, 0x3c3b29e49acf7e7e, 0x3feffeab5a8954f6, 0x3c80652cfe4cebfa],
    [0x3f92a6f4ed885d35, 0xbc35a8a13d8f9966, 0x3feffea411488660, 0x3c8b77e2735c69f9],
    [0x3f92d936bbe30efd, 0x3c2b5f91ee371d64, 0x3feffe9cb44b51a1, 0x3c75b43366df6670],
    [0x3f930b787e9d518d, 0x3c3b620c940df42a, 0x3feffe954391bb43, 0x3c7ddd5377beef1a],
    [0x3f933dba359824a6, 0xbc26c4020b5f32a8, 0x3feffe8dbf1bc7de, 0xbc8cc391831cbcd0],
    [0x3f936ffbe0b4880e, 0x3c24b88026f4e07b, 0x3feffe8626e97c13, 0x3c7cdb27525fcaf7],
    [0x3f93a23d7fd37b96, 0xbc3dd9e849a0a5d5, 0x3feffe7e7afadc94, 0xbc8db1225b06b02c],
    [0x3f93d47f12d5ff12, 0x3c3add51eab25dd4, 0x3feffe76bb4fee1a, 0xbc60c43dae9e89c6],
    [0x3f9406c0999d1263, 0xbc2cf7cbeea1ddcf, 0x3feffe6ee7e8b56e, 0x3c57ecac48a7b7bc],
    [0x3f9439021409b56c, 0x3c181352c74c7ae2, 0x3feffe6700c53764, 0xbc84f502302afd49],
    [0x3f946b4381fce81b, 0x3c3ff9f89fb65be3, 0x3feffe5f05e578db, 0xbc7b71f7469ecc13],
    [0x3f949d84e357aa66, 0xbc29143373e36698, 0x3feffe56f7497ec0, 0xbc8ddf92a8d40b30],
    [0x3f94cfc637fafc48, 0xbc3a3541bb15d5ba, 0x3feffe4ed4f14e0a, 0x3c7e48478b2f0ba1],
    [0x3f9502077fc7ddc5, 0x3c325236a8347d96, 0x3feffe469edcebbf, 0x3c88fc7557d6bc53],
    [0x3f953448ba9f4eeb, 0x3c2e6adde30ec695, 0x3feffe3e550c5cf0, 0xbc858fb3ae72192e],
    [0x3f956689e8624fce, 0xbc2b967a2d3ee5b3, 0x3feffe35f77fa6b8, 0xbc6a7661b121429a],
    [0x3f9598cb08f1e089, 0x3c356f9c34c216b4, 0x3feffe2d8636ce41, 0x3c6b4243168ab5a4],
    [0x3f95cb0c1c2f0142, 0x3c3c2c42ac4d436c, 0x3feffe250131d8c0, 0x3c8ed2d09d5789d3],
    [0x3f95fd4d21fab226, 0xbc20c0a91c37851c, 0x3feffe1c6870cb77, 0x3c889aa14768323e],
    [0x3f962f8e1a35f369, 0xbc344ab93e20133f, 0x3feffe13bbf3abb3, 0x3c86721eee289b1d],
    [0x3f9661cf04c1c548, 0x3c33d6cc7ce6ff57, 0x3feffe0afbba7ece, 0x3c66ecd981464044],
    [0x3f96940fe17f280b, 0xbc384bf8988cc420, 0x3feffe0227c54a2d, 0x3c8eeed1d70e13e2],
    [0x3f96c650b04f1bfe, 0x3ba53e382471fa0c, 0x3feffdf940141344, 0xbc8a63fc248c2dac],
    [0x3f96f8917112a179, 0x3c3b6de0ad6e9445, 0x3feffdf044a6df8f, 0xbc8798cfb498d8b1],
    [0x3f972ad223aab8dd, 0xbc3cf17a0ad13b4a, 0x3feffde7357db499, 0x3c409337deb3ff5a],
    [0x3f975d12c7f86290, 0xbc307d8473495aae, 0x3feffdde129897f9, 0x3c844e8786dedb6b],
    [0x3f978f535ddc9f04, 0x3c2b194ad9b1aa97, 0x3feffdd4dbf78f52, 0x3c8216679a26323d],
    [0x3f97c193e5386eb4, 0x3c0725118c2860e7, 0x3feffdcb919aa053, 0xbc755c1ce37ae6f6],
    [0x3f97f3d45decd222, 0x3c32fe8cfe80809d, 0x3feffdc23381d0b6, 0x3c600d15f9603fed],
    [0x3f982614c7dac9db, 0x3c0e95f011ac18c6, 0x3feffdb8c1ad2643, 0x3c7e79471744a0cb],
    [0x3f98585522e35674, 0xbc3d5a766c5894c1, 0x3feffdaf3c1ca6ce, 0xbc79c0f0834fa422],
    [0x3f988a956ee7788a, 0x3c219dfbd12ff726, 0x3feffda5a2d05835, 0x3c86dbc405ff8e25],
    [0x3f98bcd5abc830c7, 0xbc3f7d609f14a311, 0x3feffd9bf5c84066, 0xbc835167a6ce828d],
    [0x3f98ef15d9667fda, 0xbc3668dc9ba82a70, 0x3feffd9235046557, 0xbc7c3c6e16616fb2],
];

/// sin(pi i/2^6) over 2^128 for 0 <= i <= 32, the last capped at 2^128 - 1
/// (sin.c `S1u`)
#[rustfmt::skip]
static S1U: [u128; 33] = [
    0x0000000000000000_0000000000000000,
    0x0c8fb2f886ec09f3_76a17954b2b7c517,
    0x1917a6bc29b42be1_d8e72d912977ee71,
    0x259020dd1cc27444_c002a2684781f080,
    0x31f17078d34c156c_9732300393f33614,
    0x3e33f2f642be355e_90887712e9dc9663,
    0x4a5018bb567c16a2_d725d3b9ed35fbaa,
    0x563e69d6ac7f73f8_408fca9cc277fc1f,
    0x61f78a9abaa58b46_98916152cf7eee1c,
    0x6d744027857300ad_9b165cba0c171818,
    0x78ad74e01bd8ec78_362474f1a105878f,
    0x839c3cc917ff6cb4_bfd79717f2880abf,
    0x8e39d9cd73464364_bba4cfecbff54867,
    0x987fbfe70b81a708_19cec845ac87a5c6,
    0xa267992848eeb0c0_3b5167ee359a234e,
    0xabeb49a46764fd15_1becda8089c1a94c,
    0xb504f333f9de6484_597d89b3754abe9f,
    0xbdaef913557d76f0_ac85320f528d6d5d,
    0xc5e40358a8ba05a7_43da25d99267326b,
    0xcd9f023f9c3a059e_23af31db7179a4aa,
    0xd4db3148750d1819_f630e8b6dac83e69,
    0xdb941a28cb71ec87_2c19b63253da43fc,
    0xe1c5978c05ed8691_f4e8a8372f8c5810,
    0xe76bd7a1e63b9786_125129529d48a92f,
    0xec835e79946a3145_7e610231ac1d6181,
    0xf1090827b43725fd_67127db35b287316,
    0xf4fa0ab6316ed2ec_163c5c7f03b718c5,
    0xf853f7dc9186b952_c7adc6b4988891bb,
    0xfb14be7fbae58156_2172a361fd2a722f,
    0xfd3aabf84528b50b_eae6bd951c1dabbe,
    0xfec46d1e89292cf0_41390efdc726e9ef,
    0xffb10f1bcb6bef1d_421e8edaaf59453e,
    0xffffffffffffffff_ffffffffffffffff,
];

/// sin(pi i/2^12) over 2^128 for 0 <= i < 64 (sin.c `S2u`)
#[rustfmt::skip]
static S2U: [u128; 64] = [
    0x0000000000000000_0000000000000000,
    0x003243f655d966c0_c3b0abf2b35a62f8,
    0x006487eabb991cb6_11ad1d7b5620834a,
    0x0096cbdb41258434_c4a32c4560d01e70,
    0x00c90fc5f66525d2_57480f7956b64707,
    0x00fb53a8eb3ec385_328421cf8014d698,
    0x012d97822f996bc4_f96857b5aa8f6208,
    0x015fdb4fd35c8caa_d230a30592f25049,
    0x01921f0fe6700711_ab967fe6b7a9b037,
    0x01c462c078bc41b6_7db6e69ab68f0d10,
    0x01f6a65f9a2a3c58_85cede1f0314607b,
    0x0228e9eb5aa3a2d9_7c11ebc1b33cafb5,
    0x025b2d61ca12e05d_c2dd9c015a46e767,
    0x028d70c0f863326c_8e8d6151676ae94d,
    0x02bfb406f580bc10_053205a54588f0ab,
    0x02f1f731d15898f5_556febf4862da970,
    0x03243a3f9bd8f08c_c3c75f41b6ce7aa8,
    0x03567d2e64f10929_ad8a2d0c1a9e3a8c,
    0x0388bffc3c915b22_80c1c97a65cf2291,
    0x03bb02a732aba3f0_a8493bf9c07f7765,
    0x03ed452d5732f950_6b5e1380c7e6bddb,
    0x041f878cba1bdc60_bfeba221fb9d05be,
    0x0451c9c36b5c4cc3_0ed3c01c030008bb,
    0x04840bcf7aebdbba_e97857207bc589da,
    0x04b64daef8c3bf4d_afc8f71b8eb233ee,
    0x04e88f5ff4dee562_2617b65f5a2a8f5a,
    0x051ad0e07f3a06df_f9f89fb65be2a455,
    0x054d122ea7d3bacf_356ef187634a531d,
    0x057f53487eac8977_9fab71e43d71e2b7,
    0x05b1942c13c6ff80_0a9f1c1238fd05d5,
    0x05e3d4d77727c10d_8ca56cd8d54b97f0,
    0x06161548b8d59ce2_a58993a76b3f4ffe,
    0x0648557de8d99f7e_4e29cf6e5fed0679,
    0x067a9575173f263a_f1fc3edb7a0f1757,
    0x06acd52c5413f26d_51b86c83422cbab4,
    0x06df14a1af683c83_4e68e062eb177e2d,
    0x071153d3394ec722_9c28010f1c93a252,
    0x074392bf01dcf247_5bcb8fd41cb1096f,
    0x0775d163192ace62_9ac20c033d7f5cc3,
    0x07a80fbd8f532f78_b8654aa824578975,
    0x07da4dcc7473c03f_b00590e675e4e556,
    0x080c8b8dd8ad153d_46f0804dae5f13ba,
    0x083ec8ffcc22bfe5_1db725856ff8c284,
    0x087106205efb61b6_a3f67ad05a5be69e,
    0x08a342eda160bf5a_ede5b1068d174bea,
    0x08d57f65a37fd3c2_6aed92d34c17df54,
    0x0907bb867588e342_7c8c5732d89e910b,
    0x0939f74e27af8eb2_ecc93966728e412d,
    0x096c32baca2ae68b_437b2dd49d5fca3c,
    0x099e6dca6d357dff_f9a60c93317892c4,
    0x09d0a87b210d7e1f_8a318ba775fd7b04,
    0x0a02e2caf5f4b8ef_5f3d645e787b94f2,
    0x0a351cb7fc30bc88_9b56007d16d4ad5a,
    0x0a675640440ae634_bdcd0d6bb4b9cd3e,
    0x0a998f61ddd0758a_217954ed6093c44c,
    0x0acbc81ad9d29f88_55213c653bfb79b7,
    0x0afe00694866a1b4_4cd34d2751c2e1da,
    0x0b30384b39e5d534_6b7029d39efd7682,
    0x0b626fbebeadc1ec_63a95642f565102f,
    0x0b94a6c1e7203198_efb8391d83d6da18,
    0x0bc6dd52c3a342eb_5f10bfca3d646401,
    0x0bf9136f64a17ca4_f9530f050886d756,
    0x0c2b4915da89e0b2_35bfac0f965612e2,
    0x0c5d7e4435cfff45_c6718c1dfd2aa612,
];

/// cos(pi i/2^12) over 2^128 for 0 <= i < 64 (sin.c `C2u`)
#[rustfmt::skip]
static C2U: [u128; 64] = [
    0xffffffffffffffff_ffffffffffffffff,
    0xfffffb10b0d19f76_491a703231e0a12e,
    0xffffec42c3773235_ec9e2e75cb525f2c,
    0xffffd3963882d553_6276b75b91de105e,
    0xffffb10b10e80e95_3031437d7eccb9df,
    0xffff84a14dfbcc6a_858425d8b397dee6,
    0xffff4e58f17465de_177338053fd93920,
    0xffff0e31fd699a85_3a11d60588d8b96e,
    0xfffec42c7454926b_38e310779edfec68,
    0xfffe7048590fddf8_edd8e1034213f22b,
    0xfffe1285aed775d8_96f351efc65556cf,
    0xfffdaae47948bad5_ea80aedd6a19710f,
    0xfffd3964bc6275ba_69fff9ae0dedb047,
    0xfffcbe067c84d725_f3a703b987eca44a,
    0xfffc38c9be717763_928db07a0e70ba36,
    0xfffba9ae874b563a_8d800bed6653dcba,
    0xfffb10b4dc96dabb_b47903f7a19f8ee2,
    0xfffa6ddcc439d30a_ecc7b9244a48eb19,
    0xfff9c126447b7424_fbe18032d0016082,
    0xfff90a91640459a1_90e2d2eaf6da4d1e,
    0xfff84a1e29de8571_8cc193c5d508e13f,
    0xfff77fcc9d755f99_89332d07a713477e,
    0xfff6ab9cc695b5e8_9e4938f661aa140c,
    0xfff5cd8ead6dbbab_66c785e86dfbb75f,
    0xfff4e5a25a8d095b_43366df666fd54ff,
    0xfff3f3d7d6e49c49_dbb49f29fa872a83,
    0xfff2f82f2bc6d648_e08b96133ecce0bd,
    0xfff1f2a862e77d4e_098a31bcda3def20,
    0xfff0e343865bbb13_5428ed0647c9e5d1,
    0xffefca00a09a1cb3_807b6e7a4a723dae,
    0xffeea6dfbc7a9242_ccf344c647917821,
    0xffed79e0e5366e63_f0f7cb05bde024f1,
    0xffec4304266865d9_5657552366961732,
    0xffeb02498c0c8f12_9195e99fbca2f10a,
    0xffe9b7b1228061b6_191df31aaa6f7f45,
    0xffe8633af682b627_3b57790bf77b6b2d,
    0xffe704e71533c508_53aa9423bb0adc21,
    0xffe59cb58c1526b9_3e71f7d99688082a,
    0xffe42aa66909d2d2_0be28fbec7cfb8a6,
    0xffe2aeb9ba561f99_f1ed54343fe7be24,
    0xffe128ef8e9fc17a_7d209f32d42d864e,
    0xffdf9947f4edca6f_008e6ee05573d420,
    0xffddffc2fca8a970_44bd28b8d85b530a,
    0xffdc5c60b59a29dc_75a8951fc304b914,
    0xffdaaf212fed72db_4fd8f038449ec436,
    0xffd8f8047c2f06be_8c9611f0b1d8f023,
    0xffd7370aab4cc25e_8d3cd437dc7fa9d2,
    0xffd56c33ce95dc73_45bd035edb0a65f5,
    0xffd3977ff7bae4e9_664649b4d541b9c5,
    0xffd1b8ef38cdc433_c42aac754bedcfde,
    0xffcfd081a441ba99_01fd552bf146b4a6,
    0xffcdde374ceb5f7d_76f487bb853a6989,
    0xffcbe2104600a0a9_5595ca3f421ae09c,
    0xffc9dc0ca318c18b_11b369083a7a62e5,
    0xffc7cc2c782c5a76_05c2a6019679e41f,
    0xffc5b26fd99557dd_579207cfe424dcb7,
    0xffc38ed6dc0ef98b_1c676208aa3be545,
    0xffc1616194b5d1d3_bc8d54e81d94f831,
    0xffbf2a101907c4c5_965827f33d906c7c,
    0xffbce8e27ee40754_e0aa07fcb29eef39,
    0xffba9dd8dc8b1e83_ccfed60a91097c48,
    0xffb848f3489ede86_e907d9a298ab1feb,
    0xffb5ea31da2269e5_bfdfce09aea7ac02,
    0xffb38194a87a3097_badfe70a1ef51116,
];

/// 1/(2pi) rounded down: 1/(2pi) ~ sum T[i]/2^(64 (i + 1)) (cos.c `T`)
#[rustfmt::skip]
static T_COS: [u64; 20] = [
    0x28be60db9391054a, 0x7f09d5f47d4d3770, 0x36d8a5664f10e410, 0x7f9458eaf7aef158,
    0x6dc91b8e909374b8, 0x01924bba82746487, 0x3f877ac72c4a69cf, 0xba208d7d4baed121,
    0x3a671c09ad17df90, 0x4e64758e60d4ce7d, 0x272117e2ef7e4a0e, 0xc7fe25fff7816603,
    0xfbcbc462d6829b47, 0xdb4d9fb3c9f2c26d, 0xd3d18fd9a797fa8b, 0x5d49eeb1faf97c5e,
    0xcf41ce7de294a4ba, 0x9afed7ec47e35742, 0x1580cc11bf1edaea, 0xfc33ef0826bd0d87,
];

/// sin(2 pi x) on [0, 2^-11), odd degrees 1 to 11, relative error 2^-127.75
/// (cos.c `PS`)
#[rustfmt::skip]
static PS_ACC: [Dint; 6] = [
    Dint::new(0xc90fdaa22168c234, 0xc4c6628b80dc1cd1, 3, 0),
    Dint::new(0xa55de7312df295f5, 0x5dc72f712aa57db4, 6, 1),
    Dint::new(0xa335e33bad570e92, 0x3f33be0021aa54d2, 7, 0),
    Dint::new(0x9969667315ec2d9d, 0xe59d6ab8509a2025, 7, 1),
    Dint::new(0xa83c1a43bf1c6485, 0x7d5f8f76fa7d74ed, 6, 0),
    Dint::new(0xf16ab2898eae62f9, 0xa7f0339113b8b3c5, 4, 1),
];

/// cos(2 pi x) on [0, 2^-11), even degrees 0 to 10, relative error 2^-137.246
/// (cos.c `PC`)
#[rustfmt::skip]
static PC_ACC: [Dint; 6] = [
    Dint::new(0x8000000000000000, 0x0000000000000000, 1, 0),
    Dint::new(0x9de9e64df22ef2d2, 0x56e26cd9808c1949, 5, 1),
    Dint::new(0x81e0f840dad61d9a, 0x9980f00630cb655e, 7, 0),
    Dint::new(0xaae9e3f1e5ffcfe2, 0xa508509534006249, 7, 1),
    Dint::new(0xf0fa83448dd1e094, 0x0e0603ce7044eeba, 6, 0),
    Dint::new(0xd368f6f4207cfe49, 0x0ec63157807ebffa, 5, 1),
];

/// sin(2 pi i/2^11) for 0 <= i < 256, to nearest (cos.c `S`)
#[rustfmt::skip]
static S_ACC: [Dint; 256] = [
    Dint::new(0x0000000000000000, 0x0000000000000000, 128, 0),
    Dint::new(0xc90fc5f66525d257, 0x480f7956b6470765, -8, 0),
    Dint::new(0xc90f87f3380388d5, 0xcb3ff35bd4d81baa, -7, 0),
    Dint::new(0x96cb587284b81770, 0xb767005691b9d9d1, -6, 0),
    Dint::new(0xc90e8fe6f63c2330, 0xf1d7d06db39ea9fc, -6, 0),
    Dint::new(0xfb514b55ccbe541a, 0xd784e031f9af76d6, -6, 0),
    Dint::new(0x96c9b5df1877e9b5, 0xf91ee371d6467dca, -5, 0),
    Dint::new(0xafea690fd5912ef3, 0xf56e3c87ae3c56df, -5, 0),
    Dint::new(0xc90aafbd1b33efc9, 0xc539edcbfda0cf2c, -5, 0),
    Dint::new(0xe22a7a6729d8e453, 0x850021e392744a4f, -5, 0),
    Dint::new(0xfb49b98e8e7807f6, 0x00b21ccebc9caac3, -5, 0),
    Dint::new(0x8a342eda160bf5ae, 0xde5b1068d174be9c, -4, 0),
    Dint::new(0x96c32baca2ae68b4, 0x37b2dd49d5fca3c0, -4, 0),
    Dint::new(0xa351cb7fc30bc889, 0xb56007d16d4ad5a3, -4, 0),
    Dint::new(0xafe00694866a1b44, 0xcd34d2751c2e1da7, -4, 0),
    Dint::new(0xbc6dd52c3a342eb5, 0xf10bfca3d6464012, -4, 0),
    Dint::new(0xc8fb2f886ec09f37, 0x6a17954b2b7c5171, -4, 0),
    Dint::new(0xd5880deafc18b534, 0x73d1472472f4a390, -4, 0),
    Dint::new(0xe214689606bf1676, 0x438b4a73aecd2541, -4, 0),
    Dint::new(0xeea037cc04764844, 0xc4e92d01a2f42935, -4, 0),
    Dint::new(0xfb2b73cfc106ff68, 0xf0a0e36a000c7350, -4, 0),
    Dint::new(0x83db0a7231831d8f, 0x60e782313f6161af, -3, 0),
    Dint::new(0x8a2009a6b84d9402, 0x77724a2b2a669bc4, -3, 0),
    Dint::new(0x9064b3a76a22640c, 0x56e0a8b0d177b55d, -3, 0),
    Dint::new(0x96a9049670cfae65, 0xf77574094d3c35c4, -3, 0),
    Dint::new(0x9cecf8962d14c822, 0x50ffe4f5caa7f1fa, -3, 0),
    Dint::new(0xa3308bc93904ad69, 0xdec1b7f2768bdafa, -3, 0),
    Dint::new(0xa973ba526a6850d9, 0x76f8c63986598c79, -3, 0),
    Dint::new(0xafb68054d520c60b, 0xfdd2fc0936594c2d, -3, 0),
    Dint::new(0xb5f8d9f3cd8945d6, 0x924bef13600f9852, -3, 0),
    Dint::new(0xbc3ac352ead90abe, 0xeb13e106732687f1, -3, 0),
    Dint::new(0xc27c389609850433, 0xb228a03916371f6f, -3, 0),
    Dint::new(0xc8bd35e14da15f0e, 0xc7396c894bbf7389, -3, 0),
    Dint::new(0xcefdb7592542e1e9, 0x6b47b8c44e5b037e, -3, 0),
    Dint::new(0xd53db9224ae01bca, 0x7337412cf70716cb, -3, 0),
    Dint::new(0xdb7d3761c7b263b6, 0xbb286d23e11c8337, -3, 0),
    Dint::new(0xe1bc2e3cf616a7ac, 0x31883b30137c6e62, -3, 0),
    Dint::new(0xe7fa99d983ee098f, 0xeeb8f9c33340a2f2, -3, 0),
    Dint::new(0xee38765d74fe4897, 0xed16b994af6c18ae, -3, 0),
    Dint::new(0xf475bfef2551f5b9, 0x14e1a5488eaeab96, -3, 0),
    Dint::new(0xfab272b54b9871a2, 0x704729ae56d78a37, -3, 0),
    Dint::new(0x8077456b7dc2d967, 0x3eac8308f1113e5e, -2, 0),
    Dint::new(0x8395023dd418e919, 0xdb1f70118c9c2198, -2, 0),
    Dint::new(0x86b26de5933c2e8e, 0xc5a9decdfaad4db5, -2, 0),
    Dint::new(0x89cf8676d7abb55b, 0x97965c9860c34e44, -2, 0),
    Dint::new(0x8cec4a05f12739e8, 0xdcdca90cc73b116a, -2, 0),
    Dint::new(0x9008b6a763de75b7, 0xa6e3df5975cca9da, -2, 0),
    Dint::new(0x9324ca6fe9a04b4e, 0x899c4de737feec22, -2, 0),
    Dint::new(0x964083747309d113, 0x000a89a11e07c1fe, -2, 0),
    Dint::new(0x995bdfca28b53a54, 0x49c4863de522b217, -2, 0),
    Dint::new(0x9c76dd866c689dcc, 0xe7bc08111d0bfca4, -2, 0),
    Dint::new(0x9f917abeda4498df, 0xf3ff913a4aadb85e, -2, 0),
    Dint::new(0xa2abb58949f2ced7, 0xa5dbee6084ee1260, -2, 0),
    Dint::new(0xa5c58bfbcfd4436a, 0x69fcb11e19f58619, -2, 0),
    Dint::new(0xa8defc2cbe2f8fcc, 0x0cd12a1f6ab6b095, -2, 0),
    Dint::new(0xabf80432a65ef190, 0x8c95c4c91179176b, -2, 0),
    Dint::new(0xaf10a22459fe32a6, 0x3feef3bb58b1f10d, -2, 0),
    Dint::new(0xb228d418ec1869ad, 0x16031a34d4fc855d, -2, 0),
    Dint::new(0xb5409827b25591f0, 0xcd73fb5d8d45d302, -2, 0),
    Dint::new(0xb857ec684627fa4c, 0x187e26d290714d70, -2, 0),
    Dint::new(0xbb6ecef285f98a3a, 0xbddd8a0365d6b1d3, -2, 0),
    Dint::new(0xbe853dde9658dc60, 0xdfe1b074e22fc666, -2, 0),
    Dint::new(0xc19b3744e3262dcd, 0xad5a41de48f6b26f, -2, 0),
    Dint::new(0xc4b0b93e20c0213f, 0xdab4e426409b23a0, -2, 0),
    Dint::new(0xc7c5c1e34d3055b2, 0x5cc8c00e4fccd850, -2, 0),
    Dint::new(0xcada4f4db157cf77, 0xfa6171200ab2efc3, -2, 0),
    Dint::new(0xcdee5f96e21b332c, 0x65a3132adfb7dfd5, -2, 0),
    Dint::new(0xd101f0d8c18ed1c1, 0xaadb580a1eba209f, -2, 0),
    Dint::new(0xd415012d802284f0, 0xdf4005ef6a64aa02, -2, 0),
    Dint::new(0xd7278eaf9dcd5b55, 0x1779df36d1cc8912, -2, 0),
    Dint::new(0xda399779eb391377, 0xcbabaeb97af8e8aa, -2, 0),
    Dint::new(0xdd4b19a78aed6515, 0xece7f445cecf1e28, -2, 0),
    Dint::new(0xe05c1353f27b17e5, 0x0ebc61ade6ca83cd, -2, 0),
    Dint::new(0xe36c829aeba6e720, 0x26a0eecdb4f16266, -2, 0),
    Dint::new(0xe67c659895943123, 0x82b0aecadf808123, -2, 0),
    Dint::new(0xe98bba6965ef725f, 0xb91caf23416e7e80, -2, 0),
    Dint::new(0xec9a7f2a2a188aeb, 0x7244ee20f591983b, -2, 0),
    Dint::new(0xefa8b1f8084ccdfc, 0x1050cdf22f34182f, -2, 0),
    Dint::new(0xf2b650f080d0da8d, 0x587f3fa044e2d27d, -2, 0),
    Dint::new(0xf5c35a316f1a3c80, 0x643720de93ba81bd, -2, 0),
    Dint::new(0xf8cfcbd90af8d57a, 0x4221dc4ba772598d, -2, 0),
    Dint::new(0xfbdba405e9c00cca, 0xd24d3023da491920, -2, 0),
    Dint::new(0xfee6e0d6ff6fc5a4, 0x8b74fe2508ab8fc2, -2, 0),
    Dint::new(0x80f8c035cfee8d76, 0xfd958d68e8b49e6b, -1, 0),
    Dint::new(0x827dc071bfed6ffa, 0xfb4c92369f0cf008, -1, 0),
    Dint::new(0x8402702f5b30f2a9, 0xcb07b25a7b0372a7, -1, 0),
    Dint::new(0x8586ce7ededc809d, 0x9d3dc689006896f4, -1, 0),
    Dint::new(0x870ada70ba4e6d49, 0x009d52755ece3f70, -1, 0),
    Dint::new(0x888e93158fb3bb04, 0x984156f553344306, -1, 0),
    Dint::new(0x8a11f77e349bc245, 0xa66d1d936c38c329, -1, 0),
    Dint::new(0x8b9506bbb28bb922, 0x575f33366be0afef, -1, 0),
    Dint::new(0x8d17bfdf47921ac8, 0xcb590d74f64e77c9, -1, 0),
    Dint::new(0x8e9a21fa66d9ee8d, 0xf2be3ecae62789d4, -1, 0),
    Dint::new(0x901c2c1eb93dee39, 0x632b9cff5cfee724, -1, 0),
    Dint::new(0x919ddd5e1ddb8b33, 0x609c464b3dd676ec, -1, 0),
    Dint::new(0x931f34caaaa5d23a, 0x6a1ff8bfe6396e28, -1, 0),
    Dint::new(0x94a03176acf82d45, 0xae4ba773da6bf754, -1, 0),
    Dint::new(0x9620d274aa290339, 0xe06a955a5b8e301d, -1, 0),
    Dint::new(0x97a116d7601c3515, 0xfc8b7184b21f2d50, -1, 0),
    Dint::new(0x9920fdb1c5d5783d, 0x9dd1eedf18a2e4df, -1, 0),
    Dint::new(0x9aa086170c0a8d86, 0x9ffa0d23f3c26c62, -1, 0),
    Dint::new(0x9c1faf1a9db554af, 0xdab6b478577e7be5, -1, 0),
    Dint::new(0x9d9e77d020a5bbe6, 0xdb895384528d0d60, -1, 0),
    Dint::new(0x9f1cdf4b76138b02, 0x98dbd3555ebcdefe, -1, 0),
    Dint::new(0xa09ae4a0bb300a19, 0x2f895f44a303cc0b, -1, 0),
    Dint::new(0xa21886e449b78316, 0xd29d23a624acd00c, -1, 0),
    Dint::new(0xa395c52ab8829dfc, 0x2be036401ba87cc2, -1, 0),
    Dint::new(0xa5129e88dc17976a, 0x82d9495ead5be348, -1, 0),
    Dint::new(0xa68f1213c73b5124, 0x17218792857f4c5a, -1, 0),
    Dint::new(0xa80b1ee0cb823c27, 0x3269f4702b88324a, -1, 0),
    Dint::new(0xa986c40579e11c0a, 0x8e3bdf8085321556, -1, 0),
    Dint::new(0xab020097a33da341, 0xc1654b64a0081b46, -1, 0),
    Dint::new(0xac7cd3ad58fee7f0, 0x811f953984eff83e, -1, 0),
    Dint::new(0xadf73c5ced9db0f3, 0x9a5318ac6fe94e4d, -1, 0),
    Dint::new(0xaf7139bcf5349ac6, 0x9fe5f4ea48965e2c, -1, 0),
    Dint::new(0xb0eacae4461013ed, 0x63c66682bae74898, -1, 0),
    Dint::new(0xb263eee9f93e3088, 0x695a5332090bb09b, -1, 0),
    Dint::new(0xb3dca4e56b1e54bb, 0x992d96e5021e3c37, -1, 0),
    Dint::new(0xb554ebee3bf0b58e, 0x971f4da709ad4378, -1, 0),
    Dint::new(0xb6ccc31c5065afee, 0x35ebacd79f209137, -1, 0),
    Dint::new(0xb8442987d22cf576, 0x9cc3ef36746de3b8, -1, 0),
    Dint::new(0xb9bb1e4930848ead, 0xcdb0531c4e58484b, -1, 0),
    Dint::new(0xbb31a07920c7b256, 0x55b92083658bb897, -1, 0),
    Dint::new(0xbca7af309efd7182, 0x0a4b0d21fc5036a5, -1, 0),
    Dint::new(0xbe1d4988ee67380c, 0xd1f90f79f46c7e01, -1, 0),
    Dint::new(0xbf926e9b9a0f2127, 0x91a1b5eb79658c67, -1, 0),
    Dint::new(0xc1071d8275561f9b, 0x721853f8e528a934, -1, 0),
    Dint::new(0xc27b55579c81f96d, 0xcdc2bd470675104d, -1, 0),
    Dint::new(0xc3ef1535754b168d, 0x3122c2a59efddc37, -1, 0),
    Dint::new(0xc5625c36af6a222f, 0xf4ff2895ab6ebe89, -1, 0),
    Dint::new(0xc6d5297645257e8d, 0x14d24739de27e2e9, -1, 0),
    Dint::new(0xc8477c0f7bde8a98, 0x004ce0246ad4fa74, -1, 0),
    Dint::new(0xc9b9531de49eb968, 0x4319e5ad5b0dcb84, -1, 0),
    Dint::new(0xcb2aadbd5ca47af5, 0xfaa3dfe675a65ee2, -1, 0),
    Dint::new(0xcc9b8b0a0deff5d4, 0x2e663b3c7555a6c3, -1, 0),
    Dint::new(0xce0bea206fcf9192, 0x3c540a9eec47af38, -1, 0),
    Dint::new(0xcf7bca1d476c516d, 0xa81290bdbaad62e4, -1, 0),
    Dint::new(0xd0eb2a1da855fefd, 0xb9302788604e88f1, -1, 0),
    Dint::new(0xd25a093ef50f2482, 0x721fc87ba1d42456, -1, 0),
    Dint::new(0xd3c8669edf98d680, 0x87967926fdcecec4, -1, 0),
    Dint::new(0xd536415b69fe4c54, 0x1df22346611c6b4b, -1, 0),
    Dint::new(0xd6a39892e6e04764, 0x3090d44db12c418c, -1, 0),
    Dint::new(0xd8106b63fa0048a0, 0xa573f2aa90434ba5, -1, 0),
    Dint::new(0xd97cb8ed98cb93f5, 0x2e349483e3fb2a6a, -1, 0),
    Dint::new(0xdae8804f0ae6015b, 0x362cb974182e3030, -1, 0),
    Dint::new(0xdc53c0a7eab49b35, 0x3ccca3982328ed8b, -1, 0),
    Dint::new(0xddbe791825e8099e, 0x1a5bd9269d408d7e, -1, 0),
    Dint::new(0xdf28a8bffe06ca56, 0xcce2634be2bf54df, -1, 0),
    Dint::new(0xe0924ec008f734fd, 0x8aa895d5bf3e84ea, -1, 0),
    Dint::new(0xe1fb6a3931894b38, 0xf7a1f9bd9ba13b6b, -1, 0),
    Dint::new(0xe363fa4cb8005482, 0x7b32c72e31824e51, -1, 0),
    Dint::new(0xe4cbfe1c329c453a, 0xd40e9e6b989f89e5, -1, 0),
    Dint::new(0xe63374c98e22f0b4, 0x2872ce1bfc7ad1cd, -1, 0),
    Dint::new(0xe79a5d770e6905dc, 0xf1b65cc5fd780262, -1, 0),
    Dint::new(0xe900b7474edad637, 0x431626c10485bdda, -1, 0),
    Dint::new(0xea66815d4304e6c8, 0x0cc39cfcc29960b1, -1, 0),
    Dint::new(0xebcbbadc371c4aaa, 0x1d90f780ae951140, -1, 0),
    Dint::new(0xed3062e7d086c6f0, 0xc71debc372b6f9d4, -1, 0),
    Dint::new(0xee9478a40e62bf86, 0x2a24164daec85ccb, -1, 0),
    Dint::new(0xeff7fb354a0eecb1, 0x527233b40d3432bb, -1, 0),
    Dint::new(0xf15ae9c037b1d8f0, 0x6c48e9e3420b0f1e, -1, 0),
    Dint::new(0xf2bd4369e6c126d3, 0x7f232aee178c6323, -1, 0),
    Dint::new(0xf41f0757c2889e84, 0x3c7f10db458c337c, -1, 0),
    Dint::new(0xf58034af92b102a7, 0x93fa6107c4327527, -1, 0),
    Dint::new(0xf6e0ca977bc6ac45, 0xe1079824233fef46, -1, 0),
    Dint::new(0xf840c835ffbfed66, 0xa9a56012067c570c, -1, 0),
    Dint::new(0xf9a02cb1fe833a0d, 0x08da894471de1a18, -1, 0),
    Dint::new(0xfafef732b66d1742, 0x0343fbf4a7d42af3, -1, 0),
    Dint::new(0xfc5d26dfc4d5cfda, 0x27c07c911290b8d1, -1, 0),
    Dint::new(0xfdbabae12696eea4, 0x02377c3799c052fa, -1, 0),
    Dint::new(0xff17b25f38907dad, 0x0a9c6ba50490539f, -1, 0),
    Dint::new(0x803a06415c170525, 0x6f53873e2f1477ff, 0, 0),
    Dint::new(0x80e7e43a61f5b6cb, 0x5ca183dc973abc22, 0, 0),
    Dint::new(0x819572af6decac84, 0x9fba97fdf0c4d24c, 0, 0),
    Dint::new(0x8242b1357110d372, 0x6fb2123fedfa6e22, 0, 0),
    Dint::new(0x82ef9f618dc5b70e, 0x91a965931f1a200a, 0, 0),
    Dint::new(0x839c3cc917ff6cb4, 0xbfd79717f2880abf, 0, 0),
    Dint::new(0x8448890195846099, 0x246efcff30cb064a, 0, 0),
    Dint::new(0x84f483a0be2f0403, 0x51917cac857fd5f5, 0, 0),
    Dint::new(0x85a02c3c7c2f5ca5, 0x327888fe4b62687b, 0, 0),
    Dint::new(0x864b826aec4c74e5, 0x85043222c9bdd18d, 0, 0),
    Dint::new(0x86f685c25e25acf5, 0x7e0b9b07548471a2, 0, 0),
    Dint::new(0x87a135d95473ec89, 0x4e091160e2430712, 0, 0),
    Dint::new(0x884b9246854ab50b, 0x4f14c8afe4560291, 0, 0),
    Dint::new(0x88f59aa0da591421, 0xb892ca8361d8c84c, 0, 0),
    Dint::new(0x899f4e7f712a765e, 0xc88302a31afce54a, 0, 0),
    Dint::new(0x8a48ad799b6759f3, 0x660558a02136130a, 0, 0),
    Dint::new(0x8af1b726df15e13c, 0x545f7d79ead8fa19, 0, 0),
    Dint::new(0x8b9a6b1ef6da4502, 0x21a6675f51580bc4, 0, 0),
    Dint::new(0x8c42c8f9d2372644, 0x101a5adbcb9ffb43, 0, 0),
    Dint::new(0x8cead04f95cdbf66, 0x4d49cbaf15aecd80, 0, 0),
    Dint::new(0x8d9280b89b9df49b, 0xde2d43c6b67a7cbe, 0, 0),
    Dint::new(0x8e39d9cd73464364, 0xbba4cfecbff54867, 0, 0),
    Dint::new(0x8ee0db26e24390f8, 0xaf0e2345f3bd24b4, 0, 0),
    Dint::new(0x8f87845de430d777, 0x9311a82459aa0f72, 0, 0),
    Dint::new(0x902dd50bab06b1b7, 0xb144016c7a30b39a, 0, 0),
    Dint::new(0x90d3ccc99f5ac58b, 0x09d1072e09b72292, 0, 0),
    Dint::new(0x91796b31609f0c54, 0x6714fe6925b78cc4, 0, 0),
    Dint::new(0x921eafdcc560f9c5, 0x33d0a284a8c954ad, 0, 0),
    Dint::new(0x92c39a65db88809d, 0x1f8481e704e4a767, 0, 0),
    Dint::new(0x93682a66e896f544, 0xb17821911e71c16e, 0, 0),
    Dint::new(0x940c5f7a69e5ce1c, 0x0001489a97671a42, 0, 0),
    Dint::new(0x94b0393b14e54156, 0xd6c7af02d5c16fd9, 0, 0),
    Dint::new(0x9553b743d75ac03f, 0xac0106650f4ef023, 0, 0),
    Dint::new(0x95f6d92fd79f4fba, 0xd9f8e1a446e973b9, 0, 0),
    Dint::new(0x96999e9a74ddbde3, 0xa7a7556c3b33abc1, 0, 0),
    Dint::new(0x973c071f4750b49c, 0xc0a03934f0cce19b, 0, 0),
    Dint::new(0x97de125a2080a8ed, 0xd243aa0843a2c144, 0, 0),
    Dint::new(0x987fbfe70b81a708, 0x19cec845ac87a5c6, 0, 0),
    Dint::new(0x99210f624d30facb, 0xc4b992a37fb9b9bd, 0, 0),
    Dint::new(0x99c200686472b4a8, 0x1ab42d43235757b6, 0, 0),
    Dint::new(0x9a6292960a6f0ab0, 0x7e92c655656e6b85, 0, 0),
    Dint::new(0x9b02c58832cf95c0, 0x698b94f50326a043, 0, 0),
    Dint::new(0x9ba298dc0bfc6a88, 0x9a5614e8ffbeac6f, 0, 0),
    Dint::new(0x9c420c2eff590e5f, 0xc7fd954194e6d8aa, 0, 0),
    Dint::new(0x9ce11f1eb18147b1, 0x3e93627de8fd5779, 0, 0),
    Dint::new(0x9d7fd1490285c9e3, 0xe25e39549638ae68, 0, 0),
    Dint::new(0x9e1e224c0e28bc94, 0x2cad377d5c9c35d8, 0, 0),
    Dint::new(0x9ebc11c62c1a1dfb, 0xcc141e10c6460c8b, 0, 0),
    Dint::new(0x9f599f55f0340061, 0xa88d5f46834bbf8d, 0, 0),
    Dint::new(0x9ff6ca9a2ab6a26d, 0x22cc118a0c118aa0, 0, 0),
    Dint::new(0xa0939331e8846237, 0x7cec6df5bea167cf, 0, 0),
    Dint::new(0xa12ff8bc735d8af6, 0x71acea2819360c35, 0, 0),
    Dint::new(0xa1cbfad9521bfd1b, 0x166c36e7bb3c402f, 0, 0),
    Dint::new(0xa267992848eeb0c0, 0x3b5167ee359a234e, 0, 0),
    Dint::new(0xa302d34959951243, 0x9443372e20d4377c, 0, 0),
    Dint::new(0xa39da8dcc39a38e5, 0x0ca9a8a720d4c69c, 0, 0),
    Dint::new(0xa4381983048ff747, 0xbf623cf5301a2dde, 0, 0),
    Dint::new(0xa4d224dcd849c5b0, 0x23d251cc8d7975cc, 0, 0),
    Dint::new(0xa56bca8b391785db, 0x189d39ffe11aaa2b, 0, 0),
    Dint::new(0xa6050a2f60002049, 0x8c33ebf3aa8501fb, 0, 0),
    Dint::new(0xa69de36ac4fbfadc, 0x9b3ad6e4022183d9, 0, 0),
    Dint::new(0xa73655df1f2f489e, 0x149f6e75993468a3, 0, 0),
    Dint::new(0xa7ce612e65243291, 0x6b2a39f856a69781, 0, 0),
    Dint::new(0xa86604facd04d969, 0x3463a2c2e6e9cc55, 0, 0),
    Dint::new(0xa8fd40e6ccd52ffd, 0x6cc14c4f53e2e82d, 0, 0),
    Dint::new(0xa99414951aacae5e, 0xd147625fda929af8, 0, 0),
    Dint::new(0xaa2a7fa8acefdd63, 0xb714ee81b53b4b9d, 0, 0),
    Dint::new(0xaac081c4ba89ba8a, 0xe1b3dfc4dbda9bfd, 0, 0),
    Dint::new(0xab561a8cbb24f410, 0xf17cee69b0d2ecde, 0, 0),
    Dint::new(0xabeb49a46764fd15, 0x1becda8089c1a94c, 0, 0),
    Dint::new(0xac800eafb91ef9a9, 0xf86ba0dde982fb59, 0, 0),
    Dint::new(0xad146952eb9282af, 0x44bf16268608db96, 0, 0),
    Dint::new(0xada859327ba24151, 0x9d30d4cfeb04f1fb, 0, 0),
    Dint::new(0xae3bddf3280c620d, 0x3d53817865422565, 0, 0),
    Dint::new(0xaecef739f1a2df10, 0xf74d099042e8f326, 0, 0),
    Dint::new(0xaf61a4ac1b83a1de, 0xa89a9b8f726b95bf, 0, 0),
    Dint::new(0xaff3e5ef2b507c06, 0x8c679e67fc462d51, 0, 0),
    Dint::new(0xb085baa8e966f6da, 0xe4cad00d5c94bcd2, 0, 0),
    Dint::new(0xb117227f6117f9f9, 0x8d8be132d576e614, 0, 0),
    Dint::new(0xb1a81d18e0df4889, 0x24784f32c3e3e5bd, 0, 0),
    Dint::new(0xb238aa1bfa9ad507, 0x8cc7d4bd05ffd5ae, 0, 0),
    Dint::new(0xb2c8c92f83c1eb87, 0xac9f7ebbc469ef59, 0, 0),
    Dint::new(0xb35879fa959c323c, 0x5d6635109164f740, 0, 0),
    Dint::new(0xb3e7bc248d78802e, 0xa156468ef6c18c60, 0, 0),
    Dint::new(0xb4768f550ce389fd, 0x4a85350f69018c55, 0, 0),
];

/// cos(2 pi i/2^11) for 0 <= i < 256, to nearest (cos.c `C`)
#[rustfmt::skip]
static C_ACC: [Dint; 256] = [
    Dint::new(0x8000000000000000, 0x0000000000000000, 1, 0),
    Dint::new(0xffffb10b10e80e95, 0x3031437d7eccb9df, 0, 0),
    Dint::new(0xfffec42c7454926b, 0x38e310779edfec68, 0, 0),
    Dint::new(0xfffd3964bc6275ba, 0x69fff9ae0dedb047, 0, 0),
    Dint::new(0xfffb10b4dc96dabb, 0xb47903f7a19f8ee2, 0, 0),
    Dint::new(0xfff84a1e29de8571, 0x8cc193c5d508e13f, 0, 0),
    Dint::new(0xfff4e5a25a8d095b, 0x43366df666fd54ff, 0, 0),
    Dint::new(0xfff0e343865bbb13, 0x5428ed0647c9e5d1, 0, 0),
    Dint::new(0xffec4304266865d9, 0x5657552366961732, 0, 0),
    Dint::new(0xffe704e71533c508, 0x53aa9423bb0adc21, 0, 0),
    Dint::new(0xffe128ef8e9fc17a, 0x7d209f32d42d864e, 0, 0),
    Dint::new(0xffdaaf212fed72db, 0x4fd8f038449ec436, 0, 0),
    Dint::new(0xffd3977ff7bae4e9, 0x664649b4d541b9c5, 0, 0),
    Dint::new(0xffcbe2104600a0a9, 0x5595ca3f421ae09c, 0, 0),
    Dint::new(0xffc38ed6dc0ef98b, 0x1c676208aa3be545, 0, 0),
    Dint::new(0xffba9dd8dc8b1e83, 0xccfed60a91097c48, 0, 0),
    Dint::new(0xffb10f1bcb6bef1d, 0x421e8edaaf59453e, 0, 0),
    Dint::new(0xffa6e2a58df6947d, 0xd2c665c2da3e7844, 0, 0),
    Dint::new(0xff9c187c6abade6a, 0x1e1862cca089938b, 0, 0),
    Dint::new(0xff90b0a7098f6443, 0x2dabd3195a05710f, 0, 0),
    Dint::new(0xff84ab2c738d6a03, 0x519c314973ccae6b, 0, 0),
    Dint::new(0xff780814130c893c, 0x3ea4f30adda3016f, 0, 0),
    Dint::new(0xff6ac765b39e1e19, 0x1b9d5851979f28fb, 0, 0),
    Dint::new(0xff5ce92982087867, 0x50a7bb6a6ee3b0f1, 0, 0),
    Dint::new(0xff4e6d680c41d0a9, 0x0f668633f1ab858a, 0, 0),
    Dint::new(0xff3f542a416b0134, 0xb085c1828f69296a, 0, 0),
    Dint::new(0xff2f9d7971ca0364, 0x27e31939e2eec09c, 0, 0),
    Dint::new(0xff1f495f4ec430d7, 0xf5971326a3540ea9, 0, 0),
    Dint::new(0xff0e57e5ead848d1, 0x1f1901544271c3f8, 0, 0),
    Dint::new(0xfefcc917b99839a5, 0xe0abd3a9b64df725, 0, 0),
    Dint::new(0xfeea9cff8fa2ae54, 0xec34413e87ef2740, 0, 0),
    Dint::new(0xfed7d3a8a29c603b, 0x2f88b949a72ff96c, 0, 0),
    Dint::new(0xfec46d1e89292cf0, 0x41390efdc726e9ef, 0, 0),
    Dint::new(0xfeb0696d3ae4f04d, 0xb7b6cc53c3abc817, 0, 0),
    Dint::new(0xfe9bc8a1105c22a5, 0xd3af6ee4f2101c20, 0, 0),
    Dint::new(0xfe868ac6c3043b2e, 0x0b4f70c910505e10, 0, 0),
    Dint::new(0xfe70afeb6d33d6a2, 0x2907cf2b3f6feac2, 0, 0),
    Dint::new(0xfe5a381c8a1aa224, 0xd54faa364b7da8f6, 0, 0),
    Dint::new(0xfe432367f5b90a62, 0x87b8875373a818a4, 0, 0),
    Dint::new(0xfe2b71dbecd7aefc, 0x008598c2c429caf7, 0, 0),
    Dint::new(0xfe1323870cfe9a3d, 0x90cd1d959db674ef, 0, 0),
    Dint::new(0xfdfa3878546c3d28, 0x9bfe5c51e91cbdcd, 0, 0),
    Dint::new(0xfde0b0bf220c2fd4, 0xe276d247626a23fd, 0, 0),
    Dint::new(0xfdc68c6b356db62f, 0x499ddb331d19539d, 0, 0),
    Dint::new(0xfdabcb8caeba091b, 0xfac7397cc07a6470, 0, 0),
    Dint::new(0xfd906e340eaa6401, 0xd6e270740a186977, 0, 0),
    Dint::new(0xfd747472367dd6c5, 0x61beb8cd2696fc78, 0, 0),
    Dint::new(0xfd57de5867eedc39, 0x6c696582f346fd91, 0, 0),
    Dint::new(0xfd3aabf84528b50b, 0xeae6bd951c1dabbe, 0, 0),
    Dint::new(0xfd1cdd63d0bc8735, 0x863b87258f11ad7e, 0, 0),
    Dint::new(0xfcfe72ad6d9641f2, 0xa06fab9f9d106709, 0, 0),
    Dint::new(0xfcdf6be7def1464c, 0xa4e064308f4999f4, 0, 0),
    Dint::new(0xfcbfc926484cd43a, 0xa3e22b4d38917e73, 0, 0),
    Dint::new(0xfc9f8a7c2d603c60, 0x5d582cac7cb4391c, 0, 0),
    Dint::new(0xfc7eaffd720ed673, 0x02880268f2e62955, 0, 0),
    Dint::new(0xfc5d39be5a5bbc4b, 0x1c0d254b6c8da4bd, 0, 0),
    Dint::new(0xfc3b27d38a5d49ab, 0x256778ffcb5c1769, 0, 0),
    Dint::new(0xfc187a52063060c2, 0x9433b49289417ea2, 0, 0),
    Dint::new(0xfbf5314f31eb7375, 0x25aafd7fdba12c5f, 0, 0),
    Dint::new(0xfbd14ce0d191516e, 0x7190c94899dff1b8, 0, 0),
    Dint::new(0xfbaccd1d0903bb09, 0xe63ae8632b84473c, 0, 0),
    Dint::new(0xfb87b21a5bf5b917, 0x75df66f0ec3dd459, 0, 0),
    Dint::new(0xfb61fbefadddb985, 0x61ce9d5ef5a81487, 0, 0),
    Dint::new(0xfb3baab441e770f7, 0xb4b54683879c9c17, 0, 0),
    Dint::new(0xfb14be7fbae58156, 0x2172a361fd2a722f, 0, 0),
    Dint::new(0xfaed376a1b42e559, 0x2079880c450348ac, 0, 0),
    Dint::new(0xfac5158bc4f4211f, 0x4a188aa367f90ab1, 0, 0),
    Dint::new(0xfa9c58fd796837d4, 0x10655ecd5cc771d8, 0, 0),
    Dint::new(0xfa7301d859796671, 0x1fe196a53fb5b237, 0, 0),
    Dint::new(0xfa491035e55da3a3, 0xd24377c77a591e24, 0, 0),
    Dint::new(0xfa1e842ffc96e4e0, 0x431c393c7f62da65, 0, 0),
    Dint::new(0xf9f35de0dde328ab, 0xba5dbf4510eddc8f, 0, 0),
    Dint::new(0xf9c79d63272c4628, 0x4504ae08d19b2980, 0, 0),
    Dint::new(0xf99b42d1d57781eb, 0x78685d850f80ecdc, 0, 0),
    Dint::new(0xf96e4e4844d4e82a, 0x80e8c17bf80e8f02, 0, 0),
    Dint::new(0xf940bfe2304e6c45, 0xc0e2a1352ed7f292, 0, 0),
    Dint::new(0xf91297bbb1d6cdbe, 0x68fc6e4d6a920bd2, 0, 0),
    Dint::new(0xf8e3d5f1423842a0, 0x9701914c7f8fbcd7, 0, 0),
    Dint::new(0xf8b47a9fb902e76c, 0xac9f07f54ff5bc14, 0, 0),
    Dint::new(0xf88485e44c7af48a, 0xb36a9dfaadafc1e1, 0, 0),
    Dint::new(0xf853f7dc9186b952, 0xc7adc6b4988891bb, 0, 0),
    Dint::new(0xf822d0a67b9c5cb5, 0xa776175bd284fe05, 0, 0),
    Dint::new(0xf7f110605caf6390, 0xa76f7efc19aed41c, 0, 0),
    Dint::new(0xf7beb728e51dfcb8, 0x730785813f78aa1e, 0, 0),
    Dint::new(0xf78bc51f239e12c6, 0x214cffcee9dd33ca, 0, 0),
    Dint::new(0xf7583a62852a23b2, 0x4becad887680c197, 0, 0),
    Dint::new(0xf7241712d4edde49, 0xf99107e50d631330, 0, 0),
    Dint::new(0xf6ef5b503c328589, 0x50ca117eb18beed7, 0, 0),
    Dint::new(0xf6ba073b424b19e8, 0x2c791f59cc1ffc23, 0, 0),
    Dint::new(0xf6841af4cc8048a4, 0xce8c455197cdf8a7, 0, 0),
    Dint::new(0xf64d969e1dfc2119, 0x119d358de0493956, 0, 0),
    Dint::new(0xf6167a58d7b59026, 0x9dc7e5954c5a8f24, 0, 0),
    Dint::new(0xf5dec646f85ba1c6, 0xc8c615e72768d6b5, 0, 0),
    Dint::new(0xf5a67a8adc4088ca, 0xed0dd4bf62edd13f, 0, 0),
    Dint::new(0xf56d97473d446cda, 0x275a2bbb2bab6c8a, 0, 0),
    Dint::new(0xf5341c9f32bffeb9, 0x8da64484aaa0febc, 0, 0),
    Dint::new(0xf4fa0ab6316ed2ec, 0x163c5c7f03b718c5, 0, 0),
    Dint::new(0xf4bf61b00b5982b7, 0x890ac4aafa6a37bf, 0, 0),
    Dint::new(0xf48421b0efbf939b, 0xf8f9d3b87d11fd52, 0, 0),
    Dint::new(0xf4484add6b01254b, 0x667e06866c07c369, 0, 0),
    Dint::new(0xf40bdd5a6688662f, 0x5019794a1f5896e5, 0, 0),
    Dint::new(0xf3ced94d28b2ce8a, 0x18ef535a7ffa7a3d, 0, 0),
    Dint::new(0xf3913edb54ba2242, 0x50f29b4b49f31c37, 0, 0),
    Dint::new(0xf3530e2aea9d3966, 0x0d981acdcf6bc3e4, 0, 0),
    Dint::new(0xf314476247088f74, 0xa5486bdc455d56a2, 0, 0),
    Dint::new(0xf2d4eaa8233e997d, 0x431be53f92ece9e6, 0, 0),
    Dint::new(0xf294f82394ffe320, 0xebadcdbf915e8f6c, 0, 0),
    Dint::new(0xf2546ffc0e72f286, 0xaf0eed81e8c51e55, 0, 0),
    Dint::new(0xf21352595e0bf350, 0xe7112e89103cc0c7, 0, 0),
    Dint::new(0xf1d19f63ae7428a2, 0x844e6a35ddc2b713, 0, 0),
    Dint::new(0xf18f574386712643, 0x8f6bac72988088b0, 0, 0),
    Dint::new(0xf14c7a21c8cbd0f4, 0x2730081c758fb42b, 0, 0),
    Dint::new(0xf1090827b43725fd, 0x67127db35b287316, 0, 0),
    Dint::new(0xf0c5017ee336ca0f, 0xc4e557b119ef3185, 0, 0),
    Dint::new(0xf08066514c055f7e, 0x973ea9903ed5125f, 0, 0),
    Dint::new(0xf03b36c9407aa3e8, 0x992d39ec5c561d28, 0, 0),
    Dint::new(0xeff573116df1555d, 0x62aef7b55319d1d4, 0, 0),
    Dint::new(0xefaf1b54dd2cdf0f, 0xf03a18a5e16ab641, 0, 0),
    Dint::new(0xef682fbef23ecda6, 0x767c0e8ad33bc085, 0, 0),
    Dint::new(0xef20b07b6c6c0b37, 0xe2398bf0eeb28cde, 0, 0),
    Dint::new(0xeed89db66611e307, 0x86f8c20fb664b01b, 0, 0),
    Dint::new(0xee8ff79c548acd0f, 0xa1d2c3d018a9279f, 0, 0),
    Dint::new(0xee46be5a0813016b, 0x7872773830d368be, 0, 0),
    Dint::new(0xedfcf21cabacd3b1, 0xfee6a1eebfa13b4a, 0, 0),
    Dint::new(0xedb29311c504d652, 0x11815196b9fbf5df, 0, 0),
    Dint::new(0xed67a1673455c601, 0x7289102076a125e5, 0, 0),
    Dint::new(0xed1c1d4b344c3d4f, 0xddffe98c4f8aa031, 0, 0),
    Dint::new(0xecd006ec59ea306f, 0xa8392eb238578ab0, 0, 0),
    Dint::new(0xec835e79946a3145, 0x7e610231ac1d6181, 0, 0),
    Dint::new(0xec3624222d227bd1, 0x0278047ae3dd0889, 0, 0),
    Dint::new(0xebe85815c767cb00, 0x1e99ccb9adc62ca6, 0, 0),
    Dint::new(0xeb99fa84606ff5ff, 0x0dae311e656e0661, 0, 0),
    Dint::new(0xeb4b0b9e4f345617, 0x39e39c6c2ab3655d, 0, 0),
    Dint::new(0xeafb8b944453f52f, 0x3383bbb5156bf1d7, 0, 0),
    Dint::new(0xeaab7a9749f584fe, 0x24db98ad3a0647a1, 0, 0),
    Dint::new(0xea5ad8d8c3a91f05, 0x4a0ca5ea449b1c83, 0, 0),
    Dint::new(0xea09a68a6e49cd62, 0x15ad45b4a1b5e823, 0, 0),
    Dint::new(0xe9b7e3de5fdedc8b, 0xcd24d4bd1056c826, 0, 0),
    Dint::new(0xe9659107077cf60f, 0x89a92b199adfbafa, 0, 0),
    Dint::new(0xe912ae372d27045d, 0xacb1c26a06e5ae02, 0, 0),
    Dint::new(0xe8bf3ba1f1aedfbb, 0xf8972affb3d98e1f, 0, 0),
    Dint::new(0xe86b397ace95c46f, 0x9fec1e78c4376186, 0, 0),
    Dint::new(0xe816a7f595ec9232, 0xbfe8378abfb87b6f, 0, 0),
    Dint::new(0xe7c187467233d508, 0xdbfb0fe56c6f80fe, 0, 0),
    Dint::new(0xe76bd7a1e63b9786, 0x125129529d48a92f, 0, 0),
    Dint::new(0xe715993ccd02fe9c, 0xe2ba81b9ce96e02e, 0, 0),
    Dint::new(0xe6becc4c5997af06, 0x82fcedb4c6434d76, 0, 0),
    Dint::new(0xe667710616f4fc59, 0xdd2a3e32c3859960, 0, 0),
    Dint::new(0xe60f879fe7e2e1e5, 0x7613b68f6ab03130, 0, 0),
    Dint::new(0xe5b7105006d4c560, 0x9b695cd67c93bd79, 0, 0),
    Dint::new(0xe55e0b4d05c80388, 0x5a7c210a3a15e7ea, 0, 0),
    Dint::new(0xe50478cdce2246bc, 0xe1f5a58c80292554, 0, 0),
    Dint::new(0xe4aa5909a08fa7b4, 0x122785ae67f5515d, 0, 0),
    Dint::new(0xe44fac3814e09856, 0x20d63b5b9e3cd6ac, 0, 0),
    Dint::new(0xe3f4729119e798d9, 0x56992551ae074e99, 0, 0),
    Dint::new(0xe398ac4cf556b732, 0x0d1197dc12c63176, 0, 0),
    Dint::new(0xe33c59a4439cd8ec, 0x36563e2ffad8351a, 0, 0),
    Dint::new(0xe2df7acff7c2cf83, 0xd6fe4dd22e60a4a2, 0, 0),
    Dint::new(0xe28210095b483751, 0xfd39138aa2d508ed, 0, 0),
    Dint::new(0xe224198a0e002123, 0xe0521df01a1be6f5, 0, 0),
    Dint::new(0xe1c5978c05ed8691, 0xf4e8a8372f8c5810, 0, 0),
    Dint::new(0xe1668a498f1f892c, 0xe2f9d4600f4d0325, 0, 0),
    Dint::new(0xe106f1fd4b8d7c96, 0x6ba8a9d9ba877899, 0, 0),
    Dint::new(0xe0a6cee232f2bb9c, 0x6d6c98fe79817946, 0, 0),
    Dint::new(0xe046213392aa486c, 0x55ff6038a5197367, 0, 0),
    Dint::new(0xdfe4e92d0d8a37f5, 0x720588ff6547d884, 0, 0),
    Dint::new(0xdf83270a9bbee890, 0xab01350f013d78dd, 0, 0),
    Dint::new(0xdf20db088aa60404, 0x64a58b2f103485dd, 0, 0),
    Dint::new(0xdebe05637ca94cfb, 0x4b19aa71fec3ae6d, 0, 0),
    Dint::new(0xde5aa65869193805, 0x04248f15548f69ca, 0, 0),
    Dint::new(0xddf6be249c075037, 0xd597b10a01676659, 0, 0),
    Dint::new(0xdd924d05b620678a, 0x739c45b982193b5e, 0, 0),
    Dint::new(0xdd2d5339ac8692fd, 0x49c6e0ea76cbcaac, 0, 0),
    Dint::new(0xdcc7d0fec8aaf2aa, 0xb2069fd0b482b4e8, 0, 0),
    Dint::new(0xdc61c693a82745d5, 0xaca8017e375b64e5, 0, 0),
    Dint::new(0xdbfb34373c974b0e, 0xccb7fd40d543f4a1, 0, 0),
    Dint::new(0xdb941a28cb71ec87, 0x2c19b63253da43fc, 0, 0),
    Dint::new(0xdb2c78a7ede238a9, 0x5a98479cbef2ecbc, 0, 0),
    Dint::new(0xdac44ff490a02710, 0x5b267c1bcff0ab62, 0, 0),
    Dint::new(0xda5ba04ef3c929f4, 0xe257bde73d83dc1a, 0, 0),
    Dint::new(0xd9f269f7aab88c29, 0x28e81dcb6dab91ac, 0, 0),
    Dint::new(0xd988ad2f9bdf9bbb, 0xc4e4dc69fc2fff6f, 0, 0),
    Dint::new(0xd91e6a38009da15a, 0x1bb35ad6d2e74b67, 0, 0),
    Dint::new(0xd8b3a1526517a48b, 0x1ed1a8ff78f1b632, 0, 0),
    Dint::new(0xd84852c0a80ffcdb, 0x24b9fe00663574a4, 0, 0),
    Dint::new(0xd7dc7ec4fabdb011, 0xced12d2899b803db, 0, 0),
    Dint::new(0xd77025a1e0a39d8b, 0x0cb78e80e67ba1b8, 0, 0),
    Dint::new(0xd703479a2f6776cc, 0x6cb3bfd65b38562b, 0, 0),
    Dint::new(0xd695e4f10ea88570, 0x083f082b570611d7, 0, 0),
    Dint::new(0xd627fde9f7d63e7e, 0x7afbefc05e9f7d99, 0, 0),
    Dint::new(0xd5b992c8b606a351, 0x7190b755535d4f18, 0, 0),
    Dint::new(0xd54aa3d165cc7018, 0x7d00ae97abaa4096, 0, 0),
    Dint::new(0xd4db3148750d1819, 0xf630e8b6dac83e69, 0, 0),
    Dint::new(0xd46b3b72a2d68fc9, 0xdc4663a3168698d2, 0, 0),
    Dint::new(0xd3fac294ff34e4d0, 0xb77d4f6bd0ee8591, 0, 0),
    Dint::new(0xd389c6f4eb07a41c, 0xa8faac741a6394dc, 0, 0),
    Dint::new(0xd31848d817d70e16, 0xeeeaddb72f00e0dd, 0, 0),
    Dint::new(0xd2a6488487a91918, 0x4300fd1c1ce507e5, 0, 0),
    Dint::new(0xd233c6408cd64236, 0x981ba7e42537275f, 0, 0),
    Dint::new(0xd1c0c252c9de2c86, 0xda7485a5aeffeb4c, 0, 0),
    Dint::new(0xd14d3d02313c0eed, 0x744fea20e8abef92, 0, 0),
    Dint::new(0xd0d93696053af098, 0x77a18eb13d2ecde5, 0, 0),
    Dint::new(0xd064af55d7c9b43e, 0x6b8a685f6cb61c21, 0, 0),
    Dint::new(0xcfefa7898a4ef23c, 0xdaf200dd81212d10, 0, 0),
    Dint::new(0xcf7a1f794d7ca1b1, 0xdfcb60445c1bf973, 0, 0),
    Dint::new(0xcf04176da12390ac, 0x04d27090f10c454e, 0, 0),
    Dint::new(0xce8d8faf5406ab8b, 0xf5babff66def7892, 0, 0),
    Dint::new(0xce16888783ae13b3, 0x93e391861a034684, 0, 0),
    Dint::new(0xcd9f023f9c3a059e, 0x23af31db7179a4aa, 0, 0),
    Dint::new(0xcd26fd2158358e7d, 0x649474e36b8db9d3, 0, 0),
    Dint::new(0xccae7976c0691177, 0x83e907fbd7aaf0b0, 0, 0),
    Dint::new(0xcc35778a2bac9ca1, 0xf839ce18e08bfb50, 0, 0),
    Dint::new(0xcbbbf7a63eba0dd5, 0x70cbb7f3343451be, 0, 0),
    Dint::new(0xcb41fa15ebff0777, 0x2293661be51140ab, 0, 0),
    Dint::new(0xcac77f24736eb553, 0xd9944be1631846d8, 0, 0),
    Dint::new(0xca4c871d625361a9, 0x5328edeb3e6784de, 0, 0),
    Dint::new(0xc9d1124c931fda7a, 0x8335241be1693225, 0, 0),
    Dint::new(0xc95520fe2d40a74b, 0x83b0e96e1249c2b0, 0, 0),
    Dint::new(0xc8d8b37ea4ed0f62, 0x0b562c00b34ee771, 0, 0),
    Dint::new(0xc85bca1abaf7f0a7, 0x65862939b83382e0, 0, 0),
    Dint::new(0xc7de651f7ca06749, 0x02b31bc86877fd2c, 0, 0),
    Dint::new(0xc76084da43624634, 0xd5c149509e9059f1, 0, 0),
    Dint::new(0xc6e22998b4c6608e, 0xcfe6c1b1a6b4e2a4, 0, 0),
    Dint::new(0xc66353a8c232a43c, 0xe993503baf5afb41, 0, 0),
    Dint::new(0xc5e40358a8ba05a7, 0x43da25d99267326b, 0, 0),
    Dint::new(0xc56438f6f0ec3cca, 0x0ab4906075507e74, 0, 0),
    Dint::new(0xc4e3f4d26ea553b6, 0xdd40950cf1ed92fa, 0, 0),
    Dint::new(0xc463373a40dd06a3, 0x9dd768f30ca8e85c, 0, 0),
    Dint::new(0xc3e2007dd175f5a4, 0xa87e78136665cdb2, 0, 0),
    Dint::new(0xc36050ecd50ca830, 0x8ac9e1386e4cbabb, 0, 0),
    Dint::new(0xc2de28d74ac6628b, 0x74c8f010d986a9e0, 0, 0),
    Dint::new(0xc25b888d7c1fcd38, 0xb7041e9bc8c18b0d, 0, 0),
    Dint::new(0xc1d8705ffcbb6e90, 0xbdf0715cb8b20bd7, 0, 0),
    Dint::new(0xc154e09faa2ff69a, 0x17858573216e0a22, 0, 0),
    Dint::new(0xc0d0d99dabd65d44, 0x2bda5328933c854a, 0, 0),
    Dint::new(0xc04c5bab7297d322, 0x6dd06968e0ed1957, 0, 0),
    Dint::new(0xbfc7671ab8bb84c6, 0xe4e62d86dd136e78, 0, 0),
    Dint::new(0xbf41fc3d81b430db, 0x0d46655d6b012455, 0, 0),
    Dint::new(0xbebc1b6619ed9116, 0x2715ef03f8543355, 0, 0),
    Dint::new(0xbe35c4e716999630, 0x29d7f7b67d43b177, 0, 0),
    Dint::new(0xbdaef913557d76f0, 0xac85320f528d6d5d, 0, 0),
    Dint::new(0xbd27b83dfcbe9279, 0x2ea36923d5d8e213, 0, 0),
    Dint::new(0xbca002ba7aaf25ea, 0x4a48496734be336d, 0, 0),
    Dint::new(0xbc17d8dc859ad583, 0x727c405ffc73af56, 0, 0),
    Dint::new(0xbb8f3af81b93095c, 0xfce8d84068e825b6, 0, 0),
    Dint::new(0xbb062961823b1ddc, 0x5120e35e1c1a250c, 0, 0),
    Dint::new(0xba7ca46d46946802, 0x33201477347447d8, 0, 0),
    Dint::new(0xb9f2ac703cca0db3, 0x39db32d014440024, 0, 0),
    Dint::new(0xb96841bf7ffcb21a, 0x9de1e3b22b8bf4db, 0, 0),
    Dint::new(0xb8dd64b0720df647, 0xa726f4f0828585c9, 0, 0),
    Dint::new(0xb8521598bb6bce26, 0x1c041d1ea5fb3fdb, 0, 0),
    Dint::new(0xb7c654ce4adba9f2, 0x2e7a35723f3ed035, 0, 0),
    Dint::new(0xb73a22a755457448, 0x7f86f63bb23f496a, 0, 0),
    Dint::new(0xb6ad7f7a557e64f2, 0xeb2d28ef943dc88c, 0, 0),
    Dint::new(0xb6206b9e0c13a892, 0xea7c015f12b987f7, 0, 0),
    Dint::new(0xb592e7697f14dd4a, 0x737dd2824b608d13, 0, 0),
];
