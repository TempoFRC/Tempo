// Correctly rounded atan2, ported from CORE-MATH:
// src/binary64/atan2/atan2.c, Copyright (c) 2024-2025 Paul Zimmermann and
// Alexei Sibidanov, and src/binary64/atan2/tint.h, Copyright (c) 2023-2024
// Paul Zimmermann and Alexei Sibidanov. MIT license; see
// rust/core/LICENSES/core-math.txt.

use super::fma::{fma, prod_err};
use super::{fast_sum, fast_two_sum};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

/// pi = PI + PI_L to 2^-108.041
const PI_L: f64 = 1.2246467991473532e-16; // 0x1.1a62633145c07p-53
/// pi/2 = FRAC_PI_2 + PI_OVER2_L to 2^-109.041
const PI_OVER2_L: f64 = 6.123233995736766e-17; // 0x1.1a62633145c07p-54

/// (-1)^sgn (h/2^64 + m/2^128 + l/2^192) 2^ex, h's top bit set unless the
/// value is zero
#[derive(Clone, Copy)]
struct Tint {
    h: u64,
    m: u64,
    l: u64,
    ex: i64,
    sgn: u64,
}

impl Tint {
    const fn new(h: u64, m: u64, l: u64, ex: i64, sgn: u64) -> Self {
        Tint { h, m, l, ex, sgn }
    }

    /// the upper 128 bits of the significand
    fn hm(&self) -> u128 {
        (u128::from(self.h) << 64) | u128::from(self.m)
    }

    fn set_hm(&mut self, v: u128) {
        self.h = (v >> 64) as u64;
        self.m = v as u64;
    }
}

const TINT_ZERO: Tint = Tint::new(0, 0, 0, -1076, 0);
const TINT_ONE: Tint = Tint::new(0x8000_0000_0000_0000, 0, 0, 1, 0);
/// pi to 2^-196.96
const TINT_PI: Tint = Tint::new(
    0xc90fdaa22168c234,
    0xc4c6628b80dc1cd1,
    0x29024e088a67cc74,
    2,
    0,
);
/// pi/2 to 2^-197.96
const TINT_PI2: Tint = Tint::new(
    0xc90fdaa22168c234,
    0xc4c6628b80dc1cd1,
    0x29024e088a67cc74,
    1,
    0,
);

/// a * b within 10 ulps of the 192-bit result
fn mul_tint(a: &Tint, b: &Tint) -> Tint {
    let mut r = Tint::new(0, 0, 0, a.ex + b.ex, a.sgn ^ b.sgn);
    let (ah, am, al) = (u128::from(a.h), u128::from(a.m), u128::from(a.l));
    let (bh, bm, bl) = (u128::from(b.h), u128::from(b.m), u128::from(b.l));
    let rh = ah * bh;
    let rm1 = ah * bm;
    let rm2 = am * bh;
    let rl1 = ah * bl;
    let rl2 = am * bm;
    let rl3 = al * bh;
    r.h = (rh >> 64) as u64;
    r.m = rh as u64;
    // accumulate rm1
    r.l = rm1 as u64;
    let h = (rm1 >> 64) as u64;
    r.m = r.m.wrapping_add(h);
    r.h += u64::from(r.m < h);
    // accumulate rm2
    let l = rm2 as u64;
    let h = (rm2 >> 64) as u64;
    r.l = r.l.wrapping_add(l);
    let mut cm = u64::from(r.l < l);
    r.m = r.m.wrapping_add(h);
    r.h += u64::from(r.m < h);
    // accumulate rl1 + rl2 + rl3
    let rl = (rl1 >> 64) + (rl2 >> 64) + (rl3 >> 64);
    let l = rl as u64;
    cm += (rl >> 64) as u64;
    r.l = r.l.wrapping_add(l);
    cm += u64::from(r.l < l);
    // accumulate cm
    r.m = r.m.wrapping_add(cm);
    r.h += u64::from(r.m < cm);
    if r.h >> 63 == 0 {
        r.h = (r.h << 1) | (r.m >> 63);
        r.m = (r.m << 1) | (r.l >> 63);
        r.l <<= 1;
        r.ex -= 1;
    }
    r
}

/// -1, 0 or 1 as |a| <, = or > |b|
fn cmp_tint_abs(a: &Tint, b: &Tint) -> i32 {
    if a.h == 0 {
        return if b.h == 0 { 0 } else { -1 };
    }
    if b.h == 0 {
        return 1;
    }
    a.ex.cmp(&b.ex)
        .then(a.hm().cmp(&b.hm()))
        .then(a.l.cmp(&b.l)) as i32
}

/// b's significand shifted right by k bits
fn rshift(b: &Tint, k: u64) -> (u128, u64) {
    let bh = b.hm();
    let bl = b.l;
    match k {
        0 => (bh, bl),
        1..=63 => (bh >> k, ((bh << (64 - k)) as u64) | (bl >> k)),
        64 => (bh >> 64, bh as u64),
        65..=127 => (bh >> k, (bh >> (k - 64)) as u64),
        128..=191 => (0, (bh >> (k - 64)) as u64),
        _ => (0, 0),
    }
}

/// the significand (h, l) shifted left by k bits
fn lshift(h: u128, l: u64, k: u64) -> (u128, u64) {
    match k {
        0 => (h, l),
        1..=63 => ((h << k) | u128::from(l >> (64 - k)), l << k),
        64 => ((h << 64) | u128::from(l), 0),
        65..=127 => ((h << k) | (u128::from(l) << (k - 64)), 0),
        128..=191 => (u128::from(l) << (k - 64), 0),
        _ => (0, 0),
    }
}

/// leading zeros of the 192-bit significand (h, l), which is nonzero
fn clz192(h: u128, l: u64) -> u64 {
    let th = (h >> 64) as u64;
    if th != 0 {
        u64::from(th.leading_zeros())
    } else if h != 0 {
        64 + u64::from((h as u64).leading_zeros())
    } else {
        128 + u64::from(l.leading_zeros())
    }
}

/// a + b within 2 ulps
fn add_tint(a: &Tint, b: &Tint) -> Tint {
    let (a, b) = match cmp_tint_abs(a, b) {
        0 => {
            if a.sgn ^ b.sgn != 0 {
                return TINT_ZERO;
            }
            let mut r = *a;
            r.ex += 1;
            return r;
        }
        -1 => (b, a),
        _ => (a, b),
    };
    // |a| > |b|, so a.ex >= b.ex
    let sh = (a.ex - b.ex) as u64;
    let (th, tl) = rshift(b, sh);
    let mut r = Tint::new(0, 0, 0, 0, a.sgn);
    if a.sgn ^ b.sgn != 0 {
        let l = a.l.wrapping_sub(tl);
        let h = a.hm().wrapping_sub(th).wrapping_sub(u128::from(l > a.l));
        let ex = clz192(h, l);
        if ex <= 1 || sh == 0 {
            let (h, l) = lshift(h, l, ex);
            r.set_hm(h);
            r.l = l;
            r.ex = a.ex - ex as i64;
        } else {
            // only for sh = 1: shift a and b left before subtracting
            let (bh, bl) = lshift(b.hm(), b.l, ex - sh);
            let (ah, al) = lshift(a.hm(), a.l, ex);
            let l = al.wrapping_sub(bl);
            let h = ah.wrapping_sub(bh).wrapping_sub(u128::from(l > al));
            let ex1 = clz192(h, l);
            let (h, l) = lshift(h, l, ex1);
            r.set_hm(h);
            r.l = l;
            r.ex = a.ex - (ex + ex1) as i64;
        }
    } else {
        let ah = a.hm();
        let al = a.l;
        let l = al.wrapping_add(tl);
        let cl = u64::from(l < al);
        let mut h = ah.wrapping_add(th);
        let mut ch = u64::from(h < ah);
        h = h.wrapping_add(u128::from(cl));
        ch += u64::from(h < u128::from(cl));
        if ch != 0 {
            r.ex = a.ex + 1;
            r.l = (((h as u64) & 1) << 63) | (l >> 1);
            r.set_hm((u128::from(ch) << 127) | (h >> 1));
        } else {
            r.ex = a.ex;
            r.set_hm(h);
            r.l = l;
        }
    }
    r
}

/// a nonzero finite double as a Tint, exactly
fn tint_from_f64(x: f64) -> Tint {
    let bits = x.to_bits();
    let ax = bits & 0x7fff_ffff_ffff_ffff;
    let e = (ax >> 52) as i64;
    if e != 0 {
        Tint::new((1 << 63) | (ax << 11), 0, 0, e - 0x3fe, bits >> 63)
    } else {
        let lz = ax.leading_zeros();
        Tint::new(ax << lz, 0, 0, -0x3f2 - i64::from(lz), bits >> 63)
    }
}

/// a rounded to the nearest double; err bounds the error of a.l in ulps
/// (zero for an exact value)
fn tint_to_f64(a: &Tint, err: u64) -> f64 {
    let sign = if a.sgn != 0 { -1.0 } else { 1.0 };
    if a.ex >= 1025 {
        return sign * f64::INFINITY;
    }
    const TINY: f64 = 5e-324; // 0x1p-1074
    if a.ex <= -1074 {
        if a.ex < -1074 {
            return sign * TINY * 0.5;
        }
        let mid = a.h == 1 << 63 && a.m == 0 && a.l == 0;
        return sign * TINY * if mid { 0.5 } else { 0.75 };
    }
    let (mut hh, mut mm, mut ll) = (a.h, a.m, a.l);
    let mut ex = a.ex;
    let mut low = hh & 0x7ff;
    if ex <= -1022 {
        // subnormal
        let sh = (-1021 - ex) as u32; // 1 <= sh <= 52
        ll = (mm << (64 - sh)) | (ll >> sh) | u64::from(ll > 0);
        mm = (hh << (64 - sh)) | (mm >> sh);
        hh >>= sh;
        low = hh & 0x7ff;
        ex += i64::from(sh);
    }
    let h = (hh >> 11) as f64;
    let l = if err == 0 {
        0.0
    } else if low < 0x400 {
        0.25
    } else if low > 0x400 {
        0.75
    } else if mm == 0 && ll == 0 {
        0.5
    } else {
        0.75
    };
    let h = fma(l, sign, sign * h) * 2.220446049250313e-16; // 0x1p-52

    // -1021 <= ex <= 1024: 2^(ex - 1) is a normal double
    h * f64::from_bits(((ex - 1 + 1023) as u64) << 52)
}

/// 1/a to 2^-103.9 absolute for 1 <= 1/a <= 2
fn inv_tint(a: &Tint) -> Tint {
    let mut x = tint_to_f64(a, 0);
    let subnormal = x.abs() < 2.2250738585072014e-308; // 0x1p-1022
    if subnormal {
        x *= 9007199254740992.0; // 0x1p53
    }
    let mut r = tint_from_f64(1.0 / x);
    if subnormal {
        r.ex += 53;
    }
    // Newton: r + r (1 - a r)
    let mut q = mul_tint(a, &r);
    q.sgn = 1 - q.sgn;
    let q = add_tint(&TINT_ONE, &q);
    let q = mul_tint(&r, &q);
    add_tint(&r, &q)
}

/// b/a to a relative 2^-185.53
fn div_tint(b: &Tint, a: &Tint) -> Tint {
    let y = inv_tint(a);
    let r = mul_tint(&y, b);
    // Karp-Markstein: r + y (b - a r)
    let mut z = mul_tint(a, &r);
    z.sgn = 1 - z.sgn;
    let z = add_tint(b, &z);
    let z = mul_tint(&y, &z);
    add_tint(&r, &z)
}

/// atan2(y, x) to a relative 2^-182.63 and then rounded (atan2.c
/// `atan2_accurate`); y and x are finite and nonzero
#[cold]
#[inline(never)]
fn atan2_accurate(y: f64, x: f64) -> f64 {
    // atan(t) rounds to t for an exact |t = y/x| <= 0x1.d12ed0af1a27fp-27
    let t = y / x;
    if t == 0.0 {
        if x > 0.0 {
            return t;
        }
        return if y > 0.0 { PI + PI_L } else { -PI - PI_L };
    }
    let corr = fma(t, x, -y);
    if corr == 0.0 && x > 0.0 && t.abs() <= 1.3538603431225864e-08 {
        // 0x1.d12ed0af1a27fp-27
        if y.abs() >= 3.610388751729659e-276 {
            // 2^-915
            return fma(t, -5.551115123125783e-17, t); // -0x1p-54
        }
        // 2^105
        const SCALE: f64 = 4.056481920730334e+31;
        if fma(t * SCALE, x, -y * SCALE) == 0.0 {
            return fma(t, -5.551115123125783e-17, t);
        }
    }
    let inv = y.abs() > x.abs();
    let mut z = if inv {
        div_tint(&tint_from_f64(x), &tint_from_f64(y))
    } else {
        div_tint(&tint_from_f64(y), &tint_from_f64(x))
    };
    if !inv && x > 0.0 && z.ex <= -96 {
        // atan(z) rounds as z nudged toward zero
        z.l = z.l.wrapping_sub(2);
        z.m = z.m.wrapping_sub(u64::from(z.l < 2));
        z.h = z.h.wrapping_sub(u64::from(z.m < 1));
        return tint_to_f64(&z, 1);
    }
    let sz = z.sgn;
    z.sgn = 0;
    let mut p = P[29];
    let mut q = Q[29];
    for i in (0..29).rev() {
        p = mul_tint(&p, &z);
        q = mul_tint(&q, &z);
        p = add_tint(&p, &P[i]);
        q = add_tint(&q, &Q[i]);
    }
    p = mul_tint(&p, &z);
    let mut z = div_tint(&p, &q);
    let mut err = 662u64;
    z.sgn = sz;
    if inv {
        if z.sgn == 0 {
            // 0 < atan(x/y) < pi/4: pi/2 - atan(x/y)
            z.sgn = 1;
            z = add_tint(&TINT_PI2, &z);
        } else {
            // -pi/4 < atan(x/y) < 0: -pi/2 - atan(x/y)
            z = add_tint(&TINT_PI2, &z);
            z.sgn = 1;
        }
        err = 524;
    }
    if x < 0.0 {
        if z.sgn == 0 {
            // first quadrant to third: subtract pi
            z.sgn = 1;
            z = add_tint(&TINT_PI, &z);
            z.sgn = 1;
        } else {
            // fourth quadrant to second: add pi
            z = add_tint(&TINT_PI, &z);
        }
        err = 266;
    }
    tint_to_f64(&z, err)
}

/// atan2 when y or x is zero, infinite or NaN (atan2.c `as_atan2_special`)
#[cold]
#[inline(never)]
fn atan2_special(y0: f64, x0: f64) -> f64 {
    let (iy, ix) = (y0.to_bits(), x0.to_bits());
    let (aiy, aix) = (iy << 1, ix << 1);
    if aiy >= 0x7ff << 53 || aix >= 0x7ff << 53 {
        if aiy > 0x7ff << 53 || aix > 0x7ff << 53 {
            return y0 + x0;
        }
        if aiy == 0x7ff << 53 && aix == 0x7ff << 53 {
            // atan2(+/-Inf, -Inf) = +/-3pi/4, atan2(+/-Inf, +Inf) = +/-pi/4
            const FINF: [[f64; 2]; 2] = [
                [2.7755575615628914e-17, FRAC_PI_4],
                [5.551115123125783e-17, 2.356194490192345],
            ];
            let row = FINF[(ix >> 63) as usize];
            return row[1].copysign(y0) + row[0].copysign(y0);
        }
        if aix == 0x7ff << 53 {
            if x0 < 0.0 {
                return PI.copysign(y0) + PI_L.copysign(y0);
            }
            return 0.0f64.copysign(y0);
        }
        // y = +/-Inf
        return FRAC_PI_2.copysign(y0) + PI_OVER2_L.copysign(y0);
    }
    if aiy == 0 || aix == 0 {
        if aiy == 0 && aix == 0 {
            if ix == 0 {
                return y0;
            }
            return if iy == 0 { PI + PI_L } else { -PI - PI_L };
        }
        if aiy == 0 {
            if x0 > 0.0 {
                return y0 / x0;
            }
            return if iy >> 63 == 0 { PI + PI_L } else { -PI - PI_L };
        }
        return if y0 > 0.0 {
            FRAC_PI_2 + PI_OVER2_L
        } else {
            -FRAC_PI_2 - PI_OVER2_L
        };
    }
    0.0
}

/// the four-quadrant arctangent of `y0 / x0`, correctly rounded
pub fn atan2(y0: f64, x0: f64) -> f64 {
    crate::pathfinding::plan_probe::count(crate::pathfinding::plan_probe::TRIG_CALLS, 1);
    const MASK: u64 = 0x7fff_ffff_ffff_ffff;
    let (iy, ix) = (y0.to_bits(), x0.to_bits());
    let aiy = iy & MASK;
    if aiy == 0 || aiy >= 0x7ff << 52 {
        return atan2_special(y0, x0);
    }
    let aix = ix & MASK;
    if aix == 0 || aix >= 0x7ff << 52 {
        return atan2_special(y0, x0);
    }
    let ax = x0.abs();
    let ay = y0.abs();
    let mut x = ax.max(ay);
    let mut y = ax.min(ay);
    let sy = iy >> 63;
    let sx = ix >> 63;
    let gt = u64::from(aix < aiy);
    let dxy = aix.wrapping_sub(aiy) ^ gt.wrapping_neg();
    if dxy >= 53 << 52 {
        crate::pathfinding::plan_probe::count(crate::pathfinding::plan_probe::ATAN2_GAP, 1);
        return atan2_accurate(y0, x0);
    }
    let sgn = if (gt ^ sx ^ sy) != 0 { -1.0 } else { 1.0 };
    let kw = (sx << 2 | sy << 1 | gt) as usize;
    let jj = (y / x + (2.0 + 1.0 / 128.0)).to_bits();
    let jt = ((jj >> (52 - 7)) & 127) as usize;
    let f = f64::from_bits;
    let mut fh = f(F2[jt][1]) * sgn;
    let mut fl = f(F2[jt][0]) * sgn;
    fh += f(O[kw][0]);
    fl += f(O[kw][1]);
    if x < 1.1282464849155185e-277 {
        // 0x1p-920
        x *= 8.863311460481781e+276; // 0x1p920
        y *= 8.863311460481781e+276;
    }
    if x > 4.49423283715579e+307 && jt != 0 {
        // 0x1p1022
        x *= 0.5;
        y *= 0.5;
    }
    let t0 = f(T2[jt]);
    // y - t0 x with one rounding: y + pn is exact (Sterbenz, or t0 = 0)
    let pn = -t0 * x;
    let zn = (y + pn) + prod_err(-t0, x, pn);
    let zd = fma(t0, y, x);
    let z = zn / zd;
    const B: [f64; 3] = [
        -0.33333333333332604, // -0x1.55555555554d2p-2
        0.19999999943116925,  // 0x1.999999860e1cap-3
        -0.14284292170535642, // -0x1.248ad469844a1p-3
    ];
    let z2 = z * z;
    let z = z * sgn;
    let dz = (z * z2) * (B[0] + z2 * (B[1] + z2 * B[2]));
    // 0x1.051p-51, 0x1p-90
    let eps = z.abs() * 4.528712474471952e-16 + 8.077935669463161e-28;
    let (rh, z) = fast_two_sum(fh, z);
    let rl = (fl + dz) + z;
    let lb = rh + (rl - eps);
    let ub = rh + (rl + eps);
    if lb == ub {
        return ub;
    }
    let dh = y * t0;
    let dl = prod_err(y, t0, dh);
    let (dh, e) = fast_two_sum(x, dh);
    let rdh = 1.0 / dh;
    let dl = dl + e;
    let nh = x * t0;
    let nl = prod_err(x, t0, nh);
    let dt = y - nh;
    let y1 = dt + nh;
    let (nh, nl) = if y1 == y {
        fast_two_sum(dt, -nl)
    } else {
        fast_two_sum(dt, (y - y1) - nl)
    };
    let zh = nh * rdh;
    let z2 = zh * zh;
    let mut zl = rdh * (fma(dh, -zh, nh) + (nl - (nh * rdh) * dl));
    const B2: [f64; 4] = [
        -0.3333333333333333,  // -0x1.5555555555555p-2
        0.19999999999974255,  // 0x1.999999999755ep-3
        -0.14285713816496304, // -0x1.24924883596f8p-3
        0.11107620301764512,  // 0x1.c6f7d73531bc2p-4
    ];
    zl += zh * z2 * ((B2[0] + z2 * B2[1]) + (z2 * z2) * (B2[2] + z2 * B2[3]));
    let zh = zh * sgn;
    let zl = zl * sgn;
    // 0x1.4p-50, 0x1p-51
    let eps = 1.1102230246251565e-15 * (zh.abs() * z2 + 4.440892098500626e-16);
    let (fh, fl) = fast_sum(fh, fl, zh, zl);
    let lb = fh + (fl - eps);
    let ub = fh + (fl + eps);
    if lb != ub {
        crate::pathfinding::plan_probe::count(crate::pathfinding::plan_probe::ATAN2_ROUNDING, 1);
        return atan2_accurate(y0, x0);
    }
    ub
}

/// numerator of the [29,29] rational approximation z P(z)/Q(z) of atan(z) on
/// [0, 1], relative error 3.99613e-59 (atan2.c `P`)
#[rustfmt::skip]
static P: [Tint; 30] = [
    Tint::new(0x82703f8b53112eca, 0x71ce6279d467aa45, 0x019c9b28466b6fc0, -10, 0),
    Tint::new(0xb3cf74b427d53e03, 0xee590b839e751890, 0xf2570b12bcb2381a, -8, 0),
    Tint::new(0xb08498b17b88c39a, 0x11e37821d784d8fa, 0x2795b14b84b9d78c, -6, 0),
    Tint::new(0xfd4baa7bb52b0d83, 0xb25425beb0a04dc3, 0x92008d9fb34b68ff, -5, 0),
    Tint::new(0x96541948b85fb386, 0xe0b815ace425a859, 0xbeca17c69bb4f7a0, -3, 0),
    Tint::new(0x96aaa5d4baffc590, 0xf23db783b6e4ce55, 0x2c54e054d3b69f7e, -2, 0),
    Tint::new(0x83cd41b5fa862b11, 0xad8f9d6e3eb9d833, 0x4ef470d801fa03ca, -1, 0),
    Tint::new(0xcbbc7752197cc106, 0xbc66cfb3edefa6e3, 0x568b2f9e4feb8910, -1, 0),
    Tint::new(0x8cf8f7c585767042, 0xcd92a5b9ac13d8c8, 0x043bd4a023dbe04d, 0, 0),
    Tint::new(0xafdc36d6b36139bf, 0x11df63474e3859d4, 0x42b30b2c089a2b6c, 0, 0),
    Tint::new(0xc6f8fb1463822519, 0x2f9f04cf55c10377, 0x1c44675c6d483606, 0, 0),
    Tint::new(0xcce79f10f754e315, 0x91ce47edcbc8a4ee, 0xb2a6f721ac656b42, 0, 0),
    Tint::new(0xc090384dbd77132e, 0x1dfb4d9a1d595de7, 0xe506ca899a394f70, 0, 0),
    Tint::new(0xa556ac9eee25e867, 0xd84dafa25141d203, 0xf1c7c2a5156b3ec3, 0, 0),
    Tint::new(0x81bd2677ddfcbc38, 0x1df33f27dbb60939, 0xcb4c2c73286a6c29, 0, 0),
    Tint::new(0xb9ed12169d72e8d9, 0xc81d95dcef13c227, 0x974b95796b93c332, -1, 0),
    Tint::new(0xf2df6da875b666fa, 0xc29dd3a69c274c65, 0x83b9260976c8f0c5, -2, 0),
    Tint::new(0x902d34d4db910ed8, 0x6f3ecddfd6af0a9f, 0x8e950d7e70a8e9b2, -2, 0),
    Tint::new(0x9aefa41961ce1207, 0xacd0317666753751, 0x3eaf42a53fcc6534, -3, 0),
    Tint::new(0x95db9977c5e6e263, 0x85367a63fab8a720, 0xfc2b63bd115998d8, -4, 0),
    Tint::new(0x817cb6d8236d5f4d, 0x70c7815f28909d9b, 0x0c54e97155d12158, -5, 0),
    Tint::new(0xc5eec4228c352098, 0x789e56be1dee9b67, 0xba25bda81292ccc1, -7, 0),
    Tint::new(0x840c38ccfcb5dc64, 0xb55a44095bf7f312, 0x6668b8792d4ecd08, -8, 0),
    Tint::new(0x97074af7b286b19e, 0xc20aac21f3130f1d, 0x369e9fdbdd48528a, -10, 0),
    Tint::new(0x9054011c32d4b7a5, 0xc68d3c5d525f4af4, 0xeeb3c98615dee188, -12, 0),
    Tint::new(0xdddb4a2eaab2bb15, 0x753761a8f0e9aa8d, 0x3f20620cd3e075bb, -15, 0),
    Tint::new(0x80ef9a1b3e59abe5, 0x18e6afe0651fdf49, 0xd1c0329e6a702d9d, -17, 0),
    Tint::new(0xca16dd49cd30854c, 0xbad8ca379401027c, 0x1fc7f47985486f16, -21, 0),
    Tint::new(0xa0ba01b8742ba801, 0xe6dc14a9516d7f04, 0x1f5303d878905d2f, -25, 0),
    Tint::new(0x9c0440896ce6515c, 0x0cf3470fa7f10ac3, 0xa9dc80682c111a9d, -59, 1),
];

/// denominator of the rational approximation (atan2.c `Q`)
#[rustfmt::skip]
static Q: [Tint; 30] = [
    Tint::new(0x82703f8b53112eca, 0x71ce6279d467aa45, 0x019c9b28466b6fc0, -10, 0),
    Tint::new(0xb3cf74b427d53e03, 0xee590b839e751890, 0xf2570b12bcb238cf, -8, 0),
    Tint::new(0xb33c44af0d43c9e8, 0xf4426f84614701db, 0x979e49dc5b858442, -6, 0),
    Tint::new(0x8264d256f0bf4d61, 0xee21431cc0f29764, 0xce0cc1b593ac9952, -4, 0),
    Tint::new(0x9d97c4947687b2ee, 0xef4087c49dde5229, 0x742bc6e02bfb6df8, -3, 0),
    Tint::new(0xa0f888dc7aab949e, 0xf623f19ac413db23, 0x854744a164f70ecd, -2, 0),
    Tint::new(0x8fd9c7172ab0828e, 0x1a9f72fadafc3dfb, 0xaf96a180ea297178, -1, 0),
    Tint::new(0xe38168b78a51ee15, 0x604a47815c8091eb, 0x9faaa42312e8eb30, -1, 0),
    Tint::new(0xa164ccdbb65ee133, 0xe623433c5e086402, 0xcb228afd335a245f, 0, 0),
    Tint::new(0xced0c0cbe44fac2f, 0xd7c2adfc7c5dda9e, 0xa22b4a311cf5a5b1, 0, 0),
    Tint::new(0xf0e6660438c90371, 0x3dca1a0f58f0d943, 0x8a92b9de68c4488c, 0, 0),
    Tint::new(0x8000000000000000, 0x0000000000000000, 0x0000000000000000, 1, 0),
    Tint::new(0xf8ea68f9ad849103, 0xb257e4bfc606967f, 0x818fa2816928c4aa, 0, 0),
    Tint::new(0xddc64eeee3506234, 0x47a33ea40a2b22e4, 0xa6a2c129ace2470a, 0, 0),
    Tint::new(0xb52ddfba2d37c8e2, 0x24551a9b19fa064a, 0x3d78c68b54bc3850, 0, 0),
    Tint::new(0x87ac113d26b683a1, 0x4e97756c38785b0b, 0xf75f0a4506931ba8, 0, 0),
    Tint::new(0xba065070b900f3d5, 0xe49d8f9f238f1eeb, 0x6805d48d67f1dcd9, -1, 0),
    Tint::new(0xe902d2a4bfc22441, 0x945cfe6c83a5b828, 0x519ebb457f8ccca0, -2, 0),
    Tint::new(0x84e405c915f7769b, 0x0faaf34c3c51dd39, 0xa97fa0ae99382c93, -2, 0),
    Tint::new(0x896da46c7e6cebb3, 0xe0afc0b6db3dbbf5, 0x061ccff6e78efff4, -3, 0),
    Tint::new(0x801a0c1a0dfefc92, 0xf8e0a97902e08d47, 0x81898e0b7d8ef0bc, -4, 0),
    Tint::new(0xd59d088930df07db, 0xa8cb00021849fbaf, 0xf80cc91aa0bddf89, -6, 0),
    Tint::new(0x9db56a6984b77231, 0xcf7c2074e0480959, 0x3316ecaa6aa4604e, -7, 0),
    Tint::new(0xcb7450d9d62d2e68, 0x9787b4265977d004, 0xba615cee00a841d7, -9, 0),
    Tint::new(0xe12a52e02b64b23e, 0x97c9139a8ced716c, 0x70a176ad2b5f16d2, -11, 0),
    Tint::new(0xd057b6d0900ed30d, 0x5e04bb17eb879a5e, 0x23ed135b60bea070, -13, 0),
    Tint::new(0x9b1f1ca22fef7ae5, 0x19a687f0a4073eee, 0x05a9ccbc8c14578b, -15, 0),
    Tint::new(0xaeba710f053aac3b, 0x30ea5d6fb116f775, 0x8a9bcfef5698f8f1, -18, 0),
    Tint::new(0x84b9ada076cd007d, 0x13e55006073f76b1, 0x4cf4259968228f3e, -21, 0),
    Tint::new(0xcca4b9046786937d, 0x233c1e691c127c1f, 0xf493e0b7a3de459a, -26, 0),
];

/// the points k/64 the reduction subtracts (atan2.c `T2`)
#[rustfmt::skip]
static T2: [u64; 65] = [
    0x0000000000000000, 0x3f90000000000000, 0x3fa0000000000000, 0x3fa8000000000000,
    0x3fb0000000000000, 0x3fb4000000000000, 0x3fb8000000000000, 0x3fbc000000000000,
    0x3fc0000000000000, 0x3fc2000000000000, 0x3fc4000000000000, 0x3fc6000000000000,
    0x3fc8000000000000, 0x3fca000000000000, 0x3fcc000000000000, 0x3fce000000000000,
    0x3fd0000000000000, 0x3fd1000000000000, 0x3fd2000000000000, 0x3fd3000000000000,
    0x3fd4000000000000, 0x3fd5000000000000, 0x3fd6000000000000, 0x3fd7000000000000,
    0x3fd8000000000000, 0x3fd9000000000000, 0x3fda000000000000, 0x3fdb000000000000,
    0x3fdc000000000000, 0x3fdd000000000000, 0x3fde000000000000, 0x3fdf000000000000,
    0x3fe0000000000000, 0x3fe0800000000000, 0x3fe1000000000000, 0x3fe1800000000000,
    0x3fe2000000000000, 0x3fe2800000000000, 0x3fe3000000000000, 0x3fe3800000000000,
    0x3fe4000000000000, 0x3fe4800000000000, 0x3fe5000000000000, 0x3fe5800000000000,
    0x3fe6000000000000, 0x3fe6800000000000, 0x3fe7000000000000, 0x3fe7800000000000,
    0x3fe8000000000000, 0x3fe8800000000000, 0x3fe9000000000000, 0x3fe9800000000000,
    0x3fea000000000000, 0x3fea800000000000, 0x3feb000000000000, 0x3feb800000000000,
    0x3fec000000000000, 0x3fec800000000000, 0x3fed000000000000, 0x3fed800000000000,
    0x3fee000000000000, 0x3fee800000000000, 0x3fef000000000000, 0x3fef800000000000,
    0x3ff0000000000000,
];

/// atan(k/64) as [low, high] double-doubles (atan2.c `f2`)
#[rustfmt::skip]
static F2: [[u64; 2]; 65] = [
    [0x0000000000000000, 0x0000000000000000],
    [0xbca95220c39d4dff, 0x3f8fff555bbb7300],
    [0x3ca2542779d776de, 0x3f9ffd55bba97600],
    [0xbca6061bbe3de53c, 0x3fa7fb818430da40],
    [0xbca639269b0da47e, 0x3faff55bb72cfe00],
    [0xbc84a7663af440f7, 0x3fb3f59f0e7c55a0],
    [0x3cad1824d59f9e13, 0x3fb7ee182602f100],
    [0x3c8bef71e5340b31, 0x3fbbe39ebe6f07c0],
    [0x3cab8cb225e627d0, 0x3fbfd5ba9aac2f60],
    [0x3cab92de9bac94c2, 0x3fc1e1fafb043720],
    [0xbc9d3cb89e62dafd, 0x3fc3d6eee8c66270],
    [0xbca882a55960087a, 0x3fc5c9811e3ec270],
    [0x3c91347b0b4f881d, 0x3fc7b97b4bce5b00],
    [0x3ca873d8079ed0d2, 0x3fc9a6a8e96c8620],
    [0x3c9022f621a5c1cb, 0x3fcb90d7529260a0],
    [0x3ca9c648d1534598, 0x3fcd77d5df205730],
    [0xbc94ea9238610a08, 0x3fcf5b75f92c80e0],
    [0x3ca2c5c8e721970d, 0x3fd09dc597d86360],
    [0x3c630ca4748b1bf9, 0x3fd18bf5a30bf178],
    [0xbca20ef9ba6dbf90, 0x3fd278372057ef48],
    [0x3cae69c5abb498d2, 0x3fd362773707ebc8],
    [0x3c9a8a86f0ea9311, 0x3fd44aa436c2af08],
    [0x3c9db5336feef7f0, 0x3fd530ad9951cd48],
    [0x3c99636a3aa3b840, 0x3fd614840309cfe0],
    [0x3c81ce2a8c848b74, 0x3fd6f61941e4def0],
    [0xbc84b1bbd1ea6db3, 0x3fd7d5604b63b3f8],
    [0xbca4925e8b916e0b, 0x3fd8b24d394a1b28],
    [0x3c79e6c988fd0a77, 0x3fd98cd5454d6b18],
    [0xbcaa49bd836a1700, 0x3fda64eec3cc2400],
    [0xbcaca3cf09c6b5f8, 0x3fdb3a911da65c70],
    [0xbc7cc1ce70934c34, 0x3fdc0db4c94ec9f0],
    [0x3c82e982ddf3872a, 0x3fdcde53432c1350],
    [0xbc82ea406ee84d0f, 0x3fddac670561bb50],
    [0xbcade35847c81979, 0x3fde77eb7f175a38],
    [0xbc6a3992dc382a23, 0x3fdf40dd0b541418],
    [0xbc8b32c949c9d593, 0x3fe0039c73c1a40c],
    [0xbc7d5b495f6349e6, 0x3fe0657e94db30d0],
    [0xbcaf34582f6255fe, 0x3fe0c6145b5b43dc],
    [0x3c9ed42511e3f11d, 0x3fe1255d9bfbd2a8],
    [0xbc91cef189ff9e7f, 0x3fe1835a88be7c14],
    [0xbc5928df287a668f, 0x3fe1e00babdefeb4],
    [0xbcae3bde360c7ddb, 0x3fe23b71e2cc9e6c],
    [0x3c9bd86313ce4fde, 0x3fe2958e59308e30],
    [0xbca8e8a85803cc1d, 0x3fe2ee628406cbcc],
    [0xbc977ef7641c777f, 0x3fe345f01cce37bc],
    [0x3cab73ef3389d02f, 0x3fe39c391cd41718],
    [0x3c7ecf8b492644f0, 0x3fe3f13fb89e96f4],
    [0x3cac1125fd3810c7, 0x3fe445065b795b54],
    [0x3ca2483350fe548b, 0x3fe4978fa3269ee0],
    [0x3c84a33dbeb3796c, 0x3fe4e8de5bb6ec04],
    [0xbca46edd2af69483, 0x3fe538f57b890620],
    [0xbca2bcb93b18b52a, 0x3fe587d81f732fbc],
    [0x3c60028e4bc5e7ca, 0x3fe5d58987169b18],
    [0x3caed487acaf1174, 0x3fe6220d115d7b8c],
    [0xbca2dd4dfd7d1777, 0x3fe66d663923e088],
    [0x3c92bfe3cf3b9d79, 0x3fe6b798920b3d98],
    [0xbc78c34d25aadef6, 0x3fe700a7c5784634],
    [0xbc9f426acf4d3bdb, 0x3fe748978fba8e10],
    [0xbcaafe57dd9ff230, 0x3fe78f6bbd5d3160],
    [0xbc954fbef0e862ab, 0x3fe7d528289fa094],
    [0x3c990227758b11ba, 0x3fe819d0b7158a4c],
    [0x3ca16b66e7fc8b8c, 0x3fe85d69576cc2c4],
    [0xbc855b9a5e177a1b, 0x3fe89ff5ff57f1f8],
    [0x3cac27cfaa9f7a14, 0x3fe8e17aa99cc05c],
    [0x3c81a62633145c07, 0x3fe921fb54442d18],
];

/// the quadrant offsets 0, pi/2, pi as [high, low] by sign of x, sign of y
/// and |y| > |x| (atan2.c `O`)
#[rustfmt::skip]
static O: [[u64; 2]; 8] = [
    [0x0000000000000000, 0x0000000000000000],
    [0x3ff921fb54442d18, 0x3c91a62633145c07],
    [0x0000000000000000, 0x0000000000000000],
    [0xbff921fb54442d18, 0xbc91a62633145c07],
    [0x400921fb54442d18, 0x3ca1a62633145c07],
    [0x3ff921fb54442d18, 0x3c91a62633145c07],
    [0xc00921fb54442d18, 0xbca1a62633145c07],
    [0xbff921fb54442d18, 0xbc91a62633145c07],
];
