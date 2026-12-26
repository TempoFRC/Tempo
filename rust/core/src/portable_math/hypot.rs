// Correctly rounded hypot, ported from CORE-MATH
// src/binary64/hypot/hypot.c, Copyright (c) 2022-2026 Alexei Sibidanov.
// MIT license; see rust/core/LICENSES/core-math.txt.

use super::fast_two_sum;
use super::fma::{fma, square_err};

/// the length of the vector (`x`, `y`), correctly rounded
pub fn hypot(x: f64, y: f64) -> f64 {
    let xi = x.to_bits();
    let yi = y.to_bits();
    const EMSK: u64 = 0x7ff << 52;
    let ex = xi & EMSK;
    let ey = yi & EMSK;
    let x = x.abs();
    let y = y.abs();
    if ex == EMSK || ey == EMSK {
        // a NaN or an infinity; hypot(+/-Inf, qNaN) = +Inf
        let (wx, wy, wm) = (xi << 1, yi << 1, EMSK << 1);
        let ninf = (wx == wm) ^ (wy == wm);
        let nqnn = ((wx >> 52) == 0xfff) ^ ((wy >> 52) == 0xfff);
        if ninf && nqnn {
            return if wx == wm { x * x } else { y * y };
        }
        return x + y;
    }
    let u = if x > y { x } else { y };
    let v = if x > y { y } else { x };
    let mut xd = u.to_bits();
    let mut yd = v.to_bits();
    if yd >> 52 == 0 {
        // v is subnormal
        if yd == 0 {
            return u;
        }
        if xd >> 52 == 0 {
            // both subnormal (u = 0 would make v = 0)
            return hypot_denorm(xd, yd);
        }
        let nz = u64::from(yd.leading_zeros());
        yd <<= nz - 11;
        yd &= u64::MAX >> 12;
        yd = yd.wrapping_sub((nz - 12) << 52);
    }
    let de = xd.wrapping_sub(yd);
    if de > 27 << 52 {
        return fma(7.450580596923828e-09, v, u); // 0x1p-27
    }
    let off = ((0x3ff_i64) << 52) - (xd & EMSK) as i64;
    xd = xd.wrapping_add(off as u64);
    yd = yd.wrapping_add(off as u64);
    let x = f64::from_bits(xd);
    let y = f64::from_bits(yd);
    // `x` is in [1, 2) and `y` at least 2^-27, so each square's error comes
    // from one split
    let x2 = x * x;
    let dx2 = square_err(x, x2);
    let y2 = y * y;
    let dy2 = square_err(y, y2);
    let r2 = x2 + y2;
    let ir2 = 0.5 / r2;
    let dr2 = ((x2 - r2) + y2) + (dx2 + dy2);
    let th = r2.sqrt();
    let rsqrt = th * ir2;
    // th^2 - r2 with one rounding: pth - r2 is exact (Sterbenz)
    let pth = th * th;
    let dz = dr2 - ((pth - r2) + square_err(th, pth));
    let tl = rsqrt * dz;
    let (th, tl) = fast_two_sum(th, tl);
    let mut thd = th.to_bits();
    let ex = thd & EMSK;
    let ey = tl.abs().to_bits();
    let aidr = ey.wrapping_add(0x3fe << 52).wrapping_sub(ex);
    let mid = aidr.wrapping_sub(0x3c90_0000_0000_0000).wrapping_add(16) >> 5;
    let midm = aidr.wrapping_sub(0x3c80_0000_0000_0000).wrapping_add(16) >> 5;
    if mid == 0 || midm == 0 || !(0x39b0_0000_0000_0000..=0x3c9f_ffff_ffff_ff80).contains(&aidr) {
        thd = hypot_hard(x, y).to_bits();
    }
    thd = thd.wrapping_sub(off as u64);
    if thd >= 0x7ff << 52 {
        return f64::INFINITY;
    }
    f64::from_bits(thd)
}

/// hypot of two subnormals given by their encodings a >= b > 0 (hypot.c
/// `as_hypot_denorm`)
#[cold]
#[inline(never)]
fn hypot_denorm(a: u64, b: u64) -> f64 {
    let af = a as i64 as f64;
    let bf = b as i64 as f64;
    let a = a << 1;
    let b = b << 1;
    let rm = (af * af + bf * bf).sqrt() as u64;
    let mut tm = (rm << 1) as i64;
    let mut d = a
        .wrapping_mul(a)
        .wrapping_add(b.wrapping_mul(b))
        .wrapping_sub((tm as u64).wrapping_mul(tm as u64)) as i64;
    // d = a^2 + b^2 - tm^2
    while d > 2 * tm {
        d -= 2 * tm + 1;
        tm += 1;
    }
    while d < 0 {
        d += 2 * tm - 1;
        tm -= 1;
    }
    // tm = floor(sqrt(a^2 + b^2)), 0 <= d < 2 tm + 1
    let rb = (tm & 1) as u64;
    let mut rm = (tm >> 1) as u64;
    if d != 0 {
        rm += rb;
    }
    f64::from_bits(rm)
}

/// hypot of x >= y scaled near [1, 2), from the exact square of the sum
/// in integers (hypot.c `as_hypot_hard`)
#[cold]
#[inline(never)]
fn hypot_hard(x: f64, y: f64) -> f64 {
    let xi = x.to_bits();
    let yi = y.to_bits();
    let mut bm = (xi & (u64::MAX >> 12)) | 1 << 52;
    let mut lm = (yi & (u64::MAX >> 12)) | 1 << 52;
    let be = (xi >> 52) as i32;
    let le = (yi >> 52) as i32;
    let ri = (x * x + y * y).sqrt().to_bits();
    const BS: i32 = 2;
    let mut rm = ri & (u64::MAX >> 12);
    let mut re = (ri >> 52) as i32 - 0x3ff;
    rm |= 1 << 52;
    for _ in 0..3 {
        if rm == 1 << 52 {
            rm = u64::MAX >> 11;
            re -= 1;
        } else {
            rm -= 1;
        }
    }
    bm <<= BS;
    let mut m2 = bm.wrapping_mul(bm);
    let de = be - le;
    let ls = BS - de;
    if ls >= 0 {
        lm <<= ls;
        m2 = m2.wrapping_add(lm.wrapping_mul(lm));
    } else {
        let lm2 = u128::from(lm) * u128::from(lm);
        let ls = ls * 2;
        m2 = m2.wrapping_add((lm2 >> (-ls) as u32) as u64);
        m2 |= u64::from((lm2 << (128 + ls) as u32) != 0);
    }
    let k = BS + re;
    let mut d;
    loop {
        rm += 1 + u64::from(rm >= 1 << 53);
        let tm = rm << k;
        let rm2 = tm.wrapping_mul(tm);
        d = m2.wrapping_sub(rm2) as i64;
        if d <= 0 {
            break;
        }
    }
    if d != 0 {
        let tm = (rm << k).wrapping_sub(1 << (k - i32::from(rm <= 1 << 53)));
        let d = m2.wrapping_sub(tm.wrapping_mul(tm)) as i64;
        if d != 0 {
            rm = rm.wrapping_add((d >> 63) as u64);
        } else {
            rm -= rm & (1 << (1 - i32::from(rm <= 1 << 53)));
        }
    }
    if rm >= 1 << 53 {
        rm >>= 1;
        re += 1;
    }
    let e = i64::from(be - 1 + re);
    f64::from_bits(((e << 52) as u64).wrapping_add(rm))
}
