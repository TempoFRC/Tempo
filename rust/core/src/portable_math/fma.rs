//! `a * b + c` with a single rounding, without the platform libm.
//!
//! aarch64, and x86-64 built with the FMA target feature, have a fused
//! multiply-add instruction and use it. Every other target computes the
//! correctly rounded result here, so no `fma` from glibc, the UCRT or
//! Apple's libm takes part. `prod_err` gives a product's exact rounding
//! error, by Dekker's product where it is exact.

/// Dekker's splitting constant, 2^27 + 1
const SPLIT: f64 = 134217729.0;

/// `a * b + c` rounded once to nearest
#[inline]
pub(super) fn fma(a: f64, b: f64, c: f64) -> f64 {
    #[cfg(any(
        target_arch = "aarch64",
        all(target_arch = "x86_64", target_feature = "fma")
    ))]
    {
        a.mul_add(b, c)
    }
    #[cfg(not(any(
        target_arch = "aarch64",
        all(target_arch = "x86_64", target_feature = "fma")
    )))]
    {
        fma_soft(a, b, c)
    }
}

/// `a * b + c` rounded once to nearest, from double operations where the
/// exponents allow and from integer arithmetic otherwise
#[cfg_attr(
    any(
        target_arch = "aarch64",
        all(target_arch = "x86_64", target_feature = "fma")
    ),
    allow(dead_code)
)]
#[inline]
pub(super) fn fma_soft(a: f64, b: f64, c: f64) -> f64 {
    crate::pathfinding::plan_probe::count(crate::pathfinding::plan_probe::FMA_SOFT, 1);
    let ea = (a.to_bits() >> 52) & 0x7ff;
    let eb = (b.to_bits() >> 52) & 0x7ff;
    let ec = (c.to_bits() >> 52) & 0x7ff;
    // 2^-450 <= |a|, |b| < 2^451 and |c| < 2^901: Dekker's product and its
    // error term are exact and nothing overflows
    if ea.wrapping_sub(573) <= 900 && eb.wrapping_sub(573) <= 900 && ec <= 1923 {
        fma_from_doubles(a, b, c)
    } else {
        crate::pathfinding::plan_probe::count(crate::pathfinding::plan_probe::FMA_INTEGER, 1);
        fma_from_integers(a, b, c)
    }
}

/// `a * b + c` rounded once, for 2^-450 <= |a|, |b| < 2^451 and
/// |c| < 2^901: Dekker's exact product, an exact sum, a sum rounded to odd
/// and a final rounding (Boldo and Melquiond, IEEE Trans. Computers 57(4),
/// 2008)
#[inline]
fn fma_from_doubles(a: f64, b: f64, c: f64) -> f64 {
    let p = a * b;
    let ta = SPLIT * a;
    let ah = ta - (ta - a);
    let al = a - ah;
    let tb = SPLIT * b;
    let bh = tb - (tb - b);
    let bl = b - bh;
    let pl = ((ah * bh - p) + ah * bl + al * bh) + al * bl;
    let s = c + p;
    let bp = s - c;
    let sl = (c - (s - bp)) + (p - bp);
    let v = sl + pl;
    let bv = v - sl;
    let e = (sl - (v - bv)) + (pl - bv);
    // v rounded to odd: step to the odd neighbor toward the exact sum
    let v = if e != 0.0 && v.to_bits() & 1 == 0 {
        if (e > 0.0) == (v > 0.0) {
            f64::from_bits(v.to_bits() + 1)
        } else {
            f64::from_bits(v.to_bits() - 1)
        }
    } else {
        v
    };
    s + v
}

/// `a * b + c` rounded once, for any arguments, from the exact product of
/// the significands
fn fma_from_integers(a: f64, b: f64, c: f64) -> f64 {
    if !a.is_finite() || !b.is_finite() {
        return a * b + c;
    }
    if !c.is_finite() {
        // the exact product of finite a and b is finite
        return c + c;
    }
    if a == 0.0 || b == 0.0 {
        // an exact signed zero plus c rounds as the sum does
        return a * b + c;
    }
    if c == 0.0 {
        // a * b is nonzero, so its rounding keeps its sign even at zero
        return a * b;
    }
    // significand and exponent: |v| = m * 2^e with m an integer
    let split = |v: f64| -> (u128, i32) {
        let bits = v.to_bits();
        let biased = ((bits >> 52) & 0x7ff) as i32;
        let frac = bits & ((1u64 << 52) - 1);
        if biased == 0 {
            (frac as u128, -1074)
        } else {
            ((frac | (1u64 << 52)) as u128, biased - 1075)
        }
    };
    let (ma, ea) = split(a);
    let (mb, eb) = split(b);
    let (mc, ec) = split(c);
    let negative_p = (a.to_bits() ^ b.to_bits()) >> 63 == 1;
    let negative_c = c.to_bits() >> 63 == 1;
    // both terms with their leading bit at 124: the product has at most 106
    // significant bits and c at most 53, so each keeps 18 or more zero low
    // bits, and a shift by up to 18 below loses nothing
    let top = |m: u128, e: i32| -> (u128, i32) {
        let lead = 127 - m.leading_zeros() as i32;
        (m << (124 - lead), e - (124 - lead))
    };
    let (mp, ep) = top(ma * mb, ea + eb);
    let (mc, ec) = top(mc, ec);
    // x carries the larger exponent; y is shifted right onto it, its lost
    // bits folded into a sticky bit
    let ((mx, ex, negative_x), (my, ey, negative_y)) = if ep >= ec {
        ((mp, ep, negative_p), (mc, ec, negative_c))
    } else {
        ((mc, ec, negative_c), (mp, ep, negative_p))
    };
    let d = (ex - ey) as u32;
    let my = if d == 0 {
        my
    } else if d < 126 {
        (my >> d) | u128::from(my & ((1u128 << d) - 1) != 0)
    } else {
        1
    };
    let (sum, negative) = if negative_x == negative_y {
        (mx + my, negative_x)
    } else if mx >= my {
        (mx - my, negative_x)
    } else {
        (my - mx, negative_y)
    };
    if sum == 0 {
        // exact cancellation rounds to +0
        return 0.0;
    }
    // value = sum * 2^ex; keep 53 bits, or fewer where it is subnormal
    let lead = 127 - sum.leading_zeros() as i32;
    let exponent = ex + lead; // value in [2^exponent, 2^(exponent + 1))
    let shift = if exponent >= -1022 {
        lead - 52
    } else {
        -1074 - ex
    };
    let rounded: u128 = if shift <= 0 {
        sum << (-shift) as u32
    } else if shift >= 127 {
        0
    } else {
        let kept = sum >> shift as u32;
        let rest = sum & ((1u128 << shift as u32) - 1);
        let half = 1u128 << (shift as u32 - 1);
        if rest > half || (rest == half && kept & 1 == 1) {
            kept + 1
        } else {
            kept
        }
    };
    let sign = if negative { 1u64 << 63 } else { 0 };
    // the unit of `rounded` is 2^(ex + shift)
    let unit = ex + shift;
    if unit == -1074 && rounded < (1u128 << 52) {
        // subnormal; the smallest normal, reached by rounding up, falls through
        return f64::from_bits(sign | rounded as u64);
    }
    // normal: rounded in [2^52, 2^53]
    let (rounded, unit) = if rounded >> 53 != 0 {
        (rounded >> 1, unit + 1)
    } else {
        (rounded, unit)
    };
    let biased = unit + 52 + 1023;
    if biased >= 0x7ff {
        return f64::from_bits(sign | 0x7ff0_0000_0000_0000);
    }
    f64::from_bits(sign | ((biased as u64) << 52) | (rounded as u64 & ((1u64 << 52) - 1)))
}

/// a * a - p exactly, for p = a * a rounded and 2^-450 <= |a| < 2^451, a
/// caller's to know: [`prod_err`] with one split and no look at the exponent.
#[inline]
pub(super) fn square_err(a: f64, p: f64) -> f64 {
    #[cfg(any(
        target_arch = "aarch64",
        all(target_arch = "x86_64", target_feature = "fma")
    ))]
    {
        a.mul_add(a, -p)
    }
    #[cfg(not(any(
        target_arch = "aarch64",
        all(target_arch = "x86_64", target_feature = "fma")
    )))]
    {
        let ta = SPLIT * a;
        let ah = ta - (ta - a);
        let al = a - ah;
        ((ah * ah - p) + 2.0 * ah * al) + al * al
    }
}

/// a * b - p exactly, for p = a * b rounded, by Dekker's product where the
/// split cannot overflow and the error term cannot underflow; fma otherwise
#[inline]
pub(super) fn prod_err(a: f64, b: f64, p: f64) -> f64 {
    #[cfg(any(
        target_arch = "aarch64",
        all(target_arch = "x86_64", target_feature = "fma")
    ))]
    {
        a.mul_add(b, -p)
    }
    #[cfg(not(any(
        target_arch = "aarch64",
        all(target_arch = "x86_64", target_feature = "fma")
    )))]
    {
        let ea = (a.to_bits() >> 52) & 0x7ff;
        let eb = (b.to_bits() >> 52) & 0x7ff;
        // 2^-450 <= |a|, |b| < 2^451, as in fma_soft
        if ea.wrapping_sub(573) <= 900 && eb.wrapping_sub(573) <= 900 {
            let ta = SPLIT * a;
            let ah = ta - (ta - a);
            let al = a - ah;
            let tb = SPLIT * b;
            let bh = tb - (tb - b);
            let bl = b - bh;
            ((ah * bh - p) + ah * bl + al * bh) + al * bl
        } else {
            fma_soft(a, b, -p)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One split gives a square's error to the bit, across the exponents
    /// its caller may bring.
    #[test]
    fn a_squares_error_is_its_products() {
        let mut state = 0x9e37_79b9_7f4a_7c15_u64;
        for _ in 0..200_000 {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let exponent = 573 + (state >> 52) % 901;
            let a = f64::from_bits((state & ((1 << 52) - 1)) | exponent << 52);
            let p = a * a;
            assert_eq!(square_err(a, p), prod_err(a, a, p), "{a:e}");
            assert_eq!(square_err(a, p), fma_from_integers(a, a, -p), "{a:e}");
        }
    }
}
