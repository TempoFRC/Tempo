// Correctly rounded acos, ported from CORE-MATH src/binary64/acos/acos.c,
// Copyright (c) 2024-2025 Alexei Sibidanov. MIT license; see
// rust/core/LICENSES/core-math.txt.

use super::fma::{fma, prod_err};
use super::{fast_sum, fast_two_sum, mul_dd, round_even, two_sum};
use std::f64::consts::{FRAC_PI_2, PI};

/// pi = PI + PI_L
const PI_L: f64 = 1.2246467991473532e-16; // 0x1.1a62633145c07p-53
/// pi/2 = FRAC_PI_2 + PI_OVER2_L
const PI_OVER2_L: f64 = 6.123233995736766e-17; // 0x1.1a62633145c07p-54

/// the arccosine of `x`, in radians, correctly rounded
pub fn acos(x: f64) -> f64 {
    let ix = x.to_bits();
    let ax = ix << 1;
    let f0h;
    let f0l;
    let t;
    let jd;
    let z;
    let zl;
    let eps;
    if ax > 0x7fc0_0000_0000_0000 {
        // |x| > 0.5: acos(x) = 2 asin(sqrt((1 - x)/2)), and
        // acos(x) = pi - 2 asin(sqrt((1 + x)/2)) for x < 0
        if ix >> 63 == 0 {
            f0h = 0.0;
            f0l = 0.0;
        } else {
            f0h = PI;
            f0l = PI_L;
        }
        if ax >= 0x7fe0_0000_0000_0000 {
            if ax == 0x7fe0_0000_0000_0000 {
                // |x| = 1
                return f0h + f0l;
            }
            if ax > 0xffe0_0000_0000_0000 {
                // NaN
                return x + x;
            }
            return f64::NAN;
        }
        let t0 = 2.0 - 2.0 * x.abs();
        jd = round_even(t0 * 32.0);
        z = t0.sqrt().copysign(x);
        let pz = z * z;
        // z^2 - t0 with one rounding: pz - t0 is exact (Sterbenz)
        zl = ((pz - t0) + prod_err(z, z, pz)) * ((-0.5 / t0) * z);
        t = 0.25 * t0 - jd * 0.0078125; // 0x1p-7

        // 0x1.8cp-52, 0x1p-105
        eps = (z * t).abs() * 3.434752482434078e-16 + 2.465190328815662e-32;
    } else {
        f0h = FRAC_PI_2;
        f0l = PI_OVER2_L;
        if ax <= 0x7e00_0000_0000_0000 {
            // |x| <= 2^-15
            const C: f64 = -0.16666666666666666; // -0x1.5555555555555p-3

            // no x^3 term for |x| <= 0x1.cb3b3869747f4p-55
            let v = if ax <= 0x7919_6767_0d2e_8fe8 {
                0.0
            } else {
                (x * x) * (C * x)
            };
            let (h, w) = fast_two_sum(f0h, -x);
            let l = v + (w + f0l);
            const EPS1: f64 = 1.990403348955723e-24; // 0x1.34p-79
            let lb = h + (l - EPS1);
            let ub = h + (l + EPS1);
            if lb != ub {
                return acos_refine(x, lb);
            }
            return lb;
        }
        // 2^-15 < |x| <= 0.5: acos(x) = pi/2 - asin(x)
        let px = x * x;
        jd = round_even(px * 128.0);
        // x^2 - jd/128 with one rounding: px - jd/128 is exact (Sterbenz,
        // or jd = 0)
        t = (px - 0.0078125 * jd) + prod_err(x, x, px);
        z = -x;
        zl = 0.0;
        eps = (z * t) * 3.3393426912553537e-16; // 0x1.81p-52
    }
    let c = &CC[jd as usize];
    let c = |i: usize| f64::from_bits(c[i]);
    let t2 = t * t;
    let d = t * ((c(2) + t * c(3)) + t2 * ((c(4) + t * c(5)) + t2 * (c(6) + t * c(7))));
    let (fh, fl) = mul_dd(z, zl, c(0), c(1) + d);
    let (fh, fl) = fast_sum(f0h, f0l, fh, fl);
    let lb = fh + (fl - eps);
    let ub = fh + (fl + eps);
    if lb != ub {
        return acos_refine(x, lb);
    }
    lb
}

/// a polynomial in xh + xl with double-double coefficients c (constant
/// term first), seeded with the low part l; returns (high, low)
fn poly_dd(xh: f64, xl: f64, c: &[[f64; 2]], l: f64) -> (f64, f64) {
    let mut i = c.len() - 1;
    let (mut ch, l) = fast_two_sum(c[i][0], l);
    let mut cl = c[i][1] + l;
    while i > 0 {
        i -= 1;
        let (h, l) = mul_dd(xh, xl, ch, cl);
        let (h, l) = fast_sum(c[i][0], c[i][1], h, l);
        ch = h;
        cl = l;
    }
    (ch, cl)
}

/// acos(x) when the fast path cannot decide its rounding; phi is the fast
/// path's approximation (acos.c `as_acos_refine`)
#[cold]
#[inline(never)]
fn acos_refine(x: f64, phi: f64) -> f64 {
    // sin(phi) = ch + cl = sqrt(1 - x^2)
    let s2 = x * x;
    let dx2 = fma(x, x, -s2);
    let (c2h, c2l) = fast_two_sum(1.0, -s2);
    let (c2h, c2l) = fast_two_sum(c2h, c2l - dx2);
    let ch = c2h.sqrt();
    let cl = (c2l - fma(ch, ch, -c2h)) * (0.5 / ch);
    // jf = round(|phi - pi/2| 64/pi)
    let jf = round_even((phi - FRAC_PI_2).abs() * 20.371832715762604) as usize; // 0x1.45f306dc9c883p+4
    let f = f64::from_bits;
    let (big_ch, big_cl) = (f(SIN_PI64[32 - jf][1]), f(SIN_PI64[32 - jf][0]));
    let (sh, sl) = (f(SIN_PI64[jf][1]), f(SIN_PI64[jf][0]));
    let ax = x.abs();
    let dsh = ax - sh;
    let dsl = -sl;
    let dch = ch - big_ch;
    let dcl = cl - big_cl;
    const MAGIC: f64 = 0.09375; // 0x1.8p-4
    let sc = fma(sh, dch, MAGIC) - MAGIC;
    let dsc = fma(sh, dch, -sc);
    let cs = fma(big_ch, dsh, MAGIC) - MAGIC;
    let dcs = fma(big_ch, dsh, -cs);
    let v = cs - sc; // exact
    let dv = (big_ch * dsl + big_cl * dsh) - (sh * dcl + sl * dch) - (dsc - dcs);
    let (v, dv) = fast_two_sum(v, dv);
    let sgn = 1.0f64.copysign(x);
    let jt = 32.0 - jf as f64 * sgn;
    const C: [[f64; 2]; 5] = [
        [1.0, -6.116918166452386e-33], // 1, -0x1.fc2c76456515bp-108
        [0.16666666666666666, 9.251858539842912e-18], // 0x1.5555555555555p-3, 0x1.5555555623513p-57
        [0.075, 2.7755122382264164e-18], // 0x1.3333333333333p-4, 0x1.9997e3427441bp-59
        [0.044642857142857144, -3.892844186564838e-19], // 0x1.6db6db6db6db7p-5, -0x1.cb95ff08658e6p-62
        [0.030381944444440517, 1.4675605165000499e-18], // 0x1.f1c71c71c6d5bp-6, 0x1.b125bccdcc89ep-60
    ];
    const CT: [f64; 3] = [
        0.022372159104814857, // 0x1.6e8ba2ec8cb69p-6
        0.017352737142070387, // 0x1.1c4ea7a15c997p-6
        0.013992707164303743, // 0x1.ca8355d39bb67p-7
    ];
    let (v2, dv2) = mul_dd(v, dv, v, dv);
    let v = v * -sgn;
    let dv = dv * -sgn;
    let fl = v2 * (CT[0] + v2 * (CT[1] + v2 * CT[2]));
    let (fh, fl) = poly_dd(v2, dv2, &C, fl);
    let (fh, fl) = mul_dd(v, dv, fh, fl);
    // jt pi/64 = ph + pl + ps to 2^-149; ph and pl are exact
    let ph = jt * 0.04908738521234035; // 0x1.921fb54442dp-5
    let pl = 1.684469643174416e-16 * jt; // 0x1.8469898cc518p-53
    let ps = -3.917809439666406e-31 * jt; // -0x1.fc8f8cbb5bf6cp-102
    let (pl, ps) = sum_dd(fh, fl, pl, ps);
    let (ph, pl) = fast_two_sum(ph, pl);
    let (pl, ps) = fast_two_sum(pl, ps);
    let (ph, pl) = fast_two_sum(ph, pl);
    let (mut pl, ps) = fast_two_sum(pl, ps);
    let mut t = pl.to_bits();
    let e = ((t >> 52) & 0x7ff) as i64 - 1023;
    let e = (52 - (107 + e)).clamp(0, 52);
    let m = (1u64 << 52) - (1u64 << e);
    let e = if e == 0 { 64 } else { e };
    if (t.wrapping_add(1u64 << (e - 1)) & m) == 0 {
        const EXCEPTIONS: [[u64; 3]; 5] = [
            [0x3feffffffffffdc0, 0x3e98000000000024, 0x3b30000000000000],
            [0x3fb53ea6c7255e88, 0x3ff7cdacb6bbe707, 0x3c90000000000000],
            [0x3f4fd737be914578, 0x3ff91e006d41d8d8, 0x3ca8000000000000],
            [0x3fefffffffffff70, 0x3e88000000000009, 0x3b20000000000000],
            [0x3fa390e6939cd1a6, 0x3ff8856a5d3296a4, 0xb920000000000000],
        ];
        for exception in EXCEPTIONS {
            if x.to_bits() == exception[0] {
                return f(exception[1]) + f(exception[2]);
            }
        }
        if (ps.to_bits() ^ t) >> 63 != 0 {
            t -= 1;
        } else {
            t += 1;
        }
        pl = f(t);
    }
    ph + pl
}

/// (xh + xl) + (ch + cl) as (high, low), the high part an exact two-sum
fn sum_dd(xh: f64, xl: f64, ch: f64, cl: f64) -> (f64, f64) {
    let (sh, sl) = two_sum(xh, ch);
    (sh, (xl + cl) + sl)
}

/// asin(x) = x (c[0] + c[1] + t P(t)) with t = x^2 - j/128, row j: the
/// double-double constant term, then P's coefficients (acos.c `cc`)
#[rustfmt::skip]
static CC: [[u64; 8]; 33] = [
    [0x3ff0000000000000, 0x0000000000000000, 0x3fc5555555555555, 0x3fb33333333333e4,
     0x3fa6db6db6d31f82, 0x3f9f1c71f6889397, 0x3f96e874b7045b46, 0x3f91f753132271e2],
    [0x3ff0055a27e0d033, 0xbc9d9ba10494c062, 0x3fc57c00cb5d6c4d, 0x3fb37881f5649a75,
     0x3fa759af49d494dd, 0x3fa002e1864dda2e, 0x3f97c2d5d468cdd9, 0x3f9292834c025357],
    [0x3ff00abe0c129e1e, 0x3c67ceb0ee49d42a, 0x3fc5a3385d5c7ba5, 0x3fb3bf51056f6637,
     0x3fa7dba76b124b37, 0x3fa07be4b02e94c4, 0x3f98a6bb92513f01, 0x3f936afd4c615aec],
    [0x3ff0102bcffd6acd, 0xbc8c2294c65d2e86, 0x3fc5caff17351901, 0x3fb407abbc04feb3,
     0x3fa86179b8005949, 0x3fa0f97520bd4e72, 0x3f99950c5c89f3df, 0x3f944f2344e7b664],
    [0x3ff015a397cf0f1c, 0xbc8eebd6ccfe3ee3, 0x3fc5f3581be7b08b, 0x3fb4519ddf1ae531,
     0x3fa8eb4b6ee35e92, 0x3fa17bc85414cd46, 0x3f9a8e5895e3fcf9, 0x3f953fafdc629400],
    [0x3ff01b2588811eeb, 0x3c47193e5d0a915f, 0x3fc61c46a67205d2, 0x3fb49d33a6eeae0b,
     0x3fa979438563c014, 0x3fa20316ae977f05, 0x3f9b9339afb53aa4, 0x3f963d6b02c42d0a],
    [0x3ff020b1c7df0575, 0xbc8dd547e329c1e5, 0x3fc645ce0ab901bb, 0x3fb4ea79c34fc7a6,
     0x3faa0b8ac08940ec, 0x3fa28f9babd0629b, 0x3f9ca452cf90a55e, 0x3f97492b016730ef],
    [0x3ff026487c8c5d71, 0xbc95fd9b68dc3b6e, 0x3fc66ff1b67d5d70, 0x3fb5397d613373eb,
     0x3faaa24bce3aeb4a, 0x3fa3219610b150ac, 0x3f9dc251825103f1, 0x3f9863d5a3932532],
    [0x3ff02be9ce0b87cd, 0x3c7e5d09da2e0f04, 0x3fc69ab5325bc359, 0x3fb58a4c3097aab3,
     0x3fab3db3605f46f2, 0x3fa3b94821742cab, 0x3f9eedee7da72a15, 0x3f998e6179a3e9a0],
    [0x3ff03195e4c483f1, 0xbc95db10ad66eacb, 0x3fc6c61c22d908f0, 0x3fb5dcf46ab9f2cb,
     0x3fabddf049bb1f4d, 0x3fa456f7db6ac768, 0x3fa013f738bd7bb3, 0x3f9ac9d739783d21],
    [0x3ff0374cea0c0c9f, 0xbc9917bff5241c76, 0x3fc6f22a497b2ec0, 0x3fb63184d8a79db5,
     0x3fac83339caf946e, 0x3fa4faef331019d4, 0x3fa0b8917547d678, 0x3f9c17533f147e1c],
    [0x3ff03d0f082afcc8, 0xbc9018bbcddb49eb, 0x3fc71ee385efdf06, 0x3fb6880cda2d3885,
     0x3fad2db0cbfae54d, 0x3fa5a57c56b50c5e, 0x3fa16535a40098b2, 0x3f9d780730b8ebb8],
    [0x3ff042dc6a65ffbf, 0xbc8c7ea28dce95d1, 0x3fc74c4bd7412f9e, 0x3fb6e09c6d2b72bc,
     0x3faddd9dcda253de, 0x3fa656f1f62b5001, 0x3fa21a5ae2ac77ee, 0x3f9eed3bca067f0e],
    [0x3ff048b53d05907b, 0x3c9634fffed6e2a6, 0x3fc77a675d1978be, 0x3fb73b4435583415,
     0x3fae9333402ebbf3, 0x3fa70fa78fd9f73f, 0x3fa2d8804d934fe1, 0x3fa03c29691a281c],
    [0x3ff04e99ad5e4bcd, 0xbc9e97a72fe827e0, 0x3fc7a93a5917200c, 0x3fb7981584731c05,
     0x3faf4eac9268fae2, 0x3fa7cff9c3b19721, 0x3fa3a02d9c1e0145, 0x3fa10d64a0e56953],
    [0x3ff05489e9d99995, 0x3c8d177637ec6a2b, 0x3fc7d8c930314681, 0x3fb7f72262f532e4,
     0x3fb0082416e39013, 0x3fa8984aac80ddf4, 0x3fa471f3caf18eb8, 0x3fa1eb1cce6dd570],
    [0x3ff05a8621feb16b, 0xbc7e5b33b1407c5f, 0x3fc809186c2e57dd, 0x3fb8587d99442dc8,
     0x3fb06c23d1dfcb7f, 0x3fa969024036dd22, 0x3fa54e6dd4d2af33, 0x3fa2d62f439f2a31],
    [0x3ff0608e867bff30, 0x3c8cbef5d8580027, 0x3fc83a2cbd2d8ba2, 0x3fb8bc3ab9724c6e,
     0x3fb0d377ef1e0c39, 0x3faa428eb7addf84, 0x3fa636417bc01ff2, 0x3fa3cf8acc7eb2a0],
    [0x3ff066a34930ec8d, 0xbc9480f445fedad1, 0x3fc86c0afb447a74, 0x3fb9226e29948d9c,
     0x3fb13e44a9b5a3a6, 0x3fab2564fea8b3fe, 0x3fa72a2023d92458, 0x3fa4d8313cec3485],
    [0x3ff06cc49d38146c, 0xbc8b55394f4fc07b, 0x3fc89eb82831feed, 0x3fb98b2d2eb9bb23,
     0x3fb1acb01e9ab414, 0x3fac12012cbd00c6, 0x3fa82ac7c1d15c38, 0x3fa5f13925c6edca],
    [0x3ff072f2b6f1e601, 0xbc92dcbb05419970, 0x3fc8d2397127aebb, 0x3fb9f68df88da51d,
     0x3fb21ee26a4f62a1, 0x3fad08e707f7ae6f, 0x3fa93903dee3feb0, 0x3fa71bcfb5c57b59],
    [0x3ff0792dcc0fbd20, 0xbc75bf23ee4f9d54, 0x3fc9069430ab508a, 0x3fba64a7adb4cd85,
     0x3fb29505c8b48349, 0x3fae0aa2921cfa60, 0x3faa55aeb46f4322, 0x3fa8593acad3bece],
    [0x3ff07f76139f761d, 0x3c9fa1046481bb82, 0x3fc93bcdf091cca6, 0x3fbad59278edc42f,
     0x3fb30f46b7261652, 0x3faf17c8a17c843e, 0x3fab81b2619e15b5, 0x3fa9aadb395f5ae4],
    [0x3ff085cbc61783c1, 0x3c90a6e9efa20176, 0x3fc971ec6c1531e4, 0x3fbb496797068912,
     0x3fb38dd419140184, 0x3fb0187bc3357bbb, 0x3facbe0a3dcafe26, 0x3fab122f4fa499d0],
    [0x3ff08c2f1d638e4c, 0x3c7b47c159534a3d, 0x3fc9a8f592078624, 0x3fbbc04165b57ab2,
     0x3fb410df5f4bed1d, 0x3fb0ab6bdf478c71, 0x3fae0bc44a945c64, 0x3fac90d59bcd5701],
    [0x3ff092a054f1a2fc, 0xbc92f657224e9830, 0x3fc9e0ef87243a2c, 0x3fbc3a3b7366a278,
     0x3fb4989cb22e2175, 0x3fb1450e5ba7ad39, 0x3faf6c02c8f0ef93, 0x3fae288ffc8d182c],
    [0x3ff0991fa9bffbf4, 0xbc5ca1140a1abbf4, 0x3fca19e0a8823b80, 0x3fbcb772900f9c24,
     0x3fb525431f0cbb2e, 0x3fb1e5c2d06804e1, 0x3fb06ffefa7aa6b8, 0x3fafdb4704dca347],
    [0x3ff09fad5a6b68f9, 0x3c7aa1f06e92964e, 0x3fca53cf8e28c50e, 0x3fbd3804df1de350,
     0x3fb5b70cc8fa98dc, 0x3fb28def298c979b, 0x3fb13482f6347eeb, 0x3fb0d586de48358c],
    [0x3ff0a649a73e61f2, 0x3c874ac0d817e9c7, 0x3fca8ec30dc93891, 0x3fbdbc11ea950625,
     0x3fb64e371d5616d3, 0x3fb33e0023936249, 0x3fb204426263066a, 0x3fb1cd12e4629723],
    [0x3ff0acf4d240ccc4, 0x3c9da890f3b40bd3, 0x3fcacac23da07797, 0x3fbe43bab7741a98,
     0x3fb6eb030c631819, 0x3fb3f669d2eb516e, 0x3fb2e0006ae505ae, 0x3fb2d58204457c82],
    [0x3ff0b3af1f4880bb, 0x3c7f450fb78d32ba, 0x3fcb07d4778263af, 0x3fbecf21db7be0ef,
     0x3fb78db5465013e4, 0x3fb4b7a8376f0996, 0x3fb3c88f9f2ef221, 0x3fb3f02ad9eb9753],
    [0x3ff0ba78d40a9260, 0xbc957b07a441e242, 0x3fcb46015c126262, 0x3fbf5e6b94713f3d,
     0x3fb836967d0afecf, 0x3fb5823fdd1707b9, 0x3fb4bed355269dc2, 0x3fb51e83065121cf],
    [0x3ff0c152382d7366, 0xbc9ee6913347c2a6, 0x3fcb8550d62bfb6e, 0x3fbff1bde0fa3cad,
     0x3fb8e5f3ab550989, 0x3fb656be8b38ebaf, 0x3fb5c3c13008a099, 0x3fb662225a1b4f77],
];

/// sin(j pi/64) for 0 <= j <= 32 as [low, high] (acos.c `s`)
#[rustfmt::skip]
static SIN_PI64: [[u64; 2]; 33] = [
    [0x0000000000000000, 0x0000000000000000],
    [0xbc2912bd0d569a90, 0x3fa91f65f10dd814],
    [0xbc3e2718d26ed688, 0x3fb917a6bc29b42c],
    [0x3c513000a89a11e0, 0x3fc2c8106e8e613a],
    [0xbc626d19b9ff8d82, 0x3fc8f8b83c69a60b],
    [0xbc642deef11da2c4, 0x3fcf19f97b215f1b],
    [0xbc75d28da2c4612d, 0x3fd294062ed59f06],
    [0xbc1efdc0d58cf620, 0x3fd58f9a75ab1fdd],
    [0xbc672cedd3d5a610, 0x3fd87de2a6aea963],
    [0x3c65b362cb974183, 0x3fdb5d1009e15cc0],
    [0x3c5e0d891d3c6841, 0x3fde2b5d3806f63b],
    [0xbc8a5a014347406c, 0x3fe073879922ffee],
    [0x3c8b25dd267f6600, 0x3fe1c73b39ae68c8],
    [0xbc6efcc626f74a6f, 0x3fe30ff7fce17035],
    [0x3c68076a2cfdc6b3, 0x3fe44cf325091dd6],
    [0xbc875720992bfbb2, 0x3fe57d69348ceca0],
    [0xbc8bdd3413b26456, 0x3fe6a09e667f3bcd],
    [0xbc70f537acdf0ad7, 0x3fe7b5df226aafaf],
    [0xbc82c5e12ed1336d, 0x3fe8bc806b151741],
    [0xbc830ee286712474, 0x3fe9b3e047f38741],
    [0x3c39f630e8b6dac8, 0x3fea9b66290ea1a3],
    [0xbc8bc69f324e6d61, 0x3feb728345196e3e],
    [0xbc76e0b1757c8d07, 0x3fec38b2f180bdb1],
    [0xbc5e7b6bb5ab58ae, 0x3feced7af43cc773],
    [0x3c7457e610231ac2, 0x3fed906bcf328d46],
    [0xbc8014c76c126527, 0x3fee212104f686e5],
    [0x3c8760b1e2e3f81e, 0x3fee9f4156c62dda],
    [0x3c752c7adc6b4989, 0x3fef0a7efb9230d7],
    [0x3c7562172a361fd3, 0x3fef6297cff75cb0],
    [0xbc87a0a8ca13571f, 0x3fefa7557f08a517],
    [0xbc887df6378811c7, 0x3fefd88da3d12526],
    [0xbc6c57bc2e24aa15, 0x3feff621e3796d7e],
    [0x0000000000000000, 0x3ff0000000000000],
];
