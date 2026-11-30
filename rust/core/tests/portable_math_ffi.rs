//! The bindings' correctly rounded math, called through the C ABI. Each
//! argument is one the platform libm of x86-64 or aarch64 hosts rounds to the
//! neighboring double; the expected bits are MPFR's.

use tempo_core::ffi::{
    tempo_math_atan2_v1, tempo_math_cos_v1, tempo_math_hypot_v1, tempo_math_sin_v1,
};

#[test]
fn the_exports_return_correctly_rounded_bits() {
    let hypot = tempo_math_hypot_v1(
        f64::from_bits(0xbfaf269a9d53a958),
        f64::from_bits(0xbfb54243e0f42c04),
    );
    assert_eq!(hypot.to_bits(), 0x3fba5a9db05162bf);
    let atan2 = tempo_math_atan2_v1(
        f64::from_bits(0x3ff7c6f70216fc38),
        f64::from_bits(0x4024299645032b20),
    );
    assert_eq!(atan2.to_bits(), 0x3fc2bbccac47ae41);
    let x = f64::from_bits(0x400fdc6dc3182744);
    assert_eq!(tempo_math_sin_v1(x).to_bits(), 0xbfe7d9cabc00dcd2);
    assert_eq!(tempo_math_cos_v1(x).to_bits(), 0xbfe555845fd2374f);
}
