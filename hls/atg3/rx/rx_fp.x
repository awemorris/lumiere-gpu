// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// fp32 arithmetic of the rasterizer.
//
// Source: atg3.md section 5.3 ("Arithmetic": one operation at a time, rounded to nearest,
// ties to even; a denormal operand counts as 0, a result below 2^-126 after rounding to 24
// bits becomes 0; NaN is 0x7FC00000).

import float32;

pub type F32 = float32::F32;

pub const ZERO = F32 { sign: u1:0, bexp: u8:0, fraction: u23:0 };
pub const ONE = F32 { sign: u1:0, bexp: u8:127, fraction: u23:0 };

// Subpixel positions count 1/256 pixel.
pub const SUBPIXEL_BITS = u32:8;

// 2^14 - 1/256 pixels, where window coordinates saturate.
pub const MAX_COORDINATE = s24:0x3f_ffff;

pub fn bits_of(f: F32) -> u32 { float32::flatten(f) }

pub fn from_bits(b: u32) -> F32 { float32::subnormals_to_zero(float32::unflatten(b)) }

pub fn add(a: F32, b: F32) -> F32 { float32::subnormals_to_zero(float32::add(a, b)) }

pub fn negate(a: F32) -> F32 { F32 { sign: !a.sign, ..a } }

pub fn abs(a: F32) -> F32 { F32 { sign: u1:0, ..a } }

pub fn sub(a: F32, b: F32) -> F32 { add(a, negate(b)) }

pub fn is_zero(a: F32) -> bool { a.bexp == u8:0 }

// The library rounds a product below 2^-126 to fewer than 24 bits, which can lift it to
// 2^-126.  So a small product is made 2^64 times as large, and lowered after the rounding.
pub fn mul(a: F32, b: F32) -> F32 {
    let small = !is_zero(a) && !is_zero(b) && (a.bexp as u9) + (b.bexp as u9) < u9:160;
    if small {
        let (low, other) = if a.bexp < b.bexp { (a, b) } else { (b, a) };
        let r = float32::mul(F32 { bexp: low.bexp + u8:64, ..low }, other);
        if r.bexp <= u8:64 {
            F32 { sign: r.sign, ..ZERO }
        } else {
            F32 { bexp: r.bexp - u8:64, ..r }
        }
    } else {
        float32::subnormals_to_zero(float32::mul(a, b))
    }
}

pub fn is_finite(a: F32) -> bool { a.bexp != u8:255 }

// Comparisons with a NaN are false.
pub fn less(a: F32, b: F32) -> bool { float32::lt_2(a, b) }

pub fn less_equal(a: F32, b: F32) -> bool { float32::lte_2(a, b) }

pub fn max(a: F32, b: F32) -> F32 { if less(a, b) { b } else { a } }

pub fn min(a: F32, b: F32) -> F32 { if less(b, a) { b } else { a } }

pub fn clamp(a: F32, low: F32, high: F32) -> F32 { min(max(a, low), high) }

// Correctly rounded a / b.
pub fn div(a: F32, b: F32) -> F32 {
    let sign = a.sign ^ b.sign;
    let a_special = !is_finite(a);
    let b_special = !is_finite(b);
    let is_nan = float32::is_nan(a) || float32::is_nan(b) || (a_special && b_special) ||
                 (is_zero(a) && is_zero(b));
    if is_nan {
        float32::qnan()
    } else if a_special || is_zero(b) {
        float32::inf(sign)
    } else if b_special || is_zero(a) {
        F32 { sign, ..ZERO }
    } else {
        let dividend = (u1:1 ++ a.fraction) as u64 << u32:26;
        let divisor = (u1:1 ++ b.fraction) as u64;
        let quotient = dividend / divisor;
        let rest = quotient * divisor != dividend;
        // The quotient of the significands is in (1/2, 2): bit 26 or bit 25 leads.
        let big = quotient[26:27];
        let q = if big { quotient } else { quotient << u32:1 };
        let significand = q[3:27];
        let round_up = q[2:3] && (q[0:2] != u2:0 || rest || significand[0:1]);
        let rounded = (significand as u25) + (round_up as u25);
        // A carry leaves a significand of 0.
        let exponent =
            (a.bexp as s12) - (b.bexp as s12) + s12:126 + (big as s12) + (rounded[24:25] as s12);
        if exponent >= s12:255 {
            float32::inf(sign)
        } else if exponent <= s12:0 {
            F32 { sign, ..ZERO }
        } else {
            F32 { sign, bexp: exponent as u8, fraction: rounded[0:23] }
        }
    }
}

pub fn recip(a: F32) -> F32 { div(ONE, a) }

// a * 2^n, for results that are normal numbers.
fn scale(a: F32, n: s10) -> F32 {
    if is_zero(a) { a } else { F32 { bexp: ((a.bexp as s10) + n) as u8, ..a } }
}

// n / 2^fraction_bits, rounded once.
pub fn from_fixed<N: u32>(n: sN[N], fraction_bits: u5) -> F32 {
    scale(float32::cast_from_fixed_using_rne<N>(n), -(fraction_bits as s10))
}

// A distance or position in 1/256 pixel, in pixels.
pub fn from_subpixel(n: s24) -> F32 { from_fixed<u32:24>(n, u5:8) }

// A window coordinate or a width: nearest 1/256 pixel, ties to even, saturated.  A NaN
// gives 0.
pub fn to_subpixel(a: F32) -> s24 {
    // 2^23 and above do not fit.
    let exponent = (a.bexp as s10) - s10:127 + (SUBPIXEL_BITS as s10);
    let magnitude = if float32::is_nan(a) || is_zero(a) {
        s26:0
    } else if exponent >= s10:23 {
        s26:0x100_0000
    } else {
        // 24 bits of significand, 23 - exponent of them below the point.
        let shift = s10:23 - exponent;
        let shift = if shift > s10:30 { u32:30 } else { shift as u32 };
        let wide = (u1:1 ++ a.fraction) as u64 << u32:31;
        let value = wide >> shift;
        let sticky = (value << shift) != wide;
        let whole = value[31:55];
        let half = value[30:31];
        let more = value[0:30] != u30:0 || sticky;
        let step = half && (more || whole[0:1]);
        (whole as s26) + (step as s26)
    };
    let value = if a.sign { -magnitude } else { magnitude };
    let limit = MAX_COORDINATE as s26;
    (if value > limit {
        limit
    } else if value < -limit {
        -limit
    } else {
        value
    }) as
    s24
}

const TWO = u32:0x4000_0000;
const THREE = u32:0x4040_0000;
const MINUS = u32:0x8000_0000;
const INF = u32:0x7f80_0000;
const NAN = u32:0x7fc0_0000;

fn div_bits(a: u32, b: u32) -> u32 { bits_of(div(from_bits(a), from_bits(b))) }

#[test]
fn div_test() {
    let one = bits_of(ONE);
    assert_eq(div_bits(one, THREE), u32:0x3eaa_aaab);
    assert_eq(div_bits(TWO, THREE), u32:0x3f2a_aaab);
    assert_eq(div_bits(MINUS | THREE, TWO), u32:0xbfc0_0000);
    assert_eq(div_bits(one, one), one);
    assert_eq(div_bits(one, u32:0x4120_0000), u32:0x3dcc_cccd);  // 0.1
    // (2 - 2^-23) / (1 + 2^-23) = 2 - 3 * 2^-23 + ...: the largest quotients.
    assert_eq(div_bits(u32:0x3fff_ffff, u32:0x3f80_0001), u32:0x3fff_fffd);
    // 1 / (1 - 2^-24) = 1 + 2^-24 + 2^-48: just above half a unit.
    assert_eq(div_bits(one, u32:0x3f7f_ffff), u32:0x3f80_0001);
    // 1 / (1 + 2^-23) = 1 - 2 * 2^-24 + 2^-46.
    assert_eq(div_bits(one, u32:0x3f80_0001), u32:0x3f7f_fffe);
    assert_eq(div_bits(one, u32:0), INF);
    assert_eq(div_bits(one, MINUS), MINUS | INF);
    assert_eq(div_bits(one, MINUS | INF), MINUS);
    assert_eq(div_bits(u32:0, u32:0), NAN);
    assert_eq(div_bits(INF, INF), NAN);
    // 2^-127 is a denormal; 2^128 is too large.
    assert_eq(div_bits(one, u32:0x7f00_0000), u32:0);
    assert_eq(div_bits(u32:0x4080_0000, u32:0x0080_0000), INF);
    // A denormal operand is 0.
    assert_eq(div_bits(one, u32:1), INF);
}

#[test]
fn div_identity_test() {
    // (n * d) / d = n for products that are exact.
    for (n, ()) in u32:1..u32:40 {
        for (d, ()) in u32:1..u32:40 {
            let a = float32::from_uint32(n * d);
            assert_eq(div(a, float32::from_uint32(d)), float32::from_uint32(n));
        }(());
    }(());
}

#[test]
fn arithmetic_test() {
    let tiny = from_bits(u32:0x0080_0000);
    // Half of the smallest normal number.
    assert_eq(is_zero(mul(tiny, from_bits(u32:0x3f00_0000))), true);
    assert_eq(is_zero(sub(from_bits(u32:0x0080_0001), tiny)), true);
    assert_eq(from_bits(u32:0x007f_ffff), ZERO);
    // (1 - 2^-24) * 2^-126 has 24 bits and is below 2^-126; one unit more is 2^-126.
    assert_eq(is_zero(mul(from_bits(u32:0x3f7f_ffff), tiny)), true);
    assert_eq(mul(from_bits(u32:0x3f7f_ffff), from_bits(u32:0x0080_0001)), tiny);
    assert_eq(is_zero(div(tiny, from_bits(u32:0x3f80_0001))), true);
    assert_eq(bits_of(add(from_bits(INF), from_bits(MINUS | INF))), NAN);
    assert_eq(bits_of(mul(from_bits(INF), ZERO)), NAN);
    // 1 + 2^-24 is a tie.
    assert_eq(add(ONE, from_bits(u32:0x3380_0000)), ONE);
    let nan = from_bits(NAN);
    assert_eq((less(nan, ONE), less_equal(ONE, nan)), (false, false));
    assert_eq(less_equal(ZERO, from_bits(MINUS)), true);
    assert_eq(clamp(from_bits(THREE), ZERO, ONE), ONE);
}

#[test]
fn fixed_test() {
    assert_eq(to_subpixel(ONE), s24:256);
    // 1/512 and 3/512 are ties.
    assert_eq(to_subpixel(from_bits(u32:0x3b00_0000)), s24:0);
    assert_eq(to_subpixel(from_bits(u32:0x3bc0_0000)), s24:2);
    assert_eq(to_subpixel(from_bits(u32:0xbbc0_0000)), s24:-2);
    assert_eq(to_subpixel(from_bits(u32:0x3b00_0001)), s24:1);
    assert_eq(to_subpixel(from_bits(u32:0x0080_0000)), s24:0);
    // 16383.99609375, 16384 and infinity.
    assert_eq(to_subpixel(from_bits(u32:0x467f_fffc)), MAX_COORDINATE);
    assert_eq(to_subpixel(from_bits(u32:0x4680_0000)), MAX_COORDINATE);
    assert_eq(to_subpixel(from_bits(MINUS | INF)), -MAX_COORDINATE);
    assert_eq(to_subpixel(from_bits(NAN)), s24:0);
    assert_eq(bits_of(from_subpixel(s24:-384)), u32:0xbfc0_0000);
    assert_eq(from_subpixel(s24:0), ZERO);
}
