// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Conversion of a binary32 or 32-bit integer value to one component of a
// format, by the "Writing" and "Depth and stencil" rules of ghci-1.1.md section
// 8.5.3: the reverse of common/fmt_num.x.  The sRGB codes are in fmt_srgb.x.
//
//   UNORM:  clamp to [0, 1], nearest, ties to even; NaN gives 0.
//   SNORM:  clamp to [-1, 1], nearest, ties to even; NaN gives 0.  The code
//           -2^(N-1) is never made.
//   16-bit SFLOAT: nearest, ties to even; overflow gives infinity.  Denormal
//           halves are written.  A NaN gives a quiet NaN, here always 0x7e00.
//   UFLOAT: as SFLOAT, but all negative values give 0.
//   UINT, SINT: the low bits.
//   E5B9G9R9: halves round up; NaN and negative values give 0, large ones 65408.
//
// Section 8.5.3 leaves a choice in two places.  The *_allowed functions accept
// every result that it permits; the others give the result of this device
// (atg3.md section 5.7, "Precision").
//
// A binary32 denormal is far below half a step of every type here, so whether
// it is flushed first cannot be seen.

import common.fmt_num;

fn is_nan(x: u32) -> bool { x[0:31] > u31:0x7f80_0000 }

// value / 2^shift rounded to the nearest integer, ties to even.
fn shift_round_even<N: u32, F: u32 = {N + u32:2}, W: u32 = {N + F}>(value: uN[N], shift: u8) -> uN[N] {
    // With F = N + 2 fraction bits no bit is lost up to a shift of F, and a
    // larger shift gives less than 1/4.
    let amount = if shift as u32 > F { F } else { shift as u32 };
    let shifted = ((value as uN[W]) << F) >> amount;
    let whole = (shifted >> F) as uN[N];
    let fraction = shifted as uN[F];
    let half = uN[F]:1 << (F - u32:1);
    let up = fraction > half || (fraction == half && whole[0:1] == u1:1);
    whole + (up as uN[N])
}

// |x| * (2^width - 1) rounded to nearest, ties to even, with |x| clamped to 1.
// x is not a NaN; width is 1..24.
fn magnitude_to_unorm(x: u31, width: u6) -> u24 {
    let exponent = x[23:31];
    let significand = u1:1 ++ x[0:23];
    let full = ((u25:1 << width) - u25:1) as u24;
    // significand * full is exact in 48 bits; its unit is 2^(exponent - 150).
    let product = ((significand as u48) << width) - (significand as u48);
    let rounded = shift_round_even(product, u8:150 - exponent) as u24;
    if exponent == u8:0 {
        u24:0
    } else if exponent >= u8:127 {
        full
    } else {
        rounded
    }
}

// Width 1..24.
pub fn f32_to_unorm(x: u32, width: u6) -> u24 {
    if is_nan(x) || x[31:32] == u1:1 { u24:0 } else { magnitude_to_unorm(x[0:31], width) }
}

// c / 255 * (2^width - 1) rounded to nearest, for an 8-bit code c and a width of
// 5 or 6.  No tie: 2 c (2^width - 1) is even and an odd multiple of 255 is odd.
fn unorm8_to_unorm(c: u8, width: u6) -> u24 {
    let product = (c as u16) * ((u16:1 << width) - u16:1);
    // round(p / 255) for p below 2^16 - 128.
    let p = product + u16:128;
    ((p + (p >> u32:8)) >> u32:8) as u24
}

// A channel of fewer than 8 bits, rounded to 8 bits first and then to the width
// of the channel, as the ROP does it for 0x02 and 0x03 (atg3.md section 5.7).
pub fn f32_to_unorm_by_8(x: u32, width: u6) -> u24 {
    unorm8_to_unorm(f32_to_unorm(x, u6:8) as u8, width)
}

// Whether a device may write `code` for x in a UNORM channel: the nearest code,
// or for fewer than 8 bits also the code after rounding to 8 bits.
pub fn unorm_code_allowed(x: u32, width: u6, code: u24) -> bool {
    let narrow = width < u6:8;
    code == f32_to_unorm(x, width) || (narrow && code == f32_to_unorm_by_8(x, width))
}

// Width 2..16; the result is in two's complement in the low `width` bits.
pub fn f32_to_snorm(x: u32, width: u6) -> u16 {
    let magnitude = magnitude_to_unorm(x[0:31], width - u6:1) as u16;
    let code = if x[31:32] == u1:1 { -magnitude } else { magnitude };
    let mask = ((u17:1 << width) - u17:1) as u16;
    if is_nan(x) { u16:0 } else { code & mask }
}

// |x| as {exponent[4:0], fraction[M-1:0]} with bias 15, rounded to nearest,
// ties to even.  Overflow gives infinity.  x is not a NaN.
fn magnitude_to_small_float<M: u32, W: u32 = {M + u32:5}>(x: u31) -> uN[W] {
    let exponent = x[23:31];
    let normal = exponent > u8:112;
    // Normal: rebias, and drop 23 - M fraction bits.  Denormal: the unit of the
    // result is 2^(-14 - M) and that of the significand 2^(exponent - 150).
    let (value, shift) = if normal {
        ((exponent - u8:112)[0:5] ++ x[0:23], u8:23 - (M as u8))
    } else {
        (u5:1 ++ x[0:23], u8:136 - (M as u8) - exponent)
    };
    // A carry out of the fraction goes to the exponent: from the largest
    // denormal to the smallest normal, and from the largest finite value to
    // infinity.
    let rounded = shift_round_even(value, shift) as uN[W];
    if exponent >= u8:143 {
        u5:31 ++ uN[M]:0
    } else if exponent == u8:0 {
        uN[W]:0
    } else {
        rounded
    }
}

pub fn f32_to_half(x: u32) -> u16 {
    if is_nan(x) { u16:0x7e00 } else { x[31:32] ++ magnitude_to_small_float<u32:10>(x[0:31]) }
}

// Whether a device may write `code` for x in a 16-bit float: any quiet NaN for
// a NaN.
pub fn half_code_allowed(x: u32, code: u16) -> bool {
    if is_nan(x) { code[9:15] == u6:0x3f } else { code == f32_to_half(x) }
}

// The unsigned small floats: 11 bits with M = 6, 10 bits with M = 5.
fn f32_to_ufloat<M: u32, W: u32 = {M + u32:5}>(x: u32) -> uN[W] {
    let infinity = u5:31 ++ uN[M]:0;
    if is_nan(x) {
        infinity | (uN[W]:1 << (M - u32:1))
    } else if x[31:32] == u1:1 {
        uN[W]:0
    } else {
        magnitude_to_small_float<M>(x[0:31])
    }
}

pub fn f32_to_ufloat11(x: u32) -> u11 { f32_to_ufloat<u32:6>(x) }

pub fn f32_to_ufloat10(x: u32) -> u10 { f32_to_ufloat<u32:5>(x) }

// UINT and SINT: the low bits, without a clamp.  Width 1..32.
pub fn low_bits(x: u32, width: u6) -> u32 { x & (((u33:1 << width) - u33:1) as u32) }

// Largest value of E5B9G9R9: 511 * 2^(31 - 15 - 9) = 65408.
const SHARED_MAX = u32:0x477f_8000;

// floor(x / 2^(exponent - 24) + 1/2) for a clamped x.
fn shared_mantissa(x: u32, exponent: u8) -> u10 {
    let e = x[23:31];
    let significand = (u1:1 ++ x[0:23]) as u25;
    // The unit of the significand is 2^(e - 150); the shift is 15 or more.
    let shift = u8:126 + exponent - e;
    let half = u25:1 << (shift - u8:1);
    if e == u8:0 || shift > u8:24 { u10:0 } else { ((significand + half) >> shift) as u10 }
}

// {exponent[4:0], B[8:0], G[8:0], R[8:0]} of three binary32 values.
pub fn f32_to_shared_exponent(rgb: u32[3]) -> u32 {
    let clamped = map(rgb, |x| -> u32 {
        if x[31:32] == u1:1 || x[0:31] > u31:0x7f80_0000 {
            u32:0
        } else if x > SHARED_MAX {
            SHARED_MAX
        } else {
            x
        }
    });
    // Positive binary32 values compare as integers.
    let max_rg = if clamped[0] > clamped[1] { clamped[0] } else { clamped[1] };
    let largest = if max_rg > clamped[2] { max_rg } else { clamped[2] };
    // max(-16, floor(log2(largest))) + 16; the bias of binary32 is 127.
    let first = if largest[23:31] <= u8:111 { u8:0 } else { largest[23:31] - u8:111 };
    // The rounded mantissa of the largest component can reach 512; then the
    // exponent grows by 1.  It cannot with an exponent of 31, because of the
    // clamp.
    let round_up = shared_mantissa(largest, first) == u10:512;
    let exponent = first + (round_up as u8);
    let mantissas = map(clamped, |x| shared_mantissa(x, exponent));
    (exponent as u5) ++ (mantissas[2] as u9) ++ (mantissas[1] as u9) ++ (mantissas[0] as u9)
}

const ONE = fmt_num::F32_ONE;
const HALF = u32:0x3f00_0000;
const INF = u32:0x7f80_0000;
const NEG = u32:0x8000_0000;

#[test]
fn unorm_ends_test() {
    for (width, ()) in u6:1..u6:25 {
        let full = ((u25:1 << width) - u25:1) as u24;
        assert_eq(f32_to_unorm(u32:0, width), u24:0);
        assert_eq(f32_to_unorm(NEG, width), u24:0);
        assert_eq(f32_to_unorm(NEG | ONE, width), u24:0);
        assert_eq(f32_to_unorm(ONE, width), full);
        assert_eq(f32_to_unorm(u32:0x4000_0000, width), full);
        assert_eq(f32_to_unorm(INF, width), full);
        assert_eq(f32_to_unorm(NEG | INF, width), u24:0);
        assert_eq(f32_to_unorm(u32:0x7fc0_0000, width), u24:0);
        assert_eq(f32_to_unorm(u32:0xffff_ffff, width), u24:0);
        assert_eq(f32_to_unorm(u32:0x7f80_0001, width), u24:0);
        // Denormals.
        assert_eq(f32_to_unorm(u32:0x007f_ffff, width), u24:0);
        assert_eq(f32_to_unorm(u32:1, width), u24:0);
        // 1/2 is the only tie: (2^N - 1) / 2 lies between 2^(N-1) - 1 and
        // 2^(N-1).  The even one is 2^(N-1), and 0 for one bit.
        let even = if width == u6:1 { u24:0 } else { u24:1 << (width - u6:1) };
        assert_eq(f32_to_unorm(HALF, width), even);
        assert_eq(f32_to_unorm(HALF + u32:1, width) >= u24:1 << (width - u6:1), true);
    }(());
    // Just below 1/2.
    assert_eq(f32_to_unorm(HALF - u32:1, u6:8), u24:127);
    assert_eq(f32_to_unorm(HALF - u32:1, u6:16), u24:32767);
}

#[test]
fn snorm_ends_test() {
    assert_eq(f32_to_snorm(ONE, u6:8), u16:0x7f);
    assert_eq(f32_to_snorm(NEG | ONE, u6:8), u16:0x81);
    assert_eq(f32_to_snorm(INF, u6:8), u16:0x7f);
    assert_eq(f32_to_snorm(NEG | INF, u6:16), u16:0x8001);
    assert_eq(f32_to_snorm(NEG, u6:8), u16:0);
    assert_eq(f32_to_snorm(u32:0xffc0_0000, u6:16), u16:0);
    // 63.5 and 16383.5: ties, to even away from zero on both sides.
    assert_eq(f32_to_snorm(HALF, u6:8), u16:64);
    assert_eq(f32_to_snorm(NEG | HALF, u6:8), u16:0xc0);
    assert_eq(f32_to_snorm(HALF - u32:1, u6:8), u16:63);
    assert_eq(f32_to_snorm(NEG | HALF, u6:16), u16:0xc000);
    assert_eq(f32_to_snorm(NEG | u32:1, u6:16), u16:0);
}

#[test]
fn half_test() {
    assert_eq(f32_to_half(ONE), u16:0x3c00);
    assert_eq(f32_to_half(NEG), u16:0x8000);
    // 65504, then 65519.996 (below the tie) and 65520 (the tie, to even).
    assert_eq(f32_to_half(u32:0x477f_e000), u16:0x7bff);
    assert_eq(f32_to_half(u32:0x477f_efff), u16:0x7bff);
    assert_eq(f32_to_half(u32:0x477f_f000), u16:0x7c00);
    assert_eq(f32_to_half(u32:0x4780_0000), u16:0x7c00);
    assert_eq(f32_to_half(u32:0xff7f_ffff), u16:0xfc00);
    assert_eq(f32_to_half(INF), u16:0x7c00);
    assert_eq(f32_to_half(NEG | INF), u16:0xfc00);
    assert_eq(f32_to_half(u32:0xff80_0001), u16:0x7e00);
    // 1 + 2^-11 is a tie, to 1; 1 + 3 * 2^-11 is a tie, to 1 + 2^-9.
    assert_eq(f32_to_half(u32:0x3f80_1000), u16:0x3c00);
    assert_eq(f32_to_half(u32:0x3f80_1001), u16:0x3c01);
    assert_eq(f32_to_half(u32:0x3f80_3000), u16:0x3c02);
    // 2^-14, the smallest normal; just below it, rounded up to it; the largest
    // denormal, 1023 * 2^-24; 2^-24; the tie 2^-25, to 0; just above it.
    assert_eq(f32_to_half(u32:0x3880_0000), u16:0x0400);
    assert_eq(f32_to_half(u32:0x387f_ffff), u16:0x0400);
    assert_eq(f32_to_half(u32:0x387f_c000), u16:0x03ff);
    assert_eq(f32_to_half(u32:0x3380_0000), u16:0x0001);
    assert_eq(f32_to_half(u32:0x3300_0000), u16:0x0000);
    assert_eq(f32_to_half(u32:0x3300_0001), u16:0x0001);
    // 3 * 2^-25 is a tie between 1 and 2, to 2.
    assert_eq(f32_to_half(u32:0x33c0_0000), u16:0x0002);
    assert_eq(f32_to_half(NEG | u32:1), u16:0x8000);
}

#[test]
fn ufloat_test() {
    assert_eq(f32_to_ufloat11(ONE), u11:0x3c0);
    assert_eq(f32_to_ufloat10(ONE), u10:0x1e0);
    assert_eq(f32_to_ufloat11(NEG | ONE), u11:0);
    assert_eq(f32_to_ufloat11(NEG), u11:0);
    assert_eq(f32_to_ufloat11(NEG | INF), u11:0);
    assert_eq(f32_to_ufloat11(INF), u11:0x7c0);
    assert_eq(f32_to_ufloat10(INF), u10:0x3e0);
    assert_eq(f32_to_ufloat11(u32:0xffc0_0000), u11:0x7e0);
    assert_eq(f32_to_ufloat10(u32:0x7f80_0001), u10:0x3f0);
    // The largest finite values, 65024 and 64512; the ties 65280 and 65024 to the
    // power of two above them, which is infinity; just below the ties.
    assert_eq(f32_to_ufloat11(u32:0x477e_0000), u11:0x7bf);
    assert_eq(f32_to_ufloat11(u32:0x477e_ffff), u11:0x7bf);
    assert_eq(f32_to_ufloat11(u32:0x477f_0000), u11:0x7c0);
    assert_eq(f32_to_ufloat11(u32:0x7f7f_ffff), u11:0x7c0);
    assert_eq(f32_to_ufloat10(u32:0x477c_0000), u10:0x3df);
    assert_eq(f32_to_ufloat10(u32:0x477d_ffff), u10:0x3df);
    assert_eq(f32_to_ufloat10(u32:0x477e_0000), u10:0x3e0);
    assert_eq(f32_to_ufloat10(u32:0x4780_0000), u10:0x3e0);
    // 2^-20 and 2^-19, half of each (ties, to 0), and just above.
    assert_eq(f32_to_ufloat11(u32:0x3580_0000), u11:1);
    assert_eq(f32_to_ufloat11(u32:0x3500_0000), u11:0);
    assert_eq(f32_to_ufloat11(u32:0x3500_0001), u11:1);
    assert_eq(f32_to_ufloat10(u32:0x3600_0000), u10:1);
    assert_eq(f32_to_ufloat10(u32:0x3580_0000), u10:0);
    // 1 + 2^-7 is a tie for 11 bits, to 1.
    assert_eq(f32_to_ufloat11(u32:0x3f81_0000), u11:0x3c0);
    assert_eq(f32_to_ufloat11(u32:0x3f83_0000), u11:0x3c2);
}

#[test]
fn integer_test() {
    // The example of section 8.5.3.
    assert_eq(low_bits(u32:300, u6:8), u32:44);
    assert_eq(low_bits(u32:255, u6:8), u32:255);
    assert_eq(low_bits(u32:4, u6:2), u32:0);
    assert_eq(low_bits(u32:1025, u6:10), u32:1);
    assert_eq(low_bits(u32:0xffff_ff7f, u6:8), u32:0x7f);
    assert_eq(low_bits(u32:0x8000_0000, u6:16), u32:0);
    assert_eq(low_bits(u32:0xdead_beef, u6:32), u32:0xdead_beef);
}

// Section 8.5.3 about the two roundings: the result is one of the two codes
// nearest to the exact value, and a value that is a code gives that code.
#[test]
fn unorm_by_8_test() {
    // 0x3c8a_0000 = 0.0168457: 4.296 of 255 and 0.522 of 31.
    assert_eq(f32_to_unorm(u32:0x3c8a_0000, u6:5), u24:1);
    assert_eq(f32_to_unorm_by_8(u32:0x3c8a_0000, u6:5), u24:0);
    assert_eq(unorm_code_allowed(u32:0x3c8a_0000, u6:5, u24:0), true);
    assert_eq(unorm_code_allowed(u32:0x3c8a_0000, u6:5, u24:1), true);
    assert_eq(unorm_code_allowed(u32:0x3c8a_0000, u6:5, u24:2), false);
    for (width, ()) in u6:5..u6:7 {
        let full = ((u25:1 << width) - u25:1) as u24;
        for (c, ()) in u32:0..u32:64 {
            if c as u24 <= full {
                let x = fmt_num::unorm_width_to_f32(c as u24, width);
                assert_eq(f32_to_unorm_by_8(x, width), c as u24);
            } else {
            };
        }(());
        // Both ends of the interval of each 8-bit code c: the result r is within
        // one step of the exact value there, |r - x full| < 1.
        for (c, ()) in u32:0..u32:256 {
            let r = unorm8_to_unorm(c as u8, width) as s32;
            // The exact value is (2 c +- 1) full / 510 at the ends.
            let low = (s32:2 * (c as s32) - s32:1) * (full as s32);
            let high = (s32:2 * (c as s32) + s32:1) * (full as s32);
            let low = if low < s32:0 { s32:0 } else { low };
            let top = s32:510 * (full as s32);
            let high = if high > top { top } else { high };
            assert_eq(r * s32:510 - low < s32:510, true);
            assert_eq(high - r * s32:510 < s32:510, true);
        }(());
        assert_eq(f32_to_unorm_by_8(INF, width), full);
        assert_eq(f32_to_unorm_by_8(u32:0x7fc0_0000, width), u24:0);
        assert_eq(f32_to_unorm_by_8(NEG | ONE, width), u24:0);
    }(());
    // Other widths have one result.
    assert_eq(unorm_code_allowed(HALF, u6:8, u24:128), true);
    assert_eq(unorm_code_allowed(HALF, u6:8, u24:127), false);
}

#[test]
fn half_code_allowed_test() {
    assert_eq(half_code_allowed(u32:0x7f80_0001, f32_to_half(u32:0x7f80_0001)), true);
    assert_eq(half_code_allowed(u32:0x7fc0_0000, u16:0xffff), true);
    assert_eq(half_code_allowed(u32:0x7fc0_0000, u16:0x7c01), false);
    assert_eq(half_code_allowed(u32:0x7fc0_0000, u16:0x7c00), false);
    assert_eq(half_code_allowed(ONE, u16:0x3c00), true);
    assert_eq(half_code_allowed(ONE, u16:0x3c01), false);
}

#[test]
fn shared_exponent_test() {
    assert_eq(f32_to_shared_exponent(u32[3]:[0, ...]), u32:0);
    // 1.0 = 256 * 2^(16 - 24).
    assert_eq(f32_to_shared_exponent(u32[3]:[ONE, 0, 0]), u5:16 ++ u18:0 ++ u9:256);
    assert_eq(f32_to_shared_exponent(u32[3]:[ONE, HALF, ONE]), u5:16 ++ u9:256 ++ u9:128 ++ u9:256);
    // 65408 and above; infinity clamps too; NaN and negative values are 0.
    let big = u5:31 ++ u9:0 ++ u9:0 ++ u9:511;
    assert_eq(f32_to_shared_exponent(u32[3]:[SHARED_MAX, 0, 0]), big);
    assert_eq(f32_to_shared_exponent(u32[3]:[INF, u32:0x7fc0_0000, NEG | INF]), big);
    assert_eq(f32_to_shared_exponent(u32[3]:[u32:0xffc0_0000, NEG | ONE, NEG]), u32:0);
    // 511.5 / 512: the mantissa 511.5 rounds to 512, so the exponent grows.
    // 0x3f7f_c000 = 1 - 2^-10; exponent 15, unit 2^-9.
    assert_eq(f32_to_shared_exponent(u32[3]:[u32:0x3f7f_c000, 0, 0]), u5:16 ++ u18:0 ++ u9:256);
    assert_eq(f32_to_shared_exponent(u32[3]:[u32:0x3f7f_bfff, 0, 0]), u5:15 ++ u18:0 ++ u9:511);
    // Halves round up: 2.5 units of 2^-8 with a largest value of 1.
    // 2.5 / 256 = 0x3c20_0000.
    assert_eq(f32_to_shared_exponent(u32[3]:[ONE, u32:0x3c20_0000, 0]), u5:16 ++ u9:0 ++ u9:3 ++ u9:256);
    // The smallest step, 2^-24, half of it and just below the half.
    assert_eq(f32_to_shared_exponent(u32[3]:[u32:0x3380_0000, 0, 0]), u32:1);
    assert_eq(f32_to_shared_exponent(u32[3]:[u32:0x3300_0000, 0, 0]), u32:1);
    assert_eq(f32_to_shared_exponent(u32[3]:[u32:0x32ff_ffff, 0, 0]), u32:0);
}
