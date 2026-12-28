// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Conversion of one component of a format to a binary32 value.
//
// ghci-1.1.md section 8.5.1 gives the layouts of the formats; it leaves the
// arithmetic to the usual meaning of the names:
//   UNORM of N bits: c / (2^N - 1)
//   SNORM of N bits: max(c / (2^(N-1) - 1), -1)
//   16-bit SFLOAT:   IEEE binary16
//   11/10-bit UFLOAT: 5 exponent bits (bias 15), 6/5 fraction bits, no sign
// Every result is the exact value rounded to nearest, ties to even.  No result
// is a binary32 denormal, so no flush rule applies to the output.  Denormal
// inputs keep their value.  A NaN gives 0x7fc00000 (section 12.7).

pub const F32_ONE = u32:0x3f80_0000;
pub const F32_QNAN = u32:0x7fc0_0000;
const F32_INF = u32:0x7f80_0000;

// c / (2^N - 1).
//
// The quotient is the repeating binary fraction 0.cccc...  For c other than 0
// and 2^N - 1 it never ends, so a tie cannot happen, and the bit after the
// 24-bit significand alone decides the rounding.
pub fn unorm_to_f32<N: u32, REPEAT: u32 = {(u32:63 + N) / N}, W: u32 = {N * REPEAT}>
    (c: uN[N]) -> u32 {
    let repeated = for (_, acc) in u32:0..REPEAT {
        (acc << N) | (c as uN[W])
    }(uN[W]:0);
    let fraction = (repeated >> (W - u32:64)) as u64;
    let lz = clz(fraction);
    let normal = fraction << lz;
    // normal[63] is 1; the value is 1.xxx * 2^(-1 - lz).
    let significand = (normal[40:64] as u32) + (normal[39:40] as u32);
    let exponent = u32:126 - (lz as u32);
    // The addition carries into the exponent when rounding reaches 2.0.
    let rounded = (exponent << u32:23) + significand - (u32:1 << u32:23);
    if c == uN[N]:0 {
        u32:0
    } else if c == !uN[N]:0 {
        F32_ONE
    } else {
        rounded
    }
}

// max(c / (2^(N-1) - 1), -1), with c in two's complement.
pub fn snorm_to_f32<N: u32, M: u32 = {N - u32:1}>(c: uN[N]) -> u32 {
    let negative = c[M as s32:];
    let magnitude = if negative == u1:1 { -c } else { c };
    // Only the most negative code has magnitude 2^(N-1); it clamps to -1.
    let clamped = if magnitude[M as s32:] == u1:1 { !uN[M]:0 } else { magnitude as uN[M] };
    (negative as u32 << u32:31) | unorm_to_f32(clamped)
}

// A float with 5 exponent bits (bias 15) and M fraction bits.
fn small_float_to_f32<M: u32>(sign: u1, exponent: u5, fraction: uN[M]) -> u32 {
    let s = (sign as u32) << u32:31;
    let align = u32:23 - M;
    let normal = (((exponent as u32) + u32:112) << u32:23) | ((fraction as u32) << align);
    // A denormal is fraction * 2^(-14 - M); its leading 1 becomes the hidden bit.
    let lz = clz(fraction) as u32;
    let shifted = (fraction << (lz + u32:1)) as u32;
    let denormal = ((u32:112 - lz) << u32:23) | (shifted << align);
    match (exponent, fraction == uN[M]:0) {
        (u5:0, true) => s,
        (u5:0, false) => s | denormal,
        (u5:31, true) => s | F32_INF,
        (u5:31, false) => F32_QNAN,
        _ => s | normal,
    }
}

pub fn half_to_f32(h: u16) -> u32 { small_float_to_f32(h[15:16], h[10:15], h[0:10]) }

pub fn ufloat11_to_f32(f: u11) -> u32 { small_float_to_f32(u1:0, f[6:11], f[0:6]) }

pub fn ufloat10_to_f32(f: u10) -> u32 { small_float_to_f32(u1:0, f[5:10], f[0:5]) }

#[test]
fn unorm_test() {
    assert_eq(unorm_to_f32(u8:0), u32:0);
    assert_eq(unorm_to_f32(u8:255), F32_ONE);
    // 1/255 = 0.00392156862...
    assert_eq(unorm_to_f32(u8:1), u32:0x3b80_8081);
    // 128/255 = 0.50196078...
    assert_eq(unorm_to_f32(u8:128), u32:0x3f00_8081);
    // 254/255 = 0.99607843...
    assert_eq(unorm_to_f32(u8:254), u32:0x3f7e_feff);
    // 1/65535 = 2^-16 * 1.0000152590...
    assert_eq(unorm_to_f32(u16:1), u32:0x3780_0080);
    assert_eq(unorm_to_f32(u16:0xffff), F32_ONE);
    // 1/3 and 2/3.
    assert_eq(unorm_to_f32(u2:1), u32:0x3eaa_aaab);
    assert_eq(unorm_to_f32(u2:2), u32:0x3f2a_aaab);
    assert_eq(unorm_to_f32(u2:3), F32_ONE);
    // 341/1023 = 1/3.
    assert_eq(unorm_to_f32(u10:341), u32:0x3eaa_aaab);
    // One bit: 0 and 1.
    assert_eq(unorm_to_f32(u1:0), u32:0);
    assert_eq(unorm_to_f32(u1:1), F32_ONE);
}

#[test]
fn snorm_test() {
    assert_eq(snorm_to_f32(u8:0), u32:0);
    assert_eq(snorm_to_f32(u8:127), F32_ONE);
    assert_eq(snorm_to_f32(u8:0x81), u32:0xbf80_0000);
    // The most negative code gives -1.0 too.
    assert_eq(snorm_to_f32(u8:0x80), u32:0xbf80_0000);
    // -1/127 = -0.00787401574...
    assert_eq(snorm_to_f32(u8:0xff), u32:0xbc01_0204);
    assert_eq(snorm_to_f32(u16:0x7fff), F32_ONE);
    assert_eq(snorm_to_f32(u16:0x8000), u32:0xbf80_0000);
    assert_eq(snorm_to_f32(u16:0x8001), u32:0xbf80_0000);
}

#[test]
fn half_test() {
    assert_eq(half_to_f32(u16:0x0000), u32:0x0000_0000);
    assert_eq(half_to_f32(u16:0x8000), u32:0x8000_0000);
    assert_eq(half_to_f32(u16:0x3c00), F32_ONE);
    assert_eq(half_to_f32(u16:0xc000), u32:0xc000_0000);
    // Largest finite value, 65504.
    assert_eq(half_to_f32(u16:0x7bff), u32:0x477f_e000);
    // Smallest normal, 2^-14.
    assert_eq(half_to_f32(u16:0x0400), u32:0x3880_0000);
    // Smallest denormal, 2^-24, and largest, 1023 * 2^-24.
    assert_eq(half_to_f32(u16:0x0001), u32:0x3380_0000);
    assert_eq(half_to_f32(u16:0x83ff), u32:0xb87f_c000);
    assert_eq(half_to_f32(u16:0x7c00), u32:0x7f80_0000);
    assert_eq(half_to_f32(u16:0xfc00), u32:0xff80_0000);
    assert_eq(half_to_f32(u16:0x7e00), F32_QNAN);
    assert_eq(half_to_f32(u16:0xfc01), F32_QNAN);
}

#[test]
fn ufloat_test() {
    assert_eq(ufloat11_to_f32(u11:0), u32:0);
    // Exponent 15, fraction 0: 1.0.
    assert_eq(ufloat11_to_f32(u11:0x3c0), F32_ONE);
    assert_eq(ufloat10_to_f32(u10:0x1e0), F32_ONE);
    // Largest finite values, 65024 and 64512.
    assert_eq(ufloat11_to_f32(u11:0x7bf), u32:0x477e_0000);
    assert_eq(ufloat10_to_f32(u10:0x3df), u32:0x477c_0000);
    // Smallest denormals, 2^-20 and 2^-19.
    assert_eq(ufloat11_to_f32(u11:1), u32:0x3580_0000);
    assert_eq(ufloat10_to_f32(u10:1), u32:0x3600_0000);
    assert_eq(ufloat11_to_f32(u11:0x7c0), F32_INF);
    assert_eq(ufloat10_to_f32(u10:0x3e1), F32_QNAN);
}
