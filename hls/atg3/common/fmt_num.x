// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Conversion of one component of a format to a binary32 value.
//
// The "Reading" rules of ghci-1.1.md section 8.5.3:
//   UNORM of N bits: c / (2^N - 1)
//   SNORM of N bits: max(c / (2^(N-1) - 1), -1)
//   16-bit SFLOAT:   IEEE binary16
//   11/10-bit UFLOAT: 5 exponent bits (bias 15), 6/5 fraction bits, no sign
//   E5B9G9R9:        mantissa * 2^(exponent - 15 - 9)
// Every result is the exact value rounded to nearest, ties to even.  No result
// is a binary32 denormal, so no flush rule applies to the output.  Denormal
// inputs keep their value.  A NaN of 16, 11 or 10 bits gives 0x7fc00000.  Section
// 12.10.3 ("Conversion") states the same rules for vertex attributes.
//
// The exact checks against the quotient are in fmt/fmt_num_check.x.

pub const F32_ONE = u32:0x3f80_0000;
pub const F32_QNAN = u32:0x7fc0_0000;
const F32_INF = u32:0x7f80_0000;

// The 0.64 fraction made of the N bits of c, repeated.
fn repeat_to_64<N: u32, REPEAT: u32 = {(u32:63 + N) / N}, W: u32 = {N * REPEAT}>(c: uN[N]) -> u64 {
    let repeated = for (_, acc) in u32:0..REPEAT {
        (acc << N) | (c as uN[W])
    }(uN[W]:0);
    (repeated >> (W - u32:64)) as u64
}

// Nearest binary32 of a value whose first 64 fraction bits are `fraction` and
// whose binary expansion does not end; so a tie cannot happen, and the bit
// after the 24-bit significand alone decides the rounding.  At least 25 bits
// must follow the leading 1, which holds for a repeated code of up to 24 bits.
fn endless_fraction_to_f32(fraction: u64) -> u32 {
    let lz = clz(fraction);
    let normal = fraction << lz;
    // normal[63] is 1; the value is 1.xxx * 2^(-1 - lz).
    let significand = (normal[40:64] as u32) + (normal[39:40] as u32);
    let exponent = u32:126 - (lz as u32);
    // The addition carries into the exponent when rounding reaches 2.0.
    (exponent << u32:23) + significand - (u32:1 << u32:23)
}

// c / (2^N - 1).
//
// The quotient is the repeating binary fraction 0.cccc..., which never ends
// for c other than 0 and 2^N - 1.
pub fn unorm_to_f32<N: u32>(c: uN[N]) -> u32 {
    if c == uN[N]:0 {
        u32:0
    } else if c == !uN[N]:0 {
        F32_ONE
    } else {
        endless_fraction_to_f32(repeat_to_64(c))
    }
}

// unorm_to_f32 for a width known at run time: one of the widths of a UNORM
// component in the format table, 1, 2, 4, 5, 6, 8, 10, 16 and 24, or one of the
// magnitude widths of an SNORM component, 7 and 15.  `c` has no bits above
// `width`.
pub fn unorm_width_to_f32(c: u24, width: u6) -> u32 {
    let (fraction, full) = match width {
        u6:1 => (repeat_to_64(c as u1), c as u1 == !u1:0),
        u6:2 => (repeat_to_64(c as u2), c as u2 == !u2:0),
        u6:4 => (repeat_to_64(c as u4), c as u4 == !u4:0),
        u6:5 => (repeat_to_64(c as u5), c as u5 == !u5:0),
        u6:6 => (repeat_to_64(c as u6), c as u6 == !u6:0),
        u6:7 => (repeat_to_64(c as u7), c as u7 == !u7:0),
        u6:8 => (repeat_to_64(c as u8), c as u8 == !u8:0),
        u6:10 => (repeat_to_64(c as u10), c as u10 == !u10:0),
        u6:15 => (repeat_to_64(c as u15), c as u15 == !u15:0),
        u6:16 => (repeat_to_64(c as u16), c as u16 == !u16:0),
        _ => (repeat_to_64(c), c == !u24:0),
    };
    if c == u24:0 {
        u32:0
    } else if full {
        F32_ONE
    } else {
        endless_fraction_to_f32(fraction)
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

// snorm_to_f32 for a width known at run time, 8 or 16.  `c` has no bits above
// `width`.
pub fn snorm_width_to_f32(c: u16, width: u6) -> u32 {
    let wide = if width == u6:8 { c as s8 as s16 as u16 } else { c };
    let negative = wide[15:16];
    let magnitude = if negative == u1:1 { -wide } else { wide };
    let limit = if width == u6:8 { u16:0x7f } else { u16:0x7fff };
    let clamped = if magnitude > limit { limit } else { magnitude };
    ((negative as u32) << u32:31) | unorm_width_to_f32(clamped as u24, width - u6:1)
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

// c * 2^(e - 24), the value of a component of E5B9G9R9: 9 mantissa bits, none
// of them hidden, and an exponent with bias 15.  Exact, and never a denormal.
pub fn shared_exponent_to_f32(c: u9, e: u5) -> u32 {
    let lz = clz(c) as u32;
    let normal = c << lz;
    // The value is 1.xxx * 2^(8 - lz + e - 24).
    let exponent = u32:127 + u32:8 + (e as u32) - u32:24 - lz;
    if c == u9:0 { u32:0 } else { (exponent << u32:23) | ((normal[0:8] as u32) << u32:15) }
}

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

#[test]
fn shared_exponent_test() {
    assert_eq(shared_exponent_to_f32(u9:0, u5:31), u32:0);
    // 1 * 2^-24, 256 * 2^(16 - 24) = 1, and 511 * 2^7 = 65408.
    assert_eq(shared_exponent_to_f32(u9:1, u5:0), u32:0x3380_0000);
    assert_eq(shared_exponent_to_f32(u9:256, u5:16), F32_ONE);
    assert_eq(shared_exponent_to_f32(u9:511, u5:31), u32:0x477f_8000);
}

// The versions with a width at run time agree with the others.
#[test]
fn run_time_width_test() {
    for (i, ()) in u32:0..u32:256 {
        let c = i as u24;
        assert_eq(unorm_width_to_f32(c, u6:8), unorm_to_f32(c as u8));
        assert_eq(unorm_width_to_f32(c & u24:0x7f, u6:7), unorm_to_f32(c as u7));
        assert_eq(unorm_width_to_f32(c & u24:0x3f, u6:6), unorm_to_f32(c as u6));
        assert_eq(unorm_width_to_f32(c & u24:0x1f, u6:5), unorm_to_f32(c as u5));
        assert_eq(unorm_width_to_f32(c & u24:0xf, u6:4), unorm_to_f32(c as u4));
        assert_eq(unorm_width_to_f32(c & u24:0x3, u6:2), unorm_to_f32(c as u2));
        assert_eq(unorm_width_to_f32(c & u24:0x1, u6:1), unorm_to_f32(c as u1));
        assert_eq(snorm_width_to_f32(c as u16, u6:8), snorm_to_f32(c as u8));
        // Samples over the whole range of the wide types.
        let k = (i * u32:257) as u16;
        assert_eq(unorm_width_to_f32(k as u24, u6:16), unorm_to_f32(k));
        assert_eq(unorm_width_to_f32((k as u15) as u24, u6:15), unorm_to_f32(k as u15));
        assert_eq(snorm_width_to_f32(k, u6:16), snorm_to_f32(k));
        assert_eq(unorm_width_to_f32((k as u10) as u24, u6:10), unorm_to_f32(k as u10));
        let m = (i * u32:65793) as u24;
        assert_eq(unorm_width_to_f32(m, u6:24), unorm_to_f32(m));
    }(());
}
