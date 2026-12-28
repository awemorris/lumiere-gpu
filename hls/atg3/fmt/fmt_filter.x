// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// The weighted sum of texels of an 8-bit UNORM format, the one filter whose
// result ghci-1.1.md section 8.5.3 leaves open ("Reading", UNORM): the codes may
// be added exactly and rounded once, or each texel may be converted first.
//
// The weights are integers that add up to 4096: 4 bits for each of x, y and the
// mip level (section 8.6, "Subpixel / Subtexel / Mipmap precision bits").  Unused
// texels have the weight 0.

import common.fmt_num;

const TEXELS = u32:8;

// value * 2^-43, rounded to nearest, ties to even, for a value of up to 2^43.
fn units_to_f32(value: u44) -> u32 {
    let lz = clz(value);
    let normal = value << lz;
    let tail = normal[0:20];
    let half = u20:1 << u32:19;
    let up = tail > half || (tail == half && normal[20:21] == u1:1);
    // normal[43] is 1 and stands for 2^(0 - lz).
    let significand = (normal[20:44] as u32) + (up as u32);
    if value == u44:0 {
        u32:0
    } else {
        ((u32:127 - (lz as u32)) << u32:23) + significand - (u32:1 << u32:23)
    }
}

// The filtered value of this device (atg3.md section 5.7, "Precision"): the
// integer codes are added with their weights and the sum is rounded once.
pub fn filter_unorm8(codes: u8[TEXELS], weights: u13[TEXELS]) -> u32 {
    let sum = for (i, acc) in u32:0..TEXELS {
        acc + (codes[i] as u20) * (weights[i] as u20)
    }(u20:0);
    // The value is sum / 255 / 4096.  sum / 255 = q + r / 255, and r / 255 is the
    // fraction made of the bits of r repeated.
    let q = (sum / u20:255) as u13;
    let r = (sum % u20:255) as u8;
    let digits = q ++ r ++ r ++ r ++ r ++ r ++ r;
    let lz = clz(digits);
    let normal = digits << lz;
    // The expansion of r / 255 does not end, so the bit after the significand
    // decides; with r = 0 the value has at most 13 bits and that bit is 0.
    let significand = (normal[37:61] as u32) + (normal[36:37] as u32);
    // digits[60] stands for 2^12 / 4096 = 1.
    if sum == u20:0 {
        u32:0
    } else {
        ((u32:127 - (lz as u32)) << u32:23) + significand - (u32:1 << u32:23)
    }
}

// The other way: each texel is converted to the nearest binary32 value first.
// The products and the sum are exact here and rounded once.
pub fn filter_unorm8_converted(codes: u8[TEXELS], weights: u13[TEXELS]) -> u32 {
    let sum = for (i, acc) in u32:0..TEXELS {
        let value = fmt_num::unorm_to_f32(codes[i]);
        // In units of 2^-31: 1 / 255 is above 2^-8, so no bit is below that.
        let significand = (u1:1 ++ value[0:23]) as u32;
        let units = if codes[i] == u8:0 {
            u32:0
        } else {
            (significand << u32:8) >> (u32:127 - (value[23:31] as u32))
        };
        acc + (units as u44) * (weights[i] as u44)
    }(u44:0);
    units_to_f32(sum)
}

// Whether a device may return `value`.
pub fn filter_unorm8_allowed(codes: u8[TEXELS], weights: u13[TEXELS], value: u32) -> bool {
    value == filter_unorm8(codes, weights) || value == filter_unorm8_converted(codes, weights)
}

const W_ONE = u13[8]:[4096, 0, ...];

// One texel alone is the value of the texel, both ways.
#[test]
fn one_texel_test() {
    for (c, ()) in u32:0..u32:256 {
        let codes = u8[8]:[c as u8, 255, ...];
        let expected = fmt_num::unorm_to_f32(c as u8);
        assert_eq(filter_unorm8(codes, W_ONE), expected);
        assert_eq(filter_unorm8_converted(codes, W_ONE), expected);
        // The same texel eight times.
        let same = u8[8]:[c as u8, ...];
        let weights = u13[8]:[1, 2, 3, 90, 1000, 1000, 1000, 1000];
        assert_eq(filter_unorm8(same, weights), expected);
        assert_eq(filter_unorm8_converted(same, weights), expected);
    }(());
}

// The first 600 sums and a sample of 65536 over the range 1 to 255 * 4096 - 1,
// made of the codes 255 and a remainder.  The result r is nearest: r - half a unit < exact < r + half.
#[test]
fn nearest_test() {
    for (i, ()) in u32:0..u32:65536 {
        let sum = if i < u32:600 { i + u32:1 } else { (i * u32:15 + u32:7) % u32:1044480 };
        let sum = if sum == u32:0 { u32:1 } else { sum };
        let q = sum / u32:255;
        let r = sum % u32:255;
        // q texels of 255, one of r, and the rest 0.
        let codes = u8[8]:[u8:255, r as u8, u8:0, 0, 0, 0, 0, 0];
        let weights = u13[8]:[
            q as u13, u13:1, (u32:4095 - q) as u13, 0, 0, 0, 0, 0
        ];
        let value = filter_unorm8(codes, weights);
        let d = uN[128]:1044480;
        // value +- half a unit, as (2 m +- 1) / 2^(s + 1).
        let m = (u1:1 ++ value[0:23]) as uN[128];
        let s = u32:151 - (value[23:31] as u32);
        let exact = (sum as uN[128]) << s;
        assert_eq((uN[128]:2 * m - uN[128]:1) * d <= exact, true);
        assert_eq(exact <= (uN[128]:2 * m + uN[128]:1) * d, true);
        // The other way differs by one unit at most here.
        let other = filter_unorm8_converted(codes, weights);
        assert_eq(other + u32:1 >= value && other <= value + u32:1, true);
    }(());
}

#[test]
fn filter_values_test() {
    // The middle of 0 and 255 is 1/2 exactly.
    let weights = u13[8]:[2048, 2048, 0, ...];
    assert_eq(filter_unorm8(u8[8]:[0, 255, 0, ...], weights), u32:0x3f00_0000);
    assert_eq(filter_unorm8_converted(u8[8]:[0, 255, 0, ...], weights), u32:0x3f00_0000);
    assert_eq(filter_unorm8(u8[8]:[255, ...], u13[8]:[512, ...]), fmt_num::F32_ONE);
    assert_eq(filter_unorm8(u8[8]:[0, ...], u13[8]:[512, ...]), u32:0);
    // 1/255 and 2/255: 3/510 = 1/170 = 0.00588235294 = 1.50588235 * 2^-8.
    assert_eq(filter_unorm8(u8[8]:[1, 2, 0, ...], weights), u32:0x3bc0_c0c1);
    assert_eq(filter_unorm8_allowed(u8[8]:[1, 2, 0, ...], weights, u32:0x3bc0_c0c1), true);
    assert_eq(filter_unorm8_allowed(u8[8]:[1, 2, 0, ...], weights, u32:0x3bc0_c0c4), false);
}
