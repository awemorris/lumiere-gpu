// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Tests of the number conversions against exact arithmetic, over all codes of
// the types of up to 16 bits.  This file has no hardware.
//
// The expected values come from the definitions, computed with integer
// division, and not from the functions under test:
//   decode: the binary32 value nearest to c / (2^N - 1);
//   encode: the code changes from c to c + 1 at (c + 1/2) / (2^N - 1).

import common.fmt_num;
import common.ghci_format;
import fmt.fmt_encode;
import fmt.fmt_unpack;

// The largest binary32 value that is not above n / d, for 2^-25 <= n / d < 1.
fn ratio_below(n: u32, d: u32) -> u32 {
    let quotient = (((n as uN[80]) << u32:48) / (d as uN[80])) as u48;
    let lz = clz(quotient) as u32;
    let normal = quotient << lz;
    ((u32:126 - lz) << u32:23) | (normal[24:47] as u32)
}

// The binary32 value nearest to n / d.  The callers give quotients that are not
// halfway between two values.
fn ratio_nearest(n: u32, d: u32) -> u32 {
    let below = ratio_below(n, d);
    // The middle between `below` and the next value is (2 m + 1) * 2^(e - 151).
    let m = (u1:1 ++ below[0:23] ++ u1:1) as uN[128];
    let shift = u32:151 - (below[23:31] as u32);
    let below_middle = (n as uN[128]) << shift < m * (d as uN[128]);
    if below_middle { below } else { below + u32:1 }
}

fn full_code(width: u6) -> u32 { (u32:1 << width) - u32:1 }

fn check_unorm_decode(width: u6, c: u32) {
    let full = full_code(width);
    let expected = if c == u32:0 {
        u32:0
    } else if c == full {
        fmt_num::F32_ONE
    } else {
        ratio_nearest(c, full)
    };
    assert_eq(fmt_num::unorm_width_to_f32(c as u24, width), expected);
}

// The step from code c to c + 1, at (2 c + 1) / (2 (2^N - 1)).
fn check_unorm_encode(width: u6, c: u32) {
    let full = full_code(width);
    let below = ratio_below(u32:2 * c + u32:1, u32:2 * full);
    // 1/2 is the only bound that is a binary32 value; a tie goes to even.
    if u32:2 * c + u32:1 == full {
        assert_eq(below, u32:0x3f00_0000);
        assert_eq(fmt_encode::f32_to_unorm(below - u32:1, width) as u32, c);
        assert_eq(fmt_encode::f32_to_unorm(below, width) as u32, (c + u32:1) & !u32:1);
    } else {
        assert_eq(fmt_encode::f32_to_unorm(below, width) as u32, c);
    };
    assert_eq(fmt_encode::f32_to_unorm(below + u32:1, width) as u32, c + u32:1);
}

fn check_unorm_width(width: u6) {
    for (i, ()) in u32:0..u32:65536 {
        if i <= full_code(width) { check_unorm_decode(width, i); } else {};
        if i < full_code(width) { check_unorm_encode(width, i); } else {};
    }(())
}

fn check_unorm_width_small<CODES: u32>(width: u6) {
    for (i, ()) in u32:0..CODES {
        check_unorm_decode(width, i);
        if i < CODES - u32:1 { check_unorm_encode(width, i); } else {};
    }(())
}

#[test]
fn unorm_small_exact_test() {
    check_unorm_width_small<u32:2>(u6:1);
    check_unorm_width_small<u32:4>(u6:2);
    check_unorm_width_small<u32:16>(u6:4);
    check_unorm_width_small<u32:32>(u6:5);
    check_unorm_width_small<u32:64>(u6:6);
    check_unorm_width_small<u32:128>(u6:7);
    check_unorm_width_small<u32:256>(u6:8);
    check_unorm_width_small<u32:1024>(u6:10);
}

#[test]
fn unorm16_exact_test() { check_unorm_width(u6:16); }

#[test]
fn unorm15_exact_test() { check_unorm_width(u6:15); }

// 24 bits: both ends, the middle, and steps of 255 over the range.
#[test]
fn unorm24_exact_test() {
    for (i, ()) in u32:0..u32:65536 {
        let c = i * u32:255 + (i & u32:0xff);
        check_unorm_decode(u6:24, c);
        check_unorm_encode(u6:24, c);
    }(());
    for (i, ()) in u32:0..u32:512 {
        check_unorm_decode(u6:24, i);
        check_unorm_encode(u6:24, i);
        check_unorm_decode(u6:24, u32:0xff_ffff - i);
        check_unorm_encode(u6:24, u32:0xff_fffe - i);
        check_unorm_encode(u6:24, u32:0x80_0100 - i);
    }(());
}

// SNORM is the UNORM of one bit less with a sign, on both sides.
#[test]
fn snorm_exact_test() {
    let sign = u32:0x8000_0000;
    for (c, ()) in u32:1..u32:128 {
        let v = fmt_num::unorm_width_to_f32(c as u24, u6:7);
        assert_eq(fmt_num::snorm_width_to_f32(c as u16, u6:8), v);
        assert_eq(fmt_num::snorm_width_to_f32((u32:256 - c) as u16, u6:8), v | sign);
        // The step below c: (2 c - 1) / 254.
        let step = ratio_below(u32:2 * c - u32:1, u32:254);
        assert_eq(fmt_encode::f32_to_snorm(step + u32:1, u6:8), c as u16);
        assert_eq(fmt_encode::f32_to_snorm((step + u32:1) | sign, u6:8), (u32:256 - c) as u16);
    }(());
    for (c, ()) in u32:1..u32:32768 {
        let v = fmt_num::unorm_width_to_f32(c as u24, u6:15);
        assert_eq(fmt_num::snorm_width_to_f32(c as u16, u6:16), v);
        assert_eq(fmt_num::snorm_width_to_f32((u32:65536 - c) as u16, u6:16), v | sign);
        let step = ratio_below(u32:2 * c - u32:1, u32:65534);
        assert_eq(fmt_encode::f32_to_snorm(step + u32:1, u6:16), c as u16);
        assert_eq(fmt_encode::f32_to_snorm((step + u32:1) | sign, u6:16), (u32:65536 - c) as u16);
    }(());
    assert_eq(fmt_num::snorm_width_to_f32(u16:0x80, u6:8), u32:0xbf80_0000);
    assert_eq(fmt_num::snorm_width_to_f32(u16:0x8000, u6:16), u32:0xbf80_0000);
}

// The middle of two neighbouring small floats a < b.  It has one fraction bit
// more than they, so it is a binary32 value: the sum of the two halves, found
// here as the binary32 value whose distance to both is the same.  For
// neighbours with equal exponents this is the mean of the bit patterns.  At
// the top of a binade the mean is right too, since the next pattern after the
// last fraction is the next power of two.
fn middle(a: u32, b: u32) -> u32 { a + ((b - a) >> u32:1) }

// The value of a half, by its definition: sign, and an integer of up to 11 bits
// times a power of two.  Returned as (integer, exponent + 24).
fn half_parts(h: u16) -> (u32, u32) {
    let e = h[10:15] as u32;
    let f = h[0:10] as u32;
    if e == u32:0 { (f, u32:0) } else { (f + u32:1024, e - u32:1) }
}

// n * 2^k as binary32, for 0 < n < 2^24.
fn scaled_to_f32(n: u32, k: s32) -> u32 {
    let lz = clz(n) - u32:8;
    let significand = n << lz;
    (((k + s32:150) as u32 - lz) << u32:23) + significand - (u32:1 << u32:23)
}

#[test]
fn half_exact_test() {
    let sign = u32:0x8000_0000;
    for (i, ()) in u32:1..u32:0x7c00 {
        let h = i as u16;
        let (n, e) = half_parts(h);
        let v = scaled_to_f32(n, e as s32 - s32:24);
        assert_eq(fmt_num::half_to_f32(h), v);
        assert_eq(fmt_num::half_to_f32(h | u16:0x8000), v | sign);
        assert_eq(fmt_encode::f32_to_half(v), h);
        assert_eq(fmt_encode::f32_to_half(v | sign), h | u16:0x8000);
        // The middle to the next half (65536 after the largest finite one):
        // (2 n + 1) * 2^(e - 25).
        let mid = scaled_to_f32(u32:2 * n + u32:1, e as s32 - s32:25);
        let even = (h + u16:1) & !u16:1;
        assert_eq(fmt_encode::f32_to_half(mid - u32:1), h);
        assert_eq(fmt_encode::f32_to_half(mid), even);
        assert_eq(fmt_encode::f32_to_half(mid + u32:1), h + u16:1);
    }(());
}

// The 11- and 10-bit floats have the exponent of a half and its top 6 or 5
// fraction bits, so a code shifted left is the half of the same value.
#[test]
fn ufloat_exact_test() {
    for (i, ()) in u32:0..u32:0x7c0 {
        let v = fmt_num::half_to_f32((i << u32:4) as u16);
        assert_eq(fmt_num::ufloat11_to_f32(i as u11), v);
        assert_eq(fmt_encode::f32_to_ufloat11(v), i as u11);
        if i < u32:0x7bf {
            // The middle is the half with one more fraction bit.
            let mid = fmt_num::half_to_f32((i << u32:4) as u16 + u16:8);
            assert_eq(fmt_encode::f32_to_ufloat11(mid - u32:1), i as u11);
            assert_eq(fmt_encode::f32_to_ufloat11(mid), (i as u11 + u11:1) & !u11:1);
            assert_eq(fmt_encode::f32_to_ufloat11(mid + u32:1), i as u11 + u11:1);
        } else {
        };
    }(());
    for (i, ()) in u32:0..u32:0x3e0 {
        let v = fmt_num::half_to_f32((i << u32:5) as u16);
        assert_eq(fmt_num::ufloat10_to_f32(i as u10), v);
        assert_eq(fmt_encode::f32_to_ufloat10(v), i as u10);
        if i < u32:0x3df {
            let mid = fmt_num::half_to_f32((i << u32:5) as u16 + u16:16);
            assert_eq(fmt_encode::f32_to_ufloat10(mid - u32:1), i as u10);
            assert_eq(fmt_encode::f32_to_ufloat10(mid), (i as u10 + u10:1) & !u10:1);
            assert_eq(fmt_encode::f32_to_ufloat10(mid + u32:1), i as u10 + u10:1);
        } else {
        };
    }(());
}

// Every mantissa with every exponent.
#[test]
fn shared_exponent_exact_test() {
    for (i, ()) in u32:0..u32:16384 {
        let c = i as u9;
        let e = (i >> u32:9) as u5;
        let v = if c == u9:0 { u32:0 } else { scaled_to_f32(c as u32, e as s32 - s32:24) };
        assert_eq(fmt_num::shared_exponent_to_f32(c, e), v);
        // A pixel with a mantissa of 256 or more, or with exponent 0, is the
        // one that the encoder makes.
        let g = u9:511 - c;
        let raw = e ++ u9:256 ++ g ++ c;
        let rgba = fmt_unpack::unpack_texel(ghci_format::E5B9G9R9_UFLOAT_P32, u1:0, raw as uN[128]);
        assert_eq(fmt_encode::f32_to_shared_exponent(u32[3]:[rgba[0], rgba[1], rgba[2]]), raw);
        // Other pixels keep their value.
        let raw = e ++ u9:0 ++ u9:0 ++ c;
        let code = fmt_encode::f32_to_shared_exponent(u32[3]:[v, 0, 0]);
        assert_eq(fmt_num::shared_exponent_to_f32(code as u9, code[27:32]), v);
        assert_eq(code == raw || (c < u9:256 && e != u5:0), true);
    }(());
}
