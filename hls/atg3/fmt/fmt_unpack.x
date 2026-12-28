// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Reading a pixel: the bytes of a texel, of a vertex element or of an
// attachment pixel become four 32-bit values.
//
// Values are binary32 for UNORM, SNORM, SRGB and floating-point components and
// integers (zero- or sign-extended) for UINT and SINT (ghci-1.1.md section
// 8.5.3, "Reading").
// 32-bit components keep their bits, NaNs and denormals included.
//
// `raw` holds the element with the byte at the lowest address in raw[7:0].
// Bits past the element are ignored.  The order of the result is R, G, B, A
// whatever the order in memory.
//
// Block-compressed and Y'CbCr formats have no texel of their own bits; for them
// and for undefined codes the functions return the values of a texel without
// components.

import common.fmt_num;
import common.ghci_format;
import fmt.fmt_srgb;
import fmt.fmt_table;

type Component = fmt_table::Component;
type FormatInfo = fmt_table::FormatInfo;
type Kind = fmt_table::Kind;
type Class = fmt_table::Class;

// The bits of a component, zero-extended.
pub fn component_bits(raw: uN[128], c: Component) -> u32 {
    let mask = ((u33:1 << c.width) - u33:1) as u32;
    ((raw >> c.pos) as u32) & mask
}

fn sign_extend(code: u32, width: u6) -> u32 {
    let shift = u6:32 - width;
    (((code << shift) as s32) >> shift) as u32
}

// All types but SRGB and SHARED, whose codes are returned unchanged.
fn component_value(c: Component, code: u32) -> u32 {
    match c.kind {
        Kind::UNORM => fmt_num::unorm_width_to_f32(code as u24, c.width),
        Kind::SNORM => fmt_num::snorm_width_to_f32(code as u16, c.width),
        Kind::SINT => sign_extend(code, c.width),
        Kind::SFLOAT => if c.width == u6:16 { fmt_num::half_to_f32(code as u16) } else { code },
        Kind::UFLOAT => if c.width == u6:11 {
            fmt_num::ufloat11_to_f32(code as u11)
        } else {
            fmt_num::ufloat10_to_f32(code as u10)
        },
        _ => code,
    }
}

// The components of a colour format whose types are neither SRGB nor SHARED.
// These are all the vertex formats, so the vertex fetcher needs nothing more.
// Components that the format does not have are 0.
pub fn unpack_components(info: FormatInfo, raw: uN[128]) -> u32[4] {
    map(info.rgba, |c| component_value(c, component_bits(raw, c)))
}

// The components of any colour format.  Components that the format does not
// have are 0.
pub fn unpack_color(info: FormatInfo, raw: uN[128]) -> u32[4] {
    let plain = unpack_components(info, raw);
    let exponent = raw[27:32];
    for (i, acc) in u32:0..u32:4 {
        let value = match info.rgba[i].kind {
            Kind::SRGB => fmt_srgb::srgb_to_linear(plain[i] as u8),
            Kind::SHARED => fmt_num::shared_exponent_to_f32(plain[i] as u9, exponent),
            _ => plain[i],
        };
        update(acc, i, value)
    }(plain)
}

// Which aspect of a depth/stencil format a texture instruction reads.  The flag
// STENCIL_ASPECT chooses between the two of a combined format and is ignored for
// a format without stencil (section 8.3).  S8 always gives its only aspect.
fn reads_stencil(info: FormatInfo, stencil_aspect: u1) -> bool {
    info.stencil.kind != Kind::ABSENT &&
    (stencil_aspect == u1:1 || info.depth.kind == Kind::ABSENT)
}

// True when the values of a texel are integers.
pub fn texel_is_integer(format: u8, stencil_aspect: u1) -> bool {
    let info = fmt_table::format_info(format);
    fmt_table::is_integer(info) || reads_stencil(info, stencil_aspect)
}

// 1 in the numeric type of a texel (section 8.5.3, "Type of 1").
pub fn typed_one(integer: bool) -> u32 { if integer { u32:1 } else { fmt_num::F32_ONE } }

// (0, 0, 0, 1) in the type of the format: the value of `texf` out of range and
// of a texel buffer past its end (section 12.9), before the swizzle.
pub fn out_of_range_texel(format: u8, stencil_aspect: u1) -> u32[4] {
    u32[4]:[0, 0, 0, typed_one(texel_is_integer(format, stencil_aspect))]
}

// A null descriptor: the 1 is a float whatever the shader expects, and no
// swizzle applies (sections 8.3 and 12.9).
pub const NULL_TEXEL = u32[4]:[u32:0, u32:0, u32:0, fmt_num::F32_ONE];

// Components that the format does not have: 0 for G and B, 1 for A (section
// 8.5.3, "Missing components").
pub fn expand_missing(info: FormatInfo, rgba: u32[4]) -> u32[4] {
    let one = typed_one(fmt_table::is_integer(info));
    for (i, acc) in u32:0..u32:4 {
        if info.rgba[i].kind != Kind::ABSENT {
            acc
        } else {
            update(acc, i, if i == u32:3 { one } else { u32:0 })
        }
    }(rgba)
}

// One texel as a texture instruction returns it, before the swizzle.  Depth
// gives (D, 0, 0, 1.0); stencil gives (S, 0, 0, 1) with integers.
pub fn unpack_texel(format: u8, stencil_aspect: u1, raw: uN[128]) -> u32[4] {
    let info = fmt_table::format_info(format);
    let depth = component_value(info.depth, component_bits(raw, info.depth));
    let stencil = component_bits(raw, info.stencil);
    match info.class {
        Class::COLOR => expand_missing(info, unpack_color(info, raw)),
        Class::DEPTH_STENCIL => if reads_stencil(info, stencil_aspect) {
            u32[4]:[stencil, u32:0, u32:0, u32:1]
        } else {
            u32[4]:[depth, u32:0, u32:0, fmt_num::F32_ONE]
        },
        _ => out_of_range_texel(format, stencil_aspect),
    }
}

// GhciTextureDescriptor.component_swizzle (section 8.3): four 3-bit selectors,
// R in [2:0], with 0 ZERO, 1 ONE, 2 R, 3 G, 4 B, 5 A.  `one` is the 1 of the
// type of the format.  The codes 6 and 7, and bits above the selectors, raise
// INVALID_OP: see swizzle_valid.
pub fn swizzle(rgba: u32[4], selectors: u12, one: u32) -> u32[4] {
    let choices = u32[8]:[u32:0, one, rgba[0], rgba[1], rgba[2], rgba[3], u32:0, u32:0];
    u32[4]:[
        choices[selectors[0:3]], choices[selectors[3:6]], choices[selectors[6:9]],
        choices[selectors[9:12]],
    ]
}

pub fn swizzle_valid(component_swizzle: u32) -> bool {
    let codes = for (i, ok) in u32:0..u32:4 {
        ok && ((component_swizzle >> (u32:3 * i)) as u3) < u3:6
    }(true);
    codes && component_swizzle[12:32] == u20:0
}

const ONE = fmt_num::F32_ONE;
const M_ONE = u32:0xbf80_0000;

fn read(format: u8, raw: uN[128]) -> u32[4] { unpack_texel(format, u1:0, raw) }

#[test]
fn packed16_test() {
    // A = 15, R = 0, G = 5 (5/15 = 1/3), B = 10 (2/3).
    assert_eq(read(u8:0x01, uN[128]:0xa50f), u32[4]:[0, u32:0x3eaa_aaab, u32:0x3f2a_aaab, ONE]);
    // R = 31, G = 21 (21/63 = 1/3), B = 0; no alpha.
    assert_eq(
        read(u8:0x02, (u5:31 ++ u6:21 ++ u5:0) as uN[128]), u32[4]:[ONE, u32:0x3eaa_aaab, 0, ONE]);
    // 1/31 = 0.0322580645 = 0x3d04_2108.
    assert_eq(read(u8:0x02, uN[128]:1), u32[4]:[0, 0, u32:0x3d04_2108, ONE]);
    // A = 1, R = 0, G = 31, B = 1; then A = 0.
    assert_eq(
        read(u8:0x03, (u1:1 ++ u5:0 ++ u5:31 ++ u5:1) as uN[128]),
        u32[4]:[0, ONE, u32:0x3d04_2108, ONE]);
    assert_eq(read(u8:0x03, uN[128]:0x7c00), u32[4]:[ONE, 0, 0, 0]);
}

#[test]
fn packed32_test() {
    let word = u2:2 ++ u10:341 ++ u10:0 ++ u10:1023;
    assert_eq(read(u8:0x04, word as uN[128]), u32[4]:[ONE, 0, u32:0x3eaa_aaab, u32:0x3f2a_aaab]);
    assert_eq(read(u8:0x05, word as uN[128]), u32[4]:[1023, 0, 341, 2]);
    let word = u10:0x3e1 ++ u11:0x7c0 ++ u11:0x3c0;
    assert_eq(read(u8:0x06, word as uN[128]), u32[4]:[ONE, u32:0x7f80_0000, u32:0x7fc0_0000, ONE]);
    // Exponent 16: unit 2^-8.
    let word = u5:16 ++ u9:0 ++ u9:128 ++ u9:256;
    assert_eq(read(u8:0x07, word as uN[128]), u32[4]:[ONE, u32:0x3f00_0000, 0, ONE]);
}

#[test]
fn array_test() {
    let raw = !uN[128]:0 << u32:32 | uN[128]:0x80_7f_ff_00;
    assert_eq(read(u8:0x10, raw), u32[4]:[0, 0, 0, ONE]);
    assert_eq(read(u8:0x18, raw), u32[4]:[0, ONE, 0, ONE]);
    assert_eq(read(u8:0x20, raw), u32[4]:[0, ONE, u32:0x3efe_feff, u32:0x3f00_8081]);
    assert_eq(read(u8:0x28, raw), u32[4]:[u32:0x3efe_feff, ONE, 0, u32:0x3f00_8081]);
    assert_eq(read(u8:0x21, raw), u32[4]:[0, u32:0xbc01_0204, ONE, M_ONE]);
    // Missing components of integer formats: integer 0 and 1.
    assert_eq(read(u8:0x12, raw >> u32:24), u32[4]:[0x80, 0, 0, 1]);
    assert_eq(read(u8:0x13, raw >> u32:24), u32[4]:[u32:0xffff_ff80, 0, 0, 1]);
    assert_eq(read(u8:0x1b, raw >> u32:8), u32[4]:[u32:0xffff_ffff, 0x7f, 0, 1]);
    assert_eq(read(u8:0x23, raw), u32[4]:[0, u32:0xffff_ffff, 0x7f, u32:0xffff_ff80]);
    // sRGB: 0x7f = 0.21223...; alpha is linear.
    let srgb = fmt_srgb::srgb_to_linear(u8:0x7f);
    assert_eq(srgb > u32:0x3e59_0000 && srgb < u32:0x3e5a_0000, true);
    assert_eq(read(u8:0x24, raw), u32[4]:[0, ONE, srgb, u32:0x3f00_8081]);
    assert_eq(read(u8:0x2c, raw), u32[4]:[srgb, ONE, 0, u32:0x3f00_8081]);
    // Halves: NaN, -0, -2, 65504.
    assert_eq(
        read(u8:0x44, uN[128]:0x7bff_c000_8000_7e01),
        u32[4]:[u32:0x7fc0_0000, u32:0x8000_0000, u32:0xc000_0000, u32:0x477f_e000]);
    // 32 bits: unchanged, a signalling NaN and a denormal included.
    let raw = uN[128]:0xffff_ffff_8000_0000_0000_0001_7f80_0001;
    assert_eq(read(u8:0x54, raw), u32[4]:[u32:0x7f80_0001, 0, 0, ONE]);
    assert_eq(read(u8:0x5a, raw), u32[4]:[u32:0x7f80_0001, 1, 0, 1]);
    assert_eq(read(u8:0x64, raw), u32[4]:[u32:0x7f80_0001, 1, u32:0x8000_0000, ONE]);
    assert_eq(
        read(u8:0x6c, raw), u32[4]:[u32:0x7f80_0001, 1, u32:0x8000_0000, u32:0xffff_ffff]);
}

#[test]
fn depth_stencil_test() {
    assert_eq(read(u8:0x70, uN[128]:0xffff_ffff), u32[4]:[ONE, 0, 0, ONE]);
    // The byte above 24-bit depth is not part of it.
    assert_eq(read(u8:0x71, uN[128]:0xa5ff_ffff), u32[4]:[ONE, 0, 0, ONE]);
    // 1 / (2^24 - 1) = 2^-24 * (1 + 2^-24 + 2^-48 + ...): just above the middle
    // of 1 and the next binary32 value.
    assert_eq(read(u8:0x74, uN[128]:0xa500_0001), u32[4]:[u32:0x3380_0001, 0, 0, ONE]);
    assert_eq(unpack_texel(u8:0x74, u1:1, uN[128]:0xa500_0001), u32[4]:[0xa5, 0, 0, 1]);
    // 32-bit depth is not clamped.
    assert_eq(read(u8:0x72, uN[128]:0x4000_0000), u32[4]:[u32:0x4000_0000, 0, 0, ONE]);
    let raw = uN[128]:0xffff_ff5a_3f00_0000;
    assert_eq(read(u8:0x75, raw), u32[4]:[u32:0x3f00_0000, 0, 0, ONE]);
    assert_eq(unpack_texel(u8:0x75, u1:1, raw), u32[4]:[0x5a, 0, 0, 1]);
    // S8 has the stencil aspect only; D16 the depth aspect only.
    assert_eq(read(u8:0x73, uN[128]:0xff07), u32[4]:[7, 0, 0, 1]);
    assert_eq(unpack_texel(u8:0x70, u1:1, uN[128]:0xffff), u32[4]:[ONE, 0, 0, ONE]);
}

#[test]
fn out_of_range_and_swizzle_test() {
    assert_eq(out_of_range_texel(u8:0x20, u1:0), u32[4]:[0, 0, 0, ONE]);
    assert_eq(out_of_range_texel(u8:0x24, u1:0), u32[4]:[0, 0, 0, ONE]);
    assert_eq(out_of_range_texel(u8:0x23, u1:0), u32[4]:[0, 0, 0, 1]);
    assert_eq(out_of_range_texel(u8:0x05, u1:0), u32[4]:[0, 0, 0, 1]);
    assert_eq(out_of_range_texel(u8:0x74, u1:0), u32[4]:[0, 0, 0, ONE]);
    assert_eq(out_of_range_texel(u8:0x74, u1:1), u32[4]:[0, 0, 0, 1]);
    let v = u32[4]:[10, 11, 12, 13];
    // Identity: R = 2, G = 3, B = 4, A = 5.
    let identity = u3:5 ++ u3:4 ++ u3:3 ++ u3:2;
    assert_eq(swizzle(v, identity, u32:1), v);
    assert_eq(swizzle(v, u3:2 ++ u3:1 ++ u3:0 ++ u3:5, u32:1), u32[4]:[13, 0, 1, 10]);
    assert_eq(swizzle(v, u12:0, u32:1), u32[4]:[0, ...]);
    assert_eq(swizzle_valid(identity as u32), true);
    assert_eq(swizzle_valid(identity as u32 | u32:0x1000), false);
    assert_eq(swizzle_valid(u32:6), false);
    assert_eq(swizzle_valid(u32:0xe00), false);
}
