// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Depth and stencil pixels: conversion of a depth value to the attachment's
// format, comparison, writes of one aspect, and the buffer side of the copies
// that name an aspect.
//
// A depth code is the depth field of a pixel, right-aligned in 32 bits: a UNORM
// integer of 16 or 24 bits, or a binary32 value.

import common.fmt_num;
import common.ghci_format;
import fmt.fmt_encode;
import fmt.fmt_pack;
import fmt.fmt_table;
import fmt.fmt_unpack;

type FormatInfo = fmt_table::FormatInfo;
type Kind = fmt_table::Kind;
type PixelWrite = fmt_pack::PixelWrite;

// ghci-1.1.md section 8.2 (depth_stencil_state) and section 8.3 (compare_op)
// use the same codes.
pub enum CompareOp : u3 {
    NEVER = 0,
    LESS = 1,
    EQUAL = 2,
    LEQUAL = 3,
    GREATER = 4,
    NEQUAL = 5,
    GEQUAL = 6,
    ALWAYS = 7,
}

// The `aspect` field of the copy commands (section 7.3, 0x41, 0x45, 0x46).  The
// code 3 is a fault that the command processor raises.
pub enum Aspect : u2 {
    ALL = 0,
    DEPTH = 1,
    STENCIL = 2,
    RESERVED = 3,
}

pub fn has_depth(format: u8) -> bool {
    fmt_table::format_info(format).depth.kind != Kind::ABSENT
}

pub fn has_stencil(format: u8) -> bool {
    fmt_table::format_info(format).stencil.kind != Kind::ABSENT
}

// Conversion of a depth value: clear values, exported and interpolated depths,
// depth references.  A UNORM format takes the depth as a UNORM write of 16 or 24
// bits; a 32-bit format keeps the bits, so nothing is clamped (section 8.5.3,
// "Depth and stencil").
pub fn encode_depth(format: u8, depth: u32) -> u32 {
    fmt_pack::encode_component(fmt_table::format_info(format).depth, depth)
}

// The depth code of a stored pixel.
pub fn depth_code(format: u8, pixel: uN[128]) -> u32 {
    fmt_unpack::component_bits(pixel, fmt_table::format_info(format).depth)
}

pub fn stencil_code(format: u8, pixel: uN[128]) -> u8 {
    fmt_unpack::component_bits(pixel, fmt_table::format_info(format).stencil) as u8
}

// The depth of a stored pixel as binary32.
pub fn decode_depth(format: u8, pixel: uN[128]) -> u32 { fmt_unpack::unpack_texel(format, u1:0, pixel)[0] }

fn is_nan(x: u32) -> bool { x[0:31] > u31:0x7f80_0000 }

// a < b for binary32 values that are not NaN.  -0 equals +0.  Denormals are
// compared by their value; they are not flushed.
fn f32_less(a: u32, b: u32) -> bool {
    let both_zero = a[0:31] == u31:0 && b[0:31] == u31:0;
    let less = match (a[31:32], b[31:32]) {
        (u1:0, u1:0) => a < b,
        (u1:1, u1:0) => true,
        (u1:0, u1:1) => false,
        _ => a > b,
    };
    less && !both_zero
}

// Exactly one of less, equal and greater holds, or none for a NaN.
fn choose(op: CompareOp, less: bool, equal: bool, greater: bool) -> bool {
    match op {
        CompareOp::NEVER => false,
        CompareOp::LESS => less,
        CompareOp::EQUAL => equal,
        CompareOp::LEQUAL => less || equal,
        CompareOp::GREATER => greater,
        CompareOp::NEQUAL => !equal,
        CompareOp::GEQUAL => greater || equal,
        CompareOp::ALWAYS => true,
    }
}

// `a op b` for two binary32 values.  With a NaN all comparisons are false but
// NEQUAL; ALWAYS stays true.  -0 equals +0 (section 8.5.3, "Depth test").
pub fn compare_f32(op: CompareOp, a: u32, b: u32) -> bool {
    let unordered = is_nan(a) || is_nan(b);
    let less = !unordered && f32_less(a, b);
    let greater = !unordered && f32_less(b, a);
    choose(op, less, !unordered && !less && !greater, greater)
}

// `a op b` for two unsigned codes: UNORM depth.
pub fn compare_uint(op: CompareOp, a: u32, b: u32) -> bool { choose(op, a < b, a == b, a > b) }

// The stencil test: (reference & compare_mask) op (stored & compare_mask)
// (section 8.5.3).
pub fn compare_stencil(format: u8, op: CompareOp, reference: u8, compare_mask: u8, pixel: uN[128]) -> bool {
    let stored = stencil_code(format, pixel);
    compare_uint(op, (reference & compare_mask) as u32, (stored & compare_mask) as u32)
}

// The depth test compares denormals as 0 (atg3.md section 5.7, "Precision").
fn flush(x: u32) -> u32 { if x[23:31] == u8:0 { x & u32:0x80000000 } else { x } }

// `reference op stored`: the depth test with the depth of a fragment as the
// reference, and the depth comparison of a texture instruction with Dref.  The
// reference is converted to the type of the format first.
pub fn compare_depth(format: u8, op: CompareOp, reference: u32, pixel: uN[128]) -> bool {
    let info = fmt_table::format_info(format);
    let a = encode_depth(format, reference);
    let b = depth_code(format, pixel);
    if info.depth.kind == Kind::SFLOAT { compare_f32(op, flush(a), flush(b)) } else { compare_uint(op, a, b) }
}

// The depth bounds test: min <= stored <= max, with the stored depth converted
// to binary32.  A NaN or min > max fails (section 7.3, state 0x05; section
// 8.5.3).
pub fn depth_bounds_pass(format: u8, min: u32, max: u32, pixel: uN[128]) -> bool {
    let stored = decode_depth(format, pixel);
    compare_f32(CompareOp::LEQUAL, min, stored) && compare_f32(CompareOp::LEQUAL, stored, max)
}

// pack_depth_stencil with a depth code that is already in the format: resolves,
// copies.
pub fn write_depth_code
    (format: u8, code: u32, stencil: u8, write_depth: bool, stencil_mask: u8) -> PixelWrite {
    let info = fmt_table::format_info(format);
    let d = if write_depth { fmt_pack::field(info.depth, code) } else { fmt_pack::WRITE_NOTHING };
    let s = fmt_pack::field(info.stencil, stencil as u32);
    let bits_enabled = fmt_pack::field(info.stencil, stencil_mask as u32).data;
    let s = PixelWrite { data: s.data & bits_enabled, mask: bits_enabled };
    fmt_pack::join(d, s)
}

// The write of a draw: depth, stencil or both.  Bits of an aspect that is not
// written, stencil bits that `stencil_mask` leaves out, and the padding of X8D24
// and D32S8 are not in the mask, so they keep their value (section 3.2.2,
// CAP_SEPARATE_DS_LAYOUTS; section 8.5.3, "Unused bits").  A clear can write the
// padding: see fmt_clear.x.
//
// The caller sets write_depth to depth_test_enable && depth_write_enable &&
// the result of the tests.
pub fn pack_depth_stencil
    (format: u8, depth: u32, stencil: u8, write_depth: bool, stencil_mask: u8) -> PixelWrite {
    write_depth_code(format, encode_depth(format, depth), stencil, write_depth, stencil_mask)
}

// Bytes of an element on the buffer side of CMD_COPY_BUFFER_TO_IMAGE and
// CMD_COPY_IMAGE_TO_BUFFER: 4 for a depth aspect, 1 for a stencil aspect, else
// those of the format (section 7.3, 0x45 dword 0).
pub fn buffer_element_bytes(format: u8, aspect: Aspect) -> u5 {
    match aspect {
        Aspect::DEPTH => u5:4,
        Aspect::STENCIL => u5:1,
        _ => fmt_table::format_info(format).bytes,
    }
}

// Whether a copy command may name this aspect of the format: only the two
// combined formats have aspects to choose from.
pub fn aspect_valid(format: u8, aspect: Aspect) -> bool {
    match aspect {
        Aspect::ALL => true,
        Aspect::RESERVED => false,
        _ => has_depth(format) && has_stencil(format),
    }
}

pub fn element_mask(bytes: u5) -> uN[128] { ((uN[129]:1 << ((bytes as u8) << u8:3)) - uN[129]:1) as uN[128] }

// The buffer element read from an image pixel.  The byte above the 24-bit depth
// of D24S8 is 0; stencil is one byte.
pub fn image_to_buffer(format: u8, aspect: Aspect, pixel: uN[128]) -> uN[128] {
    let bytes = fmt_table::format_info(format).bytes;
    match aspect {
        Aspect::DEPTH => depth_code(format, pixel) as uN[128],
        Aspect::STENCIL => stencil_code(format, pixel) as uN[128],
        _ => pixel & element_mask(bytes),
    }
}

// The write to an image pixel from a buffer element.  With one aspect the bytes
// of the other are kept; the byte above a 24-bit depth in the buffer is
// ignored.
pub fn buffer_to_image(format: u8, aspect: Aspect, element: uN[128]) -> PixelWrite {
    let mask = element_mask(fmt_table::format_info(format).bytes);
    match aspect {
        Aspect::DEPTH => write_depth_code(format, element as u32, u8:0, true, u8:0),
        Aspect::STENCIL => write_depth_code(format, u32:0, element as u8, false, u8:0xff),
        _ => PixelWrite { data: element & mask, mask },
    }
}

const ONE = fmt_num::F32_ONE;
const HALF = u32:0x3f00_0000;
const NEG = u32:0x8000_0000;
const INF = u32:0x7f80_0000;
const QNAN = fmt_num::F32_QNAN;

#[test]
fn encode_depth_test() {
    assert_eq(encode_depth(u8:0x70, ONE), u32:0xffff);
    // 32767.5 is a tie, to even.
    assert_eq(encode_depth(u8:0x70, HALF), u32:0x8000);
    assert_eq(encode_depth(u8:0x70, HALF - u32:1), u32:0x7fff);
    assert_eq(encode_depth(u8:0x71, HALF), u32:0x80_0000);
    // (2^24 - 1) * (1/2 - 2^-25) = 2^23 - 1 + 2^-25, just above the code
    // 2^23 - 1.
    assert_eq(encode_depth(u8:0x74, HALF - u32:1), u32:0x7f_ffff);
    assert_eq(encode_depth(u8:0x74, ONE), u32:0xff_ffff);
    // The next value below 1: 2^24 - 1 - (1 - 2^-24) = 2^24 - 2 + 2^-24.
    assert_eq(encode_depth(u8:0x74, ONE - u32:1), u32:0xff_fffe);
    let unorm_formats = u8[3]:[0x70, 0x71, 0x74];
    for (i, ()) in u32:0..u32:3 {
        let format = unorm_formats[i];
        let full = if i == u32:0 { u32:0xffff } else { u32:0xff_ffff };
        assert_eq(encode_depth(format, u32:0x4000_0000), full);
        assert_eq(encode_depth(format, INF), full);
        assert_eq(encode_depth(format, NEG | ONE), u32:0);
        assert_eq(encode_depth(format, NEG), u32:0);
        assert_eq(encode_depth(format, QNAN), u32:0);
        assert_eq(encode_depth(format, u32:0x007f_ffff), u32:0);
    }(());
    // 32 bits: unchanged.
    assert_eq(encode_depth(u8:0x72, u32:0xc000_0000), u32:0xc000_0000);
    assert_eq(encode_depth(u8:0x75, u32:0x7f80_0001), u32:0x7f80_0001);
}

// Results of the 8 operators in bits 0..7.
fn all_ops(a: u32, b: u32) -> u8 {
    for (i, acc) in u32:0..u32:8 {
        bit_slice_update(acc, i, compare_f32((i as u3) as CompareOp, a, b) as u1)
    }(u8:0)
}

const IS_LESS = u8:0b1010_1010;
const IS_EQUAL = u8:0b1100_1100;
const IS_GREATER = u8:0b1111_0000;
const IS_UNORDERED = u8:0b1010_0000;

#[test]
fn compare_f32_test() {
    assert_eq(all_ops(HALF, ONE), IS_LESS);
    assert_eq(all_ops(ONE, HALF), IS_GREATER);
    assert_eq(all_ops(ONE, ONE), IS_EQUAL);
    assert_eq(all_ops(NEG, u32:0), IS_EQUAL);
    assert_eq(all_ops(u32:0, NEG), IS_EQUAL);
    assert_eq(all_ops(NEG | ONE, NEG | HALF), IS_LESS);
    assert_eq(all_ops(NEG | HALF, NEG | ONE), IS_GREATER);
    assert_eq(all_ops(NEG | ONE, ONE), IS_LESS);
    // The bare comparison tells denormals from zeros.
    assert_eq(all_ops(u32:0, u32:1), IS_LESS);
    assert_eq(all_ops(NEG | u32:1, NEG), IS_LESS);
    assert_eq(all_ops(u32:2, u32:1), IS_GREATER);
    assert_eq(all_ops(INF, ONE), IS_GREATER);
    assert_eq(all_ops(INF, INF), IS_EQUAL);
    assert_eq(all_ops(NEG | INF, INF), IS_LESS);
    assert_eq(all_ops(QNAN, ONE), IS_UNORDERED);
    assert_eq(all_ops(ONE, NEG | QNAN), IS_UNORDERED);
    assert_eq(all_ops(QNAN, QNAN), IS_UNORDERED);
}

#[test]
fn compare_depth_test() {
    let le = CompareOp::LEQUAL;
    let lt = CompareOp::LESS;
    let eq = CompareOp::EQUAL;
    // A denormal compares as 0.
    assert_eq(compare_depth(u8:0x72, eq, u32:0, uN[128]:1), true);
    assert_eq(compare_depth(u8:0x72, lt, u32:0, uN[128]:0x00800000), true);
    // The reference is rounded to the grid first, so a value near a code is
    // equal to it.
    assert_eq(compare_depth(u8:0x70, eq, HALF, uN[128]:0x8000), true);
    assert_eq(compare_depth(u8:0x70, eq, HALF + u32:1, uN[128]:0x8000), true);
    assert_eq(compare_depth(u8:0x70, lt, HALF, uN[128]:0x8001), true);
    // The reference is clamped for UNORM and not for binary32.
    assert_eq(compare_depth(u8:0x70, eq, u32:0x4000_0000, uN[128]:0xffff), true);
    assert_eq(compare_depth(u8:0x72, le, u32:0x4000_0000, ONE as uN[128]), false);
    // The stencil byte does not take part.
    assert_eq(compare_depth(u8:0x74, eq, ONE, uN[128]:0x12ff_ffff), true);
    assert_eq(compare_depth(u8:0x75, eq, ONE, uN[128]:0x12_3f80_0000), true);
}

#[test]
fn compare_stencil_test() {
    let pixel = uN[128]:0xa5_0000_0000;  // D32S8, stencil 0xa5.
    let eq = CompareOp::EQUAL;
    assert_eq(compare_stencil(u8:0x75, eq, u8:0xa5, u8:0xff, pixel), true);
    assert_eq(compare_stencil(u8:0x75, eq, u8:0xf5, u8:0xff, pixel), false);
    assert_eq(compare_stencil(u8:0x75, eq, u8:0xf5, u8:0x0f, pixel), true);
    // The reference is on the left: 0x10 < 0xa5.
    assert_eq(compare_stencil(u8:0x75, CompareOp::LESS, u8:0x10, u8:0xff, pixel), true);
    assert_eq(compare_stencil(u8:0x75, CompareOp::GREATER, u8:0x10, u8:0xff, pixel), false);
    assert_eq(compare_stencil(u8:0x75, CompareOp::GEQUAL, u8:0, u8:0, pixel), true);
}

#[test]
fn depth_bounds_test() {
    assert_eq(depth_bounds_pass(u8:0x72, HALF, ONE, HALF as uN[128]), true);
    assert_eq(depth_bounds_pass(u8:0x72, HALF, ONE, ONE as uN[128]), true);
    assert_eq(depth_bounds_pass(u8:0x72, HALF, ONE, (ONE + u32:1) as uN[128]), false);
    assert_eq(depth_bounds_pass(u8:0x72, ONE, HALF, ONE as uN[128]), false);
    assert_eq(depth_bounds_pass(u8:0x70, QNAN, ONE, uN[128]:0x8000), false);
    assert_eq(depth_bounds_pass(u8:0x70, u32:0, QNAN, uN[128]:0x8000), false);
    assert_eq(depth_bounds_pass(u8:0x70, u32:0, ONE, uN[128]:0xffff), true);
    // 0x8000 / 65535 is just above 1/2.
    assert_eq(depth_bounds_pass(u8:0x70, u32:0, HALF, uN[128]:0x8000), false);
}

const OLD_PIXEL = uN[128]:0xaabb_ccdd_1122_3344;

// OLD_PIXEL after a write of depth 1.0, or of stencil 0x55.
fn depth_only(format: u8) -> uN[128] {
    fmt_pack::merge(OLD_PIXEL, pack_depth_stencil(format, ONE, u8:0x55, true, u8:0))
}

fn stencil_only(format: u8) -> uN[128] {
    fmt_pack::merge(OLD_PIXEL, pack_depth_stencil(format, ONE, u8:0x55, false, u8:0xff))
}

#[test]
fn write_one_aspect_test() {
    let old = OLD_PIXEL;
    assert_eq(depth_only(u8:0x74), uN[128]:0xaabb_ccdd_11ff_ffff);
    assert_eq(stencil_only(u8:0x74), uN[128]:0xaabb_ccdd_5522_3344);
    assert_eq(depth_only(u8:0x75), uN[128]:0xaabb_ccdd_3f80_0000);
    assert_eq(stencil_only(u8:0x75), uN[128]:0xaabb_cc55_1122_3344);
    assert_eq(depth_only(u8:0x70), uN[128]:0xaabb_ccdd_1122_ffff);
    assert_eq(stencil_only(u8:0x70), old);
    // The byte above a 24-bit depth without stencil is kept.
    assert_eq(depth_only(u8:0x71), uN[128]:0xaabb_ccdd_11ff_ffff);
    assert_eq(depth_only(u8:0x73), old);
    assert_eq(stencil_only(u8:0x73), uN[128]:0xaabb_ccdd_1122_3355);
    // Both, and a stencil mask of the low half.
    let w = pack_depth_stencil(u8:0x74, u32:0, u8:0x55, true, u8:0xff);
    assert_eq(w, PixelWrite { data: uN[128]:0x5500_0000, mask: uN[128]:0xffff_ffff });
    let w = pack_depth_stencil(u8:0x74, u32:0, u8:0x55, false, u8:0x0f);
    assert_eq(fmt_pack::merge(old, w), uN[128]:0xaabb_ccdd_1522_3344);
    assert_eq(pack_depth_stencil(u8:0x74, ONE, u8:0x55, false, u8:0), fmt_pack::WRITE_NOTHING);
    // Not depth formats.
    assert_eq(pack_depth_stencil(u8:0x20, ONE, u8:0x55, true, u8:0xff), fmt_pack::WRITE_NOTHING);
}

const ELEMENT = uN[128]:0x9988_7766;

// OLD_PIXEL after a copy of ELEMENT to it.
fn put(format: u8, aspect: Aspect) -> uN[128] {
    fmt_pack::merge(OLD_PIXEL, buffer_to_image(format, aspect, ELEMENT))
}

#[test]
fn copy_aspect_test() {
    let pixel = OLD_PIXEL;
    assert_eq(image_to_buffer(u8:0x74, Aspect::DEPTH, pixel), uN[128]:0x0022_3344);
    assert_eq(image_to_buffer(u8:0x74, Aspect::STENCIL, pixel), uN[128]:0x11);
    assert_eq(image_to_buffer(u8:0x75, Aspect::DEPTH, pixel), uN[128]:0x1122_3344);
    assert_eq(image_to_buffer(u8:0x75, Aspect::STENCIL, pixel), uN[128]:0xdd);
    assert_eq(image_to_buffer(u8:0x74, Aspect::ALL, pixel), uN[128]:0x1122_3344);
    assert_eq(put(u8:0x74, Aspect::DEPTH), uN[128]:0xaabb_ccdd_1188_7766);
    assert_eq(put(u8:0x74, Aspect::STENCIL), uN[128]:0xaabb_ccdd_6622_3344);
    assert_eq(put(u8:0x75, Aspect::DEPTH), uN[128]:0xaabb_ccdd_9988_7766);
    assert_eq(put(u8:0x75, Aspect::STENCIL), uN[128]:0xaabb_cc66_1122_3344);
    assert_eq(put(u8:0x74, Aspect::ALL), uN[128]:0xaabb_ccdd_9988_7766);
    assert_eq(put(u8:0x6c, Aspect::ALL), ELEMENT);
    assert_eq(buffer_element_bytes(u8:0x75, Aspect::DEPTH), u5:4);
    assert_eq(buffer_element_bytes(u8:0x74, Aspect::STENCIL), u5:1);
    assert_eq(buffer_element_bytes(u8:0x75, Aspect::ALL), u5:8);
    assert_eq(aspect_valid(u8:0x74, Aspect::STENCIL), true);
    assert_eq(aspect_valid(u8:0x71, Aspect::DEPTH), false);
    assert_eq(aspect_valid(u8:0x20, Aspect::ALL), true);
    assert_eq(aspect_valid(u8:0x75, Aspect::RESERVED), false);
}
