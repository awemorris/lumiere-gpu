// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Vertex formats: size, component count, and conversion to register values.
//
// The layouts, the VERTEX column and the arithmetic are those of the format
// block (fmt/).  The formats are exactly those that ghci-1.1.md section 8.5.1
// lists with VERTEX.  0x05 (A2B10G10R10_UINT) and the SRGB formats are not among
// them.
//
// Conversion rules: section 12.10.3, "Conversion".
//
// Component order: registers receive R, G, B, A in this order whatever the
// order in memory (section 8.5.1 gives the memory order; section 12.10.3 the
// register order).

import common.fmt_num;
import fmt.fmt_table;
import fmt.fmt_unpack;

pub struct VertexFormatInfo {
    supported: u1,
    bytes: u5,  // Size of one element in memory: 1..16.
    components: u3,  // C of section 12.10.3: 1..4.
    integer: u1,  // UINT or SINT; selects the default of component 3.
}

pub fn vertex_format_info(format: u8) -> VertexFormatInfo {
    let table = fmt_table::format_info(format);
    if fmt_table::table_uses(format).vertex == u1:1 {
        VertexFormatInfo {
            supported: u1:1,
            bytes: table.bytes,
            components: fmt_table::component_count(table),
            integer: fmt_table::is_integer(table) as u1,
        }
    } else {
        zero!<VertexFormatInfo>()
    }
}

// Value of a fetch outside the buffer: (0, 0, 0, 1), where the 1 has the type
// of the format (section 7.3, CMD_BIND_VERTEX_BUFFERS).  The VF writes only the
// components that the format has, so the 1 is seen only with 4 components.
pub fn out_of_range_value(format: u8) -> u32[4] {
    let one = if vertex_format_info(format).integer == u1:1 { u32:1 } else { fmt_num::F32_ONE };
    u32[4]:[u32:0, u32:0, u32:0, one]
}

// Value of every element of a slot whose format cannot be fetched (section
// 12.10.3, "Formats without VERTEX_BUFFER").  The 1 is a float for every format.
pub const NOT_FETCHABLE_VALUE = u32[4]:[u32:0, u32:0, u32:0, fmt_num::F32_ONE];

// Converts one element.  `raw` holds the bytes of the element, the byte at the
// lowest address in raw[7:0]; bits past the element are ignored.  Components
// that the format does not have are 0.
pub fn convert_vertex(format: u8, raw: uN[128]) -> u32[4] {
    if fmt_table::table_uses(format).vertex == u1:1 {
        fmt_unpack::unpack_components(fmt_table::format_info(format), raw)
    } else {
        u32[4]:[0, ...]
    }
}

const ONE = fmt_num::F32_ONE;
const M_ONE = u32:0xbf80_0000;

const F = u1:0;
const I = u1:1;

fn info(bytes: u5, components: u3, integer: u1) -> VertexFormatInfo {
    VertexFormatInfo { supported: u1:1, bytes, components, integer }
}

#[test]
fn format_info_test() {
    // Bytes / components of the table of section 8.5.1.
    assert_eq(vertex_format_info(u8:0x04), info(u5:4, u3:4, F));
    assert_eq(vertex_format_info(u8:0x06), info(u5:4, u3:3, F));
    assert_eq(vertex_format_info(u8:0x13), info(u5:1, u3:1, I));
    assert_eq(vertex_format_info(u8:0x28), info(u5:4, u3:4, F));
    assert_eq(vertex_format_info(u8:0x44), info(u5:8, u3:4, F));
    assert_eq(vertex_format_info(u8:0x64), info(u5:12, u3:3, F));
    assert_eq(vertex_format_info(u8:0x6b), info(u5:16, u3:4, I));
    // Not vertex formats: NONE, A2B10G10R10_UINT, SRGB, 32-bit UNORM, depth.
    assert_eq(vertex_format_info(u8:0x00).supported, u1:0);
    assert_eq(vertex_format_info(u8:0x05).supported, u1:0);
    assert_eq(vertex_format_info(u8:0x14).supported, u1:0);
    assert_eq(vertex_format_info(u8:0x24).supported, u1:0);
    assert_eq(vertex_format_info(u8:0x2c).supported, u1:0);
    assert_eq(vertex_format_info(u8:0x50).supported, u1:0);
    assert_eq(vertex_format_info(u8:0x72).supported, u1:0);
    // The table has 2 packed, 4 + 4 + 4 + 1 8-bit, 5 + 5 + 5 16-bit and
    // 3 + 3 + 3 + 3 32-bit formats.
    let count = for (f, n) in u32:0..u32:256 {
        n + (vertex_format_info(f as u8).supported as u32)
    }(u32:0);
    assert_eq(count, u32:42);
}

#[test]
fn out_of_range_value_test() {
    assert_eq(out_of_range_value(u8:0x20), u32[4]:[0, 0, 0, ONE]);
    assert_eq(out_of_range_value(u8:0x04), u32[4]:[0, 0, 0, ONE]);
    assert_eq(out_of_range_value(u8:0x6c), u32[4]:[0, 0, 0, ONE]);
    assert_eq(out_of_range_value(u8:0x23), u32[4]:[0, 0, 0, 1]);
    assert_eq(out_of_range_value(u8:0x6a), u32[4]:[0, 0, 0, 1]);
    assert_eq(NOT_FETCHABLE_VALUE, u32[4]:[0, 0, 0, ONE]);
}

#[test]
fn convert_packed_test() {
    // R = 1023, G = 0, B = 341 (1/3), A = 2 (2/3).
    let word = u2:2 ++ u10:341 ++ u10:0 ++ u10:1023;
    assert_eq(
        convert_vertex(u8:0x04, word as uN[128]), u32[4]:[ONE, 0, u32:0x3eaa_aaab, u32:0x3f2a_aaab]);
    // R = 1.0, G = infinity, B = 2^-19 (denormal); no fourth component.
    let word = u10:1 ++ u11:0x7c0 ++ u11:0x3c0;
    assert_eq(
        convert_vertex(u8:0x06, word as uN[128]), u32[4]:[ONE, u32:0x7f80_0000, u32:0x3600_0000, 0]);
}

#[test]
fn convert_8bit_test() {
    let raw = !uN[128]:0 << u32:32 | uN[128]:0x80_7f_ff_00;
    assert_eq(convert_vertex(u8:0x10, raw), u32[4]:[0, 0, 0, 0]);
    assert_eq(convert_vertex(u8:0x18, raw), u32[4]:[0, ONE, 0, 0]);
    // 127/255 = 0.498039...; 128/255 = 0.501960...
    assert_eq(convert_vertex(u8:0x20, raw), u32[4]:[0, ONE, u32:0x3efe_feff, u32:0x3f00_8081]);
    // Memory order B, G, R, A.
    assert_eq(convert_vertex(u8:0x28, raw), u32[4]:[u32:0x3efe_feff, ONE, 0, u32:0x3f00_8081]);
    assert_eq(convert_vertex(u8:0x21, raw), u32[4]:[0, u32:0xbc01_0204, ONE, M_ONE]);
    assert_eq(convert_vertex(u8:0x22, raw), u32[4]:[0, 255, 127, 128]);
    assert_eq(convert_vertex(u8:0x23, raw), u32[4]:[0, u32:0xffff_ffff, 127, u32:0xffff_ff80]);
    assert_eq(convert_vertex(u8:0x13, uN[128]:0x80), u32[4]:[u32:0xffff_ff80, 0, 0, 0]);
    assert_eq(convert_vertex(u8:0x12, uN[128]:0x80), u32[4]:[0x80, 0, 0, 0]);
    assert_eq(convert_vertex(u8:0x11, uN[128]:0x81), u32[4]:[M_ONE, 0, 0, 0]);
    assert_eq(convert_vertex(u8:0x19, uN[128]:0x7f80), u32[4]:[M_ONE, ONE, 0, 0]);
    assert_eq(convert_vertex(u8:0x1a, uN[128]:0x7f80), u32[4]:[0x80, 0x7f, 0, 0]);
    assert_eq(convert_vertex(u8:0x1b, uN[128]:0x7f80), u32[4]:[u32:0xffff_ff80, 0x7f, 0, 0]);
}

#[test]
fn convert_16bit_test() {
    let raw = !uN[128]:0 << u32:64 | uN[128]:0x8000_7fff_ffff_0000;
    assert_eq(convert_vertex(u8:0x30, raw), u32[4]:[0, 0, 0, 0]);
    assert_eq(convert_vertex(u8:0x38, raw), u32[4]:[0, ONE, 0, 0]);
    // 32767/65535 = 0.49999237..., 32768/65535 = 0.50000762...
    assert_eq(convert_vertex(u8:0x40, raw), u32[4]:[0, ONE, u32:0x3eff_ff00, u32:0x3f00_0080]);
    assert_eq(convert_vertex(u8:0x31, uN[128]:0x8000), u32[4]:[M_ONE, 0, 0, 0]);
    assert_eq(convert_vertex(u8:0x39, uN[128]:0x7fff_8001), u32[4]:[M_ONE, ONE, 0, 0]);
    // -1/32767 = -2^-15 * 1.0000305...
    assert_eq(convert_vertex(u8:0x41, raw), u32[4]:[0, u32:0xb800_0100, ONE, M_ONE]);
    assert_eq(convert_vertex(u8:0x32, raw >> u32:48), u32[4]:[0x8000, 0, 0, 0]);
    assert_eq(convert_vertex(u8:0x33, raw >> u32:48), u32[4]:[u32:0xffff_8000, 0, 0, 0]);
    assert_eq(convert_vertex(u8:0x3a, raw), u32[4]:[0, 0xffff, 0, 0]);
    assert_eq(convert_vertex(u8:0x3b, raw), u32[4]:[0, u32:0xffff_ffff, 0, 0]);
    assert_eq(convert_vertex(u8:0x42, raw), u32[4]:[0, 0xffff, 0x7fff, 0x8000]);
    assert_eq(
        convert_vertex(u8:0x43, raw), u32[4]:[0, u32:0xffff_ffff, 0x7fff, u32:0xffff_8000]);
    assert_eq(convert_vertex(u8:0x34, uN[128]:0x3c00), u32[4]:[ONE, 0, 0, 0]);
    // -infinity and the smallest denormal.
    assert_eq(
        convert_vertex(u8:0x3c, uN[128]:0x0001_fc00), u32[4]:[u32:0xff80_0000, u32:0x3380_0000, 0, 0]);
    // NaN, -0, -2, 65504.
    assert_eq(
        convert_vertex(u8:0x44, uN[128]:0x7bff_c000_8000_7e01),
        u32[4]:[u32:0x7fc0_0000, u32:0x8000_0000, u32:0xc000_0000, u32:0x477f_e000]);
}

#[test]
fn convert_32bit_test() {
    // A signalling NaN, a denormal, the most negative integer and all ones.
    let raw = uN[128]:0xffff_ffff_8000_0000_0000_0001_7f80_0001;
    let a = u32:0x7f80_0001;
    let b = u32:1;
    let c = u32:0x8000_0000;
    let d = u32:0xffff_ffff;
    for (k, ()) in u8:2..u8:5 {
        assert_eq(convert_vertex(u8:0x50 + k, raw), u32[4]:[a, 0, 0, 0]);
        assert_eq(convert_vertex(u8:0x58 + k, raw), u32[4]:[a, b, 0, 0]);
        assert_eq(convert_vertex(u8:0x60 + k, raw), u32[4]:[a, b, c, 0]);
        assert_eq(convert_vertex(u8:0x68 + k, raw), u32[4]:[a, b, c, d]);
    }(());
}
