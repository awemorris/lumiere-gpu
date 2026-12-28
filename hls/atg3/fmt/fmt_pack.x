// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Writing a colour pixel: four 32-bit values become the bytes of a pixel and a
// mask of the bits to write.
//
// The values are what a shader exports or a command gives: binary32 for
// normalized and floating-point formats, integers for UINT and SINT formats.
// Nothing checks that the type of the value fits the format: the 32 bits are
// taken as the format needs them (ghci-1.1.md section 8.5.3, "Type of the
// output").
//
// The conversions are in fmt_encode.x and fmt_srgb.x.

import common.fmt_num;
import common.ghci_format;
import fmt.fmt_encode;
import fmt.fmt_srgb;
import fmt.fmt_table;
import fmt.fmt_unpack;

type Component = fmt_table::Component;
type FormatInfo = fmt_table::FormatInfo;
type Kind = fmt_table::Kind;

// New bits of an element.  The byte at the lowest address is in [7:0].  Bits of
// `data` whose `mask` is 0 are 0; they are not to be written.
pub struct PixelWrite { data: uN[128], mask: uN[128] }

pub const WRITE_NOTHING = PixelWrite { data: uN[128]:0, mask: uN[128]:0 };

// The element after the write.
pub fn merge(old: uN[128], w: PixelWrite) -> uN[128] { (old & !w.mask) | (w.data & w.mask) }

// Bytes that the write touches, one bit for each.
pub fn byte_enables(w: PixelWrite) -> u16 {
    for (i, acc) in u32:0..u32:16 {
        bit_slice_update(acc, i, (w.mask >> (i * u32:8)) as u8 != u8:0)
    }(u16:0)
}

// True when a byte is written in part, so that the memory has to be read
// first: a packed format with some components masked off.
pub fn needs_old_bytes(w: PixelWrite) -> bool {
    for (i, acc) in u32:0..u32:16 {
        let m = (w.mask >> (i * u32:8)) as u8;
        acc || (m != u8:0 && m != u8:0xff)
    }(false)
}

// The bits of a field, for a code that has no bits above the width.
pub fn field(c: Component, code: u32) -> PixelWrite {
    let ones = ((u33:1 << c.width) - u33:1) as u32;
    PixelWrite {
        data: ((code & ones) as uN[128]) << c.pos,
        mask: (ones as uN[128]) << c.pos,
    }
}

pub fn join(a: PixelWrite, b: PixelWrite) -> PixelWrite {
    PixelWrite { data: a.data | b.data, mask: a.mask | b.mask }
}

// One component of any type but SHARED, rounded once.
pub fn encode_component(c: Component, value: u32) -> u32 {
    match c.kind {
        Kind::UNORM => fmt_encode::f32_to_unorm(value, c.width) as u32,
        Kind::SNORM => fmt_encode::f32_to_snorm(value, c.width) as u32,
        Kind::UINT | Kind::SINT => fmt_encode::low_bits(value, c.width),
        // 32 bits: unchanged, NaNs and denormals included.
        Kind::SFLOAT => if c.width == u6:16 {
            fmt_encode::f32_to_half(value) as u32
        } else {
            value
        },
        Kind::UFLOAT => if c.width == u6:11 {
            fmt_encode::f32_to_ufloat11(value) as u32
        } else {
            fmt_encode::f32_to_ufloat10(value) as u32
        },
        Kind::SRGB => fmt_srgb::linear_to_srgb(value) as u32,
        _ => u32:0,
    }
}

// One component as the ROP writes it: the narrow UNORM channels go through 8 bits
// (atg3.md section 5.7, "Precision").
pub fn encode_component_rop(c: Component, value: u32) -> u32 {
    if c.kind == Kind::UNORM && c.width < u6:8 {
        fmt_encode::f32_to_unorm_by_8(value, c.width) as u32
    } else {
        encode_component(c, value)
    }
}

// A pixel of a colour format.  `components` enables R, G, B, A in bits 0, 1, 2, 3
// (the order of blend_state[30:27], section 8.2).  A mask bit of a component that
// the format does not have is ignored (section 8.5.3, "Write mask").
//
// E5B9G9R9 is written by a clear and by CMD_BLIT only, both without a mask.  Its
// three mantissas share the exponent, so it is written whole when any of R, G, B
// is enabled.
//
// `rop` selects the rounding of the ROP; a clear and CMD_BLIT round once.
//
// For a format that is not a colour format nothing is written.
fn pack(format: u8, rgba: u32[4], components: u4, rop: bool) -> PixelWrite {
    let info = fmt_table::format_info(format);
    let separate = for (i, acc) in u32:0..u32:4 {
        let c = info.rgba[i];
        let enabled = ((components >> i) as u1) == u1:1;
        let code = if rop {
            encode_component_rop(c, rgba[i])
        } else {
            encode_component(c, rgba[i])
        };
        if enabled { join(acc, field(c, code)) } else { acc }
    }(WRITE_NOTHING);
    let shared = PixelWrite {
        data: fmt_encode::f32_to_shared_exponent(u32[3]:[rgba[0], rgba[1], rgba[2]]) as uN[128],
        mask: !u32:0 as uN[128],
    };
    if info.class != fmt_table::Class::COLOR {
        WRITE_NOTHING
    } else if info.rgba[0].kind != Kind::SHARED {
        separate
    } else if components[0:3] == u3:0 {
        WRITE_NOTHING
    } else {
        shared
    }
}

// A colour write of the ROP.
pub fn pack_color(format: u8, rgba: u32[4], components: u4) -> PixelWrite {
    pack(format, rgba, components, true)
}

// A colour that the firmware converts: a render pass clear, or CMD_BLIT.
pub fn pack_color_once(format: u8, rgba: u32[4], components: u4) -> PixelWrite {
    pack(format, rgba, components, false)
}

const ALL = u4:0xf;
const ONE = fmt_num::F32_ONE;
const HALF = u32:0x3f00_0000;
const QNAN = fmt_num::F32_QNAN;
const NEG = u32:0x8000_0000;

fn data(format: u8, rgba: u32[4]) -> uN[128] { pack_color(format, rgba, ALL).data }

#[test]
fn packed_test() {
    // A = 0, R = 15, G = 0, B = 8 (1/2 of 15 is a tie, to even).
    assert_eq(data(u8:0x01, u32[4]:[ONE, 0, HALF, 0]), uN[128]:0x80f0);
    // R 31, G 0, B 16.
    assert_eq(data(u8:0x02, u32[4]:[ONE, 0, HALF, ONE]), uN[128]:0xf810);
    // 0.0168457 is 0.522 of 31, but 4.296 of 255, and 4 / 255 is 0.486 of 31.
    assert_eq(data(u8:0x02, u32[4]:[u32:0x3c8a_0000, 0, 0, ONE]), uN[128]:0);
    assert_eq(data(u8:0x03, u32[4]:[0, 0, u32:0x3c8a_0000, 0]), uN[128]:0);
    // One bit of alpha: 1/2 is code 128 of 8 bits, whose top bit is set.  Rounded
    // once, 1/2 is a tie, to 0.
    assert_eq(data(u8:0x03, u32[4]:[0, ONE, 0, HALF]), uN[128]:0x83e0);
    assert_eq(data(u8:0x03, u32[4]:[0, ONE, 0, u32:0x3eff_0000]), uN[128]:0x03e0);
    assert_eq(pack_color_once(u8:0x03, u32[4]:[0, ONE, 0, HALF], ALL).data, uN[128]:0x03e0);
    assert_eq(pack_color_once(u8:0x02, u32[4]:[u32:0x3c8a_0000, 0, 0, ONE], ALL).data, uN[128]:0x0800);
    assert_eq(data(u8:0x03, u32[4]:[0, ONE, 0, HALF + u32:1]), uN[128]:0x83e0);
    assert_eq(
        data(u8:0x04, u32[4]:[ONE, 0, HALF, ONE]), (u2:3 ++ u10:512 ++ u10:0 ++ u10:1023) as uN[128]);
    // Integers: the low bits.
    assert_eq(
        data(u8:0x05, u32[4]:[1024, 5, u32:0xffff_ffff, 4]),
        (u2:0 ++ u10:1023 ++ u10:5 ++ u10:0) as uN[128]);
    assert_eq(
        data(u8:0x06, u32[4]:[ONE, NEG | ONE, u32:0x7f80_0000, 0]),
        (u10:0x3e0 ++ u11:0 ++ u11:0x3c0) as uN[128]);
    assert_eq(data(u8:0x07, u32[4]:[ONE, HALF, 0, 0]), (u5:16 ++ u9:0 ++ u9:128 ++ u9:256) as uN[128]);
}

#[test]
fn array_test() {
    let v = u32[4]:[ONE, 0, HALF, NEG | HALF];
    assert_eq(data(u8:0x10, v), uN[128]:0xff);
    assert_eq(data(u8:0x20, v), uN[128]:0x00_80_00_ff);
    assert_eq(data(u8:0x28, v), uN[128]:0x00_ff_00_80);
    assert_eq(data(u8:0x21, v), uN[128]:0xc0_40_00_7f);
    // 1/2 is the sRGB code 188; alpha is linear.
    assert_eq(data(u8:0x24, u32[4]:[HALF, 0, ONE, HALF]), uN[128]:0x80_ff_00_bc);
    assert_eq(data(u8:0x2c, u32[4]:[HALF, 0, ONE, HALF]), uN[128]:0x80_bc_00_ff);
    assert_eq(data(u8:0x40, v), uN[128]:0x0000_8000_0000_ffff);
    assert_eq(data(u8:0x44, v), uN[128]:0xb800_3800_0000_3c00);
    assert_eq(data(u8:0x44, u32[4]:[QNAN, NEG, u32:0xff80_0000, 1]), uN[128]:0x0000_fc00_8000_7e00);
    // Integers.
    let v = u32[4]:[u32:0xffff_ffff, 0x80, u32:0xffff_ff00, 0x7f];
    assert_eq(data(u8:0x22, v), uN[128]:0x7f_00_80_ff);
    assert_eq(data(u8:0x23, v), uN[128]:0x7f_00_80_ff);
    assert_eq(data(u8:0x43, v), uN[128]:0x007f_ff00_0080_ffff);
    // 32 bits: unchanged.
    let v = u32[4]:[u32:0x7f80_0001, 1, NEG, u32:0xffff_ffff];
    let raw = uN[128]:0xffff_ffff_8000_0000_0000_0001_7f80_0001;
    assert_eq(data(u8:0x6a, v), raw);
    assert_eq(data(u8:0x6b, v), raw);
    assert_eq(data(u8:0x6c, v), raw);
    assert_eq(data(u8:0x64, v), raw & (!uN[128]:0 >> u32:32));
}

#[test]
fn mask_test() {
    let v = u32[4]:[ONE, ONE, ONE, ONE];
    // R of BGRA8 is byte 2.
    let w = pack_color(u8:0x28, v, u4:1);
    assert_eq(w, PixelWrite { data: uN[128]:0xff_0000, mask: uN[128]:0xff_0000 });
    assert_eq(byte_enables(w), u16:4);
    assert_eq(needs_old_bytes(w), false);
    assert_eq(merge(uN[128]:0x1122_3344, w), uN[128]:0x11ff_3344);
    // G of 565 lies in both bytes.
    let w = pack_color(u8:0x02, v, u4:2);
    assert_eq(w.mask, uN[128]:0x07e0);
    assert_eq(byte_enables(w), u16:3);
    assert_eq(needs_old_bytes(w), true);
    // Components that the format does not have.
    assert_eq(pack_color(u8:0x02, v, u4:8), WRITE_NOTHING);
    assert_eq(pack_color(u8:0x10, v, u4:0xe), WRITE_NOTHING);
    assert_eq(pack_color(u8:0x10, v, ALL).mask, uN[128]:0xff);
    assert_eq(pack_color(u8:0x6c, v, ALL).mask, !uN[128]:0);
    assert_eq(pack_color(u8:0x64, v, ALL).mask, !uN[128]:0 >> u32:32);
    // The shared exponent.
    assert_eq(pack_color(u8:0x07, v, u4:2).mask, uN[128]:0xffff_ffff);
    assert_eq(pack_color(u8:0x07, v, u4:8), WRITE_NOTHING);
    // Not colour formats.
    assert_eq(pack_color(u8:0x74, v, ALL), WRITE_NOTHING);
    assert_eq(pack_color(u8:0x00, v, ALL), WRITE_NOTHING);
    assert_eq(pack_color(u8:0x8e, v, ALL), WRITE_NOTHING);
}
