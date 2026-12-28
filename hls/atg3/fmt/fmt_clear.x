// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Values that a command or a descriptor gives and that become pixels or texels
// under the rules of a format: clear colours, clear depth and stencil, border
// colours.

import common.fmt_num;
import common.ghci_format;
import fmt.fmt_depth;
import fmt.fmt_pack;
import fmt.fmt_table;
import fmt.fmt_unpack;

type FormatInfo = fmt_table::FormatInfo;
type Kind = fmt_table::Kind;
type PixelWrite = fmt_pack::PixelWrite;

// A clear colour in the form that a shader exports: binary32 or integers.
pub struct ClearColor {
    invalid: u1,  // The combination raises INVALID_OP.
    rgba: u32[4],
}

// How color_clear_rgba is read (ghci-1.1.md section 7.3, 0x2B dword 5; section
// 8.4, "Clear Value Resolution").
enum InlineClear : u2 {
    RGBA8 = 0,  // R in [7:0], G in [15:8], B in [23:16], A in [31:24].
    RAW32 = 1,  // The bits of the only component, R32_*.
    TABLE_ONLY = 2,  // R16_*, and several components of 16 or 32 bits.
    NOT_COLOR = 3,
}

fn inline_clear_kind(info: FormatInfo) -> InlineClear {
    let width = info.rgba[0].width;
    let single = fmt_table::component_count(info) == u3:1;
    if info.class != fmt_table::Class::COLOR {
        InlineClear::NOT_COLOR
    } else if width == u6:32 && single {
        InlineClear::RAW32
    } else if width >= u6:16 {
        InlineClear::TABLE_ONLY
    } else {
        // Up to 8 bits, and the packed formats 0x01..0x07.
        InlineClear::RGBA8
    }
}

// The bytes of a packed RGBA8 colour as values for the format (section 8.4):
// the linear value b / 255 for formats that hold real numbers, sRGB included,
// and the integer 0..255 for UINT and SINT, without sign extension.
fn expand_rgba8(info: FormatInfo, rgba8: u32) -> u32[4] {
    let source = match info.rgba[0].kind {
        Kind::UINT | Kind::SINT => ghci_format::R8G8B8A8_UINT,
        _ => ghci_format::R8G8B8A8_UNORM,
    };
    fmt_unpack::unpack_components(fmt_table::format_info(source), rgba8 as uN[128])
}

// The clear colour of attachment `index`.
//   has_table: GhciRenderPassDesc.clear_color_table_va is not 0;
//   table_entry: the entry of this attachment in that table;
//   color_clear_rgba: dword 5 of CMD_BEGIN_RENDER_PASS.
pub fn clear_color
    (format: u8, index: u3, has_table: bool, table_entry: u32[4], color_clear_rgba: u32) ->
    ClearColor {
    let info = fmt_table::format_info(format);
    let kind = inline_clear_kind(info);
    let zeros = u32[4]:[0, ...];
    if kind == InlineClear::NOT_COLOR {
        ClearColor { invalid: u1:1, rgba: zeros }
    } else if has_table {
        ClearColor { invalid: u1:0, rgba: table_entry }
    } else if index != u3:0 {
        ClearColor { invalid: u1:0, rgba: zeros }
    } else {
        match kind {
            InlineClear::RAW32 => ClearColor {
                invalid: u1:0, rgba: u32[4]:[color_clear_rgba, u32:0, u32:0, u32:0]
            },
            InlineClear::RGBA8 => ClearColor {
                invalid: u1:0, rgba: expand_rgba8(info, color_clear_rgba)
            },
            _ => ClearColor { invalid: u1:1, rgba: zeros },
        }
    }
}

// The cleared pixel.  A clear writes every component; the write mask of the
// pipeline does not apply (section 8.4).
pub fn clear_color_pixel(format: u8, color: ClearColor) -> PixelWrite {
    if color.invalid == u1:1 {
        fmt_pack::WRITE_NOTHING
    } else {
        fmt_pack::pack_color_once(format, color.rgba, u4:0xf)
    }
}

// CLEAR_DEPTH and CLEAR_STENCIL with depth_clear_value and
// stencil_clear_value[7:0].  A clear of one aspect of two writes this aspect
// only.  A clear of all aspects writes the whole element, with 0 in the padding
// of X8D24 and D32S8 (section 8.5.3, "Unused bits").
pub fn clear_depth_stencil_pixel
    (format: u8, clear_depth: bool, clear_stencil: bool, depth_clear_value: u32, stencil_clear_value: u32) ->
    PixelWrite {
    let stencil_mask = if clear_stencil { u8:0xff } else { u8:0 };
    let w = fmt_depth::pack_depth_stencil(
        format, depth_clear_value, stencil_clear_value as u8, clear_depth, stencil_mask);
    let info = fmt_table::format_info(format);
    let all = info.class == fmt_table::Class::DEPTH_STENCIL &&
        (clear_depth || !fmt_depth::has_depth(format)) &&
        (clear_stencil || !fmt_depth::has_stencil(format));
    if all { PixelWrite { mask: fmt_depth::element_mask(info.bytes), ..w } } else { w }
}

// GhciSamplerDescriptor.border_color_type (section 8.3).
pub const BORDER_TRANSPARENT_BLACK = u8:0;
pub const BORDER_OPAQUE_BLACK = u8:1;
pub const BORDER_OPAQUE_WHITE = u8:2;
pub const BORDER_CUSTOM_TABLE = u8:3;

// The other types raise INVALID_OP when a texture instruction uses the sampler.
pub fn border_type_valid(border_color_type: u8) -> bool { border_color_type <= BORDER_CUSTOM_TABLE }

// The value that replaces a texel outside the image, before the swizzle.
//   custom: the entry border_color_idx of the border colour table, {r, g, b, a}.
// The 1 has the numeric type of the format (section 12.9, "Border Colors").  A
// component that the format does not have is 0 or 1 as for a texel, and a depth
// format gives (D, 0, 0, 1).  Custom values are used as they are: not clamped,
// and linear for an sRGB format (section 8.3).  Types above 3 raise INVALID_OP;
// their value here is that of type 0.
pub fn border_texel(format: u8, stencil_aspect: u1, border_color_type: u8, custom: u32[4]) -> u32[4] {
    let info = fmt_table::format_info(format);
    let one = fmt_unpack::typed_one(fmt_unpack::texel_is_integer(format, stencil_aspect));
    let color = match border_color_type {
        BORDER_OPAQUE_BLACK => u32[4]:[u32:0, u32:0, u32:0, one],
        BORDER_OPAQUE_WHITE => u32[4]:[one, one, one, one],
        BORDER_CUSTOM_TABLE => custom,
        _ => u32[4]:[0, ...],
    };
    if info.class == fmt_table::Class::DEPTH_STENCIL {
        u32[4]:[color[0], u32:0, u32:0, one]
    } else {
        fmt_unpack::expand_missing(info, color)
    }
}

const ONE = fmt_num::F32_ONE;
const HALF = u32:0x3f00_0000;
const NO_ENTRY = u32[4]:[7, ...];

// Pixel of attachment 0 cleared with color_clear_rgba.
fn inline_pixel(format: u8, rgba: u32) -> uN[128] {
    let color = clear_color(format, u3:0, false, NO_ENTRY, rgba);
    assert_eq(color.invalid, u1:0);
    clear_color_pixel(format, color).data
}

#[test]
fn inline_clear_test() {
    let c = u32:0x80_ff_00_40;  // R 0x40, G 0, B 0xff, A 0x80.
    assert_eq(inline_pixel(u8:0x20, c), uN[128]:0x80ff_0040);
    assert_eq(inline_pixel(u8:0x28, c), uN[128]:0x8040_00ff);
    assert_eq(inline_pixel(u8:0x22, c), uN[128]:0x80ff_0040);
    assert_eq(inline_pixel(u8:0x23, c), uN[128]:0x80ff_0040);
    // 0x40 / 255 is 7.78 of 31 and 256.75 of 1023; 0x80 / 255 is 1.506 of 3.
    assert_eq(inline_pixel(u8:0x02, c), (u5:8 ++ u6:0 ++ u5:31) as uN[128]);
    assert_eq(inline_pixel(u8:0x04, c), (u2:2 ++ u10:1023 ++ u10:0 ++ u10:257) as uN[128]);
    // Integers: the low two bits of 0x80 are 0.
    assert_eq(inline_pixel(u8:0x05, c), (u2:0 ++ u10:255 ++ u10:0 ++ u10:0x40) as uN[128]);
    // The bytes are linear: 0x40 / 255 = 0.25098 encodes to 137.1.
    assert_eq(inline_pixel(u8:0x24, c), uN[128]:0x80ff_0089);
    assert_eq(inline_pixel(u8:0x10, c), uN[128]:0x40);
    // The example of section 8.4.
    assert_eq(inline_pixel(u8:0x24, u32:0x80), uN[128]:0xbc);
    // A SINT byte is an integer of 0..255 and not sign-extended.
    assert_eq(clear_color(u8:0x13, u3:0, false, NO_ENTRY, u32:0x80).rgba[0], u32:0x80);
    // Packed floats: 1.0, 0, 1.0; and 1.0 = 256 * 2^(16 - 24) three times.
    assert_eq(inline_pixel(u8:0x06, u32:0xff00ff), (u10:0x1e0 ++ u11:0 ++ u11:0x3c0) as uN[128]);
    assert_eq(inline_pixel(u8:0x07, u32:0xffffff), (u5:16 ++ u9:256 ++ u9:256 ++ u9:256) as uN[128]);
    // One component of 32 bits takes the bits.
    assert_eq(inline_pixel(u8:0x54, c), c as uN[128]);
    assert_eq(inline_pixel(u8:0x52, c), c as uN[128]);
}

#[test]
fn clear_table_test() {
    let entry = u32[4]:[HALF, ONE, 0, ONE];
    for (f, ()) in u32:0..u32:256 {
        let format = f as u8;
        let info = fmt_table::format_info(format);
        let inline = clear_color(format, u3:0, false, entry, u32:0);
        let table = clear_color(format, u3:0, true, entry, u32:0);
        let other = clear_color(format, u3:1, false, entry, !u32:0);
        if info.class == fmt_table::Class::COLOR {
            // R16*, RG16*, RGBA16*, RG32*, RGB32* and RGBA32* need the table.
            let table_only = (format >= u8:0x30 && format < u8:0x50) || format >= u8:0x58;
            assert_eq(inline.invalid, table_only as u1);
            assert_eq(table, ClearColor { invalid: u1:0, rgba: entry });
            assert_eq(other, ClearColor { invalid: u1:0, rgba: u32[4]:[0, ...] });
        } else {
            assert_eq((inline.invalid, table.invalid, other.invalid), (u1:1, u1:1, u1:1));
        }
    }(());
    let color = clear_color(u8:0x44, u3:3, true, entry, u32:0);
    assert_eq(clear_color_pixel(u8:0x44, color).data, uN[128]:0x3c00_0000_3c00_3800);
    let color = clear_color(u8:0x44, u3:0, false, entry, u32:0);
    assert_eq(clear_color_pixel(u8:0x44, color), fmt_pack::WRITE_NOTHING);
}

#[test]
fn clear_depth_stencil_test() {
    let w = clear_depth_stencil_pixel(u8:0x74, true, false, ONE, u32:0x1ff);
    assert_eq(w, PixelWrite { data: uN[128]:0xff_ffff, mask: uN[128]:0xff_ffff });
    let w = clear_depth_stencil_pixel(u8:0x74, false, true, ONE, u32:0x1a5);
    assert_eq(w, PixelWrite { data: uN[128]:0xa500_0000, mask: uN[128]:0xff00_0000 });
    let w = clear_depth_stencil_pixel(u8:0x75, true, true, HALF, u32:0xa5);
    // The three bytes above the stencil are cleared too, and stay with one aspect.
    assert_eq(w, PixelWrite { data: uN[128]:0xa5_3f00_0000, mask: !uN[128]:0 >> u32:64 });
    let w = clear_depth_stencil_pixel(u8:0x75, false, true, HALF, u32:0xa5);
    assert_eq(w, PixelWrite { data: uN[128]:0xa5_0000_0000, mask: uN[128]:0xff_0000_0000 });
    let w = clear_depth_stencil_pixel(u8:0x71, true, false, ONE, u32:0);
    assert_eq(w, PixelWrite { data: uN[128]:0xff_ffff, mask: uN[128]:0xffff_ffff });
    let w = clear_depth_stencil_pixel(u8:0x71, false, true, ONE, u32:0);
    assert_eq(w, fmt_pack::WRITE_NOTHING);
    let w = clear_depth_stencil_pixel(u8:0x20, true, true, ONE, u32:0);
    assert_eq(w, fmt_pack::WRITE_NOTHING);
    let w = clear_depth_stencil_pixel(u8:0x70, true, true, HALF, u32:0xa5);
    assert_eq(w, PixelWrite { data: uN[128]:0x8000, mask: uN[128]:0xffff });
}

#[test]
fn border_test() {
    let custom = u32[4]:[HALF, 2, 3, 4];
    let any = u32[4]:[9, ...];
    assert_eq(border_texel(u8:0x20, u1:0, u8:0, any), u32[4]:[0, 0, 0, 0]);
    assert_eq(border_texel(u8:0x20, u1:0, u8:1, any), u32[4]:[0, 0, 0, ONE]);
    assert_eq(border_texel(u8:0x20, u1:0, u8:2, any), u32[4]:[ONE, ONE, ONE, ONE]);
    assert_eq(border_texel(u8:0x20, u1:0, u8:3, custom), custom);
    // Integer 1.
    assert_eq(border_texel(u8:0x22, u1:0, u8:1, any), u32[4]:[0, 0, 0, 1]);
    assert_eq(border_texel(u8:0x6b, u1:0, u8:2, any), u32[4]:[1, 1, 1, 1]);
    // Components that the format does not have.
    assert_eq(border_texel(u8:0x10, u1:0, u8:0, any), u32[4]:[0, 0, 0, ONE]);
    assert_eq(border_texel(u8:0x18, u1:0, u8:2, any), u32[4]:[ONE, ONE, 0, ONE]);
    assert_eq(border_texel(u8:0x12, u1:0, u8:3, custom), u32[4]:[HALF, 0, 0, 1]);
    // Depth and stencil.
    assert_eq(border_texel(u8:0x74, u1:0, u8:2, any), u32[4]:[ONE, 0, 0, ONE]);
    assert_eq(border_texel(u8:0x74, u1:1, u8:2, any), u32[4]:[1, 0, 0, 1]);
    assert_eq((border_type_valid(u8:3), border_type_valid(u8:4)), (true, false));
    // A block format: BC4 has one component.
    assert_eq(border_texel(u8:0x88, u1:0, u8:2, any), u32[4]:[ONE, 0, 0, ONE]);
}
