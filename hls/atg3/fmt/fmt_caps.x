// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// The format words of CMD_QUERY_CAPS: FMT[id] (32 bits) and FMT2[id] (64 bits),
// computed from the build options (ghci-1.1.md section 3.2.5; atg3.md sections
// 2.3, 2.5, 5.1 and 5.7).
//
// Two steps.  fmt_table.x says which uses a format can have at all.  This file
// says which units of the build can serve them:
//
//   SAMPLED, UNIFORM_TEXEL_BUFFER   texture unit, with a path for the format
//   FILTER_LINEAR                   bilinear filter
//   COLOR_ATTACHMENT, BLEND         render backend, with its float blender and
//                                   packing path
//   DEPTH_STENCIL                   render backend, depth options
//   STORAGE_*                       shader unit: plain loads, stores, atomics
//   BLIT_*, TRANSFER_*              blitter
//   VERTEX_BUFFER                   vertex fetcher
//   SCANOUT                         display controller

import common.ghci_format;
import fmt.fmt_table;

type Class = fmt_table::Class;
type Kind = fmt_table::Kind;

// Build options, as they stand after the derivations of atg3.md section 2: a
// flag is the option of the same name.  FMT_ENABLE_FP16, FMT_ENABLE_FP32 and
// TU_ENABLE_FP_FILTER have no effect and so no flag.
pub struct FmtConfig {
    ghci_minor: u1,  // GHCI_MINOR: 1 with every baseline option of GHCI 1.1.
    // Units.
    has_su: u1,  // NSU != 0.
    has_vf: u1,
    has_tu: u1,
    has_rop: u1,
    has_disp: u1,
    has_blt: u1,
    // Texture unit.
    tu_ffilt: u1,  // TU_ENABLE_FFILT: the binary32 path.
    tu_bilinear: u1,
    tu_bc: u1,
    tu_etc2: u1,
    astc: u1,
    astc_hdr: u1,
    sampler_minmax: u1,
    sampler_ycbcr: u1,
    // Format families.
    fmt_srgb: u1,
    fmt_rgb565: u1,  // 0x01..0x03.
    fmt_depth16: u1,
    fmt_depth24_s8: u1,
    fmt_depth32f: u1,
    fmt_depth32f_s8: u1,  // 0x75, with fmt_depth32f and rop_stencil.
    fmt_stencil8: u1,  // 0x73, with rop_stencil.
    rop_stencil: u1,  // ROP_STENCIL.
    // Render backend.
    rop_fblend: u1,
    rop_pack: u1,
    // Baseline functions of GHCI 1.1.
    texel_buffer: u1,
    opt_storage_image: u1,
    // DC_FIXED_VGA: 32-bit pixels only.
    dc_fixed_vga: u1,
}

// Bits of the image half-words: OPTIMAL in FMT[8:0], LINEAR in FMT[17:9].
pub const SAMPLED = u9:1 << 0;
pub const FILTER_LINEAR = u9:1 << 1;
pub const COLOR_ATTACHMENT = u9:1 << 2;
pub const BLEND = u9:1 << 3;
pub const DEPTH_STENCIL = u9:1 << 4;
pub const STORAGE_IMAGE_ATOMIC = u9:1 << 5;
pub const BLIT_SRC = u9:1 << 6;
pub const BLIT_DST = u9:1 << 7;
pub const STORAGE_IMAGE = u9:1 << 8;

// FMT[21:18].
pub const UNIFORM_TEXEL_BUFFER = u4:1 << 0;
pub const STORAGE_TEXEL_BUFFER = u4:1 << 1;
pub const STORAGE_TEXEL_BUFFER_ATOMIC = u4:1 << 2;
pub const VERTEX_BUFFER = u4:1 << 3;

// Bits of the extended half-words: OPTIMAL in FMT2[43:32], LINEAR in
// FMT2[55:44].
pub const TRANSFER_SRC = u12:1 << 0;
pub const TRANSFER_DST = u12:1 << 1;
pub const SAMPLED_FILTER_MINMAX = u12:1 << 2;
pub const SAMPLED_DEPTH_COMPARE = u12:1 << 3;
pub const STORAGE_READ_WITHOUT_FORMAT = u12:1 << 4;
pub const STORAGE_WRITE_WITHOUT_FORMAT = u12:1 << 5;
pub const MIDPOINT_CHROMA_SAMPLES = u12:1 << 6;
pub const COSITED_CHROMA_SAMPLES = u12:1 << 7;
pub const SAMPLED_YCBCR_LINEAR = u12:1 << 8;
pub const DISJOINT = u12:1 << 9;

// First word of the FMT table (Word 16).
pub const FMT_FIRST_WORD = u32:32;

// CAP_ASTC, Word 4[8]: needs the binary32 path (atg3.md section 2.5) and is 0
// with GHCI_MINOR == 0.
pub fn cap_astc(c: FmtConfig) -> u1 { c.astc & c.tu_ffilt & c.has_tu & c.has_su & c.ghci_minor }

// CAP_ASTC_HDR, Word 18[15].
pub fn cap_astc_hdr(c: FmtConfig) -> u1 { c.astc_hdr & cap_astc(c) }

// CAP_SAMPLER_YCBCR, Word 18[17].
pub fn cap_sampler_ycbcr(c: FmtConfig) -> u1 {
    c.sampler_ycbcr & c.has_tu & c.has_su & c.ghci_minor
}

// CAP_SAMPLER_MINMAX, Word 18[16].
pub fn cap_sampler_minmax(c: FmtConfig) -> u1 {
    c.sampler_minmax & c.has_tu & c.has_su & c.ghci_minor
}

// FMT_COUNT, Word 17: 1 + the highest code of the families present, or the
// standard range (atg3.md section 5.1).
pub fn fmt_count(c: FmtConfig) -> u32 {
    if cap_sampler_ycbcr(c) == u1:1 {
        u32:214
    } else if cap_astc_hdr(c) == u1:1 {
        u32:206
    } else if cap_astc(c) == u1:1 {
        u32:188
    } else {
        u32:160
    }
}

// FMT2_FIRST_REG, Word 15[31:16]: even; 0 when there is no FMT2 table.
pub fn fmt2_first_word(c: FmtConfig) -> u32 {
    if c.ghci_minor == u1:1 { u32:32 + ((fmt_count(c) + u32:1) & !u32:1) } else { u32:0 }
}

// CAP_DWORDS, Word 1[31:16].
pub fn cap_dwords(c: FmtConfig) -> u32 {
    if c.ghci_minor == u1:1 {
        fmt2_first_word(c) + u32:2 * fmt_count(c)
    } else {
        FMT_FIRST_WORD + fmt_count(c)
    }
}

fn bit(b: bool) -> u1 { b as u1 }

fn in_range(format: u8, first: u8, last: u8) -> u1 { bit(format >= first && format <= last) }

// The build options that a family of formats needs in every unit.  Without them
// all image and scanout bits are 0 (atg3.md section 2.3).
fn family_enabled(c: FmtConfig, format: u8, info: fmt_table::FormatInfo) -> u1 {
    let srgb = if fmt_table::is_srgb(info) { c.fmt_srgb } else { u1:1 };
    let family = match info.class {
        Class::COLOR => match format {
            // HAS_FMT_RGB565 stands for all three packed 16-bit formats.
            ghci_format::B4G4R4A4_UNORM_P16 | ghci_format::R5G6B5_UNORM_P16 |
            ghci_format::A1R5G5B5_UNORM_P16 => c.fmt_rgb565,
            _ => u1:1,
        },
        Class::DEPTH_STENCIL => match format {
            ghci_format::D16_UNORM => c.fmt_depth16,
            ghci_format::X8D24_UNORM_P32 | ghci_format::D24_UNORM_S8_UINT => c.fmt_depth24_s8,
            // GHCI 1.1 added 0x73 and 0x75, each with an option of its own.
            ghci_format::S8_UINT => c.fmt_stencil8 & c.rop_stencil & c.ghci_minor,
            ghci_format::D32_SFLOAT => c.fmt_depth32f,
            _ => c.fmt_depth32f_s8 & c.fmt_depth32f & c.rop_stencil & c.ghci_minor,
        },
        Class::BLOCK => if format < ghci_format::ETC2_R8G8B8_UNORM_BLK {
            c.tu_bc & c.tu_ffilt
        } else if format < ghci_format::ASTC_LDR_FIRST {
            c.tu_etc2 & c.tu_ffilt
        } else if format <= ghci_format::ASTC_LDR_LAST {
            cap_astc(c)
        } else {
            cap_astc_hdr(c)
        },
        Class::YCBCR => cap_sampler_ycbcr(c),
        _ => u1:0,
    };
    srgb & family
}

// The rest of this file follows atg3.md section 5.7, "Capability Bits by
// Configuration": first the bits that this device never sets.

fn is_norm16(info: fmt_table::FormatInfo) -> bool {
    let r = info.rgba[0];
    info.class == Class::COLOR && r.width == u6:16 && (r.kind == Kind::UNORM || r.kind == Kind::SNORM)
}

fn never_sampled(format: u8, info: fmt_table::FormatInfo) -> bool {
    format == ghci_format::S8_UINT || is_norm16(info)
}

fn never_color(format: u8, info: fmt_table::FormatInfo) -> bool {
    format == ghci_format::B4G4R4A4_UNORM_P16 || format == ghci_format::B10G11R11_UFLOAT_P32 ||
    is_norm16(info)
}

// Without the binary32 filter path only the formats of the 8-bit path can be
// read; that includes neither RGB565 nor depth.
fn texture_reads(c: FmtConfig, format: u8, info: fmt_table::FormatInfo) -> u1 {
    let on_8bit_path = match format {
        ghci_format::R8_UNORM | ghci_format::R8G8_UNORM | ghci_format::R8G8B8A8_UNORM |
        ghci_format::B8G8R8A8_UNORM => true,
        _ => info.class == Class::YCBCR,
    };
    c.has_tu & c.has_su & (c.tu_ffilt | bit(on_8bit_path)) & bit(!never_sampled(format, info)) &
    family_enabled(c, format, info)
}

// The path of the render backend that a format needs, blended or not.
fn color_attachment(c: FmtConfig, format: u8, info: fmt_table::FormatInfo) -> u1 {
    let path = match format {
        ghci_format::A2B10G10R10_UNORM_P32 | ghci_format::R8G8B8A8_SRGB |
        ghci_format::B8G8R8A8_SRGB | ghci_format::R16_SFLOAT | ghci_format::R16G16_SFLOAT |
        ghci_format::R16G16B16A16_SFLOAT => c.rop_fblend,
        _ => if fmt_table::is_integer(info) || info.rgba[0].width == u6:32 { c.rop_pack } else { u1:1 },
    };
    c.has_rop & c.has_su & path & bit(!never_color(format, info)) & family_enabled(c, format, info)
}

fn select(b: u1, flag: u9) -> u9 { if b == u1:1 { flag } else { u9:0 } }

fn select4(b: u1, flag: u4) -> u4 { if b == u1:1 { flag } else { u4:0 } }

fn select12(b: u1, flag: u12) -> u12 { if b == u1:1 { flag } else { u12:0 } }

// FMT[id].  A code at or above FMT_COUNT has no word; its value here is 0.
//
// Attachments, storage images and scanout buffers are always linear, and an
// image that the driver calls optimal may be linear too, so LINEAR has every
// bit of OPTIMAL (section 3.2.5, "LINEAR >= OPTIMAL").
pub fn fmt_word(c: FmtConfig, format: u8) -> u32 {
    let info = fmt_table::format_info(format);
    let uses = fmt_table::table_uses(format);
    let family = family_enabled(c, format, info);

    let sampled = uses.sampled & texture_reads(c, format, info);
    let color = uses.color & color_attachment(c, format, info);
    let blend = uses.blend & bit(info.rgba[0].width != u6:32);
    // The table filters Y'CbCr formats, but they have a bit of their own for it.
    let filter = uses.filter_linear & c.tu_bilinear & bit(info.class != Class::YCBCR);
    let stencil_ok = if info.stencil.kind == Kind::ABSENT { u1:1 } else { c.rop_stencil };
    // The blitter follows the table, whatever the texture unit and the render
    // backend can do (ghci-1.1.md section 7.3, "Blit Conversion").
    let blit = c.has_blt & bit(info.class == Class::COLOR) & family;

    let common = select(sampled, SAMPLED) |
        select(sampled & filter, FILTER_LINEAR) |
        select(color, COLOR_ATTACHMENT) | select(color & blend, BLEND) |
        select(uses.depth_stencil & c.has_rop & c.has_su & stencil_ok & family, DEPTH_STENCIL) |
        select(blit & uses.sampled & bit(!never_sampled(format, info)), BLIT_SRC) |
        select(blit & uses.color & bit(!never_color(format, info)), BLIT_DST);
    // The shader unit moves the bits of an element, so no family option counts.
    let storage = select(uses.storage & c.has_su, STORAGE_IMAGE) |
        select(uses.storage_atomic & c.has_su, STORAGE_IMAGE_ATOMIC);
    let optimal_storage = if (c.opt_storage_image & c.ghci_minor) == u1:1 { storage } else { u9:0 };

    let optimal = common | optimal_storage;
    let linear = common | storage;

    let buffer = select4(
        sampled & uses.uniform_texel & c.texel_buffer & c.ghci_minor, UNIFORM_TEXEL_BUFFER) |
        select4(uses.storage & c.has_su, STORAGE_TEXEL_BUFFER) |
        select4(uses.storage_atomic & c.has_su, STORAGE_TEXEL_BUFFER_ATOMIC) |
        select4(uses.vertex & c.has_vf & c.has_su, VERTEX_BUFFER);

    let scanout = uses.scanout & c.has_disp & family &
        !(c.dc_fixed_vga & bit(format == ghci_format::R5G6B5_UNORM_P16));

    let word = u9:0 ++ scanout ++ buffer ++ linear ++ optimal;
    if format as u32 < fmt_count(c) { word } else { u32:0 }
}

// The extended bits of one tiling, from its 9 bits of FMT.
fn extended_image_bits(c: FmtConfig, format: u8, image: u9) -> u12 {
    let info = fmt_table::format_info(format);
    let sampled = bit(image & SAMPLED != u9:0);
    let linear = bit(image & FILTER_LINEAR != u9:0);
    let storage = bit(image & STORAGE_IMAGE != u9:0);
    let ycbcr = bit(info.class == Class::YCBCR) & sampled;
    let transfer = c.has_blt & bit(image != u9:0);
    select12(transfer, TRANSFER_SRC | TRANSFER_DST) |
    select12(linear & cap_sampler_minmax(c), SAMPLED_FILTER_MINMAX) |
    select12(sampled & bit(info.depth.kind != Kind::ABSENT), SAMPLED_DEPTH_COMPARE) |
    select12(storage, STORAGE_READ_WITHOUT_FORMAT | STORAGE_WRITE_WITHOUT_FORMAT) |
    select12(ycbcr, MIDPOINT_CHROMA_SAMPLES | COSITED_CHROMA_SAMPLES | SAMPLED_YCBCR_LINEAR) |
    select12(ycbcr & bit(info.planes > u2:1), DISJOINT)
}

// FMT2[id], 0 when the build has no FMT2 table.
pub fn fmt2_word(c: FmtConfig, format: u8) -> u64 {
    let word = fmt_word(c, format);
    let optimal = extended_image_bits(c, format, word[0:9]);
    let linear = extended_image_bits(c, format, word[9:18]);
    let storage_buffer = word[19:20];
    let buffer = u2:0 ++ storage_buffer ++ storage_buffer;
    if c.ghci_minor == u1:1 { u4:0 ++ buffer ++ linear ++ optimal ++ word } else { u64:0 }
}

// Dword `index` of the capability block, for the indices of the two format
// tables and the padding between them.  0 for all other indices.
pub fn format_table_dword(c: FmtConfig, index: u32) -> u32 {
    let count = fmt_count(c);
    let second = fmt2_first_word(c);
    let in_first = index >= FMT_FIRST_WORD && index < FMT_FIRST_WORD + count;
    let in_second = c.ghci_minor == u1:1 && index >= second && index < cap_dwords(c);
    let offset = index - second;
    if in_first {
        fmt_word(c, (index - FMT_FIRST_WORD) as u8)
    } else if in_second {
        let word = fmt2_word(c, offset[1:9]);
        if offset[0:1] == u1:1 { word[32:64] } else { word[0:32] }
    } else {
        u32:0
    }
}

// Every option on.
pub const FULL = FmtConfig {
    ghci_minor: u1:1, has_su: u1:1, has_vf: u1:1, has_tu: u1:1, has_rop: u1:1, has_disp: u1:1,
    has_blt: u1:1, tu_ffilt: u1:1, tu_bilinear: u1:1, tu_bc: u1:1, tu_etc2: u1:1,
    astc: u1:1, astc_hdr: u1:1, sampler_minmax: u1:1, sampler_ycbcr: u1:1, fmt_srgb: u1:1, fmt_rgb565: u1:1, fmt_depth16: u1:1, fmt_depth24_s8: u1:1,
    fmt_depth32f: u1:1, fmt_depth32f_s8: u1:1, fmt_stencil8: u1:1, rop_stencil: u1:1, rop_fblend: u1:1, rop_pack: u1:1, texel_buffer: u1:1,
    opt_storage_image: u1:1, dc_fixed_vga: u1:0,
};

// The defaults of atg3.md section 2 with GHCI_MINOR = 0.
pub const DEFAULTS = FmtConfig {
    ghci_minor: u1:0, has_su: u1:1, has_vf: u1:1, has_tu: u1:1, has_rop: u1:1, has_disp: u1:1,
    has_blt: u1:1, tu_ffilt: u1:0, tu_bilinear: u1:1, tu_bc: u1:0, tu_etc2: u1:0,
    astc: u1:0, astc_hdr: u1:0, sampler_minmax: u1:0, sampler_ycbcr: u1:0, fmt_srgb: u1:1, fmt_rgb565: u1:1, fmt_depth16: u1:1, fmt_depth24_s8: u1:1,
    fmt_depth32f: u1:0, fmt_depth32f_s8: u1:0, fmt_stencil8: u1:0, rop_stencil: u1:0, rop_fblend: u1:1, rop_pack: u1:1, texel_buffer: u1:0,
    opt_storage_image: u1:0, dc_fixed_vga: u1:0,
};

const NONE = zero!<FmtConfig>();

// Rules of section 3.2.5 that hold for every build.
fn check_invariants(c: FmtConfig) {
    for (f, ()) in u32:0..u32:256 {
        let format = f as u8;
        let word = fmt_word(c, format);
        let word2 = fmt2_word(c, format);
        let info = fmt_table::format_info(format);
        // LINEAR >= OPTIMAL, in both words.
        assert_eq(word[0:9] & !word[9:18], u9:0);
        assert_eq(word2[32:44] & !word2[44:56], u12:0);
        // The low half mirrors FMT; reserved bits are 0.
        assert_eq(word2[0:32], if c.ghci_minor == u1:1 { word } else { u32:0 });
        assert_eq(word[23:32], u9:0);
        assert_eq((word2[42:44], word2[54:56], word2[58:64]), (u2:0, u2:0, u6:0));
        // Codes without a format, and codes past the end.
        if info.class == Class::UNDEFINED || f >= fmt_count(c) { assert_eq(word, u32:0); } else {};
        // Storage needs elements of 4, 8 or 16 bytes.
        let storage = (word[17:18], word[19:20]);
        if storage != (u1:0, u1:0) {
            assert_eq(fmt_table::storage_size_ok(info), true);
        } else {
        };
        // GHCI 1.0 has neither OPTIMAL storage images nor typed texel buffers.
        if c.ghci_minor == u1:0 {
            assert_eq((word[5:6], word[8:9], word[18:19]), (u1:0, u1:0, u1:0));
        } else {
        };
        // Integers are never filtered, and blending needs an attachment.
        assert_eq(word[1:2] == u1:1 && fmt_table::is_integer(info), false);
        assert_eq(word[3:4] & !word[2:3], u1:0);
        assert_eq(word[1:2] & !word[0:1], u1:0);
        // 12-byte formats: vertex buffer only.
        if info.bytes == u5:12 {
            assert_eq(word & !(u32:1 << u32:21), u32:0);
        } else {
        };
    }(())
}

// The configurations of the tests: FULL and DEFAULTS, each with one option
// changed.
fn with_option_flipped(c: FmtConfig, i: u32) -> FmtConfig {
    match i {
        u32:0 => c,
        u32:1 => FmtConfig { ghci_minor: !c.ghci_minor, ..c },
        u32:2 => FmtConfig { has_su: !c.has_su, ..c },
        u32:3 => FmtConfig { has_vf: !c.has_vf, ..c },
        u32:4 => FmtConfig { has_tu: !c.has_tu, ..c },
        u32:5 => FmtConfig { has_rop: !c.has_rop, ..c },
        u32:6 => FmtConfig { has_disp: !c.has_disp, ..c },
        u32:7 => FmtConfig { has_blt: !c.has_blt, ..c },
        u32:8 => FmtConfig { tu_ffilt: !c.tu_ffilt, ..c },
        u32:9 => FmtConfig { tu_bilinear: !c.tu_bilinear, ..c },
        u32:10 => FmtConfig { sampler_ycbcr: !c.sampler_ycbcr, ..c },
        u32:11 => FmtConfig { astc_hdr: !c.astc_hdr, ..c },
        u32:12 => FmtConfig { astc: !c.astc, ..c },
        u32:13 => FmtConfig { rop_pack: !c.rop_pack, ..c },
        u32:14 => FmtConfig { rop_fblend: !c.rop_fblend, ..c },
        u32:15 => FmtConfig { fmt_depth32f_s8: !c.fmt_depth32f_s8, ..c },
        u32:16 => FmtConfig { fmt_stencil8: !c.fmt_stencil8, ..c },
        _ => FmtConfig { opt_storage_image: !c.opt_storage_image, ..c },
    }
}

#[test]
fn invariants_test() {
    check_invariants(NONE);
    for (i, ()) in u32:0..u32:18 {
        check_invariants(with_option_flipped(FULL, i));
        check_invariants(with_option_flipped(DEFAULTS, i));
    }(());
}

#[test]
fn size_test() {
    // atg3.md section 5.1: FMT_COUNT 214, 206, 188, 160 and CAP_DWORDS 674, 650,
    // 596, 512, or 192 with GHCI_MINOR == 0.
    assert_eq((fmt_count(FULL), fmt2_first_word(FULL), cap_dwords(FULL)), (u32:214, u32:246, u32:674));
    let c = FmtConfig { sampler_ycbcr: u1:0, ..FULL };
    assert_eq((fmt_count(c), cap_dwords(c)), (u32:206, u32:650));
    let c = FmtConfig { astc_hdr: u1:0, ..c };
    assert_eq((fmt_count(c), cap_dwords(c)), (u32:188, u32:596));
    let c = FmtConfig { astc: u1:0, ..c };
    assert_eq((fmt_count(c), fmt2_first_word(c), cap_dwords(c)), (u32:160, u32:192, u32:512));
    let c = FmtConfig { ghci_minor: u1:0, ..FULL };
    assert_eq((fmt_count(c), fmt2_first_word(c), cap_dwords(c)), (u32:160, u32:0, u32:192));
    // ASTC needs the binary32 path; HDR needs ASTC.
    let c = FmtConfig { tu_ffilt: u1:0, sampler_ycbcr: u1:0, ..FULL };
    assert_eq(fmt_count(c), u32:160);
    let c = FmtConfig { astc: u1:0, sampler_ycbcr: u1:0, ..FULL };
    assert_eq(fmt_count(c), u32:160);
}

#[test]
fn unit_presence_test() {
    // No unit, no bit.
    for (f, ()) in u32:0..u32:256 {
        assert_eq(fmt_word(NONE, f as u8), u32:0);
    }(());
    // Blitter and display only: no 3D bits.  RGBA8 can be blitted and scanned
    // out.
    let c = FmtConfig { has_blt: u1:1, has_disp: u1:1, ghci_minor: u1:1, ..NONE };
    let blit = (BLIT_SRC | BLIT_DST) as u32;
    assert_eq(fmt_word(c, u8:0x20), blit | (blit << u32:9) | (u32:1 << u32:22));
    let ext = (TRANSFER_SRC | TRANSFER_DST) as u32;
    assert_eq(fmt2_word(c, u8:0x20)[32:64], ext | (ext << u32:12));
    // TRANSFER needs the blitter.
    let c = FmtConfig { has_blt: u1:0, ..FULL };
    assert_eq(fmt2_word(c, u8:0x20)[32:34], u2:0);
    assert_eq(fmt_word(c, u8:0x20)[6:8], u2:0);
}

// The OPTIMAL half of FMT[id].
fn optimal(c: FmtConfig, format: u8) -> u9 { fmt_word(c, format)[0:9] }

const DRAW = COLOR_ATTACHMENT | BLEND;
const TEX = SAMPLED | FILTER_LINEAR;
const BLIT = BLIT_SRC | BLIT_DST;

// "Never set", with every option on.
#[test]
fn never_set_test() {
    assert_eq(optimal(FULL, u8:0x01) & (DRAW | TEX), TEX);
    assert_eq(optimal(FULL, u8:0x06) & (DRAW | TEX), TEX);
    // 16-bit UNORM and SNORM: vertex buffers only, and no transfer.
    let formats = u8[6]:[0x30, 0x31, 0x38, 0x39, 0x40, 0x41];
    for (i, ()) in u32:0..u32:6 {
        assert_eq(fmt2_word(FULL, formats[i]), u64:1 << u32:21);
    }(());
    assert_eq(optimal(FULL, u8:0x54) & DRAW, COLOR_ATTACHMENT);
    assert_eq(optimal(FULL, u8:0x5c) & DRAW, COLOR_ATTACHMENT);
    assert_eq(optimal(FULL, u8:0x6c) & DRAW, COLOR_ATTACHMENT);
    assert_eq(optimal(FULL, u8:0x73), DEPTH_STENCIL);
    for (f, ()) in u32:0xd6..u32:0x100 {
        assert_eq(fmt2_word(FULL, f as u8), u64:0);
    }(());
}

#[test]
fn sampled_test() {
    // Without the binary32 path exactly 0x10, 0x18, 0x20, 0x28 and Y'CbCr.
    let c = FmtConfig { tu_ffilt: u1:0, ..FULL };
    for (f, ()) in u32:0..u32:256 {
        let ycbcr = f >= u32:0xd0 && f <= u32:0xd5;
        let expected = f == u32:0x10 || f == u32:0x18 || f == u32:0x20 || f == u32:0x28 || ycbcr;
        assert_eq(optimal(c, f as u8) & SAMPLED != u9:0, expected);
        // The bilinear bit follows, but for Y'CbCr.
        assert_eq(optimal(c, f as u8) & FILTER_LINEAR != u9:0, expected && !ycbcr);
        // FILTER_LINEAR with all options: SAMPLED, not integer, 0x75 or Y'CbCr.
        let info = fmt_table::format_info(f as u8);
        let sampled = optimal(FULL, f as u8) & SAMPLED != u9:0;
        let filtered = sampled && !fmt_table::is_integer(info) && f != u32:0x75 && !ycbcr;
        assert_eq(optimal(FULL, f as u8) & FILTER_LINEAR != u9:0, filtered);
        // And none without TU_BILINEAR.
        let c = FmtConfig { tu_bilinear: u1:0, ..FULL };
        assert_eq(optimal(c, f as u8) & FILTER_LINEAR, u9:0);
        assert_eq(optimal(c, f as u8) & SAMPLED != u9:0, sampled);
    }(());
}

#[test]
fn color_test() {
    let no_fblend = FmtConfig { rop_fblend: u1:0, ..FULL };
    let no_pack = FmtConfig { rop_pack: u1:0, ..FULL };
    let formats = u8[6]:[0x04, 0x24, 0x2c, 0x34, 0x3c, 0x44];
    for (i, ()) in u32:0..u32:6 {
        assert_eq(optimal(no_fblend, formats[i]) & DRAW, u9:0);
        assert_eq(optimal(no_pack, formats[i]) & DRAW, DRAW);
    }(());
    let formats = u8[8]:[0x05, 0x12, 0x23, 0x3a, 0x52, 0x54, 0x5c, 0x6c];
    for (i, ()) in u32:0..u32:8 {
        assert_eq(optimal(no_fblend, formats[i]) & DRAW, COLOR_ATTACHMENT);
        assert_eq(optimal(no_pack, formats[i]) & DRAW, u9:0);
    }(());
    // The 8-bit path needs neither.
    let none = FmtConfig { rop_pack: u1:0, ..no_fblend };
    let formats = u8[6]:[0x02, 0x03, 0x10, 0x18, 0x20, 0x28];
    for (i, ()) in u32:0..u32:6 {
        assert_eq(optimal(none, formats[i]) & DRAW, DRAW);
    }(());
    // BLIT_* do not depend on the paths.
    let none = FmtConfig { tu_ffilt: u1:0, ..none };
    for (f, ()) in u32:0..u32:0x80 {
        assert_eq(optimal(none, f as u8) & BLIT, optimal(FULL, f as u8) & BLIT);
    }(());
    assert_eq(optimal(none, u8:0x44) & BLIT, BLIT);
    assert_eq(optimal(none, u8:0x07) & BLIT, BLIT_SRC);
    assert_eq(optimal(FULL, u8:0x74) & BLIT, u9:0);
    assert_eq(optimal(FULL, u8:0x8e) & BLIT, u9:0);
}

#[test]
fn family_test() {
    // Depth and stencil options.
    assert_eq(optimal(DEFAULTS, u8:0x70) & DEPTH_STENCIL, DEPTH_STENCIL);
    assert_eq(optimal(DEFAULTS, u8:0x71) & DEPTH_STENCIL, DEPTH_STENCIL);
    assert_eq(fmt_word(DEFAULTS, u8:0x72), u32:0);
    assert_eq(fmt_word(DEFAULTS, u8:0x73), u32:0);
    assert_eq(fmt_word(DEFAULTS, u8:0x74), u32:0);
    let c = FmtConfig { rop_stencil: u1:0, ..FULL };
    assert_eq(optimal(c, u8:0x74), TEX);
    assert_eq(optimal(FULL, u8:0x74), TEX | DEPTH_STENCIL);
    assert_eq(optimal(FULL, u8:0x75), SAMPLED | DEPTH_STENCIL);
    assert_eq(fmt_word(c, u8:0x75), u32:0);
    // 0x73 and 0x75 have an option each; 0x75 needs binary32 depth as well.
    let c = FmtConfig { fmt_stencil8: u1:0, ..FULL };
    assert_eq((fmt_word(c, u8:0x73), fmt2_word(c, u8:0x73)), (u32:0, u64:0));
    assert_eq(fmt_word(c, u8:0x75), fmt_word(FULL, u8:0x75));
    let c = FmtConfig { fmt_depth32f_s8: u1:0, ..FULL };
    assert_eq((fmt_word(c, u8:0x75), fmt2_word(c, u8:0x75)), (u32:0, u64:0));
    assert_eq(fmt_word(c, u8:0x73), fmt_word(FULL, u8:0x73));
    assert_eq(fmt_word(c, u8:0x72), fmt_word(FULL, u8:0x72));
    let c = FmtConfig { fmt_depth32f: u1:0, ..FULL };
    assert_eq(fmt_word(c, u8:0x75), u32:0);
    // sRGB off: every bit, compressed formats and scanout included.
    let c = FmtConfig { fmt_srgb: u1:0, ..FULL };
    for (f, ()) in u32:0..u32:256 {
        let srgb = fmt_table::is_srgb(fmt_table::format_info(f as u8));
        assert_eq(fmt_word(c, f as u8), if srgb { u32:0 } else { fmt_word(FULL, f as u8) });
    }(());
    let c = FmtConfig { fmt_rgb565: u1:0, ..FULL };
    assert_eq(map(u8[3]:[1, 2, 3], |f| fmt_word(c, f)), u32[3]:[0, 0, 0]);
    assert_eq(fmt_word(c, u8:0x04), fmt_word(FULL, u8:0x04));
    // The fixed VGA mode scans out 32-bit pixels only.
    let c = FmtConfig { dc_fixed_vga: u1:1, ..FULL };
    assert_eq((fmt_word(c, u8:0x02)[22:23], fmt_word(c, u8:0x28)[22:23]), (u1:0, u1:1));
    // GHCI 1.0: no OPTIMAL storage image; the linear one and the buffer stay.
    let c = FmtConfig { ghci_minor: u1:0, ..FULL };
    let word = fmt_word(c, u8:0x52);
    assert_eq((word[8:9], word[17:18], word[19:20]), (u1:0, u1:1, u1:1));
    // 0x73 and 0x75 came with GHCI 1.1.
    assert_eq((fmt_word(c, u8:0x73), fmt_word(c, u8:0x75)), (u32:0, u32:0));
}

#[test]
fn fmt2_test() {
    // Depth comparison on every sampled format with depth, and not on S8.
    let formats = u8[6]:[0x70, 0x71, 0x72, 0x73, 0x74, 0x75];
    assert_eq(map(formats, |f: u8| -> u1 { fmt2_word(FULL, f)[35:36] }), u1[6]:[1, 1, 1, 0, 1, 1]);
    // Y'CbCr: both chroma positions, linear chroma; disjoint only with planes.
    let formats = u8[4]:[0xd0, 0xd1, 0xd2, 0xd5];
    assert_eq(
        map(formats, |f: u8| -> u4 { fmt2_word(FULL, f)[38:42] }),
        u4[4]:[0b0111, 0b0111, 0b1111, 0b1111]);
    assert_eq(fmt_word(FULL, u8:0xd3)[0:1], u1:1);
    let c = FmtConfig { sampler_ycbcr: u1:0, ..FULL };
    assert_eq(fmt2_word(c, u8:0xd3), u64:0);
    // Storage without format, and the buffer copy of it.
    assert_eq(fmt2_word(FULL, u8:0x52)[36:38], u2:3);
    assert_eq(fmt2_word(FULL, u8:0x52)[56:60], u4:3);
    assert_eq(fmt2_word(FULL, u8:0x24)[56:60], u4:0);
    // MINMAX.
    let c = FmtConfig { sampler_minmax: u1:0, ..FULL };
    assert_eq((fmt2_word(FULL, u8:0x20)[34:35], fmt2_word(c, u8:0x20)[34:35]), (u1:1, u1:0));
}

#[test]
fn table_dword_test() {
    assert_eq(format_table_dword(FULL, u32:31), u32:0);
    assert_eq(format_table_dword(FULL, u32:32 + u32:0x20), fmt_word(FULL, u8:0x20));
    let word = fmt2_word(FULL, u8:0x74);
    assert_eq(format_table_dword(FULL, u32:246 + u32:2 * u32:0x74), word[0:32]);
    assert_eq(format_table_dword(FULL, u32:247 + u32:2 * u32:0x74), word[32:64]);
    assert_eq(format_table_dword(FULL, u32:673), fmt2_word(FULL, u8:0xd5)[32:64]);
    assert_eq(format_table_dword(FULL, u32:674), u32:0);
    assert_eq(format_table_dword(DEFAULTS, u32:192), u32:0);
}

// The Vulkan 1.3 mandatory set of section 8.5.1, one entry for each code:
// OPTIMAL bits, then BUFFER bits.  BLIT_SRC and BLIT_DST of that table are
// satisfied by SAMPLED and COLOR_ATTACHMENT.
struct Mandatory { image: u9, buffer: u4, depth_compare: u1 }

const S = SAMPLED;
const SL = SAMPLED | FILTER_LINEAR;
const SC = SAMPLED | COLOR_ATTACHMENT;
const SLCB = SAMPLED | FILTER_LINEAR | COLOR_ATTACHMENT | BLEND;
const U = UNIFORM_TEXEL_BUFFER;
const V = VERTEX_BUFFER;
const T = STORAGE_TEXEL_BUFFER;

fn need(image: u9, buffer: u4) -> Mandatory { Mandatory { image, buffer, depth_compare: u1:0 } }

fn mandatory(format: u8) -> Mandatory {
    match format {
        u8:0x01 | u8:0x07 => need(SL, u4:0),
        u8:0x02 | u8:0x03 => need(SLCB, u4:0),
        u8:0x04 => need(SLCB, U | V),
        u8:0x05 => need(SC, U),
        u8:0x06 => need(SL, U),
        u8:0x10 | u8:0x18 | u8:0x28 | u8:0x34 | u8:0x3c => need(SLCB, U | V),
        u8:0x11 | u8:0x19 => need(SL, U | V),
        u8:0x12 | u8:0x13 | u8:0x1a | u8:0x1b | u8:0x32 | u8:0x33 | u8:0x3a | u8:0x3b =>
            need(SC, U | V),
        u8:0x20 | u8:0x44 => need(SLCB | STORAGE_IMAGE, U | T | V),
        u8:0x21 => need(SL | STORAGE_IMAGE, U | T | V),
        u8:0x22 | u8:0x23 | u8:0x42 | u8:0x43 | u8:0x54 | u8:0x5a | u8:0x5b | u8:0x5c | u8:0x6a |
        u8:0x6b | u8:0x6c => need(SC | STORAGE_IMAGE, U | T | V),
        u8:0x24 | u8:0x2c => need(SLCB, u4:0),
        u8:0x30 | u8:0x31 | u8:0x38 | u8:0x39 | u8:0x40 | u8:0x41 | u8:0x62 | u8:0x63 | u8:0x64 =>
            need(u9:0, V),
        u8:0x52 | u8:0x53 => need(
            SC | STORAGE_IMAGE | STORAGE_IMAGE_ATOMIC, U | T | STORAGE_TEXEL_BUFFER_ATOMIC | V),
        // Both of the "at least one of" pairs, since every option is on.
        u8:0x70 | u8:0x71 | u8:0x72 | u8:0x74 | u8:0x75 => Mandatory {
            image: S | DEPTH_STENCIL, buffer: u4:0, depth_compare: u1:1
        },
        _ => need(u9:0, u4:0),
    }
}

#[test]
fn vulkan13_mandatory_test() {
    for (f, ()) in u32:0..u32:256 {
        let format = f as u8;
        let m = mandatory(format);
        let word = fmt2_word(FULL, format);
        assert_eq(m.image & !word[0:9], u9:0);
        assert_eq(m.buffer & !word[18:22], u4:0);
        assert_eq(m.depth_compare & !word[35:36], u1:0);
        // Every listed OPTIMAL format has both transfer bits.
        assert_eq(m.image != u9:0 && word[32:34] != u2:3, false);
        // The compressed families.
        if f >= u32:0x80 && fmt_table::format_info(format).class == Class::BLOCK {
            assert_eq(word[0:2], u2:3);
        } else {
        };
    }(());
}
