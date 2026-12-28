// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// The format table of ghci-1.1.md section 8.5.1: for every GhciFormat code the
// size of its element or block, the place, width and type of each component,
// the depth and stencil aspects, and the uses that the table permits.
//
// The table gives the most that a device may support.  What a build supports is
// a subset of it and is computed in fmt_caps.x.
//
// Every other file of this directory takes the layout of a pixel from here, so
// a position or a width exists once.

import common.ghci_format;

// Numeric type of a component.
pub enum Kind : u4 {
    ABSENT = 0,
    UNORM = 1,
    SNORM = 2,
    UINT = 3,
    SINT = 4,
    SFLOAT = 5,  // 16 or 32 bits, with a sign.
    UFLOAT = 6,  // 11 or 10 bits, no sign, 5 exponent bits.
    SRGB = 7,  // UNORM code under the IEC 61966-2-1 transfer function.
    SHARED = 8,  // Mantissa of E5B9G9R9; the exponent is in [31:27].
}

// A component of a pixel.  `pos` is its lowest bit in the element, the byte at
// the lowest address holding bits [7:0].  In a block-compressed format `kind`
// tells the type of the decoded component, and pos and width are 0.
pub struct Component { kind: Kind, pos: u7, width: u6 }

pub enum Class : u3 {
    UNDEFINED = 0,  // NONE, unassigned, reserved, vendor-defined, INVALID.
    COLOR = 1,  // One element for each texel, colour components.
    DEPTH_STENCIL = 2,
    BLOCK = 3,  // Block-compressed.
    YCBCR = 4,
}

pub struct FormatInfo {
    class: Class,
    // Bytes of one element, of one block, or of one 2x1 macropixel (4:2:2 in
    // one plane).  For the multi-planar formats, of one element of plane 0.
    bytes: u5,
    // Texels of an element or block, in x and y.  1x1 for plane 0 of the
    // multi-planar formats.
    block_width: u4,
    block_height: u4,
    rgba: Component[4],  // In the order R, G, B, A.
    depth: Component,
    stencil: Component,
    planes: u2,  // 1..3; 0 when undefined.
    // Bytes of an element of planes 1 and 2, and log2 of the chroma
    // subsampling of planes 1 and 2 in x and y.
    chroma_bytes: u2,
    chroma_shift_x: u1,
    chroma_shift_y: u1,
}

// Uses that the table of section 8.5.1 permits ("Sampled", "Color Attach
// (Blend)", "Depth/Stencil", "Buffer / Scanout"), its optional entries included.
// STORAGE stands for both the
// storage image and the storage texel buffer.
pub struct TableUses {
    sampled: u1,
    filter_linear: u1,
    color: u1,
    blend: u1,
    depth_stencil: u1,
    vertex: u1,
    uniform_texel: u1,
    storage: u1,
    storage_atomic: u1,
    scanout: u1,
}

const ABSENT = Component { kind: Kind::ABSENT, pos: u7:0, width: u6:0 };

const UNDEFINED = FormatInfo {
    class: Class::UNDEFINED,
    bytes: u5:0,
    block_width: u4:0,
    block_height: u4:0,
    rgba: Component[4]:[ABSENT, ...],
    depth: ABSENT,
    stencil: ABSENT,
    planes: u2:0,
    chroma_bytes: u2:0,
    chroma_shift_x: u1:0,
    chroma_shift_y: u1:0,
};

fn at(kind: Kind, pos: u7, width: u6) -> Component { Component { kind, pos, width } }

fn color(bytes: u5, rgba: Component[4]) -> FormatInfo {
    FormatInfo {
        class: Class::COLOR,
        bytes,
        block_width: u4:1,
        block_height: u4:1,
        planes: u2:1,
        rgba,
        ..UNDEFINED
    }
}

// An array format: `count` components of `width` bits in the order R, G, B, A
// from the lowest address.
fn array_of(kind: Kind, width: u6, count: u3) -> FormatInfo {
    let rgba = for (i, acc) in u32:0..u32:4 {
        // The transfer function does not apply to A (section 8.5.1, "sRGB").
        let k = if kind == Kind::SRGB && i == u32:3 { Kind::UNORM } else { kind };
        let pos = (width as u32 * i) as u7;
        if i < (count as u32) { update(acc, i, at(k, pos, width)) } else { acc }
    }(Component[4]:[ABSENT, ...]);
    color((width >> u32:3) as u5 * (count as u5), rgba)
}

fn bgra8(kind: Kind) -> FormatInfo {
    color(
        u5:4,
        Component[4]:[
            at(kind, u7:16, u6:8), at(kind, u7:8, u6:8), at(kind, u7:0, u6:8),
            at(Kind::UNORM, u7:24, u6:8),
        ])
}

fn a2b10g10r10(kind: Kind) -> FormatInfo {
    color(
        u5:4,
        Component[4]:[
            at(kind, u7:0, u6:10), at(kind, u7:10, u6:10), at(kind, u7:20, u6:10),
            at(kind, u7:30, u6:2),
        ])
}

fn depth_stencil(bytes: u5, depth: Component, stencil: Component) -> FormatInfo {
    FormatInfo {
        class: Class::DEPTH_STENCIL,
        bytes,
        block_width: u4:1,
        block_height: u4:1,
        planes: u2:1,
        depth,
        stencil,
        ..UNDEFINED
    }
}

// A block-compressed format whose decoded texel has `count` components.
fn block(width: u4, height: u4, bytes: u5, count: u3, kind: Kind) -> FormatInfo {
    let rgba = for (i, acc) in u32:0..u32:4 {
        let k = if kind == Kind::SRGB && i == u32:3 { Kind::UNORM } else { kind };
        if i < (count as u32) { update(acc, i, at(k, u7:0, u6:0)) } else { acc }
    }(Component[4]:[ABSENT, ...]);
    FormatInfo {
        class: Class::BLOCK,
        bytes,
        block_width: width,
        block_height: height,
        planes: u2:1,
        rgba,
        ..UNDEFINED
    }
}

fn block4x4(bytes: u5, count: u3, kind: Kind) -> FormatInfo {
    block(u4:4, u4:4, bytes, count, kind)
}

// ASTC block sizes in the order of the codes (section 8.5.1).
fn astc(size: u4, kind: Kind) -> FormatInfo {
    let (w, h) = match size {
        u4:0 => (u4:4, u4:4),
        u4:1 => (u4:5, u4:4),
        u4:2 => (u4:5, u4:5),
        u4:3 => (u4:6, u4:5),
        u4:4 => (u4:6, u4:6),
        u4:5 => (u4:8, u4:5),
        u4:6 => (u4:8, u4:6),
        u4:7 => (u4:8, u4:8),
        u4:8 => (u4:10, u4:5),
        u4:9 => (u4:10, u4:6),
        u4:10 => (u4:10, u4:8),
        u4:11 => (u4:10, u4:10),
        u4:12 => (u4:12, u4:10),
        _ => (u4:12, u4:12),
    };
    block(w, h, u5:16, u3:4, kind)
}

// 4:2:2 in one plane.  G is the first luma sample G0; G1 is 16 bits above it.
// R, G, B hold Cr, Y, Cb.
fn ycbcr_packed(r: u7, g: u7, b: u7) -> FormatInfo {
    FormatInfo {
        class: Class::YCBCR,
        bytes: u5:4,
        block_width: u4:2,
        block_height: u4:1,
        planes: u2:1,
        rgba: Component[4]:[
            at(Kind::UNORM, r, u6:8), at(Kind::UNORM, g, u6:8), at(Kind::UNORM, b, u6:8), ABSENT,
        ],
        chroma_shift_x: u1:1,
        ..UNDEFINED
    }
}

// Several planes.  The position of a component is inside an element of its own
// plane: G in plane 0; B then R in plane 1, or B in plane 1 and R in plane 2.
fn ycbcr_planar(planes: u2, shift_y: u1) -> FormatInfo {
    let interleaved = planes == u2:2;
    FormatInfo {
        class: Class::YCBCR,
        bytes: u5:1,
        block_width: u4:1,
        block_height: u4:1,
        planes,
        rgba: Component[4]:[
            at(Kind::UNORM, if interleaved { u7:8 } else { u7:0 }, u6:8),
            at(Kind::UNORM, u7:0, u6:8), at(Kind::UNORM, u7:0, u6:8), ABSENT,
        ],
        chroma_bytes: if interleaved { u2:2 } else { u2:1 },
        chroma_shift_x: u1:1,
        chroma_shift_y: shift_y,
        ..UNDEFINED
    }
}

// Components of an array format, by its code group.
fn array_format(format: u8) -> FormatInfo {
    let (width, count) = match format[3:8] {
        u5:2 => (u6:8, u3:1),
        u5:3 => (u6:8, u3:2),
        u5:4 => (u6:8, u3:4),
        u5:6 => (u6:16, u3:1),
        u5:7 => (u6:16, u3:2),
        u5:8 => (u6:16, u3:4),
        u5:10 => (u6:32, u3:1),
        u5:11 => (u6:32, u3:2),
        u5:12 => (u6:32, u3:3),
        u5:13 => (u6:32, u3:4),
        _ => (u6:0, u3:0),
    };
    let kind = match format[0:3] {
        u3:0 => Kind::UNORM,
        u3:1 => Kind::SNORM,
        u3:2 => Kind::UINT,
        u3:3 => Kind::SINT,
        u3:4 => if width == u6:8 { Kind::SRGB } else { Kind::SFLOAT },
        _ => Kind::ABSENT,
    };
    // Combinations that the table does not list: SRGB of one or two
    // components, and UNORM and SNORM of 32 bits.
    let listed = kind != Kind::ABSENT && count != u3:0 &&
        !(kind == Kind::SRGB && count != u3:4) &&
        !(width == u6:32 && (kind == Kind::UNORM || kind == Kind::SNORM));
    if listed { array_of(kind, width, count) } else { UNDEFINED }
}

pub fn format_info(format: u8) -> FormatInfo {
    match format {
        ghci_format::B4G4R4A4_UNORM_P16 => color(
            u5:2,
            Component[4]:[
                at(Kind::UNORM, u7:4, u6:4), at(Kind::UNORM, u7:8, u6:4),
                at(Kind::UNORM, u7:12, u6:4), at(Kind::UNORM, u7:0, u6:4),
            ]),
        ghci_format::R5G6B5_UNORM_P16 => color(
            u5:2,
            Component[4]:[
                at(Kind::UNORM, u7:11, u6:5), at(Kind::UNORM, u7:5, u6:6),
                at(Kind::UNORM, u7:0, u6:5), ABSENT,
            ]),
        ghci_format::A1R5G5B5_UNORM_P16 => color(
            u5:2,
            Component[4]:[
                at(Kind::UNORM, u7:10, u6:5), at(Kind::UNORM, u7:5, u6:5),
                at(Kind::UNORM, u7:0, u6:5), at(Kind::UNORM, u7:15, u6:1),
            ]),
        ghci_format::A2B10G10R10_UNORM_P32 => a2b10g10r10(Kind::UNORM),
        ghci_format::A2B10G10R10_UINT_P32 => a2b10g10r10(Kind::UINT),
        ghci_format::B10G11R11_UFLOAT_P32 => color(
            u5:4,
            Component[4]:[
                at(Kind::UFLOAT, u7:0, u6:11), at(Kind::UFLOAT, u7:11, u6:11),
                at(Kind::UFLOAT, u7:22, u6:10), ABSENT,
            ]),
        ghci_format::E5B9G9R9_UFLOAT_P32 => color(
            u5:4,
            Component[4]:[
                at(Kind::SHARED, u7:0, u6:9), at(Kind::SHARED, u7:9, u6:9),
                at(Kind::SHARED, u7:18, u6:9), ABSENT,
            ]),

        ghci_format::B8G8R8A8_UNORM => bgra8(Kind::UNORM),
        ghci_format::B8G8R8A8_SRGB => bgra8(Kind::SRGB),
        u8:0x10..u8:0x70 => array_format(format),

        ghci_format::D16_UNORM => depth_stencil(u5:2, at(Kind::UNORM, u7:0, u6:16), ABSENT),
        ghci_format::X8D24_UNORM_P32 => depth_stencil(u5:4, at(Kind::UNORM, u7:0, u6:24), ABSENT),
        ghci_format::D32_SFLOAT => depth_stencil(u5:4, at(Kind::SFLOAT, u7:0, u6:32), ABSENT),
        ghci_format::S8_UINT => depth_stencil(u5:1, ABSENT, at(Kind::UINT, u7:0, u6:8)),
        ghci_format::D24_UNORM_S8_UINT => depth_stencil(
            u5:4, at(Kind::UNORM, u7:0, u6:24), at(Kind::UINT, u7:24, u6:8)),
        ghci_format::D32_SFLOAT_S8_UINT => depth_stencil(
            u5:8, at(Kind::SFLOAT, u7:0, u6:32), at(Kind::UINT, u7:32, u6:8)),

        ghci_format::BC1_RGB_UNORM_BLK => block4x4(u5:8, u3:3, Kind::UNORM),
        ghci_format::BC1_RGB_SRGB_BLK => block4x4(u5:8, u3:3, Kind::SRGB),
        ghci_format::BC1_RGBA_UNORM_BLK => block4x4(u5:8, u3:4, Kind::UNORM),
        ghci_format::BC1_RGBA_SRGB_BLK => block4x4(u5:8, u3:4, Kind::SRGB),
        ghci_format::BC2_UNORM_BLK | ghci_format::BC3_UNORM_BLK | ghci_format::BC7_UNORM_BLK =>
            block4x4(u5:16, u3:4, Kind::UNORM),
        ghci_format::BC2_SRGB_BLK | ghci_format::BC3_SRGB_BLK | ghci_format::BC7_SRGB_BLK =>
            block4x4(u5:16, u3:4, Kind::SRGB),
        ghci_format::BC4_UNORM_BLK => block4x4(u5:8, u3:1, Kind::UNORM),
        ghci_format::BC4_SNORM_BLK => block4x4(u5:8, u3:1, Kind::SNORM),
        ghci_format::BC5_UNORM_BLK => block4x4(u5:16, u3:2, Kind::UNORM),
        ghci_format::BC5_SNORM_BLK => block4x4(u5:16, u3:2, Kind::SNORM),
        ghci_format::BC6H_UFLOAT_BLK => block4x4(u5:16, u3:3, Kind::UFLOAT),
        ghci_format::BC6H_SFLOAT_BLK => block4x4(u5:16, u3:3, Kind::SFLOAT),

        ghci_format::ETC2_R8G8B8_UNORM_BLK => block4x4(u5:8, u3:3, Kind::UNORM),
        ghci_format::ETC2_R8G8B8_SRGB_BLK => block4x4(u5:8, u3:3, Kind::SRGB),
        ghci_format::ETC2_R8G8B8A1_UNORM_BLK => block4x4(u5:8, u3:4, Kind::UNORM),
        ghci_format::ETC2_R8G8B8A1_SRGB_BLK => block4x4(u5:8, u3:4, Kind::SRGB),
        ghci_format::ETC2_R8G8B8A8_UNORM_BLK => block4x4(u5:16, u3:4, Kind::UNORM),
        ghci_format::ETC2_R8G8B8A8_SRGB_BLK => block4x4(u5:16, u3:4, Kind::SRGB),
        ghci_format::EAC_R11_UNORM_BLK => block4x4(u5:8, u3:1, Kind::UNORM),
        ghci_format::EAC_R11_SNORM_BLK => block4x4(u5:8, u3:1, Kind::SNORM),
        ghci_format::EAC_R11G11_UNORM_BLK => block4x4(u5:16, u3:2, Kind::UNORM),
        ghci_format::EAC_R11G11_SNORM_BLK => block4x4(u5:16, u3:2, Kind::SNORM),

        u8:0xa0..u8:0xbc => astc(
            (format - ghci_format::ASTC_LDR_FIRST)[1:5],
            if format[0:1] == u1:1 { Kind::SRGB } else { Kind::UNORM }),
        u8:0xc0..u8:0xce => astc((format - ghci_format::ASTC_HDR_FIRST) as u4, Kind::SFLOAT),

        ghci_format::G8B8G8R8_422_UNORM => ycbcr_packed(u7:24, u7:0, u7:8),
        ghci_format::B8G8R8G8_422_UNORM => ycbcr_packed(u7:16, u7:8, u7:0),
        ghci_format::G8_B8_R8_3PLANE_420_UNORM => ycbcr_planar(u2:3, u1:1),
        ghci_format::G8_B8R8_2PLANE_420_UNORM => ycbcr_planar(u2:2, u1:1),
        ghci_format::G8_B8_R8_3PLANE_422_UNORM => ycbcr_planar(u2:3, u1:0),
        ghci_format::G8_B8R8_2PLANE_422_UNORM => ycbcr_planar(u2:2, u1:0),
        _ => UNDEFINED,
    }
}

// Number of colour components that the format name has.
pub fn component_count(info: FormatInfo) -> u3 {
    for (i, n) in u32:0..u32:4 {
        n + ((info.rgba[i].kind != Kind::ABSENT) as u3)
    }(u3:0)
}

pub fn is_integer_kind(kind: Kind) -> bool { kind == Kind::UINT || kind == Kind::SINT }

// UINT and SINT colour formats.  The colour components of a format share their
// type (R stands for all of them).
pub fn is_integer(info: FormatInfo) -> bool { is_integer_kind(info.rgba[0].kind) }

pub fn is_srgb(info: FormatInfo) -> bool { info.rgba[0].kind == Kind::SRGB }

// A value type whose linear filter is the floating-point filter.
pub fn is_float(info: FormatInfo) -> bool {
    let kind = info.rgba[0].kind;
    kind == Kind::SFLOAT || kind == Kind::UFLOAT || kind == Kind::SHARED
}

const NO_USES = zero!<TableUses>();
// Sampled with point and linear filters.
const FILTERED = TableUses { sampled: u1:1, filter_linear: u1:1, ..NO_USES };
// Sampled with the point filter only.
const POINT = TableUses { sampled: u1:1, ..NO_USES };
// Colour attachment with blending.
const BLENDED = TableUses { color: u1:1, blend: u1:1, ..FILTERED };
// Colour attachment without blending, of a filtered format.
const DRAWN = TableUses { color: u1:1, ..FILTERED };
// Integer colour attachment.
const DRAWN_INT = TableUses { color: u1:1, ..POINT };

pub fn table_uses(format: u8) -> TableUses {
    match format {
        ghci_format::B4G4R4A4_UNORM_P16 => DRAWN,
        ghci_format::R5G6B5_UNORM_P16 => TableUses { scanout: u1:1, ..BLENDED },
        ghci_format::A1R5G5B5_UNORM_P16 => BLENDED,
        ghci_format::A2B10G10R10_UNORM_P32 => TableUses {
            vertex: u1:1, uniform_texel: u1:1, storage: u1:1, scanout: u1:1, ..BLENDED
        },
        ghci_format::A2B10G10R10_UINT_P32 => TableUses {
            uniform_texel: u1:1, storage: u1:1, ..DRAWN_INT
        },
        ghci_format::B10G11R11_UFLOAT_P32 => TableUses {
            vertex: u1:1, uniform_texel: u1:1, storage: u1:1, ..DRAWN
        },
        ghci_format::E5B9G9R9_UFLOAT_P32 => FILTERED,

        ghci_format::R8_UNORM | ghci_format::R8G8_UNORM => TableUses {
            vertex: u1:1, uniform_texel: u1:1, ..BLENDED
        },
        ghci_format::R8_SNORM | ghci_format::R8G8_SNORM => TableUses {
            vertex: u1:1, uniform_texel: u1:1, ..FILTERED
        },
        ghci_format::R8_UINT | ghci_format::R8_SINT | ghci_format::R8G8_UINT |
        ghci_format::R8G8_SINT | ghci_format::R16_UINT | ghci_format::R16_SINT |
        ghci_format::R16G16_UINT | ghci_format::R16G16_SINT => TableUses {
            vertex: u1:1, uniform_texel: u1:1, ..DRAWN_INT
        },
        ghci_format::R8G8B8A8_UNORM => TableUses {
            vertex: u1:1, uniform_texel: u1:1, storage: u1:1, scanout: u1:1, ..BLENDED
        },
        ghci_format::R8G8B8A8_SNORM => TableUses {
            vertex: u1:1, uniform_texel: u1:1, storage: u1:1, ..FILTERED
        },
        ghci_format::R8G8B8A8_UINT | ghci_format::R8G8B8A8_SINT |
        ghci_format::R16G16B16A16_UINT | ghci_format::R16G16B16A16_SINT |
        ghci_format::R32G32_UINT | ghci_format::R32G32_SINT | ghci_format::R32G32B32A32_UINT |
        ghci_format::R32G32B32A32_SINT => TableUses {
            vertex: u1:1, uniform_texel: u1:1, storage: u1:1, ..DRAWN_INT
        },
        ghci_format::B8G8R8A8_UNORM => TableUses {
            vertex: u1:1, uniform_texel: u1:1, storage: u1:1, scanout: u1:1, ..BLENDED
        },
        ghci_format::R8G8B8A8_SRGB | ghci_format::B8G8R8A8_SRGB => TableUses {
            scanout: u1:1, ..BLENDED
        },

        ghci_format::R16_UNORM | ghci_format::R16G16_UNORM | ghci_format::R16G16B16A16_UNORM =>
            TableUses { vertex: u1:1, ..BLENDED },
        ghci_format::R16_SNORM | ghci_format::R16G16_SNORM | ghci_format::R16G16B16A16_SNORM =>
            TableUses { vertex: u1:1, ..FILTERED },
        ghci_format::R16_SFLOAT => TableUses { vertex: u1:1, uniform_texel: u1:1, ..BLENDED },
        ghci_format::R16G16_SFLOAT | ghci_format::R16G16B16A16_SFLOAT | ghci_format::R32_SFLOAT |
        ghci_format::R32G32B32A32_SFLOAT => TableUses {
            vertex: u1:1, uniform_texel: u1:1, storage: u1:1, ..BLENDED
        },

        ghci_format::R32_UINT | ghci_format::R32_SINT => TableUses {
            vertex: u1:1, uniform_texel: u1:1, storage: u1:1, storage_atomic: u1:1, ..DRAWN_INT
        },
        ghci_format::R32G32_SFLOAT => TableUses {
            vertex: u1:1, uniform_texel: u1:1, storage: u1:1, ..DRAWN
        },
        ghci_format::R32G32B32_UINT | ghci_format::R32G32B32_SINT | ghci_format::R32G32B32_SFLOAT =>
            TableUses { vertex: u1:1, ..NO_USES },

        ghci_format::D16_UNORM | ghci_format::X8D24_UNORM_P32 | ghci_format::D32_SFLOAT |
        ghci_format::D24_UNORM_S8_UINT => TableUses { depth_stencil: u1:1, ..FILTERED },
        // "Implementation-reported" for S8_UINT: permitted, not promised.
        ghci_format::S8_UINT | ghci_format::D32_SFLOAT_S8_UINT => TableUses {
            depth_stencil: u1:1, ..POINT
        },

        u8:0x80..u8:0x9a => FILTERED,
        u8:0xa0..u8:0xbc => FILTERED,
        u8:0xc0..u8:0xce => FILTERED,
        // Section 8.5.1 requires SAMPLED for the Y'CbCr formats.  Their linear
        // filter has a bit of its own, SAMPLED_YCBCR_LINEAR.
        u8:0xd0..u8:0xd6 => FILTERED,
        _ => NO_USES,
    }
}

// The uses that a format can have as an image or a buffer element of a
// shader-visible kind require an element of 4, 8 or 16 bytes (section 8.5.1,
// "Element-Size Rule").
pub fn storage_size_ok(info: FormatInfo) -> bool {
    info.bytes == u5:4 || info.bytes == u5:8 || info.bytes == u5:16
}

#[test]
fn layout_test() {
    let info = format_info(u8:0x01);
    assert_eq(info.bytes, u5:2);
    assert_eq(info.rgba[0], at(Kind::UNORM, u7:4, u6:4));
    assert_eq(info.rgba[3], at(Kind::UNORM, u7:0, u6:4));
    // B G R A bytes; A of an sRGB format is linear.
    let info = format_info(u8:0x2c);
    assert_eq(info.rgba[0], at(Kind::SRGB, u7:16, u6:8));
    assert_eq(info.rgba[2], at(Kind::SRGB, u7:0, u6:8));
    assert_eq(info.rgba[3], at(Kind::UNORM, u7:24, u6:8));
    let info = format_info(u8:0x44);
    assert_eq(info.bytes, u5:8);
    assert_eq(info.rgba[3], at(Kind::SFLOAT, u7:48, u6:16));
    let info = format_info(u8:0x64);
    assert_eq((info.bytes, component_count(info)), (u5:12, u3:3));
    let info = format_info(u8:0x6a);
    assert_eq((info.bytes, info.rgba[3]), (u5:16, at(Kind::UINT, u7:96, u6:32)));
    let info = format_info(u8:0x74);
    assert_eq((info.depth.width, info.stencil.pos), (u6:24, u7:24));
    let info = format_info(u8:0x75);
    assert_eq((info.bytes, info.stencil.pos), (u5:8, u7:32));
}

#[test]
fn block_size_test() {
    assert_eq(format_info(u8:0x81).bytes, u5:8);
    assert_eq(component_count(format_info(u8:0x81)), u3:3);
    assert_eq(format_info(u8:0x8d).rgba[0].kind, Kind::SFLOAT);
    assert_eq(format_info(u8:0x97).bytes, u5:8);
    assert_eq(component_count(format_info(u8:0x99)), u3:2);
    let info = format_info(u8:0xb3);  // ASTC 10x6 SRGB.
    assert_eq((info.block_width, info.block_height), (u4:10, u4:6));
    assert_eq((info.rgba[0].kind, info.rgba[3].kind), (Kind::SRGB, Kind::UNORM));
    let info = format_info(u8:0xbb);
    assert_eq((info.block_width, info.block_height), (u4:12, u4:12));
    let info = format_info(u8:0xc5);  // ASTC 8x5 HDR.
    assert_eq((info.block_width, info.block_height, info.bytes), (u4:8, u4:5, u5:16));
    let info = format_info(u8:0xcd);
    assert_eq((info.block_width, info.rgba[3].kind), (u4:12, Kind::SFLOAT));
    // Four bytes for a 2x1 macropixel: B, G0, R, G1.
    let info = format_info(u8:0xd1);
    assert_eq((info.bytes, info.block_width, info.planes), (u5:4, u4:2, u2:1));
    assert_eq((info.rgba[2].pos, info.rgba[1].pos, info.rgba[0].pos), (u7:0, u7:8, u7:16));
    // NV12: plane 1 holds Cb, Cr at half size in x and y.
    let info = format_info(u8:0xd3);
    assert_eq((info.planes, info.chroma_bytes, info.chroma_shift_y), (u2:2, u2:2, u1:1));
    assert_eq((info.rgba[2].pos, info.rgba[0].pos), (u7:0, u7:8));
}

#[test]
fn defined_codes_test() {
    let count = for (f, n) in u32:0..u32:256 {
        let info = format_info(f as u8);
        let uses = table_uses(f as u8);
        // A code has uses exactly when it has a layout.
        assert_eq(info.class != Class::UNDEFINED, uses != NO_USES);
        // The rules of section 8.5.1 on the table itself.
        assert_eq(uses.storage == u1:0 || storage_size_ok(info), true);
        assert_eq(uses.filter_linear == u1:1 && is_integer(info), false);
        assert_eq(uses.blend == u1:1 && (uses.color == u1:0 || is_integer(info)), false);
        n + ((info.class != Class::UNDEFINED) as u32)
    }(u32:0);
    // 7 packed; 4 + 4 + 5 + 2 of 8 bits; 15 of 16 bits; 12 of 32 bits; 6 depth
    // and stencil; 16 BC; 10 ETC2 and EAC; 28 + 14 ASTC; 6 Y'CbCr.
    assert_eq(count, u32:129);
}

// Components lie inside the element and do not overlap.
#[test]
fn no_overlap_test() {
    for (f, ()) in u32:0..u32:256 {
        let info = format_info(f as u8);
        if info.class == Class::COLOR || info.class == Class::DEPTH_STENCIL {
            let fields = info.rgba ++ Component[2]:[info.depth, info.stencil];
            let used = for (i, used) in u32:0..u32:6 {
                let mask = ((uN[128]:1 << fields[i].width) - uN[128]:1) << fields[i].pos;
                assert_eq(used & mask, uN[128]:0);
                used | mask
            }(uN[128]:0);
            assert_eq(used >> ((info.bytes as u32) * u32:8), uN[128]:0);
        } else {
        };
    }(());
}
