// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// GhciFormat codes (ghci-1.1.md section 8.5.1).  The facts about them are in
// fmt/fmt_table.x.
//
// The array formats 0x10..0x6f lie in groups of 8 codes; inside a group the
// code is +0 UNORM, +1 SNORM, +2 UINT, +3 SINT, +4 SRGB (8-bit) or SFLOAT.
// Codes that the table of section 8.5.1 does not list have no name here.

// Undefined format; as a vertex attribute, a disabled slot.
pub const NONE = u8:0x00;

pub const B4G4R4A4_UNORM_P16 = u8:0x01;
pub const R5G6B5_UNORM_P16 = u8:0x02;
pub const A1R5G5B5_UNORM_P16 = u8:0x03;
pub const A2B10G10R10_UNORM_P32 = u8:0x04;
pub const A2B10G10R10_UINT_P32 = u8:0x05;
pub const B10G11R11_UFLOAT_P32 = u8:0x06;
pub const E5B9G9R9_UFLOAT_P32 = u8:0x07;

pub const R8_UNORM = u8:0x10;
pub const R8_SNORM = u8:0x11;
pub const R8_UINT = u8:0x12;
pub const R8_SINT = u8:0x13;

pub const R8G8_UNORM = u8:0x18;
pub const R8G8_SNORM = u8:0x19;
pub const R8G8_UINT = u8:0x1a;
pub const R8G8_SINT = u8:0x1b;

pub const R8G8B8A8_UNORM = u8:0x20;
pub const R8G8B8A8_SNORM = u8:0x21;
pub const R8G8B8A8_UINT = u8:0x22;
pub const R8G8B8A8_SINT = u8:0x23;
pub const R8G8B8A8_SRGB = u8:0x24;

pub const B8G8R8A8_UNORM = u8:0x28;
pub const B8G8R8A8_SRGB = u8:0x2c;

pub const R16_UNORM = u8:0x30;
pub const R16_SNORM = u8:0x31;
pub const R16_UINT = u8:0x32;
pub const R16_SINT = u8:0x33;
pub const R16_SFLOAT = u8:0x34;

pub const R16G16_UNORM = u8:0x38;
pub const R16G16_SNORM = u8:0x39;
pub const R16G16_UINT = u8:0x3a;
pub const R16G16_SINT = u8:0x3b;
pub const R16G16_SFLOAT = u8:0x3c;

pub const R16G16B16A16_UNORM = u8:0x40;
pub const R16G16B16A16_SNORM = u8:0x41;
pub const R16G16B16A16_UINT = u8:0x42;
pub const R16G16B16A16_SINT = u8:0x43;
pub const R16G16B16A16_SFLOAT = u8:0x44;

pub const R32_UINT = u8:0x52;
pub const R32_SINT = u8:0x53;
pub const R32_SFLOAT = u8:0x54;

pub const R32G32_UINT = u8:0x5a;
pub const R32G32_SINT = u8:0x5b;
pub const R32G32_SFLOAT = u8:0x5c;

pub const R32G32B32_UINT = u8:0x62;
pub const R32G32B32_SINT = u8:0x63;
pub const R32G32B32_SFLOAT = u8:0x64;

pub const R32G32B32A32_UINT = u8:0x6a;
pub const R32G32B32A32_SINT = u8:0x6b;
pub const R32G32B32A32_SFLOAT = u8:0x6c;

// Depth and stencil.
pub const D16_UNORM = u8:0x70;
pub const X8D24_UNORM_P32 = u8:0x71;
pub const D32_SFLOAT = u8:0x72;
pub const S8_UINT = u8:0x73;
pub const D24_UNORM_S8_UINT = u8:0x74;
pub const D32_SFLOAT_S8_UINT = u8:0x75;

// Block-compressed.
pub const BC1_RGB_UNORM_BLK = u8:0x80;
pub const BC1_RGB_SRGB_BLK = u8:0x81;
pub const BC1_RGBA_UNORM_BLK = u8:0x82;
pub const BC1_RGBA_SRGB_BLK = u8:0x83;
pub const BC2_UNORM_BLK = u8:0x84;
pub const BC2_SRGB_BLK = u8:0x85;
pub const BC3_UNORM_BLK = u8:0x86;
pub const BC3_SRGB_BLK = u8:0x87;
pub const BC4_UNORM_BLK = u8:0x88;
pub const BC4_SNORM_BLK = u8:0x89;
pub const BC5_UNORM_BLK = u8:0x8a;
pub const BC5_SNORM_BLK = u8:0x8b;
pub const BC6H_UFLOAT_BLK = u8:0x8c;
pub const BC6H_SFLOAT_BLK = u8:0x8d;
pub const BC7_UNORM_BLK = u8:0x8e;
pub const BC7_SRGB_BLK = u8:0x8f;
pub const ETC2_R8G8B8_UNORM_BLK = u8:0x90;
pub const ETC2_R8G8B8_SRGB_BLK = u8:0x91;
pub const ETC2_R8G8B8A1_UNORM_BLK = u8:0x92;
pub const ETC2_R8G8B8A1_SRGB_BLK = u8:0x93;
pub const ETC2_R8G8B8A8_UNORM_BLK = u8:0x94;
pub const ETC2_R8G8B8A8_SRGB_BLK = u8:0x95;
pub const EAC_R11_UNORM_BLK = u8:0x96;
pub const EAC_R11_SNORM_BLK = u8:0x97;
pub const EAC_R11G11_UNORM_BLK = u8:0x98;
pub const EAC_R11G11_SNORM_BLK = u8:0x99;

// ASTC: 14 block sizes in the order 4x4, 5x4, 5x5, 6x5, 6x6, 8x5, 8x6, 8x8,
// 10x5, 10x6, 10x8, 10x10, 12x10, 12x12.  The LDR codes are UNORM (even) and
// SRGB (odd) pairs; the HDR codes are SFLOAT, one for each size.
pub const ASTC_LDR_FIRST = u8:0xa0;
pub const ASTC_LDR_LAST = u8:0xbb;
pub const ASTC_HDR_FIRST = u8:0xc0;
pub const ASTC_HDR_LAST = u8:0xcd;

// Y'CbCr.
pub const G8B8G8R8_422_UNORM = u8:0xd0;
pub const B8G8R8G8_422_UNORM = u8:0xd1;
pub const G8_B8_R8_3PLANE_420_UNORM = u8:0xd2;
pub const G8_B8R8_2PLANE_420_UNORM = u8:0xd3;
pub const G8_B8_R8_3PLANE_422_UNORM = u8:0xd4;
pub const G8_B8R8_2PLANE_422_UNORM = u8:0xd5;

// Sentinel; never reported by a device.
pub const INVALID = u8:0xff;

#[test]
fn group_stride_test() {
    for (group, ()) in u8:0..u8:2 {
        let base = R16_UNORM + (group << u32:3);
        assert_eq(base + u8:4, if group == u8:0 { R16_SFLOAT } else { R16G16_SFLOAT });
    }(());
    assert_eq(R8G8B8A8_SRGB - R8G8B8A8_UNORM, u8:4);
    assert_eq(B8G8R8A8_SRGB, u8:0x2c);
    assert_eq(R32_UINT, u8:0x52);
    assert_eq(R32G32B32A32_SFLOAT, u8:0x6c);
    assert_eq(EAC_R11G11_SNORM_BLK, u8:0x99);
    // Two codes for each of the 14 block sizes.
    assert_eq(ASTC_LDR_LAST - ASTC_LDR_FIRST + u8:1, u8:28);
    assert_eq(ASTC_HDR_LAST - ASTC_HDR_FIRST + u8:1, u8:14);
    assert_eq(G8_B8R8_2PLANE_422_UNORM, u8:0xd5);
}
