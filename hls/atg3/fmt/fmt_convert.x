// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Conversion from one pixel format to another: the pixel arithmetic of a
// CMD_BLIT without scaling (ghci-1.1.md section 7.3, 0x42), and the 8-bit
// colour of a scanout pixel (section 13.2).

import common.ghci_format;
import fmt.fmt_pack;
import fmt.fmt_table;
import fmt.fmt_unpack;

type Kind = fmt_table::Kind;
type PixelWrite = fmt_pack::PixelWrite;

// Whether two colour formats are of the same kind: both UINT, both SINT, or both
// neither.  Only then are the pixels of a converting blit defined; the device
// does not check it (section 7.3, "Blit Conversion").
pub fn convertible(from: u8, to: u8) -> bool {
    let a = fmt_table::format_info(from);
    let b = fmt_table::format_info(to);
    let integer = fmt_table::is_integer(a) || fmt_table::is_integer(b);
    a.class == fmt_table::Class::COLOR && b.class == fmt_table::Class::COLOR &&
    (!integer || a.rgba[0].kind == b.rgba[0].kind)
}

// The pixel in the new format, for the nearest filter.  With two different
// formats it is read and written by the rules of section 8.5.3, so a component
// that the source does not have is 0, or 1 for A.  With the same format the bits
// are copied: NaNs and the most negative SNORM code are kept.  Nothing is
// written when `to` is not a colour format.
pub fn convert_pixel(from: u8, to: u8, pixel: uN[128]) -> PixelWrite {
    let converted = fmt_pack::pack_color_once(to, fmt_unpack::unpack_texel(from, u1:0, pixel), u4:0xf);
    if from == to {
        PixelWrite { data: pixel & converted.mask, mask: converted.mask }
    } else {
        converted
    }
}

// Colour of a scanout pixel as {R, G, B} bytes: stored codes without a transfer
// function; R5G6B5 widened by repeating its top bits; 10-bit codes cut to their
// top 8 bits.  Other formats cannot be scanned out and give black.
pub fn scanout_rgb888(format: u8, pixel: u32) -> u8[3] {
    let r5 = pixel[11:16];
    let g6 = pixel[5:11];
    let b5 = pixel[0:5];
    match format {
        ghci_format::R8G8B8A8_UNORM | ghci_format::R8G8B8A8_SRGB =>
            u8[3]:[pixel[0:8], pixel[8:16], pixel[16:24]],
        ghci_format::B8G8R8A8_UNORM | ghci_format::B8G8R8A8_SRGB =>
            u8[3]:[pixel[16:24], pixel[8:16], pixel[0:8]],
        ghci_format::R5G6B5_UNORM_P16 => u8[3]:[r5 ++ r5[2:5], g6 ++ g6[4:6], b5 ++ b5[2:5]],
        ghci_format::A2B10G10R10_UNORM_P32 => u8[3]:[pixel[2:10], pixel[12:20], pixel[22:30]],
        _ => u8[3]:[0, ...],
    }
}

fn convert(from: u8, to: u8, pixel: u32) -> uN[128] {
    convert_pixel(from, to, pixel as uN[128]).data
}

#[test]
fn convert_test() {
    // Order only.
    assert_eq(convert(u8:0x20, u8:0x28, u32:0x4433_2211), uN[128]:0x4411_2233);
    // sRGB to linear and back: 188 is the code of 0.5029, which is 128.2 of 255.
    assert_eq(convert(u8:0x24, u8:0x20, u32:0xff_bc00ff), uN[128]:0xff80_00ff);
    assert_eq(convert(u8:0x20, u8:0x24, u32:0xff_8000ff), uN[128]:0xffbc_00ff);
    // sRGB to sRGB keeps the codes.
    assert_eq(convert(u8:0x24, u8:0x2c, u32:0x4433_2211), uN[128]:0x4411_2233);
    // No alpha in the source: 1.
    assert_eq(convert(u8:0x02, u8:0x20, u32:0xf800), uN[128]:0xff00_00ff);
    assert_eq(convert(u8:0x12, u8:0x22, u32:9), uN[128]:0x0100_0009);
    // SNORM to UNORM: negative values are 0.
    assert_eq(convert(u8:0x21, u8:0x20, u32:0x7f81_4000), uN[128]:0xff00_8100);
    // Integers: the low bits of the narrower type.
    assert_eq(convert(u8:0x32, u8:0x12, u32:300), uN[128]:44);
    assert_eq(convert(u8:0x33, u8:0x13, u32:0x8001), uN[128]:1);
    // The same format: the bits.
    assert_eq(convert(u8:0x21, u8:0x21, u32:0x8081_7f00), uN[128]:0x8081_7f00);
    assert_eq(convert(u8:0x34, u8:0x34, u32:0xfc01), uN[128]:0xfc01);
}

#[test]
fn convertible_test() {
    assert_eq(convertible(u8:0x20, u8:0x44), true);
    assert_eq(convertible(u8:0x12, u8:0x6a), true);
    assert_eq(convertible(u8:0x12, u8:0x13), false);
    assert_eq(convertible(u8:0x20, u8:0x22), false);
    assert_eq(convertible(u8:0x70, u8:0x30), false);
    assert_eq(convertible(u8:0x80, u8:0x20), false);
    assert_eq(convert_pixel(u8:0x20, u8:0x70, uN[128]:5), fmt_pack::WRITE_NOTHING);
}

#[test]
fn scanout_test() {
    assert_eq(scanout_rgb888(u8:0x20, u32:0x4433_2211), u8[3]:[0x11, 0x22, 0x33]);
    assert_eq(scanout_rgb888(u8:0x2c, u32:0x4433_2211), u8[3]:[0x33, 0x22, 0x11]);
    // R 31, G 32 (0b100000), B 1 (0b00001).
    assert_eq(scanout_rgb888(u8:0x02, u32:0xfc01), u8[3]:[0xff, 0x82, 0x08]);
    // 1023, 7 (cut to 1), 4 (1).
    assert_eq(
        scanout_rgb888(u8:0x04, u2:0 ++ u10:4 ++ u10:7 ++ u10:1023), u8[3]:[0xff, 0x01, 0x01]);
    assert_eq(scanout_rgb888(u8:0x44, !u32:0), u8[3]:[0, 0, 0]);
}
