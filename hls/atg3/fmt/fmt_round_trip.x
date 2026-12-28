// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Round trip of every colour and depth format: pixel -> values -> pixel gives
// the same bits.  This file has no hardware.
//
// Every code of every colour component of up to 16 bits is used.  E5B9G9R9,
// where many pixels have the same value, is in fmt_num_check.x.

import common.ghci_format;
import fmt.fmt_depth;
import fmt.fmt_pack;
import fmt.fmt_table;
import fmt.fmt_unpack;

type Kind = fmt_table::Kind;

// Codes that do not come back: the second SNORM code of -1, and the NaNs, which
// become one NaN.
fn canonical(c: fmt_table::Component, code: u32) -> u32 {
    let lowest = u32:1 << (c.width - u6:1);
    match c.kind {
        Kind::SNORM => if code == lowest { code + u32:1 } else { code },
        Kind::SFLOAT => if c.width == u6:16 && code[0:15] > u15:0x7c00 { u32:0x7e00 } else { code },
        Kind::UFLOAT => if c.width == u6:11 {
            if code > u32:0x7c0 { u32:0x7e0 } else { code }
        } else {
            if code > u32:0x3e0 { u32:0x3f0 } else { code }
        },
        _ => code,
    }
}

// Pixel -> four values -> pixel for one format, with every code in every
// component.  The components hold different codes, so an exchange would be seen.
fn check_round_trip<CODES: u32>(format: u8) {
    let info = fmt_table::format_info(format);
    for (i, ()) in u32:0..CODES {
        let (raw, expected) = for (k, (raw, expected)) in u32:0..u32:4 {
            let c = info.rgba[k];
            // An odd factor and an offset permute the codes.
            let code = fmt_pack::field(c, i * (u32:2 * k + u32:1) + u32:0x55 * k);
            let bits_of = fmt_unpack::component_bits(code.data, c);
            let back = fmt_pack::field(c, canonical(c, bits_of));
            (raw | code.data, expected | back.data)
        }((uN[128]:0, uN[128]:0));
        // Bits above the element must not matter.
        let noise = !uN[128]:0 << ((info.bytes as u32) * u32:8);
        let values = fmt_unpack::unpack_texel(format, u1:0, raw | noise);
        assert_eq(fmt_pack::pack_color(format, values, u4:0xf).data, expected);
    }(())
}

#[test]
fn round_trip_up_to_8_bits_test() {
    for (f, ()) in u32:0..u32:0x30 {
        let info = fmt_table::format_info(f as u8);
        if info.class == fmt_table::Class::COLOR && info.rgba[0].width <= u6:8 {
            check_round_trip<u32:256>(f as u8);
        } else {
        };
    }(());
}

#[test]
fn round_trip_10_and_11_bits_test() {
    check_round_trip<u32:1024>(ghci_format::A2B10G10R10_UNORM_P32);
    check_round_trip<u32:1024>(ghci_format::A2B10G10R10_UINT_P32);
    check_round_trip<u32:2048>(ghci_format::B10G11R11_UFLOAT_P32);
}

#[test]
fn round_trip_16_bits_test() {
    for (f, ()) in u32:0x30..u32:0x50 {
        if fmt_table::format_info(f as u8).class == fmt_table::Class::COLOR {
            check_round_trip<u32:65536>(f as u8);
        } else {
        };
    }(());
}

// 32-bit components pass unchanged, whatever they hold.
#[test]
fn round_trip_32_bits_test() {
    let raw = uN[128]:0xffc0_0001_8000_0001_7f80_0001_dead_beef;
    for (f, ()) in u32:0x50..u32:0x70 {
        let format = f as u8;
        let info = fmt_table::format_info(format);
        if info.class == fmt_table::Class::COLOR {
            let values = fmt_unpack::unpack_texel(format, u1:0, raw);
            let mask = !uN[128]:0 >> (u32:128 - (info.bytes as u32) * u32:8);
            let w = fmt_pack::pack_color(format, values, u4:0xf);
            assert_eq((w.data, w.mask), (raw & mask, mask));
        } else {
        };
    }(());
}

// Whole depth/stencil pixels: every depth code of 16 bits, 65536 depth codes of
// 24 bits and 65536 bit patterns of 32 bits, with every stencil code.
fn check_depth_round_trip(format: u8) {
    let info = fmt_table::format_info(format);
    let used = fmt_pack::field(info.depth, !u32:0).mask | fmt_pack::field(info.stencil, !u32:0).mask;
    for (i, ()) in u32:0..u32:65536 {
        let depth = if info.depth.width == u6:24 {
            i * u32:256 + (i >> u32:8)
        } else if info.depth.width == u6:32 {
            i * u32:65537
        } else {
            i
        };
        let stencil = i ^ (i >> u32:8);
        let raw = fmt_pack::field(info.depth, depth).data |
            fmt_pack::field(info.stencil, stencil).data;
        // Padding must not matter.
        let noisy = raw | !used;
        let d = fmt_unpack::unpack_texel(format, u1:0, noisy)[0];
        let s = fmt_unpack::unpack_texel(format, u1:1, noisy)[0] as u8;
        let w = fmt_depth::pack_depth_stencil(format, d, s, true, u8:0xff);
        assert_eq((w.data, w.mask), (raw, used));
    }(())
}

#[test]
fn round_trip_depth_test() {
    check_depth_round_trip(ghci_format::D16_UNORM);
    check_depth_round_trip(ghci_format::X8D24_UNORM_P32);
    check_depth_round_trip(ghci_format::D32_SFLOAT);
    check_depth_round_trip(ghci_format::S8_UINT);
    check_depth_round_trip(ghci_format::D24_UNORM_S8_UINT);
    check_depth_round_trip(ghci_format::D32_SFLOAT_S8_UINT);
}
