// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Constants of the GPU that more than one block uses.
//
// Sources: atg3.md section 2 (parameter catalogue), section 5.4 (post-transform
// buffer sizes); ghci-1.1.md section 12.2 (warp width).
//
// LINE_SHIFT is a build parameter (5 or 6, atg3.md section 2.1).  Everything
// that depends on it is derived from it here, so a build with 32-byte lines
// changes this one constant.

import std;

// Lanes of a warp (ghci-1.1.md section 12.2: fixed at 32).
pub const WARP_LANES = u32:32;
pub const LANE_W = std::clog2(WARP_LANES);

// A memory line of the internal bus (atg3.md section 2.1).
pub const LINE_SHIFT = u32:6;
pub const LINE_BYTES = u32:1 << LINE_SHIFT;
pub const LINE_BITS = LINE_BYTES * u32:8;

// GPU addresses are carried as 64 bits; a build truncates them to VA_BITS
// outside the block (ghci-1.1.md section 11.2).
pub const ADDR_W = u32:64;
pub const LINE_ADDR_W = ADDR_W - LINE_SHIFT;

// The post-transform buffer has up to 256 vertex entries, named by 8 bits:
// {block[2:0], lane[4:0]}; one block holds the 32 vertices of one warp
// (atg3.md sections 5.2 and 5.4).
pub const PT_ENTRY_W = u32:8;
pub const PT_BLOCK_W = PT_ENTRY_W - LANE_W;

#[test]
fn config_consistency_test() {
    assert_eq(LANE_W, u32:5);
    assert_eq(PT_BLOCK_W, u32:3);
    assert_eq(LINE_BITS, LINE_BYTES << u32:3);
    assert_eq(LINE_ADDR_W + LINE_SHIFT, u32:64);
}
