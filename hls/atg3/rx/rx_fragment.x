// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Fragments of a part of a primitive: covered samples, their depths, and the registers
// with which the fragment program starts.
//
// Sources: ghci-1.1.md sections 12.11 (registers, samples), 12.12 (PointCoord), 12.13
// (coverage, depth) and 12.5 (lanes of a quad); atg3.md section 5.3 ("Value at a
// Position", "Depth of a Sample", "Fragment Warp", "Depth to ROP").
//
// Lanes 0..3 of a quad are the pixels (x, y), (x+1, y), (x, y+1), (x+1, y+1) with x and y
// even.

import rx.rx_coverage;
import rx.rx_fp;
import rx.rx_interp;
import rx.rx_setup;
import rx.rx_state;
import vf.vf_types;

type F32 = rx_fp::F32;
type GridPoint = rx_coverage::GridPoint;
type Part = rx_setup::Part;
type RxConfig = rx_state::RxConfig;
type RxPrimitive = rx_setup::RxPrimitive;
type RxState = rx_state::RxState;

pub const NUM_REGS = u32:10;

// Samples of a pixel that are covered, after scissor, viewport and sample mask.
pub fn pixel_mask(state: RxState, p: Part, x: s32, y: s32) -> u4 {
    let r = p.pixels;
    if x < r.x0 || x >= r.x1 || y < r.y0 || y >= r.y1 || !p.valid {
        u4:0
    } else {
        for (i, acc) in u32:0..u32:4 {
            let offset = rx_coverage::sample_offset(state.samples, i as u2);
            let hit = i < (state.samples as u32) && state.sample_mask[i+:u1] &&
                      rx_setup::shape_covers(p, rx_coverage::at_pixel(x, y, offset));
            bit_slice_update(acc, i, hit)
        }(u4:0)
    }
}

// The depth at a position of a pixel, as r3 has it.  With one sample it is held in [0, 1]
// under depth clamp, and when DEPTH_CLAMP[1] is 0.
fn register_depth(state: RxState, p: Part, x: s32, y: s32, inside: GridPoint) -> F32 {
    let z = rx_interp::at_position(p.depth, x - p.first_x, y - p.first_y, inside);
    if state.samples == u3:1 && (state.depth_clamp || !state.depth_unlimited) {
        rx_fp::clamp(z, rx_fp::ZERO, rx_fp::ONE)
    } else {
        z
    }
}

// The offset d of each sample from r3.  With one sample and with sample shading, where r3
// is the depth of the sample already, it is 0.
fn sample_offsets(state: RxState, p: Part) -> F32[4] {
    for (i, acc) in u32:0..u32:4 {
        if i < (state.samples as u32) && state.samples != u3:1 && !state.sample_shading {
            let inside = rx_coverage::sample_offset(state.samples, i as u2);
            update(acc, i, rx_interp::offset_from_center(p.depth, inside))
        } else {
            acc
        }
    }(F32[4]:[rx_fp::ZERO, ...])
}

// The same as words of the primitive table.
pub fn rop_depth_offsets(state: RxState, p: Part) -> u32[4] {
    map(sample_offsets(state, p), rx_fp::bits_of)
}

// The depth that the tests use, for the samples in `mask`; 0 for the others.  `port` is
// the viewport of the primitive.  An early test always adds the offset to the depth at the
// centre; a late one takes r3, which with sample shading is the depth of the sample.
pub fn tested_depths
    (state: RxState, p: Part, port: rx_state::Viewport, x: s32, y: s32, mask: u4) -> u32[4] {
    let direct = state.sample_shading && !state.early_tests;
    let offsets = sample_offsets(RxState { sample_shading: direct, ..state }, p);
    let end = rx_fp::from_bits(port.z_offset);
    let other = rx_fp::add(end, rx_fp::from_bits(port.z_scale));
    let (low, high) = (rx_fp::min(end, other), rx_fp::max(end, other));
    for (i, acc) in u32:0..u32:4 {
        if mask[i+:u1] {
            let inside = if direct {
                rx_coverage::sample_offset(state.samples, i as u2)
            } else {
                rx_coverage::PIXEL_CENTER
            };
            let r3 = register_depth(state, p, x, y, inside);
            let z = if state.samples == u3:1 || direct {
                r3
            } else {
                rx_fp::add(r3, offsets[i])
            };
            let z = if state.depth_clamp { rx_fp::clamp(z, low, high) } else { z };
            update(acc, i, rx_fp::bits_of(z))
        } else {
            acc
        }
    }(u32[4]:[u32:0, ...])
}

fn barycentrics_at(p: Part, x: s32, y: s32, inside: GridPoint) -> u32[3] {
    let (i, j) = (x - p.first_x, y - p.first_y);
    let b = rx_interp::barycentrics(
        rx_interp::at_position(p.rw, i, j, inside), rx_interp::at_position(p.b0, i, j, inside),
        rx_interp::at_position(p.b1, i, j, inside));
    map(b, rx_fp::bits_of)
}

// Where r7..r9 are evaluated: the centre when it is in the sub-triangle or the lane is a
// helper, else the lowest sample of r6.
fn centroid(state: RxState, p: Part, x: s32, y: s32, live: u4) -> GridPoint {
    let center = rx_coverage::PIXEL_CENTER;
    if live == u4:0 || rx_setup::shape_covers(p, rx_coverage::at_pixel(x, y, center)) {
        center
    } else {
        rx_coverage::sample_offset(state.samples, ctz(live) as u2)
    }
}

// Registers r0..r9 of one lane.  `live` is r6.  `sample` is the sample that this
// invocation shades; it counts only with sample shading.  Registers without a defined
// value (r2 of a point, r7..r9 of a point or without fs_centroid) are 0.
pub fn lane_registers
    (state: RxState, p: Part, x: s32, y: s32, live: u4, sample: u2) -> u32[NUM_REGS] {
    let inside = if state.sample_shading {
        rx_coverage::sample_offset(state.samples, sample)
    } else {
        rx_coverage::PIXEL_CENTER
    };
    let position = rx_coverage::at_pixel(x, y, inside);
    let b = if p.point {
        // The planes give s and t directly.
        let (i, j) = (x - p.first_x, y - p.first_y);
        [
            rx_fp::bits_of(rx_interp::at_position(p.b0, i, j, inside)),
            rx_fp::bits_of(rx_interp::at_position(p.b1, i, j, inside)), u32:0,
        ]
    } else {
        barycentrics_at(p, x, y, inside)
    };
    let c = if !state.fs_centroid || p.point {
        u32[3]:[u32:0, ...]
    } else if state.sample_shading {
        b
    } else {
        barycentrics_at(p, x, y, centroid(state, p, x, y, live))
    };
    [
        b[0], b[1], b[2], rx_fp::bits_of(register_depth(state, p, x, y, inside)),
        rx_fp::bits_of(rx_fp::from_subpixel(position.x)),
        rx_fp::bits_of(rx_fp::from_subpixel(position.y)), live as u32, c[0], c[1], c[2],
    ]
}

pub fn lane_pixel(quad_x: s32, quad_y: s32, lane: u2) -> (s32, s32) {
    (quad_x | (lane[0:1] as s32), quad_y | (lane[1:2] as s32))
}

pub fn quad_empty(mask: u4[4]) -> bool { (mask[0] | mask[1] | mask[2] | mask[3]) == u4:0 }

pub fn quad_masks(state: RxState, p: Part, x: s32, y: s32) -> u4[4] {
    for (i, acc) in u32:0..u32:4 {
        let (px, py) = lane_pixel(x, y, i as u2);
        update(acc, i, pixel_mask(state, p, px, py))
    }(u4[4]:[u4:0, ...])
}

pub fn quad_depths
    (state: RxState, p: Part, port: rx_state::Viewport, x: s32, y: s32, mask: u4[4]) -> u32[4][4] {
    for (i, acc) in u32:0..u32:4 {
        let (px, py) = lane_pixel(x, y, i as u2);
        update(acc, i, tested_depths(state, p, port, px, py, mask[i]))
    }(zero!<u32[4][4]>())
}

// How many quads of a warp one quad of pixels can become.
pub fn invocations(state: RxState) -> u3 { if state.sample_shading { state.samples } else { u3:1 } }

// r6 of the quad that shades sample `sample`; without sample shading there is one such
// quad with all samples.
pub fn invocation_masks(state: RxState, mask: u4[4], sample: u2) -> u4[4] {
    if state.sample_shading {
        let one = u4:1 << sample;
        [mask[0] & one, mask[1] & one, mask[2] & one, mask[3] & one]
    } else {
        mask
    }
}

// Registers of all four lanes, helper lanes included.
pub fn quad_registers
    (state: RxState, p: Part, x: s32, y: s32, live: u4[4], sample: u2) -> u32[NUM_REGS][4] {
    for (i, acc) in u32:0..u32:4 {
        let (px, py) = lane_pixel(x, y, i as u2);
        update(acc, i, lane_registers(state, p, px, py, live[i], sample))
    }(zero!<u32[NUM_REGS][4]>())
}

// The order of the quads of a part: row by row from the top left; with a coarse scan first
// by tiles of 8 x 8 pixels, then inside a tile.  The first tile begins where the first quad
// is.
pub struct Cursor { x: s32, y: s32, done: u1 }

pub fn first_quad(p: Part) -> Cursor {
    Cursor { x: p.pixels.x0 & s32:-2, y: p.pixels.y0 & s32:-2, done: !p.valid }
}

fn lower(a: s32, b: s32) -> s32 { if a < b { a } else { b } }

pub fn next_quad(config: RxConfig, p: Part, c: Cursor) -> Cursor {
    let start = first_quad(p);
    let (x1, y1) = (p.pixels.x1, p.pixels.y1);
    let (left, right, top, bottom) = if config.coarse_scan {
        let tile_x = start.x + ((c.x - start.x) & s32:-8);
        let tile_y = start.y + ((c.y - start.y) & s32:-8);
        (tile_x, lower(tile_x + s32:8, x1), tile_y, lower(tile_y + s32:8, y1))
    } else {
        (start.x, x1, start.y, y1)
    };
    if c.x + s32:2 < right {
        Cursor { x: c.x + s32:2, ..c }
    } else if c.y + s32:2 < bottom {
        Cursor { x: left, y: c.y + s32:2, ..c }
    } else if right < x1 {
        Cursor { x: right, y: top, ..c }
    } else if bottom < y1 {
        Cursor { x: start.x, y: bottom, ..c }
    } else {
        Cursor { done: u1:1, ..c }
    }
}

// What one part of a primitive does to a pixel.
pub struct PixelResult {
    mask: u4,  // Covered samples, before an early test.
    depth: u32[4],  // Of the covered samples, as the tests use it.
    regs: u32[NUM_REGS],  // r0..r9 of the lane; 0 in a pixel that is not covered.
}

fn fragment_of
    (state: RxState, prim: RxPrimitive, p: Part, x: s32, y: s32, sample: u2) -> PixelResult {
    let mask = pixel_mask(state, p, x, y);
    if mask == u4:0 {
        zero!<PixelResult>()
    } else {
        let port = rx_state::select_viewport(state, prim.viewport_index);
        let live = if state.sample_shading { mask & (u4:1 << sample) } else { mask };
        PixelResult {
            mask,
            depth: tested_depths(state, p, port, x, y, mask),
            regs: lane_registers(state, p, x, y, live, sample),
        }
    }
}

// The result at one pixel.  With sample shading the registers are those of the invocation
// for `sample`.
pub fn fragment_at
    (config: RxConfig, state: RxState, prim: RxPrimitive, part: u4, x: s32, y: s32, sample: u2)
    -> PixelResult {
    let state = rx_state::effective_state(config, state);
    let p = rx_setup::make_part(state, rx_setup::make_outline(config, state, prim), part);
    fragment_of(state, prim, p, x, y, sample)
}

// The W x H pixels from (x0, y0), as [column][row].  With sample shading the registers are
// those of the invocation for the lowest covered sample.
pub fn rasterize_block<W: u32, H: u32>
    (config: RxConfig, state: RxState, prim: RxPrimitive, part: u4, x0: s32, y0: s32)
    -> PixelResult[H][W] {
    let state = rx_state::effective_state(config, state);
    let p = rx_setup::make_part(state, rx_setup::make_outline(config, state, prim), part);
    for (i, acc) in u32:0..W {
        let column = for (j, acc) in u32:0..H {
            let (x, y) = (x0 + (i as s32), y0 + (j as s32));
            let mask = pixel_mask(state, p, x, y);
            if mask == u4:0 {
                acc
            } else {
                update(acc, j, fragment_of(state, prim, p, x, y, ctz(mask) as u2))
            }
        }(zero!<PixelResult[H]>());
        update(acc, i, column)
    }(zero!<PixelResult[H][W]>())
}

pub fn rasterize_8x8
    (config: RxConfig, state: RxState, prim: RxPrimitive, part: u4) -> PixelResult[8][8] {
    rasterize_block<u32:8, u32:8>(config, state, prim, part, s32:0, s32:0)
}

type PrimKind = vf_types::PrimKind;

const F0 = u32:0;
const F1 = u32:0x3f80_0000;
const F2 = u32:0x4000_0000;
const HALF = u32:0x3f00_0000;
const QUARTER = u32:0x3e80_0000;
const MINUS = u32:0x8000_0000;
const ORIGIN = u32[4]:[F0, ...];
const FULL = rx_state::FULL_CONFIG;
const STATE = rx_setup::TEST_STATE;
const TRIANGLE = rx_setup::TEST_TRIANGLE;

// The clip coordinate of n / 16 pixels in an 8 pixel viewport: n / 64 - 1.
fn clip_of(n: s32) -> u32 { rx_fp::bits_of(rx_fp::from_fixed<u32:32>(n - s32:64, u5:6)) }

fn vertex(x: s32, y: s32, z: u32) -> u32[4] { [clip_of(x), clip_of(y), z, F1] }

fn triangle(a: u32[4], b: u32[4], c: u32[4]) -> RxPrimitive {
    RxPrimitive { position: u32[4][3]:[a, b, c], ..TRIANGLE }
}

// Row y of a block, column 0 in bit 0: pixels with a covered sample.
fn rows(r: PixelResult[8][8]) -> u8[8] {
    for (y, acc) in u32:0..u32:8 {
        let row = for (x, row) in u32:0..u32:8 {
            bit_slice_update(row, x, r[x][y].mask != u4:0)
        }(u8:0);
        update(acc, y, row)
    }(u8[8]:[u8:0, ...])
}

// All parts of a primitive together; no sample may be in two of them.
fn all_parts(state: RxState, prim: RxPrimitive) -> u4[8][8] {
    for (k, acc) in u4:0..u4:8 {
        let r = rasterize_8x8(FULL, state, prim, k);
        for (x, acc) in u32:0..u32:8 {
            for (y, acc) in u32:0..u32:8 {
                assert_eq(acc[x][y] & r[x][y].mask, u4:0);
                update(acc, (x, y), acc[x][y] | r[x][y].mask)
            }(acc)
        }(acc)
    }(zero!<u4[8][8]>())
}

fn mask_rows(m: u4[8][8]) -> u8[8] {
    for (y, acc) in u32:0..u32:8 {
        let row = for (x, row) in u32:0..u32:8 {
            bit_slice_update(row, x, m[x][y] != u4:0)
        }(u8:0);
        update(acc, y, row)
    }(u8[8]:[u8:0, ...])
}

#[test]
fn single_sample_test() {
    // (0, 0), (0, 8), (8, 0): the diagonal goes through the centres of the pixels
    // x + y = 7, which are not in this triangle.
    let r = rasterize_8x8(FULL, STATE, TRIANGLE, u4:0);
    assert_eq(rows(r), u8[8]:[0x7f, 0x3f, 0x1f, 0xf, 0x7, 0x3, 0x1, 0]);
    let p = r[1][2];
    assert_eq((p.mask, p.regs[6]), (u4:1, u32:1));
    // Centre (1.5, 2.5): b2 = 1.5 / 8, b1 = 2.5 / 8, b0 = 1/2.
    assert_eq((p.regs[0], p.regs[1], p.regs[2]), (HALF, u32:0x3ea0_0000, u32:0x3e40_0000));
    assert_eq((p.regs[4], p.regs[5]), (u32:0x3fc0_0000, u32:0x4020_0000));
    assert_eq(p.regs[7], F0);
    // The other half of the square has the diagonal.
    let other = triangle(
        vertex(s32:128, s32:0, F0), vertex(s32:0, s32:128, F0), vertex(s32:128, s32:128, F0));
    assert_eq(
        rows(rasterize_8x8(FULL, STATE, other, u4:0)),
        u8[8]:[0x80, 0xc0, 0xe0, 0xf0, 0xf8, 0xfc, 0xfe, 0xff]);
    // Look-up of a single pixel.
    assert_eq(fragment_at(FULL, STATE, TRIANGLE, u4:0, s32:1, s32:2, u2:0), p);
    assert_eq(fragment_at(FULL, STATE, TRIANGLE, u4:1, s32:1, s32:2, u2:0).mask, u4:0);
}

#[test]
fn four_samples_test() {
    let state = RxState { samples: u3:4, fs_centroid: u1:1, ..STATE };
    let r = rasterize_8x8(FULL, state, TRIANGLE, u4:0);

    // Pixel (3, 4) is on the diagonal: x + y < 1 inside the pixel holds for the samples 0
    // (0.5) and 2 (0.75), not for 1 (1.25) and 3 (1.5).
    let p = r[3][4];
    assert_eq((p.mask, p.regs[6]), (u4:0b0101, u32:0b0101));

    // The centre is on the diagonal and outside, so the centroid is sample 0:
    // (3.375, 4.125).
    assert_eq(p.regs[0], F0);
    assert_eq(p.regs[7], u32:0x3d80_0000);  // 1 - 7.5 / 8
    assert_eq(p.regs[8], u32:0x3f04_0000);  // 4.125 / 8
    assert_eq(p.regs[9], u32:0x3ed8_0000);  // 3.375 / 8
    let p = r[0][0];
    assert_eq((p.mask, p.regs[0]), (u4:0xf, p.regs[7]));
    // An early test that leaves sample 2 moves the centroid; a helper has the centre.
    let part = rx_setup::make_part(state, rx_setup::make_outline(FULL, state, TRIANGLE), u4:0);
    let regs = lane_registers(state, part, s32:3, s32:4, u4:0b0100, u2:0);
    assert_eq((regs[6], regs[8]), (u32:4, u32:0x3f14_0000));  // 4.625 / 8
    let regs = lane_registers(state, part, s32:3, s32:4, u4:0, u2:0);
    assert_eq((regs[6], regs[8]), (u32:0, regs[1]));
    // The sample mask takes samples away, and pixels with them.
    let masked = RxState { sample_mask: u4:0b1010, ..state };
    let r = rasterize_8x8(FULL, masked, TRIANGLE, u4:0);
    assert_eq((r[3][4].mask, r[0][0].mask), (u4:0, u4:0b1010));
    // Bits above the sample count do not count.
    let two = RxState { samples: u3:2, ..STATE };
    let r = rasterize_8x8(FULL, two, TRIANGLE, u4:0);
    assert_eq((r[0][0].mask, r[3][4].mask), (u4:0b11, u4:0b10));
    let none = RxState { sample_mask: u4:0b1110, ..STATE };
    assert_eq(rows(rasterize_8x8(FULL, none, TRIANGLE, u4:0)), u8[8]:[0, ...]);
}

#[test]
fn sample_shading_test() {
    let state = RxState { samples: u3:4, sample_shading: u1:1, fs_centroid: u1:1, ..STATE };
    let slope =
        triangle(vertex(s32:0, s32:0, F0), vertex(s32:0, s32:128, F0), vertex(s32:128, s32:0, F1));
    let p = rx_setup::make_part(state, rx_setup::make_outline(FULL, state, slope), u4:0);
    let mask = quad_masks(state, p, s32:2, s32:4);
    // Pixels (2, 4), (3, 4), (2, 5), (3, 5).
    assert_eq(mask, u4[4]:[0xf, 0b0101, 0b0101, 0]);
    let live = invocation_masks(state, mask, u2:3);
    assert_eq(live, u4[4]:[0b1000, 0, 0, 0]);
    let regs = quad_registers(state, p, s32:2, s32:4, live, u2:3);
    // Helper lanes get the same sample position of their own pixel.
    assert_eq((regs[0][4], regs[0][5]), (u32:0x4028_0000, u32:0x409c_0000));  // 2.625, 4.875
    assert_eq((regs[1][4], regs[1][5]), (u32:0x4068_0000, u32:0x409c_0000));  // 3.625
    assert_eq((regs[0][6], regs[1][6]), (u32:8, u32:0));
    assert_eq(regs[0][0], u32:0x3d80_0000);  // 1 - 7.5 / 8
    assert_eq((regs[0][7], regs[1][9]), (regs[0][0], regs[1][2]));
    // r3 is the depth of the sample, 2.625 / 8, and the render output adds nothing.
    assert_eq(regs[0][3], u32:0x3ea8_0000);
    assert_eq(rop_depth_offsets(state, p), u32[4]:[0, ...]);
    let plain = RxState { sample_shading: u1:0, ..state };
    assert_eq(invocation_masks(plain, mask, u2:0), mask);
}

#[test]
fn shared_edges_test() {
    // Eight triangles around an inner vertex, with corners off the pixel centres: together
    // they fill the framebuffer, each sample once.
    let state = RxState { samples: u3:4, ..STATE };
    let rim = (s32, s32)[8]:[
        (0, 0), (57, 0), (128, 0), (128, 41), (128, 128), (71, 128), (0, 128), (0, 77),
    ];
    let count = for (k, acc) in u32:0..u32:8 {
        let (ax, ay) = rim[k];
        let (bx, by) = rim[(k + u32:1) % u32:8];
        let a = vertex(ax, ay, F0);
        let b = vertex(bx, by, F0);
        let center = vertex(s32:53, s32:70, F0);
        let prim = if k[0:1] { triangle(a, b, center) } else { triangle(center, a, b) };
        let r = rasterize_8x8(FULL, state, prim, u4:0);
        for (x, acc) in u32:0..u32:8 {
            for (y, acc) in u32:0..u32:8 {
                assert_eq(acc[x][y] & r[x][y].mask, u4:0);
                update(acc, (x, y), acc[x][y] | r[x][y].mask)
            }(acc)
        }(acc)
    }(zero!<u4[8][8]>());
    assert_eq(count, u4[8][8]:[u4[8]:[u4:0xf, ...], ...]);
}

#[test]
fn clip_seam_test() {
    // Two triangles whose common edge crosses the near plane fill the rectangle behind the
    // plane, each pixel once.  z = x / 2 + 1/4 in clip space: x >= -1/2 is kept, columns 2
    // to 7.
    let a = vertex(s32:0, s32:0, MINUS | QUARTER);
    let b = vertex(s32:128, s32:0, u32:0x3f40_0000);
    let c = vertex(s32:128, s32:128, u32:0x3f40_0000);
    let d = vertex(s32:0, s32:128, MINUS | QUARTER);
    let r = mask_rows(all_parts(STATE, triangle(a, b, c)));
    let q = mask_rows(all_parts(STATE, triangle(c, d, a)));
    for (y, ()) in u32:0..u32:8 {
        assert_eq((r[y] & q[y], r[y] | q[y]), (u8:0, u8:0xfc));
    }(());
    // Without a clipper the triangle is dropped.
    let plain = rx_state::RxConfig { clip_poly: u1:0, ..FULL };
    assert_eq(rows(rasterize_8x8(plain, STATE, triangle(a, b, c), u4:0)), u8[8]:[0, ...]);
    // Depth clamp keeps all columns; the depth is held at 0, r3 only with one sample.
    let clamp = RxState { depth_clamp: u1:1, samples: u3:4, ..STATE };
    let q = rasterize_8x8(FULL, clamp, triangle(c, d, a), u4:0);
    // z = -3/16 at the centre of column 0.
    assert_eq(
        (q[0][3].mask, q[0][3].depth[0], q[0][3].regs[3]), (u4:0xf, F0, MINUS | u32:0x3e40_0000));
    let one = RxState { samples: u3:1, ..clamp };
    assert_eq(
        rx_fp::is_zero(
            rx_fp::from_bits(rasterize_8x8(plain, one, triangle(c, d, a), u4:0)[0][3].regs[3])),
        true);
}

#[test]
fn perspective_test() {
    // w = 1 at the left (x = 0) and 4 at the right (x = 8): at the middle 1/w is 5/8, so w
    // is 1.6 and the weight of the right side 1/5.
    let f4 = u32:0x4080_0000;
    let left = u32[4]:[MINUS | F1, MINUS | F1, F0, F1];
    let low = u32[4]:[MINUS | F1, u32:0x4040_0000, F0, F1];
    let right = u32[4]:[f4, MINUS | f4, F0, f4];
    let state = RxState { samples: u3:4, sample_shading: u1:1, ..STATE };
    let part = rx_setup::make_part(
        state, rx_setup::make_outline(FULL, state, triangle(left, low, right)), u4:0);

    // Sample 0 of pixel (4, 0) is at x = 4.375: 1/w = 1 - 4.375 * 3 / 32 = 0.58984375, and
    // b2 = (4.375 / 8 / 4) / 0.58984375 = 0.23178808.
    let regs = lane_registers(state, part, s32:4, s32:0, u4:1, u2:0);
    let b2 = rx_fp::from_bits(regs[2]);
    let error = rx_fp::abs(rx_fp::sub(b2, rx_fp::from_bits(u32:0x3e6d_59de)));
    assert_eq(rx_fp::less(error, rx_fp::from_bits(u32:0x3480_0000)), true);
}

#[test]
fn viewport_and_scissor_test() {
    // A triangle that covers everything, in a viewport of [2, 6) x [1.5, 7.5): its upper and
    // lower side move to 1 and 7.
    let port =
        rx_state::viewport_words(F2, u32:0x3fc0_0000, u32:0x4080_0000, u32:0x40c0_0000, F0, F1);
    let state = RxState { viewports: update(STATE.viewports, u32:0, port), ..STATE };
    let f3 = u32:0x4040_0000;
    let prim = triangle(
        [MINUS | f3, MINUS | f3, HALF, F1], [f3, MINUS | f3, HALF, F1], [F0, f3, HALF, F1]);
    let r = rasterize_8x8(FULL, state, prim, u4:0);
    assert_eq(rows(r), u8[8]:[0, 0x3c, 0x3c, 0x3c, 0x3c, 0x3c, 0x3c, 0]);
    assert_eq(r[3][3].regs[3], HALF);
    let scissor = rx_state::Scissor { x0: 0, y0: 3, x1: 4, y1: 5 };
    let cut = RxState { scissors: update(STATE.scissors, u32:0, scissor), ..state };
    assert_eq(rows(rasterize_8x8(FULL, cut, prim, u4:0)), u8[8]:[0, 0, 0, 0xc, 0xc, 0, 0, 0]);
    let small = RxState { fb_width: u16:3, fb_height: u16:3, ..state };
    assert_eq(rows(rasterize_8x8(FULL, small, prim, u4:0)), u8[8]:[0, 4, 4, 0, 0, 0, 0, 0]);
    // Coordinates of 2^20: the guard planes cut, and the parts still fill the rectangle.
    let huge = u32:0x4980_0000;
    let prim = triangle(
        [MINUS | huge, MINUS | huge, HALF, F1], [huge, MINUS | huge, HALF, F1],
        [F0, huge, HALF, F1]);
    assert_eq(mask_rows(all_parts(state, prim)), u8[8]:[0, 0x3c, 0x3c, 0x3c, 0x3c, 0x3c, 0x3c, 0]);
}

#[test]
fn depth_range_test() {
    // z = w: depth 1 everywhere.  The bias, 2^24 units of 2^-24, takes it to 2.
    let prim =
        triangle(vertex(s32:0, s32:0, F1), vertex(s32:0, s32:128, F1), vertex(s32:128, s32:0, F1));
    assert_eq(rasterize_8x8(FULL, STATE, prim, u4:0)[0][0].depth[0], F1);
    let bias = RxState {
        depth_bias_enable: u1:1,
        bias_format: rx_state::BiasFormat::D24,
        bias_constant: u32:0x4b80_0000,
        ..STATE
    };
    let p = rasterize_8x8(FULL, bias, prim, u4:0)[0][0];
    assert_eq((p.depth[0], p.regs[3]), (F2, F2));
    let limited = RxState { depth_unlimited: u1:0, ..bias };
    assert_eq(rasterize_8x8(FULL, limited, prim, u4:0)[0][0].regs[3], F1);

    // Depth clamp to a viewport from 1/2 down to 1/4: the vertices are at 1/4, r3 at 1 (one
    // sample) or 5/4 (four), the tested depth at 1/2.
    let port =
        rx_state::Viewport { z_scale: MINUS | QUARTER, z_offset: HALF, ..STATE.viewports[0] };
    let bias = RxState {
        depth_clamp: u1:1,
        bias_constant: u32:0x4b80_0000,
        viewports: update(STATE.viewports, u32:0, port),
        ..bias
    };
    let p = rasterize_8x8(FULL, bias, prim, u4:0)[0][0];
    assert_eq((p.depth[0], p.regs[3]), (HALF, F1));
    let p = rasterize_8x8(FULL, RxState { samples: u3:4, ..bias }, prim, u4:0)[0][0];
    assert_eq((p.depth[3], p.regs[3]), (HALF, u32:0x3fa0_0000));
    // Depth of each sample: z = x / 8 in window space.
    let slope =
        triangle(vertex(s32:0, s32:0, F0), vertex(s32:0, s32:128, F0), vertex(s32:128, s32:0, F1));
    let msaa = RxState { samples: u3:4, ..STATE };
    let p = rasterize_8x8(FULL, msaa, slope, u4:0)[1][1];
    assert_eq(p.depth, u32[4]:[0x3e30_0000, 0x3e70_0000, 0x3e10_0000, 0x3e50_0000]);
    assert_eq(p.regs[3], u32:0x3e40_0000);
    // -1/8, 3/8, -3/8, 1/8 pixels from the centre, times 1/8.
    let part = rx_setup::make_part(msaa, rx_setup::make_outline(FULL, msaa, slope), u4:0);
    assert_eq(
        rop_depth_offsets(msaa, part),
        u32[4]:[MINUS | u32:0x3c80_0000, 0x3d40_0000, MINUS | u32:0x3d40_0000, 0x3c80_0000]);
}

#[test]
fn line_block_test() {
    // From (1.5, 2.5) to (6.5, 2.5).
    let prim = RxPrimitive {
        kind: PrimKind::LINE,
        ..triangle(vertex(s32:24, s32:40, F0), vertex(s32:104, s32:40, F1), ORIGIN)
    };
    assert_eq(mask_rows(all_parts(STATE, prim)), u8[8]:[0, 0, 0x3e, 0, 0, 0, 0, 0]);
    // Width 3.
    let wide = RxState { line_width: u32:0x4040_0000, ..STATE };
    assert_eq(mask_rows(all_parts(wide, prim)), u8[8]:[0, 0x3e, 0x3e, 0x3e, 0, 0, 0, 0]);
    // The values change along x only, the same in both halves: 2 of 5 pixels at x = 3.5.
    let hits = for (k, hits) in u4:0..u4:2 {
        let r = rasterize_8x8(FULL, wide, prim, k);
        for (y, hits) in u32:1..u32:4 {
            let p = r[3][y];
            if p.mask == u4:0 {
                hits
            } else {
                let two_fifths = rx_fp::from_bits(u32:0x3ecc_cccd);
                let unit = rx_fp::from_bits(u32:0x3480_0000);
                let b_error = rx_fp::abs(rx_fp::sub(rx_fp::from_bits(p.regs[1]), two_fifths));
                let z_error = rx_fp::abs(rx_fp::sub(rx_fp::from_bits(p.regs[3]), two_fifths));
                assert_eq((rx_fp::less(b_error, unit), rx_fp::less(z_error, unit)), (true, true));
                assert_eq(rx_fp::less(rx_fp::abs(rx_fp::from_bits(p.regs[2])), unit), true);
                hits + u32:1
            }
        }(hits)
    }(u32:0);
    assert_eq(hits, u32:3);
    // At 45 degrees the ends are vertical: columns 1 to 5, wide along y.
    let slant = RxPrimitive {
        kind: PrimKind::LINE,
        ..triangle(vertex(s32:16, s32:16, F0), vertex(s32:96, s32:96, F0), ORIGIN)
    };
    assert_eq(mask_rows(all_parts(STATE, slant)), u8[8]:[0, 2, 4, 8, 0x10, 0x20, 0, 0]);
    // A wide line on the upper edge of the viewport is cut there, not moved.
    let top = RxPrimitive {
        kind: PrimKind::LINE,
        ..triangle(vertex(s32:0, s32:0, F0), vertex(s32:128, s32:0, F0), ORIGIN)
    };
    assert_eq(mask_rows(all_parts(wide, top)), u8[8]:[0xff, 0, 0, 0, 0, 0, 0, 0]);
}

#[test]
fn point_block_test() {
    // At (2.25, 3.5): the square [1.75, 2.75) x [3, 4) has the centre of (2, 3).
    let prim = RxPrimitive {
        kind: PrimKind::POINT,
        ..triangle(vertex(s32:36, s32:56, HALF), ORIGIN, ORIGIN)
    };
    let r = rasterize_8x8(FULL, STATE, prim, u4:0);
    assert_eq(rows(r), u8[8]:[0, 0, 0, 4, 0, 0, 0, 0]);
    // s = 1/2 + 2.5 - 2.25, t = 1/2 + 3.5 - 3.5.
    let p = r[2][3].regs;
    assert_eq((p[0], p[1], p[2], p[3]), (u32:0x3f40_0000, HALF, F0, HALF));

    // Four samples: x in [1.75, 2.75) takes sample 1 of pixel 1, and 0, 2, 3 of pixel 2.
    // With sample shading s and t are those of the sample (1.875, 3.375).
    let state = RxState { samples: u3:4, sample_shading: u1:1, ..STATE };
    let r = rasterize_8x8(FULL, state, prim, u4:0);
    // The diagonal of the square belongs to the upper right half, part 0.
    let q = rasterize_8x8(FULL, state, prim, u4:1);
    assert_eq((r[1][3].mask, r[2][3].mask), (u4:0, u4:0b1001));
    assert_eq((q[1][3].mask, q[2][3].mask), (u4:0b0010, u4:0b0100));
    let r = q;
    assert_eq((r[1][3].regs[0], r[1][3].regs[1]), (u32:0x3e00_0000, u32:0x3ec0_0000));

    // Outside of x and y a point stays, but not outside of the viewport: the centre is at
    // (8.25, 3.5), and no sample of column 8 may be drawn.
    let edge = RxPrimitive {
        kind: PrimKind::POINT,
        ..triangle(vertex(s32:132, s32:56, F0), ORIGIN, ORIGIN)
    };
    let scissor = rx_state::Scissor { x0: 0, y0: 0, x1: 12, y1: 8 };
    let wide = RxState {
        fb_width: u16:12,
        scissors: update(STATE.scissors, u32:0, scissor),
        samples: u3:4,
        ..STATE
    };
    let r = rasterize_block<u32:4, u32:8>(FULL, wide, edge, u4:1, s32:6, s32:0);
    assert_eq((r[1][3].mask, r[2][3].mask), (u4:0b0010, u4:0));
    // z > w drops it.
    let far = RxPrimitive {
        kind: PrimKind::POINT,
        ..triangle(vertex(s32:36, s32:56, F2), ORIGIN, ORIGIN)
    };
    assert_eq(rows(rasterize_8x8(FULL, STATE, far, u4:0)), u8[8]:[0, ...]);
}

#[test]
fn scan_order_test() {
    // Pixels [6, 11) x [7, 10): quads at 6, 8, 10 and rows 6, 8.
    let pixels = rx_state::PixelRect { x0: 6, x1: 11, y0: 7, y1: 10 };
    let p = Part { valid: u1:1, pixels, ..zero!<Part>() };
    let rows = (s32, s32)[6]:[(6, 6), (8, 6), (10, 6), (6, 8), (8, 8), (10, 8)];
    let last = for (i, c) in u32:0..u32:6 {
        assert_eq((c.x, c.y, c.done), ((rows[i]).0, (rows[i]).1, u1:0));
        next_quad(rx_state::RxConfig { coarse_scan: u1:0, ..FULL }, p, c)
    }(first_quad(p));
    assert_eq(last.done, u1:1);
    // Two tiles, [6, 14) and from 14 on.
    let wide = rx_state::PixelRect { x0: 7, x1: 15, y0: 7, y1: 10 };
    let p = Part { pixels: wide, ..p };
    let tiles = (s32, s32)[10]:[
        (6, 6), (8, 6), (10, 6), (12, 6), (6, 8), (8, 8), (10, 8), (12, 8), (14, 6), (14, 8),
    ];
    let last = for (i, c) in u32:0..u32:10 {
        assert_eq((c.x, c.y, c.done), ((tiles[i]).0, (tiles[i]).1, u1:0));
        next_quad(FULL, p, c)
    }(first_quad(p));
    assert_eq(last.done, u1:1);
}

#[test]
fn sample_depth_test() {
    // z = x / 3 in a viewport of 8 pixels, z_scale 8 / 3.  At pixel (3, 0): the centre is
    // 3.5 / 3; the offset is added, or a late test with sample shading goes to the sample.
    let port = rx_state::Viewport { z_scale: u32:0x402a_aaab, ..STATE.viewports[0] };
    let state = RxState { samples: u3:4, viewports: update(STATE.viewports, u32:0, port), ..STATE };
    let prim =
        triangle(vertex(s32:0, s32:0, F0), vertex(s32:0, s32:128, F0), vertex(s32:128, s32:0, F1));
    let shading = RxState { sample_shading: u1:1, ..state };
    let p = fragment_at(FULL, state, prim, u4:0, s32:3, s32:0, u2:0);
    let q = fragment_at(FULL, shading, prim, u4:0, s32:3, s32:0, u2:0);
    let part = rx_setup::make_part(state, rx_setup::make_outline(FULL, state, prim), u4:0);
    let offsets = rop_depth_offsets(state, part);
    let sum = rx_fp::add(rx_fp::from_bits(p.regs[3]), rx_fp::from_bits(offsets[0]));
    assert_eq(p.depth[0], rx_fp::bits_of(sum));
    assert_eq(q.depth[0], q.regs[3]);
    let early = RxState { early_tests: u1:1, ..shading };
    let e = fragment_at(FULL, early, prim, u4:0, s32:3, s32:0, u2:0);
    assert_eq((e.depth[0], e.regs[3]), (p.depth[0], q.regs[3]));
    // Without RX_ENABLE_MSAA both are one sample at the centre.
    let single = rx_state::RxConfig { msaa: u1:0, ..FULL };
    let p = fragment_at(single, shading, prim, u4:0, s32:3, s32:0, u2:0);
    assert_eq((p.mask, p.regs[4], p.regs[6]), (u4:1, u32:0x4060_0000, u32:1));
    assert_eq(
        p, fragment_at(FULL, RxState { samples: u3:1, ..state }, prim, u4:0, s32:3, s32:0, u2:0));
}
