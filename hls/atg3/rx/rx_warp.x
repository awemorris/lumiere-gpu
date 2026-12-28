// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Fragment warps: what one warp holds, and all warps of one primitive as a list.
//
// Sources: atg3.md section 5.3 ("Fragment Warp", "Order Numbers", "Depth to ROP",
// "Primitive Table", fl_info); ghci-1.1.md sections 12.11, 12.13 ("Order") and 12.10.3 (words 68
// and 69, operands 113, 114, 126).
//
// Lane 4 * q + l of a warp is lane l of its quad q.

import common.atg_config;
import rx.rx_fragment;
import rx.rx_setup;
import rx.rx_state;
import vf.vf_types;

type Cursor = rx_fragment::Cursor;
type Part = rx_setup::Part;
type PrimKind = vf_types::PrimKind;
type RxConfig = rx_state::RxConfig;
type RxPrimitive = rx_setup::RxPrimitive;
type RxState = rx_state::RxState;

pub const QUADS_PER_WARP = atg_config::WARP_LANES / u32:4;

const NUM_REGS = rx_fragment::NUM_REGS;

// One quad of a warp.
pub struct WarpQuad {
    x: u16,  // Pixel of lane 0; even.
    y: u16,
    sample: u2,  // The sample that it shades; 0 without sample shading.
    regs: u32[NUM_REGS][4],  // r0..r9 of the four lanes.
}

pub struct WarpHeader {
    mask: u32,  // All four lanes of each quad.
    qbc: u32,  // Lanes with r6 != 0; the others are helpers.
    front: u1,  // Operand 114.
    layer: u12,
    // What `lda` of the words 68 and 69 returns.
    layer_word: u32,
    viewport_word: u32,
    primitive_id: u32,  // Operand 113.
    seq: u16,  // ord_seq.
    view: u5,  // Operand 126.
}

// fl_info.
pub fn pack_fl_info(h: WarpHeader) -> uN[96] {
    u3:0 ++ h.primitive_id ++ h.layer ++ h.front ++ h.seq ++ h.qbc
}

// The lanes with a sample in r6, lane 0 in bit 0.
pub fn lanes_covered(live: u4[4]) -> u4 {
    (live[3] != u4:0) ++ (live[2] != u4:0) ++ (live[1] != u4:0) ++ (live[0] != u4:0)
}

pub fn make_header
    (state: RxState, prim: RxPrimitive, p: Part, primitive_id: u32, seq: u16, quads: u4, qbc: u32)
    -> WarpHeader {
    let lanes = (quads as u6) << u32:2;
    WarpHeader {
        mask: ((u33:1 << lanes) - u33:1) as u32,
        qbc,
        front: p.front,
        layer: p.layer,
        layer_word: if state.multiview {
            state.view as u32
        } else if state.layer_exported {
            prim.layer
        } else {
            u32:0
        },
        viewport_word: if state.viewport_exported { prim.viewport_index } else { u32:0 },
        primitive_id,
        seq,
        view: if state.multiview { state.view } else { u5:0 },
    }
}

pub struct RxWarp {
    header: WarpHeader,
    part: u4,  // The sub-triangle: 0, 1, ... in the fan; 0 or 1 of a line or a point.
    quads: u4,  // 1..8; the entries of `quad` after them are 0.
    quad: WarpQuad[QUADS_PER_WARP],
    // Words 0xFF8..0xFFB: sample s has the depth r3 + depth_offset[s], fp32.
    depth_offset: u32[4],
}

// One quad for the early test, with sample shading only one sample of it.  Bit and entry 4 * l + s are sample s of lane l; the depth
// of a sample that is not in the mask is 0.
pub struct RxTest { x: u16, y: u16, layer: u12, front: u1, mask: u16, depth: u32[16] }

pub fn pack_masks(m: u4[4]) -> u16 { m[3] ++ m[2] ++ m[1] ++ m[0] }

pub fn unpack_masks(m: u16) -> u4[4] { [m[0:4], m[4:8], m[8:12], m[12:16]] }

pub fn test_request
    (state: RxState, prim: RxPrimitive, p: Part, x: s32, y: s32, mask: u4[4]) -> RxTest {
    let port = rx_state::select_viewport(state, prim.viewport_index);
    let d = rx_fragment::quad_depths(state, p, port, x, y, mask);
    RxTest {
        x: x as u16,
        y: y as u16,
        layer: p.layer,
        front: p.front,
        mask: pack_masks(mask),
        depth: d[0] ++ d[1] ++ d[2] ++ d[3],
    }
}

// Answers of an early test that depend on the place of the sample only, for comparisons
// with another implementation that uses the same rule.
pub enum TestRule : u2 {
    KEEP_ALL = 0,
    DROP_ODD = 1,  // Drop sample s of pixel (x, y) when x + y + s is odd.
    DROP_ALL = 2,
}

// The samples of a request that survive, packed as its mask.
pub fn test_answer(rule: TestRule, t: RxTest) -> u16 {
    // Lanes 0 and 3 have x + y even, as lane 0 has both even.
    let even_samples = u16:0x5aa5;
    match rule {
        TestRule::KEEP_ALL => t.mask,
        TestRule::DROP_ODD => t.mask & even_samples,
        _ => u16:0,
    }
}

// The warps of one primitive in the order in which they leave, and the requests for early
// tests in their order (none with late tests).
pub struct WarpList<N: u32, T: u32> {
    complete: u1,  // 0: N warps, T requests or the steps were not enough.
    count: u32,
    warp: RxWarp[N],
    test_count: u32,
    test: RxTest[T],
}

struct Walk<N: u32, T: u32> {
    list: WarpList<N, T>,
    lost: u1,  // Something did not fit.
    part: u4,
    p: Part,
    cursor: Cursor,
    covered: u4[4],  // Of the quad at the cursor, from sample 1 on.
    sample: u3,
    open: RxWarp,  // The warp that is being filled.
}

fn add_warp<N: u32, T: u32>(w: Walk<N, T>) -> Walk<N, T> {
    let list = if w.list.count < N {
        WarpList<N, T> {
            count: w.list.count + u32:1,
            warp: update(w.list.warp, w.list.count, w.open),
            ..w.list
        }
    } else {
        w.list
    };
    Walk<N, T> { list, lost: w.lost || w.list.count >= N, open: zero!<RxWarp>(), ..w }
}

fn append_request<N: u32, T: u32>(w: Walk<N, T>, t: RxTest) -> Walk<N, T> {
    let list = if w.list.test_count < T {
        WarpList<N, T> {
            test_count: w.list.test_count + u32:1,
            test: update(w.list.test, w.list.test_count, t),
            ..w.list
        }
    } else {
        w.list
    };
    Walk<N, T> { list, lost: w.lost || w.list.test_count >= T, ..w }
}

// All warps of one primitive.  `rule` answers the early tests when `state` has them.
// `primitive_id` is the number that the program sees, and the first warp gets the order
// number `first_seq`.  One of the STEPS looks at one quad for one sample, or goes to the
// next sub-triangle; a primitive needs at most (quads in its bounding boxes) * (1, or the
// sample count with sample shading) + 9.
pub fn primitive_warps<N: u32, T: u32, STEPS: u32>
    (config: RxConfig, state: RxState, prim: RxPrimitive, primitive_id: u32, first_seq: u16,
     rule: TestRule) -> WarpList<N, T> {
    let state = rx_state::effective_state(config, state);
    let outline = rx_setup::make_outline(config, state, prim);
    let p = rx_setup::make_part(state, outline, u4:0);
    let start = Walk<N, T> { p, cursor: rx_fragment::first_quad(p), ..zero!<Walk<N, T>>() };
    let (end, done) = for (_, (w, done)) in u32:0..STEPS {
        if done {
            (w, done)
        } else if w.cursor.done {
            // End of the sub-triangle: the warp leaves, also when it is not full.
            let w = if w.open.quads != u4:0 { add_warp(w) } else { w };
            let part = w.part + u4:1;
            if part >= outline.parts {
                (w, true)
            } else {
                let p = rx_setup::make_part(state, outline, part);
                (Walk<N, T> { part, p, cursor: rx_fragment::first_quad(p), ..w }, false)
            }
        } else {
            let (x, y) = (w.cursor.x, w.cursor.y);
            let sample = w.sample as u2;
            // With sample shading each sample is tested on its own, just before it is shaded.
            let first = w.sample == u3:0;
            let covered = if first { rx_fragment::quad_masks(state, w.p, x, y) } else { w.covered };
            let mask = rx_fragment::invocation_masks(state, covered, sample);
            let (w, live) = if state.early_tests && !rx_fragment::quad_empty(mask) {
                let t = test_request(state, prim, w.p, x, y, mask);
                (append_request(w, t), unpack_masks(test_answer(rule, t)))
            } else {
                (w, mask)
            };
            let next_sample = w.sample + u3:1;
            let quad_end = next_sample >= rx_fragment::invocations(state);
            let cursor =
                if quad_end { rx_fragment::next_quad(config, w.p, w.cursor) } else { w.cursor };
            let sample_after = if quad_end { u3:0 } else { next_sample };
            let w = Walk<N, T> { cursor, sample: sample_after, covered, ..w };
            if rx_fragment::quad_empty(live) {
                (w, false)
            } else {
                // A full warp leaves when the next quad comes.
                let w = if w.open.quads == QUADS_PER_WARP as u4 { add_warp(w) } else { w };
                let quad = WarpQuad {
                    x: x as u16,
                    y: y as u16,
                    sample: if state.sample_shading { sample } else { u2:0 },
                    regs: rx_fragment::quad_registers(state, w.p, x, y, live, sample),
                };
                let lanes = (lanes_covered(live) as u32) << ((w.open.quads as u32) << u32:2);
                let quads = w.open.quads + u4:1;
                let header = make_header(
                    state, prim, w.p, primitive_id, first_seq + (w.list.count as u16), quads,
                    w.open.header.qbc | lanes);
                let open = RxWarp {
                    header,
                    part: w.part,
                    quads,
                    quad: update(w.open.quad, w.open.quads, quad),
                    depth_offset: rx_fragment::rop_depth_offsets(state, w.p),
                };
                (Walk<N, T> { open, ..w }, false)
            }
        }
    }((start, false));
    WarpList<N, T> { complete: done && !end.lost, ..end.list }
}

// The same with fixed sizes, enough for a primitive inside 16 x 16 pixels with one
// sub-triangle and no sample shading.
pub fn primitive_warps_16x16
    (config: RxConfig, state: RxState, prim: RxPrimitive, primitive_id: u32, first_seq: u16,
     rule: TestRule) -> WarpList<u32:8, u32:64> {
    primitive_warps<u32:8, u32:64, u32:73>(config, state, prim, primitive_id, first_seq, rule)
}

// r0..r9 of one lane of a warp.
pub fn warp_lane(w: RxWarp, lane: u5) -> u32[NUM_REGS] { w.quad[lane[2:5]].regs[lane[0:2]] }

pub struct Place { found: u1, warp: u32, lane: u5 }

// The warp and the lane that have sample `sample` of the pixel (x, y) in r6, wherever the
// order of the quads put it.  No sample is in two lanes.
pub fn find_sample<N: u32, T: u32>(list: WarpList<N, T>, x: u16, y: u16, sample: u2) -> Place {
    for (i, acc) in u32:0..N {
        for (q, acc) in u32:0..QUADS_PER_WARP {
            let w = list.warp[i];
            let quad = w.quad[q];
            let lane = y[0:1] ++ x[0:1];
            let hit = i < list.count && q < (w.quads as u32) && quad.x == (x & u16:0xfffe) &&
                      quad.y == (y & u16:0xfffe) && quad.regs[lane][6][sample as u32+:u1];
            if hit { Place { found: u1:1, warp: i, lane: (q as u3) ++ lane } } else { acc }
        }(acc)
    }(zero!<Place>())
}

const F0 = u32:0;
const F1 = u32:0x3f80_0000;
const MINUS = u32:0x8000_0000;
const FULL = rx_state::FULL_CONFIG;
const STATE = rx_setup::TEST_STATE;
const KEEP = TestRule::KEEP_ALL;
const TRIANGLE = rx_setup::TEST_TRIANGLE;

#[test]
fn pack_fl_info_test() {
    let h = WarpHeader {
        primitive_id: u32:0x1234_5678,
        layer: u12:0xabc,
        front: u1:1,
        seq: u16:0x8001,
        qbc: u32:0xf,
        ..zero!<WarpHeader>()
    };
    let info = pack_fl_info(h);
    assert_eq(info[0:32], u32:0xf);
    assert_eq(info[32:48], u16:0x8001);
    assert_eq(info[48:49], u1:1);
    assert_eq(info[49:61], u12:0xabc);
    assert_eq(info[61:93], u32:0x1234_5678);
    assert_eq(info[93:96], u3:0);
}

#[test]
fn triangle_warps_test() {
    // The upper left half of 8 x 8 pixels: 10 quads, 4, 3, 2 and 1 in the rows.
    let l = primitive_warps<u32:3, u32:1, u32:32>(FULL, STATE, TRIANGLE, u32:5, u16:0xffff, KEEP);
    assert_eq((l.count, l.complete), (u32:2, u1:1));
    let a = l.warp[0];
    let b = l.warp[1];
    assert_eq((a.quads, b.quads, a.part, b.part), (u4:8, u4:2, u4:0, u4:0));
    assert_eq((a.header.mask, a.header.qbc), (u32:0xffff_ffff, u32:0xf1ff_1fff));
    assert_eq((b.header.mask, b.header.qbc), (u32:0xff, u32:0x11));
    // The number goes up by one for each warp and wraps.
    assert_eq((a.header.seq, b.header.seq), (u16:0xffff, u16:0));
    assert_eq((b.header.primitive_id, b.header.front), (u32:5, u1:1));
    assert_eq((a.quad[6].x, a.quad[6].y, b.quad[1].x, b.quad[1].y), (u16:4, u16:2, u16:0, u16:6));
    // The last lane of quad 4, pixel (1, 3).
    let r = warp_lane(a, u5:19);
    assert_eq((r[4], r[5], r[6]), (u32:0x3fc0_0000, u32:0x4060_0000, u32:1));
    assert_eq(find_sample(l, u16:1, u16:3, u2:0), Place { found: u1:1, warp: u32:0, lane: u5:19 });
    assert_eq(find_sample(l, u16:0, u16:7, u2:0), zero!<Place>());
    assert_eq(find_sample(l, u16:0, u16:6, u2:0), Place { found: u1:1, warp: u32:1, lane: u5:4 });
    // Not enough room is reported.
    let short = primitive_warps<u32:1, u32:1, u32:32>(FULL, STATE, TRIANGLE, u32:5, u16:0, KEEP);
    assert_eq((short.count, short.complete), (u32:1, u1:0));
    let short = primitive_warps<u32:3, u32:1, u32:8>(FULL, STATE, TRIANGLE, u32:5, u16:0, KEEP);
    assert_eq(short.complete, u1:0);
    // A primitive that covers nothing.
    let discard = RxState { rasterizer_discard: u1:1, ..STATE };
    let none = primitive_warps<u32:1, u32:1, u32:2>(FULL, discard, TRIANGLE, u32:5, u16:0, KEEP);
    assert_eq((none.count, none.complete), (u32:0, u1:1));
}

#[test]
fn scan_order_test() {
    // Columns 4 to 13 and rows 4 to 7, all covered.  The first tile begins at column 4.
    let scissor = rx_state::Scissor { x0: 4, y0: 4, x1: 14, y1: 8 };
    let port = rx_state::Viewport {
        x_scale: 0x4180_0000,
        x_offset: 0x4180_0000,
        y_scale: 0x4180_0000,
        y_offset: 0x4180_0000,
        ..STATE.viewports[0]
    };
    let state = RxState {
        fb_width: u16:32,
        fb_height: u16:32,
        viewports: update(STATE.viewports, u32:0, port),
        scissors: update(STATE.scissors, u32:0, scissor),
        ..STATE
    };
    let l = primitive_warps<u32:2, u32:1, u32:16>(FULL, state, TRIANGLE, u32:0, u16:0, KEEP);
    let (a, b) = (l.warp[0].quad, l.warp[1].quad);
    assert_eq((l.complete, l.count, l.warp[1].quads), (u1:1, u32:2, u4:2));
    assert_eq(
        [(a[0].x, a[0].y), (a[3].x, a[3].y), (a[4].x, a[4].y), (b[0].x, b[0].y), (b[1].x, b[1].y)],
        (u16, u16)[5]:[(4, 4), (10, 4), (4, 6), (12, 4), (12, 6)]);
    let plain = rx_state::RxConfig { coarse_scan: u1:0, ..FULL };
    let l = primitive_warps<u32:2, u32:1, u32:16>(plain, state, TRIANGLE, u32:0, u16:0, KEEP);
    let (a, b) = (l.warp[0].quad, l.warp[1].quad);
    assert_eq(
        [(a[0].x, a[0].y), (a[3].x, a[3].y), (a[4].x, a[4].y), (b[0].x, b[0].y), (b[1].x, b[1].y)],
        (u16, u16)[5]:[(4, 4), (10, 4), (12, 4), (10, 6), (12, 6)]);
}

#[test]
fn samples_test() {
    // Depth x / 8 at the pixels 2 and 3 of the rows 4 and 5.
    let right = u32[4]:[F1, MINUS | F1, F1, F1];
    let prim = RxPrimitive { position: update(TRIANGLE.position, u32:2, right), ..TRIANGLE };
    let scissor = rx_state::Scissor { x0: 2, y0: 4, x1: 4, y1: 6 };
    let state = RxState {
        scissors: update(STATE.scissors, u32:0, scissor),
        samples: u3:4,
        multiview: u1:1,
        view: u5:3,
        layer_count: u12:1,
        ..STATE
    };
    let l = primitive_warps<u32:1, u32:1, u32:4>(FULL, state, prim, u32:0, u16:0, KEEP);
    let w = l.warp[0];
    assert_eq((l.complete, w.quads, w.header.qbc), (u1:1, u4:1, u32:0b0111));

    // r3 of the centre and the offsets of the samples: 2.5 / 8, and -1/8, 3/8, -3/8, 1/8
    // pixels times 1/8.
    assert_eq(warp_lane(w, u5:0)[3], u32:0x3ea0_0000);
    assert_eq(
        w.depth_offset,
        u32[4]:[MINUS | u32:0x3c80_0000, 0x3d40_0000, MINUS | u32:0x3d40_0000, 0x3c80_0000]);
    // In a multiview replay the layer and word 68 are the view.
    assert_eq((w.header.layer, w.header.layer_word, w.header.view), (u12:3, u32:3, u5:3));
    // One quad for each sample that is covered, in the order of the numbers.
    let shading = RxState { sample_shading: u1:1, sample_mask: u4:0b1101, ..state };
    let l = primitive_warps<u32:1, u32:1, u32:8>(FULL, shading, prim, u32:0, u16:0, KEEP);
    let w = l.warp[0];
    assert_eq((l.complete, w.quads), (u1:1, u4:3));
    assert_eq((w.quad[0].sample, w.quad[1].sample, w.quad[2].sample), (u2:0, u2:2, u2:3));
    // Only lane 0 has sample 3; lanes 1 and 2 have 0 and 2.
    assert_eq(w.header.qbc, u32:0x177);
    assert_eq(w.depth_offset, u32[4]:[0, ...]);
    assert_eq(find_sample(l, u16:3, u16:4, u2:2), Place { found: u1:1, warp: u32:0, lane: u5:5 });
    assert_eq(find_sample(l, u16:3, u16:4, u2:3).found, u1:0);
}

#[test]
fn line_warps_test() {
    // The two halves of a line of width 4 are two sub-triangles with a warp each.
    let line = RxPrimitive {
        kind: PrimKind::LINE,
        position: u32[4][3]:[[MINUS | F1, F0, F0, F1], [F1, F0, F0, F1], [F0, ...]],
        ..TRIANGLE
    };
    let state = RxState { line_width: u32:0x4080_0000, ..STATE };
    let l = primitive_warps<u32:2, u32:1, u32:32>(FULL, state, line, u32:9, u16:7, KEEP);
    assert_eq((l.count, l.complete), (u32:2, u1:1));
    assert_eq((l.warp[0].part, l.warp[1].part), (u4:0, u4:1));
    assert_eq((l.warp[0].header.seq, l.warp[1].header.seq), (u16:7, u16:8));
    // Rows 2 to 5, each pixel once.
    for (x, ()) in u32:0..u32:8 {
        for (y, ()) in u32:0..u32:8 {
            let place = find_sample(l, x as u16, y as u16, u2:0);
            assert_eq(place.found, y >= u32:2 && y < u32:6);
        }(());
    }(());
}

#[test]
fn state_writes_test() {
    // The same warps from STATE writes as from a record: an 8 x 8 framebuffer with a
    // viewport and a scissor over all of it.
    let f4 = u32:0x4080_0000;
    let writes = rx_state::StateWrite[14]:[
        rx_state::StateWrite { index: 0x065, value: 0 },
        rx_state::StateWrite { index: 0x050, value: f4 },
        rx_state::StateWrite { index: 0x051, value: f4 },
        rx_state::StateWrite { index: 0x052, value: f4 },
        rx_state::StateWrite { index: 0x053, value: f4 },
        rx_state::StateWrite { index: 0x054, value: F1 },
        rx_state::StateWrite { index: 0x055, value: F0 },
        rx_state::StateWrite { index: 0x056, value: 0 },
        rx_state::StateWrite { index: 0x057, value: 0x0008_0008 },
        rx_state::StateWrite { index: 0x05a, value: 0x8 },
        rx_state::StateWrite { index: 0x05b, value: 0 },
        rx_state::StateWrite { index: 0x05e, value: 0 },
        rx_state::StateWrite { index: 0x05f, value: 0 },
        rx_state::StateWrite { index: 0x073, value: 0x0008_0008 },
    ];
    let state = rx_state::write_states(rx_state::RESET_STATE, writes);
    let a = primitive_warps_16x16(FULL, state, TRIANGLE, u32:1, u16:2, KEEP);
    assert_eq(a, primitive_warps_16x16(FULL, STATE, TRIANGLE, u32:1, u16:2, KEEP));
    assert_eq((a.count, a.complete), (u32:2, u1:1));
}

#[test]
fn early_warps_test() {
    // Pixels (0, 0) to (3, 1), both quads covered.
    let scissor = rx_state::Scissor { x0: 0, y0: 0, x1: 4, y1: 2 };
    let state = RxState {
        early_tests: u1:1,
        samples: u3:4,
        scissors: update(STATE.scissors, u32:0, scissor),
        ..STATE
    };
    let all = primitive_warps<u32:1, u32:2, u32:8>(
        FULL, state, TRIANGLE, u32:0, u16:0, TestRule::KEEP_ALL);
    assert_eq((all.complete, all.count, all.test_count), (u1:1, u32:1, u32:2));
    assert_eq((all.test[1].x, all.test[1].y, all.test[1].mask), (u16:2, u16:0, u16:0xffff));
    let odd = primitive_warps<u32:1, u32:2, u32:8>(
        FULL, state, TRIANGLE, u32:0, u16:0, TestRule::DROP_ODD);
    assert_eq((odd.test, odd.warp[0].quads), (all.test, u4:2));
    // x + y is even in lanes 0 and 3, which keep the samples 0 and 2.
    for (lane, ()) in u32:0..u32:8 {
        let even = lane[0:1] == lane[1:2];
        assert_eq(
            (warp_lane(odd.warp[0], lane as u5))[6], if even { u32:0b0101 } else { u32:0b1010 });
    }(());
    // With one sample two lanes of each quad are helpers.
    let single = rx_state::RxConfig { msaa: u1:0, ..FULL };
    let odd = primitive_warps<u32:1, u32:2, u32:8>(
        single, state, TRIANGLE, u32:0, u16:0, TestRule::DROP_ODD);
    assert_eq((odd.warp[0].header.mask, odd.warp[0].header.qbc), (u32:0xff, u32:0x99));
    assert_eq(odd.test[0].mask, u16:0x1111);
    // With sample shading each quad is tested and runs once for each sample.
    let shading = RxState { sample_shading: u1:1, ..state };
    let odd = primitive_warps<u32:1, u32:8, u32:10>(
        FULL, shading, TRIANGLE, u32:0, u16:0, TestRule::DROP_ODD);
    assert_eq((odd.complete, odd.test_count, odd.warp[0].quads), (u1:1, u32:8, u4:8));
    assert_eq((odd.test[0].mask, odd.test[3].mask), (u16:0x1111, u16:0x8888));
    assert_eq((odd.test[4].x, odd.test[4].mask), (u16:2, u16:0x1111));
    assert_eq(odd.warp[0].header.qbc, u32:0x6969_6969);
    let none = primitive_warps<u32:1, u32:2, u32:8>(
        FULL, state, TRIANGLE, u32:0, u16:0, TestRule::DROP_ALL);
    assert_eq((none.complete, none.count, none.test), (u1:1, u32:0, all.test));
    // Room for one request only.
    let short = primitive_warps<u32:1, u32:1, u32:8>(
        FULL, state, TRIANGLE, u32:0, u16:0, TestRule::KEEP_ALL);
    assert_eq((short.complete, short.test_count), (u1:0, u32:1));
}
