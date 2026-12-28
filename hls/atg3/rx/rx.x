// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// RX, the rasterizer: turns primitives into fragment warps.
//
// Sources: atg3.md section 5.3, section 1.4 items 3 to 5 (post-transform buffer, warp
// launch, early tests) and section 1.3 item 4 (abort); ghci-1.1.md sections 12.11 to
// 12.13.  The rules of each step are in the other files:
//
//   rx_state.x     STATE words, viewport, scissor and layer of a primitive
//   rx_clip.x      clipper, window transform
//   rx_setup.x     primitive -> sub-triangles, cull, depth bias
//   rx_coverage.x  samples inside a sub-triangle
//   rx_interp.x    planes, barycentrics, bias
//   rx_fragment.x  masks, depths and registers of a quad, order of the quads
//   rx_warp.x      header of a warp; all warps of one primitive as a list
//   rx_fp.x        the arithmetic under them
//
// What comes in
//   input     STATE writes, or a whole state in one record; then DRAW, the primitives of
//             the draw in order, and DRAW_END.  A STATE write in the middle of a draw takes
//             effect for the primitives after it.  A primitive comes only after its vertex
//             warp has ended.
//   abort     true when sess_abort rises, false when it falls.
//   pt_rsp, tested, grant
//             One answer to each request, but none after sess_abort has risen.
//
// What goes out
//   For each warp:
//     1. slot_request; the RX waits for the grant.
//     2. the primitive table: 4 words of position for each vertex that the primitive has,
//        their varyings, 0 at 0xFFF, with 2 or 4 samples the depth offsets, the layer, the
//        viewport number.
//     3. 1 to 8 quad records, quad 0 first.
//     4. launch.
//   free, once for each primitive, after its last warp, also when it covers nothing: the
//   post-transform entries that nobody needs any more.
//   idle, once for each draw, after everything else, or when an abort has ended it.  The
//   work of the shader unit and the render output may still go on.
//
// Early tests
//   Each quad goes to the depth and stencil test before it enters a warp; with sample
//   shading it goes once for each sample, with that sample alone.  A quad without
//   a surviving sample is dropped; other lanes that lose all their samples stay as helper
//   lanes.  Who changes EARLY_Z between two draws waits for the render output; the RX does
//   not.
//
// Abort
//   While sess_abort is high the RX takes no input.  It drops the draw at work at once, does
//   not wait for answers, and gives back neither entries nor slots.  The order number
//   stays, and the state too.

import common.atg_config;
import rx.rx_fragment;
import rx.rx_setup;
import rx.rx_state;
import rx.rx_warp;
import vf.vf_types;

type Cursor = rx_fragment::Cursor;
type Outline = rx_setup::Outline;
type Part = rx_setup::Part;
type PrimKind = vf_types::PrimKind;
type PtEntry = uN[atg_config::PT_ENTRY_W];
type RxConfig = rx_state::RxConfig;
type RxPrimitive = rx_setup::RxPrimitive;
type RxState = rx_state::RxState;
type RxTest = rx_warp::RxTest;
type StateWrite = rx_state::StateWrite;
type VfPrimitive = vf_types::VfPrimitive;
type WarpHeader = rx_warp::WarpHeader;
type WarpQuad = rx_warp::WarpQuad;

const QUADS_PER_WARP = rx_warp::QUADS_PER_WARP;

// Words of a post-transform entry (atg3.md section 1.4 item 3).
const PT_LAYER = u7:68;
const PT_VIEWPORT = u7:69;
const PT_PRIMITIVE_ID = u7:70;

// Addresses of the primitive table; the varyings are at 64 * vertex + word.
const TABLE_POSITION = u12:0xf00;
const TABLE_LAYER = u12:0xf44;
const TABLE_VIEWPORT = u12:0xf45;
const TABLE_DEPTH_OFFSET = u12:0xff8;
const TABLE_ZERO = u12:0xfff;

pub enum RxOp : u3 {
    STATE = 0,
    RECORD = 1,
    DRAW = 2,
    PRIMITIVE = 3,
    DRAW_END = 4,
}

pub struct RxInput {
    op: RxOp,
    write: StateWrite,  // Of STATE.
    state: RxState,  // Of RECORD.
    primitive: VfPrimitive,  // Of PRIMITIVE.
}

pub struct PtRequest { entry: PtEntry, word: u7 }

// free[j]: entry[j] is free again.
pub struct PtFree { entry: PtEntry[3], free: u3 }

// One word of the primitive table of the granted warp.
pub struct RxTableWrite { address: u12, data: u32 }

// Lanes 4 * slot .. 4 * slot + 3 of the granted warp.
pub struct RxQuad { slot: u3, quad: WarpQuad }

enum Phase : u4 {
    IDLE = 0,
    NEXT = 1,  // Take the next record of the draw.
    READ = 2,  // Read what the setup needs from the post-transform buffer.
    OUTLINE = 3,  // Clip.
    PART = 4,  // Set up one sub-triangle.
    SCAN = 5,  // One quad position.
    TEST = 6,  // Early tests of one quad, or of one sample of it.
    EMIT = 7,  // One quad into the warp, or none for this sample.
    SLOT = 8,
    GRANT = 9,
    POSITIONS = 10,  // The primitive table.
    VARYINGS = 11,
    SYSTEM = 12,
    LAUNCH = 13,
    FREE = 14,
    ABORTED = 15,  // Until sess_abort falls.
}

struct Proc {
    phase: Phase,
    asked: u1,  // READ, VARYINGS, TEST: the request is out, wait for the answer.
    state: RxState,
    record: VfPrimitive,
    primitive: RxPrimitive,
    primitive_id: u32,
    vertex: u2,  // Cursor of READ, POSITIONS and VARYINGS; `word` also of SYSTEM.
    word: u7,
    outline: Outline,
    part: u4,  // The sub-triangle at work.
    shape: Part,
    cursor: Cursor,  // Next quad position.
    quad_x: s32,  // The quad between SCAN and EMIT.
    quad_y: s32,
    alive: u4[4],  // Its samples; TEST takes away those that fail.
    sample: u3,  // Next sample to test and shade; without sample shading 0, then 1.
    flush: u1,  // The sub-triangle ends: LAUNCH goes on to the next one.
    open: u1,  // A warp is granted.
    quads: u4,  // Quads in it.
    qbc: u32,
    seq: u16,  // Of the next warp.
}

fn vertex_count(kind: PrimKind) -> u2 {
    match kind {
        PrimKind::POINT => u2:1,
        PrimKind::LINE => u2:2,
        _ => u2:3,
    }
}

// `alive` after the test of the samples `tested`, of which `passed` survive.
fn keep_passed(alive: u4[4], tested: u4[4], passed: u4[4]) -> u4[4] {
    for (i, acc) in u32:0..u32:4 {
        update(acc, i, alive[i] & (passed[i] | !tested[i]))
    }(alive)
}

// Word k of the last part of the table, k = 0..6, and whether it is written.
fn system_word(state: RxState, h: WarpHeader, offsets: u32[4], k: u3) -> (bool, RxTableWrite) {
    match k {
        u3:0 => (true, RxTableWrite { address: TABLE_ZERO, data: u32:0 }),
        u3:5 => (true, RxTableWrite { address: TABLE_LAYER, data: h.layer_word }),
        u3:6 => (true, RxTableWrite { address: TABLE_VIEWPORT, data: h.viewport_word }),
        _ => {
            let s = (k - u3:1) as u2;
            (
                state.samples != u3:1,
                RxTableWrite { address: TABLE_DEPTH_OFFSET + (s as u12), data: offsets[s] },
            )
        },
    }
}

// CLIP_POLY is RX_ENABLE_CPOLY, COARSE_SCAN is RX_COARSE_SCAN, MSAA is RX_ENABLE_MSAA.
pub proc Rx<CLIP_POLY: u1, COARSE_SCAN: u1, MSAA: u1> {
    input_r: chan<RxInput> in;
    abort_r: chan<bool> in;
    idle_s: chan<()> out;
    pt_req_s: chan<PtRequest> out;
    pt_rsp_r: chan<u32> in;
    pt_free_s: chan<PtFree> out;
    test_s: chan<RxTest> out;
    tested_r: chan<u16> in;
    slot_request_s: chan<()> out;
    grant_r: chan<()> in;
    table_s: chan<RxTableWrite> out;
    quad_s: chan<RxQuad> out;
    launch_s: chan<WarpHeader> out;

    config(input_r: chan<RxInput> in, abort_r: chan<bool> in, idle_s: chan<()> out,
           pt_req_s: chan<PtRequest> out, pt_rsp_r: chan<u32> in, pt_free_s: chan<PtFree> out,
           test_s: chan<RxTest> out, tested_r: chan<u16> in, slot_request_s: chan<()> out,
           grant_r: chan<()> in, table_s: chan<RxTableWrite> out, quad_s: chan<RxQuad> out,
           launch_s: chan<WarpHeader> out) {
        (
            input_r, abort_r, idle_s, pt_req_s, pt_rsp_r, pt_free_s, test_s, tested_r,
            slot_request_s, grant_r, table_s, quad_s, launch_s,
        )
    }

    init { Proc { state: rx_state::RESET_STATE, ..zero!<Proc>() } }

    next(p: Proc) {
        let config = RxConfig { clip_poly: CLIP_POLY, coarse_scan: COARSE_SCAN, msaa: MSAA };
        let state = rx_state::effective_state(config, p.state);
        let shape = p.shape;

        let (tok, level, changed) = recv_if_non_blocking(join(), abort_r, true, false);
        let rise = changed && level;
        let fall = changed && !level;
        let phase = if rise { Phase::ABORTED } else { p.phase };

        // Records.
        let take = phase == Phase::IDLE || phase == Phase::NEXT;
        let (tok, input, got_input) = recv_if_non_blocking(tok, input_r, take, zero!<RxInput>());
        let draw_end = got_input && input.op == RxOp::DRAW_END && phase == Phase::NEXT;

        // Words 68 to 70 of vertex 0, then the positions; for the table the varyings.
        let reading = phase == Phase::READ;
        let positions = phase == Phase::POSITIONS;
        let varyings = phase == Phase::VARYINGS && state.varying_words != u7:0;
        let last_vertex = p.vertex + u2:1 == vertex_count(p.record.kind);
        let pt = reading || varyings;
        let request = PtRequest {
            entry: p.record.vertex[p.vertex],
            word: if varyings { p.word + u7:4 } else { p.word },
        };
        let tok = send_if(tok, pt_req_s, pt && !p.asked, request);
        let (tok, data, got_data) = recv_if_non_blocking(tok, pt_rsp_r, pt && p.asked, u32:0);

        // The primitive table.
        let header =
            rx_warp::make_header(state, p.primitive, shape, p.primitive_id, p.seq, p.quads, p.qbc);
        let (table_valid, table) = if positions {
            let address = TABLE_POSITION + ((p.vertex ++ p.word[0:2]) as u12);
            (true, RxTableWrite { address, data: p.primitive.position[p.vertex][p.word as u2] })
        } else if varyings {
            (got_data, RxTableWrite { address: (p.vertex ++ p.word[0:6]) as u12, data })
        } else if phase == Phase::SYSTEM {
            system_word(state, header, rx_fragment::rop_depth_offsets(state, shape), p.word as u3)
        } else {
            (false, zero!<RxTableWrite>())
        };
        let tok = send_if(tok, table_s, table_valid, table);

        // Sub-triangles and quads.
        let outline = if phase == Phase::OUTLINE {
            rx_setup::make_outline(config, state, p.primitive)
        } else {
            p.outline
        };
        let set_up = phase == Phase::PART && p.part < p.outline.parts;
        let new_shape = if set_up { rx_setup::make_part(state, p.outline, p.part) } else { shape };
        let scan = phase == Phase::SCAN && !p.cursor.done;
        let scan_end = phase == Phase::SCAN && p.cursor.done;
        let mask = if scan {
            rx_fragment::quad_masks(state, shape, p.cursor.x, p.cursor.y)
        } else {
            u4[4]:[u4:0, ...]
        };
        let found = scan && !rx_fragment::quad_empty(mask);

        // The samples of the quad that are tested and shaded together.
        let sample = p.sample as u2;
        let samples_end = p.sample >= rx_fragment::invocations(state);
        let live = rx_fragment::invocation_masks(state, p.alive, sample);
        let shade = !samples_end && !rx_fragment::quad_empty(live);

        // Early tests.
        let testing = phase == Phase::TEST && shade;
        let test = if testing && !p.asked {
            rx_warp::test_request(state, p.primitive, shape, p.quad_x, p.quad_y, live)
        } else {
            zero!<RxTest>()
        };
        let tok = send_if(tok, test_s, testing && !p.asked, test);
        let (tok, passed, got_passed) =
            recv_if_non_blocking(tok, tested_r, testing && p.asked, u16:0);

        // One quad for each pass of EMIT that finds work and room.
        let wanted = phase == Phase::EMIT && shade;
        let emit = wanted && p.open && p.quads != QUADS_PER_WARP as u4;
        let skip = (phase == Phase::EMIT || phase == Phase::TEST) && !samples_end && !shade;
        let quad = if emit {
            WarpQuad {
                x: p.quad_x as u16,
                y: p.quad_y as u16,
                sample: if state.sample_shading { sample } else { u2:0 },
                regs: rx_fragment::quad_registers(state, shape, p.quad_x, p.quad_y, live, sample),
            }
        } else {
            zero!<WarpQuad>()
        };
        let tok = send_if(tok, quad_s, emit, RxQuad { slot: p.quads as u3, quad });

        // The warp.
        let tok = send_if(tok, slot_request_s, phase == Phase::SLOT, ());
        let (tok, _, got_grant) = recv_if_non_blocking(tok, grant_r, phase == Phase::GRANT, ());
        let launching = phase == Phase::LAUNCH;
        let tok = send_if(tok, launch_s, launching, header);

        let tok = send_if(
            tok, pt_free_s, phase == Phase::FREE,
            PtFree { entry: p.record.vertex, free: p.record.free });
        let dropped = rise && p.phase != Phase::IDLE && p.phase != Phase::ABORTED;
        send_if(tok, idle_s, draw_end || dropped, ());

        // The cursor over the vertices and their words.
        let step = positions || got_data;
        let last_word =
            if varyings { p.word + u7:1 == state.varying_words } else { p.word == u7:3 };
        let last = step && last_vertex && last_word;

        let next_phase = match phase {
            Phase::IDLE => if got_input && input.op == RxOp::DRAW {
                Phase::NEXT
            } else {
                Phase::IDLE
            },
            Phase::NEXT => if draw_end {
                Phase::IDLE
            } else if got_input && input.op == RxOp::PRIMITIVE {
                Phase::READ
            } else {
                Phase::NEXT
            },
            Phase::READ => if last { Phase::OUTLINE } else { Phase::READ },
            Phase::OUTLINE => Phase::PART,
            Phase::PART => if set_up { Phase::SCAN } else { Phase::FREE },
            Phase::SCAN => if found {
                if state.early_tests { Phase::TEST } else { Phase::EMIT }
            } else if !scan_end {
                Phase::SCAN
            } else if p.open {
                Phase::LAUNCH
            } else {
                Phase::PART
            },
            Phase::TEST => if samples_end {
                Phase::SCAN
            } else if got_passed {
                Phase::EMIT
            } else {
                Phase::TEST
            },
            Phase::EMIT => if samples_end {
                Phase::SCAN
            } else if skip || emit {
                if state.early_tests { Phase::TEST } else { Phase::EMIT }
            } else if p.open {
                Phase::LAUNCH
            } else {
                Phase::SLOT
            },
            Phase::SLOT => Phase::GRANT,
            Phase::GRANT => if got_grant { Phase::POSITIONS } else { Phase::GRANT },
            Phase::POSITIONS => if last { Phase::VARYINGS } else { Phase::POSITIONS },
            Phase::VARYINGS => if last || !varyings { Phase::SYSTEM } else { Phase::VARYINGS },
            Phase::SYSTEM => if p.word == u7:6 { Phase::EMIT } else { Phase::SYSTEM },
            Phase::LAUNCH => if p.flush { Phase::PART } else { Phase::EMIT },
            Phase::FREE => Phase::NEXT,
            _ => if fall { Phase::IDLE } else { Phase::ABORTED },
        };

        let start = phase == Phase::NEXT && next_phase == Phase::READ;
        let begin_warp = phase == Phase::GRANT && got_grant;
        let (vertex, word) = if start {
            (u2:0, PT_LAYER)
        } else if begin_warp || last || next_phase != phase {
            (u2:0, u7:0)
        } else if step && reading && p.word >= PT_LAYER {
            (u2:0, if p.word == PT_PRIMITIVE_ID { u7:0 } else { p.word + u7:1 })
        } else if step && last_word {
            (p.vertex + u2:1, u7:0)
        } else if step || phase == Phase::SYSTEM {
            (p.vertex, p.word + u7:1)
        } else {
            (p.vertex, p.word)
        };
        let primitive = if start {
            RxPrimitive { kind: input.primitive.kind, ..zero!<RxPrimitive>() }
        } else if !(reading && got_data) || p.word == PT_PRIMITIVE_ID {
            p.primitive
        } else if p.word == PT_LAYER {
            RxPrimitive { layer: data, ..p.primitive }
        } else if p.word == PT_VIEWPORT {
            RxPrimitive { viewport_index: data, ..p.primitive }
        } else {
            RxPrimitive {
                position: update(p.primitive.position, (p.vertex, p.word as u2), data),
                ..p.primitive
            }
        };
        let next_part = (scan_end && !p.open) || (launching && p.flush);
        let closed = launching || start || phase == Phase::ABORTED;
        Proc {
            phase: next_phase,
            asked: (pt && !got_data) || (testing && !got_passed),
            state: if got_input && input.op == RxOp::STATE {
                rx_state::write_state(p.state, input.write)
            } else if got_input && input.op == RxOp::RECORD {
                input.state
            } else {
                p.state
            },
            record: if start { input.primitive } else { p.record },
            primitive,
            primitive_id: if start {
                input.primitive.primitive_id
            } else if reading && got_data && p.word == PT_PRIMITIVE_ID &&
            state.primitive_id_exported {
                data
            } else {
                p.primitive_id
            },
            vertex,
            word,
            outline,
            part: if start { u4:0 } else { p.part + (next_part as u4) },
            shape: new_shape,
            cursor: if set_up {
                rx_fragment::first_quad(new_shape)
            } else if scan {
                rx_fragment::next_quad(config, shape, p.cursor)
            } else {
                p.cursor
            },
            quad_x: if found { p.cursor.x } else { p.quad_x },
            quad_y: if found { p.cursor.y } else { p.quad_y },
            alive: if found {
                mask
            } else if got_passed {
                keep_passed(p.alive, live, rx_warp::unpack_masks(passed))
            } else {
                p.alive
            },
            sample: if found {
                u3:0
            } else if emit || skip {
                p.sample + u3:1
            } else {
                p.sample
            },
            flush: scan_end,
            open: (p.open || begin_warp) && !closed,
            quads: if closed { u4:0 } else { p.quads + (emit as u4) },
            qbc: if closed {
                u32:0
            } else if emit {
                let lanes = rx_warp::lanes_covered(live) as u32;
                p.qbc | (lanes << ((p.quads as u32) << u32:2))
            } else {
                p.qbc
            },
            seq: p.seq + (launching as u16),
        }
    }
}

// The RX with the default configuration (atg3.md section 2.3).
pub proc RxDefault {
    config(input_r: chan<RxInput> in, abort_r: chan<bool> in, idle_s: chan<()> out,
           pt_req_s: chan<PtRequest> out, pt_rsp_r: chan<u32> in, pt_free_s: chan<PtFree> out,
           test_s: chan<RxTest> out, tested_r: chan<u16> in, slot_request_s: chan<()> out,
           grant_r: chan<()> in, table_s: chan<RxTableWrite> out, quad_s: chan<RxQuad> out,
           launch_s: chan<WarpHeader> out) {
        spawn Rx<u1:1, u1:1, u1:1>(
            input_r, abort_r, idle_s, pt_req_s, pt_rsp_r, pt_free_s, test_s, tested_r,
            slot_request_s, grant_r, table_s, quad_s, launch_s);
        ()
    }

    init { () }

    next(_: ()) { () }
}

// ---------------------------------------------------------------------------
// Tests.  The test processes play the front end, the shader unit and the render
// output; TestPt plays the post-transform buffer.

const F0 = u32:0;
const F1 = u32:0x3f80_0000;
const HALF = u32:0x3f00_0000;
const MINUS = u32:0x8000_0000;

// x and y of the entries, in clip space (w = 1):
//   0 (0, 0)  1 (0, 8)  2 (8, 0)  3 (8, 8) in pixels; 4 has w = -1
// Entry 5 is 0 with LAYER 7, entry 6 is 1 with z = -1/4.  z is entry / 4 for 0..3.
// Words 4.. and 69 and 70 hold {entry, word}.  Bit 3 of an entry number does not count.
fn test_word(entry: PtEntry, word: u7) -> u32 {
    let e = entry & u8:7;
    match word {
        u7:0 => if e == u8:4 {
            u32:0x7f80_0000
        } else if e[1:2] && e != u8:6 {
            F1
        } else {
            MINUS | F1
        },
        u7:1 => if e[0:1] || e == u8:6 { F1 } else { MINUS | F1 },
        u7:2 => match e {
            u8:1 => u32:0x3e80_0000,
            u8:2 => HALF,
            u8:3 => u32:0x3f40_0000,
            u8:6 => u32:0xbe80_0000,
            _ => F0,
        },
        u7:3 => if e == u8:4 { MINUS | F1 } else { F1 },
        PT_LAYER => if e == u8:5 { u32:7 } else { u32:0 },
        PT_VIEWPORT => u32:0,
        _ => (entry as u32) << u32:8 | (word as u32),
    }
}

// The same vertices for rx_warp::primitive_warps.
fn test_primitive(kind: PrimKind, v: PtEntry[3]) -> RxPrimitive {
    let position = for (i, acc) in u32:0..u32:3 {
        for (k, acc) in u32:0..u32:4 {
            update(acc, (i, k), test_word(v[i], k as u7))
        }(acc)
    }(zero!<u32[4][3]>());
    RxPrimitive { kind, position, layer: test_word(v[0], PT_LAYER), viewport_index: u32:0 }
}

#[cfg(test)]
proc TestPt {
    req_r: chan<PtRequest> in;
    rsp_s: chan<u32> out;

    config(req_r: chan<PtRequest> in, rsp_s: chan<u32> out) { (req_r, rsp_s) }

    init { () }

    next(_: ()) {
        let (tok, req) = recv(join(), req_r);
        send(tok, rsp_s, test_word(req.entry, req.word));
    }
}

fn record(state: RxState) -> RxInput { RxInput { op: RxOp::RECORD, state, ..zero!<RxInput>() } }

fn simple(op: RxOp) -> RxInput { RxInput { op, ..zero!<RxInput>() } }

fn primitive(kind: PrimKind, vertex: PtEntry[3], primitive_id: u32, free: u3) -> RxInput {
    let primitive = VfPrimitive { kind, vertex, primitive_id, free, last: u1:0 };
    RxInput { op: RxOp::PRIMITIVE, primitive, ..zero!<RxInput>() }
}

const DRAW = RxOp::DRAW;
const END = RxOp::DRAW_END;
const TRI = PrimKind::TRIANGLE;
const STATE = rx_setup::TEST_STATE;

fn with_scissor(state: RxState, x1: u16, y1: u16) -> RxState {
    let scissor = rx_state::Scissor { x0: u16:0, y0: u16:0, x1, y1 };
    RxState { scissors: update(state.scissors, u32:0, scissor), ..state }
}

// Position and r6 of the four lanes.
fn brief(q: RxQuad) -> (u3, u16, u16, u4[4]) {
    let r = q.quad.regs;
    (q.slot, q.quad.x, q.quad.y, u4[4]:[r[0][6] as u4, r[1][6] as u4, r[2][6] as u4, r[3][6] as u4])
}

const ALL = u4[4]:[1, 1, 1, 1];

// Two triangles make a square of 8 x 8 pixels: warps, table, numbers and freed
// entries.  Then primitives that cover nothing.
#[test_proc]
proc TwoTrianglesTest {
    terminator: chan<bool> out;
    input_s: chan<RxInput> out;
    abort_s: chan<bool> out;
    idle_r: chan<()> in;
    free_r: chan<PtFree> in;
    test_r: chan<RxTest> in;
    tested_s: chan<u16> out;
    ask_r: chan<()> in;
    grant_s: chan<()> out;
    table_r: chan<RxTableWrite> in;
    quad_r: chan<RxQuad> in;
    launch_r: chan<WarpHeader> in;

    config(terminator: chan<bool> out) {
        let (input_s, input_r) = chan<RxInput>("input");
        let (abort_s, abort_r) = chan<bool>("abort");
        let (idle_s, idle_r) = chan<()>("idle");
        let (req_s, req_r) = chan<PtRequest>("pt_req");
        let (rsp_s, rsp_r) = chan<u32>("pt_rsp");
        let (free_s, free_r) = chan<PtFree>("free");
        let (test_s, test_r) = chan<RxTest>("test");
        let (tested_s, tested_r) = chan<u16>("tested");
        let (ask_s, ask_r) = chan<()>("ask");
        let (grant_s, grant_r) = chan<()>("grant");
        let (table_s, table_r) = chan<RxTableWrite>("table");
        let (quad_s, quad_r) = chan<RxQuad>("quad");
        let (launch_s, launch_r) = chan<WarpHeader>("launch");
        spawn Rx<u1:1, u1:1, u1:1>(
            input_r, abort_r, idle_s, req_s, rsp_r, free_s, test_s, tested_r, ask_s, grant_r,
            table_s, quad_s, launch_s);
        spawn TestPt(req_r, rsp_s);
        (
            terminator, input_s, abort_s, idle_r, free_r, test_r, tested_s, ask_r, grant_s, table_r,
            quad_r, launch_r,
        )
    }

    init { () }

    next(_: ()) {
        let state = RxState { varying_words: u7:4, ..STATE };
        let tok = send(join(), input_s, record(state));
        let tok = send(tok, input_s, simple(DRAW));
        let tok = send(tok, input_s, primitive(TRI, [u8:8, u8:9, u8:10], u32:5, u3:0b001));
        let tok = send(tok, input_s, primitive(TRI, [u8:10, u8:9, u8:11], u32:6, u3:0b111));

        // The upper left triangle has 10 quads: 4, 3, 2 and 1 in the rows.  The warps are
        // those of the list, which has its own tests.
        let list = rx_warp::primitive_warps<u32:2, u32:1, u32:20>(
            rx_state::FULL_CONFIG, state, test_primitive(TRI, [u8:8, u8:9, u8:10]), u32:5, u16:0,
            rx_warp::TestRule::KEEP_ALL);
        let tok = for (warp, tok) in u32:0..u32:2 {
            let (tok, _) = recv(tok, ask_r);
            let tok = send(tok, grant_s, ());
            // Positions, varyings, then 0, the layer and the viewport number.
            let tok = for (i, tok) in u32:0..u32:27 {
                let (vertex, word) = ((i >> u32:2) as u12, (i as u2) as u12);
                let (tok, w) = recv(tok, table_r);
                let expect = if i < u32:12 {
                    RxTableWrite {
                        address: u12:0xf00 + (i as u12),
                        data: test_word(u8:8 + (vertex as u8), word as u7),
                    }
                } else if i < u32:24 {
                    let vertex = vertex - u12:3;
                    RxTableWrite {
                        address: vertex * u12:64 + word,
                        data: test_word(u8:8 + (vertex as u8), word as u7 + u7:4),
                    }
                } else {
                    let address = u12[3]:[0xfff, 0xf44, 0xf45];
                    RxTableWrite {
                        address: address[i - u32:24],
                        data: if i == u32:26 { test_word(u8:8, PT_VIEWPORT) } else { u32:0 },
                    }
                };
                assert_eq(w, expect);
                tok
            }(tok);
            let count = if warp == u32:0 { u32:8 } else { u32:2 };
            let tok = for (i, tok) in u32:0..u32:8 {
                let (tok, q) = recv_if(tok, quad_r, i < count, zero!<RxQuad>());
                if i < count {
                    assert_eq(q, RxQuad { slot: i as u3, quad: list.warp[warp].quad[i] });
                } else {
                    ()
                };
                tok
            }(tok);
            let (tok, launch) = recv(tok, launch_r);
            assert_eq(launch, list.warp[warp].header);
            assert_eq((launch.seq, launch.primitive_id), (warp as u16, u32:5));
            tok
        }(tok);
        let (tok, free) = recv(tok, free_r);
        assert_eq(free, PtFree { entry: [u8:8, u8:9, u8:10], free: u3:0b001 });

        // The other triangle owns the diagonal.
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, ());
        let tok = for (_, tok) in u32:0..u32:27 {
            let (tok, _) = recv(tok, table_r);
            tok
        }(tok);
        let (tok, q) = recv(tok, quad_r);
        assert_eq(brief(q), (u3:0, u16:6, u16:0, u4[4]:[0, 1, 1, 1]));
        let tok = for (_, tok) in u32:0..u32:7 {
            let (tok, _) = recv(tok, quad_r);
            tok
        }(tok);
        let (tok, launch) = recv(tok, launch_r);
        assert_eq((launch.primitive_id, launch.seq), (u32:6, u16:2));
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, ());
        let tok = for (_, tok) in u32:0..u32:27 {
            let (tok, _) = recv(tok, table_r);
            tok
        }(tok);
        let (tok, _) = recv(tok, quad_r);
        let (tok, q) = recv(tok, quad_r);
        assert_eq(brief(q), (u3:1, u16:6, u16:6, ALL));
        let (tok, launch) = recv(tok, launch_r);
        assert_eq((launch.mask, launch.seq), (u32:0xff, u16:3));
        let (tok, free) = recv(tok, free_r);
        assert_eq(free.free, u3:0b111);

        // Behind the eye, and a layer that does not exist: only the entries.
        let tok = send(tok, input_s, primitive(TRI, [u8:4, u8:4, u8:4], u32:7, u3:0b010));
        let tok = send(tok, input_s, primitive(TRI, [u8:5, u8:0, u8:2], u32:8, u3:0b100));
        let (tok, free) = recv(tok, free_r);
        assert_eq(free, PtFree { entry: [u8:4, u8:4, u8:4], free: u3:0b010 });
        let (tok, free) = recv(tok, free_r);
        assert_eq(free, PtFree { entry: [u8:5, u8:0, u8:2], free: u3:0b100 });
        let tok = send(tok, input_s, simple(END));
        let (tok, _) = recv(tok, idle_r);
        send(tok, terminator, true);
    }
}

// Early tests: a quad that loses all samples makes no fragment, a lane that does becomes a
// helper.  Then the same draw with late tests, after one STATE write.
#[test_proc]
proc EarlyTestsTest {
    terminator: chan<bool> out;
    input_s: chan<RxInput> out;
    abort_s: chan<bool> out;
    idle_r: chan<()> in;
    free_r: chan<PtFree> in;
    test_r: chan<RxTest> in;
    tested_s: chan<u16> out;
    ask_r: chan<()> in;
    grant_s: chan<()> out;
    table_r: chan<RxTableWrite> in;
    quad_r: chan<RxQuad> in;
    launch_r: chan<WarpHeader> in;

    config(terminator: chan<bool> out) {
        let (input_s, input_r) = chan<RxInput>("input");
        let (abort_s, abort_r) = chan<bool>("abort");
        let (idle_s, idle_r) = chan<()>("idle");
        let (req_s, req_r) = chan<PtRequest>("pt_req");
        let (rsp_s, rsp_r) = chan<u32>("pt_rsp");
        let (free_s, free_r) = chan<PtFree>("free");
        let (test_s, test_r) = chan<RxTest>("test");
        let (tested_s, tested_r) = chan<u16>("tested");
        let (ask_s, ask_r) = chan<()>("ask");
        let (grant_s, grant_r) = chan<()>("grant");
        let (table_s, table_r) = chan<RxTableWrite>("table");
        let (quad_s, quad_r) = chan<RxQuad>("quad");
        let (launch_s, launch_r) = chan<WarpHeader>("launch");
        spawn Rx<u1:1, u1:1, u1:1>(
            input_r, abort_r, idle_s, req_s, rsp_r, free_s, test_s, tested_r, ask_s, grant_r,
            table_s, quad_s, launch_s);
        spawn TestPt(req_r, rsp_s);
        (
            terminator, input_s, abort_s, idle_r, free_r, test_r, tested_s, ask_r, grant_s, table_r,
            quad_r, launch_r,
        )
    }

    init { () }

    next(_: ()) {
        // 4 x 2 pixels: two quads.
        let state = RxState {
            primitive_id_exported: u1:1,
            early_tests: u1:1,
            ..with_scissor(STATE, u16:4, u16:2)
        };
        let tri = primitive(TRI, [u8:0, u8:1, u8:2], u32:3, u3:0b111);
        let tok = send(join(), input_s, record(state));
        let tok = send(tok, input_s, simple(DRAW));
        let tok = send(tok, input_s, tri);
        let tok = send(tok, input_s, simple(END));
        // Quad (0, 0) loses all, quad (2, 0) all but lane 2.
        let (tok, t) = recv(tok, test_r);
        assert_eq((t.x, t.y, t.front, t.mask), (u16:0, u16:0, u1:1, u16:0x1111));
        // Depth: x / 16 + y / 32 at the centres.
        assert_eq((t.depth[0], t.depth[1]), (u32:0x3d40_0000, u32:0));
        assert_eq(t.depth[4], u32:0x3de0_0000);
        let tok = send(tok, tested_s, u16:0);
        let (tok, t) = recv(tok, test_r);
        assert_eq((t.x, t.y), (u16:2, u16:0));
        let tok = send(tok, tested_s, u16:0x0f00);
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, ());
        let tok = for (_, tok) in u32:0..u32:15 {
            let (tok, _) = recv(tok, table_r);
            tok
        }(tok);
        let (tok, q) = recv(tok, quad_r);
        assert_eq(brief(q), (u3:0, u16:2, u16:0, u4[4]:[0, 0, 1, 0]));
        // The helpers have their registers.
        assert_eq((q.quad.regs[1][4], q.quad.regs[1][5]), (u32:0x4060_0000, HALF));
        let (tok, launch) = recv(tok, launch_r);
        assert_eq((launch.mask, launch.qbc), (u32:0xf, u32:0b0100));
        // The exported number, word 70 of vertex 0.
        assert_eq((launch.primitive_id, launch.seq), (u32:70, u16:0));
        let (tok, _) = recv(tok, free_r);
        let (tok, _) = recv(tok, idle_r);

        // EARLY_Z = 0.
        let write = StateWrite { index: u10:0x02c, value: u32:0 };
        let tok = send(tok, input_s, RxInput { op: RxOp::STATE, write, ..zero!<RxInput>() });
        let tok = send(tok, input_s, simple(DRAW));
        let tok = send(tok, input_s, tri);
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, ());
        let tok = for (_, tok) in u32:0..u32:15 {
            let (tok, _) = recv(tok, table_r);
            tok
        }(tok);
        let (tok, q) = recv(tok, quad_r);
        assert_eq((brief(q), q.quad.regs[0][3]), ((u3:0, u16:0, u16:0, ALL), u32:0x3d40_0000));
        let (tok, q) = recv(tok, quad_r);
        assert_eq(brief(q), (u3:1, u16:2, u16:0, ALL));
        let (tok, launch) = recv(tok, launch_r);
        assert_eq(launch.seq, u16:1);
        let (tok, _) = recv(tok, free_r);
        // A line has two vertices in the table.
        let line = primitive(PrimKind::LINE, [u8:0, u8:3, u8:0], u32:3, u3:0b011);
        let tok = send(tok, input_s, line);
        let tok = send(tok, input_s, simple(END));
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, ());
        let tok = for (_, tok) in u32:0..u32:11 {
            let (tok, _) = recv(tok, table_r);
            tok
        }(tok);
        let (tok, q) = recv(tok, quad_r);
        assert_eq(brief(q), (u3:0, u16:0, u16:0, u4[4]:[1, 0, 0, 1]));
        let (tok, launch) = recv(tok, launch_r);
        assert_eq(launch.front, u1:1);
        let (tok, free) = recv(tok, free_r);
        assert_eq((free.entry[1], free.free), (u8:3, u3:0b011));
        let (tok, _) = recv(tok, idle_r);
        send(tok, terminator, true);
    }
}

// Four samples: the offsets in the table; with sample shading one quad for each covered
// sample.
#[test_proc]
proc SamplesTest {
    terminator: chan<bool> out;
    input_s: chan<RxInput> out;
    abort_s: chan<bool> out;
    idle_r: chan<()> in;
    free_r: chan<PtFree> in;
    test_r: chan<RxTest> in;
    tested_s: chan<u16> out;
    ask_r: chan<()> in;
    grant_s: chan<()> out;
    table_r: chan<RxTableWrite> in;
    quad_r: chan<RxQuad> in;
    launch_r: chan<WarpHeader> in;

    config(terminator: chan<bool> out) {
        let (input_s, input_r) = chan<RxInput>("input");
        let (abort_s, abort_r) = chan<bool>("abort");
        let (idle_s, idle_r) = chan<()>("idle");
        let (req_s, req_r) = chan<PtRequest>("pt_req");
        let (rsp_s, rsp_r) = chan<u32>("pt_rsp");
        let (free_s, free_r) = chan<PtFree>("free");
        let (test_s, test_r) = chan<RxTest>("test");
        let (tested_s, tested_r) = chan<u16>("tested");
        let (ask_s, ask_r) = chan<()>("ask");
        let (grant_s, grant_r) = chan<()>("grant");
        let (table_s, table_r) = chan<RxTableWrite>("table");
        let (quad_s, quad_r) = chan<RxQuad>("quad");
        let (launch_s, launch_r) = chan<WarpHeader>("launch");
        spawn Rx<u1:1, u1:0, u1:1>(
            input_r, abort_r, idle_s, req_s, rsp_r, free_s, test_s, tested_r, ask_s, grant_r,
            table_s, quad_s, launch_s);
        spawn TestPt(req_r, rsp_s);
        (
            terminator, input_s, abort_s, idle_r, free_r, test_r, tested_s, ask_r, grant_s, table_r,
            quad_r, launch_r,
        )
    }

    init { () }

    next(_: ()) {
        let shading = RxState {
            samples: u3:4,
            sample_shading: u1:1,
            sample_mask: u4:0b1101,
            multiview: u1:1,
            view: u5:3,
            ..with_scissor(STATE, u16:2, u16:2)
        };
        let plain = RxState { sample_shading: u1:0, ..shading };
        let tri = primitive(TRI, [u8:0, u8:1, u8:2], u32:0, u3:0);
        let tok = send(join(), input_s, record(plain));
        let tok = send(tok, input_s, simple(DRAW));
        let tok = send(tok, input_s, tri);
        let tok = send(tok, input_s, simple(END));
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, ());
        let tok = for (_, tok) in u32:0..u32:13 {
            let (tok, _) = recv(tok, table_r);
            tok
        }(tok);
        // Depth x / 16 + y / 32 at (-1/8, -3/8), (3/8, -1/8), (-3/8, 1/8), (1/8, 3/8).
        let offsets = u32[4]:[0xbca0_0000, 0x3ca0_0000, 0xbca0_0000, 0x3ca0_0000];
        let tok = for (i, tok) in u32:0..u32:4 {
            let (tok, w) = recv(tok, table_r);
            let address = u12:0xff8 + (i as u12);
            assert_eq(w, RxTableWrite { address, data: offsets[i] });
            tok
        }(tok);
        let (tok, w) = recv(tok, table_r);
        assert_eq(w, RxTableWrite { address: u12:0xf44, data: u32:3 });
        let (tok, _) = recv(tok, table_r);
        let (tok, q) = recv(tok, quad_r);
        assert_eq(brief(q), (u3:0, u16:0, u16:0, u4[4]:[0b1101, ...]));
        let (tok, _) = recv(tok, launch_r);
        let (tok, _) = recv(tok, free_r);
        let (tok, _) = recv(tok, idle_r);

        let tok = send(tok, input_s, record(shading));
        let tok = send(tok, input_s, simple(DRAW));
        let tok = send(tok, input_s, tri);
        let tok = send(tok, input_s, simple(END));
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, ());
        let tok = for (_, tok) in u32:0..u32:19 {
            let (tok, _) = recv(tok, table_r);
            tok
        }(tok);
        let samples = u32[3]:[0, 2, 3];
        let tok = for (i, tok) in u32:0..u32:3 {
            let (tok, q) = recv(tok, quad_r);
            assert_eq(brief(q), (i as u3, u16:0, u16:0, u4[4]:[u4:1 << samples[i], ...]));
            assert_eq(q.quad.sample, samples[i] as u2);
            tok
        }(tok);
        let (tok, launch) = recv(tok, launch_r);
        assert_eq((launch.mask, launch.view, launch.layer), (u32:0xfff, u5:3, u12:3));
        assert_eq((launch.layer_word, launch.seq), (u32:3, u16:1));
        let (tok, _) = recv(tok, free_r);
        let (tok, _) = recv(tok, idle_r);
        send(tok, terminator, true);
    }
}

// An abort while a slot is asked for, and one while an early test is not answered: nothing
// more comes out, and the next draw is not disturbed.
#[test_proc]
proc AbortTest {
    terminator: chan<bool> out;
    input_s: chan<RxInput> out;
    abort_s: chan<bool> out;
    idle_r: chan<()> in;
    free_r: chan<PtFree> in;
    test_r: chan<RxTest> in;
    tested_s: chan<u16> out;
    ask_r: chan<()> in;
    grant_s: chan<()> out;
    table_r: chan<RxTableWrite> in;
    quad_r: chan<RxQuad> in;
    launch_r: chan<WarpHeader> in;

    config(terminator: chan<bool> out) {
        let (input_s, input_r) = chan<RxInput>("input");
        let (abort_s, abort_r) = chan<bool>("abort");
        let (idle_s, idle_r) = chan<()>("idle");
        let (req_s, req_r) = chan<PtRequest>("pt_req");
        let (rsp_s, rsp_r) = chan<u32>("pt_rsp");
        let (free_s, free_r) = chan<PtFree>("free");
        let (test_s, test_r) = chan<RxTest>("test");
        let (tested_s, tested_r) = chan<u16>("tested");
        let (ask_s, ask_r) = chan<()>("ask");
        let (grant_s, grant_r) = chan<()>("grant");
        let (table_s, table_r) = chan<RxTableWrite>("table");
        let (quad_s, quad_r) = chan<RxQuad>("quad");
        let (launch_s, launch_r) = chan<WarpHeader>("launch");
        spawn Rx<u1:1, u1:1, u1:1>(
            input_r, abort_r, idle_s, req_s, rsp_r, free_s, test_s, tested_r, ask_s, grant_r,
            table_s, quad_s, launch_s);
        spawn TestPt(req_r, rsp_s);
        (
            terminator, input_s, abort_s, idle_r, free_r, test_r, tested_s, ask_r, grant_s, table_r,
            quad_r, launch_r,
        )
    }

    init { () }

    next(_: ()) {
        let tri = primitive(TRI, [u8:0, u8:1, u8:2], u32:0, u3:0b111);
        let late = with_scissor(STATE, u16:2, u16:2);
        let tok = send(join(), input_s, record(late));
        let tok = send(tok, input_s, simple(DRAW));
        let tok = send(tok, input_s, tri);
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, abort_s, true);
        let (tok, _) = recv(tok, idle_r);
        let tok = send(tok, abort_s, false);

        let tok = send(tok, input_s, record(RxState { early_tests: u1:1, ..late }));
        let tok = send(tok, input_s, simple(DRAW));
        let tok = send(tok, input_s, tri);
        let (tok, _) = recv(tok, test_r);
        let tok = send(tok, abort_s, true);
        let (tok, _) = recv(tok, idle_r);
        let tok = send(tok, abort_s, false);
        let (tok, _, freed) = recv_non_blocking(tok, free_r, zero!<PtFree>());
        let (tok, _, asked) = recv_non_blocking(tok, ask_r, ());
        let (tok, _, launched) = recv_non_blocking(tok, launch_r, zero!<WarpHeader>());
        assert_eq((freed, asked, launched), (false, false, false));

        let tok = send(tok, input_s, record(late));
        let tok = send(tok, input_s, simple(DRAW));
        let tok = send(tok, input_s, tri);
        let tok = send(tok, input_s, simple(END));
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, ());
        let tok = for (_, tok) in u32:0..u32:15 {
            let (tok, _) = recv(tok, table_r);
            tok
        }(tok);
        let (tok, q) = recv(tok, quad_r);
        assert_eq(brief(q), (u3:0, u16:0, u16:0, ALL));
        let (tok, launch) = recv(tok, launch_r);
        assert_eq((launch.mask, launch.seq), (u32:0xf, u16:0));
        let (tok, free) = recv(tok, free_r);
        assert_eq(free.free, u3:0b111);
        let (tok, _) = recv(tok, idle_r);
        send(tok, terminator, true);
    }
}

// Without a polygon clipper: a triangle that reaches over the near plane is dropped, and its
// entries come back.
#[test_proc]
proc NoClipperTest {
    terminator: chan<bool> out;
    input_s: chan<RxInput> out;
    abort_s: chan<bool> out;
    idle_r: chan<()> in;
    free_r: chan<PtFree> in;
    test_r: chan<RxTest> in;
    tested_s: chan<u16> out;
    ask_r: chan<()> in;
    grant_s: chan<()> out;
    table_r: chan<RxTableWrite> in;
    quad_r: chan<RxQuad> in;
    launch_r: chan<WarpHeader> in;

    config(terminator: chan<bool> out) {
        let (input_s, input_r) = chan<RxInput>("input");
        let (abort_s, abort_r) = chan<bool>("abort");
        let (idle_s, idle_r) = chan<()>("idle");
        let (req_s, req_r) = chan<PtRequest>("pt_req");
        let (rsp_s, rsp_r) = chan<u32>("pt_rsp");
        let (free_s, free_r) = chan<PtFree>("free");
        let (test_s, test_r) = chan<RxTest>("test");
        let (tested_s, tested_r) = chan<u16>("tested");
        let (ask_s, ask_r) = chan<()>("ask");
        let (grant_s, grant_r) = chan<()>("grant");
        let (table_s, table_r) = chan<RxTableWrite>("table");
        let (quad_s, quad_r) = chan<RxQuad>("quad");
        let (launch_s, launch_r) = chan<WarpHeader>("launch");
        spawn Rx<u1:0, u1:0, u1:0>(
            input_r, abort_r, idle_s, req_s, rsp_r, free_s, test_s, tested_r, ask_s, grant_r,
            table_s, quad_s, launch_s);
        spawn TestPt(req_r, rsp_s);
        (
            terminator, input_s, abort_s, idle_r, free_r, test_r, tested_s, ask_r, grant_s, table_r,
            quad_r, launch_r,
        )
    }

    init { () }

    next(_: ()) {
        let tok = send(join(), input_s, record(with_scissor(STATE, u16:2, u16:2)));
        let tok = send(tok, input_s, simple(DRAW));
        let tok = send(tok, input_s, primitive(TRI, [u8:0, u8:6, u8:2], u32:0, u3:0b010));
        let (tok, free) = recv(tok, free_r);
        assert_eq(free.free, u3:0b010);
        let tok = send(tok, input_s, primitive(TRI, [u8:0, u8:1, u8:2], u32:1, u3:0));
        let tok = send(tok, input_s, simple(END));
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, ());
        let tok = for (_, tok) in u32:0..u32:15 {
            let (tok, _) = recv(tok, table_r);
            tok
        }(tok);
        let (tok, q) = recv(tok, quad_r);
        assert_eq(brief(q), (u3:0, u16:0, u16:0, ALL));
        let (tok, launch) = recv(tok, launch_r);
        assert_eq((launch.primitive_id, launch.seq), (u32:1, u16:0));
        let (tok, _) = recv(tok, free_r);
        let (tok, _) = recv(tok, idle_r);
        send(tok, terminator, true);
    }
}
