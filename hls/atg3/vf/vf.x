// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// VF, the vertex fetcher: turns a draw into vertex warps and primitives.
//
// Sources: atg3.md section 5.2 and section 1.3 item 4 (abort); ghci-1.1.md
// sections 7.3 (draws, buffers), 8.2 (primitives), 8.5.1 (formats) and 12.10.3
// (registers).  The records are in vf_types.x; the rules of each step are in the
// other files:
//
//   vf_index.x     index positions -> vertex and instance numbers
//   vf_batch.x     vertices -> lanes of warps, primitives, lanes in use
//   vf_attr.x      address and range of an attribute
//   vf_convert.x   bytes -> register values
//   vf_assembly.x  vertices -> primitives
//   vf_fetch.x     line cache and memory requests
//
// What comes in
//   draw      One record per draw_kick, with all the state it runs under.  The CP
//             sends the next one only after the VF has become idle.
//   grant     One answer to each warp request.
//   abort     sess_abort was raised.
//   mem_rsp   One response to each memory request, in the order of the requests.
//
// What goes out
//   For each warp, in the order of the vertices:
//     1. warp_request, before the first vertex or index of the warp is taken; the
//        VF waits for its grant.
//     2. reg_write records of the attributes: lane by lane, and in a lane slot by
//        slot.  Then one record for each of the 32 lanes with the vertex and
//        instance index as registers 60 and 61 (0 in a lane without a vertex).
//     3. launch, with the lanes that belong to a primitive; the mask may be 0.
//     4. The primitives of the warp, in draw order.  The last one waits: it goes
//        out after the launch of a later warp, just before the next primitive, or
//        at the end of the draw.  Then `last` is known.
//   The warp may still run when a primitive goes out; the receiver waits until it
//   has ended.
//   idle: `busy` falls.  One record for each draw, after everything else.  There
//   is no other report: a draw without a primitive ends with this record only.
//
// Memory errors
//   After an error of an index read the VF takes no more indices and waits, busy
//   and with its warp slot, for the abort.  This is one of the allowed forms: how
//   many primitives still come out, and whether the VF stays busy, is not defined.  An attribute read with an error gives
//   0, and the draw goes on.
//
// Abort
//   The VF drops its draw, takes the responses that are still due and throws them
//   away, and becomes idle.  A warp request without an answer is withdrawn: no
//   grant comes for it after the abort.  The shader unit and the rasterizer free
//   the slots and entries by themselves; the VF gives nothing back.  They keep
//   taking records during an abort, so the VF cannot block on one of them.  An
//   abort that finds the VF idle has no effect and no answer.

import common.amb;
import common.atg_config;
import vf.vf_attr;
import vf.vf_assembly;
import vf.vf_batch;
import vf.vf_convert;
import vf.vf_fetch;
import vf.vf_index;
import vf.vf_types;

type Batch = vf_batch::Batch;
type ElementSource = vf_attr::ElementSource;
type FetchOp = vf_fetch::FetchOp;
type FetchRequest = vf_fetch::FetchRequest;
type FetchResponse = vf_fetch::FetchResponse;
type PtEntry = uN[atg_config::PT_ENTRY_W];
type VfDraw = vf_types::VfDraw;
type VfPrimitive = vf_types::VfPrimitive;
type VfRegWrite = vf_types::VfRegWrite;
type VfWarpGrant = vf_types::VfWarpGrant;
type VfWarpLaunch = vf_types::VfWarpLaunch;
type Walk = vf_batch::Walk;

// Attribute reads that may be on their way at the same time.
const MAX_FETCHES = u32:8;

enum Phase : u4 {
    IDLE = 0,
    SLOT = 1,  // Ask for a warp.
    GRANT = 2,  // Wait for it.
    WALK = 3,  // Take index positions until the warp is complete.
    INDEX = 4,  // Wait for a piece of the index buffer.
    ATTRIBUTES = 5,  // Load the attribute registers of the warp.
    BUILTINS = 6,  // Hand over the vertex and instance indices.
    LAUNCH = 7,
    PRIMITIVES = 8,  // Hand over the primitives of the warp.
    DRAW_END = 9,
    STUCK = 10,  // An index read failed; only an abort goes on from here.
    ABORT = 11,  // Drop everything.
}

// A place in the sequence of attribute loads: slots inside lanes.
struct Cursor { lane: u5, slot: u4, done: u1 }

struct VfState {
    phase: Phase,
    draw: VfDraw,
    walk: Walk,
    batch: Batch,
    // The latest piece of the index buffer.
    chunk_valid: u1,
    chunk_address: u64,
    chunk: uN[128],
    grant_due: u1,  // A warp request has no answer yet.
    grant: VfWarpGrant,
    slots: u16,  // Attribute slots that load registers.
    issue: Cursor,  // Next element to request.
    receive: Cursor,  // Next element to write to the registers.
    fetches: u32,  // Requests without a response yet.
    lane: u5,  // Next lane in BUILTINS and PRIMITIVES.
    next_primitive: u32,
    held_valid: u1,  // The newest primitive waits: it may be the last one.
    held: VfPrimitive,
}

// Lowest slot of `slots` that is >= from; 16 when there is none.
fn next_slot(slots: u16, from: u5) -> u5 {
    let rest = slots & (!u16:0 << from);
    if rest == u16:0 { u5:16 } else { ctz(rest) as u5 }
}

fn first_cursor(slots: u16, lanes: u6) -> Cursor {
    Cursor {
        lane: u5:0,
        slot: next_slot(slots, u5:0) as u4,
        done: slots == u16:0 || lanes == u6:0,
    }
}

fn advance(cursor: Cursor, slots: u16, lanes: u6) -> Cursor {
    let slot = next_slot(slots, (cursor.slot as u5) + u5:1);
    if slot != u5:16 {
        Cursor { slot: slot as u4, ..cursor }
    } else {
        Cursor {
            lane: cursor.lane + u5:1,
            slot: next_slot(slots, u5:0) as u4,
            done: (cursor.lane as u6) + u6:1 == lanes,
        }
    }
}

fn plan_at(draw: VfDraw, batch: Batch, cursor: Cursor) -> vf_attr::ElementPlan {
    vf_attr::plan_element(
        draw.attrs[cursor.slot], batch.vertex_index[cursor.lane],
        batch.instance_index[cursor.lane], draw.first_instance)
}

// Register values of one element.  `data` counts only for an element that is
// read from memory.
pub fn attribute_value(format: u8, source: ElementSource, data: uN[128]) -> u32[4] {
    match source {
        ElementSource::MEMORY => vf_convert::convert_vertex(format, data),
        ElementSource::OUT_OF_RANGE => vf_convert::out_of_range_value(format),
        _ => vf_convert::NOT_FETCHABLE_VALUE,
    }
}

// The primitive that the vertex of `lane` completes, as post-transform entries.
fn to_record
    (topology: vf_types::Topology, provoking_last: u1, batch: Batch, lane: u5, pt_base: PtEntry,
     primitive_id: u32) -> VfPrimitive {
    let kind = vf_assembly::prim_kind(topology);
    let lanes = batch.primitives[lane].lanes;
    let lanes = if provoking_last == u1:1 {
        vf_assembly::rotate_to_last(kind, lanes, lane)
    } else {
        lanes
    };
    let vertices = vf_assembly::vertices_per_primitive(topology) as u32;
    let vertex = for (i, acc) in u32:0..u32:3 {
        if i < vertices { update(acc, i, pt_base + (lanes[i] as PtEntry)) } else { acc }
    }(PtEntry[3]:[0, 0, 0]);
    VfPrimitive {
        kind,
        vertex,
        primitive_id,
        free: vf_batch::free_marks(topology, batch, lanes, lane),
        last: u1:0,
    }
}

pub proc Vf {
    draw_r: chan<VfDraw> in;
    abort_r: chan<()> in;
    idle_s: chan<()> out;
    warp_request_s: chan<()> out;
    grant_r: chan<VfWarpGrant> in;
    reg_write_s: chan<VfRegWrite> out;
    launch_s: chan<VfWarpLaunch> out;
    primitive_s: chan<VfPrimitive> out;
    fetch_s: chan<FetchRequest> out;
    fetched_r: chan<FetchResponse> in;

    config(draw_r: chan<VfDraw> in, abort_r: chan<()> in, idle_s: chan<()> out,
           warp_request_s: chan<()> out, grant_r: chan<VfWarpGrant> in,
           reg_write_s: chan<VfRegWrite> out, launch_s: chan<VfWarpLaunch> out,
           primitive_s: chan<VfPrimitive> out, mem_req_s: chan<amb::AmbReq> out,
           mem_rsp_r: chan<amb::AmbRsp> in) {
        let (fetch_s, fetch_r) = chan<FetchRequest, MAX_FETCHES>("fetch");
        let (fetched_s, fetched_r) = chan<FetchResponse, MAX_FETCHES>("fetched");
        spawn vf_fetch::VfFetch(fetch_r, fetched_s, mem_req_s, mem_rsp_r);
        (
            draw_r, abort_r, idle_s, warp_request_s, grant_r, reg_write_s, launch_s, primitive_s,
            fetch_s, fetched_r,
        )
    }

    init { zero!<VfState>() }

    next(state: VfState) {
        let draw = state.draw;
        let batch = state.batch;
        let walk = state.walk;

        // When an abort arrives, this activation does nothing else.
        let (tok, _, got_abort) = recv_if_non_blocking(join(), abort_r, true, ());
        let phase = if got_abort && state.phase != Phase::IDLE { Phase::ABORT } else { state.phase };

        let (tok, new_draw, start) = recv_if_non_blocking(
            tok, draw_r, phase == Phase::IDLE && !got_abort, zero!<VfDraw>());

        // The warp.
        let tok = send_if(tok, warp_request_s, phase == Phase::SLOT, ());
        let (tok, new_grant, got_grant) = recv_if_non_blocking(
            tok, grant_r,
            state.grant_due == u1:1 && (phase == Phase::GRANT || phase == Phase::ABORT),
            zero!<VfWarpGrant>());

        // Next index position.
        let indexed = draw.index_format != vf_types::IndexFormat::NONE;
        let index_address = vf_index::index_address(
            draw.index_base, draw.index_format, draw.first, walk.position);
        let index_ready = !indexed ||
                          (state.chunk_valid == u1:1 &&
                          state.chunk_address == vf_index::chunk_address(index_address));
        let pack = phase == Phase::WALK && index_ready;
        let read_index = phase == Phase::WALK && !index_ready;
        let step = if indexed {
            vf_index::step_indexed(
                draw.index_format, draw.restart_enable,
                vf_index::extract_index(state.chunk, draw.index_format, index_address),
                draw.vertex_offset)
        } else {
            vf_index::step_linear(draw.first, walk.position)
        };
        let packed = vf_batch::pack_position(
            draw.topology, draw.count, draw.instance_count, walk, batch, step.restart,
            step.vertex_index, vf_index::instance_index(draw.first_instance, walk.instance));

        // Request the next attribute element that is in memory.
        let loading = phase == Phase::ATTRIBUTES;
        let issue_plan = plan_at(draw, batch, state.issue);
        let issue_reads = issue_plan.source == ElementSource::MEMORY;
        let issue_step =
            loading && !state.issue.done && (!issue_reads || state.fetches < MAX_FETCHES);
        let read_attr = issue_step && issue_reads;

        let tok = send_if(
            tok, fetch_s, start || read_index || read_attr,
            if start {
                FetchRequest { op: FetchOp::INVALIDATE, ..zero!<FetchRequest>() }
            } else if read_index {
                FetchRequest {
                    op: FetchOp::READ,
                    stream: vf_fetch::INDEX_STREAM,
                    address: vf_index::chunk_address(index_address),
                    bytes: vf_index::CHUNK_BYTES,
                    session: draw.session,
                }
            } else {
                FetchRequest {
                    op: FetchOp::READ,
                    stream: u1:0 ++ state.issue.slot[0:2],
                    address: issue_plan.address,
                    bytes: issue_plan.bytes,
                    session: draw.session,
                }
            });

        // Take a response where one is due: for the index, for the element at the
        // receive cursor, or to throw it away.
        let receive_plan = plan_at(draw, batch, state.receive);
        let receive_step = loading && !state.receive.done;
        let receive_reads = receive_plan.source == ElementSource::MEMORY;
        let wants_response = phase == Phase::INDEX || (receive_step && receive_reads) ||
                             phase == Phase::ABORT;
        let (tok, response, got_response) = recv_if_non_blocking(
            tok, fetched_r, wants_response && state.fetches != u32:0, zero!<FetchResponse>());
        let fetches = state.fetches + ((read_index || read_attr) as u32) - (got_response as u32);
        let got_index = phase == Phase::INDEX && got_response;

        // Write registers.
        let load = receive_step && (!receive_reads || got_response);
        let builtins = phase == Phase::BUILTINS;
        let slot = draw.attrs[state.receive.slot];
        let tok = send_if(
            tok, reg_write_s, load || builtins,
            if builtins {
                VfRegWrite {
                    lane: state.lane,
                    reg: vf_types::REG_VERTEX_INDEX,
                    count: u3:2,
                    data: u32[4]:[
                        batch.vertex_index[state.lane], batch.instance_index[state.lane], u32:0,
                        u32:0,
                    ],
                }
            } else {
                VfRegWrite {
                    lane: state.receive.lane,
                    reg: slot.first_reg,
                    count: slot.components,
                    data: attribute_value(slot.format, receive_plan.source, response.data),
                }
            });
        let receive =
            if load { advance(state.receive, state.slots, batch.count) } else { state.receive };

        let launching = phase == Phase::LAUNCH;
        let tok = send_if(tok, launch_s, launching, VfWarpLaunch { mask: batch.mask });

        // Hand over primitives.  The newest one waits for its successor or for the
        // end of the draw, because it may have to carry `last`.
        let assembling = phase == Phase::PRIMITIVES;
        let lane = state.lane;
        let new_primitive = assembling && batch.primitives[lane].valid == u1:1;
        let primitive_id =
            if batch.instance_start[lane+:u1] == u1:1 { u32:0 } else { state.next_primitive };
        let draw_end = phase == Phase::DRAW_END;
        let tok = send_if(
            tok, primitive_s, (new_primitive || draw_end) && state.held_valid,
            VfPrimitive { last: draw_end, ..state.held });

        let abort_end = phase == Phase::ABORT && state.fetches == u32:0;
        send_if(tok, idle_s, draw_end || abort_end, ());

        let last_lane = lane == u5:31;
        let next_phase = match phase {
            Phase::IDLE =>
                if !start {
                    Phase::IDLE
                } else if new_draw.count == u32:0 || new_draw.instance_count == u32:0 {
                    Phase::DRAW_END
                } else {
                    Phase::SLOT
                },
            Phase::SLOT => Phase::GRANT,
            Phase::GRANT => if got_grant { Phase::WALK } else { Phase::GRANT },
            Phase::WALK =>
                if read_index {
                    Phase::INDEX
                } else if packed.close == u1:1 {
                    Phase::ATTRIBUTES
                } else {
                    Phase::WALK
                },
            Phase::INDEX =>
                if !got_response {
                    Phase::INDEX
                } else if response.error == u1:1 {
                    Phase::STUCK
                } else {
                    Phase::WALK
                },
            Phase::ATTRIBUTES => if receive.done { Phase::BUILTINS } else { Phase::ATTRIBUTES },
            Phase::BUILTINS => if last_lane { Phase::LAUNCH } else { Phase::BUILTINS },
            Phase::LAUNCH => Phase::PRIMITIVES,
            Phase::PRIMITIVES =>
                if !last_lane {
                    Phase::PRIMITIVES
                } else if walk.finished {
                    Phase::DRAW_END
                } else {
                    Phase::SLOT
                },
            Phase::STUCK => Phase::STUCK,
            Phase::ABORT => if abort_end { Phase::IDLE } else { Phase::ABORT },
            _ => Phase::IDLE,
        };

        let packed_batch = packed.batch;
        let cursor = first_cursor(state.slots, packed_batch.count);
        VfState {
            phase: next_phase,
            draw: if start { new_draw } else { draw },
            walk: if start {
                vf_batch::start_walk(new_draw.count, new_draw.instance_count)
            } else if pack {
                packed.walk
            } else {
                walk
            },
            batch: if phase == Phase::SLOT {
                zero!<Batch>()
            } else if pack {
                packed_batch
            } else {
                batch
            },
            chunk_valid: if start {
                u1:0
            } else if got_index {
                !response.error
            } else {
                state.chunk_valid
            },
            chunk_address:
                if read_index { vf_index::chunk_address(index_address) } else { state.chunk_address },
            chunk: if got_index { response.data } else { state.chunk },
            grant_due:
                phase == Phase::SLOT || (state.grant_due == u1:1 && !got_grant && !abort_end),
            grant: if got_grant { new_grant } else { state.grant },
            slots: if start { vf_attr::enabled_slots(new_draw.attrs) } else { state.slots },
            issue: if pack {
                cursor
            } else if issue_step {
                advance(state.issue, state.slots, batch.count)
            } else {
                state.issue
            },
            receive: if pack { cursor } else { receive },
            fetches,
            lane: if builtins || assembling { lane + u5:1 } else { u5:0 },
            next_primitive: if start {
                u32:0
            } else if assembling {
                primitive_id + (new_primitive as u32)
            } else {
                state.next_primitive
            },
            held_valid: if start || phase == Phase::ABORT {
                u1:0
            } else {
                state.held_valid || new_primitive
            },
            held: if new_primitive {
                to_record(
                    draw.topology, draw.provoking_last, batch, lane, state.grant.pt_base,
                    primitive_id)
            } else {
                state.held
            },
        }
    }
}

// ---------------------------------------------------------------------------
// Tests.  Each test process plays the CP, the shader unit and the rasterizer;
// TestMemory plays the memory.

// Reads from here on fail; the line at TEST_ERROR_ONCE fails the first time only.
const TEST_ERROR_BASE = u64:0x8000_0000;
const TEST_ERROR_ONCE = u64:0x2000_0000;
const INDEX16_A = u64:0x1_0000;
const INDEX16_B = u64:0x1_0100;
const INDEX32_C = u64:0x1_0200;
const SWEEP_INDICES = u64:0x10_0000;

// Contents of the index buffers, by position.
//   A, 16 bit: 0 1 2 3 R 10 11 12 13 14 R R 20 21 R 5   (R: restart)
//   B, 16 bit: 0 1 2 ... 31 R
//   C, 32 bit: 7 0xffff 9 R 1 2
fn test_word(address: u64) -> u32 {
    let a = u16[16]:[
        0, 1, 2, 3, 0xffff, 10, 11, 12, 13, 14, 0xffff, 0xffff, 20, 21, 0xffff, 5,
    ];
    let c = u32[6]:[7, 0xffff, 9, 0xffff_ffff, 1, 2];
    let offset = address as u8 as u32;
    if address >= INDEX16_A && address < INDEX16_A + u64:32 {
        a[(offset >> u32:1) + u32:1] ++ a[offset >> u32:1]
    } else if address >= INDEX16_B && address < INDEX16_B + u64:68 {
        let low = (offset >> u32:1) as u16;
        let high = low + u16:1;
        high ++ (if low >= u16:32 { u16:0xffff } else { low })
    } else if address >= INDEX32_C && address < INDEX32_C + u64:24 {
        c[offset >> u32:2]
    } else if address >= SWEEP_INDICES && address < SWEEP_INDICES + u64:0x10_0000 {
        // One 32-bit index buffer in each page.  The page number is the position of
        // a restart; every other index is its own position.
        let position = address[2:12] as u32;
        if address[12:20] as u32 == position { u32:0xffff_ffff } else { position }
    } else {
        // Everywhere else a word holds its own address.
        address as u32
    }
}

#[cfg(test)]
proc TestMemory {
    req_r: chan<amb::AmbReq> in;
    rsp_s: chan<amb::AmbRsp> out;

    config(req_r: chan<amb::AmbReq> in, rsp_s: chan<amb::AmbRsp> out) { (req_r, rsp_s) }

    init { u1:0 }

    next(failed_once: u1) {
        let (tok, req) = recv(join(), req_r);
        assert_eq(req.write, u1:0);
        let base = amb::address_of_line(req.line);
        let rdata = for (i, acc) in u32:0..atg_config::LINE_BYTES / u32:4 {
            bit_slice_update(acc, i * u32:32, test_word(base + ((i * u32:4) as u64)))
        }(uN[atg_config::LINE_BITS]:0);
        let fail_once = base == TEST_ERROR_ONCE && failed_once == u1:0;
        let error = base >= TEST_ERROR_BASE || fail_once;
        send(tok, rsp_s, amb::AmbRsp { write: u1:0, tag: req.tag, rdata, error });
        failed_once | fail_once
    }
}

// Draw with STATE that is 0 but for the arguments.
fn linear(topology: vf_types::Topology, first: u32, count: u32, instance_count: u32) -> VfDraw {
    VfDraw { topology, first, count, instance_count, ..zero!<VfDraw>() }
}

// Indexed, one instance, with restart enabled.
fn indexed
    (topology: vf_types::Topology, index_format: vf_types::IndexFormat, index_base: u64, first: u32,
     count: u32) -> VfDraw {
    VfDraw {
        index_format, index_base, restart_enable: u1:1, ..linear(topology, first, count, u32:1)
    }
}

const UINT16 = vf_types::IndexFormat::UINT16;
const UINT32 = vf_types::IndexFormat::UINT32;

// What a test compares of a primitive.
fn brief(p: VfPrimitive) -> (u32, u8, u8, u8, u3, u1) {
    (p.primitive_id, p.vertex[0], p.vertex[1], p.vertex[2], p.free, p.last)
}

#[test]
fn cursor_test() {
    // Slots 1 and 15 of two lanes.
    let slots = u16:0x8002;
    let c = first_cursor(slots, u6:2);
    assert_eq(c, Cursor { lane: u5:0, slot: u4:1, done: u1:0 });
    let c = advance(c, slots, u6:2);
    assert_eq(c, Cursor { lane: u5:0, slot: u4:15, done: u1:0 });
    let c = advance(c, slots, u6:2);
    assert_eq(c, Cursor { lane: u5:1, slot: u4:1, done: u1:0 });
    let c = advance(advance(c, slots, u6:2), slots, u6:2);
    assert_eq(c.done, u1:1);
    assert_eq(first_cursor(u16:0, u6:2).done, u1:1);
    assert_eq(first_cursor(slots, u6:0).done, u1:1);
}

#[test]
fn attribute_value_test() {
    let raw = uN[128]:0x40;
    assert_eq(attribute_value(u8:0x22, ElementSource::MEMORY, raw), u32[4]:[0x40, 0, 0, 0]);
    // The last component is an integer 1 for an integer format out of range, but
    // a float 1 for an integer format that cannot be fetched (0x05).
    assert_eq(attribute_value(u8:0x22, ElementSource::OUT_OF_RANGE, raw), u32[4]:[0, 0, 0, 1]);
    assert_eq(
        attribute_value(u8:0x05, ElementSource::NOT_FETCHABLE, raw),
        u32[4]:[0, 0, 0, u32:0x3f80_0000]);
}

// Answers after 300 of its own activations, in which the other processes run too.
#[cfg(test)]
proc TestDelay {
    start_r: chan<()> in;
    end_s: chan<()> out;

    config(start_r: chan<()> in, end_s: chan<()> out) { (start_r, end_s) }

    init { u32:0 }

    next(left: u32) {
        let (tok, _) = recv_if(join(), start_r, left == u32:0, ());
        send_if(tok, end_s, left == u32:1, ());
        if left == u32:0 { u32:300 } else { left - u32:1 }
    }
}

// An indexed strip with restarts and a vertex offset, two instances, one
// attribute per vertex, one per instance, one that is partly out of range, and
// one whose format cannot be fetched.
#[test_proc]
proc StripWithRestartTest {
    terminator: chan<bool> out;
    draw_s: chan<VfDraw> out;
    abort_s: chan<()> out;
    idle_r: chan<()> in;
    ask_r: chan<()> in;
    grant_s: chan<VfWarpGrant> out;
    write_r: chan<VfRegWrite> in;
    launch_r: chan<VfWarpLaunch> in;
    prim_r: chan<VfPrimitive> in;
    wait_s: chan<()> out;
    waited_r: chan<()> in;

    config(terminator: chan<bool> out) {
        let (draw_s, draw_r) = chan<VfDraw>("draw");
        let (abort_s, abort_r) = chan<()>("abort");
        let (idle_s, idle_r) = chan<()>("idle");
        let (ask_s, ask_r) = chan<()>("ask");
        let (grant_s, grant_r) = chan<VfWarpGrant>("grant");
        let (write_s, write_r) = chan<VfRegWrite>("write");
        let (launch_s, launch_r) = chan<VfWarpLaunch>("launch");
        let (prim_s, prim_r) = chan<VfPrimitive>("prim");
        let (req_s, req_r) = chan<amb::AmbReq>("req");
        let (rsp_s, rsp_r) = chan<amb::AmbRsp>("rsp");
        spawn Vf(
            draw_r, abort_r, idle_s, ask_s, grant_r, write_s, launch_s, prim_s, req_s, rsp_r);
        spawn TestMemory(req_r, rsp_s);
        let (wait_s, wait_r) = chan<()>("wait");
        let (waited_s, waited_r) = chan<()>("waited");
        spawn TestDelay(wait_r, waited_s);
        (
            terminator, draw_s, abort_s, idle_r, ask_r, grant_s, write_r, launch_r, prim_r,
            wait_s, waited_r,
        )
    }

    init { () }

    next(_: ()) {
        let attrs = zero!<vf_types::AttrSlot[16]>();
        // r0: R32_UINT at 0x1004, stride 8.
        let attrs = update(
            attrs, u32:0,
            vf_attr::decode_attribute(u64:0x1004, u32:0x20_0008, u32:0x5200_0000, u32:0xffc));
        // r1..r4: R8G8B8A8_UINT at 0x2000, stride 4, per instance.
        let attrs = update(
            attrs, u32:2,
            vf_attr::decode_attribute(u64:0x2000, u32:0x0130_0004, u32:0x2200_00c1, u32:0x1000));
        // r5..r8: R32G32B32A32_SFLOAT at 0x3004, stride 16; only 0..13 exist.  Some
        // elements cross lines.
        let attrs = update(
            attrs, u32:3,
            vf_attr::decode_attribute(u64:0x3004, u32:0x20_0010, u32:0x6c00_00c5, u32:0xe0));
        // r9..r11: a format that does not exist, cut to 3 components, at an address
        // that cannot be read.
        let attrs = update(
            attrs, u32:15,
            vf_attr::decode_attribute(TEST_ERROR_BASE, u32:4, u32:0xff00_0089, u32:0));
        let draw = VfDraw {
            instance_count: u32:2,
            vertex_offset: u32:2,
            first_instance: u32:7,
            attrs,
            ..indexed(vf_types::Topology::TRIANGLE_STRIP, UINT16, INDEX16_A, u32:0, u32:16)
        };
        let tok = send(join(), draw_s, draw);
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0xa0 });

        // 12 vertices for each instance, both in one warp.
        let indices = u32[12]:[0, 1, 2, 3, 10, 11, 12, 13, 14, 20, 21, 5];
        let tok = for (lane, tok) in u32:0..u32:24 {
            let vertex = indices[lane % u32:12] + u32:2;
            let instance = if lane < u32:12 { u32:7 } else { u32:8 };
            let expect = VfRegWrite { lane: lane as u5, ..zero!<VfRegWrite>() };
            let (tok, w) = recv(tok, write_r);
            let data = u32[4]:[u32:0x1004 + vertex * u32:8, 0, 0, 0];
            assert_eq(w, VfRegWrite { reg: u6:0, count: u3:1, data, ..expect });
            let (tok, w) = recv(tok, write_r);
            let data = u32[4]:[instance * u32:4, 0x20, 0, 0];
            assert_eq(w, VfRegWrite { reg: u6:1, count: u3:4, data, ..expect });
            let (tok, w) = recv(tok, write_r);
            let a = u32:0x3004 + vertex * u32:16;
            let data = if vertex < u32:14 {
                u32[4]:[a, a + u32:4, a + u32:8, a + u32:12]
            } else {
                u32[4]:[0, 0, 0, u32:0x3f80_0000]
            };
            assert_eq(w, VfRegWrite { reg: u6:5, count: u3:4, data, ..expect });
            let (tok, w) = recv(tok, write_r);
            assert_eq((w.lane, w.reg, w.count), (lane as u5, u6:9, u3:3));
            assert_eq((w.data[0], w.data[1], w.data[2]), (u32:0, u32:0, u32:0));
            tok
        }(tok);
        // The indices of all 32 lanes, in registers 60 and 61.
        let tok = for (lane, tok) in u32:0..u32:32 {
            let (tok, w) = recv(tok, write_r);
            assert_eq((w.lane, w.reg, w.count), (lane as u5, u6:60, u3:2));
            if lane < u32:24 {
                assert_eq(w.data[0], indices[lane % u32:12] + u32:2);
                assert_eq(w.data[1], if lane < u32:12 { u32:7 } else { u32:8 });
            } else {
                ()
            };
            tok
        }(tok);

        // Runs 0 1 2 3 and 10 .. 14 make 2 and 3 triangles; 20 21 and 5 none, so
        // lanes 9..11 of each instance do not run.
        let (tok, launch) = recv(tok, launch_r);
        assert_eq(launch.mask, u32:0x001f_f1ff);
        let lanes = u8[3][5]:[[0, 1, 2], [1, 3, 2], [4, 5, 6], [5, 7, 6], [6, 7, 8]];
        let free = u3[5]:[0b001, 0b111, 0b001, 0b001, 0b111];
        let tok = for (i, tok) in u32:0..u32:10 {
            let k = i % u32:5;
            let v = lanes[k];
            let base = if i < u32:5 { u8:0xa0 } else { u8:0xac };
            let (tok, p) = recv(tok, prim_r);
            assert_eq(
                brief(p), (k, base + v[0], base + v[1], base + v[2], free[k], i == u32:9));
            assert_eq(p.kind, vf_types::PrimKind::TRIANGLE);
            tok
        }(tok);
        let (tok, _) = recv(tok, idle_r);
        send(tok, terminator, true);
    }
}

// Draws without attributes: warp boundaries, empty draws, trailing restarts,
// 32-bit indices and the last-vertex convention.
#[test_proc]
proc WarpBoundaryTest {
    terminator: chan<bool> out;
    draw_s: chan<VfDraw> out;
    abort_s: chan<()> out;
    idle_r: chan<()> in;
    ask_r: chan<()> in;
    grant_s: chan<VfWarpGrant> out;
    write_r: chan<VfRegWrite> in;
    launch_r: chan<VfWarpLaunch> in;
    prim_r: chan<VfPrimitive> in;
    wait_s: chan<()> out;
    waited_r: chan<()> in;

    config(terminator: chan<bool> out) {
        let (draw_s, draw_r) = chan<VfDraw>("draw");
        let (abort_s, abort_r) = chan<()>("abort");
        let (idle_s, idle_r) = chan<()>("idle");
        let (ask_s, ask_r) = chan<()>("ask");
        let (grant_s, grant_r) = chan<VfWarpGrant>("grant");
        let (write_s, write_r) = chan<VfRegWrite>("write");
        let (launch_s, launch_r) = chan<VfWarpLaunch>("launch");
        let (prim_s, prim_r) = chan<VfPrimitive>("prim");
        let (req_s, req_r) = chan<amb::AmbReq>("req");
        let (rsp_s, rsp_r) = chan<amb::AmbRsp>("rsp");
        spawn Vf(
            draw_r, abort_r, idle_s, ask_s, grant_r, write_s, launch_s, prim_s, req_s, rsp_r);
        spawn TestMemory(req_r, rsp_s);
        let (wait_s, wait_r) = chan<()>("wait");
        let (waited_s, waited_r) = chan<()>("waited");
        spawn TestDelay(wait_r, waited_s);
        (
            terminator, draw_s, abort_s, idle_r, ask_r, grant_s, write_r, launch_r, prim_r,
            wait_s, waited_r,
        )
    }

    init { () }

    next(_: ()) {
        type T = vf_types::Topology;
        // A fan of 40 vertices that starts at vertex 100.
        let tok = send(join(), draw_s, linear(T::TRIANGLE_FAN, u32:100, u32:40, u32:1));
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0 });
        let (tok, launch) = recv(tok, launch_r);
        assert_eq(launch.mask, u32:0xffff_ffff);
        let tok = for (i, tok) in u32:0..u32:32 {
            let (tok, w) = recv(tok, write_r);
            assert_eq((w.reg, w.data[0]), (u6:60, u32:100 + i));
            tok
        }(tok);
        // Triangle i is v[i+1] v[i+2] v[0].  29 of the 30 come out; the last one
        // waits for the next warp, which needs a second block.
        let tok = for (i, tok) in u32:0..u32:29 {
            let (tok, p) = recv(tok, prim_r);
            assert_eq(brief(p), (i, (i + u32:1) as u8, (i + u32:2) as u8, u8:0, u3:0b001, u1:0));
            tok
        }(tok);
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, wait_s, ());
        let (tok, _) = recv(tok, waited_r);
        let (tok, _, early) = recv_non_blocking(tok, prim_r, zero!<VfPrimitive>());
        assert_eq(early, false);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0x20 });
        // The second warp holds v0, v31, v32 .. v39.
        let (tok, launch) = recv(tok, launch_r);
        assert_eq(launch.mask, u32:0x3ff);
        let tok = for (i, tok) in u32:0..u32:32 {
            let (tok, w) = recv(tok, write_r);
            let v = if i == u32:0 {
                u32:100
            } else if i < u32:10 {
                u32:130 + i
            } else {
                u32:0
            };
            assert_eq((w.lane, w.data[0]), (i as u5, v));
            tok
        }(tok);
        let (tok, p) = recv(tok, prim_r);
        assert_eq(brief(p), (u32:29, u8:30, u8:31, u8:0, u3:0b111, u1:0));
        let tok = for (i, tok) in u32:0..u32:8 {
            let (tok, p) = recv(tok, prim_r);
            let end = i == u32:7;
            let free = if end { u3:0b111 } else { u3:0b001 };
            assert_eq(
                brief(p),
                (i + u32:30, (i + u32:0x21) as u8, (i + u32:0x22) as u8, u8:0x20, free, end));
            tok
        }(tok);
        let (tok, _) = recv(tok, idle_r);

        // No vertex, or no instance: no warp, no primitive, only the end.
        let tok = send(tok, draw_s, linear(T::TRIANGLE_FAN, u32:0, u32:0, u32:3));
        let (tok, _) = recv(tok, idle_r);
        let tok = send(tok, draw_s, linear(T::TRIANGLE_FAN, u32:0, u32:3, u32:0));
        let (tok, _) = recv(tok, idle_r);
        let (tok, _, asked) = recv_non_blocking(tok, ask_r, ());
        assert_eq(asked, false);

        // One vertex of a line strip: a warp in which nothing runs.
        let tok = send(tok, draw_s, linear(T::LINE_STRIP, u32:0, u32:1, u32:1));
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0x60 });
        let (tok, launch) = recv(tok, launch_r);
        assert_eq(launch.mask, u32:0);
        let (tok, _) = recv(tok, idle_r);
        let (tok, _, early) = recv_non_blocking(tok, prim_r, zero!<VfPrimitive>());
        assert_eq(early, false);

        // 32 points and then a restart: a second warp without a vertex, and the
        // last point still has the mark.
        let tok = send(tok, draw_s, indexed(T::POINT, UINT16, INDEX16_B, u32:0, u32:33));
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0xe0 });
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0xc0 });
        let (tok, launch) = recv(tok, launch_r);
        assert_eq(launch.mask, u32:0xffff_ffff);
        let (tok, launch) = recv(tok, launch_r);
        assert_eq(launch.mask, u32:0);
        let tok = for (i, tok) in u32:0..u32:32 {
            let (tok, p) = recv(tok, prim_r);
            assert_eq(brief(p), (i, u8:0xe0 + (i as u8), u8:0, u8:0, u3:0b001, i == u32:31));
            assert_eq(p.kind, vf_types::PrimKind::POINT);
            tok
        }(tok);
        let (tok, _) = recv(tok, idle_r);

        // 32-bit indices 0xffff 9 R 1 2, from first_index 1: two lines.
        let tok = send(tok, draw_s, indexed(T::LINE_STRIP, UINT32, INDEX32_C, u32:1, u32:5));
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0 });
        let (tok, launch) = recv(tok, launch_r);
        assert_eq(launch.mask, u32:0xf);
        let (tok, p) = recv(tok, prim_r);
        assert_eq(brief(p), (u32:0, u8:0, u8:1, u8:0, u3:0b011, u1:0));
        let (tok, p) = recv(tok, prim_r);
        assert_eq(brief(p), (u32:1, u8:2, u8:3, u8:0, u3:0b011, u1:1));
        assert_eq(p.kind, vf_types::PrimKind::LINE);
        let (tok, _) = recv(tok, idle_r);

        // Last-vertex convention: a strip of 4 gives 2 0 1 and 3 2 1, and the marks
        // follow the vertices (0 is free after the first, the rest after the second).
        let strip = linear(T::TRIANGLE_STRIP, u32:0, u32:4, u32:1);
        let tok = send(tok, draw_s, VfDraw { provoking_last: u1:1, ..strip });
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0x40 });
        let (tok, p) = recv(tok, prim_r);
        assert_eq(brief(p), (u32:0, u8:0x42, u8:0x40, u8:0x41, u3:0b010, u1:0));
        let (tok, p) = recv(tok, prim_r);
        assert_eq(brief(p), (u32:1, u8:0x43, u8:0x42, u8:0x41, u3:0b111, u1:1));
        let (tok, _) = recv(tok, idle_r);
        send(tok, terminator, true);
    }
}

// Memory errors in an attribute and in the index buffer, and aborts.
#[test_proc]
proc ErrorAndAbortTest {
    terminator: chan<bool> out;
    draw_s: chan<VfDraw> out;
    abort_s: chan<()> out;
    idle_r: chan<()> in;
    ask_r: chan<()> in;
    grant_s: chan<VfWarpGrant> out;
    write_r: chan<VfRegWrite> in;
    launch_r: chan<VfWarpLaunch> in;
    prim_r: chan<VfPrimitive> in;
    wait_s: chan<()> out;
    waited_r: chan<()> in;

    config(terminator: chan<bool> out) {
        let (draw_s, draw_r) = chan<VfDraw>("draw");
        let (abort_s, abort_r) = chan<()>("abort");
        let (idle_s, idle_r) = chan<()>("idle");
        let (ask_s, ask_r) = chan<()>("ask");
        let (grant_s, grant_r) = chan<VfWarpGrant>("grant");
        let (write_s, write_r) = chan<VfRegWrite>("write");
        let (launch_s, launch_r) = chan<VfWarpLaunch>("launch");
        let (prim_s, prim_r) = chan<VfPrimitive>("prim");
        let (req_s, req_r) = chan<amb::AmbReq>("req");
        let (rsp_s, rsp_r) = chan<amb::AmbRsp>("rsp");
        spawn Vf(
            draw_r, abort_r, idle_s, ask_s, grant_r, write_s, launch_s, prim_s, req_s, rsp_r);
        spawn TestMemory(req_r, rsp_s);
        let (wait_s, wait_r) = chan<()>("wait");
        let (waited_s, waited_r) = chan<()>("waited");
        spawn TestDelay(wait_r, waited_s);
        (
            terminator, draw_s, abort_s, idle_r, ask_r, grant_s, write_r, launch_r, prim_r,
            wait_s, waited_r,
        )
    }

    init { () }

    next(_: ()) {
        type T = vf_types::Topology;
        // r0: R32_UINT, stride 4, no check.
        let slot = vf_attr::decode_attribute(
            TEST_ERROR_BASE - u64:8, u32:4, u32:0x5200_0000, u32:0);
        let attrs = update(zero!<vf_types::AttrSlot[16]>(), u32:0, slot);

        // Elements 0 and 1 can be read, 2 and 3 count as 0, and the draw goes on.
        let points = linear(T::POINT, u32:0, u32:4, u32:1);
        let tok = send(join(), draw_s, VfDraw { attrs, ..points });
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0x20 });
        let data = u32[4]:[0x7fff_fff8, 0x7fff_fffc, 0, 0];
        let tok = for (i, tok) in u32:0..u32:4 {
            let (tok, w) = recv(tok, write_r);
            assert_eq((w.lane, w.reg, w.data[0]), (i as u5, u6:0, data[i]));
            tok
        }(tok);
        let (tok, launch) = recv(tok, launch_r);
        assert_eq(launch.mask, u32:0xf);
        let tok = for (i, tok) in u32:0..u32:4 {
            let (tok, p) = recv(tok, prim_r);
            assert_eq(brief(p), (i, u8:0x20 + (i as u8), u8:0, u8:0, u3:0b001, i == u32:3));
            tok
        }(tok);
        let (tok, _) = recv(tok, idle_r);
        let tok = for (_, tok) in u32:0..u32:32 {
            let (tok, _) = recv(tok, write_r);
            tok
        }(tok);

        // 32 good indices, and an error in the next piece.  Points 0..30 of the
        // first warp come out; 31 waits for a launch that never comes.
        let bad = indexed(T::POINT, UINT32, TEST_ERROR_ONCE - u64:128, u32:0, u32:36);
        let tok = send(tok, draw_s, bad);
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0 });
        let (tok, _) = recv(tok, launch_r);
        let tok = for (i, tok) in u32:0..u32:31 {
            let (tok, p) = recv(tok, prim_r);
            assert_eq(p.primitive_id, i);
            tok
        }(tok);
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0x20 });
        // Time for the read to fail; it is not tried again, and nothing more may
        // come out.
        let tok = send(tok, wait_s, ());
        let (tok, _) = recv(tok, waited_r);
        let (tok, _, a) = recv_non_blocking(tok, prim_r, zero!<VfPrimitive>());
        let (tok, _, b) = recv_non_blocking(tok, launch_r, zero!<VfWarpLaunch>());
        let (tok, _, c) = recv_non_blocking(tok, idle_r, ());
        let (tok, _, d) = recv_non_blocking(tok, ask_r, ());
        assert_eq((a, b, c, d), (false, false, false, false));
        let tok = send(tok, abort_s, ());
        let (tok, _) = recv(tok, idle_r);
        let tok = for (_, tok) in u32:0..u32:32 {
            let (tok, _) = recv(tok, write_r);
            tok
        }(tok);

        // Abort while the VF waits for a warp: it becomes idle without a grant.
        let tok = send(tok, draw_s, points);
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, abort_s, ());
        let (tok, _) = recv(tok, idle_r);

        // An abort of an idle VF changes nothing, and the next draw is not
        // disturbed.
        let tok = send(tok, abort_s, ());
        let good = vf_types::AttrSlot { base: u64:0x4000, ..slot };
        let draw = VfDraw { attrs: update(attrs, u32:0, good), count: u32:2, ..points };
        let tok = send(tok, draw_s, draw);
        let (tok, _) = recv(tok, ask_r);
        let tok = send(tok, grant_s, VfWarpGrant { pt_base: u8:0x40 });
        let (tok, w) = recv(tok, write_r);
        assert_eq((w.lane, w.data[0]), (u5:0, u32:0x4000));
        let (tok, w) = recv(tok, write_r);
        assert_eq((w.lane, w.data[0]), (u5:1, u32:0x4004));
        let (tok, launch) = recv(tok, launch_r);
        assert_eq(launch.mask, u32:0b11);
        let (tok, p) = recv(tok, prim_r);
        assert_eq(brief(p), (u32:0, u8:0x40, u8:0, u8:0, u3:0b001, u1:0));
        let (tok, p) = recv(tok, prim_r);
        assert_eq(brief(p), (u32:1, u8:0x41, u8:0, u8:0, u3:0b001, u1:1));
        let (tok, _) = recv(tok, idle_r);
        send(tok, terminator, true);
    }
}

// Primitives of a run of n vertices, written down directly.
fn sweep_primitives(topology: vf_types::Topology, n: u32) -> u32 {
    type T = vf_types::Topology;
    match topology {
        T::POINT => n,
        T::LINE => n / u32:2,
        T::LINE_STRIP => if n > u32:1 { n - u32:1 } else { u32:0 },
        T::TRIANGLE => n / u32:3,
        _ => if n > u32:2 { n - u32:2 } else { u32:0 },
    }
}

// Vertices of primitive i of a run, as positions in it: the table of ghci-1.1.md
// section 8.2.
fn sweep_vertices(topology: vf_types::Topology, i: u32) -> (u32, u32[3]) {
    type T = vf_types::Topology;
    match topology {
        T::POINT => (u32:1, u32[3]:[i, 0, 0]),
        T::LINE => (u32:2, u32[3]:[u32:2 * i, u32:2 * i + u32:1, 0]),
        T::LINE_STRIP => (u32:2, u32[3]:[i, i + u32:1, 0]),
        T::TRIANGLE => (u32:3, u32[3]:[u32:3 * i, u32:3 * i + u32:1, u32:3 * i + u32:2]),
        T::TRIANGLE_STRIP =>
            if i % u32:2 == u32:1 {
                (u32:3, u32[3]:[i, i + u32:2, i + u32:1])
            } else {
                (u32:3, u32[3]:[i, i + u32:1, i + u32:2])
            },
        _ => (u32:3, u32[3]:[i + u32:1, i + u32:2, 0]),
    }
}

// Grants every request at once, with one block after the other.
#[cfg(test)]
proc TestWarps {
    ask_r: chan<()> in;
    grant_s: chan<VfWarpGrant> out;

    config(ask_r: chan<()> in, grant_s: chan<VfWarpGrant> out) { (ask_r, grant_s) }

    init { u3:0 }

    next(n: u3) {
        let (tok, _) = recv(join(), ask_r);
        send(tok, grant_s, VfWarpGrant { pt_base: n ++ u5:0 });
        n + u3:1
    }
}

// What the sweep knows of the warp in one block.
struct SweepWarp { owned: u32, vertex: u32[32], instance: u32[32] }

// Every topology, with runs that end around the warp boundaries, two instances
// and a restart.  Each primitive must name the vertices that the table gives,
// whatever the packing; and each lane of a launch mask must be freed exactly
// once, by the last primitive that uses it.
#[test_proc]
proc TopologySweepTest {
    terminator: chan<bool> out;
    draw_s: chan<VfDraw> out;
    abort_s: chan<()> out;
    idle_r: chan<()> in;
    write_r: chan<VfRegWrite> in;
    launch_r: chan<VfWarpLaunch> in;
    prim_r: chan<VfPrimitive> in;
    wait_s: chan<()> out;
    waited_r: chan<()> in;

    config(terminator: chan<bool> out) {
        let (draw_s, draw_r) = chan<VfDraw>("draw");
        let (abort_s, abort_r) = chan<()>("abort");
        let (idle_s, idle_r) = chan<()>("idle");
        let (ask_s, ask_r) = chan<()>("ask");
        let (grant_s, grant_r) = chan<VfWarpGrant>("grant");
        let (write_s, write_r) = chan<VfRegWrite>("write");
        let (launch_s, launch_r) = chan<VfWarpLaunch>("launch");
        let (prim_s, prim_r) = chan<VfPrimitive>("prim");
        let (req_s, req_r) = chan<amb::AmbReq>("req");
        let (rsp_s, rsp_r) = chan<amb::AmbRsp>("rsp");
        spawn Vf(
            draw_r, abort_r, idle_s, ask_s, grant_r, write_s, launch_s, prim_s, req_s, rsp_r);
        spawn TestMemory(req_r, rsp_s);
        let (wait_s, wait_r) = chan<()>("wait");
        let (waited_s, waited_r) = chan<()>("waited");
        spawn TestDelay(wait_r, waited_s);
        spawn TestWarps(ask_r, grant_s);
        (
            terminator, draw_s, abort_s, idle_r, write_r, launch_r, prim_r, wait_s, waited_r,
        )
    }

    init { () }

    next(_: ()) {
        type T = vf_types::Topology;
        let topologies = T[6]:[
            T::POINT, T::LINE, T::LINE_STRIP, T::TRIANGLE, T::TRIANGLE_STRIP, T::TRIANGLE_FAN,
        ];
        // Index count, and position of the restart (255: none).
        let sizes = (u32, u32)[11]:[
            (u32:1, u32:0), (u32:2, u32:255), (u32:7, u32:255), (u32:32, u32:255),
            (u32:33, u32:32), (u32:34, u32:0), (u32:39, u32:5), (u32:40, u32:31),
            (u32:40, u32:33), (u32:58, u32:57), (u32:71, u32:36),
        ];
        let (tok, _) = for (t, (tok, block)) in u32:0..u32:6 {
            for (s, (tok, block)) in u32:0..u32:11 {
                let topology = topologies[t];
                let (count, restart) = sizes[s];
                let index_base = SWEEP_INDICES + ((restart as u64) << u32:12);
                let draw = VfDraw {
                    instance_count: u32:2, ..indexed(topology, UINT32, index_base, u32:0, count)
                };
                let tok = send(tok, draw_s, draw);
                let (tok, _) = recv(tok, idle_r);

                // All warps of the draw; `block` counts the grants of the test.
                let empty = zero!<SweepWarp[8]>();
                let (tok, warps, block, _) = for (_, (tok, warps, block, more)) in u32:0..u32:8 {
                    let (tok, launch, got) = recv_if_non_blocking(
                        tok, launch_r, more, zero!<VfWarpLaunch>());
                    if got {
                        let (tok, warp) = for (lane, (tok, warp)) in u32:0..u32:32 {
                            let (tok, w) = recv(tok, write_r);
                            assert_eq((w.lane, w.reg), (lane as u5, u6:60));
                            (
                                tok,
                                SweepWarp {
                                    vertex: update(warp.vertex, lane, w.data[0]),
                                    instance: update(warp.instance, lane, w.data[1]),
                                    ..warp
                                },
                            )
                        }((tok, SweepWarp { owned: launch.mask, ..zero!<SweepWarp>() }));
                        (tok, update(warps, block, warp), block + u3:1, true)
                    } else {
                        (tok, warps, block, false)
                    }
                }((tok, empty, block, true));

                let size_a = if restart < count { restart } else { count };
                let size_b = if restart < count { count - restart - u32:1 } else { u32:0 };
                let prims_a = sweep_primitives(topology, size_a);
                let per_instance = prims_a + sweep_primitives(topology, size_b);
                let total = u32:2 * per_instance;
                let (tok, warps) = for (k, (tok, warps)) in u32:0..u32:142 {
                    if k >= total {
                        (tok, warps)
                    } else {
                        let (tok, p) = recv(tok, prim_r);
                        let id = k % per_instance;
                        let (base, i) = if id >= prims_a {
                            (restart + u32:1, id - prims_a)
                        } else {
                            (u32:0, id)
                        };
                        let (vertices, positions) = sweep_vertices(topology, i);
                        assert_eq((p.primitive_id, p.last), (id, k + u32:1 == total));
                        let b = p.vertex[0][5:8];
                        let warp = warps[b];
                        let owned = for (j, owned) in u32:0..u32:3 {
                            let free = p.free[j+:u1];
                            if j < vertices {
                                let lane = p.vertex[j][0:5];
                                assert_eq(p.vertex[j][5:8], b);
                                // Launched, and not freed by an earlier primitive.
                                assert_eq(warp.owned[lane+:u1], u1:1);
                                assert_eq(warp.vertex[lane], base + positions[j]);
                                assert_eq(warp.instance[lane], k / per_instance);
                                owned & !((free as u32) << lane)
                            } else {
                                assert_eq(free, u1:0);
                                owned
                            }
                        }(warp.owned);
                        (tok, update(warps, b, SweepWarp { owned, ..warp }))
                    }
                }((tok, warps));
                // Every lane of every mask has been freed.
                for (b, ()) in u32:0..u32:8 { assert_eq(warps[b].owned, u32:0) }(());
                let (tok, _, extra) = recv_non_blocking(tok, prim_r, zero!<VfPrimitive>());
                assert_eq(extra, false);
                (tok, block)
            }((tok, block))
        }((join(), u3:0));
        send(tok, terminator, true);
    }
}
