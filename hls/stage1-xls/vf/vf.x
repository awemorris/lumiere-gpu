// ATG1 (Lumiere GPU) — Vertex Fetcher (atg_vf)
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import common.gpu_types;

// ============================================================================
// Constants
// ============================================================================

pub const TOPO_POINT_LIST: u4 = u4:0;               // Point list
pub const TOPO_LINE_LIST: u4 = u4:1;                // Line list
pub const TOPO_LINE_STRIP: u4 = u4:2;               // Line strip
pub const TOPO_TRI_LIST: u4 = u4:3;                 // Triangle list
pub const TOPO_TRI_STRIP: u4 = u4:4;                // Triangle strip
pub const TOPO_TRI_FAN: u4 = u4:5;                  // Triangle fan (§5.12)

const ST_IDLE: u3 = u3:0;                          // Idle state
const ST_FETCH_REQ: u3 = u3:1;                     // Issue AMB vertex fetch
const ST_FETCH_RSP: u3 = u3:2;                     // Wait AMB response
const ST_EMIT: u3 = u3:3;                          // Emit PrimCmd to RX
const ST_ABORT_DRAIN: u3 = u3:4;                   // Drain in-flight AMB rsp on abort

// ============================================================================
// Structs
// ============================================================================

// Vertex attribute load to SU 0
pub struct VertexLoad {
  warp_id: u2,                                     // Target vertex warp
  vtx_slot: u8,                                    // PT slot 0..63
  data: u32,                                       // Converted 32-bit component
  go: u1,                                          // Launch vertex warp
}

// Internal VF state
struct VfState {
  fsm: u3,                                         // Current FSM state
  kick: gpu_types::DrawKick,                       // Active draw kick
  vb_base: u32,                                    // Vertex buffer base (STATE)
  vtx_idx: u32,                                    // Current primitive start index
  sub_vtx: u2,                                     // Vertex 0..2 within primitive
  pt_slot: u6,                                     // Wrapping 64-entry PT slot
  vtx_slots: u8[3],                                // Latched PT slots for prim
  fan_v0_slot: u8,                                 // Fan anchor slot v[0]
  prim_cnt: u32,                                   // Emitted primitive count
  pending_rsp: u1,                                 // 1=AMB response outstanding
}

// ============================================================================
// Functions
// ============================================================================

// Maps GHCI topology to PrimCmd kind (0=point, 1=line, 2=trig)
pub fn topo_to_prim_kind(topo: u4) -> u2 {
  match topo {
    TOPO_POINT_LIST => u2:0,
    TOPO_LINE_LIST => u2:1,
    TOPO_LINE_STRIP => u2:1,
    _ => u2:2,
  }
}

// Returns true if topology is valid in GHCI 1.1 (0..5; 6 is invalid)
pub fn is_valid_topo(topo: u4) -> bool {
  topo <= TOPO_TRI_FAN
}

// Number of vertices per primitive (1=point, 2=line, 3=trig)
pub fn prim_verts(topo: u4) -> u32 {
  match topo {
    TOPO_POINT_LIST => u32:1,
    TOPO_LINE_LIST => u32:2,
    TOPO_LINE_STRIP => u32:2,
    _ => u32:3,
  }
}

// Vertex index advance per emitted primitive
pub fn prim_advance(topo: u4) -> u32 {
  match topo {
    TOPO_POINT_LIST => u32:1,
    TOPO_LINE_LIST => u32:2,
    TOPO_LINE_STRIP => u32:1,
    TOPO_TRI_STRIP => u32:1,
    TOPO_TRI_FAN => u32:1,
    _ => u32:3,
  }
}

// Extracts 32-bit word from 512-bit AMB line at byte offset [5:0]
pub fn extract_u32_at(line: bits[512], offset: u6) -> u32 {
  let shift = (offset as u9) << 3;
  (line >> shift) as u32
}

// ============================================================================
// Procedures
// ============================================================================

// Top-level Vertex Fetcher proc (HAS_VF=1, VF_CACHE_LINES=2)
pub proc atg_vf_top {
  ctrl_r: chan<gpu_types::StatePipe> in;
  kick_r: chan<gpu_types::DrawKick> in;
  abort_r: chan<bool> in;
  amb_req_s: chan<gpu_types::AmbReq> out;
  amb_rsp_r: chan<gpu_types::AmbRsp> in;
  vl_s: chan<VertexLoad> out;
  prim_s: chan<gpu_types::PrimCmd> out;
  busy_s: chan<bool> out;

  init { zero!<VfState>() }

  config(
    ctrl_r: chan<gpu_types::StatePipe> in,
    kick_r: chan<gpu_types::DrawKick> in,
    abort_r: chan<bool> in,
    amb_req_s: chan<gpu_types::AmbReq> out,
    amb_rsp_r: chan<gpu_types::AmbRsp> in,
    vl_s: chan<VertexLoad> out,
    prim_s: chan<gpu_types::PrimCmd> out,
    busy_s: chan<bool> out,
  ) {
    (ctrl_r, kick_r, abort_r, amb_req_s, amb_rsp_r, vl_s, prim_s, busy_s)
  }

  next(state: VfState) {
    let (tok, ctrl, ctrl_v) = recv_non_blocking(join(), ctrl_r, zero!<gpu_types::StatePipe>());
    let (tok, abort, abort_v) = recv_non_blocking(tok, abort_r, false);
    let (tok, rsp, rsp_v) = recv_non_blocking(tok, amb_rsp_r, zero!<gpu_types::AmbRsp>());
    let next_vb = if ctrl_v && ctrl.we == u1:1 && ctrl.idx == u10:0x10 {
      ctrl.wdata
    } else {
      state.vb_base
    };

    if (ctrl_v && !ctrl.core_rst_n) || (gpu_types::CFG_HAS_VF == u1:0) {
      if state.fsm != ST_IDLE { send(tok, busy_s, false); };
      zero!<VfState>()
    } else if abort_v && abort {
      if (state.pending_rsp == u1:1) && !rsp_v {
        VfState { fsm: ST_ABORT_DRAIN, vb_base: next_vb, ..state }
      } else {
        if state.fsm != ST_IDLE { send(tok, busy_s, false); };
        VfState { vb_base: next_vb, ..zero!<VfState>() }
      }
    } else if state.fsm == ST_ABORT_DRAIN {
      if rsp_v {
        send(tok, busy_s, false);
        VfState { vb_base: next_vb, ..zero!<VfState>() }
      } else {
        VfState { vb_base: next_vb, ..state }
      }
    } else if state.fsm == ST_IDLE {
      let (tok, kick, kick_v) = recv_non_blocking(tok, kick_r, zero!<gpu_types::DrawKick>());
      let pverts = prim_verts(kick.topology);
      if kick_v && is_valid_topo(kick.topology) && (kick.instance_count > u32:0) && (kick.index_count >= pverts) {
        send(tok, busy_s, true);
        VfState {
          fsm: ST_FETCH_REQ,
          kick: kick,
          vb_base: next_vb,
          vtx_idx: u32:0,
          sub_vtx: u2:0,
          pt_slot: state.pt_slot,
          vtx_slots: [u8:0, ...],
          fan_v0_slot: state.pt_slot as u8,
          prim_cnt: u32:0,
          pending_rsp: u1:0,
        }
      } else {
        VfState { vb_base: next_vb, ..state }
      }
    } else if state.fsm == ST_FETCH_REQ {
      let is_strip_or_fan = (state.kick.topology == TOPO_LINE_STRIP) ||
                            (state.kick.topology == TOPO_TRI_STRIP) ||
                            (state.kick.topology == TOPO_TRI_FAN);
      let pverts = prim_verts(state.kick.topology);
      let v_off = if is_strip_or_fan && (state.prim_cnt > u32:0) {
        pverts - u32:1
      } else {
        state.sub_vtx as u32
      };
      let base_v = ((state.kick.first_index + state.vtx_idx + v_off) as s32 + state.kick.vertex_offset) as u32;
      let byte_addr = state.vb_base + (base_v << 4);
      let pa = gpu_types::va32_to_pa40(byte_addr);
      send(tok, amb_req_s, gpu_types::AmbReq {
        write: u1:0,
        line: gpu_types::pa40_to_line34(pa),
        be: u64:0,
        wdata: bits[512]:0,
        tag: (state.pt_slot as u8),
        nocache: u1:0,
      });
      VfState { fsm: ST_FETCH_RSP, vb_base: next_vb, pending_rsp: u1:1, ..state }
    } else if state.fsm == ST_FETCH_RSP {
      if !rsp_v {
        VfState { vb_base: next_vb, ..state }
      } else if rsp.error == u1:1 {
        send(tok, busy_s, false);
        VfState { vb_base: next_vb, ..zero!<VfState>() }
      } else {
        let is_strip_or_fan = (state.kick.topology == TOPO_LINE_STRIP) ||
                              (state.kick.topology == TOPO_TRI_STRIP) ||
                              (state.kick.topology == TOPO_TRI_FAN);
        let pverts = prim_verts(state.kick.topology);
        let v_off = if is_strip_or_fan && (state.prim_cnt > u32:0) {
          pverts - u32:1
        } else {
          state.sub_vtx as u32
        };
        let base_v = ((state.kick.first_index + state.vtx_idx + v_off) as s32 + state.kick.vertex_offset) as u32;
        let byte_addr = state.vb_base + (base_v << 4);
        let val = extract_u32_at(rsp.rdata, byte_addr[0+:u6]);
        let slot_u8 = state.pt_slot as u8;
        let next_slots = if is_strip_or_fan && (state.prim_cnt > u32:0) {
          if state.kick.topology == TOPO_LINE_STRIP {
            [state.vtx_slots[1], slot_u8, u8:0]
          } else if state.kick.topology == TOPO_TRI_FAN {
            [state.vtx_slots[1], state.vtx_slots[2], slot_u8]
          } else {
            // TOPO_TRI_STRIP sliding window
            [state.vtx_slots[1], state.vtx_slots[2], slot_u8]
          }
        } else {
          update(state.vtx_slots, state.sub_vtx, slot_u8)
        };
        let need_more = if is_strip_or_fan && (state.prim_cnt > u32:0) {
          false
        } else {
          ((state.sub_vtx as u32) + u32:1) < pverts
        };
        send(tok, vl_s, VertexLoad {
          warp_id: u2:0,
          vtx_slot: slot_u8,
          data: val,
          go: if need_more { u1:0 } else { u1:1 },
        });
        VfState {
          fsm: if need_more { ST_FETCH_REQ } else { ST_EMIT },
          vb_base: next_vb,
          sub_vtx: if need_more { state.sub_vtx + u2:1 } else { u2:0 },
          pt_slot: state.pt_slot + u6:1,
          vtx_slots: next_slots,
          pending_rsp: u1:0,
          ..state
        }
      }
    } else {
      // ST_EMIT
      let adv = prim_advance(state.kick.topology);
      let pverts = prim_verts(state.kick.topology);
      let next_vtx = state.vtx_idx + adv;
      let is_last = ((next_vtx + pverts) > state.kick.index_count) as u1;
      let (slot0, slot1, slot2) = if state.kick.topology == TOPO_TRI_FAN {
        // §5.12 TRIANGLE_FAN: triangle i = (v[i+1], v[i+2], v[0]), provoking v[i+1]
        (state.vtx_slots[1], state.vtx_slots[2], state.fan_v0_slot)
      } else if (state.kick.topology == TOPO_TRI_STRIP) && (state.prim_cnt[0+:u1] == u1:1) {
        // Odd triangle in strip swaps v1/v2 while preserving provoking vertex vtx0 (ghci-1.1.md:3227)
        (state.vtx_slots[0], state.vtx_slots[2], state.vtx_slots[1])
      } else {
        (state.vtx_slots[0], state.vtx_slots[1], state.vtx_slots[2])
      };
      send(tok, prim_s, gpu_types::PrimCmd {
        vtx0: slot0, vtx1: slot1, vtx2: slot2,
        kind: topo_to_prim_kind(state.kick.topology), last: is_last,
      });
      if is_last == u1:1 {
        send(tok, busy_s, false);
        VfState { vb_base: next_vb, pt_slot: state.pt_slot, ..zero!<VfState>() }
      } else {
        VfState {
          fsm: ST_FETCH_REQ, vb_base: next_vb, vtx_idx: next_vtx,
          prim_cnt: state.prim_cnt + u32:1, ..state
        }
      }
    }
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_vf_helpers() {
  assert_eq(topo_to_prim_kind(TOPO_POINT_LIST), u2:0);
  assert_eq(topo_to_prim_kind(TOPO_LINE_STRIP), u2:1);
  assert_eq(topo_to_prim_kind(TOPO_TRI_FAN), u2:2);
  assert_eq(is_valid_topo(TOPO_TRI_FAN), true);
  assert_eq(is_valid_topo(u4:6), false);
  assert_eq(prim_verts(TOPO_TRI_FAN), u32:3);
  assert_eq(prim_advance(TOPO_TRI_FAN), u32:1);
  let line = (bits[512]:0xDEAD_BEEF << 128);
  assert_eq(extract_u32_at(line, u6:16), u32:0xDEAD_BEEF);
}

#[test_proc]
proc test_vf_draw_tri_list_and_fan {
  terminator: chan<bool> out;
  ctrl_s: chan<gpu_types::StatePipe> out;
  kick_s: chan<gpu_types::DrawKick> out;
  abort_s: chan<bool> out;
  amb_req_r: chan<gpu_types::AmbReq> in;
  amb_rsp_s: chan<gpu_types::AmbRsp> out;
  vl_r: chan<VertexLoad> in;
  prim_r: chan<gpu_types::PrimCmd> in;
  busy_r: chan<bool> in;

  init { () }

  config(terminator: chan<bool> out) {
    let (ctrl_s, ctrl_r) = chan<gpu_types::StatePipe>("ctrl");
    let (kick_s, kick_r) = chan<gpu_types::DrawKick>("kick");
    let (abort_s, abort_r) = chan<bool>("abort");
    let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
    let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
    let (vl_s, vl_r) = chan<VertexLoad>("vl");
    let (prim_s, prim_r) = chan<gpu_types::PrimCmd>("prim");
    let (busy_s, busy_r) = chan<bool>("busy");
    spawn atg_vf_top(ctrl_r, kick_r, abort_r, amb_req_s, amb_rsp_r, vl_s, prim_s, busy_s);
    (terminator, ctrl_s, kick_s, abort_s, amb_req_r, amb_rsp_s, vl_r, prim_r, busy_r)
  }

  next(state: ()) {
    let tok = send(join(), ctrl_s, gpu_types::StatePipe {
      we: u1:1, idx: u10:0x10, wdata: u32:0x8000_0000, ctrl: u8:0, core_rst_n: u1:1,
    });
    // 1. Non-multiple TRI_LIST index_count=4 -> only 1 triangle emitted, no OOB fetch
    let tok = send(tok, kick_s, gpu_types::DrawKick {
      index_count: u32:4, instance_count: u32:1, first_index: u32:0,
      vertex_offset: s32:0, first_instance: u32:0, indexed: u1:0, topology: TOPO_TRI_LIST,
    });
    let (tok, b0) = recv(tok, busy_r);
    assert_eq(b0, true);
    let (tok, r0) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: u1:0, tag: r0.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0 });
    let (tok, _) = recv(tok, vl_r);
    let (tok, r1) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: u1:0, tag: r1.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0 });
    let (tok, _) = recv(tok, vl_r);
    let (tok, r2) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: u1:0, tag: r2.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0 });
    let (tok, _) = recv(tok, vl_r);
    let (tok, p0) = recv(tok, prim_r);
    assert_eq(p0.last, u1:1);
    let (tok, b1) = recv(tok, busy_r);
    assert_eq(b1, false);

    // 2. Real 4-vertex TOPO_TRI_FAN -> tri 0: (v1=4, v2=5, v0=3), tri 1: (v2=5, v3=6, v0=3)
    let tok = send(tok, kick_s, gpu_types::DrawKick {
      index_count: u32:4, instance_count: u32:1, first_index: u32:0,
      vertex_offset: s32:0, first_instance: u32:0, indexed: u1:0, topology: TOPO_TRI_FAN,
    });
    let (tok, _) = recv(tok, busy_r);
    let (tok, f0) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: u1:0, tag: f0.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0 });
    let (tok, _) = recv(tok, vl_r);
    let (tok, f1) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: u1:0, tag: f1.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0 });
    let (tok, _) = recv(tok, vl_r);
    let (tok, f2) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: u1:0, tag: f2.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0 });
    let (tok, _) = recv(tok, vl_r);
    let (tok, fp0) = recv(tok, prim_r);
    assert_eq(fp0, gpu_types::PrimCmd { vtx0: u8:4, vtx1: u8:5, vtx2: u8:3, kind: u2:2, last: u1:0 });
    let (tok, f3) = recv(tok, amb_req_r);
    assert_eq(f3.line, u34:0x00_2000_000); // v[3] at offset 48 within same 64B line
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: u1:0, tag: f3.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0 });
    let (tok, _) = recv(tok, vl_r);
    let (tok, fp1) = recv(tok, prim_r);
    assert_eq(fp1, gpu_types::PrimCmd { vtx0: u8:5, vtx1: u8:6, vtx2: u8:3, kind: u2:2, last: u1:1 });
    let (tok, b2) = recv(tok, busy_r);
    assert_eq(b2, false);

    // 3. 4-vertex TOPO_TRI_STRIP -> tri 0: (v0=7, v1=8, v2=9), tri 1: (v1=8, v3=10, v2=9)
    let tok = send(tok, kick_s, gpu_types::DrawKick {
      index_count: u32:4, instance_count: u32:1, first_index: u32:0,
      vertex_offset: s32:0, first_instance: u32:0, indexed: u1:0, topology: TOPO_TRI_STRIP,
    });
    let (tok, _) = recv(tok, busy_r);
    let (tok, t0) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: u1:0, tag: t0.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0 });
    let (tok, _) = recv(tok, vl_r);
    let (tok, t1) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: u1:0, tag: t1.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0 });
    let (tok, _) = recv(tok, vl_r);
    let (tok, t2) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: u1:0, tag: t2.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0 });
    let (tok, _) = recv(tok, vl_r);
    let (tok, tp0) = recv(tok, prim_r);
    assert_eq(tp0, gpu_types::PrimCmd { vtx0: u8:7, vtx1: u8:8, vtx2: u8:9, kind: u2:2, last: u1:0 });
    let (tok, t3) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: u1:0, tag: t3.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0 });
    let (tok, _) = recv(tok, vl_r);
    let (tok, tp1) = recv(tok, prim_r);
    assert_eq(tp1, gpu_types::PrimCmd { vtx0: u8:8, vtx1: u8:10, vtx2: u8:9, kind: u2:2, last: u1:1 });
    let (tok, b3) = recv(tok, busy_r);
    assert_eq(b3, false);
    send(tok, terminator, true);
  }
}
