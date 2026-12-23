// ATG1 (Lumiere GPU) — Rasterizer (atg_rx)
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import common.gpu_types;

// ============================================================================
// Constants
// ============================================================================

pub const FIXED_ONE: u32 = u32:0x3F80_0000;           // IEEE-754 1.0f
pub const MAX_LINE_WIDTH: u32 = u32:0x417F_0000;      // IEEE-754 15.9375f (ghci-1.1.md:1204)

const ST_IDLE: u3 = u3:0;                          // Idle state
const ST_PT_REQ: u3 = u3:1;                        // Request PT vertex coord
const ST_PT_RSP: u3 = u3:2;                        // Wait PT response
const ST_MUL_REQ: u3 = u3:3;                       // Externalized hw_mul edge check
const ST_MUL_RSP: u3 = u3:4;                       // Wait hw_mul response
const ST_ABORT_DRAIN: u3 = u3:5;                   // Drain in-flight PT/mul rsp on abort

// ============================================================================
// Structs
// ============================================================================

// PT read request to SU 0
pub struct PtReadReq {
  idx: u8,                                         // Vertex slot in atg_su_pt
  word: u7,                                        // Varying word 0..70
}

// Externalized hw_mul request (LAT>=2)
pub struct RxMulReq {
  a: s32,                                          // Signed operand A
  b: s32,                                          // Signed operand B
}

// Fragment warp launch to SU 0 (protocols.md fl_info[95:0])
pub struct FragLaunch {
  x: u16,                                          // Quad X
  y: u16,                                          // Quad Y
  seq: u16,                                        // Sequence number
  front: u1,                                       // Front-facing
  layer: u12,                                      // Render target layer
  prim_id: u32,                                    // Primitive ID
}

// Rasterizer state
struct RxState {
  fsm: u3,                                         // FSM state
  prim: gpu_types::PrimCmd,                        // Active primitive
  qx: u16,                                         // Latched quad X
  qy: u16,                                         // Latched quad Y
  line_w_f32: u32,                                 // Clamped line width
  seq_cnt: u16,                                    // Monotonic quad sequence
  prim_id: u32,                                    // Current primitive ID
  pending_pt: u1,                                  // 1=PT read response outstanding
  pending_mul: u1,                                 // 1=hw_mul response outstanding
}

// ============================================================================
// Functions
// ============================================================================

// Clamps line width < 1.0f to 1.0f and > 15.9375f / +Inf to 15.9375f (ghci-1.1.md:1204)
pub fn clamp_line_width_f32(w: u32) -> u32 {
  let is_neg = w[31+:u1] == u1:1;
  let is_nan = (w[23+:u8] == u8:0xFF) && (w[0+:u23] != u23:0);
  if is_neg || is_nan || (w < FIXED_ONE) {
    FIXED_ONE
  } else if w > MAX_LINE_WIDTH {
    MAX_LINE_WIDTH
  } else {
    w
  }
}

// Guard-band bounding box check (RX_ENABLE_CPOLY=0)
pub fn in_guard_band(x: s16, y: s16) -> bool {
  (x >= s16:-2048) && (x <= s16:2047) && (y >= s16:-2048) && (y <= s16:2047)
}

// ============================================================================
// Procedures
// ============================================================================

// Top-level Rasterizer proc (HAS_RX=1, CPOLY=0, MSAA=0, EARLY_Z=0)
pub proc atg_rx_top {
  ctrl_r: chan<gpu_types::StatePipe> in;
  prim_r: chan<gpu_types::PrimCmd> in;
  abort_r: chan<bool> in;
  pt_req_s: chan<PtReadReq> out;
  pt_rdata_r: chan<u32> in;
  mul_req_s: chan<RxMulReq> out;
  mul_rsp_r: chan<s64> in;
  ord_s: chan<gpu_types::OrdAlloc> out;
  fl_s: chan<FragLaunch> out;
  busy_s: chan<bool> out;

  init { RxState { line_w_f32: FIXED_ONE, ..zero!<RxState>() } }

  config(
    ctrl_r: chan<gpu_types::StatePipe> in,
    prim_r: chan<gpu_types::PrimCmd> in,
    abort_r: chan<bool> in,
    pt_req_s: chan<PtReadReq> out,
    pt_rdata_r: chan<u32> in,
    mul_req_s: chan<RxMulReq> out,
    mul_rsp_r: chan<s64> in,
    ord_s: chan<gpu_types::OrdAlloc> out,
    fl_s: chan<FragLaunch> out,
    busy_s: chan<bool> out,
  ) {
    (ctrl_r, prim_r, abort_r, pt_req_s, pt_rdata_r, mul_req_s, mul_rsp_r, ord_s, fl_s, busy_s)
  }

  next(state: RxState) {
    let (tok, ctrl, ctrl_v) = recv_non_blocking(join(), ctrl_r, zero!<gpu_types::StatePipe>());
    let (tok, abort, abort_v) = recv_non_blocking(tok, abort_r, false);
    let (tok, x_raw, r_v) = recv_non_blocking(tok, pt_rdata_r, u32:0);
    let (tok, _, m_v) = recv_non_blocking(tok, mul_rsp_r, s64:0);
    let next_lw = if ctrl_v && ctrl.we == u1:1 && ctrl.idx == u10:0x30 {
      clamp_line_width_f32(ctrl.wdata)
    } else {
      state.line_w_f32
    };
    let next_ppt = state.pending_pt & (!r_v as u1);
    let next_pmul = state.pending_mul & (!m_v as u1);
    let any_pending = (next_ppt | next_pmul) == u1:1;

    if (ctrl_v && !ctrl.core_rst_n) || (gpu_types::CFG_HAS_RX == u1:0) {
      if state.fsm != ST_IDLE { send(tok, busy_s, false); };
      RxState { line_w_f32: FIXED_ONE, ..zero!<RxState>() }
    } else if abort_v && abort {
      if any_pending {
        RxState { fsm: ST_ABORT_DRAIN, line_w_f32: next_lw, pending_pt: next_ppt, pending_mul: next_pmul, ..state }
      } else {
        if state.fsm != ST_IDLE { send(tok, busy_s, false); };
        RxState { line_w_f32: next_lw, ..zero!<RxState>() }
      }
    } else if state.fsm == ST_ABORT_DRAIN {
      if !any_pending {
        send(tok, busy_s, false);
        RxState { line_w_f32: next_lw, ..zero!<RxState>() }
      } else {
        RxState { line_w_f32: next_lw, pending_pt: next_ppt, pending_mul: next_pmul, ..state }
      }
    } else if state.fsm == ST_IDLE {
      let (tok, prim, prim_v) = recv_non_blocking(tok, prim_r, zero!<gpu_types::PrimCmd>());
      if prim_v {
        send(tok, busy_s, true);
        RxState { fsm: ST_PT_REQ, prim: prim, line_w_f32: next_lw, ..state }
      } else {
        RxState { line_w_f32: next_lw, ..state }
      }
    } else if state.fsm == ST_PT_REQ {
      send(tok, pt_req_s, PtReadReq { idx: state.prim.vtx0, word: u7:0 });
      RxState { fsm: ST_PT_RSP, line_w_f32: next_lw, pending_pt: u1:1, ..state }
    } else if state.fsm == ST_PT_RSP {
      if !r_v {
        RxState { line_w_f32: next_lw, ..state }
      } else {
        let qx = x_raw[0+:u16];
        let qy = x_raw[16+:u16];
        if in_guard_band(qx as s16, qy as s16) {
          RxState { fsm: ST_MUL_REQ, qx: qx, qy: qy, line_w_f32: next_lw, pending_pt: u1:0, ..state }
        } else {
          send(tok, busy_s, false);
          RxState {
            fsm: ST_IDLE,
            line_w_f32: next_lw,
            pending_pt: u1:0,
            prim_id: if state.prim.last == u1:1 { u32:0 } else { state.prim_id + u32:1 },
            ..state
          }
        }
      }
    } else if state.fsm == ST_MUL_REQ {
      send(tok, mul_req_s, RxMulReq { a: (state.qx as s16) as s32, b: (state.qy as s16) as s32 });
      RxState { fsm: ST_MUL_RSP, line_w_f32: next_lw, pending_mul: u1:1, ..state }
    } else {
      // ST_MUL_RSP
      if !m_v {
        RxState { line_w_f32: next_lw, ..state }
      } else {
        send(tok, ord_s, gpu_types::OrdAlloc { seq: state.seq_cnt, draw_id: u8:0 });
        send(tok, fl_s, FragLaunch {
          x: state.qx, y: state.qy, seq: state.seq_cnt, front: u1:1,
          layer: u12:0, prim_id: state.prim_id,
        });
        send(tok, busy_s, false);
        RxState {
          fsm: ST_IDLE,
          line_w_f32: next_lw,
          pending_mul: u1:0,
          seq_cnt: state.seq_cnt + u16:1,
          prim_id: if state.prim.last == u1:1 { u32:0 } else { state.prim_id + u32:1 },
          ..state
        }
      }
    }
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_rx_helpers() {
  assert_eq(clamp_line_width_f32(u32:0x3F00_0000), FIXED_ONE); // 0.5f -> 1.0f
  assert_eq(clamp_line_width_f32(u32:0xBF80_0000), FIXED_ONE); // -1.0f -> 1.0f
  assert_eq(clamp_line_width_f32(u32:0x7FC0_0000), FIXED_ONE); // NaN -> 1.0f
  assert_eq(clamp_line_width_f32(u32:0x4000_0000), u32:0x4000_0000); // 2.0f -> 2.0f
  assert_eq(clamp_line_width_f32(u32:0x4200_0000), MAX_LINE_WIDTH); // 32.0f -> 15.9375f
  assert_eq(in_guard_band(s16:100, s16:100), true);
  assert_eq(in_guard_band(s16:3000, s16:0), false);
}

#[test_proc]
proc test_rx_prim_to_frag_and_cull {
  terminator: chan<bool> out;
  ctrl_s: chan<gpu_types::StatePipe> out;
  prim_s: chan<gpu_types::PrimCmd> out;
  abort_s: chan<bool> out;
  pt_req_r: chan<PtReadReq> in;
  pt_rdata_s: chan<u32> out;
  mul_req_r: chan<RxMulReq> in;
  mul_rsp_s: chan<s64> out;
  ord_r: chan<gpu_types::OrdAlloc> in;
  fl_r: chan<FragLaunch> in;
  busy_r: chan<bool> in;

  init { () }

  config(terminator: chan<bool> out) {
    let (ctrl_s, ctrl_r) = chan<gpu_types::StatePipe>("ctrl");
    let (prim_s, prim_r) = chan<gpu_types::PrimCmd>("prim");
    let (abort_s, abort_r) = chan<bool>("abort");
    let (pt_req_s, pt_req_r) = chan<PtReadReq>("pt_req");
    let (pt_rdata_s, pt_rdata_r) = chan<u32>("pt_rdata");
    let (mul_req_s, mul_req_r) = chan<RxMulReq>("mul_req");
    let (mul_rsp_s, mul_rsp_r) = chan<s64>("mul_rsp");
    let (ord_s, ord_r) = chan<gpu_types::OrdAlloc>("ord");
    let (fl_s, fl_r) = chan<FragLaunch>("fl");
    let (busy_s, busy_r) = chan<bool>("busy");
    spawn atg_rx_top(ctrl_r, prim_r, abort_r, pt_req_s, pt_rdata_r,
                     mul_req_s, mul_rsp_r, ord_s, fl_s, busy_s);
    (terminator, ctrl_s, prim_s, abort_s, pt_req_r, pt_rdata_s,
     mul_req_r, mul_rsp_s, ord_r, fl_r, busy_r)
  }

  next(state: ()) {
    let tok = send(join(), prim_s, gpu_types::PrimCmd {
      vtx0: u8:0, vtx1: u8:1, vtx2: u8:2, kind: u2:2, last: u1:0,
    });
    let (tok, _) = recv(tok, busy_r);
    let (tok, pt_req) = recv(tok, pt_req_r);
    assert_eq(pt_req.idx, u8:0);
    let tok = send(tok, pt_rdata_s, u32:0x0020_0010); // x=16, y=32
    let (tok, mreq) = recv(tok, mul_req_r);
    let tok = send(tok, mul_rsp_s, (mreq.a as s64) * (mreq.b as s64));
    let (tok, ord) = recv(tok, ord_r);
    assert_eq(ord.seq, u16:0);
    let (tok, fl) = recv(tok, fl_r);
    assert_eq(fl.x, u16:16);
    assert_eq(fl.y, u16:32);
    assert_eq(fl.prim_id, u32:0);
    let (tok, b1) = recv(tok, busy_r);
    assert_eq(b1, false);

    // Guard-band cull on last=1 resets prim_id
    let tok = send(tok, prim_s, gpu_types::PrimCmd {
      vtx0: u8:3, vtx1: u8:4, vtx2: u8:5, kind: u2:2, last: u1:1,
    });
    let (tok, _) = recv(tok, busy_r);
    let (tok, _) = recv(tok, pt_req_r);
    let tok = send(tok, pt_rdata_s, u32:0x0000_0BB8); // x=3000 (OOB)
    let (tok, b2) = recv(tok, busy_r);
    assert_eq(b2, false);
    send(tok, terminator, true);
  }
}
