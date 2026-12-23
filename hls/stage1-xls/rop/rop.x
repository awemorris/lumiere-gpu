// ATG1 (Lumiere GPU) — Render Output Backend (atg_rop)
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import common.gpu_types;
import common.fmt;

// ============================================================================
// Constants
// ============================================================================

pub const CMP_NEVER: u3 = u3:0;                    // Never pass
pub const CMP_LESS: u3 = u3:1;                     // Pass if src < dst
pub const CMP_EQUAL: u3 = u3:2;                    // Pass if src == dst
pub const CMP_LEQUAL: u3 = u3:3;                   // Pass if src <= dst
pub const CMP_GREATER: u3 = u3:4;                  // Pass if src > dst
pub const CMP_NEQUAL: u3 = u3:5;                   // Pass if src != dst
pub const CMP_GEQUAL: u3 = u3:6;                   // Pass if src >= dst
pub const CMP_ALWAYS: u3 = u3:7;                   // Always pass

const ST_IDLE: u3 = u3:0;                          // Idle state
const ST_MUL_REQ: u3 = u3:1;                       // Externalized y*pitch hw_mul
const ST_MUL_RSP: u3 = u3:2;                       // Wait hw_mul response
const ST_WB_REQ: u3 = u3:3;                        // Issue color writeback
const ST_WB_RSP: u3 = u3:4;                        // Wait writeback response
const ST_ABORT_DRAIN: u3 = u3:5;                   // Drain in-flight mul/AMB rsp on abort

// ============================================================================
// Structs
// ============================================================================

// Depth/Stencil pipeline configuration
pub struct RopConfig {
  color_base: u40,                                 // MRT0 base PA
  ds_base: u40,                                    // Depth24/S8 base PA
  pitch_bytes: u16,                                // Row stride in bytes
  depth_test_en: u1,                               // Depth test enable
  depth_write_en: u1,                              // Depth write enable
  depth_func: u3,                                  // Depth compare function
  stencil_en: u1,                                  // Stencil test enable (ROP_STENCIL=1)
}

// Externalized hw_mul request (y * pitch_bytes, LAT>=2)
pub struct RopMulReq {
  a: u16,                                          // Quad Y
  b: u16,                                          // Pitch bytes
}

// Internal ROP state
struct RopState {
  fsm: u3,                                         // FSM state
  cfg: RopConfig,                                  // Active ROP state
  frag: gpu_types::FragExport,                     // Active fragment quad
  ord: gpu_types::OrdAlloc,                        // Active sequence alloc
  has_ord: u1,                                     // 1=ord latched
  has_frag: u1,                                    // 1=frag latched
  wb_pa: u40,                                      // Computed color PA
  occ_count: u40,                                  // 40-bit occlusion counter
  pending_mul: u1,                                 // 1=hw_mul response outstanding
  pending_amb: u1,                                 // 1=AMB response outstanding
}

// ============================================================================
// Functions
// ============================================================================

// Complete 8-op Depth comparison helper (ghci-1.1.md:1862)
pub fn depth_compare(func: u3, src_z: u24, dst_z: u24) -> bool {
  match func {
    CMP_NEVER => false,
    CMP_LESS => src_z < dst_z,
    CMP_EQUAL => src_z == dst_z,
    CMP_LEQUAL => src_z <= dst_z,
    CMP_GREATER => src_z > dst_z,
    CMP_NEQUAL => src_z != dst_z,
    CMP_GEQUAL => src_z >= dst_z,
    _ => true,
  }
}

// Evaluates Depth24_S8 update; never writes depth bytes when test or write is off (§5.12)
pub fn eval_depth_write(cfg: RopConfig, src_z: u24, cur_ds: fmt::Depth24S8) -> (bool, fmt::Depth24S8) {
  let pass = if cfg.depth_test_en == u1:1 {
    depth_compare(cfg.depth_func, src_z, cur_ds.depth)
  } else {
    true
  };
  let write_z = (cfg.depth_test_en == u1:1) && (cfg.depth_write_en == u1:1) && pass;
  let next_z = if write_z { src_z } else { cur_ds.depth };
  (pass, fmt::Depth24S8 { depth: next_z, stencil: cur_ds.stencil })
}

// Places 32-bit color word at exact byte offset pa[5:0] inside 512-bit AMB write line
pub fn place_color_512(color32: u32, offset: u6) -> bits[512] {
  let shift = (offset as u9) << 3;
  (color32 as bits[512]) << shift
}

// Popcount of 4-bit quad sample mask
pub fn mask_popcount4(m: u4) -> u40 {
  (m[0+:u1] as u40) + (m[1+:u1] as u40) + (m[2+:u1] as u40) + (m[3+:u1] as u40)
}

// ============================================================================
// Procedures
// ============================================================================

// Top-level Render Output proc (HAS_ROP=1, MRT_COUNT=1, ROP_STENCIL=1)
pub proc atg_rop_top {
  ctrl_r: chan<gpu_types::StatePipe> in;
  abort_r: chan<bool> in;
  cfg_r: chan<RopConfig> in;
  ord_r: chan<gpu_types::OrdAlloc> in;
  frag_r: chan<gpu_types::FragExport> in;
  mul_req_s: chan<RopMulReq> out;
  mul_rsp_r: chan<u32> in;
  amb_req_s: chan<gpu_types::AmbReq> out;
  amb_rsp_r: chan<gpu_types::AmbRsp> in;
  occ_s: chan<u40> out;

  init { zero!<RopState>() }

  config(
    ctrl_r: chan<gpu_types::StatePipe> in,
    abort_r: chan<bool> in,
    cfg_r: chan<RopConfig> in,
    ord_r: chan<gpu_types::OrdAlloc> in,
    frag_r: chan<gpu_types::FragExport> in,
    mul_req_s: chan<RopMulReq> out,
    mul_rsp_r: chan<u32> in,
    amb_req_s: chan<gpu_types::AmbReq> out,
    amb_rsp_r: chan<gpu_types::AmbRsp> in,
    occ_s: chan<u40> out,
  ) {
    (ctrl_r, abort_r, cfg_r, ord_r, frag_r, mul_req_s, mul_rsp_r, amb_req_s, amb_rsp_r, occ_s)
  }

  next(state: RopState) {
    let (tok, ctrl, ctrl_v) = recv_non_blocking(join(), ctrl_r, zero!<gpu_types::StatePipe>());
    let (tok, abort, abort_v) = recv_non_blocking(tok, abort_r, false);
    let (tok, new_cfg, cfg_v) = recv_non_blocking(tok, cfg_r, state.cfg);
    let (tok, row_off, m_v) = recv_non_blocking(tok, mul_rsp_r, u32:0);
    let (tok, rsp, rsp_v) = recv_non_blocking(tok, amb_rsp_r, zero!<gpu_types::AmbRsp>());
    let cfg = if cfg_v { new_cfg } else { state.cfg };
    let next_pmul = state.pending_mul & (!m_v as u1);
    let next_pamb = state.pending_amb & (!rsp_v as u1);
    let any_pending = (next_pmul | next_pamb) == u1:1;

    if (ctrl_v && !ctrl.core_rst_n) || (gpu_types::CFG_HAS_ROP == u1:0) {
      RopState { cfg: cfg, ..zero!<RopState>() }
    } else if abort_v && abort {
      if any_pending {
        RopState { fsm: ST_ABORT_DRAIN, cfg: cfg, occ_count: state.occ_count, pending_mul: next_pmul, pending_amb: next_pamb, ..zero!<RopState>() }
      } else {
        RopState { cfg: cfg, occ_count: state.occ_count, ..zero!<RopState>() }
      }
    } else if state.fsm == ST_ABORT_DRAIN {
      if !any_pending {
        RopState { cfg: cfg, occ_count: state.occ_count, ..zero!<RopState>() }
      } else {
        RopState { cfg: cfg, occ_count: state.occ_count, pending_mul: next_pmul, pending_amb: next_pamb, ..state }
      }
    } else if state.fsm == ST_IDLE {
      let (tok, ord, ord_v) = if state.has_ord == u1:0 {
        recv_non_blocking(tok, ord_r, state.ord)
      } else {
        (tok, state.ord, false)
      };
      let (tok, frag, frag_v) = if state.has_frag == u1:0 {
        recv_non_blocking(tok, frag_r, state.frag)
      } else {
        (tok, state.frag, false)
      };
      let ord_ok = (state.has_ord == u1:1) || ord_v;
      let frag_ok = (state.has_frag == u1:1) || frag_v;
      if ord_ok && frag_ok {
        if frag.mask == u4:0 {
          send(tok, occ_s, state.occ_count);
          RopState { cfg: cfg, has_ord: u1:0, has_frag: u1:0, ..state }
        } else {
          let src_z = frag.depth[0+:u24];
          let (pass, _) = eval_depth_write(cfg, src_z, fmt::Depth24S8 { depth: u24:0xFF_FFFF, stencil: u8:0 });
          if pass {
            RopState {
              fsm: ST_MUL_REQ, cfg: cfg, frag: frag, ord: ord,
              has_ord: u1:0, has_frag: u1:0, ..state
            }
          } else {
            send(tok, occ_s, state.occ_count);
            RopState { cfg: cfg, has_ord: u1:0, has_frag: u1:0, ..state }
          }
        }
      } else {
        RopState {
          cfg: cfg,
          ord: ord,
          frag: frag,
          has_ord: ord_ok as u1,
          has_frag: frag_ok as u1,
          ..state
        }
      }
    } else if state.fsm == ST_MUL_REQ {
      send(tok, mul_req_s, RopMulReq { a: state.frag.y, b: cfg.pitch_bytes });
      RopState { fsm: ST_MUL_RSP, cfg: cfg, pending_mul: u1:1, ..state }
    } else if state.fsm == ST_MUL_RSP {
      if !m_v {
        RopState { cfg: cfg, ..state }
      } else {
        let pa = cfg.color_base + (row_off as u40) + ((state.frag.x as u40) << 2);
        RopState { fsm: ST_WB_REQ, cfg: cfg, wb_pa: pa, pending_mul: u1:0, ..state }
      }
    } else if state.fsm == ST_WB_REQ {
      let off = state.wb_pa[0+:u6];
      send(tok, amb_req_s, gpu_types::AmbReq {
        write: u1:1,
        line: gpu_types::pa40_to_line34(state.wb_pa),
        be: (u64:0xF << off),
        wdata: place_color_512(state.frag.color[0+:u32], off),
        tag: state.ord.seq[0+:u8],
        nocache: u1:0,
      });
      RopState { fsm: ST_WB_RSP, cfg: cfg, pending_amb: u1:1, ..state }
    } else {
      // ST_WB_RSP
      if !rsp_v {
        RopState { cfg: cfg, ..state }
      } else {
        let next_occ = if rsp.error == u1:0 {
          state.occ_count + mask_popcount4(state.frag.mask)
        } else {
          state.occ_count
        };
        send(tok, occ_s, next_occ);
        RopState { fsm: ST_IDLE, cfg: cfg, occ_count: next_occ, pending_amb: u1:0, ..state }
      }
    }
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_rop_depth_ops_and_placement() {
  assert_eq(depth_compare(CMP_GREATER, u24:20, u24:10), true);
  assert_eq(depth_compare(CMP_NEQUAL, u24:10, u24:10), false);
  assert_eq(depth_compare(CMP_GEQUAL, u24:10, u24:10), true);
  assert_eq(mask_popcount4(u4:0b1011), u40:3);
  let w = place_color_512(u32:0x11223344, u6:16);
  assert_eq((w >> 128) as u32, u32:0x11223344);

  let cfg_off = RopConfig {
    color_base: u40:0, ds_base: u40:0, pitch_bytes: u16:2560,
    depth_test_en: u1:0, depth_write_en: u1:1, depth_func: CMP_LESS, stencil_en: u1:0,
  };
  let cur = fmt::Depth24S8 { depth: u24:0x800000, stencil: u8:0x12 };
  let (pass0, out0) = eval_depth_write(cfg_off, u24:0x100000, cur);
  assert_eq(pass0, true);
  assert_eq(out0.depth, u24:0x800000); // §5.12: depth off -> unchanged
}

#[test_proc]
proc test_rop_writeback_subline_and_err {
  terminator: chan<bool> out;
  ctrl_s: chan<gpu_types::StatePipe> out;
  abort_s: chan<bool> out;
  cfg_s: chan<RopConfig> out;
  ord_s: chan<gpu_types::OrdAlloc> out;
  frag_s: chan<gpu_types::FragExport> out;
  mul_req_r: chan<RopMulReq> in;
  mul_rsp_s: chan<u32> out;
  amb_req_r: chan<gpu_types::AmbReq> in;
  amb_rsp_s: chan<gpu_types::AmbRsp> out;
  occ_r: chan<u40> in;

  init { () }

  config(terminator: chan<bool> out) {
    let (ctrl_s, ctrl_r) = chan<gpu_types::StatePipe>("ctrl");
    let (abort_s, abort_r) = chan<bool>("abort");
    let (cfg_s, cfg_r) = chan<RopConfig>("cfg");
    let (ord_s, ord_r) = chan<gpu_types::OrdAlloc>("ord");
    let (frag_s, frag_r) = chan<gpu_types::FragExport>("frag");
    let (mul_req_s, mul_req_r) = chan<RopMulReq>("mul_req");
    let (mul_rsp_s, mul_rsp_r) = chan<u32>("mul_rsp");
    let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
    let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
    let (occ_s, occ_r) = chan<u40>("occ");
    spawn atg_rop_top(ctrl_r, abort_r, cfg_r, ord_r, frag_r,
                      mul_req_s, mul_rsp_r, amb_req_s, amb_rsp_r, occ_s);
    (terminator, ctrl_s, abort_s, cfg_s, ord_s, frag_s,
     mul_req_r, mul_rsp_s, amb_req_r, amb_rsp_s, occ_r)
  }

  next(state: ()) {
    let tok = send(join(), cfg_s, RopConfig {
      color_base: u40:0x00_8000_0000, ds_base: u40:0, pitch_bytes: u16:2560,
      depth_test_en: u1:1, depth_write_en: u1:1, depth_func: CMP_LESS, stencil_en: u1:1,
    });
    let tok = send(tok, ord_s, gpu_types::OrdAlloc { seq: u16:1, draw_id: u8:0 });
    // x=4, y=0 -> byte offset 16 -> be = 0xF_0000, wdata[159:128] = 0xFF00FF00
    let tok = send(tok, frag_s, gpu_types::FragExport {
      x: u16:4, y: u16:0, mask: u4:0b0111, color: bits[128]:0xFF00FF00,
      depth: u32:0x0010_0000, seq: u16:1, front: u1:1, aux: bits[167]:0,
    });
    let (tok, mreq) = recv(tok, mul_req_r);
    let tok = send(tok, mul_rsp_s, (mreq.a as u32) * (mreq.b as u32));
    let (tok, req) = recv(tok, amb_req_r);
    assert_eq(req.be, u64:0xF_0000);
    assert_eq((req.wdata >> 128) as u32, u32:0xFF00FF00);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
      write: u1:1, tag: req.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0,
    });
    let (tok, occ) = recv(tok, occ_r);
    assert_eq(occ, u40:3);

    // Bus error on writeback -> occ_count must NOT increment
    let tok = send(tok, ord_s, gpu_types::OrdAlloc { seq: u16:2, draw_id: u8:0 });
    let tok = send(tok, frag_s, gpu_types::FragExport {
      x: u16:4, y: u16:0, mask: u4:0b0001, color: bits[128]:0x11223344,
      depth: u32:0x0010_0000, seq: u16:2, front: u1:1, aux: bits[167]:0,
    });
    let (tok, mreq2) = recv(tok, mul_req_r);
    let tok = send(tok, mul_rsp_s, (mreq2.a as u32) * (mreq2.b as u32));
    let (tok, req2) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
      write: u1:1, tag: req2.tag, rdata: bits[512]:0, error: u1:1, nocache: u1:0,
    });
    let (tok, occ2) = recv(tok, occ_r);
    assert_eq(occ2, u40:3);
    send(tok, terminator, true);
  }
}
