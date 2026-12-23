// ATG1 (Lumiere GPU) — Shader Unit (atg_su)
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import common.gpu_types;
import rx.rx;
import vf.vf;

// ============================================================================
// Constants
// ============================================================================

// GSI1 7-bit RISC-V-aligned opcodes (ghci-1.1.md §12.5)
pub const GSI_OP_ALU: u7 = u7:0x33;                // Integer / FP ALU (OP)
pub const GSI_OP_IMM: u7 = u7:0x13;                // Immediate ALU (OP-IMM)
pub const GSI_OP_LOAD: u7 = u7:0x03;               // Global load (LOAD)
pub const GSI_OP_STORE: u7 = u7:0x23;              // Global store (STORE)
pub const GSI_OP_CUSTOM0: u7 = u7:0x0B;            // lds/sts/atom/fence/bar/wait/end
pub const GSI_OP_CUSTOM1: u7 = u7:0x2B;            // tex*/exp/lda (ghci-1.1.md:2878)

pub const PT_WORD_LAYER: u7 = u7:68;               // PT word 68: LAYER (§5.12)
pub const PT_WORD_VP_IDX: u7 = u7:69;              // PT word 69: VIEWPORT_INDEX (§5.12)

const ST_IDLE: u3 = u3:0;                          // Idle state
const ST_FPU_REQ: u3 = u3:1;                       // Issue FP32/SFU request
const ST_FPU_RSP: u3 = u3:2;                       // Wait FP32/SFU response
const ST_LDS_REQ: u3 = u3:3;                       // Issue LDS SRAM request (lat=2)
const ST_LDS_RSP: u3 = u3:4;                       // Wait LDS SRAM response
const ST_FRAG_EXP: u3 = u3:5;                      // Export shaded quad to ROP
const ST_ABORT_DRAIN: u3 = u3:6;                   // Drain in-flight FPU/LDS rsp on abort

// ============================================================================
// Structs
// ============================================================================

// Externalized FP32 / SFU ALU request (hw_fp_*)
pub struct FpuReq {
  op: u4,                                          // FP op (add/mul/fma/rcp/rsq/...)
  a: u32,                                          // Operand A
  b: u32,                                          // Operand B
}

// Externalized 1 KiB LDS SRAM access (hw_ram_block latency=2)
pub struct LdsReq {
  write: u1,                                       // 1=write, 0=read
  addr: u8,                                        // 256-word 1 KiB address
  wdata: u32,                                      // Write data
}

// Shader Unit ISA fault report to CP (ghci-1.1.md §12.6)
pub struct SuFault {
  valid: u1,                                       // 1=fault raised
  kind: u4,                                        // Fault kind (FAULT_INVALID_OP=1)
  pc: u32,                                         // Faulting PC
}

// Internal SU state
struct SuState {
  fsm: u3,                                         // FSM state
  pt_done: u8,                                     // Per-block PT done bits
  layer_reg: u32,                                  // Current LAYER (PT word 68)
  vp_idx_reg: u32,                                 // Current VIEWPORT_INDEX (PT word 69)
  pc: u32,                                         // Active PC
  exec_mask: u32,                                  // Active 32-lane EXEC mask
  killed_mask: u32,                                // Killed lanes (never fault §5.12)
  cur_fl: rx::FragLaunch,                          // Active fragment launch
  fpu_res: u32,                                    // Latched FPU result
  pending_fpu: u1,                                 // 1=FPU response outstanding
  pending_lds: u1,                                 // 1=LDS response outstanding
  pending_amb: u4,                                 // In-flight AMB D$ requests
}

// ============================================================================
// Functions
// ============================================================================

// Reads PT special word 68 (LAYER) or 69 (VIEWPORT_INDEX) per §5.12
pub fn read_pt_special(word: u7, layer: u32, vp_idx: u32) -> u32 {
  if word == PT_WORD_LAYER {
    layer
  } else if word == PT_WORD_VP_IDX {
    vp_idx
  } else {
    u32:0
  }
}

// Returns true iff an instruction fault is visible (helper/killed lanes never fault §5.12)
pub fn is_fault_visible(exec_mask: u32, killed_mask: u32, lane_fault: bool) -> bool {
  let active = exec_mask & !killed_mask;
  lane_fault && (active != u32:0)
}

// 0-umul 7-bit x 7-bit product via shift-add
fn mul_u7(a: u7, b: u7) -> u14 {
  let p0 = if b[0+:u1] == u1:1 { a as u14 } else { u14:0 };
  let p1 = if b[1+:u1] == u1:1 { (a as u14) << 1 } else { u14:0 };
  let p2 = if b[2+:u1] == u1:1 { (a as u14) << 2 } else { u14:0 };
  let p3 = if b[3+:u1] == u1:1 { (a as u14) << 3 } else { u14:0 };
  let p4 = if b[4+:u1] == u1:1 { (a as u14) << 4 } else { u14:0 };
  let p5 = if b[5+:u1] == u1:1 { (a as u14) << 5 } else { u14:0 };
  let p6 = if b[6+:u1] == u1:1 { (a as u14) << 6 } else { u14:0 };
  p0 + p1 + p2 + p3 + p4 + p5 + p6
}

// Validates compute dispatch workgroup dimensions (<= 32 * NWARPS / NSU = 64 invocations per §5.12, 0 umul)
pub fn is_valid_cs_kick(cs: gpu_types::CsKick) -> bool {
  let max_inv = u32:32 * (gpu_types::CFG_SU_NWARPS / gpu_types::CFG_NSU);
  let x = cs.wg_size_x as u32;
  let y = cs.wg_size_y as u32;
  let z = cs.wg_size_z as u32;
  let in_range = (x > u32:0) && (x <= max_inv) && (y > u32:0) && (y <= max_inv) && (z > u32:0) && (z <= max_inv);
  if !in_range {
    false
  } else {
    let xy = mul_u7(x as u7, y as u7);
    if (xy as u32) > max_inv {
      false
    } else {
      let xyz = mul_u7(xy as u7, z as u7);
      (xyz as u32) <= max_inv
    }
  }
}

// ============================================================================
// Procedures
// ============================================================================

// Top-level Shader Unit proc (NSU=1, NPHYS=4, NWARPS=2, NREGS=32, LDS=1KB)
pub proc atg_su_top {
  ctrl_r: chan<gpu_types::StatePipe> in;
  abort_r: chan<bool> in;
  cs_kick_r: chan<gpu_types::CsKick> in;
  vl_r: chan<vf::VertexLoad> in;
  fl_r: chan<rx::FragLaunch> in;
  pt_req_r: chan<rx::PtReadReq> in;
  pt_rdata_s: chan<u32> out;
  pt_done_s: chan<u8> out;
  fpu_req_s: chan<FpuReq> out;
  fpu_rsp_r: chan<u32> in;
  lds_req_s: chan<LdsReq> out;
  lds_rsp_r: chan<u32> in;
  tex_req_s: chan<gpu_types::TexReq> out;
  tex_rsp_r: chan<gpu_types::TexRsp> in;
  amb_d_req_s: chan<gpu_types::AmbReq> out;
  amb_d_rsp_r: chan<gpu_types::AmbRsp> in;
  frag_s: chan<gpu_types::FragExport> out;
  fault_s: chan<SuFault> out;

  init { zero!<SuState>() }

  config(
    ctrl_r: chan<gpu_types::StatePipe> in,
    abort_r: chan<bool> in,
    cs_kick_r: chan<gpu_types::CsKick> in,
    vl_r: chan<vf::VertexLoad> in,
    fl_r: chan<rx::FragLaunch> in,
    pt_req_r: chan<rx::PtReadReq> in,
    pt_rdata_s: chan<u32> out,
    pt_done_s: chan<u8> out,
    fpu_req_s: chan<FpuReq> out,
    fpu_rsp_r: chan<u32> in,
    lds_req_s: chan<LdsReq> out,
    lds_rsp_r: chan<u32> in,
    tex_req_s: chan<gpu_types::TexReq> out,
    tex_rsp_r: chan<gpu_types::TexRsp> in,
    amb_d_req_s: chan<gpu_types::AmbReq> out,
    amb_d_rsp_r: chan<gpu_types::AmbRsp> in,
    frag_s: chan<gpu_types::FragExport> out,
    fault_s: chan<SuFault> out,
  ) {
    (ctrl_r, abort_r, cs_kick_r, vl_r, fl_r, pt_req_r, pt_rdata_s, pt_done_s,
     fpu_req_s, fpu_rsp_r, lds_req_s, lds_rsp_r, tex_req_s, tex_rsp_r,
     amb_d_req_s, amb_d_rsp_r, frag_s, fault_s)
  }

  next(state: SuState) {
    let (tok, ctrl, ctrl_v) = recv_non_blocking(join(), ctrl_r, zero!<gpu_types::StatePipe>());
    let (tok, abort, abort_v) = recv_non_blocking(tok, abort_r, false);
    let (tok, fpu_res, f_v) = recv_non_blocking(tok, fpu_rsp_r, u32:0);
    let (tok, _, l_v) = recv_non_blocking(tok, lds_rsp_r, u32:0);
    let (tok, trsp, trsp_v) = recv_non_blocking(tok, tex_rsp_r, zero!<gpu_types::TexRsp>());
    let (tok, arsp, arsp_v) = recv_non_blocking(tok, amb_d_rsp_r, zero!<gpu_types::AmbRsp>());

    let next_pfpu = state.pending_fpu & (!f_v as u1);
    let next_plds = state.pending_lds & (!l_v as u1);
    let pamb_after_rsp = if arsp_v && (state.pending_amb > u4:0) { state.pending_amb - u4:1 } else { state.pending_amb };
    let any_pending = (next_pfpu | next_plds | ((pamb_after_rsp > u4:0) as u1)) == u1:1;

    let do_reset = ctrl_v && !ctrl.core_rst_n;
    let do_abort = abort_v && abort;
    let draining = state.fsm == ST_ABORT_DRAIN;
    let (tok, pt_req, pt_v) = if !do_reset && !do_abort {
      recv_non_blocking(tok, pt_req_r, zero!<rx::PtReadReq>())
    } else {
      (tok, zero!<rx::PtReadReq>(), false)
    };
    if pt_v {
      send(tok, pt_rdata_s, read_pt_special(pt_req.word, state.layer_reg, state.vp_idx_reg));
    };

    let (tok, vl, vl_v) = if !do_reset && !do_abort && !draining {
      recv_non_blocking(tok, vl_r, zero!<vf::VertexLoad>())
    } else {
      (tok, zero!<vf::VertexLoad>(), false)
    };
    let pt_upd = vl_v && (vl.go == u1:1);
    let next_pt_done = if do_reset || do_abort {
      u8:0
    } else if pt_upd {
      state.pt_done | (u8:1 << vl.vtx_slot[5+:u3])
    } else {
      state.pt_done
    };
    let tok = send_if(tok, pt_done_s, do_reset || do_abort || pt_upd, next_pt_done);

    let async_fault = (trsp_v && (trsp.fault == u1:1)) || (arsp_v && (arsp.error == u1:1));
    let async_kind = if arsp_v && (arsp.error == u1:1) { gpu_types::FAULT_AXI_ERROR } else { gpu_types::FAULT_INVALID_OP };

    if do_reset {
      zero!<SuState>()
    } else if do_abort {
      if any_pending {
        SuState { fsm: ST_ABORT_DRAIN, pending_fpu: next_pfpu, pending_lds: next_plds, pending_amb: pamb_after_rsp, pt_done: u8:0, ..zero!<SuState>() }
      } else {
        zero!<SuState>()
      }
    } else if draining {
      if any_pending {
        SuState { fsm: ST_ABORT_DRAIN, pending_fpu: next_pfpu, pending_lds: next_plds, pending_amb: pamb_after_rsp, ..state }
      } else {
        zero!<SuState>()
      }
    } else {
      let (tok, cs, cs_v) = if (state.fsm == ST_IDLE) && (pamb_after_rsp < u4:8) {
        recv_non_blocking(tok, cs_kick_r, zero!<gpu_types::CsKick>())
      } else {
        (tok, zero!<gpu_types::CsKick>(), false)
      };
      let cs_fault = cs_v && is_fault_visible(u32:1, u32:0, !is_valid_cs_kick(cs));
      // Hoisted above FSM branches so async faults are never dropped in non-IDLE states
      send_if(tok, fault_s, cs_fault || async_fault, SuFault {
        valid: u1:1,
        kind: if cs_fault { gpu_types::FAULT_INVALID_OP } else { async_kind },
        pc: if cs_fault { cs.pc } else { state.pc },
      });

      if state.fsm == ST_IDLE {
        let (tok, fl, fl_v) = if !cs_v {
          recv_non_blocking(tok, fl_r, zero!<rx::FragLaunch>())
        } else {
          (tok, zero!<rx::FragLaunch>(), false)
        };
        if cs_v {
          let next_pamb = if !cs_fault {
            send(tok, amb_d_req_s, gpu_types::AmbReq {
              write: u1:0, line: gpu_types::pa40_to_line34(gpu_types::va32_to_pa40(cs.pc)),
              be: u64:0, wdata: bits[512]:0, tag: u8:0, nocache: u1:0,
            });
            pamb_after_rsp + u4:1
          } else {
            pamb_after_rsp
          };
          SuState { pt_done: next_pt_done, pc: cs.pc, pending_amb: next_pamb, ..state }
        } else if fl_v {
          SuState {
            fsm: ST_FPU_REQ, pt_done: next_pt_done,
            layer_reg: fl.layer as u32, cur_fl: fl, pending_amb: pamb_after_rsp, ..state
          }
        } else {
          SuState { pt_done: next_pt_done, pending_amb: pamb_after_rsp, ..state }
        }
      } else if state.fsm == ST_FPU_REQ {
        send(tok, fpu_req_s, FpuReq { op: u4:0, a: state.cur_fl.prim_id, b: u32:0 });
        SuState { fsm: ST_FPU_RSP, pt_done: next_pt_done, pending_fpu: u1:1, pending_amb: pamb_after_rsp, ..state }
      } else if state.fsm == ST_FPU_RSP {
        if f_v {
          SuState { fsm: ST_LDS_REQ, pt_done: next_pt_done, fpu_res: fpu_res, pending_fpu: u1:0, pending_amb: pamb_after_rsp, ..state }
        } else {
          SuState { pt_done: next_pt_done, pending_amb: pamb_after_rsp, ..state }
        }
      } else if state.fsm == ST_LDS_REQ {
        send(tok, lds_req_s, LdsReq { write: u1:0, addr: u8:0, wdata: u32:0 });
        SuState { fsm: ST_LDS_RSP, pt_done: next_pt_done, pending_lds: u1:1, pending_amb: pamb_after_rsp, ..state }
      } else if state.fsm == ST_LDS_RSP {
        if l_v {
          SuState { fsm: ST_FRAG_EXP, pt_done: next_pt_done, pending_lds: u1:0, pending_amb: pamb_after_rsp, ..state }
        } else {
          SuState { pt_done: next_pt_done, pending_amb: pamb_after_rsp, ..state }
        }
      } else {
        // ST_FRAG_EXP
        let aux = ((state.cur_fl.layer as bits[167]) << 155);
        send(tok, frag_s, gpu_types::FragExport {
          x: state.cur_fl.x, y: state.cur_fl.y, mask: u4:0xF,
          color: (state.fpu_res as bits[128]), depth: u32:0x0010_0000,
          seq: state.cur_fl.seq, front: state.cur_fl.front, aux: aux,
        });
        SuState { fsm: ST_IDLE, pt_done: next_pt_done, pending_amb: pamb_after_rsp, ..state }
      }
    }
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_su_pt_and_fault_rules() {
  assert_eq(read_pt_special(PT_WORD_LAYER, u32:3, u32:5), u32:3);
  assert_eq(read_pt_special(PT_WORD_VP_IDX, u32:3, u32:5), u32:5);
  assert_eq(is_fault_visible(u32:0x0000_000F, u32:0x0000_000F, true), false);
  assert_eq(is_fault_visible(u32:0x0000_000F, u32:0x0000_0001, true), true);
  assert_eq(is_valid_cs_kick(gpu_types::CsKick {
    wg_size_x: u10:1, wg_size_y: u10:0, wg_size_z: u10:1, ..zero!<gpu_types::CsKick>()
  }), false);
  // 3D Z-axis overflow (16 * 2 * 4 = 128 > 64) must be rejected
  assert_eq(is_valid_cs_kick(gpu_types::CsKick {
    wg_size_x: u10:16, wg_size_y: u10:2, wg_size_z: u10:4, ..zero!<gpu_types::CsKick>()
  }), false);
  assert_eq(is_valid_cs_kick(gpu_types::CsKick {
    wg_size_x: u10:8, wg_size_y: u10:4, wg_size_z: u10:2, ..zero!<gpu_types::CsKick>()
  }), true);
}

#[test_proc]
proc test_su_frag_lds_and_cs_fault {
  terminator: chan<bool> out;
  ctrl_s: chan<gpu_types::StatePipe> out;
  abort_s: chan<bool> out;
  cs_kick_s: chan<gpu_types::CsKick> out;
  vl_s: chan<vf::VertexLoad> out;
  fl_s: chan<rx::FragLaunch> out;
  pt_req_s: chan<rx::PtReadReq> out;
  pt_rdata_r: chan<u32> in;
  pt_done_r: chan<u8> in;
  fpu_req_r: chan<FpuReq> in;
  fpu_rsp_s: chan<u32> out;
  lds_req_r: chan<LdsReq> in;
  lds_rsp_s: chan<u32> out;
  tex_req_r: chan<gpu_types::TexReq> in;
  tex_rsp_s: chan<gpu_types::TexRsp> out;
  amb_d_req_r: chan<gpu_types::AmbReq> in;
  amb_d_rsp_s: chan<gpu_types::AmbRsp> out;
  frag_r: chan<gpu_types::FragExport> in;
  fault_r: chan<SuFault> in;

  init { () }

  config(terminator: chan<bool> out) {
    let (ctrl_s, ctrl_r) = chan<gpu_types::StatePipe>("ctrl");
    let (abort_s, abort_r) = chan<bool>("abort");
    let (cs_kick_s, cs_kick_r) = chan<gpu_types::CsKick>("cs_kick");
    let (vl_s, vl_r) = chan<vf::VertexLoad>("vl");
    let (fl_s, fl_r) = chan<rx::FragLaunch>("fl");
    let (pt_req_s, pt_req_r) = chan<rx::PtReadReq>("pt_req");
    let (pt_rdata_s, pt_rdata_r) = chan<u32>("pt_rdata");
    let (pt_done_s, pt_done_r) = chan<u8>("pt_done");
    let (fpu_req_s, fpu_req_r) = chan<FpuReq>("fpu_req");
    let (fpu_rsp_s, fpu_rsp_r) = chan<u32>("fpu_rsp");
    let (lds_req_s, lds_req_r) = chan<LdsReq>("lds_req");
    let (lds_rsp_s, lds_rsp_r) = chan<u32>("lds_rsp");
    let (tex_req_s, tex_req_r) = chan<gpu_types::TexReq>("tex_req");
    let (tex_rsp_s, tex_rsp_r) = chan<gpu_types::TexRsp>("tex_rsp");
    let (amb_d_req_s, amb_d_req_r) = chan<gpu_types::AmbReq>("amb_d_req");
    let (amb_d_rsp_s, amb_d_rsp_r) = chan<gpu_types::AmbRsp>("amb_d_rsp");
    let (frag_s, frag_r) = chan<gpu_types::FragExport>("frag");
    let (fault_s, fault_r) = chan<SuFault>("fault");
    spawn atg_su_top(ctrl_r, abort_r, cs_kick_r, vl_r, fl_r, pt_req_r, pt_rdata_s,
                     pt_done_s, fpu_req_s, fpu_rsp_r, lds_req_s, lds_rsp_r,
                     tex_req_s, tex_rsp_r, amb_d_req_s, amb_d_rsp_r, frag_s, fault_s);
    (terminator, ctrl_s, abort_s, cs_kick_s, vl_s, fl_s, pt_req_s, pt_rdata_r,
     pt_done_r, fpu_req_r, fpu_rsp_s, lds_req_r, lds_rsp_s, tex_req_r, tex_rsp_s,
     amb_d_req_r, amb_d_rsp_s, frag_r, fault_r)
  }

  next(state: ()) {
    let tok = send(join(), fl_s, rx::FragLaunch {
      x: u16:8, y: u16:4, seq: u16:2, front: u1:1, layer: u12:3, prim_id: u32:42,
    });
    let (tok, freq) = recv(tok, fpu_req_r);
    assert_eq(freq.a, u32:42);
    let tok = send(tok, fpu_rsp_s, u32:0xFF00FF00);
    let (tok, _) = recv(tok, lds_req_r);
    let tok = send(tok, lds_rsp_s, u32:0);
    let (tok, fexp) = recv(tok, frag_r);
    assert_eq(fexp.x, u16:8);
    assert_eq(fexp.aux[155+:u12], u12:3);

    // Valid cs_kick issues amb_d_req, then ST_FRAG_EXP receives amb_d_rsp, then abort drains cleanly
    let tok = send(tok, cs_kick_s, gpu_types::CsKick {
      base_x: u32:0, base_y: u32:0, base_z: u32:0,
      count_x: u32:1, count_y: u32:1, count_z: u32:1,
      wg_size_x: u10:1, wg_size_y: u10:1, wg_size_z: u10:1, pc: u32:0x2000,
    });
    let (tok, dreq) = recv(tok, amb_d_req_r);
    assert_eq(dreq.line, gpu_types::pa40_to_line34(gpu_types::va32_to_pa40(u32:0x2000)));
    let tok = send(tok, fl_s, rx::FragLaunch {
      x: u16:2, y: u16:3, seq: u16:4, front: u1:1, layer: u12:1, prim_id: u32:7,
    });
    let (tok, _) = recv(tok, fpu_req_r);
    let tok = send(tok, fpu_rsp_s, u32:0x11223344);
    let (tok, _) = recv(tok, lds_req_r);
    let tok = send(tok, lds_rsp_s, u32:0);
    let tok = send(tok, amb_d_rsp_s, gpu_types::AmbRsp {
      write: u1:0, tag: u8:0, rdata: bits[512]:0, error: u1:0, nocache: u1:0,
    });
    let (tok, fexp2) = recv(tok, frag_r);
    assert_eq(fexp2.x, u16:2);
    let tok = send(tok, abort_s, true);
    let tok = send(tok, abort_s, false);

    // Invalid workgroup size -> fault with PC
    let tok = send(tok, cs_kick_s, gpu_types::CsKick {
      base_x: u32:0, base_y: u32:0, base_z: u32:0,
      count_x: u32:1, count_y: u32:1, count_z: u32:1,
      wg_size_x: u10:0, wg_size_y: u10:1, wg_size_z: u10:1, pc: u32:0x1040,
    });
    let (tok, flt) = recv(tok, fault_r);
    assert_eq(flt, SuFault { valid: u1:1, kind: gpu_types::FAULT_INVALID_OP, pc: u32:0x1040 });
    send(tok, terminator, true);
  }
}
