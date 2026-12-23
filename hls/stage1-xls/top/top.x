// ATG1 (Lumiere GPU) — Top-Level Integration (atg_top, all 10 active blocks)
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import common.gpu_types;
import blt.blt;
import cp.cp;
import cpu.cpu;
import dc.dc;
import mc.mc;
import rop.rop;
import rx.rx;
import su.su;
import tu.tu;
import vf.vf;

// ============================================================================
// Constants
// ============================================================================

pub const ACTIVE_BLOCKS: u32 = u32:10;             // cp,cpu,vf,rx,su,tu,rop,blt,mc,dc

// ============================================================================
// Structs
// ============================================================================

// Router state holding pending primitive until pt_done[vtx0..2] are all ready
struct RouterState {
  pt_done: u8,                                     // Latest SU pt_done mask
  has_prim: u1,                                    // 1=pending_prim held
  pending_prim: gpu_types::PrimCmd,                // Held primitive waiting pt_done
  mc_quiesce: u1,                                  // Persistent MC quiesce state
}

// ============================================================================
// Functions
// ============================================================================

// Gates VF->RX primitive valid on SU 0 pt_done for all active vertices (vtx0..vtx2)
pub fn gate_prim_on_pt_done(prim_valid: bool, prim: gpu_types::PrimCmd, pt_done: u8) -> bool {
  let b0 = ((pt_done >> prim.vtx0[5+:u3]) & u8:1) == u8:1;
  let b1 = if prim.kind >= u2:1 { ((pt_done >> prim.vtx1[5+:u3]) & u8:1) == u8:1 } else { true };
  let b2 = if prim.kind == u2:2 { ((pt_done >> prim.vtx2[5+:u3]) & u8:1) == u8:1 } else { true };
  prim_valid && b0 && b1 && b2
}

// ============================================================================
// Procedures
// ============================================================================

// Helper proc bridging CP quiesce/reset, VF->RX pt_done gating, and unit AMB ring
proc atg_top_router {
  st_pipe_r: chan<gpu_types::StatePipe> in;
  mc_quiesce_r: chan<bool> in;
  pt_done_r: chan<u8> in;
  vf_prim_r: chan<gpu_types::PrimCmd> in;
  rx_prim_s: chan<gpu_types::PrimCmd> out;
  blt_req_r: chan<gpu_types::AmbReq> in;
  unit_rsp_r: chan<mc::RingRsp> in;
  blt_rsp_s: chan<gpu_types::AmbRsp> out;
  cpu_rst_s: chan<bool> out;
  mc_ctrl_s: chan<mc::McCtrl> out;
  ring_req_s: chan<mc::RingReq> out;
  st_blt_s: chan<gpu_types::StatePipe> out;
  st_vf_s: chan<gpu_types::StatePipe> out;
  st_rx_s: chan<gpu_types::StatePipe> out;
  st_su_s: chan<gpu_types::StatePipe> out;
  st_tu_s: chan<gpu_types::StatePipe> out;
  st_rop_s: chan<gpu_types::StatePipe> out;

  init { zero!<RouterState>() }

  config(
    st_pipe_r: chan<gpu_types::StatePipe> in,
    mc_quiesce_r: chan<bool> in,
    pt_done_r: chan<u8> in,
    vf_prim_r: chan<gpu_types::PrimCmd> in,
    rx_prim_s: chan<gpu_types::PrimCmd> out,
    blt_req_r: chan<gpu_types::AmbReq> in,
    unit_rsp_r: chan<mc::RingRsp> in,
    blt_rsp_s: chan<gpu_types::AmbRsp> out,
    cpu_rst_s: chan<bool> out,
    mc_ctrl_s: chan<mc::McCtrl> out,
    ring_req_s: chan<mc::RingReq> out,
    st_blt_s: chan<gpu_types::StatePipe> out,
    st_vf_s: chan<gpu_types::StatePipe> out,
    st_rx_s: chan<gpu_types::StatePipe> out,
    st_su_s: chan<gpu_types::StatePipe> out,
    st_tu_s: chan<gpu_types::StatePipe> out,
    st_rop_s: chan<gpu_types::StatePipe> out,
  ) {
    (st_pipe_r, mc_quiesce_r, pt_done_r, vf_prim_r, rx_prim_s, blt_req_r, unit_rsp_r,
     blt_rsp_s, cpu_rst_s, mc_ctrl_s, ring_req_s, st_blt_s, st_vf_s, st_rx_s,
     st_su_s, st_tu_s, st_rop_s)
  }

  next(state: RouterState) {
    let (tok, stp, stp_v) = recv_non_blocking(join(), st_pipe_r, zero!<gpu_types::StatePipe>());
    let is_rst = stp_v && (stp.core_rst_n == u1:0);
    if stp_v {
      send(tok, st_blt_s, stp);
      send(tok, st_vf_s, stp);
      send(tok, st_rx_s, stp);
      send(tok, st_su_s, stp);
      send(tok, st_tu_s, stp);
      send(tok, st_rop_s, stp);
      send(tok, cpu_rst_s, stp.core_rst_n != u1:0);
    };
    let (tok, q, q_v) = recv_non_blocking(tok, mc_quiesce_r, state.mc_quiesce != u1:0);
    let cur_q = if q_v { q as u1 } else { state.mc_quiesce };
    if q_v || is_rst {
      send(tok, mc_ctrl_s, mc::McCtrl { quiesce: cur_q, flush: is_rst as u1, dc_urgent: u1:0, dc_panic: u1:0 });
    };
    let (tok, ptd, ptd_v) = recv_non_blocking(tok, pt_done_r, state.pt_done);
    let cur_ptd = if ptd_v { ptd } else { state.pt_done };

    // Latch VF primitive if pt_done is not yet ready (never drop; suppress on reset tick)
    let (tok, prim, prim_v) = if state.has_prim == u1:0 {
      recv_non_blocking(tok, vf_prim_r, state.pending_prim)
    } else {
      (tok, state.pending_prim, false)
    };
    let prim_held = !is_rst && ((state.has_prim == u1:1) || prim_v);
    let can_send_prim = !is_rst && gate_prim_on_pt_done(prim_held, prim, cur_ptd);
    if can_send_prim {
      send(tok, rx_prim_s, prim);
    };

    let (tok, breq, breq_v) = recv_non_blocking(tok, blt_req_r, zero!<gpu_types::AmbReq>());
    if breq_v {
      send(tok, ring_req_s, mc::RingReq { client_id: gpu_types::CLIENT_BLT, req: breq });
    };
    let (tok, ursp, ursp_v) = recv_non_blocking(tok, unit_rsp_r, zero!<mc::RingRsp>());
    if ursp_v && (ursp.client_id == gpu_types::CLIENT_BLT) {
      send(tok, blt_rsp_s, ursp.rsp);
    };

    RouterState {
      pt_done: if is_rst { u8:0 } else { cur_ptd },
      has_prim: if is_rst { u1:0 } else { (prim_held && !can_send_prim) as u1 },
      pending_prim: if is_rst { zero!<gpu_types::PrimCmd>() } else { prim },
      mc_quiesce: cur_q,
    }
  }
}

// Top-level GPU integration proc (atg_top: instantiates all 10 active blocks)
pub proc atg_top {
  reg_req_r: chan<cp::RegReq> in;
  reg_rdata_s: chan<u32> out;
  pkt_r: chan<u32> in;
  mem_ready_r: chan<bool> in;
  dc_cfg_r: chan<dc::DcConfig> in;
  dc_fifo_req_s: chan<dc::DcFifoReq> out;
  dc_fifo_rdata_r: chan<bits[512]> in;
  cpu_mem_req_s: chan<cpu::CpuMemReq> out;
  cpu_mem_rdata_r: chan<u32> in;
  tu_cache_req_s: chan<tu::TuCacheReq> out;
  tu_cache_rsp_r: chan<bits[512]> in;
  su_lds_req_s: chan<su::LdsReq> out;
  su_lds_rsp_r: chan<u32> in;
  axi_req_s: chan<mc::AxiMemReq> out;
  axi_rsp_r: chan<mc::AxiMemRsp> in;
  px_s: chan<dc::DcPixelOut> out;
  irq_s: chan<bool> out;

  init { () }

  config(
    reg_req_r: chan<cp::RegReq> in,
    reg_rdata_s: chan<u32> out,
    pkt_r: chan<u32> in,
    mem_ready_r: chan<bool> in,
    dc_cfg_r: chan<dc::DcConfig> in,
    dc_fifo_req_s: chan<dc::DcFifoReq> out,
    dc_fifo_rdata_r: chan<bits[512]> in,
    cpu_mem_req_s: chan<cpu::CpuMemReq> out,
    cpu_mem_rdata_r: chan<u32> in,
    tu_cache_req_s: chan<tu::TuCacheReq> out,
    tu_cache_rsp_r: chan<bits[512]> in,
    su_lds_req_s: chan<su::LdsReq> out,
    su_lds_rsp_r: chan<u32> in,
    axi_req_s: chan<mc::AxiMemReq> out,
    axi_rsp_r: chan<mc::AxiMemRsp> in,
    px_s: chan<dc::DcPixelOut> out,
    irq_s: chan<bool> out,
  ) {
    let (mc_idle_s, mc_idle_r) = chan<bool>("mc_idle");
    let (mc_quiesce_s, mc_quiesce_r) = chan<bool>("mc_quiesce");
    let (mc_ctrl_s, mc_ctrl_r) = chan<mc::McCtrl>("mc_ctrl");
    let (st_pipe_s, st_pipe_r) = chan<gpu_types::StatePipe>("st_pipe");
    let (st_blt_s, st_blt_r) = chan<gpu_types::StatePipe>("st_blt");
    let (st_vf_s, st_vf_r) = chan<gpu_types::StatePipe>("st_vf");
    let (st_rx_s, st_rx_r) = chan<gpu_types::StatePipe>("st_rx");
    let (st_su_s, st_su_r) = chan<gpu_types::StatePipe>("st_su");
    let (st_tu_s, st_tu_r) = chan<gpu_types::StatePipe>("st_tu");
    let (st_rop_s, st_rop_r) = chan<gpu_types::StatePipe>("st_rop");

    let (vf_kick_s, vf_kick_r) = chan<gpu_types::DrawKick>("vf_kick");
    let (su_kick_s, su_kick_r) = chan<gpu_types::CsKick>("su_kick");
    let (blt_kick_s, blt_kick_r) = chan<gpu_types::BltKick>("blt_kick");
    let (cpu_cmd_s, cpu_cmd_r) = chan<cpu::CpuWinCmd>("cpu_cmd");

    let (cp_req_s, cp_req_r) = chan<gpu_types::AmbReq>("cp_req");
    let (cp_rsp_s, cp_rsp_r) = chan<gpu_types::AmbRsp>("cp_rsp");
    let (dc_req_s, dc_req_r) = chan<gpu_types::AmbReq>("dc_req");
    let (dc_rsp_s, dc_rsp_r) = chan<gpu_types::AmbRsp>("dc_rsp");
    let (ring_req_s, ring_req_r) = chan<mc::RingReq>("ring_req");
    let (unit_rsp_s, unit_rsp_r) = chan<mc::RingRsp>("unit_rsp");

    let (blt_req_s, blt_req_r) = chan<gpu_types::AmbReq>("blt_req");
    let (blt_rsp_s, blt_rsp_r) = chan<gpu_types::AmbRsp>("blt_rsp");
    let (_, blt_abort_r) = chan<bool>("blt_abort");
    let (blt_status_s, _) = chan<blt::BltStatus>("blt_status");

    let (cpu_rst_s, cpu_rst_r) = chan<bool>("cpu_rst");
    let (cpu_md_req_s, _) = chan<cpu::CpuMulDivReq>("cpu_md_req");
    let (_, cpu_md_rsp_r) = chan<u32>("cpu_md_rsp");
    let (cpu_win_out_s, _) = chan<cpu::CpuWinOut>("cpu_win_out");
    let (cpu_amb_req_s, _) = chan<gpu_types::AmbReq>("cpu_amb_req");
    let (_, cpu_amb_rsp_r) = chan<gpu_types::AmbRsp>("cpu_amb_rsp");

    let (_, vf_abort_r) = chan<bool>("vf_abort");
    let (vf_amb_req_s, _) = chan<gpu_types::AmbReq>("vf_amb_req");
    let (_, vf_amb_rsp_r) = chan<gpu_types::AmbRsp>("vf_amb_rsp");
    let (vl_s, vl_r) = chan<vf::VertexLoad>("vl");
    let (vf_prim_s, vf_prim_r) = chan<gpu_types::PrimCmd>("vf_prim");
    let (rx_prim_s, rx_prim_r) = chan<gpu_types::PrimCmd>("rx_prim");
    let (vf_busy_s, _) = chan<bool>("vf_busy");

    let (_, rx_abort_r) = chan<bool>("rx_abort");
    let (pt_req_s, pt_req_r) = chan<rx::PtReadReq>("pt_req");
    let (pt_rdata_s, pt_rdata_r) = chan<u32>("pt_rdata");
    let (rx_mul_req_s, _) = chan<rx::RxMulReq>("rx_mul_req");
    let (_, rx_mul_rsp_r) = chan<s64>("rx_mul_rsp");
    let (ord_s, ord_r) = chan<gpu_types::OrdAlloc>("ord");
    let (fl_s, fl_r) = chan<rx::FragLaunch>("fl");
    let (rx_busy_s, _) = chan<bool>("rx_busy");

    let (_, su_abort_r) = chan<bool>("su_abort");
    let (pt_done_s, pt_done_r) = chan<u8>("pt_done");
    let (su_fpu_req_s, _) = chan<su::FpuReq>("su_fpu_req");
    let (_, su_fpu_rsp_r) = chan<u32>("su_fpu_rsp");
    let (tex_req_s, tex_req_r) = chan<gpu_types::TexReq>("tex_req");
    let (tex_rsp_s, tex_rsp_r) = chan<gpu_types::TexRsp>("tex_rsp");
    let (su_amb_s, _) = chan<gpu_types::AmbReq>("su_amb");
    let (_, su_amb_r) = chan<gpu_types::AmbRsp>("su_amb_rsp");
    let (frag_s, frag_r) = chan<gpu_types::FragExport>("frag");
    let (su_fault_s, _) = chan<su::SuFault>("su_fault");

    let (_, tu_abort_r) = chan<bool>("tu_abort");
    let (_, tu_desc_r) = chan<tu::TexDesc>("tu_desc");
    let (tu_mul_req_s, _) = chan<tu::TuMulReq>("tu_mul_req");
    let (_, tu_mul_rsp_r) = chan<u32>("tu_mul_rsp");
    let (tu_amb_s, _) = chan<gpu_types::AmbReq>("tu_amb");
    let (_, tu_amb_r) = chan<gpu_types::AmbRsp>("tu_amb_rsp");

    let (_, rop_abort_r) = chan<bool>("rop_abort");
    let (_, rop_cfg_r) = chan<rop::RopConfig>("rop_cfg");
    let (rop_mul_req_s, _) = chan<rop::RopMulReq>("rop_mul_req");
    let (_, rop_mul_rsp_r) = chan<u32>("rop_mul_rsp");
    let (rop_amb_s, _) = chan<gpu_types::AmbReq>("rop_amb");
    let (_, rop_amb_r) = chan<gpu_types::AmbRsp>("rop_amb_rsp");
    let (rop_occ_s, _) = chan<u40>("rop_occ");

    // Instantiate all 10 active blocks + top router
    spawn cp::atg_cp_top(
      reg_req_r, reg_rdata_s, pkt_r, mem_ready_r, mc_idle_r, mc_quiesce_s,
      cp_req_s, cp_rsp_r, st_pipe_s, vf_kick_s, su_kick_s, blt_kick_s, cpu_cmd_s, irq_s
    );
    spawn cpu::atg_cpu_top(
      cpu_rst_r, cpu_mem_req_s, cpu_mem_rdata_r, cpu_md_req_s, cpu_md_rsp_r,
      cpu_cmd_r, cpu_win_out_s, cpu_amb_req_s, cpu_amb_rsp_r
    );
    spawn vf::atg_vf_top(
      st_vf_r, vf_kick_r, vf_abort_r, vf_amb_req_s, vf_amb_rsp_r, vl_s, vf_prim_s, vf_busy_s
    );
    spawn rx::atg_rx_top(
      st_rx_r, rx_prim_r, rx_abort_r, pt_req_s, pt_rdata_r, rx_mul_req_s, rx_mul_rsp_r,
      ord_s, fl_s, rx_busy_s
    );
    spawn su::atg_su_top(
      st_su_r, su_abort_r, su_kick_r, vl_r, fl_r, pt_req_r, pt_rdata_s, pt_done_s,
      su_fpu_req_s, su_fpu_rsp_r, su_lds_req_s, su_lds_rsp_r, tex_req_s, tex_rsp_r,
      su_amb_s, su_amb_r, frag_s, su_fault_s
    );
    spawn tu::atg_tu_top(
      st_tu_r, tu_abort_r, tex_req_r, tu_desc_r, tu_mul_req_s, tu_mul_rsp_r,
      tu_cache_req_s, tu_cache_rsp_r, tu_amb_s, tu_amb_r, tex_rsp_s
    );
    spawn rop::atg_rop_top(
      st_rop_r, rop_abort_r, rop_cfg_r, ord_r, frag_r, rop_mul_req_s, rop_mul_rsp_r,
      rop_amb_s, rop_amb_r, rop_occ_s
    );
    spawn blt::atg_blt_top(
      st_blt_r, blt_kick_r, blt_abort_r, blt_req_s, blt_rsp_r, blt_status_s
    );
    spawn mc::atg_mc_top(
      mc_ctrl_r, dc_req_r, dc_rsp_s, cp_req_r, cp_rsp_s, ring_req_r,
      unit_rsp_s, axi_req_s, axi_rsp_r, mc_idle_s
    );
    spawn dc::atg_dc_top(
      dc_cfg_r, dc_req_s, dc_rsp_r, dc_fifo_req_s, dc_fifo_rdata_r, px_s
    );
    spawn atg_top_router(
      st_pipe_r, mc_quiesce_r, pt_done_r, vf_prim_r, rx_prim_s, blt_req_r, unit_rsp_r,
      blt_rsp_s, cpu_rst_s, mc_ctrl_s, ring_req_s, st_blt_s, st_vf_s, st_rx_s,
      st_su_s, st_tu_s, st_rop_s
    );

    (reg_req_r, reg_rdata_s, pkt_r, mem_ready_r, dc_cfg_r, dc_fifo_req_s, dc_fifo_rdata_r,
     cpu_mem_req_s, cpu_mem_rdata_r, tu_cache_req_s, tu_cache_rsp_r, su_lds_req_s,
     su_lds_rsp_r, axi_req_s, axi_rsp_r, px_s, irq_s)
  }

  next(state: ()) {
    ()
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_top_pt_done_gating() {
  let p = gpu_types::PrimCmd { vtx0: u8:31, vtx1: u8:32, vtx2: u8:33, kind: u2:2, last: u1:1 };
  assert_eq(gate_prim_on_pt_done(true, p, u8:0x01), false);
  assert_eq(gate_prim_on_pt_done(true, p, u8:0x03), true);
}

#[test_proc]
proc test_atg_top_smoke {
  terminator: chan<bool> out;
  reg_req_s: chan<cp::RegReq> out;
  reg_rdata_r: chan<u32> in;
  pkt_s: chan<u32> out;
  mem_ready_s: chan<bool> out;
  dc_cfg_s: chan<dc::DcConfig> out;
  dc_fifo_req_r: chan<dc::DcFifoReq> in;
  dc_fifo_rdata_s: chan<bits[512]> out;
  cpu_mem_req_r: chan<cpu::CpuMemReq> in;
  cpu_mem_rdata_s: chan<u32> out;
  tu_cache_req_r: chan<tu::TuCacheReq> in;
  tu_cache_rsp_s: chan<bits[512]> out;
  su_lds_req_r: chan<su::LdsReq> in;
  su_lds_rsp_s: chan<u32> out;
  axi_req_r: chan<mc::AxiMemReq> in;
  axi_rsp_s: chan<mc::AxiMemRsp> out;
  px_r: chan<dc::DcPixelOut> in;
  irq_r: chan<bool> in;

  init { () }

  config(terminator: chan<bool> out) {
    let (reg_req_s, reg_req_r) = chan<cp::RegReq>("reg_req");
    let (reg_rdata_s, reg_rdata_r) = chan<u32>("reg_rdata");
    let (pkt_s, pkt_r) = chan<u32>("pkt");
    let (mem_ready_s, mem_ready_r) = chan<bool>("mem_ready");
    let (dc_cfg_s, dc_cfg_r) = chan<dc::DcConfig>("dc_cfg");
    let (dc_fifo_req_s, dc_fifo_req_r) = chan<dc::DcFifoReq>("dc_fifo_req");
    let (dc_fifo_rdata_s, dc_fifo_rdata_r) = chan<bits[512]>("dc_fifo_rdata");
    let (cpu_mem_req_s, cpu_mem_req_r) = chan<cpu::CpuMemReq>("cpu_mem_req");
    let (cpu_mem_rdata_s, cpu_mem_rdata_r) = chan<u32>("cpu_mem_rdata");
    let (tu_cache_req_s, tu_cache_req_r) = chan<tu::TuCacheReq>("tu_cache_req");
    let (tu_cache_rsp_s, tu_cache_rsp_r) = chan<bits[512]>("tu_cache_rsp");
    let (su_lds_req_s, su_lds_req_r) = chan<su::LdsReq>("su_lds_req");
    let (su_lds_rsp_s, su_lds_rsp_r) = chan<u32>("su_lds_rsp");
    let (axi_req_s, axi_req_r) = chan<mc::AxiMemReq>("axi_req");
    let (axi_rsp_s, axi_rsp_r) = chan<mc::AxiMemRsp>("axi_rsp");
    let (px_s, px_r) = chan<dc::DcPixelOut>("px");
    let (irq_s, irq_r) = chan<bool>("irq");
    spawn atg_top(reg_req_r, reg_rdata_s, pkt_r, mem_ready_r, dc_cfg_r, dc_fifo_req_s,
                  dc_fifo_rdata_r, cpu_mem_req_s, cpu_mem_rdata_r, tu_cache_req_s,
                  tu_cache_rsp_r, su_lds_req_s, su_lds_rsp_r, axi_req_s, axi_rsp_r, px_s, irq_s);
    (terminator, reg_req_s, reg_rdata_r, pkt_s, mem_ready_s, dc_cfg_s, dc_fifo_req_r,
     dc_fifo_rdata_s, cpu_mem_req_r, cpu_mem_rdata_s, tu_cache_req_r, tu_cache_rsp_s,
     su_lds_req_r, su_lds_rsp_s, axi_req_r, axi_rsp_s, px_r, irq_r)
  }

  next(state: ()) {
    let tok = send(join(), reg_req_s, cp::RegReq { write: u1:0, addr: cp::REG_MAGIC, wdata: u32:0 });
    let (tok, magic) = recv(tok, reg_rdata_r);
    assert_eq(magic, cp::GHCI_MAGIC);

    // Enable IRQ + IRQ_GLOBAL (0x40) + RUN (0x2) and send FENCE -> CP -> MC -> AXI4 -> Ack -> IRQ
    let tok = send(tok, reg_req_s, cp::RegReq { write: u1:1, addr: cp::REG_IRQ_ENABLE, wdata: u32:1 });
    let tok = send(tok, reg_req_s, cp::RegReq { write: u1:1, addr: cp::REG_CTRL, wdata: u32:0x42 });
    let tok = send(tok, pkt_s, cp::OP_FENCE as u32);
    let (tok, axir) = recv(tok, axi_req_r);
    assert_eq(axir.client_id, gpu_types::CLIENT_CP);
    let tok = send(tok, axi_rsp_s, mc::AxiMemRsp {
      id: axir.id, write: u1:1, rdata: bits[512]:0, error: u1:0,
      client_id: gpu_types::CLIENT_CP, tag: axir.tag, nocache: u1:1,
    });
    let (tok, irq) = recv(tok, irq_r);
    assert_eq(irq, true);
    send(tok, terminator, true);
  }
}
