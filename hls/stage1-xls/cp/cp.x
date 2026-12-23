// ATG1 (Lumiere GPU) — Command Processor (atg_cp)
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import common.gpu_types;
import cpu.cpu;

// ============================================================================
// Constants
// ============================================================================

pub const GHCI_MAGIC: u32 = u32:0x4748_4349;       // "GHCI" (ghci-1.1.md §3.1)
pub const GHCI_VERSION_1_0: u32 = u32:0x0001_0000; // XCKU5P GHCI_MINOR=0
pub const CAP_DWORDS_1_0: u32 = u32:192;           // 192 capability dwords

// HCR Offsets (0x000..0x1FF)
pub const REG_MAGIC: u17 = u17:0x000;              // GHCI_MAGIC
pub const REG_VERSION: u17 = u17:0x004;            // GHCI_VERSION
pub const REG_BOOT_CAPS: u17 = u17:0x008;          // BOOT_CAPS
pub const REG_STATUS: u17 = u17:0x010;             // STATUS bitmask
pub const REG_CTRL: u17 = u17:0x014;               // CTRL ([0]=RESET, [1]=RUN, [2]=HALT, [6]=IRQ_GLOBAL)
pub const REG_FAULT_INFO: u17 = u17:0x018;         // FAULT_INFO (RW1C)
pub const REG_IRQ_STATUS: u17 = u17:0x038;         // IRQ_STATUS (RW1C)
pub const REG_IRQ_ENABLE: u17 = u17:0x03C;         // IRQ_ENABLE

// CP Lifecycle States
pub const CP_IDLE: u3 = u3:0;                      // Idle
pub const CP_RUNNING: u3 = u3:1;                   // Running ring
pub const CP_HALTED: u3 = u3:2;                    // Halted
pub const CP_FAULTED: u3 = u3:3;                   // Faulted
pub const CP_RESET_WAIT: u3 = u3:4;                // Waiting mc_idle
pub const CP_RESET_REPLAY: u3 = u3:5;              // Replaying STATE[0..767]

// Ring Packet Opcodes
pub const OP_NOP: u8 = u8:0x00;                    // NOP (Class N)
pub const OP_QUERY_CAPS: u8 = u8:0x15;             // Class V (CPU)
pub const OP_DRAW: u8 = u8:0x27;                   // Class D (VF)
pub const OP_DISPATCH_BASE: u8 = u8:0x2F;          // GHCI 1.1 only -> INVALID_OP when MINOR=0
pub const OP_DISPATCH: u8 = u8:0x30;               // Class D (SU)
pub const OP_FENCE: u8 = u8:0x33;                  // Class F (Fence)
pub const OP_BARRIER2: u8 = u8:0x38;               // GHCI 1.1 only -> INVALID_OP when MINOR=0
pub const OP_FILL_BUFFER: u8 = u8:0x43;            // Class D (BLT)

// ============================================================================
// Structs
// ============================================================================

// Host 32-bit Register Bus Access (from am_axi_regs / JTAG)
pub struct RegReq {
  write: u1,                                       // 1=write, 0=read
  addr: u17,                                       // Byte offset 0..0x1FFFF
  wdata: u32,                                      // Write data
}

// Internal CP state
struct CpState {
  fsm: u3,                                         // CP lifecycle FSM
  ctrl_reg: u32,                                   // CTRL register
  irq_status: u32,                                 // IRQ_STATUS (RW1C)
  irq_enable: u32,                                 // IRQ_ENABLE
  prev_irq_line: u1,                               // Edge detector for irq_s
  fault_info: u32,                                 // FAULT_INFO (first-fault latch, RW1C)
  replay_idx: u10,                                 // STATE[0..767] replay cursor
  mem_ready: u1,                                   // Latched MEM_READY
  mc_idle: u1,                                     // Latched mc_idle
  pending_pkt: u32,                                // Registered packet for decode
  has_pending_pkt: u1,                             // 1=packet ready to decode
  fence_waiting_rsp: u1,                           // 1=CMD_FENCE waiting AMB write ack
}

// ============================================================================
// Functions
// ============================================================================

// Computes BOOT_CAPS for XCKU5P (MEM=1, CPFW=1, BOOT_DISP=1, MMU=0, PROT=0)
pub fn boot_caps_word() -> u32 {
  u32:0x0000_0039
}

// Encodes STATUS bitmask (ghci-1.1.md:557-566: QUIESCE in HALTED/FAULTED/RESET_WAIT)
pub fn encode_status_word(fsm: u3, mc_idle: bool, ring_empty: bool, mem_ready: u1) -> u32 {
  let b_run = if fsm == CP_RUNNING { u32:1 } else { u32:0 };
  let b_halt = if fsm == CP_HALTED { u32:2 } else { u32:0 };
  let b_fault = if fsm == CP_FAULTED { u32:4 } else { u32:0 };
  let b_mc = if mc_idle { u32:1 << 8 } else { u32:0 };
  let b_ring = if ring_empty { u32:1 << 11 } else { u32:0 };
  let b_mem = if mem_ready == u1:1 { u32:1 << 12 } else { u32:0 };
  let is_quiesce = (fsm == CP_HALTED) || (fsm == CP_FAULTED) || (fsm == CP_RESET_WAIT);
  let b_qui = if is_quiesce { u32:1 << 14 } else { u32:0 };
  b_run | b_halt | b_fault | b_mc | b_ring | b_mem | b_qui
}

// Decodes packet opcode class: 0=NOP, 1=VF, 2=SU, 3=BLT, 4=FENCE, 5=CPU, 7=INVALID
pub fn decode_pkt_class(opcode: u8) -> u3 {
  match opcode {
    OP_NOP => u3:0,
    OP_DRAW => u3:1,
    OP_DISPATCH => u3:2,
    OP_FILL_BUFFER => if gpu_types::CFG_HAS_BLT == u1:1 { u3:3 } else { u3:7 },
    OP_FENCE => u3:4,
    OP_QUERY_CAPS => u3:5,
    OP_DISPATCH_BASE => if gpu_types::CFG_GHCI_MINOR == u1:1 { u3:2 } else { u3:7 },
    OP_BARRIER2 => if gpu_types::CFG_GHCI_MINOR == u1:1 { u3:5 } else { u3:7 },
    _ => u3:7,
  }
}

// ============================================================================
// Procedures
// ============================================================================

// Top-level Command Processor proc (HAS_CPU=1, HAS_BLT=1, HAS_DISP=1)
pub proc atg_cp_top {
  reg_req_r: chan<RegReq> in;
  reg_rdata_s: chan<u32> out;
  pkt_r: chan<u32> in;
  mem_ready_r: chan<bool> in;
  mc_idle_r: chan<bool> in;
  mc_quiesce_s: chan<bool> out;
  amb_req_s: chan<gpu_types::AmbReq> out;
  amb_rsp_r: chan<gpu_types::AmbRsp> in;
  st_pipe_s: chan<gpu_types::StatePipe> out;
  vf_kick_s: chan<gpu_types::DrawKick> out;
  su_kick_s: chan<gpu_types::CsKick> out;
  blt_kick_s: chan<gpu_types::BltKick> out;
  cpu_cmd_s: chan<cpu::CpuWinCmd> out;
  irq_s: chan<bool> out;

  init { CpState { mem_ready: u1:1, mc_idle: u1:1, ..zero!<CpState>() } }

  config(
    reg_req_r: chan<RegReq> in,
    reg_rdata_s: chan<u32> out,
    pkt_r: chan<u32> in,
    mem_ready_r: chan<bool> in,
    mc_idle_r: chan<bool> in,
    mc_quiesce_s: chan<bool> out,
    amb_req_s: chan<gpu_types::AmbReq> out,
    amb_rsp_r: chan<gpu_types::AmbRsp> in,
    st_pipe_s: chan<gpu_types::StatePipe> out,
    vf_kick_s: chan<gpu_types::DrawKick> out,
    su_kick_s: chan<gpu_types::CsKick> out,
    blt_kick_s: chan<gpu_types::BltKick> out,
    cpu_cmd_s: chan<cpu::CpuWinCmd> out,
    irq_s: chan<bool> out,
  ) {
    (reg_req_r, reg_rdata_s, pkt_r, mem_ready_r, mc_idle_r, mc_quiesce_s,
     amb_req_s, amb_rsp_r, st_pipe_s, vf_kick_s, su_kick_s, blt_kick_s, cpu_cmd_s, irq_s)
  }

  next(state: CpState) {
    let (tok, mr, mr_v) = recv_non_blocking(join(), mem_ready_r, state.mem_ready != u1:0);
    let mem_ready = if mr_v { mr as u1 } else { state.mem_ready };
    let (tok, mi, mi_v) = recv_non_blocking(tok, mc_idle_r, state.mc_idle != u1:0);
    let mc_idle = if mi_v { mi as u1 } else { state.mc_idle };
    let (tok, arsp, arsp_v) = recv_non_blocking(tok, amb_rsp_r, zero!<gpu_types::AmbRsp>());

    // 1. HCR Register Access
    let (tok, rreq, rreq_v) = recv_non_blocking(tok, reg_req_r, zero!<RegReq>());
    if rreq_v && (rreq.write == u1:0) {
      let rdata = match rreq.addr {
        REG_MAGIC => GHCI_MAGIC,
        REG_VERSION => GHCI_VERSION_1_0,
        REG_BOOT_CAPS => boot_caps_word(),
        REG_STATUS => encode_status_word(state.fsm, mc_idle != u1:0, !state.has_pending_pkt, mem_ready),
        REG_CTRL => state.ctrl_reg,
        REG_FAULT_INFO => state.fault_info,
        REG_IRQ_STATUS => state.irq_status,
        REG_IRQ_ENABLE => state.irq_enable,
        _ => u32:0,
      };
      send(tok, reg_rdata_s, rdata);
    };

    let ctrl_wr = rreq_v && (rreq.write == u1:1) && (rreq.addr == REG_CTRL);
    let req_reset = ctrl_wr && ((rreq.wdata & u32:0x1) != u32:0);
    let req_halt = !req_reset && ctrl_wr && ((rreq.wdata & u32:0x4) != u32:0);
    let req_run = !req_reset && !req_halt && ctrl_wr && ((rreq.wdata & u32:0x2) != u32:0);
    let req_unhalt = !req_reset && !req_halt && ctrl_wr && ((rreq.wdata & u32:0x2) == u32:0);

    // 2. Lifecycle FSM & STATE[0..767] replay on CTRL.RESET
    let reset_pulse = !req_reset && (state.fsm == CP_RESET_WAIT) && (mc_idle == u1:1);
    let replay_step = !req_reset && (state.fsm == CP_RESET_REPLAY);
    let replay_done = replay_step && (state.replay_idx >= u10:767);
    send_if(tok, st_pipe_s, reset_pulse || replay_step, gpu_types::StatePipe {
      we: if replay_step { u1:1 } else { u1:0 },
      idx: state.replay_idx,
      wdata: u32:0,
      ctrl: u8:0,
      core_rst_n: if reset_pulse { u1:0 } else { u1:1 },
    });
    send_if(tok, mc_quiesce_s, req_reset || reset_pulse, req_reset);

    let (next_fsm, next_replay) = if req_reset {
      (CP_RESET_WAIT, u10:0)
    } else if reset_pulse {
      (CP_RESET_REPLAY, u10:0)
    } else if replay_done {
      (CP_IDLE, u10:0)
    } else if replay_step {
      (CP_RESET_REPLAY, state.replay_idx + u10:1)
    } else if req_halt && (state.fsm == CP_RUNNING) {
      (CP_HALTED, u10:0)
    } else if req_run && (state.fsm == CP_IDLE || state.fsm == CP_HALTED) {
      (CP_RUNNING, u10:0)
    } else if req_unhalt && (state.fsm == CP_HALTED || state.fsm == CP_RUNNING) {
      (CP_IDLE, u10:0)
    } else {
      (state.fsm, u10:0)
    };

    // 3. Fence write-ack completion & bus error handling (ghci-1.1.md §9.1)
    let fence_ack_ok = !req_reset && (state.fence_waiting_rsp == u1:1) && arsp_v && (arsp.error == u1:0);
    let fence_ack_err = !req_reset && (state.fence_waiting_rsp == u1:1) && arsp_v && (arsp.error == u1:1);
    let next_fence_wait = if state.fence_waiting_rsp == u1:1 {
      if arsp_v || req_reset { u1:0 } else { u1:1 }
    } else {
      u1:0
    };

    // 4. Fetch next ring packet when RUNNING and no fence/pending packet
    let (tok, fetched_pkt, fetched_v) = if !req_reset && (state.fsm == CP_RUNNING) && (state.has_pending_pkt == u1:0) && (state.fence_waiting_rsp == u1:0) {
      recv_non_blocking(tok, pkt_r, u32:0)
    } else {
      (tok, u32:0, false)
    };

    // 5. Decode previously latched packet (preserve on HALT, gate on !req_unhalt)
    let can_exec = (state.has_pending_pkt == u1:1) && (state.fsm == CP_RUNNING) && !req_reset && !req_halt && !req_unhalt;
    let (pkt_irq, pkt_fault, pkt_fence_wait, final_fsm) = if req_reset {
      (u32:0, u32:0, u1:0, CP_RESET_WAIT)
    } else if fence_ack_err {
      (u32:2, (gpu_types::FAULT_AXI_ERROR as u32), u1:0, CP_FAULTED)
    } else if fence_ack_ok {
      (u32:1, u32:0, u1:0, next_fsm)
    } else if can_exec {
      let cls = decode_pkt_class(state.pending_pkt[0+:u8]);
      if cls == u3:0 {
        (u32:0, u32:0, next_fence_wait, next_fsm)
      } else if cls == u3:1 {
        send(tok, vf_kick_s, gpu_types::DrawKick {
          index_count: u32:3, instance_count: u32:1, first_index: u32:0,
          vertex_offset: s32:0, first_instance: u32:0, indexed: u1:0, topology: u4:3,
        });
        (u32:0, u32:0, next_fence_wait, next_fsm)
      } else if cls == u3:2 {
        send(tok, su_kick_s, gpu_types::CsKick {
          wg_size_x: u10:1, wg_size_y: u10:1, wg_size_z: u10:1,
          count_x: u32:1, count_y: u32:1, count_z: u32:1, ..zero!<gpu_types::CsKick>()
        });
        (u32:0, u32:0, next_fence_wait, next_fsm)
      } else if cls == u3:3 {
        send(tok, blt_kick_s, gpu_types::BltKick {
          width: u16:1, height: u16:1, ..zero!<gpu_types::BltKick>()
        });
        (u32:0, u32:0, next_fence_wait, next_fsm)
      } else if cls == u3:4 {
        send(tok, amb_req_s, gpu_types::AmbReq {
          write: u1:1, line: u34:0, be: u64:0xFF, wdata: bits[512]:1, tag: u8:0, nocache: u1:1,
        });
        (u32:0, u32:0, u1:1, next_fsm)
      } else if cls == u3:5 {
        send(tok, cpu_cmd_s, cpu::CpuWinCmd {
          pkt_valid: u1:1, pkt_word: state.pending_pkt, dma_addr: u40:0, dma_go: u1:0,
        });
        (u32:0, u32:0, next_fence_wait, next_fsm)
      } else {
        (u32:2, (gpu_types::FAULT_INVALID_OP as u32), u1:0, CP_FAULTED)
      }
    } else {
      (u32:0, u32:0, next_fence_wait, next_fsm)
    };

    // 6. CTRL, FAULT_INFO (first-fault latch + RW1C), RW1C IRQ_STATUS, IRQ_GLOBAL
    let halt_irq = if (final_fsm == CP_HALTED) && (state.fsm != CP_HALTED) { u32:0x40 } else { u32:0 };
    let in_reset = (final_fsm == CP_RESET_WAIT) || (final_fsm == CP_RESET_REPLAY);
    let next_ctrl = if req_reset || (in_reset && !replay_done) {
      u32:0x1 // RESET stays 1 until replay_done
    } else if replay_done {
      u32:0
    } else if ctrl_wr {
      rreq.wdata & !u32:0x1
    } else {
      state.ctrl_reg
    };
    let fault_cleared = if req_reset || replay_done {
      u32:0
    } else if rreq_v && (rreq.write == u1:1) && (rreq.addr == REG_FAULT_INFO) {
      state.fault_info & !rreq.wdata
    } else {
      state.fault_info
    };
    let next_fault = if (fault_cleared == u32:0) && (pkt_fault != u32:0) {
      pkt_fault
    } else {
      fault_cleared
    };

    let irq_st_cleared = if req_reset || replay_done {
      u32:0
    } else if rreq_v && (rreq.write == u1:1) && (rreq.addr == REG_IRQ_STATUS) {
      state.irq_status & !rreq.wdata
    } else {
      state.irq_status
    };
    let next_irq_st = irq_st_cleared | pkt_irq | halt_irq;
    // CTRL.RESET preserves IRQ_ENABLE per ghci-1.1.md §3.3 / atg1.md §1.3
    let next_irq_en = if rreq_v && (rreq.write == u1:1) && (rreq.addr == REG_IRQ_ENABLE) {
      rreq.wdata
    } else {
      state.irq_enable
    };
    let irq_global = (next_ctrl & u32:0x40) != u32:0;
    let irq_line = (irq_global && ((next_irq_st & next_irq_en) != u32:0)) as u1;
    send_if(tok, irq_s, irq_line != state.prev_irq_line, irq_line != u1:0);

    let keep_pending = (state.has_pending_pkt == u1:1) && !can_exec && !req_reset;
    CpState {
      fsm: final_fsm,
      ctrl_reg: next_ctrl,
      irq_status: next_irq_st,
      irq_enable: next_irq_en,
      prev_irq_line: irq_line,
      fault_info: next_fault,
      replay_idx: next_replay,
      mem_ready: mem_ready,
      mc_idle: mc_idle,
      pending_pkt: if keep_pending { state.pending_pkt } else if fetched_v { fetched_pkt } else { u32:0 },
      has_pending_pkt: (keep_pending || fetched_v) && !req_reset,
      fence_waiting_rsp: pkt_fence_wait,
    }
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_cp_decode_caps_and_status() {
  assert_eq(GHCI_MAGIC, u32:0x4748_4349);
  assert_eq(boot_caps_word(), u32:0x39);
  assert_eq(decode_pkt_class(OP_NOP), u3:0);
  assert_eq(decode_pkt_class(OP_FILL_BUFFER), u3:3);
  assert_eq(decode_pkt_class(OP_DISPATCH_BASE), u3:7);
  assert_eq(decode_pkt_class(OP_BARRIER2), u3:7);
  let st_run = encode_status_word(CP_RUNNING, true, true, u1:1);
  assert_eq(st_run, u32:0x1901);
  let st_halt = encode_status_word(CP_HALTED, true, true, u1:1);
  assert_eq((st_halt >> 14) & u32:1, u32:1); // QUIESCE set in HALTED
}

#[test_proc]
proc test_cp_regs_nop_fence_ack_and_rw1c {
  terminator: chan<bool> out;
  reg_req_s: chan<RegReq> out;
  reg_rdata_r: chan<u32> in;
  pkt_s: chan<u32> out;
  mem_ready_s: chan<bool> out;
  mc_idle_s: chan<bool> out;
  mc_quiesce_r: chan<bool> in;
  amb_req_r: chan<gpu_types::AmbReq> in;
  amb_rsp_s: chan<gpu_types::AmbRsp> out;
  st_pipe_r: chan<gpu_types::StatePipe> in;
  vf_kick_r: chan<gpu_types::DrawKick> in;
  su_kick_r: chan<gpu_types::CsKick> in;
  blt_kick_r: chan<gpu_types::BltKick> in;
  cpu_cmd_r: chan<cpu::CpuWinCmd> in;
  irq_r: chan<bool> in;

  init { () }

  config(terminator: chan<bool> out) {
    let (reg_req_s, reg_req_r) = chan<RegReq>("reg_req");
    let (reg_rdata_s, reg_rdata_r) = chan<u32>("reg_rdata");
    let (pkt_s, pkt_r) = chan<u32>("pkt");
    let (mem_ready_s, mem_ready_r) = chan<bool>("mem_ready");
    let (mc_idle_s, mc_idle_r) = chan<bool>("mc_idle");
    let (mc_quiesce_s, mc_quiesce_r) = chan<bool>("mc_quiesce");
    let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
    let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
    let (st_pipe_s, st_pipe_r) = chan<gpu_types::StatePipe>("st_pipe");
    let (vf_kick_s, vf_kick_r) = chan<gpu_types::DrawKick>("vf_kick");
    let (su_kick_s, su_kick_r) = chan<gpu_types::CsKick>("su_kick");
    let (blt_kick_s, blt_kick_r) = chan<gpu_types::BltKick>("blt_kick");
    let (cpu_cmd_s, cpu_cmd_r) = chan<cpu::CpuWinCmd>("cpu_cmd");
    let (irq_s, irq_r) = chan<bool>("irq");
    spawn atg_cp_top(reg_req_r, reg_rdata_s, pkt_r, mem_ready_r, mc_idle_r, mc_quiesce_s,
                     amb_req_s, amb_rsp_r, st_pipe_s, vf_kick_s, su_kick_s, blt_kick_s,
                     cpu_cmd_s, irq_s);
    (terminator, reg_req_s, reg_rdata_r, pkt_s, mem_ready_s, mc_idle_s, mc_quiesce_r,
     amb_req_r, amb_rsp_s, st_pipe_r, vf_kick_r, su_kick_r, blt_kick_r, cpu_cmd_r, irq_r)
  }

  next(state: ()) {
    let tok = send(join(), reg_req_s, RegReq { write: u1:0, addr: REG_MAGIC, wdata: u32:0 });
    let (tok, magic) = recv(tok, reg_rdata_r);
    assert_eq(magic, GHCI_MAGIC);

    // Enable IRQ + IRQ_GLOBAL (bit 6 = 0x40) + RUN (bit 1 = 0x2)
    let tok = send(tok, reg_req_s, RegReq { write: u1:1, addr: REG_IRQ_ENABLE, wdata: u32:3 });
    let tok = send(tok, reg_req_s, RegReq { write: u1:1, addr: REG_CTRL, wdata: u32:0x42 });
    let tok = send(tok, pkt_s, OP_NOP as u32);
    let tok = send(tok, pkt_s, OP_FENCE as u32);
    let (tok, areq) = recv(tok, amb_req_r);
    assert_eq(areq.nocache, u1:1);
    // IRQ_FENCE must wait for AMB write response
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
      write: u1:1, tag: areq.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:1,
    });
    let (tok, irq_hi) = recv(tok, irq_r);
    assert_eq(irq_hi, true);

    // RW1C clear IRQ_STATUS -> irq_s drops to false
    let tok = send(tok, reg_req_s, RegReq { write: u1:1, addr: REG_IRQ_STATUS, wdata: u32:1 });
    let (tok, irq_lo) = recv(tok, irq_r);
    assert_eq(irq_lo, false);
    send(tok, terminator, true);
  }
}
