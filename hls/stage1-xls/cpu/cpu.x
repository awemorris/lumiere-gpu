// ATG1 (Lumiere GPU) — RV32IM Firmware Processor (atg_cpu)
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import common.gpu_types;

// ============================================================================
// Constants
// ============================================================================

pub const OPCODE_LUI: u7 = u7:0x37;                // RV32I LUI
pub const OPCODE_AUIPC: u7 = u7:0x17;              // RV32I AUIPC
pub const OPCODE_JAL: u7 = u7:0x6F;                // RV32I JAL
pub const OPCODE_JALR: u7 = u7:0x67;               // RV32I JALR
pub const OPCODE_BRANCH: u7 = u7:0x63;             // RV32I BEQ/BNE/...
pub const OPCODE_LOAD: u7 = u7:0x03;               // RV32I LW
pub const OPCODE_STORE: u7 = u7:0x23;              // RV32I SW
pub const OPCODE_OP_IMM: u7 = u7:0x13;             // RV32I ADDI/SLTI/SLLI/...
pub const OPCODE_OP: u7 = u7:0x33;                 // RV32IM R-type

const ST_IDLE: u3 = u3:0;                          // Wait packet/kick
const ST_FETCH_REQ: u3 = u3:1;                     // Request IMEM instruction (lat=2)
const ST_FETCH_RSP: u3 = u3:2;                     // Wait IMEM response
const ST_MULDIV_RSP: u3 = u3:3;                    // Wait externalized hw_mul/hw_div
const ST_DMA_REQ: u3 = u3:4;                       // Issue AMB DMA
const ST_DMA_RSP: u3 = u3:5;                       // Wait AMB DMA response

// ============================================================================
// Structs
// ============================================================================

// Externalized IMEM/DMEM BRAM access (hw_ram_block latency=2)
pub struct CpuMemReq {
  is_dmem: u1,                                     // 0=IMEM, 1=DMEM
  write: u1,                                       // 1=write, 0=read
  word_addr: u15,                                  // Word index (up to 32K)
  wdata: u32,                                      // 32-bit write data
  wstrb: u4,                                       // Byte strobes
}

// Externalized RV32M hw_mul / hw_div request (LAT>=2)
pub struct CpuMulDivReq {
  funct3: u3,                                      // 0..3=MUL*, 4..7=DIV/REM
  a: u32,                                          // rs1
  b: u32,                                          // rs2
}

// CP Firmware Control Window Command
pub struct CpuWinCmd {
  pkt_valid: u1,                                   // Class V packet ready
  pkt_word: u32,                                   // Packet header/payload
  dma_addr: u40,                                   // DMA target PA
  dma_go: u1,                                      // 1=trigger AMB DMA
}

// CP Firmware Control Window Output
pub struct CpuWinOut {
  fw_running: u1,                                  // CPFW_STATUS.STOPPED == 0
  wdt_hold: u1,                                    // Pause WDT during SW transfer
  uop_valid: u1,                                   // Micro-op to cp_seq
  uop_data: u32,                                   // Micro-op payload
  dma_error: u1,                                   // AMB DMA error flag
}

// Internal RV32IM CPU state
struct CpuState {
  fsm: u3,                                         // FSM state
  pc: u32,                                         // Program counter
  wcmd: CpuWinCmd,                                 // Latched window command
  rd_latched: u5,                                  // Target rd for mul/div
  alu_res: u32,                                    // Computed ALU result
  wdt_hold: u1,                                    // WDT hold flag
  regs: u32[32],                                   // x0..x31 register file
}

// ============================================================================
// Functions
// ============================================================================

// Complete RV32I ALU helper (ADD/SUB/SLL/SLT/SLTU/XOR/SRL/SRA/OR/AND)
pub fn rv32_alu(funct3: u3, funct7_5: u1, a: u32, b: u32) -> u32 {
  let shamt = b[0+:u5];
  match funct3 {
    u3:0 => if funct7_5 == u1:1 { a - b } else { a + b },
    u3:1 => a << shamt,
    u3:2 => if (a as s32) < (b as s32) { u32:1 } else { u32:0 },
    u3:3 => if a < b { u32:1 } else { u32:0 },
    u3:4 => a ^ b,
    u3:5 => if funct7_5 == u1:1 { ((a as s32) >> shamt) as u32 } else { a >> shamt },
    u3:6 => a | b,
    _ => a & b,
  }
}

// Sign-extends 12-bit I-type immediate
pub fn imm_i(insn: u32) -> u32 {
  (insn[20+:s12] as s32) as u32
}

// ============================================================================
// Procedures
// ============================================================================

// Top-level RV32IM CP Firmware Core proc (HAS_CPU=1, ROM-loaded on FPGA)
pub proc atg_cpu_top {
  rst_n_r: chan<bool> in;
  mem_req_s: chan<CpuMemReq> out;
  mem_rdata_r: chan<u32> in;
  muldiv_req_s: chan<CpuMulDivReq> out;
  muldiv_rsp_r: chan<u32> in;
  win_cmd_r: chan<CpuWinCmd> in;
  win_out_s: chan<CpuWinOut> out;
  amb_req_s: chan<gpu_types::AmbReq> out;
  amb_rsp_r: chan<gpu_types::AmbRsp> in;

  init { zero!<CpuState>() }

  config(
    rst_n_r: chan<bool> in,
    mem_req_s: chan<CpuMemReq> out,
    mem_rdata_r: chan<u32> in,
    muldiv_req_s: chan<CpuMulDivReq> out,
    muldiv_rsp_r: chan<u32> in,
    win_cmd_r: chan<CpuWinCmd> in,
    win_out_s: chan<CpuWinOut> out,
    amb_req_s: chan<gpu_types::AmbReq> out,
    amb_rsp_r: chan<gpu_types::AmbRsp> in,
  ) {
    (rst_n_r, mem_req_s, mem_rdata_r, muldiv_req_s, muldiv_rsp_r,
     win_cmd_r, win_out_s, amb_req_s, amb_rsp_r)
  }

  next(state: CpuState) {
    let (tok, rst_n, rst_v) = recv_non_blocking(join(), rst_n_r, true);
    if (rst_v && !rst_n) || (gpu_types::CFG_HAS_CPU == u1:0) {
      zero!<CpuState>()
    } else if state.fsm == ST_IDLE {
      let (tok, wcmd, wcmd_v) = recv_non_blocking(tok, win_cmd_r, zero!<CpuWinCmd>());
      if wcmd_v && (wcmd.pkt_valid == u1:1) {
        CpuState { fsm: ST_FETCH_REQ, wcmd: wcmd, ..state }
      } else {
        state
      }
    } else if state.fsm == ST_FETCH_REQ {
      send(tok, mem_req_s, CpuMemReq {
        is_dmem: u1:0, write: u1:0, word_addr: state.pc[2+:u15], wdata: u32:0, wstrb: u4:0,
      });
      CpuState { fsm: ST_FETCH_RSP, ..state }
    } else if state.fsm == ST_FETCH_RSP {
      let (tok, insn, insn_v) = recv_non_blocking(tok, mem_rdata_r, u32:0);
      if !insn_v {
        state
      } else {
        let op = insn[0+:u7];
        let rd = insn[7+:u5];
        let funct3 = insn[12+:u3];
        let rs1 = insn[15+:u5];
        let rs2 = insn[20+:u5];
        let funct7 = insn[25+:u7];
        let is_m_ext = (op == OPCODE_OP) && (funct7 == u7:0x01);
        if is_m_ext {
          send(tok, muldiv_req_s, CpuMulDivReq {
            funct3: funct3, a: state.regs[rs1], b: state.regs[rs2],
          });
          CpuState { fsm: ST_MULDIV_RSP, rd_latched: rd, ..state }
        } else {
          let res = if op == OPCODE_LUI {
            insn & u32:0xFFFF_F000
          } else if op == OPCODE_AUIPC {
            state.pc + (insn & u32:0xFFFF_F000)
          } else if op == OPCODE_OP_IMM {
            let f7_5 = if funct3 == u3:5 { insn[30+:u1] } else { u1:0 };
            rv32_alu(funct3, f7_5, state.regs[rs1], imm_i(insn))
          } else if op == OPCODE_OP {
            rv32_alu(funct3, insn[30+:u1], state.regs[rs1], state.regs[rs2])
          } else {
            state.regs[rd]
          };
          let next_regs = if (rd != u5:0) && ((op == OPCODE_LUI) || (op == OPCODE_AUIPC) || (op == OPCODE_OP_IMM) || (op == OPCODE_OP)) {
            update(state.regs, rd, res)
          } else {
            state.regs
          };
          if state.wcmd.dma_go == u1:1 {
            CpuState { fsm: ST_DMA_REQ, pc: state.pc + u32:4, alu_res: res, regs: next_regs, ..state }
          } else {
            send(tok, win_out_s, CpuWinOut {
              fw_running: u1:1, wdt_hold: state.wdt_hold, uop_valid: u1:1, uop_data: res, dma_error: u1:0,
            });
            CpuState { fsm: ST_IDLE, pc: state.pc + u32:4, alu_res: res, regs: next_regs, ..state }
          }
        }
      }
    } else if state.fsm == ST_MULDIV_RSP {
      let (tok, md_res, md_v) = recv_non_blocking(tok, muldiv_rsp_r, u32:0);
      if !md_v {
        state
      } else {
        let next_regs = if state.rd_latched != u5:0 {
          update(state.regs, state.rd_latched, md_res)
        } else {
          state.regs
        };
        if state.wcmd.dma_go == u1:1 {
          CpuState { fsm: ST_DMA_REQ, pc: state.pc + u32:4, alu_res: md_res, regs: next_regs, ..state }
        } else {
          send(tok, win_out_s, CpuWinOut {
            fw_running: u1:1, wdt_hold: state.wdt_hold, uop_valid: u1:1, uop_data: md_res, dma_error: u1:0,
          });
          CpuState { fsm: ST_IDLE, pc: state.pc + u32:4, alu_res: md_res, regs: next_regs, ..state }
        }
      }
    } else if state.fsm == ST_DMA_REQ {
      let off = state.wcmd.dma_addr[0+:u6];
      let shift = (off as u9) << 3;
      send(tok, amb_req_s, gpu_types::AmbReq {
        write: u1:1,
        line: gpu_types::pa40_to_line34(state.wcmd.dma_addr),
        be: (u64:0xF << off),
        wdata: ((state.wcmd.pkt_word as bits[512]) << shift),
        tag: u8:0,
        nocache: u1:1,
      });
      CpuState { fsm: ST_DMA_RSP, ..state }
    } else {
      // ST_DMA_RSP
      let (tok, rsp, rsp_v) = recv_non_blocking(tok, amb_rsp_r, zero!<gpu_types::AmbRsp>());
      if !rsp_v {
        state
      } else {
        send(tok, win_out_s, CpuWinOut {
          fw_running: u1:1, wdt_hold: state.wdt_hold, uop_valid: u1:1,
          uop_data: state.alu_res, dma_error: rsp.error,
        });
        CpuState { fsm: ST_IDLE, ..state }
      }
    }
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_cpu_alu_and_imm() {
  assert_eq(rv32_alu(u3:0, u1:0, u32:10, u32:5), u32:15);
  assert_eq(rv32_alu(u3:0, u1:1, u32:10, u32:3), u32:7);
  assert_eq(rv32_alu(u3:2, u1:0, u32:0xFFFF_FFFF, u32:1), u32:1); // SLT -1 < 1
  assert_eq(rv32_alu(u3:3, u1:0, u32:0xFFFF_FFFF, u32:1), u32:0); // SLTU
  assert_eq(rv32_alu(u3:1, u1:0, u32:1, u32:4), u32:16); // SLL
  assert_eq(imm_i(u32:0xFFF0_0093), u32:0xFFFF_FFFF);
}

#[test_proc]
proc test_cpu_fetch_exec_and_mul {
  terminator: chan<bool> out;
  rst_n_s: chan<bool> out;
  mem_req_r: chan<CpuMemReq> in;
  mem_rdata_s: chan<u32> out;
  muldiv_req_r: chan<CpuMulDivReq> in;
  muldiv_rsp_s: chan<u32> out;
  win_cmd_s: chan<CpuWinCmd> out;
  win_out_r: chan<CpuWinOut> in;
  amb_req_r: chan<gpu_types::AmbReq> in;
  amb_rsp_s: chan<gpu_types::AmbRsp> out;

  init { () }

  config(terminator: chan<bool> out) {
    let (rst_n_s, rst_n_r) = chan<bool>("rst_n");
    let (mem_req_s, mem_req_r) = chan<CpuMemReq>("mem_req");
    let (mem_rdata_s, mem_rdata_r) = chan<u32>("mem_rdata");
    let (muldiv_req_s, muldiv_req_r) = chan<CpuMulDivReq>("muldiv_req");
    let (muldiv_rsp_s, muldiv_rsp_r) = chan<u32>("muldiv_rsp");
    let (win_cmd_s, win_cmd_r) = chan<CpuWinCmd>("win_cmd");
    let (win_out_s, win_out_r) = chan<CpuWinOut>("win_out");
    let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
    let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
    spawn atg_cpu_top(rst_n_r, mem_req_s, mem_rdata_r, muldiv_req_s, muldiv_rsp_r,
                      win_cmd_r, win_out_s, amb_req_s, amb_rsp_r);
    (terminator, rst_n_s, mem_req_r, mem_rdata_s, muldiv_req_r, muldiv_rsp_s,
     win_cmd_s, win_out_r, amb_req_r, amb_rsp_s)
  }

  next(state: ()) {
    // 1. ADDI x1, x0, 42 = 0x02A0_0093
    let tok = send(join(), win_cmd_s, CpuWinCmd {
      pkt_valid: u1:1, pkt_word: u32:0, dma_addr: u40:0, dma_go: u1:0,
    });
    let (tok, mreq) = recv(tok, mem_req_r);
    assert_eq(mreq.is_dmem, u1:0);
    let tok = send(tok, mem_rdata_s, u32:0x02A0_0093);
    let (tok, wout) = recv(tok, win_out_r);
    assert_eq(wout.fw_running, u1:1);
    assert_eq(wout.uop_data, u32:42);

    // 2. MUL x2, x1, x1 (0x0210_8133) -> externalized hw_mul
    let tok = send(tok, win_cmd_s, CpuWinCmd {
      pkt_valid: u1:1, pkt_word: u32:0, dma_addr: u40:0, dma_go: u1:0,
    });
    let (tok, _) = recv(tok, mem_req_r);
    let tok = send(tok, mem_rdata_s, u32:0x0210_8133);
    let (tok, mdreq) = recv(tok, muldiv_req_r);
    assert_eq(mdreq.a, u32:42);
    let tok = send(tok, muldiv_rsp_s, u32:1764);
    let (tok, wout2) = recv(tok, win_out_r);
    assert_eq(wout2.uop_data, u32:1764);
    // 3. Negative-immediate ADDI x3, x0, -1 (0xFFF0_0193, insn[30]==1) -> -1 (NOT +1)
    let tok = send(tok, win_cmd_s, CpuWinCmd {
      pkt_valid: u1:1, pkt_word: u32:0, dma_addr: u40:0, dma_go: u1:0,
    });
    let (tok, _) = recv(tok, mem_req_r);
    let tok = send(tok, mem_rdata_s, u32:0xFFF0_0193);
    let (tok, wout3) = recv(tok, win_out_r);
    assert_eq(wout3.uop_data, u32:0xFFFF_FFFF);
    send(tok, terminator, true);
  }
}
