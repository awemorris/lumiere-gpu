// ATG1 (Lumiere GPU) — 2D Blitter (atg_blt)
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import common.gpu_types;
import common.fmt;

// ============================================================================
// Constants
// ============================================================================

pub const BLT_OP_FILL: u3 = u3:0;                  // Solid fill
pub const BLT_OP_COPY: u3 = u3:1;                  // 2D rectangle copy

const ST_IDLE: u3 = u3:0;                          // Idle state
const ST_READ_REQ: u3 = u3:1;                      // Issue source read
const ST_READ_RSP: u3 = u3:2;                      // Wait source read response
const ST_WRITE_REQ: u3 = u3:3;                     // Issue destination write
const ST_WRITE_RSP: u3 = u3:4;                     // Wait destination write ack
const ST_ABORT_DRAIN: u3 = u3:5;                   // Drain in-flight AMB rsp on abort

// ============================================================================
// Structs
// ============================================================================

// Blitter status output to CP
pub struct BltStatus {
  busy: u1,                                        // 1=active operation
  done: u1,                                        // 1-cycle completion pulse
  error: u1,                                       // 1=bus error or invalid op
}

// Internal Blitter FSM state
struct BltState {
  fsm: u3,                                         // Current FSM state
  kick: gpu_types::BltKick,                        // Latched kick parameters
  cur_x: u16,                                      // Current pixel X
  cur_y: u16,                                      // Current pixel Y
  row_dst_addr: u32,                               // Current row dst byte addr
  row_src_addr: u32,                               // Current row src byte addr
  rd_data: bits[512],                              // Latched source line
  pending_rsp: u1,                                 // 1=AMB response outstanding
}

// ============================================================================
// Functions
// ============================================================================

// Initial idle state
fn blt_init_state() -> BltState {
  zero!<BltState>()
}

// Computes 64B-aligned byte mask for 1/2/4/8/16-byte pixel at byte offset [5:0]
pub fn pixel_be_mask(offset: u6, bpp_log2: u3) -> u64 {
  let base_mask = match bpp_log2 {
    u3:0 => u64:0x1,
    u3:1 => u64:0x3,
    u3:2 => u64:0xF,
    u3:3 => u64:0xFF,
    _ => u64:0xFFFF,
  };
  base_mask << (offset as u6)
}

// Places 128-bit pixel at exact byte offset [5:0] inside 512-bit AMB write line
pub fn place_pixel_512(px: bits[128], offset: u6) -> bits[512] {
  let shift = (offset as u9) << 3;
  (px as bits[512]) << shift
}

// Extracts 128-bit pixel from 512-bit line at byte offset [5:0]
pub fn extract_pixel_128(line: bits[512], offset: u6) -> bits[128] {
  let shift = (offset as u9) << 3;
  (line >> shift) as bits[128]
}

// Validates BltKick parameters
pub fn is_valid_blt_kick(k: gpu_types::BltKick) -> bool {
  (k.op == BLT_OP_FILL || k.op == BLT_OP_COPY)
}

// ============================================================================
// Procedures
// ============================================================================

// Top-level 2D Blitter proc (HAS_BLT=1)
pub proc atg_blt_top {
  ctrl_r: chan<gpu_types::StatePipe> in;
  kick_r: chan<gpu_types::BltKick> in;
  abort_r: chan<bool> in;
  amb_req_s: chan<gpu_types::AmbReq> out;
  amb_rsp_r: chan<gpu_types::AmbRsp> in;
  status_s: chan<BltStatus> out;

  init { blt_init_state() }

  config(
    ctrl_r: chan<gpu_types::StatePipe> in,
    kick_r: chan<gpu_types::BltKick> in,
    abort_r: chan<bool> in,
    amb_req_s: chan<gpu_types::AmbReq> out,
    amb_rsp_r: chan<gpu_types::AmbRsp> in,
    status_s: chan<BltStatus> out,
  ) {
    (ctrl_r, kick_r, abort_r, amb_req_s, amb_rsp_r, status_s)
  }

  next(state: BltState) {
    // 1. Drain control, abort, and AMB response (single recv_non_blocking per channel)
    let (tok, ctrl, ctrl_v) = recv_non_blocking(join(), ctrl_r, zero!<gpu_types::StatePipe>());
    let (tok, abort, abort_v) = recv_non_blocking(tok, abort_r, false);
    let (tok, rsp, rsp_v) = recv_non_blocking(tok, amb_rsp_r, zero!<gpu_types::AmbRsp>());

    if (ctrl_v && !ctrl.core_rst_n) || (gpu_types::CFG_HAS_BLT == u1:0) {
      if state.fsm != ST_IDLE {
        send(tok, status_s, BltStatus { busy: u1:0, done: u1:0, error: u1:0 });
      };
      blt_init_state()
    } else if abort_v && abort {
      if (state.pending_rsp == u1:1) && !rsp_v {
        BltState { fsm: ST_ABORT_DRAIN, ..state }
      } else {
        if state.fsm != ST_IDLE {
          send(tok, status_s, BltStatus { busy: u1:0, done: u1:0, error: u1:0 });
        };
        blt_init_state()
      }
    } else if state.fsm == ST_ABORT_DRAIN {
      if rsp_v {
        send(tok, status_s, BltStatus { busy: u1:0, done: u1:0, error: u1:0 });
        blt_init_state()
      } else {
        state
      }
    } else if state.fsm == ST_IDLE {
      let (tok, kick, kick_v) = recv_non_blocking(tok, kick_r, zero!<gpu_types::BltKick>());
      if kick_v {
        if !is_valid_blt_kick(kick) {
          send(tok, status_s, BltStatus { busy: u1:0, done: u1:1, error: u1:1 });
          blt_init_state()
        } else if (kick.width == u16:0) || (kick.height == u16:0) {
          send(tok, status_s, BltStatus { busy: u1:0, done: u1:1, error: u1:0 });
          blt_init_state()
        } else {
          let next_fsm = if kick.op == BLT_OP_COPY { ST_READ_REQ } else { ST_WRITE_REQ };
          send(tok, status_s, BltStatus { busy: u1:1, done: u1:0, error: u1:0 });
          BltState {
            fsm: next_fsm,
            kick: kick,
            cur_x: u16:0,
            cur_y: u16:0,
            row_dst_addr: kick.dst_addr,
            row_src_addr: kick.src_addr,
            rd_data: bits[512]:0,
            pending_rsp: u1:0,
          }
        }
      } else {
        state
      }
    } else if state.fsm == ST_READ_REQ {
      let bpp_log2 = fmt::fmt_bpp_log2(state.kick.fmt);
      let byte_addr = state.row_src_addr + ((state.cur_x as u32) << (bpp_log2 as u5));
      let pa = gpu_types::va32_to_pa40(byte_addr);
      send(tok, amb_req_s, gpu_types::AmbReq {
        write: u1:0,
        line: gpu_types::pa40_to_line34(pa),
        be: u64:0,
        wdata: bits[512]:0,
        tag: u8:1,
        nocache: u1:0,
      });
      BltState { fsm: ST_READ_RSP, pending_rsp: u1:1, ..state }
    } else if state.fsm == ST_READ_RSP {
      if !rsp_v {
        state
      } else if rsp.error == u1:1 {
        send(tok, status_s, BltStatus { busy: u1:0, done: u1:1, error: u1:1 });
        blt_init_state()
      } else {
        BltState { fsm: ST_WRITE_REQ, rd_data: rsp.rdata, pending_rsp: u1:0, ..state }
      }
    } else if state.fsm == ST_WRITE_REQ {
      let bpp_log2 = fmt::fmt_bpp_log2(state.kick.fmt);
      let dst_addr = state.row_dst_addr + ((state.cur_x as u32) << (bpp_log2 as u5));
      let dst_off = dst_addr[0+:u6];
      let src_addr = state.row_src_addr + ((state.cur_x as u32) << (bpp_log2 as u5));
      let src_off = src_addr[0+:u6];
      let px = if state.kick.op == BLT_OP_COPY {
        extract_pixel_128(state.rd_data, src_off)
      } else {
        state.kick.color
      };
      let pa = gpu_types::va32_to_pa40(dst_addr);
      send(tok, amb_req_s, gpu_types::AmbReq {
        write: u1:1,
        line: gpu_types::pa40_to_line34(pa),
        be: pixel_be_mask(dst_off, bpp_log2),
        wdata: place_pixel_512(px, dst_off),
        tag: u8:2,
        nocache: u1:0,
      });
      BltState { fsm: ST_WRITE_RSP, pending_rsp: u1:1, ..state }
    } else {
      // ST_WRITE_RSP
      if !rsp_v {
        state
      } else if rsp.error == u1:1 {
        send(tok, status_s, BltStatus { busy: u1:0, done: u1:1, error: u1:1 });
        blt_init_state()
      } else {
        let next_x = state.cur_x + u16:1;
        if next_x < state.kick.width {
          let next_fsm = if state.kick.op == BLT_OP_COPY { ST_READ_REQ } else { ST_WRITE_REQ };
          BltState { fsm: next_fsm, cur_x: next_x, pending_rsp: u1:0, ..state }
        } else {
          let next_y = state.cur_y + u16:1;
          if next_y < state.kick.height {
            let next_fsm = if state.kick.op == BLT_OP_COPY { ST_READ_REQ } else { ST_WRITE_REQ };
            BltState {
              fsm: next_fsm,
              cur_x: u16:0,
              cur_y: next_y,
              row_dst_addr: state.row_dst_addr + (state.kick.dst_pitch as u32),
              row_src_addr: state.row_src_addr + (state.kick.src_pitch as u32),
              pending_rsp: u1:0,
              ..state
            }
          } else {
            send(tok, status_s, BltStatus { busy: u1:0, done: u1:1, error: u1:0 });
            blt_init_state()
          }
        }
      }
    }
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_blt_helpers() {
  assert_eq(pixel_be_mask(u6:4, u3:2), u64:0xF0);
  assert_eq(pixel_be_mask(u6:16, u3:4), u64:0xFFFF_0000);
  let w512 = place_pixel_512(bits[128]:0x11223344, u6:4);
  assert_eq(extract_pixel_128(w512, u6:4)[0+:u32], u32:0x11223344);
  let w512_8 = place_pixel_512(bits[128]:0xAABBCCDD, u6:8);
  assert_eq(extract_pixel_128(w512_8, u6:8)[0+:u32], u32:0xAABBCCDD);
}

#[test_proc]
proc test_blt_fill_ddr4_copy_and_abort {
  terminator: chan<bool> out;
  ctrl_s: chan<gpu_types::StatePipe> out;
  kick_s: chan<gpu_types::BltKick> out;
  abort_s: chan<bool> out;
  amb_req_r: chan<gpu_types::AmbReq> in;
  amb_rsp_s: chan<gpu_types::AmbRsp> out;
  status_r: chan<BltStatus> in;

  init { () }

  config(terminator: chan<bool> out) {
    let (ctrl_s, ctrl_r) = chan<gpu_types::StatePipe>("ctrl");
    let (kick_s, kick_r) = chan<gpu_types::BltKick>("kick");
    let (abort_s, abort_r) = chan<bool>("abort");
    let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
    let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
    let (status_s, status_r) = chan<BltStatus>("status");
    spawn atg_blt_top(ctrl_r, kick_r, abort_r, amb_req_s, amb_rsp_r, status_s);
    (terminator, ctrl_s, kick_s, abort_s, amb_req_r, amb_rsp_s, status_r)
  }

  next(state: ()) {
    // 1. 2x2 FILL into DDR4 (0x8000_0004) verifying exact wdata placement at dst_off=4 and 8
    let kick = gpu_types::BltKick {
      op: BLT_OP_FILL,
      dst_addr: u32:0x8000_0004,
      src_addr: u32:0,
      dst_pitch: u16:16,
      src_pitch: u16:0,
      width: u16:2,
      height: u16:1,
      color: bits[128]:0x11223344,
      fmt: fmt::FMT_R8G8B8A8_UNORM,
    };
    let tok = send(join(), kick_s, kick);
    let (tok, st0) = recv(tok, status_r);
    assert_eq(st0.busy, u1:1);

    let (tok, req0) = recv(tok, amb_req_r);
    assert_eq(req0.line, u34:0x00_2000_000); // DDR4 line preserved
    assert_eq(req0.be, u64:0xF0);
    assert_eq(extract_pixel_128(req0.wdata, u6:4)[0+:u32], u32:0x11223344);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
      write: u1:1, tag: req0.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0,
    });

    let (tok, req1) = recv(tok, amb_req_r);
    assert_eq(req1.be, u64:0xF00);
    assert_eq(extract_pixel_128(req1.wdata, u6:8)[0+:u32], u32:0x11223344);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
      write: u1:1, tag: req1.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0,
    });
    let (tok, st_done) = recv(tok, status_r);
    assert_eq(st_done, BltStatus { busy: u1:0, done: u1:1, error: u1:0 });

    // 2. Zero-width kick -> immediate done without AMB traffic
    let tok = send(tok, kick_s, gpu_types::BltKick { width: u16:0, ..kick });
    let (tok, st_z) = recv(tok, status_r);
    assert_eq(st_z, BltStatus { busy: u1:0, done: u1:1, error: u1:0 });

    // 3. Invalid op -> immediate error
    let tok = send(tok, kick_s, gpu_types::BltKick { op: u3:5, ..kick });
    let (tok, st_inv) = recv(tok, status_r);
    assert_eq(st_inv, BltStatus { busy: u1:0, done: u1:1, error: u1:1 });

    // 4. Abort during in-flight COPY read -> drains response cleanly
    let tok = send(tok, kick_s, gpu_types::BltKick { op: BLT_OP_COPY, width: u16:1, ..kick });
    let (tok, _) = recv(tok, status_r);
    let (tok, req_ab) = recv(tok, amb_req_r);
    let tok = send(tok, abort_s, true);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
      write: u1:0, tag: req_ab.tag, rdata: bits[512]:0, error: u1:0, nocache: u1:0,
    });
    let (tok, st_ab) = recv(tok, status_r);
    assert_eq(st_ab, BltStatus { busy: u1:0, done: u1:0, error: u1:0 });

    send(tok, terminator, true);
  }
}
