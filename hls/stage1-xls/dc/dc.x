// ATG1 (Lumiere GPU) — Display Controller (atg_dc)
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import common.gpu_types;

// ============================================================================
// Constants
// ============================================================================

// Fixed 640x480@60 VGA timing (DC_FIXED_VGA=1)
pub const H_ACTIVE: u12 = u12:640;                 // Active pixels per line
pub const H_TOTAL: u12 = u12:800;                  // Total pixels per line
pub const V_ACTIVE: u12 = u12:480;                 // Active lines per frame
pub const V_TOTAL: u12 = u12:525;                  // Total lines per frame
pub const LINES_PER_ROW: u6 = u6:40;               // 640 px * 4B / 64B = 40 lines/row
pub const FIFO_DEPTH_WORDS: u12 = u12:2048;        // 2^DC_FIFO_LOG2 64B words
pub const URGENT_THRESH: u12 = u12:819;            // < 40% of 2048 words
pub const PANIC_THRESH: u12 = u12:409;             // < 20% of 2048 words

// ============================================================================
// Structs
// ============================================================================

// Display configuration from CP (atg_cp_disp)
pub struct DcConfig {
  enable: u1,                                      // Scanout enable
  fb_base: u40,                                    // Framebuffer base PA
  pitch_bytes: u16,                                // Row stride in bytes
}

// Externalized 2048x64B Pixel FIFO access (hw_ram_block / hw_afifo latency=2)
pub struct DcFifoReq {
  write: u1,                                       // 1=push 64B line, 0=pop 64B line
  clear: u1,                                       // 1=flush external FIFO on disable/frame_wrap
  wdata: bits[512],                                // 64B pixel line
}

// Pixel output (clk -> pclk CDC modeled at boundary)
pub struct DcPixelOut {
  rgb: u24,                                        // 24-bit RGB pixel
  de: u1,                                          // Data enable
  hs: u1,                                          // Horizontal sync (active-low VESA)
  vs: u1,                                          // Vertical sync (active-low VESA)
  tmds: u30,                                       // 3x10b TMDS encoded output
  urgent: u1,                                      // FIFO < 40% watermark
  panic: u1,                                       // FIFO < 20% watermark
}

// Internal DC state
struct DcState {
  cfg: DcConfig,                                   // Active scanout config
  fifo_words: u12,                                 // Current 64B word count in FIFO
  cur_line: bits[512],                             // Active 16-pixel 64B line
  next_line_buf: bits[512],                        // Double-buffered next 64B line
  px_in_line: u4,                                  // Current pixel index 0..15
  h_cnt: u12,                                      // Horizontal pixel counter
  v_cnt: u12,                                      // Vertical line counter
  dma_col: u6,                                     // 64B line index within row (0..39)
  dma_row: u9,                                     // Active scanout row (0..479; 480=done)
  dma_row_base: u32,                               // Byte offset of current DMA row
  waiting_rsp: u1,                                 // 1=AMB read outstanding
  line_valid: u1,                                  // 1=cur_line holds valid pixels
  next_line_valid: u1,                             // 1=next_line_buf holds prefetched line
  fifo_pop_pending: u1,                            // 1=waiting for FIFO read data
  drop_rsp: u1,                                    // 1=discard stale pre-disable/frame AmbRsp
  drop_fifo_rsp: u1,                               // 1=discard stale pre-disable/frame FIFO data
}

// ============================================================================
// Functions
// ============================================================================

// Computes urgent and panic watermark flags from 64B FIFO word count
pub fn compute_watermarks(enable: u1, fifo_words: u12) -> (u1, u1) {
  if enable == u1:0 {
    (u1:0, u1:0)
  } else {
    ((fifo_words < URGENT_THRESH) as u1, (fifo_words < PANIC_THRESH) as u1)
  }
}

// Computes VESA 640x480@60 active-low sync and DE signals
pub fn vga_timing_signals(h: u12, v: u12) -> (u1, u1, u1) {
  let de = ((h < H_ACTIVE) && (v < V_ACTIVE)) as u1;
  let hs = !((h >= u12:656) && (h < u12:752)) as u1;
  let vs = !((v >= u12:490) && (v < u12:492)) as u1;
  (de, hs, vs)
}

// Extracts 24-bit RGB pixel (0..15) from 512-bit 64B line
pub fn extract_rgb24(line: bits[512], px_idx: u4) -> u24 {
  let shift = (px_idx as u9) << 5;
  ((line >> shift) as u32)[0+:u24]
}

// ============================================================================
// Procedures
// ============================================================================

// Top-level Display Controller proc (DC_FIXED_VGA=1, ROOT_CLIENT)
pub proc atg_dc_top {
  cfg_r: chan<DcConfig> in;
  amb_req_s: chan<gpu_types::AmbReq> out;
  amb_rsp_r: chan<gpu_types::AmbRsp> in;
  fifo_req_s: chan<DcFifoReq> out;
  fifo_rdata_r: chan<bits[512]> in;
  px_s: chan<DcPixelOut> out;

  init { zero!<DcState>() }

  config(
    cfg_r: chan<DcConfig> in,
    amb_req_s: chan<gpu_types::AmbReq> out,
    amb_rsp_r: chan<gpu_types::AmbRsp> in,
    fifo_req_s: chan<DcFifoReq> out,
    fifo_rdata_r: chan<bits[512]> in,
    px_s: chan<DcPixelOut> out,
  ) {
    (cfg_r, amb_req_s, amb_rsp_r, fifo_req_s, fifo_rdata_r, px_s)
  }

  next(state: DcState) {
    let (tok, new_cfg, cfg_v) = recv_non_blocking(join(), cfg_r, state.cfg);
    let cfg = if cfg_v { new_cfg } else { state.cfg };
    let (tok, rsp, rsp_v) = recv_non_blocking(tok, amb_rsp_r, zero!<gpu_types::AmbRsp>());

    // Hoist timing/frame_wrap before push_ok/can_req/need_pop so frame_wrap never pushes/issues old-frame work
    let scan_ready = (cfg.enable == u1:1) && ((state.line_valid == u1:1) || (state.h_cnt > u12:0) || (state.v_cnt > u12:0));
    let (de, hs, vs) = vga_timing_signals(state.h_cnt, state.v_cnt);
    let next_h = if !scan_ready {
      u12:0
    } else if (state.h_cnt + u12:1) >= H_TOTAL {
      u12:0
    } else {
      state.h_cnt + u12:1
    };
    let next_v = if !scan_ready {
      u12:0
    } else if next_h == u12:0 {
      if (state.v_cnt + u12:1) >= V_TOTAL { u12:0 } else { state.v_cnt + u12:1 }
    } else {
      state.v_cnt
    };
    let frame_wrap = scan_ready && (next_h == u12:0) && (next_v == u12:0);
    let fifo_reset = (cfg.enable == u1:0) || frame_wrap;

    // Push received 64B line into externalized FIFO (drop stale pre-disable/frame rsp, black on error)
    let push_ok = rsp_v && !fifo_reset && (state.drop_rsp == u1:0);
    let push_data = if rsp.error == u1:1 { bits[512]:0 } else { rsp.rdata };
    let fifo_after_push = if push_ok { state.fifo_words + u12:1 } else { state.fifo_words };
    let waiting_after_rsp = if rsp_v { u1:0 } else { state.waiting_rsp };

    let (urgent, panic) = compute_watermarks(
      if !fifo_reset && (state.dma_row < u9:480) { u1:1 } else { u1:0 },
      fifo_after_push
    );

    // Issue autonomous scanout read when enabled, row < 480, and FIFO has space
    let can_req = !fifo_reset && (waiting_after_rsp == u1:0) &&
                  (state.dma_row < u9:480) && (fifo_after_push < FIFO_DEPTH_WORDS);
    let tok = if can_req {
      let line_pa = cfg.fb_base + (state.dma_row_base as u40) + ((state.dma_col as u40) << 6);
      send(tok, amb_req_s, gpu_types::AmbReq {
        write: u1:0,
        line: gpu_types::pa40_to_line34(line_pa),
        be: u64:0,
        wdata: bits[512]:0,
        tag: u8:0,
        nocache: u1:1,
      })
    } else {
      tok
    };

    // Receive pending FIFO read data into double-buffer (drop stale pre-disable/frame FIFO reads)
    let (tok, fdata, f_v) = if state.fifo_pop_pending == u1:1 {
      recv_non_blocking(tok, fifo_rdata_r, bits[512]:0)
    } else {
      (tok, bits[512]:0, false)
    };
    let f_use = f_v && !fifo_reset && (state.drop_fifo_rsp == u1:0);
    let need_pop = !push_ok && !fifo_reset &&
                   ((state.line_valid == u1:0) || (state.next_line_valid == u1:0)) &&
                   (state.fifo_pop_pending == u1:0) && !f_v && (state.fifo_words > u12:0);
    let need_clear = fifo_reset && (state.fifo_words > u12:0);
    let tok = send_if(tok, fifo_req_s, push_ok || need_pop || need_clear, DcFifoReq {
      write: if push_ok { u1:1 } else { u1:0 },
      clear: need_clear as u1,
      wdata: if push_ok { push_data } else { bits[512]:0 },
    });
    let (fifo_final, next_pop_pending) = if need_pop {
      (fifo_after_push - u12:1, u1:1)
    } else {
      (fifo_after_push, if f_v { u1:0 } else { state.fifo_pop_pending })
    };

    let rgb = if (cfg.enable == u1:1) && (de == u1:1) && (state.line_valid == u1:1) {
      extract_rgb24(state.cur_line, state.px_in_line)
    } else {
      u24:0
    };

    if scan_ready {
      send(tok, px_s, DcPixelOut {
        rgb: rgb, de: de, hs: hs, vs: vs, tmds: (rgb as u30), urgent: urgent, panic: panic,
      });
    };

    let consuming = scan_ready && (de == u1:1) && (state.line_valid == u1:1);
    let line_end = consuming && (state.px_in_line == u4:15);
    let next_px = if consuming { state.px_in_line + u4:1 } else { state.px_in_line };

    // Double-buffer shift: promote next_line_buf -> cur_line seamlessly on line_end
    let (next_cur, next_cur_v, next_nb, next_nb_v) = if (cfg.enable == u1:0) || frame_wrap {
      (bits[512]:0, u1:0, bits[512]:0, u1:0)
    } else if line_end {
      if state.next_line_valid == u1:1 {
        (state.next_line_buf, u1:1, fdata, f_use as u1)
      } else if f_use {
        (fdata, u1:1, bits[512]:0, u1:0)
      } else {
        (bits[512]:0, u1:0, bits[512]:0, u1:0)
      }
    } else if state.line_valid == u1:0 && f_use {
      (fdata, u1:1, state.next_line_buf, state.next_line_valid)
    } else if f_use {
      (state.cur_line, state.line_valid, fdata, u1:1)
    } else {
      (state.cur_line, state.line_valid, state.next_line_buf, state.next_line_valid)
    };
    let row_bytes = if cfg.pitch_bytes == u16:0 { u32:2560 } else { cfg.pitch_bytes as u32 };
    let (next_col, next_row, next_row_base) = if (cfg.enable == u1:0) || frame_wrap {
      (u6:0, u9:0, u32:0)
    } else if can_req {
      if (state.dma_col + u6:1) >= LINES_PER_ROW {
        (u6:0, state.dma_row + u9:1, state.dma_row_base + row_bytes)
      } else {
        (state.dma_col + u6:1, state.dma_row, state.dma_row_base)
      }
    } else {
      (state.dma_col, state.dma_row, state.dma_row_base)
    };

    let next_waiting = if can_req { u1:1 } else { waiting_after_rsp };
    let next_drop_rsp = if (cfg.enable == u1:0) || frame_wrap {
      next_waiting
    } else if rsp_v {
      u1:0
    } else {
      state.drop_rsp
    };
    let next_drop_fifo = if (cfg.enable == u1:0) || frame_wrap {
      next_pop_pending
    } else if f_v {
      u1:0
    } else {
      state.drop_fifo_rsp
    };

    DcState {
      cfg: cfg,
      fifo_words: if (cfg.enable == u1:0) || frame_wrap { u12:0 } else { fifo_final },
      cur_line: next_cur,
      next_line_buf: next_nb,
      px_in_line: if (cfg.enable == u1:0) || frame_wrap { u4:0 } else { next_px },
      h_cnt: if cfg.enable == u1:0 { u12:0 } else { next_h },
      v_cnt: if cfg.enable == u1:0 { u12:0 } else { next_v },
      dma_col: next_col,
      dma_row: next_row,
      dma_row_base: next_row_base,
      waiting_rsp: next_waiting,
      line_valid: next_cur_v,
      next_line_valid: next_nb_v,
      fifo_pop_pending: next_pop_pending,
      drop_rsp: next_drop_rsp,
      drop_fifo_rsp: next_drop_fifo,
    }
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_dc_watermarks_timing_and_extract() {
  assert_eq(compute_watermarks(u1:0, u12:0), (u1:0, u1:0));
  assert_eq(compute_watermarks(u1:1, u12:408), (u1:1, u1:1));
  assert_eq(compute_watermarks(u1:1, u12:500), (u1:1, u1:0));
  assert_eq(compute_watermarks(u1:1, u12:900), (u1:0, u1:0));
  assert_eq(vga_timing_signals(u12:0, u12:0), (u1:1, u1:1, u1:1));
  assert_eq(vga_timing_signals(u12:660, u12:490), (u1:0, u1:0, u1:0));
  let line = (bits[512]:0x00AA_BBCC << 32) | bits[512]:0x0011_2233;
  assert_eq(extract_rgb24(line, u4:0), u24:0x112233);
  assert_eq(extract_rgb24(line, u4:1), u24:0xAABBCC);
}

#[test_proc]
proc test_dc_scanout_fifo_16px_and_err {
  terminator: chan<bool> out;
  cfg_s: chan<DcConfig> out;
  amb_req_r: chan<gpu_types::AmbReq> in;
  amb_rsp_s: chan<gpu_types::AmbRsp> out;
  fifo_req_r: chan<DcFifoReq> in;
  fifo_rdata_s: chan<bits[512]> out;
  px_r: chan<DcPixelOut> in;

  init { () }

  config(terminator: chan<bool> out) {
    let (cfg_s, cfg_r) = chan<DcConfig>("cfg");
    let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
    let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
    let (fifo_req_s, fifo_req_r) = chan<DcFifoReq>("fifo_req");
    let (fifo_rdata_s, fifo_rdata_r) = chan<bits[512]>("fifo_rdata");
    let (px_s, px_r) = chan<DcPixelOut>("px");
    spawn atg_dc_top(cfg_r, amb_req_s, amb_rsp_r, fifo_req_s, fifo_rdata_r, px_s);
    (terminator, cfg_s, amb_req_r, amb_rsp_s, fifo_req_r, fifo_rdata_s, px_r)
  }

  next(state: ()) {
    let tok = send(join(), cfg_s, DcConfig {
      enable: u1:1, fb_base: u40:0x00_8000_0000, pitch_bytes: u16:2624,
    });
    let (tok, req) = recv(tok, amb_req_r);
    assert_eq(req.line, u34:0x00_2000_000);

    let line = (bits[512]:0x00AA_BBCC << 32) | bits[512]:0x0011_2233;
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
      write: u1:0, tag: u8:0, rdata: line, error: u1:0, nocache: u1:1,
    });
    let (tok, fpush) = recv(tok, fifo_req_r);
    assert_eq(fpush.write, u1:1);
    let (tok, fpop) = recv(tok, fifo_req_r);
    assert_eq(fpop.write, u1:0);
    let tok = send(tok, fifo_rdata_s, line);

    // Zero startup bubbles: first px_r output is pixel 0 (0x112233) followed by pixel 1 (0xAABBCC)
    let (tok, p0) = recv(tok, px_r);
    assert_eq(p0.urgent, u1:1);
    assert_eq(p0.panic, u1:1);
    assert_eq(p0.rgb, u24:0x112233);
    let (tok, p1) = recv(tok, px_r);
    assert_eq(p1.rgb, u24:0xAABBCC);

    // Disable -> re-enable BEFORE stale pre-disable AmbRsp returns (tests state.drop_rsp == 1)
    let (tok, req_pre) = recv(tok, amb_req_r);
    let tok = send(tok, cfg_s, DcConfig {
      enable: u1:0, fb_base: u40:0x00_8000_0000, pitch_bytes: u16:2624,
    });
    let tok = send(tok, cfg_s, DcConfig {
      enable: u1:1, fb_base: u40:0x00_8000_0000, pitch_bytes: u16:2624,
    });
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
      write: u1:0, tag: req_pre.tag, rdata: bits[512]:0xDEAD_BEEF, error: u1:0, nocache: u1:1,
    });
    let (tok, req_e) = recv(tok, amb_req_r);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
      write: u1:0, tag: req_e.tag, rdata: bits[512]:0xFFFF_FFFF, error: u1:1, nocache: u1:1,
    });
    let (tok, fpush_e) = recv(tok, fifo_req_r);
    assert_eq(fpush_e.wdata, bits[512]:0); // Black line substituted on error (§5.9)
    assert_eq(fpush_e.clear, u1:0);

    // Disable with fifo_words > 0 -> must emit clear: 1 to flush external FIFO
    let tok = send(tok, cfg_s, DcConfig {
      enable: u1:0, fb_base: u40:0x00_8000_0000, pitch_bytes: u16:2624,
    });
    let (tok, fclear) = recv(tok, fifo_req_r);
    assert_eq(fclear.clear, u1:1);
    send(tok, terminator, true);
  }
}
