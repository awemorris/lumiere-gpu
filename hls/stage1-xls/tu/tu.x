// ATG1 (Lumiere GPU) — Texture Unit (atg_tu)
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import common.gpu_types;
import common.fmt;

// ============================================================================
// Constants
// ============================================================================

pub const TEX_OP_TEXL: u4 = u4:0;                  // Sample at explicit LOD
pub const TEX_OP_TEXF: u4 = u4:1;                  // Integer texel fetch
pub const TEX_OP_TEXQLOD: u4 = u4:2;               // Query LOD / null check
pub const TEX_OP_TEXSZ: u4 = u4:3;                 // Query texture size

const ST_IDLE: u3 = u3:0;                          // Idle state (latches req+desc)
const ST_MUL_REQ: u3 = u3:1;                       // Externalized y*width hw_mul
const ST_MUL_RSP: u3 = u3:2;                       // Wait hw_mul response + size check
const ST_L1_REQ: u3 = u3:3;                        // Lookup 2 KiB L1$ SRAM (lat=2)
const ST_L1_RSP: u3 = u3:4;                        // Wait L1$ response
const ST_AMB_REQ: u3 = u3:5;                       // Issue AMB fetch on miss
const ST_AMB_RSP: u3 = u3:6;                       // Wait AMB response
const ST_ABORT_DRAIN: u3 = u3:7;                   // Drain in-flight external rsp

// ============================================================================
// Structs
// ============================================================================

// Parsed 32-byte Texture Descriptor summary
pub struct TexDesc {
  base_addr: u40,                                  // Base PA
  width: u16,                                      // Width in texels
  height: u16,                                     // Height in texels
  fmt: u8,                                         // GHCI format ID
  is_null: u1,                                     // 1=null / all-zero descriptor
  is_int_fmt: u1,                                  // 1=UINT/SINT format
}

// Externalized 2 KiB L1$ SRAM read/write channel (hw_ram_block latency=2)
pub struct TuCacheReq {
  write: u1,                                       // 1=fill, 0=lookup
  idx: u5,                                         // 32-line 2 KiB cache index
  wdata: bits[512],                                // Fill line
}

// Externalized hw_mul request (y * width or height * width, LAT>=2)
pub struct TuMulReq {
  a: u16,                                          // Operand A
  b: u16,                                          // Operand B
}

// Internal TU state
struct TuState {
  fsm: u3,                                         // FSM state
  req: gpu_types::TexReq,                          // Active texture request
  desc: TexDesc,                                   // Active texture descriptor
  has_req: u1,                                     // 1=req_r latched in ST_IDLE
  has_desc: u1,                                    // 1=desc_r latched in ST_IDLE
  checking_size: u1,                               // 1=mul_req is height*width (>4GiB check)
  texel_pa: u40,                                   // Computed texel PA
  l1_hit_line: bits[512],                          // L1$ line on hit
  l1_valid: u32,                                   // 32-entry L1$ valid bitmap
  l1_tags: u34[32],                                // 32-entry L1$ line tags
  vs_slot_base: u32,                               // STATE[0x200..0x2FF]
  pending_mul: u1,                                 // 1=hw_mul response outstanding
  pending_cache: u1,                               // 1=L1$ SRAM response outstanding
  pending_amb: u1,                                 // 1=AMB response outstanding
}

// ============================================================================
// Functions
// ============================================================================

// Checks for null descriptor (ghci-1.1.md §12.9)
pub fn is_null_desc(desc: TexDesc) -> bool {
  (desc.is_null == u1:1) || (desc.width == u16:0) || (desc.height == u16:0)
}

// Exact > 2^32 byte image check from hw_mul(height, width) product (atg1.md §5.12)
pub fn is_image_oversized(texel_count: u32, fmt_id: u8) -> bool {
  let bpp_log2 = fmt::fmt_bpp_log2(fmt_id);
  let total_bytes = (texel_count as u40) << (bpp_log2 as u6);
  total_bytes > u40:0x01_0000_0000
}

// Null-descriptor response: (0,0,0,1.0f) for texl/texf, 0 for texqlod/texsz (§5.12)
pub fn null_desc_texel(op: u4) -> bits[128] {
  if op == TEX_OP_TEXQLOD || op == TEX_OP_TEXSZ {
    bits[128]:0
  } else {
    bits[128]:0x3F80_0000_0000_0000_0000_0000_0000_0000
  }
}

// Typed OOB texf response: (0u,0u,0u,1u) for int, (0,0,0,1.0f) for float (§5.12)
pub fn typed_oob_texel(is_int: u1) -> bits[128] {
  if is_int == u1:1 {
    bits[128]:0x0000_0001_0000_0000_0000_0000_0000_0000
  } else {
    bits[128]:0x3F80_0000_0000_0000_0000_0000_0000_0000
  }
}

// Exact 0-umul IEEE-754 fp32 conversion for UNORM8 (v / 255.0f via clz + repeating pattern)
pub fn unorm8_to_f32(v: u8) -> u32 {
  if v == u8:0 {
    u32:0x0000_0000
  } else if v == u8:255 {
    u32:0x3F80_0000
  } else {
    let lz = clz(v) as u8;
    let norm = v << (lz as u3);
    let exp = (u8:126 - lz) as u32;
    let m23 = (((norm[0+:u7] as u23) << 16) | ((norm as u23) << 8) | (norm as u23)) + (norm[7+:u1] as u23);
    (exp << 23) | (m23 as u32)
  }
}

// Extracts 32-bit texel word from 512-bit line at byte offset pa[5:0]
pub fn extract_texel_word(line: bits[512], offset: u6) -> u32 {
  let shift = (offset as u9) << 3;
  (line >> shift) as u32
}

// Packs unpacked texel into 128-bit RGBA32F (or raw integer channels for int formats)
pub fn pack_texel_128(fmt_id: u8, is_int: u1, word: u32) -> bits[128] {
  let px = fmt::unpack_rgba8(fmt_id, word);
  if is_int == u1:1 {
    ((px.a as bits[128]) << 96) | ((px.b as bits[128]) << 64) |
    ((px.g as bits[128]) << 32) | (px.r as bits[128])
  } else {
    let is_srgb = (fmt_id == fmt::FMT_R8G8B8A8_SRGB) || (fmt_id == fmt::FMT_B8G8R8A8_SRGB);
    let r8 = if is_srgb && (gpu_types::CFG_FMT_ENABLE_SRGB == u1:1) { fmt::srgb8_to_linear8(px.r) } else { px.r };
    let g8 = if is_srgb && (gpu_types::CFG_FMT_ENABLE_SRGB == u1:1) { fmt::srgb8_to_linear8(px.g) } else { px.g };
    let b8 = if is_srgb && (gpu_types::CFG_FMT_ENABLE_SRGB == u1:1) { fmt::srgb8_to_linear8(px.b) } else { px.b };
    ((unorm8_to_f32(px.a) as bits[128]) << 96) | ((unorm8_to_f32(b8) as bits[128]) << 64) |
    ((unorm8_to_f32(g8) as bits[128]) << 32) | (unorm8_to_f32(r8) as bits[128])
  }
}

// ============================================================================
// Procedures
// ============================================================================

// Top-level Texture Unit proc (HAS_TU=1, TU_NEAREST_ONLY=1, TU_ONE_TAP=1)
pub proc atg_tu_top {
  ctrl_r: chan<gpu_types::StatePipe> in;
  abort_r: chan<bool> in;
  req_r: chan<gpu_types::TexReq> in;
  desc_r: chan<TexDesc> in;
  mul_req_s: chan<TuMulReq> out;
  mul_rsp_r: chan<u32> in;
  cache_req_s: chan<TuCacheReq> out;
  cache_rsp_r: chan<bits[512]> in;
  amb_req_s: chan<gpu_types::AmbReq> out;
  amb_rsp_r: chan<gpu_types::AmbRsp> in;
  rsp_s: chan<gpu_types::TexRsp> out;

  init { zero!<TuState>() }

  config(
    ctrl_r: chan<gpu_types::StatePipe> in,
    abort_r: chan<bool> in,
    req_r: chan<gpu_types::TexReq> in,
    desc_r: chan<TexDesc> in,
    mul_req_s: chan<TuMulReq> out,
    mul_rsp_r: chan<u32> in,
    cache_req_s: chan<TuCacheReq> out,
    cache_rsp_r: chan<bits[512]> in,
    amb_req_s: chan<gpu_types::AmbReq> out,
    amb_rsp_r: chan<gpu_types::AmbRsp> in,
    rsp_s: chan<gpu_types::TexRsp> out,
  ) {
    (ctrl_r, abort_r, req_r, desc_r, mul_req_s, mul_rsp_r, cache_req_s, cache_rsp_r,
     amb_req_s, amb_rsp_r, rsp_s)
  }

  next(state: TuState) {
    let (tok, ctrl, ctrl_v) = recv_non_blocking(join(), ctrl_r, zero!<gpu_types::StatePipe>());
    let (tok, abort, abort_v) = recv_non_blocking(tok, abort_r, false);
    let (tok, mul_res, m_v) = recv_non_blocking(tok, mul_rsp_r, u32:0);
    let (tok, c_line, c_v) = recv_non_blocking(tok, cache_rsp_r, bits[512]:0);
    let (tok, rsp, rsp_v) = recv_non_blocking(tok, amb_rsp_r, zero!<gpu_types::AmbRsp>());
    let next_vs = if ctrl_v && ctrl.we == u1:1 && ctrl.idx[9+:u1] == u1:1 {
      ctrl.wdata
    } else {
      state.vs_slot_base
    };

    let next_pmul = state.pending_mul & (!m_v as u1);
    let next_pcache = state.pending_cache & (!c_v as u1);
    let next_pamb = state.pending_amb & (!rsp_v as u1);
    let any_pending = (next_pmul | next_pcache | next_pamb) == u1:1;

    if (ctrl_v && !ctrl.core_rst_n) || (gpu_types::CFG_HAS_TU == u1:0) {
      TuState { vs_slot_base: next_vs, ..zero!<TuState>() }
    } else if abort_v && abort {
      TuState {
        fsm: if any_pending { ST_ABORT_DRAIN } else { ST_IDLE },
        vs_slot_base: next_vs, l1_valid: state.l1_valid, l1_tags: state.l1_tags,
        pending_mul: next_pmul, pending_cache: next_pcache, pending_amb: next_pamb,
        ..zero!<TuState>()
      }
    } else if state.fsm == ST_ABORT_DRAIN {
      TuState {
        fsm: if any_pending { ST_ABORT_DRAIN } else { ST_IDLE },
        vs_slot_base: next_vs, l1_valid: state.l1_valid, l1_tags: state.l1_tags,
        pending_mul: next_pmul, pending_cache: next_pcache, pending_amb: next_pamb,
        ..zero!<TuState>()
      }
    } else if state.fsm == ST_IDLE {
      let (tok, req, req_v) = if state.has_req == u1:0 {
        recv_non_blocking(tok, req_r, state.req)
      } else {
        (tok, state.req, false)
      };
      let (tok, desc, desc_v) = if state.has_desc == u1:0 {
        recv_non_blocking(tok, desc_r, state.desc)
      } else {
        (tok, state.desc, false)
      };
      let req_ok = (state.has_req == u1:1) || req_v;
      let desc_ok = (state.has_desc == u1:1) || desc_v;
      if req_ok && desc_ok {
        if is_null_desc(desc) {
          send(tok, rsp_s, gpu_types::TexRsp {
            warp: req.warp, rgba: [null_desc_texel(req.op), ...], fault: u1:0,
          });
          TuState { has_req: u1:0, has_desc: u1:0, vs_slot_base: next_vs, ..state }
        } else if req.op == TEX_OP_TEXSZ {
          // texsz writes {height[31:16], width[15:0]} to rd only (ghci-1.1.md:3069)
          let sz = ((desc.height as bits[128]) << 16) | (desc.width as bits[128]);
          send(tok, rsp_s, gpu_types::TexRsp {
            warp: req.warp, rgba: [sz, ...], fault: u1:0,
          });
          TuState { has_req: u1:0, has_desc: u1:0, vs_slot_base: next_vs, ..state }
        } else if req.op == TEX_OP_TEXQLOD {
          send(tok, rsp_s, gpu_types::TexRsp {
            warp: req.warp, rgba: [bits[128]:0, ...], fault: u1:0,
          });
          TuState { has_req: u1:0, has_desc: u1:0, vs_slot_base: next_vs, ..state }
        } else {
          // Check image byte size > 2^32 via externalized hw_mul(height, width)
          TuState {
            fsm: ST_MUL_REQ, req: req, desc: desc,
            has_req: u1:0, has_desc: u1:0, checking_size: u1:1, vs_slot_base: next_vs, ..state
          }
        }
      } else {
        TuState {
          req: req, desc: desc, has_req: req_ok as u1, has_desc: desc_ok as u1,
          vs_slot_base: next_vs, ..state
        }
      }
    } else if state.fsm == ST_MUL_REQ {
      let y_val = state.req.v[0][0+:u16];
      send(tok, mul_req_s, TuMulReq {
        a: if state.checking_size == u1:1 { state.desc.height } else { y_val },
        b: state.desc.width,
      });
      TuState { fsm: ST_MUL_RSP, pending_mul: u1:1, vs_slot_base: next_vs, ..state }
    } else if state.fsm == ST_MUL_RSP {
      if !m_v {
        TuState { vs_slot_base: next_vs, ..state }
      } else if state.checking_size == u1:1 {
        if is_image_oversized(mul_res, state.desc.fmt) {
          send(tok, rsp_s, gpu_types::TexRsp {
            warp: state.req.warp, rgba: [bits[128]:0, ...], fault: u1:1,
          });
          TuState { fsm: ST_IDLE, checking_size: u1:0, pending_mul: u1:0, vs_slot_base: next_vs, ..state }
        } else {
          // Full 32-bit OOB check (prevents silent u16 truncation on >= 65536)
          let oob_u = state.req.u[0] >= (state.desc.width as u32);
          let oob_v = state.req.v[0] >= (state.desc.height as u32);
          if oob_u || oob_v {
            let def = if state.req.op == TEX_OP_TEXF { typed_oob_texel(state.desc.is_int_fmt) } else { bits[128]:0 };
            send(tok, rsp_s, gpu_types::TexRsp {
              warp: state.req.warp, rgba: [def, ...], fault: u1:0,
            });
            TuState { fsm: ST_IDLE, checking_size: u1:0, pending_mul: u1:0, vs_slot_base: next_vs, ..state }
          } else {
            TuState { fsm: ST_MUL_REQ, checking_size: u1:0, pending_mul: u1:0, vs_slot_base: next_vs, ..state }
          }
        }
      } else {
        let idx = mul_res + (state.req.u[0][0+:u16] as u32);
        let bpp_log2 = fmt::fmt_bpp_log2(state.desc.fmt);
        let pa = state.desc.base_addr + ((idx as u40) << (bpp_log2 as u6));
        TuState { fsm: ST_L1_REQ, texel_pa: pa, pending_mul: u1:0, vs_slot_base: next_vs, ..state }
      }
    } else if state.fsm == ST_L1_REQ {
      send(tok, cache_req_s, TuCacheReq {
        write: u1:0, idx: state.texel_pa[6+:u5], wdata: bits[512]:0,
      });
      TuState { fsm: ST_L1_RSP, pending_cache: u1:1, vs_slot_base: next_vs, ..state }
    } else if state.fsm == ST_L1_RSP {
      if !c_v {
        TuState { vs_slot_base: next_vs, ..state }
      } else {
        let cidx = state.texel_pa[6+:u5];
        let tag = gpu_types::pa40_to_line34(state.texel_pa);
        let hit = ((state.l1_valid >> cidx) & u32:1) == u32:1 && (state.l1_tags[cidx] == tag);
        if hit {
          let word = extract_texel_word(c_line, state.texel_pa[0+:u6]);
          let packed = pack_texel_128(state.desc.fmt, state.desc.is_int_fmt, word);
          send(tok, rsp_s, gpu_types::TexRsp {
            warp: state.req.warp, rgba: [packed, ...], fault: u1:0,
          });
          TuState { fsm: ST_IDLE, pending_cache: u1:0, vs_slot_base: next_vs, ..state }
        } else {
          TuState { fsm: ST_AMB_REQ, pending_cache: u1:0, vs_slot_base: next_vs, ..state }
        }
      }
    } else if state.fsm == ST_AMB_REQ {
      send(tok, amb_req_s, gpu_types::AmbReq {
        write: u1:0,
        line: gpu_types::pa40_to_line34(state.texel_pa),
        be: u64:0,
        wdata: bits[512]:0,
        tag: state.req.warp as u8,
        nocache: u1:0,
      });
      TuState { fsm: ST_AMB_RSP, pending_amb: u1:1, vs_slot_base: next_vs, ..state }
    } else {
      // ST_AMB_RSP
      if !rsp_v {
        TuState { vs_slot_base: next_vs, ..state }
      } else {
        let cidx = state.texel_pa[6+:u5];
        let tag = gpu_types::pa40_to_line34(state.texel_pa);
        let (next_valid, next_tags) = if rsp.error == u1:0 {
          send(tok, cache_req_s, TuCacheReq {
            write: u1:1, idx: cidx, wdata: rsp.rdata,
          });
          (state.l1_valid | (u32:1 << cidx), update(state.l1_tags, cidx, tag))
        } else {
          (state.l1_valid, state.l1_tags)
        };
        let word = extract_texel_word(rsp.rdata, state.texel_pa[0+:u6]);
        let packed = pack_texel_128(state.desc.fmt, state.desc.is_int_fmt, word);
        send(tok, rsp_s, gpu_types::TexRsp {
          warp: state.req.warp, rgba: [packed, ...], fault: rsp.error,
        });
        TuState {
          fsm: ST_IDLE, l1_valid: next_valid, l1_tags: next_tags,
          pending_amb: u1:0, vs_slot_base: next_vs, ..state
        }
      }
    }
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_tu_unorm8_oversize_and_null() {
  assert_eq(unorm8_to_f32(u8:0), u32:0x0000_0000);
  assert_eq(unorm8_to_f32(u8:1), u32:0x3B80_8081);   // 1/255 = 0.00392157f
  assert_eq(unorm8_to_f32(u8:128), u32:0x3F00_8081); // 128/255 = 0.5019608f
  assert_eq(unorm8_to_f32(u8:255), u32:0x3F80_0000); // 1.0f
  assert_eq(is_image_oversized(u32:0x4000_0001, fmt::FMT_R8G8B8A8_UNORM), true); // > 4GiB
  assert_eq(is_image_oversized(u32:0x1000_0000, fmt::FMT_R8G8B8A8_UNORM), false); // 1GiB
  assert_eq(null_desc_texel(TEX_OP_TEXL), bits[128]:0x3F80_0000_0000_0000_0000_0000_0000_0000);
  assert_eq(null_desc_texel(TEX_OP_TEXQLOD), bits[128]:0);
}

#[test_proc]
proc test_tu_nominal_l1_hit_oversize_and_skew {
  terminator: chan<bool> out;
  ctrl_s: chan<gpu_types::StatePipe> out;
  abort_s: chan<bool> out;
  req_s: chan<gpu_types::TexReq> out;
  desc_s: chan<TexDesc> out;
  mul_req_r: chan<TuMulReq> in;
  mul_rsp_s: chan<u32> out;
  cache_req_r: chan<TuCacheReq> in;
  cache_rsp_s: chan<bits[512]> out;
  amb_req_r: chan<gpu_types::AmbReq> in;
  amb_rsp_s: chan<gpu_types::AmbRsp> out;
  rsp_r: chan<gpu_types::TexRsp> in;

  init { () }

  config(terminator: chan<bool> out) {
    let (ctrl_s, ctrl_r) = chan<gpu_types::StatePipe>("ctrl");
    let (abort_s, abort_r) = chan<bool>("abort");
    let (req_s, req_r) = chan<gpu_types::TexReq>("req");
    let (desc_s, desc_r) = chan<TexDesc>("desc");
    let (mul_req_s, mul_req_r) = chan<TuMulReq>("mul_req");
    let (mul_rsp_s, mul_rsp_r) = chan<u32>("mul_rsp");
    let (cache_req_s, cache_req_r) = chan<TuCacheReq>("cache_req");
    let (cache_rsp_s, cache_rsp_r) = chan<bits[512]>("cache_rsp");
    let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
    let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
    let (rsp_s, rsp_r) = chan<gpu_types::TexRsp>("rsp");
    spawn atg_tu_top(ctrl_r, abort_r, req_r, desc_r, mul_req_s, mul_rsp_r,
                     cache_req_s, cache_rsp_r, amb_req_s, amb_rsp_r, rsp_s);
    (terminator, ctrl_s, abort_s, req_s, desc_s, mul_req_r, mul_rsp_s,
     cache_req_r, cache_rsp_s, amb_req_r, amb_rsp_s, rsp_r)
  }

  next(state: ()) {
    let desc = TexDesc {
      base_addr: u40:0x00_8000_0000, width: u16:16, height: u16:16,
      fmt: fmt::FMT_R8G8B8A8_UNORM, is_null: u1:0, is_int_fmt: u1:0,
    };
    let req_nom = gpu_types::TexReq {
      warp: u2:0, mask: u32:0xF, set_id: u3:0, idx: u13:0, vs: u1:0,
      u: [u32:2, u32:0, u32:0, u32:0], v: [u32:0, ...], lod: [u32:0, ...], op: TEX_OP_TEXF,
    };

    // 1. Nominal fetch (size mul -> coord mul -> L1 miss -> AMB -> L1 fill)
    let tok = send(join(), req_s, req_nom);
    let tok = send(tok, desc_s, desc);
    let (tok, m0) = recv(tok, mul_req_r);
    let tok = send(tok, mul_rsp_s, (m0.a as u32) * (m0.b as u32));
    let (tok, m1) = recv(tok, mul_req_r);
    let tok = send(tok, mul_rsp_s, (m1.a as u32) * (m1.b as u32));
    let (tok, creq) = recv(tok, cache_req_r);
    assert_eq(creq.write, u1:0);
    let tok = send(tok, cache_rsp_s, bits[512]:0);
    let (tok, areq) = recv(tok, amb_req_r);
    let line = (bits[512]:0xFF00_00FF << 64);
    let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
      write: u1:0, tag: areq.tag, rdata: line, error: u1:0, nocache: u1:0,
    });
    let (tok, cfill) = recv(tok, cache_req_r);
    assert_eq(cfill.write, u1:1);
    let (tok, trsp) = recv(tok, rsp_r);
    assert_eq(trsp.fault, u1:0);
    assert_eq(trsp.rgba[0][0+:u32], u32:0x3F80_0000);

    // 2. Oversized 65535x65535x4B image (> 4GiB) -> fault=1
    let tok = send(tok, req_s, req_nom);
    let tok = send(tok, desc_s, TexDesc { width: u16:65535, height: u16:65535, ..desc });
    let (tok, m_ov) = recv(tok, mul_req_r);
    let tok = send(tok, mul_rsp_s, (m_ov.a as u32) * (m_ov.b as u32));
    let (tok, rsp_ov) = recv(tok, rsp_r);
    assert_eq(rsp_ov.fault, u1:1);

    // 3. Asymmetric TEX_OP_TEXSZ (width=32, height=16) -> {height[31:16], width[15:0]} = 0x0010_0020
    let tok = send(tok, req_s, gpu_types::TexReq { op: TEX_OP_TEXSZ, ..req_nom });
    let tok = send(tok, desc_s, TexDesc { width: u16:32, height: u16:16, ..desc });
    let (tok, rsp_sz) = recv(tok, rsp_r);
    assert_eq(rsp_sz.rgba[0][0+:u32], u32:0x0010_0020);

    // 4. 32-bit OOB texf (u=0x0001_0000 -> must NOT wrap to 0)
    let tok = send(tok, req_s, gpu_types::TexReq { u: [u32:0x0001_0000, u32:0, u32:0, u32:0], ..req_nom });
    let tok = send(tok, desc_s, desc);
    let (tok, m_oob) = recv(tok, mul_req_r);
    let tok = send(tok, mul_rsp_s, (m_oob.a as u32) * (m_oob.b as u32));
    let (tok, rsp_oob) = recv(tok, rsp_r);
    assert_eq(rsp_oob.fault, u1:0);
    assert_eq(rsp_oob.rgba[0], typed_oob_texel(u1:0));
    send(tok, terminator, true);
  }
}
