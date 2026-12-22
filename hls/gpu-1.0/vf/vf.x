// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Vertex Fetch (VF) Model (models rtl/gpu/vf/)

import common.gpu_types;
import common.fp_lib;
import fmt.fmt;

// ============================================================================
// Constants
// ============================================================================

//
// Index Buffer Formats
//

pub const VF_IDX_NONE: u2 = u2:0;              // Non-indexed draw
pub const VF_IDX_U16: u2 = u2:1;               // 16-bit unsigned index buffer
pub const VF_IDX_U32: u2 = u2:2;               // 32-bit unsigned index buffer

//
// Legacy Vertex Attribute Formats (ATTR_DESC[19:16])
//

pub const VF_FMT_R32_SFLOAT: u4 = u4:0;        // 1x FP32 attribute
pub const VF_FMT_R32G32_SFLOAT: u4 = u4:1;     // 2x FP32 attribute
pub const VF_FMT_R32G32B32_SFLOAT: u4 = u4:2;  // 3x FP32 attribute
pub const VF_FMT_R32G32B32A32_SFLOAT: u4 = u4:3; // 4x FP32 attribute
pub const VF_FMT_R8G8B8A8_UNORM: u4 = u4:4;    // 4x UNORM8 attribute
pub const VF_FMT_R8G8B8A8_UINT: u4 = u4:5;     // 4x UINT8 attribute
pub const VF_FMT_R16G16_SFLOAT: u4 = u4:6;     // 2x FP16 attribute
pub const VF_FMT_R16G16B16A16_SFLOAT: u4 = u4:7; // 4x FP16 attribute
pub const VF_FMT_R32_UINT: u4 = u4:8;          // 1x UINT32 attribute
pub const VF_FMT_R32G32_UINT: u4 = u4:9;       // 2x UINT32 attribute

// ============================================================================
// Structs
// ============================================================================

//
// Vertex Fetch Packet & Address Structures
//

// Decoded index entry and primitive restart flag.
pub struct VfIndexItem {
    index: u32,                         // Decoded vertex index
    restart: bool,                      // True if primitive restart sentinel matched
}

// Computed vertex attribute byte address and bounds-check result.
pub struct VfAttrAddr {
    element: u32,                       // Resolved vertex or instance element index
    addr: u32,                          // Computed attribute byte address
    oob: bool,                          // True if attribute access exceeds ATTR_LIMIT
}

// Memory read request emitted by VfFetchProc.
pub struct VfMemReq {
    addr: u32,                          // 32-byte-aligned or attribute byte address
    size: u5,                           // Access size in bytes
}

// Input draw command descriptor for VfFetchProc.
pub struct VfDrawReq {
    first: u32,                         // First vertex or index offset
    count: u32,                         // Number of vertices/indices to fetch
    index_fmt: u2,                      // Index format (VF_IDX_*)
    prim_restart_en: bool,              // Enable primitive restart sentinel check
    index_base: u32,                    // Base byte address of index buffer
    vertex_offset: s32,                 // Signed base vertex offset added to index
    attr_base: u32,                     // Base byte address of vertex attribute buffer
    attr_stride: u32,                   // Attribute byte stride per element
    attr_fmt: u4,                       // Legacy attribute format (VF_FMT_*)
    attr_vk_fmt: u8,                    // GHCI/VkFormat override (0 = use attr_fmt)
    attr_limit_en: bool,                // Enable 48-bit ATTR_LIMIT bounds check
    attr_limit: u31,                    // Attribute buffer byte limit
    attr_size: u5,                      // Attribute element byte size
}

// Output vertex packet emitted by VfFetchProc.
pub struct VfVertexOut {
    vertex_idx: u32,                    // Fetched or sequential vertex index
    data: gpu_types::RgbaF32,           // Unpacked 4x32-bit vertex attribute data
    oob: bool,                          // True if attribute was out-of-bounds
    restart: bool,                      // True if primitive restart was triggered
    last: bool,                         // True on the final vertex of the draw
}

//
// VfFetchProc State Machine Types
//

// FSM state for VfFetchProc.
enum VfFsmState : u3 {
    IDLE = 0,                           // Waiting for VfDrawReq
    FETCH_IDX = 1,                      // Fetching/decoding index entry
    CALC_ATTR = 2,                      // Computing attribute address & OOB check
    FETCH_ATTR = 3,                     // Reading attribute bytes from memory
    EMIT = 4,                           // Emitting VfVertexOut packet
}

// Persistent state for VfFetchProc.
struct VfProcState {
    fsm: VfFsmState,                    // Current FSM state
    draw: VfDrawReq,                    // Active draw command descriptor
    cur_i: u32,                         // Current draw iteration index [0, count)
    cur_idx: u32,                       // Current decoded vertex index
    cur_restart: bool,                  // Latched primitive restart flag
    cur_attr: VfAttrAddr,               // Latched attribute address & OOB flag
    cur_data: gpu_types::RgbaF32,       // Latched unpacked attribute data
}

// ============================================================================
// Functions
// ============================================================================

//
// Index Buffer Decode (atg_vf_index)
//

// Compute byte address of index i in the index buffer.
pub fn vf_index_addr(index_base: u32, first: u32, i: u32, index_fmt: u2) -> u32 {
    let idx_pos = first + i;
    let byte_off = if index_fmt == VF_IDX_U16 { idx_pos << u32:1 } else { idx_pos << u32:2 };
    index_base + byte_off
}

// Decode a 16-bit or 32-bit index from a 256-bit (32-byte) AMB cache line.
pub fn vf_decode_index(
    line_data: uN[256],
    byte_offset: u5,
    index_fmt: u2,
    prim_restart_en: bool,
) -> VfIndexItem {
    if index_fmt == VF_IDX_U16 {
        let shift = ((byte_offset[1:5] as uN[256]) << uN[256]:4);
        let raw16 = ((line_data >> shift) & uN[256]:0xFFFF) as u32;
        let restart = prim_restart_en && (raw16 == u32:0xFFFF);
        VfIndexItem { index: raw16, restart: restart }
    } else {
        let shift = ((byte_offset[2:5] as uN[256]) << uN[256]:5);
        let raw32 = ((line_data >> shift) & uN[256]:0xFFFFFFFF) as u32;
        let restart = prim_restart_en && (raw32 == u32:0xFFFFFFFF);
        VfIndexItem { index: raw32, restart: restart }
    }
}

//
// Vertex Attribute Address & Limit Check (atg_vf_fetch)
//

// Compute element index from vertex_offset (per-vertex) or instance divisor (per-instance).
pub fn vf_calc_element(
    vertex_index: u32,
    vertex_offset: s32,
    instance_id: u32,
    first_instance: u32,
    per_instance: bool,
    divisor: u8,
) -> u32 {
    if !per_instance {
        ((vertex_index as s32) + vertex_offset) as u32
    } else if divisor == u8:0 {
        first_instance
    } else if divisor == u8:1 {
        instance_id
    } else {
        first_instance + ((instance_id - first_instance) / (divisor as u32))
    }
}

// Compute attribute byte address and 48-bit non-wrapping ATTR_LIMIT OOB check.
pub fn vf_calc_attr_addr(
    attr_base: u32,
    stride: u32,
    element: u32,
    attr_size: u5,
    limit_en: bool,
    limit: u31,
) -> VfAttrAddr {
    let offset: uN[48] = (stride as uN[48]) * (element as uN[48]);
    let addr = attr_base + (offset[0:32]);
    let end_off: uN[48] = offset + (attr_size as uN[48]);
    let oob = limit_en && (end_off > (limit as uN[48]));
    VfAttrAddr { element: element, addr: addr, oob: oob }
}

//
// Vertex Attribute Format Unpack (atg_vf_conv)
//

// Return true if legacy ATTR_DESC format code is an integer format.
fn vf_is_int_legacy(attr_fmt: u4) -> bool {
    attr_fmt == VF_FMT_R8G8B8A8_UINT ||
    attr_fmt == VF_FMT_R32_UINT ||
    attr_fmt == VF_FMT_R32G32_UINT
}

// Unpack 128-bit raw attribute bytes into 4x32-bit components (or OOB default).
pub fn vf_unpack_attr(
    raw: uN[128],
    attr_fmt: u4,
    vk_fmt: u8,
    oob: bool,
) -> gpu_types::RgbaF32 {
    if oob {
        let is_int = if vk_fmt != u8:0 {
            vk_fmt == u8:0x05 || vk_fmt == u8:0x12 || vk_fmt == u8:0x13 ||
            vk_fmt == u8:0x1A || vk_fmt == u8:0x1B
        } else {
            vf_is_int_legacy(attr_fmt)
        };
        let one = if is_int { u32:1 } else { u32:0x3F800000 };
        gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: one }
    } else if vk_fmt != u8:0 {
        fmt::fmt_decode_pixel(vk_fmt, raw, false)
    } else {
        let one_f = u32:0x3F800000;
        match attr_fmt {
            VF_FMT_R32_SFLOAT => gpu_types::RgbaF32 {
                r: raw[0:32], g: u32:0, b: u32:0, a: one_f,
            },
            VF_FMT_R32G32_SFLOAT => gpu_types::RgbaF32 {
                r: raw[0:32], g: raw[32:64], b: u32:0, a: one_f,
            },
            VF_FMT_R32G32B32_SFLOAT => gpu_types::RgbaF32 {
                r: raw[0:32], g: raw[32:64], b: raw[64:96], a: one_f,
            },
            VF_FMT_R32G32B32A32_SFLOAT => gpu_types::RgbaF32 {
                r: raw[0:32], g: raw[32:64], b: raw[64:96], a: raw[96:128],
            },
            VF_FMT_R8G8B8A8_UNORM => fmt::fmt_decode_rgba8_unorm(raw[0:32]),
            VF_FMT_R8G8B8A8_UINT => gpu_types::RgbaF32 {
                r: raw[0:8] as u32,
                g: raw[8:16] as u32,
                b: raw[16:24] as u32,
                a: raw[24:32] as u32,
            },
            VF_FMT_R16G16_SFLOAT => gpu_types::RgbaF32 {
                r: fp_lib::fp_h2f(true, raw[0:16]),
                g: fp_lib::fp_h2f(true, raw[16:32]),
                b: u32:0,
                a: one_f,
            },
            VF_FMT_R16G16B16A16_SFLOAT => fmt::fmt_decode_rgba16_sfloat(raw[0:64]),
            VF_FMT_R32_UINT => gpu_types::RgbaF32 {
                r: raw[0:32], g: u32:0, b: u32:0, a: u32:1,
            },
            VF_FMT_R32G32_UINT => gpu_types::RgbaF32 {
                r: raw[0:32], g: raw[32:64], b: u32:0, a: u32:1,
            },
            _ => gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: one_f },
        }
    }
}

//
// State Machine Helpers
//

// Return a zero-initialized VfDrawReq for VfFetchProc reset state.
fn zero_draw_req() -> VfDrawReq {
    VfDrawReq {
        first: u32:0, count: u32:0, index_fmt: u2:0, prim_restart_en: false,
        index_base: u32:0, vertex_offset: s32:0, attr_base: u32:0,
        attr_stride: u32:0, attr_fmt: u4:0, attr_vk_fmt: u8:0,
        attr_limit_en: false, attr_limit: u31:0, attr_size: u5:0,
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// VfFetchProc
//

// Vertex fetch engine proc (fetches indices, checks ATTR_LIMIT, unpacks attributes).
pub proc VfFetchProc {
    draw_req: chan<VfDrawReq> in;
    mem_req: chan<VfMemReq> out;
    mem_rsp: chan<uN[256]> in;
    vtx_out: chan<VfVertexOut> out;

    init {
        VfProcState {
            fsm: VfFsmState::IDLE,
            draw: zero_draw_req(),
            cur_i: u32:0,
            cur_idx: u32:0,
            cur_restart: false,
            cur_attr: VfAttrAddr { element: u32:0, addr: u32:0, oob: false },
            cur_data: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
        }
    }

    config(
        draw_req: chan<VfDrawReq> in,
        mem_req: chan<VfMemReq> out,
        mem_rsp: chan<uN[256]> in,
        vtx_out: chan<VfVertexOut> out,
    ) {
        (draw_req, mem_req, mem_rsp, vtx_out)
    }

    next(state: VfProcState) {
        match state.fsm {
            VfFsmState::IDLE => {
                let (_, req) = recv(join(), draw_req);
                if req.count == u32:0 {
                    state
                } else {
                    VfProcState {
                        fsm: VfFsmState::FETCH_IDX,
                        draw: req,
                        cur_i: u32:0,
                        cur_idx: u32:0,
                        cur_restart: false,
                        cur_attr: state.cur_attr,
                        cur_data: state.cur_data,
                    }
                }
            },
            VfFsmState::FETCH_IDX => {
                if state.draw.index_fmt == VF_IDX_NONE {
                    let idx = state.draw.first + state.cur_i;
                    VfProcState {
                        fsm: VfFsmState::CALC_ATTR,
                        draw: state.draw,
                        cur_i: state.cur_i,
                        cur_idx: idx,
                        cur_restart: false,
                        cur_attr: state.cur_attr,
                        cur_data: state.cur_data,
                    }
                } else {
                    let byte_addr = vf_index_addr(
                        state.draw.index_base, state.draw.first, state.cur_i, state.draw.index_fmt
                    );
                    let line_addr = byte_addr & u32:0xFFFFFFE0;
                    let req_sz = if state.draw.index_fmt == VF_IDX_U16 { u5:2 } else { u5:4 };
                    let tok = send(join(), mem_req, VfMemReq { addr: line_addr, size: req_sz });
                    let (_, line_data) = recv(tok, mem_rsp);
                    let item = vf_decode_index(
                        line_data, byte_addr[0:5], state.draw.index_fmt, state.draw.prim_restart_en
                    );
                    let next_fsm = if item.restart { VfFsmState::EMIT } else { VfFsmState::CALC_ATTR };
                    VfProcState {
                        fsm: next_fsm,
                        draw: state.draw,
                        cur_i: state.cur_i,
                        cur_idx: item.index,
                        cur_restart: item.restart,
                        cur_attr: state.cur_attr,
                        cur_data: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
                    }
                }
            },
            VfFsmState::CALC_ATTR => {
                let elem = vf_calc_element(
                    state.cur_idx, state.draw.vertex_offset, u32:0, u32:0, false, u8:0
                );
                let attr_addr = vf_calc_attr_addr(
                    state.draw.attr_base, state.draw.attr_stride, elem,
                    state.draw.attr_size, state.draw.attr_limit_en, state.draw.attr_limit
                );
                if attr_addr.oob {
                    let unpacked = vf_unpack_attr(
                        uN[128]:0, state.draw.attr_fmt, state.draw.attr_vk_fmt, true
                    );
                    VfProcState {
                        fsm: VfFsmState::EMIT,
                        draw: state.draw,
                        cur_i: state.cur_i,
                        cur_idx: state.cur_idx,
                        cur_restart: false,
                        cur_attr: attr_addr,
                        cur_data: unpacked,
                    }
                } else {
                    VfProcState {
                        fsm: VfFsmState::FETCH_ATTR,
                        draw: state.draw,
                        cur_i: state.cur_i,
                        cur_idx: state.cur_idx,
                        cur_restart: false,
                        cur_attr: attr_addr,
                        cur_data: state.cur_data,
                    }
                }
            },
            VfFsmState::FETCH_ATTR => {
                let tok = send(
                    join(), mem_req,
                    VfMemReq { addr: state.cur_attr.addr, size: state.draw.attr_size }
                );
                let (_, line_data) = recv(tok, mem_rsp);
                let raw = line_data[0:128];
                let unpacked = vf_unpack_attr(
                    raw, state.draw.attr_fmt, state.draw.attr_vk_fmt, false
                );
                VfProcState {
                    fsm: VfFsmState::EMIT,
                    draw: state.draw,
                    cur_i: state.cur_i,
                    cur_idx: state.cur_idx,
                    cur_restart: false,
                    cur_attr: state.cur_attr,
                    cur_data: unpacked,
                }
            },
            VfFsmState::EMIT => {
                let is_last = (state.cur_i + u32:1) == state.draw.count;
                let out_pkt = VfVertexOut {
                    vertex_idx: state.cur_idx,
                    data: state.cur_data,
                    oob: state.cur_attr.oob,
                    restart: state.cur_restart,
                    last: is_last,
                };
                send(join(), vtx_out, out_pkt);
                if is_last {
                    VfProcState {
                        fsm: VfFsmState::IDLE,
                        draw: state.draw,
                        cur_i: u32:0,
                        cur_idx: u32:0,
                        cur_restart: false,
                        cur_attr: state.cur_attr,
                        cur_data: state.cur_data,
                    }
                } else {
                    VfProcState {
                        fsm: VfFsmState::FETCH_IDX,
                        draw: state.draw,
                        cur_i: state.cur_i + u32:1,
                        cur_idx: u32:0,
                        cur_restart: false,
                        cur_attr: state.cur_attr,
                        cur_data: state.cur_data,
                    }
                }
            },
            _ => state,
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_vf_index_decode_and_restart() {
    // 16-bit indices at bytes 0..5: [0x0003, 0xFFFF, 0x0007]
    let line: uN[256] = (uN[256]:0x0007 << uN[256]:32) | (uN[256]:0xFFFF << uN[256]:16) | uN[256]:0x0003;
    let i0 = vf_decode_index(line, u5:0, VF_IDX_U16, true);
    assert_eq(i0.index, u32:3);
    assert_eq(i0.restart, false);

    let i1 = vf_decode_index(line, u5:2, VF_IDX_U16, true);
    assert_eq(i1.index, u32:0xFFFF);
    assert_eq(i1.restart, true);

    let i1_no_rst = vf_decode_index(line, u5:2, VF_IDX_U16, false);
    assert_eq(i1_no_rst.restart, false);

    // 32-bit indices: [0x12345678, 0xFFFFFFFF]
    let line32: uN[256] = (uN[256]:0xFFFFFFFF << uN[256]:32) | uN[256]:0x12345678;
    let j0 = vf_decode_index(line32, u5:0, VF_IDX_U32, true);
    assert_eq(j0.index, u32:0x12345678);
    assert_eq(j0.restart, false);
    let j1 = vf_decode_index(line32, u5:4, VF_IDX_U32, true);
    assert_eq(j1.index, u32:0xFFFFFFFF);
    assert_eq(j1.restart, true);
}

#[test]
fn test_vf_addr_and_limit() {
    // Per-vertex with negative vertex_offset
    let elem = vf_calc_element(u32:10, s32:-3, u32:0, u32:0, false, u8:0);
    assert_eq(elem, u32:7);

    // Per-instance with divisor = 0, 1, 3
    assert_eq(vf_calc_element(u32:0, s32:0, u32:5, u32:2, true, u8:0), u32:2);
    assert_eq(vf_calc_element(u32:0, s32:0, u32:5, u32:2, true, u8:1), u32:5);
    assert_eq(vf_calc_element(u32:0, s32:0, u32:8, u32:2, true, u8:3), u32:4); // 2 + (8-2)/3 = 4

    // ATTR_LIMIT boundary check (strict >)
    let a_ok = vf_calc_attr_addr(u32:0x1000, u32:16, u32:3, u5:12, true, u31:60); // 48 + 12 = 60 <= 60
    assert_eq(a_ok.addr, u32:0x1030);
    assert_eq(a_ok.oob, false);

    let a_oob = vf_calc_attr_addr(u32:0x1000, u32:16, u32:3, u5:12, true, u31:59); // 48 + 12 = 60 > 59
    assert_eq(a_oob.oob, true);
}

#[test]
fn test_vf_unpack_attr() {
    // Legacy R32G32_SFLOAT
    let raw_f2: uN[128] = (uN[128]:0x40000000 << uN[128]:32) | uN[128]:0x3F800000;
    let v_f2 = vf_unpack_attr(raw_f2, VF_FMT_R32G32_SFLOAT, u8:0, false);
    assert_eq(v_f2.r, u32:0x3F800000);
    assert_eq(v_f2.g, u32:0x40000000);
    assert_eq(v_f2.b, u32:0);
    assert_eq(v_f2.a, u32:0x3F800000);

    // OOB fills (0, 0, 0, 1.0) or (0, 0, 0, 1) for UINT
    let v_oob_f = vf_unpack_attr(raw_f2, VF_FMT_R32G32_SFLOAT, u8:0, true);
    assert_eq(v_oob_f.a, u32:0x3F800000);
    let v_oob_u = vf_unpack_attr(raw_f2, VF_FMT_R8G8B8A8_UINT, u8:0, true);
    assert_eq(v_oob_u.a, u32:1);

    // VkFormat path: R8G8B8A8_UNORM
    let raw_rgba8: uN[128] = uN[128]:0xFF0000FF;
    let v_vk = vf_unpack_attr(raw_rgba8, u4:0, gpu_types::GHCI_FMT_R8G8B8A8_UNORM, false);
    assert_eq(v_vk.r, u32:0x3F800000);
    assert_eq(v_vk.a, u32:0x3F800000);
}

#[test_proc]
proc test_vf_fetch_proc {
    terminator: chan<bool> out;
    draw_req_s: chan<VfDrawReq> out;
    mem_req_r: chan<VfMemReq> in;
    mem_rsp_s: chan<uN[256]> out;
    vtx_out_r: chan<VfVertexOut> in;

    init { () }

    config(terminator: chan<bool> out) {
        let (draw_req_s, draw_req_r) = chan<VfDrawReq>("draw_req");
        let (mem_req_s, mem_req_r) = chan<VfMemReq>("mem_req");
        let (mem_rsp_s, mem_rsp_r) = chan<uN[256]>("mem_rsp");
        let (vtx_out_s, vtx_out_r) = chan<VfVertexOut>("vtx_out");
        spawn VfFetchProc(draw_req_r, mem_req_s, mem_rsp_r, vtx_out_s);
        (terminator, draw_req_s, mem_req_r, mem_rsp_s, vtx_out_r)
    }

    next(state: ()) {
        // Indexed u16 draw with 3 entries: [2, 0xFFFF (restart), 5], limit_en on idx 5 -> OOB
        let req = VfDrawReq {
            first: u32:0,
            count: u32:3,
            index_fmt: VF_IDX_U16,
            prim_restart_en: true,
            index_base: u32:0x2000,
            vertex_offset: s32:0,
            attr_base: u32:0x4000,
            attr_stride: u32:16,
            attr_fmt: VF_FMT_R32_SFLOAT,
            attr_vk_fmt: u8:0,
            attr_limit_en: true,
            attr_limit: u31:48, // idx 2 -> 32+4=36 <= 48 (OK); idx 5 -> 80+4=84 > 48 (OOB)
            attr_size: u5:4,
        };
        let tok = send(join(), draw_req_s, req);

        let idx_line: uN[256] =
            (uN[256]:0x0005 << uN[256]:32) | (uN[256]:0xFFFF << uN[256]:16) | uN[256]:0x0002;

        // Vertex 0: index 2
        let (tok, mreq0) = recv(tok, mem_req_r);
        assert_eq(mreq0.addr, u32:0x2000);
        let tok = send(tok, mem_rsp_s, idx_line);
        let (tok, mreq1) = recv(tok, mem_req_r);
        assert_eq(mreq1.addr, u32:0x4020);
        let tok = send(tok, mem_rsp_s, uN[256]:0x3F800000);
        let (tok, v0) = recv(tok, vtx_out_r);
        assert_eq(v0.vertex_idx, u32:2);
        assert_eq(v0.data.r, u32:0x3F800000);
        assert_eq(v0.oob, false);
        assert_eq(v0.restart, false);
        assert_eq(v0.last, false);

        // Vertex 1: restart (0xFFFF)
        let (tok, mreq2) = recv(tok, mem_req_r);
        assert_eq(mreq2.addr, u32:0x2000);
        let tok = send(tok, mem_rsp_s, idx_line);
        let (tok, v1) = recv(tok, vtx_out_r);
        assert_eq(v1.restart, true);
        assert_eq(v1.last, false);

        // Vertex 2: index 5 -> OOB (no attr mem_req)
        let (tok, mreq3) = recv(tok, mem_req_r);
        assert_eq(mreq3.addr, u32:0x2000);
        let tok = send(tok, mem_rsp_s, idx_line);
        let (tok, v2) = recv(tok, vtx_out_r);
        assert_eq(v2.vertex_idx, u32:5);
        assert_eq(v2.oob, true);
        assert_eq(v2.data.a, u32:0x3F800000);
        assert_eq(v2.last, true);

        send(tok, terminator, true);
    }
}
