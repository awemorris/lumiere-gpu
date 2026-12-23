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

//
// Primitive Topologies (GHCI 1.1 EDS 1/2, CMD_SET_DYNAMIC_STATE 0x12)
//

pub const VF_TOPO_POINT: u3 = u3:0;             // Point list
pub const VF_TOPO_LINE: u3 = u3:1;              // Line list
pub const VF_TOPO_LINE_STRIP: u3 = u3:2;        // Line strip
pub const VF_TOPO_TRIANGLE: u3 = u3:3;          // Triangle list
pub const VF_TOPO_TRIANGLE_STRIP: u3 = u3:4;    // Triangle strip
pub const VF_TOPO_PATCH_LIST: u3 = u3:7;        // Tessellation patch list

pub const VF_ADJ_NONE: u4 = u4:0;               // No adjacency
pub const VF_ADJ_LINES: u4 = u4:6;              // Lines with adjacency
pub const VF_ADJ_LINE_STRIP: u4 = u4:7;         // Line strip with adjacency
pub const VF_ADJ_TRIANGLES: u4 = u4:8;          // Triangles with adjacency
pub const VF_ADJ_TRIANGLE_STRIP: u4 = u4:9;     // Triangle strip with adjacency

pub const VF_STRIDE_FROM_PSO: u32 = u32:0xFFFFFFFF; // Use static PSO stride (bindings 0..3)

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
    addr: u64,                          // Computed 64-bit attribute byte address
    oob: bool,                          // True if attribute access exceeds ATTR_LIMIT
}

// Memory read request emitted by VfFetchProc.
pub struct VfMemReq {
    addr: u64,                          // 32-byte-aligned or attribute byte address
    size: u5,                           // Access size in bytes
}

// Input draw command descriptor for VfFetchProc.
pub struct VfDrawReq {
    first: u32,                         // First vertex or index offset
    count: u32,                         // Number of vertices/indices to fetch
    index_fmt: u2,                      // Index format (VF_IDX_*)
    prim_restart_en: bool,              // Enable primitive restart sentinel check
    index_base: u64,                    // 64-bit base byte address of index buffer
    vertex_offset: s32,                 // Signed base vertex offset added to index
    attr_base: u64,                     // 64-bit base byte address of vertex attribute buffer
    attr_stride: u32,                   // Attribute byte stride per element
    attr_fmt: u4,                       // Legacy attribute format (VF_FMT_*)
    attr_vk_fmt: u8,                    // GHCI/VkFormat override (0 = use attr_fmt)
    attr_limit_en: bool,                // Enable 48-bit ATTR_LIMIT bounds check
    attr_limit: u31,                    // Attribute buffer byte limit
    attr_size: u5,                      // Attribute element byte size
    per_instance: bool,                 // Per-instance attribute stepping
    instance_id: u32,                   // Current instance ID
    first_instance: u32,                // First instance offset
    divisor: u8,                        // Instance divisor (0, 1, or >1 via am_div)
    binding: u4,                        // Vertex attribute binding slot
    chk: bool,                          // Session protection check enable
    slot: u6,                           // Protection slot index
    session: u4,                        // Hardware session ID
}

// Output vertex packet emitted by VfFetchProc.
pub struct VfVertexOut {
    vertex_idx: u32,                    // Fetched or sequential vertex index
    data: gpu_types::RgbaF32,           // Unpacked 4x32-bit vertex attribute data
    oob: bool,                          // True if attribute was out-of-bounds (0-filled)
    restart: bool,                      // True if primitive restart was triggered
    fault: bool,                        // True if AmbRsp.error occurred during fetch
    fault_kind: u4,                     // GHCI_FAULT_KIND_* (0=NONE, 5=AXI_ERROR)
    last: bool,                         // True on the final vertex of the draw
}

// Externalized integer divider request (am_div) for per-instance divisor.
pub struct VfDivReq {
    dividend: u32,                      // instance_id - first_instance
    divisor: u8,                        // Instance step divisor (> 1)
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

//
// GHCI 1.1 Extended Dynamic State (EDS 1/2) for VF (0x12, 0x15)
//

// Dynamic vertex stride and primitive assembly overrides for VF.
pub struct VfDynamicState {
    vertex_strides: u32[16],            // Dynamic vertex buffer strides [0..15]
    stride_override: bool[16],          // Per-binding dynamic stride override enable
    topology: u3,                       // Dynamic non-adjacency topology (VF_TOPO_*)
    adj_topology: u4,                   // Dynamic GS adjacency topology (VF_ADJ_*)
    topo_override: bool,                // Dynamic topology override enable
    prim_restart_en: bool,              // Dynamic primitive restart enable
    prim_restart_override: bool,        // Dynamic primitive restart override enable
}

// Persistent state for VfFetchProc.
struct VfProcState {
    fsm: VfFsmState,                    // Current FSM state
    draw: VfDrawReq,                    // Active draw command descriptor
    dyn_state: VfDynamicState,          // Active GHCI 1.1 dynamic state overrides
    cur_i: u32,                         // Current draw iteration index [0, count)
    cur_idx: u32,                       // Current decoded vertex index
    cur_restart: bool,                  // Latched primitive restart flag
    cur_fault: bool,                    // Latched AmbRsp.error flag
    cur_fault_kind: u4,                 // GHCI_FAULT_KIND_* for cur_i
    cur_attr: VfAttrAddr,               // Latched attribute address & OOB flag
    cur_data: gpu_types::RgbaF32,       // Latched unpacked attribute data
}

// ============================================================================
// Functions
// ============================================================================

//
// Index Buffer Decode (atg_vf_index)
//

// Compute 64-bit byte address of index i in the index buffer.
pub fn vf_index_addr(index_base: u64, first: u32, i: u32, index_fmt: u2) -> u64 {
    let idx_pos = (first as u64) + (i as u64);
    let byte_off = if index_fmt == VF_IDX_U16 { idx_pos << u64:1 } else { idx_pos << u64:2 };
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

// Compute element index from vertex_offset (per-vertex) or externalized div_q (per-instance).
pub fn vf_calc_element(
    vertex_index: u32,
    vertex_offset: s32,
    instance_id: u32,
    first_instance: u32,
    per_instance: bool,
    divisor: u8,
    div_q: u32,
) -> u32 {
    if !per_instance {
        ((vertex_index as s32) + vertex_offset) as u32
    } else if divisor == u8:0 {
        first_instance
    } else if divisor == u8:1 {
        instance_id
    } else {
        first_instance + div_q
    }
}

// Compute 64-bit attribute byte address and 48-bit non-wrapping ATTR_LIMIT OOB check.
pub fn vf_calc_attr_addr(
    attr_base: u64,
    stride: u32,
    element: u32,
    attr_size: u5,
    limit_en: bool,
    limit: u31,
) -> VfAttrAddr {
    let offset: uN[48] = (stride as uN[48]) * (element as uN[48]);
    let addr = attr_base + (offset as u64);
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

// Return true if GHCI format ID is an integer vertex attribute format.
pub fn vf_is_int_vk_fmt(vk_fmt: u8) -> bool {
    (vk_fmt == gpu_types::GHCI_FMT_A2B10G10R10_UINT_P32) ||
    (vk_fmt == gpu_types::GHCI_FMT_R8_UINT) || (vk_fmt == gpu_types::GHCI_FMT_R8_SINT) ||
    (vk_fmt == gpu_types::GHCI_FMT_R8G8_UINT) || (vk_fmt == gpu_types::GHCI_FMT_R8G8_SINT) ||
    (vk_fmt == gpu_types::GHCI_FMT_R8G8B8A8_UINT) || (vk_fmt == gpu_types::GHCI_FMT_R8G8B8A8_SINT) ||
    (vk_fmt == gpu_types::GHCI_FMT_R16_UINT) || (vk_fmt == gpu_types::GHCI_FMT_R16_SINT) ||
    (vk_fmt == gpu_types::GHCI_FMT_R16G16_UINT) || (vk_fmt == gpu_types::GHCI_FMT_R16G16_SINT) ||
    (vk_fmt == gpu_types::GHCI_FMT_R16G16B16A16_UINT) || (vk_fmt == gpu_types::GHCI_FMT_R16G16B16A16_SINT) ||
    (vk_fmt == gpu_types::GHCI_FMT_R32_UINT) || (vk_fmt == gpu_types::GHCI_FMT_R32_SINT) ||
    (vk_fmt == gpu_types::GHCI_FMT_R32G32_UINT) || (vk_fmt == gpu_types::GHCI_FMT_R32G32_SINT) ||
    (vk_fmt == gpu_types::GHCI_FMT_R32G32B32_UINT) || (vk_fmt == gpu_types::GHCI_FMT_R32G32B32_SINT) ||
    (vk_fmt == gpu_types::GHCI_FMT_R32G32B32A32_UINT) || (vk_fmt == gpu_types::GHCI_FMT_R32G32B32A32_SINT)
}

// Unpack 128-bit raw attribute bytes into 4x32-bit components (OOB returns 0-filled data per §7.3 0x21).
pub fn vf_unpack_attr(
    raw: uN[128],
    attr_fmt: u4,
    vk_fmt: u8,
    oob: bool,
) -> gpu_types::RgbaF32 {
    if oob {
        gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 }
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
        index_base: u64:0, vertex_offset: s32:0, attr_base: u64:0,
        attr_stride: u32:0, attr_fmt: u4:0, attr_vk_fmt: u8:0,
        attr_limit_en: false, attr_limit: u31:0, attr_size: u5:0,
        per_instance: false, instance_id: u32:0, first_instance: u32:0,
        divisor: u8:0, binding: u4:0, chk: false, slot: u6:0, session: u4:0,
    }
}

//
// GHCI 1.1 Dynamic Stride (0x15) & Primitive Topology / Restart (0x12)
//

// Return default-initialized VfDynamicState with all overrides disabled.
pub fn vf_init_dynamic_state() -> VfDynamicState {
    VfDynamicState {
        vertex_strides: u32[16]:[u32:0, ...],
        stride_override: bool[16]:[false, ...],
        topology: VF_TOPO_TRIANGLE,
        adj_topology: VF_ADJ_NONE,
        topo_override: false,
        prim_restart_en: false,
        prim_restart_override: false,
    }
}

// Apply CMD_SET_DYNAMIC_STATE 0x15 (VERTEX_STRIDE, stride_bytes 0..4095) with explicit EDS gate.
pub fn vf_apply_dyn_vertex_stride_cfg(
    st: VfDynamicState,
    binding: u4,
    stride_bytes: u32,
    enable_eds: bool,
) -> (VfDynamicState, u4) {
    if !enable_eds {
        (st, gpu_types::GHCI_FAULT_KIND_KICK_ABSENT)
    } else if stride_bytes > u32:4095 {
        (st, gpu_types::GHCI_FAULT_KIND_INVALID_OP)
    } else {
        let next_str = update(st.vertex_strides, binding, stride_bytes);
        let next_ovr = update(st.stride_override, binding, true);
        (
            VfDynamicState { vertex_strides: next_str, stride_override: next_ovr, ..st },
            gpu_types::GHCI_FAULT_KIND_NONE,
        )
    }
}

// Apply CMD_SET_DYNAMIC_STATE 0x15 (VERTEX_STRIDE) or 0xFFFFFFFF PSO fallback.
pub fn vf_apply_dyn_vertex_stride(
    st: VfDynamicState,
    binding: u4,
    stride_bytes: u32,
) -> (VfDynamicState, u4) {
    vf_apply_dyn_vertex_stride_cfg(st, binding, stride_bytes, gpu_types::CFG_ENABLE_EDS)
}

// Apply CMD_SET_DYNAMIC_STATE 0x12 (PRIMITIVE_EXT) with explicit EDS enable gate.
pub fn vf_apply_dyn_primitive_ext_cfg(
    st: VfDynamicState,
    update_mask: u2,
    values: u32,
    enable_eds: bool,
) -> VfDynamicState {
    if !enable_eds {
        st
    } else {
        let upd_topo = update_mask[0:1] == u1:1;
        let upd_restart = update_mask[1:2] == u1:1;
        VfDynamicState {
            topology: if upd_topo { values[0:3] } else { st.topology },
            adj_topology: if upd_topo { values[4:8] } else { st.adj_topology },
            topo_override: if upd_topo { true } else { st.topo_override },
            prim_restart_en: if upd_restart { values[3:4] == u1:1 } else { st.prim_restart_en },
            prim_restart_override: if upd_restart { true } else { st.prim_restart_override },
            ..st
        }
    }
}

// Apply CMD_SET_DYNAMIC_STATE 0x12 (PRIMITIVE_EXT) topology and primitive_restart_enable.
pub fn vf_apply_dyn_primitive_ext(
    st: VfDynamicState,
    update_mask: u2,
    values: u32,
) -> VfDynamicState {
    vf_apply_dyn_primitive_ext_cfg(st, update_mask, values, gpu_types::CFG_ENABLE_EDS)
}

// Resolve effective vertex stride with explicit EDS enable gate.
pub fn vf_resolve_attr_stride_cfg(
    pso_stride: u32,
    st: VfDynamicState,
    binding: u4,
    enable_eds: bool,
) -> u32 {
    if enable_eds && st.stride_override[binding] { st.vertex_strides[binding] } else { pso_stride }
}

// Resolve effective vertex stride from dynamic state or PSO static stride.
pub fn vf_resolve_attr_stride(pso_stride: u32, st: VfDynamicState, binding: u4) -> u32 {
    vf_resolve_attr_stride_cfg(pso_stride, st, binding, gpu_types::CFG_ENABLE_EDS)
}

// Resolve effective primitive_restart_enable with explicit EDS enable gate.
pub fn vf_resolve_prim_restart_cfg(
    pso_restart: bool,
    st: VfDynamicState,
    enable_eds: bool,
) -> bool {
    if enable_eds && st.prim_restart_override { st.prim_restart_en } else { pso_restart }
}

// Resolve effective primitive_restart_enable from dynamic state or PSO.
pub fn vf_resolve_prim_restart(pso_restart: bool, st: VfDynamicState) -> bool {
    vf_resolve_prim_restart_cfg(pso_restart, st, gpu_types::CFG_ENABLE_EDS)
}

// Resolve effective (topology, adj_topology) with explicit EDS enable gate.
pub fn vf_resolve_topology_cfg(
    pso_topo: u3,
    pso_adj: u4,
    st: VfDynamicState,
    enable_eds: bool,
) -> (u3, u4) {
    if enable_eds && st.topo_override { (st.topology, st.adj_topology) } else { (pso_topo, pso_adj) }
}

// Resolve effective (topology, adj_topology) from dynamic state or PSO.
pub fn vf_resolve_topology(pso_topo: u3, pso_adj: u4, st: VfDynamicState) -> (u3, u4) {
    vf_resolve_topology_cfg(pso_topo, pso_adj, st, gpu_types::CFG_ENABLE_EDS)
}

// Pack 8x u32 AMB rdata words into a 256-bit line (word 0 at LSB).
fn vf_rdata_to_u256(w: u32[8]) -> uN[256] {
    ((w[7] as uN[256]) << uN[256]:224) | ((w[6] as uN[256]) << uN[256]:192) |
    ((w[5] as uN[256]) << uN[256]:160) | ((w[4] as uN[256]) << uN[256]:128) |
    ((w[3] as uN[256]) << uN[256]:96) | ((w[2] as uN[256]) << uN[256]:64) |
    ((w[1] as uN[256]) << uN[256]:32) | (w[0] as uN[256])
}

// ============================================================================
// Procedures
// ============================================================================

//
// VfFetchProc
//

// Vertex fetch engine proc over AMBA NoC (AmbReq/AmbRsp) with external am_div and EDS support.
pub proc VfFetchProc {
    draw_req: chan<VfDrawReq> in;
    dyn_in: chan<VfDynamicState> in;
    amb_req_s: chan<gpu_types::AmbReq> out;
    amb_rsp_r: chan<gpu_types::AmbRsp> in;
    div_req_s: chan<VfDivReq> out;
    div_rsp_r: chan<u32> in;
    vtx_out: chan<VfVertexOut> out;

    init {
        VfProcState {
            fsm: VfFsmState::IDLE,
            draw: zero_draw_req(),
            dyn_state: vf_init_dynamic_state(),
            cur_i: u32:0,
            cur_idx: u32:0,
            cur_restart: false,
            cur_fault: false,
            cur_fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
            cur_attr: VfAttrAddr { element: u32:0, addr: u64:0, oob: false },
            cur_data: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
        }
    }

    config(
        draw_req: chan<VfDrawReq> in,
        dyn_in: chan<VfDynamicState> in,
        amb_req_s: chan<gpu_types::AmbReq> out,
        amb_rsp_r: chan<gpu_types::AmbRsp> in,
        div_req_s: chan<VfDivReq> out,
        div_rsp_r: chan<u32> in,
        vtx_out: chan<VfVertexOut> out,
    ) {
        (draw_req, dyn_in, amb_req_s, amb_rsp_r, div_req_s, div_rsp_r, vtx_out)
    }

    next(state: VfProcState) {
        match state.fsm {
            VfFsmState::IDLE => {
                let (_, dyn_upd, dyn_v) = recv_non_blocking(join(), dyn_in, state.dyn_state);
                let next_dyn = if dyn_v && gpu_types::CFG_ENABLE_EDS { dyn_upd } else { state.dyn_state };
                let (_, req) = recv(join(), draw_req);
                if req.count == u32:0 {
                    VfProcState { dyn_state: next_dyn, ..state }
                } else if !gpu_types::CFG_HAS_VF {
                    VfProcState {
                        fsm: VfFsmState::EMIT,
                        draw: req,
                        dyn_state: next_dyn,
                        cur_i: u32:0,
                        cur_idx: u32:0,
                        cur_restart: false,
                        cur_fault: true,
                        cur_fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT,
                        cur_attr: VfAttrAddr { element: u32:0, addr: u64:0, oob: false },
                        cur_data: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
                    }
                } else {
                    let eff_stride = if gpu_types::CFG_ENABLE_EDS {
                        vf_resolve_attr_stride(req.attr_stride, next_dyn, req.binding)
                    } else {
                        req.attr_stride
                    };
                    let eff_restart = if gpu_types::CFG_ENABLE_EDS {
                        vf_resolve_prim_restart(req.prim_restart_en, next_dyn)
                    } else {
                        req.prim_restart_en
                    };
                    let eff_req = VfDrawReq {
                        attr_stride: eff_stride,
                        prim_restart_en: eff_restart,
                        ..req
                    };
                    VfProcState {
                        fsm: VfFsmState::FETCH_IDX,
                        draw: eff_req,
                        dyn_state: next_dyn,
                        cur_i: u32:0,
                        cur_idx: u32:0,
                        cur_restart: false,
                        cur_fault: false,
                        cur_fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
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
                        cur_idx: idx,
                        cur_restart: false,
                        cur_fault: false,
                        cur_fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
                        ..state
                    }
                } else {
                    let byte_addr = vf_index_addr(
                        state.draw.index_base, state.draw.first, state.cur_i, state.draw.index_fmt
                    );
                    let mreq = gpu_types::AmbReq {
                        write: false,
                        line: gpu_types::amb_addr_to_line(byte_addr),
                        be: u32:0xFFFF_FFFF,
                        wdata: u32[8]:[u32:0, ...],
                        tag: state.cur_i[0:8],
                        chk: state.draw.chk, tbl: false, slot: state.draw.slot, session: state.draw.session,
                        exec_type: gpu_types::AMB_EXEC_READ,
                    };
                    let tok = send(join(), amb_req_s, mreq);
                    let (_, mrsp) = recv(tok, amb_rsp_r);
                    if mrsp.error {
                        VfProcState {
                            fsm: VfFsmState::EMIT,
                            cur_idx: u32:0,
                            cur_restart: false,
                            cur_fault: true,
                            cur_fault_kind: gpu_types::GHCI_FAULT_KIND_AXI_ERROR,
                            cur_attr: VfAttrAddr { element: u32:0, addr: u64:0, oob: false },
                            cur_data: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
                            ..state
                        }
                    } else {
                        let line_data = vf_rdata_to_u256(mrsp.rdata);
                        let item = vf_decode_index(
                            line_data, byte_addr[0:5], state.draw.index_fmt, state.draw.prim_restart_en
                        );
                        let next_fsm = if item.restart { VfFsmState::EMIT } else { VfFsmState::CALC_ATTR };
                        VfProcState {
                            fsm: next_fsm,
                            cur_idx: item.index,
                            cur_restart: item.restart,
                            cur_fault: false,
                            cur_fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
                            cur_attr: if item.restart {
                                VfAttrAddr { element: u32:0, addr: u64:0, oob: false }
                            } else {
                                state.cur_attr
                            },
                            cur_data: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
                            ..state
                        }
                    }
                }
            },
            VfFsmState::CALC_ATTR => {
                let div_q = if state.draw.per_instance && (state.draw.divisor > u8:1) {
                    let dividend = if state.draw.instance_id >= state.draw.first_instance {
                        state.draw.instance_id - state.draw.first_instance
                    } else {
                        u32:0
                    };
                    let tok = send(join(), div_req_s, VfDivReq {
                        dividend: dividend, divisor: state.draw.divisor,
                    });
                    let (_, q) = recv(tok, div_rsp_r);
                    q
                } else {
                    u32:0
                };
                let elem = vf_calc_element(
                    state.cur_idx, state.draw.vertex_offset,
                    state.draw.instance_id, state.draw.first_instance,
                    state.draw.per_instance, state.draw.divisor, div_q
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
                        cur_restart: false,
                        cur_fault: false,
                        cur_fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
                        cur_attr: attr_addr,
                        cur_data: unpacked,
                        ..state
                    }
                } else {
                    VfProcState {
                        fsm: VfFsmState::FETCH_ATTR,
                        cur_restart: false,
                        cur_fault: false,
                        cur_fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
                        cur_attr: attr_addr,
                        ..state
                    }
                }
            },
            VfFsmState::FETCH_ATTR => {
                let line0_idx = gpu_types::amb_addr_to_line(state.cur_attr.addr);
                let mreq0 = gpu_types::AmbReq {
                    write: false,
                    line: line0_idx,
                    be: u32:0xFFFF_FFFF,
                    wdata: u32[8]:[u32:0, ...],
                    tag: state.cur_i[0:8],
                    chk: state.draw.chk, tbl: false, slot: state.draw.slot, session: state.draw.session,
                    exec_type: gpu_types::AMB_EXEC_READ,
                };
                let tok = send(join(), amb_req_s, mreq0);
                let (tok, mrsp0) = recv(tok, amb_rsp_r);
                let byte_off = state.cur_attr.addr[0:5];
                let crosses = ((byte_off as u6) + (state.draw.attr_size as u6)) > u6:32;
                let (mrsp1_err, line1_data) = if !mrsp0.error && crosses {
                    let mreq1 = gpu_types::AmbReq {
                        line: line0_idx + u35:1,
                        ..mreq0
                    };
                    let tok1 = send(tok, amb_req_s, mreq1);
                    let (_, mrsp1) = recv(tok1, amb_rsp_r);
                    (mrsp1.error, vf_rdata_to_u256(mrsp1.rdata))
                } else {
                    (false, uN[256]:0)
                };
                if mrsp0.error || mrsp1_err {
                    VfProcState {
                        fsm: VfFsmState::EMIT,
                        cur_restart: false,
                        cur_fault: true,
                        cur_fault_kind: gpu_types::GHCI_FAULT_KIND_AXI_ERROR,
                        cur_attr: VfAttrAddr { element: u32:0, addr: u64:0, oob: false },
                        cur_data: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
                        ..state
                    }
                } else {
                    let line0_data = vf_rdata_to_u256(mrsp0.rdata);
                    let lo = line0_data >> ((byte_off as uN[256]) * uN[256]:8);
                    let hi = if crosses {
                        let rem_bits = ((u6:32 - (byte_off as u6)) as uN[256]) * uN[256]:8;
                        line1_data << rem_bits
                    } else {
                        uN[256]:0
                    };
                    let stitched = lo | hi;
                    let raw = stitched[0:128];
                    let unpacked = vf_unpack_attr(
                        raw, state.draw.attr_fmt, state.draw.attr_vk_fmt, false
                    );
                    VfProcState {
                        fsm: VfFsmState::EMIT,
                        cur_restart: false,
                        cur_fault: false,
                        cur_fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
                        cur_data: unpacked,
                        ..state
                    }
                }
            },
            VfFsmState::EMIT => {
                let is_last = (state.cur_i + u32:1) == state.draw.count;
                let out_pkt = VfVertexOut {
                    vertex_idx: state.cur_idx,
                    data: state.cur_data,
                    oob: state.cur_attr.oob,
                    restart: state.cur_restart,
                    fault: state.cur_fault,
                    fault_kind: if state.cur_fault {
                        state.cur_fault_kind
                    } else {
                        gpu_types::GHCI_FAULT_KIND_NONE
                    },
                    last: is_last,
                };
                send(join(), vtx_out, out_pkt);
                if is_last || (state.cur_fault_kind == gpu_types::GHCI_FAULT_KIND_KICK_ABSENT) {
                    VfProcState {
                        fsm: VfFsmState::IDLE,
                        cur_i: u32:0,
                        cur_idx: u32:0,
                        cur_restart: false,
                        cur_fault: false,
                        cur_fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
                        ..state
                    }
                } else {
                    VfProcState {
                        fsm: VfFsmState::FETCH_IDX,
                        cur_i: state.cur_i + u32:1,
                        cur_idx: u32:0,
                        cur_restart: false,
                        cur_fault: false,
                        cur_fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
                        ..state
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
    let elem = vf_calc_element(u32:10, s32:-3, u32:0, u32:0, false, u8:0, u32:0);
    assert_eq(elem, u32:7);

    // Per-instance with divisor = 0, 1, 3 (div_q supplied by external am_div)
    assert_eq(vf_calc_element(u32:0, s32:0, u32:5, u32:2, true, u8:0, u32:0), u32:2);
    assert_eq(vf_calc_element(u32:0, s32:0, u32:5, u32:2, true, u8:1, u32:0), u32:5);
    assert_eq(vf_calc_element(u32:0, s32:0, u32:8, u32:2, true, u8:3, u32:2), u32:4); // 2 + 2 = 4

    // ATTR_LIMIT boundary check (strict >)
    let a_ok = vf_calc_attr_addr(u64:0x1000, u32:16, u32:3, u5:12, true, u31:60);
    assert_eq(a_ok.addr, u64:0x1030);
    assert_eq(a_ok.oob, false);

    let a_oob = vf_calc_attr_addr(u64:0x1000, u32:16, u32:3, u5:12, true, u31:59);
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

    // OOB returns 0-filled data (§7.3 0x21)
    let v_oob_f = vf_unpack_attr(raw_f2, VF_FMT_R32G32_SFLOAT, u8:0, true);
    assert_eq(v_oob_f.r, u32:0);
    assert_eq(v_oob_f.a, u32:0);
    assert_eq(vf_is_int_vk_fmt(gpu_types::GHCI_FMT_R8G8B8A8_UINT), true);
    assert_eq(vf_is_int_vk_fmt(gpu_types::GHCI_FMT_R32_SINT), true);

    // VkFormat path: R8G8B8A8_UNORM
    let raw_rgba8: uN[128] = uN[128]:0xFF0000FF;
    let v_vk = vf_unpack_attr(raw_rgba8, u4:0, gpu_types::GHCI_FMT_R8G8B8A8_UNORM, false);
    assert_eq(v_vk.r, u32:0x3F800000);
    assert_eq(v_vk.a, u32:0x3F800000);
}

// Test stub for externalized am_div (VfDivReq -> u32 quotient).
proc VfDivStubProc {
    div_req_r: chan<VfDivReq> in;
    div_rsp_s: chan<u32> out;

    init { () }
    config(div_req_r: chan<VfDivReq> in, div_rsp_s: chan<u32> out) { (div_req_r, div_rsp_s) }
    next(_: ()) {
        let (tok, req) = recv(join(), div_req_r);
        let q = if req.divisor > u8:0 { req.dividend / (req.divisor as u32) } else { u32:0 };
        send(tok, div_rsp_s, q);
    }
}

#[test_proc]
proc test_vf_fetch_proc {
    terminator: chan<bool> out;
    draw_req_s: chan<VfDrawReq> out;
    dyn_s: chan<VfDynamicState> out;
    amb_req_r: chan<gpu_types::AmbReq> in;
    amb_rsp_s: chan<gpu_types::AmbRsp> out;
    vtx_out_r: chan<VfVertexOut> in;

    init { () }

    config(terminator: chan<bool> out) {
        let (draw_req_s, draw_req_r) = chan<VfDrawReq>("draw_req");
        let (dyn_s, dyn_r) = chan<VfDynamicState>("dyn_in");
        let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
        let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
        let (div_req_s, div_req_r) = chan<VfDivReq>("div_req");
        let (div_rsp_s, div_rsp_r) = chan<u32>("div_rsp");
        let (vtx_out_s, vtx_out_r) = chan<VfVertexOut>("vtx_out");
        spawn VfDivStubProc(div_req_r, div_rsp_s);
        spawn VfFetchProc(draw_req_r, dyn_r, amb_req_s, amb_rsp_r, div_req_s, div_rsp_r, vtx_out_s);
        (terminator, draw_req_s, dyn_s, amb_req_r, amb_rsp_s, vtx_out_r)
    }

    next(state: ()) {
        // Indexed u16 draw with 3 entries: [2 (unaligned attr at 0x4024), 0xFFFF (restart), 5 (OOB)]
        let req = VfDrawReq {
            first: u32:0,
            count: u32:3,
            index_fmt: VF_IDX_U16,
            prim_restart_en: true,
            index_base: u64:0x2000,
            vertex_offset: s32:0,
            attr_base: u64:0x4004,
            attr_stride: u32:16,
            attr_fmt: VF_FMT_R32_SFLOAT,
            attr_vk_fmt: u8:0,
            attr_limit_en: true,
            attr_limit: u31:48,
            attr_size: u5:4,
            per_instance: false, instance_id: u32:0, first_instance: u32:0,
            divisor: u8:0, binding: u4:0, chk: true, slot: u6:2, session: u4:1,
        };
        let tok = send(join(), dyn_s, vf_init_dynamic_state());
        let tok = send(tok, draw_req_s, req);

        let idx_rdata = u32[8]:[u32:0xFFFF_0002, u32:0x0000_0005, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0];

        // Vertex 0: index 2, attr at 0x4024 (word 1 in 32B line)
        let (tok, mreq0) = recv(tok, amb_req_r);
        assert_eq(mreq0.line, gpu_types::amb_addr_to_line(u64:0x2000));
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: mreq0.tag, rdata: idx_rdata, error: false,
        });
        let (tok, mreq1) = recv(tok, amb_req_r);
        assert_eq(mreq1.line, gpu_types::amb_addr_to_line(u64:0x4024));
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: mreq1.tag,
            rdata: u32[8]:[u32:0, u32:0x3F800000, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0],
            error: false,
        });
        let (tok, v0) = recv(tok, vtx_out_r);
        assert_eq(v0.vertex_idx, u32:2);
        assert_eq(v0.data.r, u32:0x3F800000);
        assert_eq(v0.oob, false);
        assert_eq(v0.fault, false);

        // Vertex 1: restart (0xFFFF)
        let (tok, mreq2) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: mreq2.tag, rdata: idx_rdata, error: false,
        });
        let (tok, v1) = recv(tok, vtx_out_r);
        assert_eq(v1.restart, true);

        // Vertex 2: index 5 -> OOB (0-filled)
        let (tok, mreq3) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: mreq3.tag, rdata: idx_rdata, error: false,
        });
        let (tok, v2) = recv(tok, vtx_out_r);
        assert_eq(v2.oob, true);
        assert_eq(v2.data.a, u32:0);
        assert_eq(v2.last, true);

        // Fault path: AmbRsp.error == true
        let tok = send(tok, draw_req_s, VfDrawReq { count: u32:1, ..req });
        let (tok, mreq_err) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: mreq_err.tag, rdata: u32[8]:[u32:0, ...], error: true,
        });
        let (tok, v_err) = recv(tok, vtx_out_r);
        assert_eq(v_err.fault, true);
        assert_eq(v_err.fault_kind, gpu_types::GHCI_FAULT_KIND_AXI_ERROR);

        send(tok, terminator, true);
    }
}

#[test]
fn test_vf_ghci_1_1_dynamic_stride_and_primitive_ext() {
    let st0 = vf_init_dynamic_state();
    assert_eq(vf_resolve_attr_stride(u32:16, st0, u4:0), u32:16);
    assert_eq(vf_resolve_prim_restart(false, st0), false);
    assert_eq(vf_resolve_topology(VF_TOPO_TRIANGLE, VF_ADJ_NONE, st0), (VF_TOPO_TRIANGLE, VF_ADJ_NONE));

    // Dynamic vertex stride = 0 (valid) on binding 5
    let (st1, fk1) = vf_apply_dyn_vertex_stride(st0, u4:5, u32:0);
    assert_eq(fk1, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(vf_resolve_attr_stride(u32:32, st1, u4:5), u32:0);

    // Stride > 4095 (including 0xFFFFFFFF) -> INVALID_OP in 0x15
    let (_, fk_bad) = vf_apply_dyn_vertex_stride(st1, u4:1, u32:4096);
    assert_eq(fk_bad, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    let (_, fk_pso_bad) = vf_apply_dyn_vertex_stride(st1, u4:2, VF_STRIDE_FROM_PSO);
    assert_eq(fk_pso_bad, gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // Dynamic topology (LINE_STRIP = 2) + prim_restart_en = true (bit 3)
    let st3 = vf_apply_dyn_primitive_ext(st1, u2:3, u32:0x0000_000A);
    assert_eq(vf_resolve_prim_restart(false, st3), true);
    assert_eq(vf_resolve_topology(VF_TOPO_TRIANGLE, VF_ADJ_NONE, st3), (VF_TOPO_LINE_STRIP, VF_ADJ_NONE));
}

#[test]
fn test_vf_cfg_eds_enabled_and_disabled() {
    let st0 = vf_init_dynamic_state();
    // Disabled EDS rejects dynamic vertex stride and ignores primitive overrides
    let (st_off, fk_off) = vf_apply_dyn_vertex_stride_cfg(st0, u4:0, u32:24, false);
    assert_eq(fk_off, gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);
    let st_prim_off = vf_apply_dyn_primitive_ext_cfg(st_off, u2:3, u32:0x0000_000A, false);
    assert_eq(st_prim_off.topo_override, false);

    // Enabled EDS applies overrides, and *_cfg(..., false) falls back to PSO state
    let (st_on, fk_on) = vf_apply_dyn_vertex_stride_cfg(st0, u4:0, u32:24, true);
    assert_eq(fk_on, gpu_types::GHCI_FAULT_KIND_NONE);
    let st_prim_on = vf_apply_dyn_primitive_ext_cfg(st_on, u2:3, u32:0x0000_000A, true);
    assert_eq(vf_resolve_attr_stride_cfg(u32:16, st_prim_on, u4:0, true), u32:24);
    assert_eq(vf_resolve_attr_stride_cfg(u32:16, st_prim_on, u4:0, false), u32:16);
    assert_eq(vf_resolve_prim_restart_cfg(false, st_prim_on, true), true);
    assert_eq(vf_resolve_prim_restart_cfg(false, st_prim_on, false), false);
    assert_eq(vf_resolve_topology_cfg(VF_TOPO_TRIANGLE, VF_ADJ_NONE, st_prim_on, true), (VF_TOPO_LINE_STRIP, VF_ADJ_NONE));
    assert_eq(vf_resolve_topology_cfg(VF_TOPO_TRIANGLE, VF_ADJ_NONE, st_prim_on, false), (VF_TOPO_TRIANGLE, VF_ADJ_NONE));
}
