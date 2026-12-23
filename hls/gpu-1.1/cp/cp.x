// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Command Processor (CP) Ring Fetch & Packet Dispatch Model

import common.gpu_types;

// ============================================================================
// Constants
// ============================================================================

//
// Target Execution Units (selected by CpDispatchOut.target_unit)
//

pub const CP_UNIT_NONE: u4 = u4:0;      // No target unit (NOP / PAD / idle)
pub const CP_UNIT_STATE: u4 = u4:1;     // Render/compute state register file
pub const CP_UNIT_BLT: u4 = u4:2;       // 2D/3D Blitter engine
pub const CP_UNIT_VF: u4 = u4:3;        // Vertex Fetch / Graphics draw pipeline
pub const CP_UNIT_SU: u4 = u4:4;        // Shader Unit / Compute dispatch
pub const CP_UNIT_FENCE: u4 = u4:5;     // Synchronization fence unit
pub const CP_UNIT_CTL: u4 = u4:6;       // Pipeline control / WAIT_IDLE
pub const CP_UNIT_CPU: u4 = u4:7;       // Host/embedded CPU coprocessor (Class V)
pub const CP_UNIT_FAULT: u4 = u4:8;     // Fault handler sink

//
// CP Fault Codes (atg_cp_ring.md / design §2.2)
//

pub const CP_FAULT_NONE: u4 = gpu_types::GHCI_FAULT_KIND_NONE;         // No fault
pub const CP_FAULT_CLASS_V_NO_CPU: u4 = gpu_types::GHCI_FAULT_KIND_KICK_ABSENT; // Class V / absent block
pub const CP_FAULT_RING_OVERRUN: u4 = gpu_types::GHCI_FAULT_KIND_BAD_REG;  // Packet spans past WPTR or wraps ring
pub const CP_FAULT_ILLEGAL_OP: u4 = gpu_types::GHCI_FAULT_KIND_INVALID_OP; // Unsupported opcode

//
// GHCI 1.1 BARRIER2 Stage / Access / Cache Flag Masks (§7.3)
//

pub const BARRIER2_STAGE_HOST: u64 = u64:1 << u64:23;                   // HOST stage bit
pub const BARRIER2_STAGE_RESERVED_MASK: u64 = u64:0xFFFF_FFFF_FF00_0200;// [63:24] and [9] reserved

pub const BARRIER2_ACC_INDIRECT_READ: u64 = u64:1 << u64:0;             // INDIRECT_COMMAND_READ
pub const BARRIER2_ACC_INDEX_READ: u64 = u64:1 << u64:1;                // INDEX_READ
pub const BARRIER2_ACC_VTX_ATTR_READ: u64 = u64:1 << u64:2;             // VERTEX_ATTRIBUTE_READ
pub const BARRIER2_ACC_UNIFORM_READ: u64 = u64:1 << u64:3;              // UNIFORM_READ
pub const BARRIER2_ACC_SAMPLED_READ: u64 = u64:1 << u64:4;              // SHADER_SAMPLED_READ
pub const BARRIER2_ACC_STORAGE_READ: u64 = u64:1 << u64:5;              // SHADER_STORAGE_READ
pub const BARRIER2_ACC_STORAGE_WRITE: u64 = u64:1 << u64:6;             // SHADER_STORAGE_WRITE
pub const BARRIER2_ACC_COLOR_WRITE: u64 = u64:1 << u64:8;               // COLOR_ATTACHMENT_WRITE
pub const BARRIER2_ACC_DS_WRITE: u64 = u64:1 << u64:10;                 // DEPTH_STENCIL_WRITE
pub const BARRIER2_ACC_XFER_READ: u64 = u64:1 << u64:11;                // TRANSFER_READ
pub const BARRIER2_ACC_XFER_WRITE: u64 = u64:1 << u64:12;               // TRANSFER_WRITE
pub const BARRIER2_ACC_HOST_READ: u64 = u64:1 << u64:13;                // HOST_READ
pub const BARRIER2_ACC_HOST_WRITE: u64 = u64:1 << u64:14;               // HOST_WRITE
pub const BARRIER2_ACC_MEM_READ: u64 = u64:1 << u64:15;                 // MEMORY_READ
pub const BARRIER2_ACC_MEM_WRITE: u64 = u64:1 << u64:16;                // MEMORY_WRITE
pub const BARRIER2_ACC_DESC_READ: u64 = u64:1 << u64:17;                // DESCRIPTOR_READ
pub const BARRIER2_ACC_INPUT_ATTACH_READ: u64 = u64:1 << u64:18;        // INPUT_ATTACHMENT_READ
pub const BARRIER2_ACC_RESERVED_MASK: u64 = u64:0xFFFF_FFFF_FFF8_0000;  // [63:19] reserved

pub const BARRIER_FLAG_WAIT_IDLE: u8 = u8:0x01;                         // Stall pipeline until idle
pub const BARRIER_FLAG_INVAL_ICACHE: u8 = u8:0x02;                      // Invalidate I-cache (explicit only)
pub const BARRIER_FLAG_INVAL_TEX: u8 = u8:0x04;                         // Invalidate texture cache
pub const BARRIER_FLAG_FLUSH_L1_DATA: u8 = u8:0x08;                     // Flush dirty L1 data cache
pub const BARRIER_FLAG_INVAL_L1_DATA: u8 = u8:0x10;                     // Invalidate L1 data cache
pub const BARRIER_FLAG_INVAL_DESCRIPTOR: u8 = u8:0x20;                  // Invalidate descriptor/PSO cache
pub const BARRIER_FLAG_FLUSH_L2: u8 = u8:0x40;                          // Flush L2 cache to memory
pub const BARRIER_FLAG_INVAL_L2: u8 = u8:0x80;                          // Invalidate L2 cache lines

// ============================================================================
// Structs
// ============================================================================

//
// Command Processor Input, Output, and State Structures
//

// atg_cp_ctl lifecycle FSM states (atg1.md §1.3, §5.1).
pub enum CpCtlFsm : u3 {
    IDLE = 0,                           // Idle, RING_BASE/PROT_TABLE writable
    RUNNING = 1,                        // Active ring execution
    HALTING = 2,                        // Draining in-flight work before HALTED
    HALTED = 3,                         // Halted by host CTRL.HALT
    FAULTED = 4,                        // Session 0 / device-wide faulted
    RESETTING = 5,                      // Quiesce + S_RS_PULSE + STATE replay
}

// Decoded dispatch signals and ring advancement produced per fetched packet.
pub struct CpDispatchOut {
    valid: bool,                        // True when a packet was fetched and decoded
    target_unit: u4,                    // Target execution unit (CP_UNIT_*)
    op: u8,                             // Normative GHCI 1.1 command opcode (GHCI_CMD_*)
    flags: u16,                         // Command-specific control flags [31:16]
    total_dwords: u9,                   // Total packet length in dwords (hdr.dwords)
    kick_blt: bool,                     // Trigger BLT engine
    kick_draw: bool,                    // Trigger graphics draw pipeline
    kick_cs: bool,                      // Trigger compute shader dispatch
    write_state: bool,                  // Write state register file
    issue_fence: bool,                  // Issue synchronization fence
    wait_idle: bool,                    // Stall until pipeline idle
    skip_pad: bool,                     // Skip padding dwords (NOP)
    to_cpu: bool,                       // Forward Class V / firmware packet to RV32 CPU
    fault: bool,                        // True if a CP fault occurred
    fault_kind: u4,                     // Fault code (GHCI_FAULT_KIND_*)
    rptr_after: u32,                    // Updated ring read pointer (in dwords)
    fetch_addr: u64,                    // 64-bit byte address where dword0 was fetched
}

// Input stimulus packet to CpFrontEndProc.
pub struct CpFrontEndIn {
    ring_base: u64,                     // 64-bit ring buffer base byte address
    ring_size: u32,                     // Ring size in dwords (e.g. 256, 1024)
    wptr: u32,                          // Host doorbell write pointer (in dwords)
    dword0: u32,                        // Fetched packet header dword (0 = decode from AmbRsp)
    has_cpu: bool,                      // HAS_CPU parameter (enables Class V packets)
    halt: bool,                         // Halt ring fetch when true
}

// Persistent state of CpFrontEndProc.
pub struct CpFrontEndState {
    rptr: u32,                          // Current ring read pointer (in dwords)
    retired_pkts: u32,                  // Cumulative non-faulting packets retired
    fault_count: u32,                   // Cumulative CP faults encountered
}

//
// GHCI 1.1 Capability, Dynamic State & Command Validation Structures
//

// Hardware capability configuration for GHCI 1.1 Block Format Version 2.
pub struct CpCapConfig {
    fmt_count: u16,                     // Number of GhciFormat IDs (e.g. 160)
    max_color_attachments: u4,          // MAX_COLOR_ATTACHMENTS (1..8)
    max_viewports: u5,                  // MAX_VIEWPORTS (1..16)
    max_fb_layers: u16,                 // MAX_FB_LAYERS (1..4096)
    max_tex_depth_3d: u16,              // MAX_TEX_DEPTH_3D
    num_su: u8,                         // Number of Shader Units (0 = headless)
    cap_vk13_profile: bool,             // EXT_CAP_FEATURE2[0]
    cap_sync2: bool,                    // EXT_CAP_FEATURE2[1]
    cap_depth_bounds: bool,             // EXT_CAP_FEATURE2[2]
    cap_dynamic_rendering: bool,        // EXT_CAP_FEATURE2[3]
    cap_bda: bool,                      // EXT_CAP_FEATURE2[4]
    cap_draw_indirect_count: bool,      // EXT_CAP_FEATURE2[5]
    cap_mirror_clamp_to_edge: bool,     // EXT_CAP_FEATURE2[6]
    cap_separate_ds_layouts: bool,      // EXT_CAP_FEATURE2[7]
    cap_terminate_inv: bool,            // EXT_CAP_FEATURE2[8]
    cap_demote_helper: bool,            // EXT_CAP_FEATURE2[9]
    cap_storage_16bit: bool,            // EXT_CAP_FEATURE2[10]
    cap_storage_8bit: bool,             // EXT_CAP_FEATURE2[11]
    cap_shader_int8: bool,              // EXT_CAP_FEATURE2[12]
    cap_shader_int64_atomic: bool,      // EXT_CAP_FEATURE2[13]
    cap_shader_int_dot_product: bool,   // EXT_CAP_FEATURE2[14]
    cap_astc: bool,                     // EXT_CAP_FMT0[8]
    cap_astc_hdr: bool,                 // EXT_CAP_FEATURE2[15]
    cap_sampler_minmax: bool,           // EXT_CAP_FEATURE2[16]
    cap_sampler_ycbcr: bool,            // EXT_CAP_FEATURE2[17]
    cap_inline_ubo: bool,               // EXT_CAP_FEATURE2[18]
    cap_zero_init_wgm: bool,            // EXT_CAP_FEATURE2[19]
    cap_multiview: bool,                // EXT_CAP_FEATURE2[20]
    cap_protected_memory: bool,         // EXT_CAP_FEATURE2[21]
    cap_vulkan_memory_model: bool,      // EXT_CAP_FEATURE2[22]
    cap_subgroup_size_ctrl: bool,       // EXT_CAP_FEATURE2[23]
    cap_disp_protected: bool,           // EXT_CAP_FEATURE2[24]
    cap_non_uniform_tex_idx: bool,      // Word 26[20]
    cap_tessellation: bool,             // Word 19[3]
    cap_geometry_shader: bool,          // Word 19[2]
}

// Active dynamic graphics state maintained by CP for EDS 1 & 2.
pub struct CpDynamicState {
    min_depth_bounds: u32,              // FP32 minDepthBounds
    max_depth_bounds: u32,              // FP32 maxDepthBounds
    depth_bounds_test_en: bool,         // Depth bounds test enable
    cull_mode: u2,                      // Dynamic cull_mode (0=none,1=front,2=back,3=both)
    front_face_cw: bool,                // Dynamic front_face (0=CCW, 1=CW)
    depth_bias_en: bool,                // Dynamic depth_bias_enable
    rasterizer_discard_en: bool,        // Dynamic rasterizer_discard_enable
    topology: u3,                       // Dynamic non-adjacency topology
    adj_topology: u4,                   // Dynamic GS adjacency topology (0, 6..9)
    prim_restart_en: bool,              // Dynamic primitive_restart_enable
    depth_test_en: bool,                // Dynamic depth_test_enable
    depth_write_en: bool,               // Dynamic depth_write_enable
    depth_compare_op: u3,               // Dynamic depth_compare_op
    stencil_test_en: bool,              // Dynamic stencil_test_enable
    stencil_front_op: u12,              // Dynamic front stencil ops
    stencil_back_op: u12,               // Dynamic back stencil ops
    vertex_strides: u32[16],            // Dynamic vertex buffer strides [0..15]
    viewport_count: u5,                 // Active viewport count (1..16)
    scissor_count: u5,                  // Active scissor count (1..16)
    ycbcr_table_va: u64,                // Bound 16x64B GhciYcbcrConversionDesc table VA
}

// Result of CMD_SET_VIEWPORT / CMD_SET_SCISSOR validation.
pub struct CpVpScissorOut {
    fault_kind: u4,                     // GHCI_FAULT_KIND_*
    first: u4,                          // First viewport/scissor index
    count: u5,                          // Entry count (1..16)
    set_count: bool,                    // True if SET_COUNT flag set
    new_active_count: u5,               // Updated active count when set_count=true
}

// Result of CMD_SET_DYNAMIC_STATE (0x26) application.
pub struct CpDynStateOut {
    state: CpDynamicState,              // Updated dynamic state
    fault_kind: u4,                     // GHCI_FAULT_KIND_*
}

// Result of CMD_DISPATCH_BASE (0x2F) decode and validation.
pub struct CpDispatchBaseOut {
    fault_kind: u4,                     // GHCI_FAULT_KIND_*
    wg_base_x: u32,                     // Base workgroup X (supplied to SU wgx)
    wg_base_y: u32,                     // Base workgroup Y (supplied to SU wgy)
    wg_base_z: u32,                     // Base workgroup Z (supplied to SU wgz)
    nwg_x: u32,                         // Workgroup count X (supplied to SU nwgx)
    nwg_y: u32,                         // Workgroup count Y (supplied to SU nwgy)
    nwg_z: u32,                         // Workgroup count Z (supplied to SU nwgz)
}

// Result of CMD_BARRIER2 (0x38) decode and AUTO_CACHE_OPS derivation.
pub struct CpBarrier2Out {
    fault_kind: u4,                     // GHCI_FAULT_KIND_*
    effective_cache_ops: u8,            // Final cache op flags [7:0] (incl. INVAL_L2 bit 7)
}

// ============================================================================
// Functions
// ============================================================================

//
// Circular Ring Buffer Addressing (spec/gpu/cp/atg_cp_ring.md)
//

// Return true if the circular ring buffer is empty (rptr == wptr).
pub fn ring_empty(rptr: u32, wptr: u32) -> bool {
    rptr == wptr
}

// Compute available dwords in circular ring buffer of size [ring_size] dwords.
pub fn ring_available_dwords(rptr: u32, wptr: u32, ring_size: u32) -> u32 {
    if ring_size == u32:0 {
        u32:0
    } else if wptr >= rptr {
        wptr - rptr
    } else {
        (ring_size - rptr) + wptr
    }
}

// Advance circular ring pointer by [delta] dwords with wrap-around at [ring_size].
pub fn ring_advance_ptr(ptr: u32, delta: u32, ring_size: u32) -> u32 {
    if ring_size == u32:0 {
        u32:0
    } else {
        let sum = ptr + delta;
        if sum >= ring_size { sum - ring_size } else { sum }
    }
}

// Compute 64-bit GPU byte address of ring entry at [rptr] dwords.
pub fn ring_fetch_addr(ring_base: u64, rptr: u32) -> u64 {
    ring_base + ((rptr as u64) << u64:2)
}

//
// GHCI Packet Header Decode & Dispatch (spec/gpu/cp/atg_cp.md)
//

// Return true when hdr.dwords matches the normative GHCI 1.1 packet dword length.
fn cp_pkt_len_ok(opcode: u8, total_dw: u9) -> bool {
    match opcode {
        gpu_types::GHCI_CMD_NOP => total_dw >= u9:1,
        gpu_types::GHCI_CMD_VM_MAP => total_dw == u9:16,
        gpu_types::GHCI_CMD_VM_UNMAP => total_dw == u9:12,
        gpu_types::GHCI_CMD_SESSION_OPEN => total_dw == u9:6,
        gpu_types::GHCI_CMD_SESSION_CLOSE => total_dw == u9:2,
        gpu_types::GHCI_CMD_BIND_SESSION => total_dw == u9:2,
        gpu_types::GHCI_CMD_QUERY_CAPS => total_dw == u9:5,
        gpu_types::GHCI_CMD_FAULT_LOG_SETUP => total_dw == u9:7,
        gpu_types::GHCI_CMD_VM_QUERY_PT_MEM => total_dw == u9:5,
        gpu_types::GHCI_CMD_MMU_ENABLE => total_dw == u9:6,
        gpu_types::GHCI_CMD_BIND_PIPELINE => total_dw == u9:3,
        gpu_types::GHCI_CMD_BIND_VERTEX_BUFFERS => total_dw >= u9:2,
        gpu_types::GHCI_CMD_BIND_INDEX_BUFFER => total_dw == u9:4,
        gpu_types::GHCI_CMD_BIND_DESCRIPTOR_TABLE => total_dw == u9:4,
        gpu_types::GHCI_CMD_SET_VIEWPORT => total_dw >= u9:7,
        gpu_types::GHCI_CMD_SET_SCISSOR => total_dw >= u9:5,
        gpu_types::GHCI_CMD_SET_DYNAMIC_STATE => total_dw == u9:6,
        gpu_types::GHCI_CMD_DRAW => total_dw == u9:5,
        gpu_types::GHCI_CMD_DRAW_INDEXED => total_dw == u9:6,
        gpu_types::GHCI_CMD_DRAW_INDIRECT => (total_dw == u9:7) || (total_dw == u9:8),
        gpu_types::GHCI_CMD_DRAW_MESH_TASKS => total_dw == u9:4,
        gpu_types::GHCI_CMD_BEGIN_RENDER_PASS => total_dw == u9:10,
        gpu_types::GHCI_CMD_END_RENDER_PASS => total_dw == u9:1,
        gpu_types::GHCI_CMD_LOAD_CONST => total_dw >= u9:3,
        gpu_types::GHCI_CMD_DISPATCH_INDIRECT => total_dw == u9:6,
        gpu_types::GHCI_CMD_DISPATCH_BASE => total_dw == u9:7,
        gpu_types::GHCI_CMD_DISPATCH => total_dw == u9:4,
        gpu_types::GHCI_CMD_BARRIER => total_dw == u9:4,
        gpu_types::GHCI_CMD_EXECUTE_COMMANDS => total_dw == u9:4,
        gpu_types::GHCI_CMD_FENCE => total_dw == u9:6,
        gpu_types::GHCI_CMD_WAIT_FENCE => total_dw == u9:5,
        gpu_types::GHCI_CMD_WRITE_TIMESTAMP => total_dw == u9:4,
        gpu_types::GHCI_CMD_BEGIN_QUERY => total_dw == u9:4,
        gpu_types::GHCI_CMD_END_QUERY => total_dw == u9:4,
        gpu_types::GHCI_CMD_BARRIER2 => total_dw == u9:10,
        gpu_types::GHCI_CMD_WRITE_MEM => total_dw == u9:5,
        gpu_types::GHCI_CMD_COPY_BUFFER => total_dw == u9:8,
        gpu_types::GHCI_CMD_COPY_IMAGE => total_dw == u9:11,
        gpu_types::GHCI_CMD_BLIT => total_dw == u9:12,
        gpu_types::GHCI_CMD_FILL_BUFFER => total_dw == u9:5,
        gpu_types::GHCI_CMD_RESOLVE_IMAGE => total_dw == u9:11,
        gpu_types::GHCI_CMD_COPY_BUFFER_TO_IMAGE => total_dw == u9:10,
        gpu_types::GHCI_CMD_COPY_IMAGE_TO_BUFFER => total_dw == u9:10,
        gpu_types::GHCI_CMD_DISP_SET => total_dw == u9:6,
        gpu_types::GHCI_CMD_FLIP => total_dw == u9:10,
        gpu_types::GHCI_CMD_DISP_SET_MODE => total_dw == u9:8,
        gpu_types::GHCI_CMD_DISP_QUERY_STATE => total_dw == u9:9,
        gpu_types::GHCI_CMD_DISP_SET_CURSOR => total_dw == u9:4,
        gpu_types::GHCI_CMD_DISP_QUERY_MODES => total_dw == u9:9,
        gpu_types::GHCI_CMD_DISP_EVENT_SETUP => total_dw == u9:7,
        gpu_types::GHCI_CMD_DISP_I2C_XFER => total_dw == u9:10,
        _ => total_dw != u9:0,
    }
}

// Decode a normative 32-bit GHCI 1.1 packet header ({flags[31:16], dwords[15:8], opcode[7:0]}) and dispatch.
pub fn dispatch_ghci_packet(dword0: u32, has_cpu: bool) -> CpDispatchOut {
    let hdr = gpu_types::decode_ghci_pkt_header(dword0);
    let total_dw = hdr.dwords as u9;
    let bad_len = (total_dw == u9:0) || !cp_pkt_len_ok(hdr.opcode, total_dw);

    let has_mmu_or_prot = gpu_types::CFG_CAP_MMU || gpu_types::CFG_PROT_ACTIVE;
    let block_absent = match hdr.opcode {
        gpu_types::GHCI_CMD_SESSION_OPEN | gpu_types::GHCI_CMD_SESSION_CLOSE |
        gpu_types::GHCI_CMD_FAULT_LOG_SETUP => !has_mmu_or_prot,
        gpu_types::GHCI_CMD_BIND_PIPELINE | gpu_types::GHCI_CMD_BIND_VERTEX_BUFFERS |
        gpu_types::GHCI_CMD_BIND_INDEX_BUFFER | gpu_types::GHCI_CMD_BIND_DESCRIPTOR_TABLE |
        gpu_types::GHCI_CMD_SET_VIEWPORT | gpu_types::GHCI_CMD_SET_SCISSOR |
        gpu_types::GHCI_CMD_SET_DYNAMIC_STATE | gpu_types::GHCI_CMD_DRAW |
        gpu_types::GHCI_CMD_DRAW_INDEXED | gpu_types::GHCI_CMD_BEGIN_RENDER_PASS |
        gpu_types::GHCI_CMD_END_RENDER_PASS | gpu_types::GHCI_CMD_LOAD_CONST |
        gpu_types::GHCI_CMD_DISPATCH | gpu_types::GHCI_CMD_BEGIN_QUERY |
        gpu_types::GHCI_CMD_END_QUERY => gpu_types::CFG_NSU == u8:0,
        gpu_types::GHCI_CMD_DISPATCH_BASE => !gpu_types::CFG_ENABLE_DISPATCH_BASE || (gpu_types::CFG_NSU == u8:0),
        gpu_types::GHCI_CMD_DRAW_MESH_TASKS => !gpu_types::CFG_SU_ENABLE_MESH || (gpu_types::CFG_NSU == u8:0),
        gpu_types::GHCI_CMD_RESOLVE_IMAGE => !gpu_types::CFG_HAS_BLT || !gpu_types::CFG_ENABLE_MSAA,
        gpu_types::GHCI_CMD_COPY_BUFFER | gpu_types::GHCI_CMD_COPY_IMAGE |
        gpu_types::GHCI_CMD_BLIT | gpu_types::GHCI_CMD_FILL_BUFFER |
        gpu_types::GHCI_CMD_COPY_BUFFER_TO_IMAGE |
        gpu_types::GHCI_CMD_COPY_IMAGE_TO_BUFFER => !gpu_types::CFG_HAS_BLT,
        gpu_types::GHCI_CMD_DISP_SET | gpu_types::GHCI_CMD_FLIP |
        gpu_types::GHCI_CMD_DISP_SET_MODE | gpu_types::GHCI_CMD_DISP_QUERY_STATE |
        gpu_types::GHCI_CMD_DISP_SET_CURSOR | gpu_types::GHCI_CMD_DISP_QUERY_MODES |
        gpu_types::GHCI_CMD_DISP_EVENT_SETUP | gpu_types::GHCI_CMD_DISP_I2C_XFER =>
            !gpu_types::CFG_HAS_DISP || (gpu_types::CFG_NUM_DC == u8:0),
        gpu_types::GHCI_CMD_BARRIER2 => !gpu_types::CFG_ENABLE_SYNC2,
        gpu_types::GHCI_CMD_EXECUTE_COMMANDS => !gpu_types::CFG_HAS_SECONDARY_RING,
        gpu_types::GHCI_CMD_DRAW_INDIRECT | gpu_types::GHCI_CMD_DISPATCH_INDIRECT =>
            !gpu_types::CFG_HAS_INDIRECT_DRAW || (gpu_types::CFG_NSU == u8:0),
        gpu_types::GHCI_CMD_VM_QUERY_PT_MEM | gpu_types::GHCI_CMD_MMU_ENABLE =>
            !gpu_types::CFG_CAP_MMU,
        _ => false,
    };

    let (unit, k_blt, k_draw, k_cs, w_st, i_fnce, w_idle, s_pad, cpu_fwd, flt) = match hdr.opcode {
        gpu_types::GHCI_CMD_NOP =>
            (CP_UNIT_NONE, false, false, false, false, false, false, true, false, false),
        gpu_types::GHCI_CMD_VM_MAP | gpu_types::GHCI_CMD_VM_UNMAP |
        gpu_types::GHCI_CMD_SESSION_OPEN | gpu_types::GHCI_CMD_SESSION_CLOSE |
        gpu_types::GHCI_CMD_BIND_SESSION | gpu_types::GHCI_CMD_QUERY_CAPS |
        gpu_types::GHCI_CMD_FAULT_LOG_SETUP | gpu_types::GHCI_CMD_VM_QUERY_PT_MEM |
        gpu_types::GHCI_CMD_MMU_ENABLE | gpu_types::GHCI_CMD_BIND_PIPELINE |
        gpu_types::GHCI_CMD_BIND_VERTEX_BUFFERS | gpu_types::GHCI_CMD_BIND_INDEX_BUFFER |
        gpu_types::GHCI_CMD_BIND_DESCRIPTOR_TABLE | gpu_types::GHCI_CMD_BEGIN_RENDER_PASS |
        gpu_types::GHCI_CMD_END_RENDER_PASS | gpu_types::GHCI_CMD_EXECUTE_COMMANDS |
        gpu_types::GHCI_CMD_BEGIN_QUERY | gpu_types::GHCI_CMD_END_QUERY |
        gpu_types::GHCI_CMD_WRITE_MEM =>
            (if has_cpu && !block_absent { CP_UNIT_CPU } else { CP_UNIT_FAULT },
             false, false, false, false, false, false, false, has_cpu && !block_absent, !has_cpu || block_absent),
        gpu_types::GHCI_CMD_SET_VIEWPORT | gpu_types::GHCI_CMD_SET_SCISSOR |
        gpu_types::GHCI_CMD_SET_DYNAMIC_STATE | gpu_types::GHCI_CMD_LOAD_CONST =>
            (CP_UNIT_STATE, false, false, false, true, false, false, false, false, false),
        gpu_types::GHCI_CMD_DRAW | gpu_types::GHCI_CMD_DRAW_INDEXED |
        gpu_types::GHCI_CMD_DRAW_INDIRECT | gpu_types::GHCI_CMD_DRAW_MESH_TASKS =>
            (CP_UNIT_VF, false, !block_absent, false, false, false, false, false, false, block_absent),
        gpu_types::GHCI_CMD_DISPATCH_INDIRECT | gpu_types::GHCI_CMD_DISPATCH_BASE |
        gpu_types::GHCI_CMD_DISPATCH =>
            (CP_UNIT_SU, false, false, !block_absent, false, false, false, false, false, block_absent),
        gpu_types::GHCI_CMD_BARRIER | gpu_types::GHCI_CMD_BARRIER2 =>
            (CP_UNIT_CTL, false, false, false, false, false, !block_absent, false, false, block_absent),
        gpu_types::GHCI_CMD_FENCE | gpu_types::GHCI_CMD_WAIT_FENCE |
        gpu_types::GHCI_CMD_WRITE_TIMESTAMP =>
            (CP_UNIT_FENCE, false, false, false, false, true, false, false, false, false),
        gpu_types::GHCI_CMD_COPY_BUFFER | gpu_types::GHCI_CMD_COPY_IMAGE |
        gpu_types::GHCI_CMD_BLIT | gpu_types::GHCI_CMD_FILL_BUFFER |
        gpu_types::GHCI_CMD_RESOLVE_IMAGE | gpu_types::GHCI_CMD_COPY_BUFFER_TO_IMAGE |
        gpu_types::GHCI_CMD_COPY_IMAGE_TO_BUFFER =>
            (CP_UNIT_BLT, !block_absent, false, false, false, false, false, false, false, block_absent),
        gpu_types::GHCI_CMD_DISP_SET | gpu_types::GHCI_CMD_FLIP |
        gpu_types::GHCI_CMD_DISP_SET_MODE | gpu_types::GHCI_CMD_DISP_QUERY_STATE |
        gpu_types::GHCI_CMD_DISP_SET_CURSOR | gpu_types::GHCI_CMD_DISP_QUERY_MODES |
        gpu_types::GHCI_CMD_DISP_EVENT_SETUP | gpu_types::GHCI_CMD_DISP_I2C_XFER =>
            (CP_UNIT_CTL, false, false, false, false, false, false, false, false, block_absent),
        _ => (CP_UNIT_FAULT, false, false, false, false, false, false, false, false, true),
    };

    let any_fault = bad_len || flt || block_absent;
    let fk = if bad_len {
        gpu_types::GHCI_FAULT_KIND_BAD_REG
    } else if block_absent {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if flt && !has_cpu && (unit == CP_UNIT_FAULT) {
        if hdr.opcode >= u8:0x58 || (hdr.opcode > u8:0x00 && hdr.opcode < u8:0x10) ||
           ((hdr.opcode >= u8:0x19) && (hdr.opcode <= u8:0x1F)) ||
           ((hdr.opcode >= u8:0x39) && (hdr.opcode <= u8:0x3B)) ||
           ((hdr.opcode >= u8:0x3D) && (hdr.opcode <= u8:0x3F)) ||
           ((hdr.opcode >= u8:0x47) && (hdr.opcode <= u8:0x4F)) {
            gpu_types::GHCI_FAULT_KIND_INVALID_OP
        } else {
            gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
        }
    } else if flt {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    };

    CpDispatchOut {
        valid: true,
        target_unit: if any_fault { CP_UNIT_FAULT } else { unit },
        op: hdr.opcode,
        flags: hdr.flags,
        total_dwords: total_dw,
        kick_blt: !any_fault && k_blt,
        kick_draw: !any_fault && k_draw,
        kick_cs: !any_fault && k_cs,
        write_state: !any_fault && w_st,
        issue_fence: !any_fault && i_fnce,
        wait_idle: !any_fault && w_idle,
        skip_pad: !any_fault && s_pad,
        to_cpu: !any_fault && cpu_fwd,
        fault: any_fault,
        fault_kind: fk,
        rptr_after: u32:0,
        fetch_addr: u64:0,
    }
}

// Check BAR0 MMIO register write lock (RING_BASE/SIZE outside IDLE; PROT_TABLE outside IDLE or open sessions).
pub fn cp_check_reg_write_lock(
    reg_addr: u17, fsm: CpCtlFsm, prot_sess_open: bool,
) -> u4 {
    let is_ring_cfg = (reg_addr == gpu_types::GHCI_REG_RING_BASE_LO) ||
                      (reg_addr == gpu_types::GHCI_REG_RING_BASE_HI) ||
                      (reg_addr == gpu_types::GHCI_REG_RING_SIZE);
    let is_prot_cfg = (reg_addr == gpu_types::GHCI_REG_PROT_TABLE_LO) ||
                      (reg_addr == gpu_types::GHCI_REG_PROT_TABLE_HI);
    let is_wdt_cfg = reg_addr == gpu_types::GHCI_REG_WDT_CYCLES;
    if is_ring_cfg && (fsm != CpCtlFsm::IDLE) {
        gpu_types::GHCI_FAULT_KIND_LOCKED_REG
    } else if is_prot_cfg && ((fsm != CpCtlFsm::IDLE) || prot_sess_open) {
        gpu_types::GHCI_FAULT_KIND_LOCKED_REG
    } else if is_wdt_cfg && (fsm != CpCtlFsm::IDLE) && (fsm != CpCtlFsm::RUNNING) {
        gpu_types::GHCI_FAULT_KIND_LOCKED_REG
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Check secondary command buffer (CMD_EXECUTE_COMMANDS 0x32) privilege & nesting rules (ghci-1.1.md §7.3).
pub fn cp_check_secondary_opcode(opcode: u8, flags: u16) -> u4 {
    let is_vm_sess_cfg = (opcode >= u8:0x10) && (opcode <= u8:0x18);
    let is_fence = (opcode == gpu_types::GHCI_CMD_FENCE) || (opcode == gpu_types::GHCI_CMD_WAIT_FENCE);
    let is_host_ts = (opcode == gpu_types::GHCI_CMD_WRITE_TIMESTAMP) && (flags[0:1] == u1:1);
    let is_disp = (opcode >= u8:0x50) && (opcode <= u8:0x57);
    if opcode == gpu_types::GHCI_CMD_EXECUTE_COMMANDS {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if is_vm_sess_cfg || is_fence || is_host_ts || is_disp {
        gpu_types::GHCI_FAULT_KIND_PROT_FAULT
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Return true if session_id is an isolated client session (0x0001..0xFFFE, never sets STATUS.FAULTED).
pub fn cp_is_client_session(session_id: u16) -> bool {
    (session_id >= u16:1) && (session_id <= u16:0xFFFE)
}

//
// GHCI 1.1 Capability Block Format Version 2 & CMD_QUERY_CAPS (§3.2.5, §7.3)
//

// Compute FMT2_FIRST_REG = 32 + ((fmt_count + 1) & ~1).
pub fn cp_fmt2_first_reg(fmt_count: u16) -> u16 {
    u16:32 + ((fmt_count + u16:1) & u16:0xFFFE)
}

// Compute CAP_DWORDS for Block Format Version 2.
pub fn cp_cap_dwords_v2(fmt_count: u16) -> u16 {
    cp_fmt2_first_reg(fmt_count) + (u16:2 * fmt_count)
}

// Build Capability Block Word 1 (GHCI_CAP_WORD_BLOCK_INFO) for Version 2.
pub fn cp_query_caps_word1(fmt_count: u16) -> u32 {
    let dwords = cp_cap_dwords_v2(fmt_count);
    ((dwords as u32) << u32:16) | (gpu_types::GHCI_CAP_BLOCK_FMT_VER2 as u32)
}

// Build default CpCapConfig from compile-time gpu_types::CFG_* constants.
pub fn cp_default_cap_config() -> CpCapConfig {
    CpCapConfig {
        fmt_count: if gpu_types::CFG_ENABLE_SAMPLER_YCBCR {
            gpu_types::GHCI_CAP_OPT_FMT_COUNT
        } else if gpu_types::CFG_ENABLE_ASTC_HDR {
            u16:206
        } else if gpu_types::CFG_ENABLE_ASTC {
            u16:188
        } else {
            gpu_types::GHCI_CAP_STD_FMT_COUNT
        },
        max_color_attachments: gpu_types::CFG_ROP_MRT_COUNT as u4,
        max_viewports: gpu_types::CFG_MAX_VIEWPORTS,
        max_fb_layers: gpu_types::CFG_MAX_FB_LAYERS,
        max_tex_depth_3d: u16:256,
        num_su: gpu_types::CFG_NSU,
        cap_vk13_profile: gpu_types::CFG_VK13_PROFILE && gpu_types::CFG_VK13_PREREQS_OK,
        cap_sync2: gpu_types::CFG_ENABLE_SYNC2,
        cap_depth_bounds: gpu_types::CFG_ENABLE_DEPTH_BOUNDS,
        cap_dynamic_rendering: gpu_types::CFG_ENABLE_DYNAMIC_RENDERING,
        cap_bda: gpu_types::CFG_ENABLE_BDA && (gpu_types::CFG_GPU_VA_BITS > u8:32),
        cap_draw_indirect_count: gpu_types::CFG_ENABLE_DRAW_INDIRECT_COUNT && gpu_types::CFG_HAS_INDIRECT_DRAW,
        cap_mirror_clamp_to_edge: gpu_types::CFG_ENABLE_MIRROR_CLAMP_TO_EDGE,
        cap_separate_ds_layouts: gpu_types::CFG_ENABLE_SEPARATE_DS_LAYOUTS,
        cap_terminate_inv: gpu_types::CFG_ENABLE_TERMINATE_INVOCATION,
        cap_demote_helper: gpu_types::CFG_ENABLE_DEMOTE_HELPER,
        cap_storage_16bit: gpu_types::CFG_ENABLE_STORAGE_16BIT,
        cap_storage_8bit: gpu_types::CFG_ENABLE_STORAGE_8BIT,
        cap_shader_int8: gpu_types::CFG_ENABLE_SHADER_INT8,
        cap_shader_int64_atomic: gpu_types::CFG_ENABLE_INT64_ATOMIC,
        cap_shader_int_dot_product: gpu_types::CFG_ENABLE_INT_DOT_PRODUCT,
        cap_astc: gpu_types::CFG_ENABLE_ASTC,
        cap_astc_hdr: gpu_types::CFG_ENABLE_ASTC_HDR && gpu_types::CFG_ENABLE_ASTC,
        cap_sampler_minmax: gpu_types::CFG_ENABLE_SAMPLER_MINMAX,
        cap_sampler_ycbcr: gpu_types::CFG_ENABLE_SAMPLER_YCBCR,
        cap_inline_ubo: gpu_types::CFG_ENABLE_INLINE_UNIFORM_BLOCK,
        cap_zero_init_wgm: gpu_types::CFG_ENABLE_ZERO_INIT_WG_MEM,
        cap_multiview: gpu_types::CFG_ENABLE_MULTIVIEW,
        cap_protected_memory: gpu_types::CFG_ENABLE_PROTECTED_MEMORY &&
                              (gpu_types::CFG_CAP_MMU || gpu_types::CFG_PROT_ACTIVE),
        cap_vulkan_memory_model: gpu_types::CFG_ENABLE_VULKAN_MEMORY_MODEL,
        cap_subgroup_size_ctrl: gpu_types::CFG_ENABLE_SUBGROUP_SIZE_CONTROL,
        cap_disp_protected: gpu_types::CFG_HAS_DISP && gpu_types::CFG_ENABLE_PROTECTED_MEMORY &&
                            gpu_types::CFG_ENABLE_DISP_PROTECTED,
        cap_non_uniform_tex_idx: gpu_types::CFG_ENABLE_NON_UNIFORM_TEX_IDX,
        cap_tessellation: (gpu_types::CFG_NSU > u8:0) && (gpu_types::CFG_SU_LDS_KB >= u8:16),
        cap_geometry_shader: (gpu_types::CFG_NSU > u8:0) && (gpu_types::CFG_SU_LDS_KB >= u8:16),
    }
}

// Gate a CpCapConfig against compile-time gpu_types::CFG_* feature enables.
pub fn cp_gate_caps(caps: CpCapConfig) -> CpCapConfig {
    let eff_vp = if caps.max_viewports > gpu_types::CFG_MAX_VIEWPORTS {
        gpu_types::CFG_MAX_VIEWPORTS
    } else {
        caps.max_viewports
    };
    let eff_layers = if caps.max_fb_layers > gpu_types::CFG_MAX_FB_LAYERS {
        gpu_types::CFG_MAX_FB_LAYERS
    } else {
        caps.max_fb_layers
    };
    CpCapConfig {
        max_viewports: eff_vp,
        max_fb_layers: eff_layers,
        cap_vk13_profile: caps.cap_vk13_profile && gpu_types::CFG_VK13_PROFILE,
        cap_sync2: caps.cap_sync2 && gpu_types::CFG_ENABLE_SYNC2,
        cap_depth_bounds: caps.cap_depth_bounds && gpu_types::CFG_ENABLE_DEPTH_BOUNDS,
        cap_dynamic_rendering: caps.cap_dynamic_rendering && gpu_types::CFG_ENABLE_DYNAMIC_RENDERING,
        cap_bda: caps.cap_bda && gpu_types::CFG_ENABLE_BDA,
        cap_draw_indirect_count: caps.cap_draw_indirect_count && gpu_types::CFG_ENABLE_DRAW_INDIRECT_COUNT,
        cap_mirror_clamp_to_edge: caps.cap_mirror_clamp_to_edge && gpu_types::CFG_ENABLE_MIRROR_CLAMP_TO_EDGE,
        cap_separate_ds_layouts: caps.cap_separate_ds_layouts && gpu_types::CFG_ENABLE_SEPARATE_DS_LAYOUTS,
        cap_terminate_inv: caps.cap_terminate_inv && gpu_types::CFG_ENABLE_TERMINATE_INVOCATION,
        cap_demote_helper: caps.cap_demote_helper && gpu_types::CFG_ENABLE_DEMOTE_HELPER,
        cap_storage_16bit: caps.cap_storage_16bit && gpu_types::CFG_ENABLE_STORAGE_16BIT,
        cap_storage_8bit: caps.cap_storage_8bit && gpu_types::CFG_ENABLE_STORAGE_8BIT,
        cap_shader_int8: caps.cap_shader_int8 && gpu_types::CFG_ENABLE_SHADER_INT8,
        cap_shader_int64_atomic: caps.cap_shader_int64_atomic && gpu_types::CFG_ENABLE_INT64_ATOMIC,
        cap_shader_int_dot_product: caps.cap_shader_int_dot_product && gpu_types::CFG_ENABLE_INT_DOT_PRODUCT,
        cap_astc: caps.cap_astc && gpu_types::CFG_ENABLE_ASTC,
        cap_astc_hdr: caps.cap_astc_hdr && gpu_types::CFG_ENABLE_ASTC_HDR,
        cap_sampler_minmax: caps.cap_sampler_minmax && gpu_types::CFG_ENABLE_SAMPLER_MINMAX,
        cap_sampler_ycbcr: caps.cap_sampler_ycbcr && gpu_types::CFG_ENABLE_SAMPLER_YCBCR,
        cap_inline_ubo: caps.cap_inline_ubo && gpu_types::CFG_ENABLE_INLINE_UNIFORM_BLOCK,
        cap_zero_init_wgm: caps.cap_zero_init_wgm && gpu_types::CFG_ENABLE_ZERO_INIT_WG_MEM,
        cap_multiview: caps.cap_multiview && gpu_types::CFG_ENABLE_MULTIVIEW,
        cap_protected_memory: caps.cap_protected_memory && gpu_types::CFG_ENABLE_PROTECTED_MEMORY,
        cap_vulkan_memory_model: caps.cap_vulkan_memory_model && gpu_types::CFG_ENABLE_VULKAN_MEMORY_MODEL,
        cap_subgroup_size_ctrl: caps.cap_subgroup_size_ctrl && gpu_types::CFG_ENABLE_SUBGROUP_SIZE_CONTROL,
        cap_disp_protected: caps.cap_disp_protected && gpu_types::CFG_HAS_DISP &&
                            gpu_types::CFG_ENABLE_PROTECTED_MEMORY && gpu_types::CFG_ENABLE_DISP_PROTECTED,
        cap_non_uniform_tex_idx: caps.cap_non_uniform_tex_idx && gpu_types::CFG_ENABLE_NON_UNIFORM_TEX_IDX,
        ..caps
    }
}

// Build Capability Block Word 15 (GHCI_CAP_WORD_FMT_LIMITS).
pub fn cp_query_caps_word15(caps: CpCapConfig) -> u32 {
    let g = cp_gate_caps(caps);
    let vp_m1 = if g.max_viewports == u5:0 { u4:0 } else { (g.max_viewports - u5:1) as u4 };
    let fmt2_first = cp_fmt2_first_reg(g.fmt_count);
    ((fmt2_first as u32) << u32:16) | ((vp_m1 as u32) << u32:4) | (g.max_color_attachments as u32)
}

// Build Capability Block Word 18 (GHCI_CAP_WORD_EXT_CAP_FEATURE2).
pub fn cp_query_caps_word18(caps: CpCapConfig) -> u32 {
    let g = cp_gate_caps(caps);
    (if g.cap_vk13_profile           { u32:1 << u32:0 }  else { u32:0 }) |
    (if g.cap_sync2                  { u32:1 << u32:1 }  else { u32:0 }) |
    (if g.cap_depth_bounds           { u32:1 << u32:2 }  else { u32:0 }) |
    (if g.cap_dynamic_rendering      { u32:1 << u32:3 }  else { u32:0 }) |
    (if g.cap_bda                    { u32:1 << u32:4 }  else { u32:0 }) |
    (if g.cap_draw_indirect_count    { u32:1 << u32:5 }  else { u32:0 }) |
    (if g.cap_mirror_clamp_to_edge   { u32:1 << u32:6 }  else { u32:0 }) |
    (if g.cap_separate_ds_layouts    { u32:1 << u32:7 }  else { u32:0 }) |
    (if g.cap_terminate_inv          { u32:1 << u32:8 }  else { u32:0 }) |
    (if g.cap_demote_helper          { u32:1 << u32:9 }  else { u32:0 }) |
    (if g.cap_storage_16bit          { u32:1 << u32:10 } else { u32:0 }) |
    (if g.cap_storage_8bit           { u32:1 << u32:11 } else { u32:0 }) |
    (if g.cap_shader_int8            { u32:1 << u32:12 } else { u32:0 }) |
    (if g.cap_shader_int64_atomic    { u32:1 << u32:13 } else { u32:0 }) |
    (if g.cap_shader_int_dot_product { u32:1 << u32:14 } else { u32:0 }) |
    (if g.cap_astc_hdr               { u32:1 << u32:15 } else { u32:0 }) |
    (if g.cap_sampler_minmax         { u32:1 << u32:16 } else { u32:0 }) |
    (if g.cap_sampler_ycbcr          { u32:1 << u32:17 } else { u32:0 }) |
    (if g.cap_inline_ubo             { u32:1 << u32:18 } else { u32:0 }) |
    (if g.cap_zero_init_wgm          { u32:1 << u32:19 } else { u32:0 }) |
    (if g.cap_multiview              { u32:1 << u32:20 } else { u32:0 }) |
    (if g.cap_protected_memory       { u32:1 << u32:21 } else { u32:0 }) |
    (if g.cap_vulkan_memory_model    { u32:1 << u32:22 } else { u32:0 }) |
    (if g.cap_subgroup_size_ctrl     { u32:1 << u32:23 } else { u32:0 }) |
    (if g.cap_disp_protected         { u32:1 << u32:24 } else { u32:0 })
}

// Build Capability Block Word 4 ASTC bit (EXT_CAP_FMT0[8]).
pub fn cp_query_caps_word4_astc(caps: CpCapConfig) -> u32 {
    let g = cp_gate_caps(caps);
    if g.cap_astc { u32:1 << u32:8 } else { u32:0 }
}

// Validate GHCI 1.1 capability invariants (§16.1 baseline, ASTC HDR => ASTC, BDA == VA>32, PROT/MMU mutex).
pub fn cp_validate_caps_invariants(caps: CpCapConfig) -> bool {
    let g = cp_gate_caps(caps);
    let astc_ok = !g.cap_astc_hdr || g.cap_astc;
    let mv_ok = !g.cap_multiview || g.max_fb_layers >= u16:6;
    let bda_ok = g.cap_bda == (gpu_types::CFG_GPU_VA_BITS > u8:32);
    let dic_ok = g.cap_draw_indirect_count == gpu_types::CFG_HAS_INDIRECT_DRAW;
    let su_baseline_ok = (g.num_su == u8:0) ||
                         (g.cap_mirror_clamp_to_edge && g.cap_separate_ds_layouts &&
                          g.cap_terminate_inv && g.cap_demote_helper && g.cap_subgroup_size_ctrl);
    let pm_ok = !g.cap_protected_memory || (gpu_types::CFG_CAP_MMU || gpu_types::CFG_PROT_ACTIVE);
    let disp_prot_ok = !g.cap_disp_protected || (gpu_types::CFG_HAS_DISP && g.cap_protected_memory);
    let mmu_prot_mutex = !(gpu_types::CFG_CAP_MMU && gpu_types::CFG_PROT_ACTIVE);
    let vk13_ok = !g.cap_vk13_profile || gpu_types::CFG_VK13_PREREQS_OK;
    let fmt_astc_ok = !g.cap_astc || g.fmt_count >= u16:188;
    let fmt_hdr_ok = !g.cap_astc_hdr || g.fmt_count >= u16:206;
    let fmt_ycbcr_ok = !g.cap_sampler_ycbcr || g.fmt_count >= u16:214;
    astc_ok && mv_ok && bda_ok && dic_ok && su_baseline_ok && pm_ok && disp_prot_ok &&
    mmu_prot_mutex && vk13_ok && fmt_astc_ok && fmt_hdr_ok && fmt_ycbcr_ok
}

// Build Capability Block Word 26 (GHCI_CAP_WORD_DESC_LIMITS) with CAP_NON_UNIFORM_TEX_IDX.
pub fn cp_query_caps_word26(caps: CpCapConfig) -> u32 {
    let g = cp_gate_caps(caps);
    let nu_bit = if g.cap_non_uniform_tex_idx { u32:1 << u32:20 } else { u32:0 };
    // Standard descriptor limits: MAX_DESCRIPTOR_SETS=8, DESC_CACHE=32, INDEX_BITS=13
    nu_bit | (u32:13 << u32:16) | (u32:32 << u32:8) | u32:8
}

// Build Capability Block Word 31 (GHCI_CAP_WORD_TEX_LIMITS_3D) with MAX_FB_LAYERS_M1.
pub fn cp_query_caps_word31(caps: CpCapConfig) -> u32 {
    let g = cp_gate_caps(caps);
    let fb_m1 = if g.max_fb_layers == u16:0 { u12:0 } else { (g.max_fb_layers - u16:1) as u12 };
    ((fb_m1 as u32) << u32:16) | (g.max_tex_depth_3d as u32)
}

// Verify LINEAR >= OPTIMAL across all 9 format feature bits [8:0] in FMT[id].
pub fn cp_fmt_valid_linear_ge_opt(fmt32: u32) -> bool {
    let opt = fmt32[0:9];
    let lin = fmt32[9:18];
    (lin & opt) == opt
}

// Verify LINEAR >= OPTIMAL across all 12 extended format feature bits in FMT2[id].
pub fn cp_fmt2_valid_linear_ge_opt(ext_opt: u12, ext_lin: u12) -> bool {
    (ext_lin & ext_opt) == ext_opt
}

// Construct 64-bit FMT2[id] entry guaranteeing FMT2[31:0] == FMT[id].
pub fn cp_build_fmt2(fmt32: u32, ext_opt: u12, ext_lin: u12, ext_buf: u4) -> u64 {
    (fmt32 as u64) |
    ((ext_opt as u64) << u64:32) |
    ((ext_lin as u64) << u64:44) |
    ((ext_buf as u64) << u64:56)
}

// Validate CMD_QUERY_CAPS (0x15) arguments and compute bytes written.
pub fn cp_query_caps_bytes(
    dst_pa_lo: u32,
    dst_bytes: u32,
    cap_dwords: u16,
    is_secondary: bool,
) -> (u4, u32) {
    if is_secondary {
        (gpu_types::GHCI_FAULT_KIND_PROT_FAULT, u32:0)
    } else if dst_pa_lo[0:6] != u6:0 || dst_bytes < u32:64 || dst_bytes[0:6] != u6:0 {
        (gpu_types::GHCI_FAULT_KIND_INVALID_OP, u32:0)
    } else {
        let cap_bytes = (cap_dwords as u32) * u32:4;
        let written = if dst_bytes < cap_bytes { dst_bytes } else { cap_bytes };
        (gpu_types::GHCI_FAULT_KIND_NONE, written)
    }
}

//
// GHCI 1.1 Viewport / Scissor & Extended Dynamic State 1/2 (§7.3)
//

// Validate CMD_SET_VIEWPORT (0x24) or CMD_SET_SCISSOR (0x25) multi-entry packet.
pub fn cp_validate_vp_scissor(
    is_scissor: bool,
    flags: u16,
    hdr_dwords: u9,
    max_viewports: u5,
) -> CpVpScissorOut {
    let eff_max_vp = if max_viewports > gpu_types::CFG_MAX_VIEWPORTS {
        gpu_types::CFG_MAX_VIEWPORTS
    } else {
        max_viewports
    };
    let first = flags[0:4];
    let count = (flags[4:8] as u5) + u5:1;
    let set_count = flags[8:9] == u1:1;
    let rsvd = flags[9:16];
    let per_entry = if is_scissor { u9:4 } else { u9:6 };
    let expected_dw = u9:1 + per_entry * (count as u9);

    if hdr_dwords != expected_dw {
        CpVpScissorOut {
            fault_kind: gpu_types::GHCI_FAULT_KIND_BAD_REG,
            first: first,
            count: count,
            set_count: set_count,
            new_active_count: u5:0,
        }
    } else if rsvd != u7:0 || (set_count && first != u4:0) ||
              ((first as u5) + count > eff_max_vp) {
        CpVpScissorOut {
            fault_kind: gpu_types::GHCI_FAULT_KIND_INVALID_OP,
            first: first,
            count: count,
            set_count: set_count,
            new_active_count: u5:0,
        }
    } else {
        CpVpScissorOut {
            fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
            first: first,
            count: count,
            set_count: set_count,
            new_active_count: if set_count { count } else { u5:0 },
        }
    }
}

// Return default-initialized CpDynamicState.
pub fn cp_init_dynamic_state() -> CpDynamicState {
    CpDynamicState {
        min_depth_bounds: u32:0x00000000,
        max_depth_bounds: u32:0x3F800000,
        depth_bounds_test_en: false,
        cull_mode: u2:0,
        front_face_cw: false,
        depth_bias_en: false,
        rasterizer_discard_en: false,
        topology: u3:3,
        adj_topology: u4:0,
        prim_restart_en: false,
        depth_test_en: false,
        depth_write_en: false,
        depth_compare_op: gpu_types::CMP_LESS,
        stencil_test_en: false,
        stencil_front_op: u12:0,
        stencil_back_op: u12:0,
        vertex_strides: u32[16]:[u32:0, ...],
        viewport_count: u5:1,
        scissor_count: u5:1,
        ycbcr_table_va: u64:0,
    }
}

// Apply CMD_SET_DYNAMIC_STATE (0x26) for GHCI 1.1 state_ids with explicit EDS gate.
pub fn cp_apply_dynamic_state_cfg(
    st: CpDynamicState,
    caps: CpCapConfig,
    state_id: u8,
    dw1: u32,
    dw2: u32,
    dw3: u32,
    enable_eds: bool,
) -> CpDynStateOut {
    let g = cp_gate_caps(caps);
    match state_id {
        gpu_types::GHCI_DYN_STATE_DEPTH_BOUNDS => {
            let upd_bounds = dw3[0:1] == u1:1;
            let upd_enable = dw3[1:2] == u1:1;
            let en = dw3[8:9] == u1:1;
            if upd_enable && en && !g.cap_depth_bounds {
                CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT }
            } else {
                let next_st = CpDynamicState {
                    min_depth_bounds: if upd_bounds { dw1 } else { st.min_depth_bounds },
                    max_depth_bounds: if upd_bounds { dw2 } else { st.max_depth_bounds },
                    depth_bounds_test_en: if upd_enable { en } else { st.depth_bounds_test_en },
                    ..st
                };
                CpDynStateOut { state: next_st, fault_kind: gpu_types::GHCI_FAULT_KIND_NONE }
            }
        },
        gpu_types::GHCI_DYN_STATE_RASTER_EXT => {
            if !enable_eds {
                CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT }
            } else {
                let mask = dw1[0:4];
                let next_st = CpDynamicState {
                    cull_mode: if mask[0:1] == u1:1 { dw2[0:2] } else { st.cull_mode },
                    front_face_cw: if mask[1:2] == u1:1 { dw2[2:3] == u1:1 } else { st.front_face_cw },
                    rasterizer_discard_en: if mask[2:3] == u1:1 { dw2[14:15] == u1:1 } else { st.rasterizer_discard_en },
                    depth_bias_en: if mask[3:4] == u1:1 { dw2[5:6] == u1:1 } else { st.depth_bias_en },
                    ..st
                };
                CpDynStateOut { state: next_st, fault_kind: gpu_types::GHCI_FAULT_KIND_NONE }
            }
        },
        gpu_types::GHCI_DYN_STATE_PRIMITIVE_EXT => {
            if !enable_eds {
                CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT }
            } else {
                let mask = dw1[0:2];
                let topo = dw2[0:3];
                let restart = dw2[3:4] == u1:1;
                let adj = dw2[4:8];
                let topo_upd = mask[0:1] == u1:1;
                let adj_valid = adj == u4:0 || (adj >= u4:6 && adj <= u4:9);
                let topo_valid = topo != u3:6;
                if topo_upd && (!adj_valid || !topo_valid || (adj != u4:0 && topo != u3:0)) {
                    CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_INVALID_OP }
                } else if topo_upd && adj != u4:0 && !g.cap_geometry_shader {
                    CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT }
                } else if topo_upd && adj == u4:0 && topo == u3:7 && !g.cap_tessellation {
                    CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT }
                } else {
                    let next_st = CpDynamicState {
                        topology: if topo_upd { topo } else { st.topology },
                        adj_topology: if topo_upd { adj } else { st.adj_topology },
                        prim_restart_en: if mask[1:2] == u1:1 { restart } else { st.prim_restart_en },
                        ..st
                    };
                    CpDynStateOut { state: next_st, fault_kind: gpu_types::GHCI_FAULT_KIND_NONE }
                }
            }
        },
        gpu_types::GHCI_DYN_STATE_DEPTH_EXT => {
            if !enable_eds {
                CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT }
            } else {
                let mask = dw1[0:3];
                let next_st = CpDynamicState {
                    depth_test_en: if mask[0:1] == u1:1 { dw2[0:1] == u1:1 } else { st.depth_test_en },
                    depth_write_en: if mask[1:2] == u1:1 { dw2[1:2] == u1:1 } else { st.depth_write_en },
                    depth_compare_op: if mask[2:3] == u1:1 { dw2[2:5] } else { st.depth_compare_op },
                    ..st
                };
                CpDynStateOut { state: next_st, fault_kind: gpu_types::GHCI_FAULT_KIND_NONE }
            }
        },
        gpu_types::GHCI_DYN_STATE_STENCIL_EXT => {
            if !enable_eds {
                CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT }
            } else {
                let mask = dw1[0:3];
                let next_st = CpDynamicState {
                    stencil_test_en: if mask[0:1] == u1:1 { dw2[5:6] == u1:1 } else { st.stencil_test_en },
                    stencil_front_op: if mask[1:2] == u1:1 { dw2[6:18] } else { st.stencil_front_op },
                    stencil_back_op: if mask[2:3] == u1:1 { dw2[18:30] } else { st.stencil_back_op },
                    ..st
                };
                CpDynStateOut { state: next_st, fault_kind: gpu_types::GHCI_FAULT_KIND_NONE }
            }
        },
        gpu_types::GHCI_DYN_STATE_VERTEX_STRIDE => {
            if !enable_eds {
                CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT }
            } else {
                let binding = dw1[0:4];
                if dw1[4:32] != u28:0 || dw2 > u32:4095 || dw3 != u32:0 {
                    CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_INVALID_OP }
                } else {
                    let next_strides = update(st.vertex_strides, binding, dw2);
                    let next_st = CpDynamicState { vertex_strides: next_strides, ..st };
                    CpDynStateOut { state: next_st, fault_kind: gpu_types::GHCI_FAULT_KIND_NONE }
                }
            }
        },
        gpu_types::GHCI_DYN_STATE_VP_SCISSOR_COUNT => {
            if !enable_eds {
                CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT }
            } else {
                let upd_vp = dw1[0:1] == u1:1;
                let upd_sc = dw1[1:2] == u1:1;
                let vp_cnt = dw2[0:8] as u32;
                let sc_cnt = dw2[8:16] as u32;
                let max_vp = g.max_viewports as u32;
                let vp_bad = upd_vp && (vp_cnt == u32:0 || vp_cnt > max_vp);
                let sc_bad = upd_sc && (sc_cnt == u32:0 || sc_cnt > max_vp);
                if dw1[2:32] != u30:0 || dw2[16:32] != u16:0 || dw3 != u32:0 || vp_bad || sc_bad {
                    CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_INVALID_OP }
                } else {
                    let next_st = CpDynamicState {
                        viewport_count: if upd_vp { vp_cnt as u5 } else { st.viewport_count },
                        scissor_count: if upd_sc { sc_cnt as u5 } else { st.scissor_count },
                        ..st
                    };
                    CpDynStateOut { state: next_st, fault_kind: gpu_types::GHCI_FAULT_KIND_NONE }
                }
            }
        },
        gpu_types::GHCI_DYN_STATE_YCBCR_TABLE => {
            if !g.cap_sampler_ycbcr {
                CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT }
            } else {
                let va = ((dw2 as u64) << u64:32) | (dw1 as u64);
                if va[0:6] != u6:0 || dw3 != u32:0 {
                    CpDynStateOut { state: st, fault_kind: gpu_types::GHCI_FAULT_KIND_INVALID_OP }
                } else {
                    let next_st = CpDynamicState { ycbcr_table_va: va, ..st };
                    CpDynStateOut { state: next_st, fault_kind: gpu_types::GHCI_FAULT_KIND_NONE }
                }
            }
        },
        _ => {
            // GHCI 1.0 dynamic state_ids (0x01..0x04, 0x07..0x0E, 0x10) remain valid (§7.3)
            let is_ghci10 = ((state_id >= u8:0x01) && (state_id <= u8:0x04)) ||
                            ((state_id >= u8:0x07) && (state_id <= u8:0x0E)) ||
                            (state_id == u8:0x10);
            CpDynStateOut {
                state: st,
                fault_kind: if is_ghci10 { gpu_types::GHCI_FAULT_KIND_NONE }
                            else { gpu_types::GHCI_FAULT_KIND_INVALID_OP },
            }
        },
    }
}

// Apply CMD_SET_DYNAMIC_STATE (0x26) for GHCI 1.1 state_ids (0x05, 0x11..0x17).
pub fn cp_apply_dynamic_state(
    st: CpDynamicState,
    caps: CpCapConfig,
    state_id: u8,
    dw1: u32,
    dw2: u32,
    dw3: u32,
) -> CpDynStateOut {
    cp_apply_dynamic_state_cfg(st, caps, state_id, dw1, dw2, dw3, gpu_types::CFG_ENABLE_EDS)
}

//
// GHCI 1.1 Draw Indirect, Dispatch Base, Barrier2 & RenderPassExt Validation
//

// Validate CMD_DRAW_INDIRECT (0x29) count-buffer capability, alignment, stride, and packet length.
pub fn cp_validate_draw_indirect(
    flags: u16,
    hdr_dwords: u9,
    offset_bytes: u64,
    stride_bytes: u32,
    draw_count: u32,
    count_buf_va: u64,
    cap_indirect_draw: bool,
    cap_draw_indirect_count: bool,
) -> u4 {
    let eff_cap = cap_draw_indirect_count && gpu_types::CFG_ENABLE_DRAW_INDIRECT_COUNT;
    let has_count_buf = flags[1:2] == u1:1;
    let rsvd_flags = flags[2:16] != u14:0;
    let expected_dw = if has_count_buf { u9:8 } else { u9:7 };
    let is_indexed = flags[0:1] == u1:1;
    let min_stride = if is_indexed { u32:20 } else { u32:16 };
    let stride_bad = (draw_count > u32:1) && ((stride_bytes[0:2] != u2:0) || (stride_bytes < min_stride));
    let align_bad = (offset_bytes[0:2] != u2:0) || (has_count_buf && (count_buf_va[0:2] != u2:0));
    if hdr_dwords != expected_dw {
        gpu_types::GHCI_FAULT_KIND_BAD_REG
    } else if !cap_indirect_draw || (has_count_buf && !eff_cap) {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if rsvd_flags || stride_bad || align_bad {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Decode and validate CMD_DISPATCH_BASE (0x2F) with explicit enable gate.
pub fn cp_decode_dispatch_base_cfg(
    base_x: u32,
    base_y: u32,
    base_z: u32,
    cnt_x: u32,
    cnt_y: u32,
    cnt_z: u32,
    num_su: u8,
    enable_dispatch_base: bool,
) -> CpDispatchBaseOut {
    let sum_x = (base_x as u64) + (cnt_x as u64);
    let sum_y = (base_y as u64) + (cnt_y as u64);
    let sum_z = (base_z as u64) + (cnt_z as u64);
    let oob = (sum_x > u64:65535) || (sum_y > u64:65535) || (sum_z > u64:65535);
    let fault = if !enable_dispatch_base || num_su == u8:0 {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if oob {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    };
    CpDispatchBaseOut {
        fault_kind: fault,
        wg_base_x: base_x,
        wg_base_y: base_y,
        wg_base_z: base_z,
        nwg_x: cnt_x,
        nwg_y: cnt_y,
        nwg_z: cnt_z,
    }
}

// Decode and validate CMD_DISPATCH_BASE (0x2F) across all 3 axes (64-bit base + count <= 65535).
pub fn cp_decode_dispatch_base(
    base_x: u32,
    base_y: u32,
    base_z: u32,
    cnt_x: u32,
    cnt_y: u32,
    cnt_z: u32,
    num_su: u8,
) -> CpDispatchBaseOut {
    cp_decode_dispatch_base_cfg(
        base_x, base_y, base_z, cnt_x, cnt_y, cnt_z, num_su,
        gpu_types::CFG_ENABLE_DISPATCH_BASE,
    )
}

// Decode CMD_BARRIER2 (0x38) and derive AUTO_CACHE_OPS cache maintenance flags.
pub fn cp_decode_barrier2(
    src_stage: u64,
    dst_stage: u64,
    src_access: u64,
    dst_access: u64,
    cache_flags: u32,
    cap_sync2: bool,
) -> CpBarrier2Out {
    let eff_sync2 = cap_sync2 && gpu_types::CFG_ENABLE_SYNC2;
    let rsvd_stages = (src_stage & BARRIER2_STAGE_RESERVED_MASK) != u64:0 ||
                      (dst_stage & BARRIER2_STAGE_RESERVED_MASK) != u64:0;
    let rsvd_acc = (src_access & BARRIER2_ACC_RESERVED_MASK) != u64:0 ||
                   (dst_access & BARRIER2_ACC_RESERVED_MASK) != u64:0;
    let rsvd_cf = cache_flags[9:32] != u23:0;
    let explicit_ops = (cache_flags[0:7] as u8) |
                       (if cache_flags[8:9] == u1:1 { BARRIER_FLAG_INVAL_L2 } else { u8:0 });

    if !eff_sync2 {
        CpBarrier2Out {
            fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT,
            effective_cache_ops: u8:0,
        }
    } else if rsvd_stages || rsvd_acc || rsvd_cf {
        CpBarrier2Out {
            fault_kind: gpu_types::GHCI_FAULT_KIND_INVALID_OP,
            effective_cache_ops: u8:0,
        }
    } else if cache_flags[7:8] == u1:0 {
        CpBarrier2Out {
            fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
            effective_cache_ops: explicit_ops,
        }
    } else {
        let any_gpu_write = BARRIER2_ACC_STORAGE_WRITE | BARRIER2_ACC_COLOR_WRITE |
                            BARRIER2_ACC_DS_WRITE | BARRIER2_ACC_XFER_WRITE | BARRIER2_ACC_MEM_WRITE;
        let any_write = any_gpu_write | BARRIER2_ACC_HOST_WRITE;
        let src_has_gpu_w = (src_access & any_gpu_write) != u64:0;
        let src_has_any_w = (src_access & any_write) != u64:0;

        let flush_l1 = if (src_access & (BARRIER2_ACC_STORAGE_WRITE | BARRIER2_ACC_MEM_WRITE)) != u64:0 {
            BARRIER_FLAG_FLUSH_L1_DATA
        } else {
            u8:0
        };
        let flush_l2 = if src_has_gpu_w &&
                          (((dst_access & BARRIER2_ACC_HOST_READ) != u64:0) ||
                           ((dst_stage & BARRIER2_STAGE_HOST) != u64:0)) {
            BARRIER_FLAG_FLUSH_L2
        } else {
            u8:0
        };
        let inval_l2 = if (src_access & BARRIER2_ACC_HOST_WRITE) != u64:0 {
            BARRIER_FLAG_INVAL_L2
        } else {
            u8:0
        };
        let inval_l1_targets = BARRIER2_ACC_INDIRECT_READ | BARRIER2_ACC_INDEX_READ |
                               BARRIER2_ACC_VTX_ATTR_READ | BARRIER2_ACC_UNIFORM_READ |
                               BARRIER2_ACC_STORAGE_READ | BARRIER2_ACC_XFER_READ |
                               BARRIER2_ACC_MEM_READ;
        let inval_l1 = if src_has_any_w && ((dst_access & inval_l1_targets) != u64:0) {
            BARRIER_FLAG_INVAL_L1_DATA
        } else {
            u8:0
        };
        let inval_tex = if src_has_any_w &&
                           ((dst_access & (BARRIER2_ACC_SAMPLED_READ | BARRIER2_ACC_INPUT_ATTACH_READ |
                                           BARRIER2_ACC_MEM_READ)) != u64:0) {
            BARRIER_FLAG_INVAL_TEX
        } else {
            u8:0
        };
        let inval_desc = if src_has_any_w && ((dst_access & BARRIER2_ACC_DESC_READ) != u64:0) {
            BARRIER_FLAG_INVAL_DESCRIPTOR
        } else {
            u8:0
        };
        CpBarrier2Out {
            fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
            effective_cache_ops: explicit_ops | flush_l1 | flush_l2 | inval_l2 | inval_l1 | inval_tex | inval_desc,
        }
    }
}

// Check if a D/S resolve mode is valid in GHCI 1.1 (NONE=0, SAMPLE_ZERO=1, MIN=3, MAX=4).
fn cp_ds_resolve_mode_valid(mode: u3) -> bool {
    mode == gpu_types::GHCI_RESOLVE_NONE ||
    mode == gpu_types::GHCI_RESOLVE_SAMPLE_ZERO ||
    mode == gpu_types::GHCI_RESOLVE_MIN ||
    mode == gpu_types::GHCI_RESOLVE_MAX
}

// Round up byte size to 64-byte alignment.
fn roundup64(x: u32) -> u32 {
    (x + u32:63) & u32:0xFFFF_FFC0
}

// Validate GhciPipelineState.dw15[20:17] (fs_depth_export, fs_side_effects, fs_force_early_tests) per §8.2, §12.11, §16.1.
pub fn cp_validate_pso_dw15(dw15: u32, fs_depth_export: bool) -> u4 {
    let rsvd_hi = dw15[21:32] != u11:0;
    let force_early = (dw15 & gpu_types::GHCI_PSO_DW15_FS_FORCE_EARLY_TESTS) != u32:0;
    let depth_exp = fs_depth_export || ((dw15 & gpu_types::GHCI_PSO_DW15_FS_DEPTH_EXPORT) != u32:0);
    if rsvd_hi || (force_early && depth_exp) {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Validate GhciRenderPassDescExt with explicit D/S resolve enable gate.
pub fn cp_validate_render_pass_ext_cfg(
    rp: gpu_types::GhciRenderPassDescExt,
    caps: CpCapConfig,
    enable_ds_resolve: bool,
) -> u4 {
    let g = cp_gate_caps(caps);
    let has_ext = (rp.rp_flags & gpu_types::GHCI_RP_FLAG_HAS_EXT) != u8:0;
    let dyn_ren = (rp.rp_flags & gpu_types::GHCI_RP_FLAG_DYNAMIC_RENDERING) != u8:0;
    let rsvd_flags = rp.rp_flags[2:8] != u6:0;
    let layers_bad = rp.layers == u16:0 || rp.layers > g.max_fb_layers;
    let dsr = rp.depth_stencil_resolve;
    let area_bad = (((rp.render_area_x as u32) + (rp.render_area_w as u32)) > (rp.width as u32)) ||
                   (((rp.render_area_y as u32) + (rp.render_area_h as u32)) > (rp.height as u32));
    let col_ops_bad = for (i, acc): (u32, bool) in u32:0..u32:8 {
        acc || (rp.color_load_op[i] == u2:3) || (rp.color_store_op[i] == u2:3)
    }(false);
    let ops_bad = col_ops_bad || (rp.ds_load_op == u2:3) || (rp.ds_store_op == u2:3) ||
                  (rp.stencil_load_op == u2:3) || (rp.stencil_store_op == u2:3);

    if dyn_ren && !g.cap_dynamic_rendering {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if has_ext && dsr.resolve_va != u64:0 && (!enable_ds_resolve || !gpu_types::CFG_ENABLE_MSAA) {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if has_ext && rp.view_mask != u32:0 && !g.cap_multiview {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if has_ext && rp.view_mask != u32:0 && g.cap_multiview &&
              (rp.layers == u16:0 || (rp.layers < u16:32 && (rp.view_mask >> (rp.layers as u32)) != u32:0)) {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if rsvd_flags || layers_bad || (rp.layers > u16:1 && !has_ext) || area_bad || ops_bad {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if !has_ext {
        gpu_types::GHCI_FAULT_KIND_NONE
    } else {
        let is_depth_only = (dsr.format == gpu_types::GHCI_FMT_D16_UNORM) ||
                            (dsr.format == gpu_types::GHCI_FMT_X8D24_UNORM_P32) ||
                            (dsr.format == gpu_types::GHCI_FMT_D32_SFLOAT);
        let is_stencil_only = dsr.format == gpu_types::GHCI_FMT_S8_UINT;
        let dsr_aspect_bad = (is_depth_only && dsr.stencil_resolve_mode != u3:0) ||
                             (is_stencil_only && dsr.depth_resolve_mode != u3:0);
        let dsr_bad = if dsr.resolve_va == u64:0 {
            dsr.row_pitch_bytes != u32:0 || dsr.format != u8:0 ||
            dsr.depth_resolve_mode != u3:0 || dsr.stencil_resolve_mode != u3:0 ||
            dsr.resolve_modes_rsvd != u2:0 || dsr.mip_level != u8:0 || dsr.base_array_layer != u8:0
        } else {
            rp.samples <= u8:1 ||
            rp.ds_va == u64:0 || dsr.resolve_va[0:6] != u6:0 || dsr.format != rp.ds_format ||
            (dsr.depth_resolve_mode == u3:0 && dsr.stencil_resolve_mode == u3:0) ||
            dsr.resolve_modes_rsvd != u2:0 || dsr.mip_level != u8:0 || dsr.base_array_layer != u8:0 ||
            !cp_ds_resolve_mode_valid(dsr.depth_resolve_mode) ||
            !cp_ds_resolve_mode_valid(dsr.stencil_resolve_mode) ||
            dsr_aspect_bad
        };
        let ds_stride_bad = if rp.ds_va == u64:0 {
            rp.ds_layer_stride_bytes != u32:0
        } else if rp.ds_layer_stride_bytes != u32:0 {
            rp.ds_layer_stride_bytes[0:6] != u6:0 ||
            rp.ds_layer_stride_bytes < roundup64((rp.ds_height as u32) * rp.ds_row_pitch_bytes) ||
            (((rp.layers as u64) * (rp.ds_layer_stride_bytes as u64)) > u64:0xFFFF_FFFF)
        } else {
            rp.layers > u16:1
        };
        let color_stride_bad = for (i, acc): (u32, bool) in u32:0..u32:8 {
            let st_i = rp.color_layer_stride_bytes[i];
            let bad_i = if rp.color_va[i] == u64:0 {
                st_i != u32:0
            } else if st_i != u32:0 {
                st_i[0:6] != u6:0 ||
                st_i < roundup64((rp.color_height[i] as u32) * rp.color_row_pitch_bytes[i]) ||
                (((rp.layers as u64) * (st_i as u64)) > u64:0xFFFF_FFFF)
            } else {
                rp.layers > u16:1
            };
            acc || bad_i
        }(false);
        let dsr_stride_bad = if dsr.resolve_va == u64:0 {
            rp.ds_resolve_layer_stride_bytes != u32:0
        } else if rp.ds_resolve_layer_stride_bytes != u32:0 {
            rp.ds_resolve_layer_stride_bytes[0:6] != u6:0 ||
            rp.ds_resolve_layer_stride_bytes < roundup64((rp.ds_height as u32) * dsr.row_pitch_bytes) ||
            (((rp.layers as u64) * (rp.ds_resolve_layer_stride_bytes as u64)) > u64:0xFFFF_FFFF)
        } else {
            rp.layers > u16:1
        };
        let res_stride_bad = if rp.resolve_va == u64:0 {
            rp.resolve_layer_stride_bytes != u32:0
        } else if rp.resolve_layer_stride_bytes != u32:0 {
            rp.resolve_layer_stride_bytes[0:6] != u6:0 ||
            rp.resolve_layer_stride_bytes < roundup64((rp.height as u32) * rp.resolve_row_pitch_bytes) ||
            (((rp.layers as u64) * (rp.resolve_layer_stride_bytes as u64)) > u64:0xFFFF_FFFF)
        } else {
            rp.layers > u16:1
        };
        if dsr_bad || ds_stride_bad || color_stride_bad || dsr_stride_bad || res_stride_bad {
            gpu_types::GHCI_FAULT_KIND_INVALID_OP
        } else {
            gpu_types::GHCI_FAULT_KIND_NONE
        }
    }
}

// Validate GhciRenderPassDescExt (rp_flags, layers, D/S resolve, layer strides, view_mask).
pub fn cp_validate_render_pass_ext(
    rp: gpu_types::GhciRenderPassDescExt,
    caps: CpCapConfig,
) -> u4 {
    cp_validate_render_pass_ext_cfg(rp, caps, gpu_types::CFG_ENABLE_DS_RESOLVE)
}

// Validate CMD_LOAD_CONST (0x2D) including GHCI 1.1 Inline Uniform Block flags[0] (up to 64 dwords).
pub fn cp_validate_load_const(
    flags: u16,
    hdr_dwords: u9,
    offset_dwords: u32,
    count_dwords: u32,
    cap_inline_ubo: bool,
) -> u4 {
    let eff_inline_ubo = cap_inline_ubo && gpu_types::CFG_ENABLE_INLINE_UNIFORM_BLOCK;
    let inline_ubo = (flags & gpu_types::GHCI_LOAD_CONST_FLAG_INLINE_UBO) != u16:0;
    let rsvd_flags = flags[1:16] != u15:0;
    let max_count = if inline_ubo { u32:64 } else { u32:32 };
    let end_dwords = (offset_dwords as u64) + (count_dwords as u64);
    if hdr_dwords == u9:0 || (hdr_dwords as u64) != (u64:3 + (count_dwords as u64)) {
        gpu_types::GHCI_FAULT_KIND_BAD_REG
    } else if inline_ubo && !eff_inline_ubo {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if rsvd_flags || count_dwords == u32:0 || count_dwords > max_count ||
              end_dwords > u64:512 {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Validate CMD_SESSION_OPEN (0x12) including flags[0] PROTECTED.
pub fn cp_validate_session_open(
    session_id: u32,
    flags: u32,
    cap_protected_mem: bool,
    has_mmu_or_prot: bool,
) -> u4 {
    let eff_prot = cap_protected_mem && gpu_types::CFG_ENABLE_PROTECTED_MEMORY;
    let is_prot = (flags & gpu_types::GHCI_SESSION_FLAG_PROTECTED) != u32:0;
    let rsvd_flags = flags[1:32] != u31:0;
    let sid_bad = session_id == u32:0 || session_id >= u32:0xFFFF;
    if !has_mmu_or_prot || (is_prot && !eff_prot) {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if rsvd_flags || sid_bad {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Validate CMD_VM_MAP (0x10) flags[5] PROTECTED attribute against session and placement rules.
pub fn cp_validate_vm_map_protected(
    session_id: u32,
    flags: u32,
    is_session_protected: bool,
    is_taking_unowned: bool,
    is_vram: bool,
    has_vram: bool,
    cap_mmu: bool,
    cap_protected_mem: bool,
) -> u4 {
    let eff_prot = cap_protected_mem && gpu_types::CFG_ENABLE_PROTECTED_MEMORY;
    let has_read = flags[0:1] == u1:1;
    let has_write = flags[1:2] == u1:1;
    let has_non_mmu_flags = flags[2:5] != u3:0;
    let is_prot = (flags & gpu_types::GHCI_VM_FLAG_PROTECTED) != u32:0;
    let rsvd_flags = flags[6:32] != u26:0;
    let rsvd_sid = session_id[16:32] != u16:0;
    let sid16 = session_id[0:16];
    let cap_prot = !cap_mmu && gpu_types::CFG_PROT_ACTIVE;
    if is_prot && !eff_prot {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if rsvd_sid || rsvd_flags || (!cap_mmu && !has_read) {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if !cap_mmu && (has_non_mmu_flags || (cap_prot && sid16 == u16:0xFFFF && has_write)) {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if is_prot && (sid16 == u16:0 || sid16 == u16:0xFFFF || !is_session_protected) {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if is_prot && has_vram && !is_vram {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if !cap_mmu && is_session_protected && !is_prot &&
              sid16 != u16:0 && sid16 != u16:0xFFFF && (is_taking_unowned || has_write) {
        // Under CAP_PROT, taking ownership of an unowned range or writable range must set PROTECTED;
        // READ-only sharing of an unprotected/PUBLIC range is allowed (unidirectional isolation).
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// CpFrontEndProc
//

// Command Processor ring-fetch and GHCI 1.1 packet dispatch proc over AMBA NoC (AmbReq/AmbRsp).
pub proc CpFrontEndProc {
    cmd_in: chan<CpFrontEndIn> in;
    disp_out: chan<CpDispatchOut> out;
    amb_req_s: chan<gpu_types::AmbReq> out;
    amb_rsp_r: chan<gpu_types::AmbRsp> in;

    init {
        CpFrontEndState {
            rptr: u32:0,
            retired_pkts: u32:0,
            fault_count: u32:0,
        }
    }

    config(
        cmd_in: chan<CpFrontEndIn> in,
        disp_out: chan<CpDispatchOut> out,
        amb_req_s: chan<gpu_types::AmbReq> out,
        amb_rsp_r: chan<gpu_types::AmbRsp> in,
    ) {
        (cmd_in, disp_out, amb_req_s, amb_rsp_r)
    }

    next(state: CpFrontEndState) {
        let (tok, cmd) = recv(join(), cmd_in);
        let fetch_addr = ring_fetch_addr(cmd.ring_base, state.rptr);
        let avail = ring_available_dwords(state.rptr, cmd.wptr, cmd.ring_size);

        if cmd.halt || ring_empty(state.rptr, cmd.wptr) {
            let idle_out = CpDispatchOut {
                valid: false,
                target_unit: CP_UNIT_NONE,
                op: u8:0,
                flags: u16:0,
                total_dwords: u9:0,
                kick_blt: false,
                kick_draw: false,
                kick_cs: false,
                write_state: false,
                issue_fence: false,
                wait_idle: false,
                skip_pad: false,
                to_cpu: false,
                fault: false,
                fault_kind: CP_FAULT_NONE,
                rptr_after: state.rptr,
                fetch_addr: fetch_addr,
            };
            send(tok, disp_out, idle_out);
            state
        } else {
            // Fetch ring header dword0 over AMBA NoC (AmbReq/AmbRsp)
            let tok = send(tok, amb_req_s, gpu_types::AmbReq {
                write: false,
                line: gpu_types::amb_addr_to_line(fetch_addr),
                be: u32:0xFFFF_FFFF,
                wdata: u32[8]:[u32:0, ...],
                tag: state.retired_pkts[0:8],
                chk: false, tbl: false, slot: u6:0, session: u4:0,
                exec_type: gpu_types::AMB_EXEC_READ,
            });
            let (tok, mrsp) = recv(tok, amb_rsp_r);
            let dw_idx = fetch_addr[2:5];
            let eff_dword0 = if cmd.dword0 != u32:0 { cmd.dword0 } else { mrsp.rdata[dw_idx] };
            let dec = dispatch_ghci_packet(eff_dword0, cmd.has_cpu);
            let need_dw = dec.total_dwords as u32;
            let split_wrap = (state.rptr + need_dw) > cmd.ring_size;

            if mrsp.error {
                let bus_err = CpDispatchOut {
                    kick_blt: false, kick_draw: false, kick_cs: false, write_state: false,
                    issue_fence: false, wait_idle: false, skip_pad: false, to_cpu: false,
                    fault: true,
                    fault_kind: gpu_types::GHCI_FAULT_KIND_AXI_ERROR,
                    target_unit: CP_UNIT_FAULT,
                    rptr_after: state.rptr,
                    fetch_addr: fetch_addr,
                    ..dec
                };
                send(tok, disp_out, bus_err);
                CpFrontEndState { fault_count: state.fault_count + u32:1, ..state }
            } else if (need_dw > avail) || split_wrap {
                // Packet crosses WPTR or splits across ring boundary (§6.2) -> BAD_REG fault
                let ov_out = CpDispatchOut {
                    kick_blt: false, kick_draw: false, kick_cs: false, write_state: false,
                    issue_fence: false, wait_idle: false, skip_pad: false, to_cpu: false,
                    fault: true,
                    fault_kind: CP_FAULT_RING_OVERRUN,
                    target_unit: CP_UNIT_FAULT,
                    rptr_after: state.rptr,
                    fetch_addr: fetch_addr,
                    ..dec
                };
                send(tok, disp_out, ov_out);
                CpFrontEndState {
                    fault_count: state.fault_count + u32:1,
                    ..state
                }
            } else {
                let next_rptr = ring_advance_ptr(state.rptr, need_dw, cmd.ring_size);
                let disp_res = CpDispatchOut {
                    rptr_after: next_rptr,
                    fetch_addr: fetch_addr,
                    ..dec
                };
                send(tok, disp_out, disp_res);
                CpFrontEndState {
                    rptr: next_rptr,
                    retired_pkts: if !dec.fault { state.retired_pkts + u32:1 } else { state.retired_pkts },
                    fault_count: if dec.fault { state.fault_count + u32:1 } else { state.fault_count },
                }
            }
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_cp_ring_ptr_wrap() {
    let ring_size = u32:64;
    assert_eq(ring_empty(u32:10, u32:10), true);
    assert_eq(ring_available_dwords(u32:10, u32:25, ring_size), u32:15);
    // Wrapped: rptr = 60, wptr = 4 -> 4 + 4 = 8 dwords
    assert_eq(ring_available_dwords(u32:60, u32:4, ring_size), u32:8);
    // Advance across wrap boundary: 60 + 6 = 66 -> 2
    assert_eq(ring_advance_ptr(u32:60, u32:6, ring_size), u32:2);
    assert_eq(ring_fetch_addr(u64:0x1000_0000, u32:12), u64:0x1000_0030);
}

#[test]
fn test_cp_packet_dispatch() {
    let dw_nop = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_NOP, u8:1, u16:0);
    let d_nop = dispatch_ghci_packet(dw_nop, true);
    assert_eq(d_nop.target_unit, CP_UNIT_NONE);
    assert_eq(d_nop.total_dwords, u9:1);
    assert_eq(d_nop.fault, false);

    let dw_reg = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_SET_VIEWPORT, u8:7, u16:0);
    let d_reg = dispatch_ghci_packet(dw_reg, true);
    assert_eq(d_reg.write_state, true);
    assert_eq(d_reg.total_dwords, u9:7);

    let dw_draw = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_DRAW_INDEXED, u8:6, u16:0);
    assert_eq(dispatch_ghci_packet(dw_draw, true).kick_draw, true);

    let dw_cs = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_DISPATCH_BASE, u8:7, u16:0);
    assert_eq(dispatch_ghci_packet(dw_cs, true).kick_cs, true);

    let dw_blt = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_RESOLVE_IMAGE, u8:11, u16:0);
    assert_eq(dispatch_ghci_packet(dw_blt, true).kick_blt, true);

    let dw_fence = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_FENCE, u8:6, u16:0);
    assert_eq(dispatch_ghci_packet(dw_fence, true).issue_fence, true);

    let dw_fence_bad = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_FENCE, u8:5, u16:0);
    assert_eq(dispatch_ghci_packet(dw_fence_bad, true).fault_kind, gpu_types::GHCI_FAULT_KIND_BAD_REG);

    let dw_wait = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_BARRIER2, u8:10, u16:0);
    assert_eq(dispatch_ghci_packet(dw_wait, true).wait_idle, true);

    let dw_v = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_BIND_PIPELINE, u8:3, u16:0);
    assert_eq(dispatch_ghci_packet(dw_v, true).to_cpu, true);
    assert_eq(dispatch_ghci_packet(dw_v, false).fault, true);

    let dw_mesh = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_DRAW_MESH_TASKS, u8:4, u16:0);
    assert_eq(dispatch_ghci_packet(dw_mesh, true).fault_kind, gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);

    let dw_unassigned = gpu_types::encode_ghci_pkt_header(u8:0x1A, u8:2, u16:0);
    assert_eq(dispatch_ghci_packet(dw_unassigned, true).fault_kind, gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // Secondary command buffer privilege & nesting checks + BAR0 lock checks
    assert_eq(cp_check_secondary_opcode(gpu_types::GHCI_CMD_VM_MAP, u16:0), gpu_types::GHCI_FAULT_KIND_PROT_FAULT);
    assert_eq(cp_check_secondary_opcode(gpu_types::GHCI_CMD_EXECUTE_COMMANDS, u16:0), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_check_reg_write_lock(gpu_types::GHCI_REG_RING_BASE_LO, CpCtlFsm::RUNNING, false), gpu_types::GHCI_FAULT_KIND_LOCKED_REG);
    assert_eq(cp_check_reg_write_lock(gpu_types::GHCI_REG_PROT_TABLE_LO, CpCtlFsm::IDLE, true), gpu_types::GHCI_FAULT_KIND_LOCKED_REG);
    assert_eq(cp_check_reg_write_lock(gpu_types::GHCI_REG_WDT_CYCLES, CpCtlFsm::RUNNING, false), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_check_reg_write_lock(gpu_types::GHCI_REG_WDT_CYCLES, CpCtlFsm::FAULTED, false), gpu_types::GHCI_FAULT_KIND_LOCKED_REG);
    assert_eq(cp_is_client_session(u16:1), true);
    assert_eq(cp_is_client_session(u16:0), false);
}

#[test_proc]
proc test_cp_frontend_proc {
    terminator: chan<bool> out;
    cmd_p: chan<CpFrontEndIn> out;
    disp_c: chan<CpDispatchOut> in;
    amb_req_r: chan<gpu_types::AmbReq> in;
    amb_rsp_s: chan<gpu_types::AmbRsp> out;

    config(terminator: chan<bool> out) {
        let (cmd_p, cmd_c) = chan<CpFrontEndIn>("cp_cmd");
        let (disp_p, disp_c) = chan<CpDispatchOut>("cp_disp");
        let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
        let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
        spawn CpFrontEndProc(cmd_c, disp_p, amb_req_s, amb_rsp_r);
        (terminator, cmd_p, disp_c, amb_req_r, amb_rsp_s)
    }

    init { () }

    next(_: ()) {
        // 1. Halt -> idle without issuing AmbReq
        let dw_set = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_SET_DYNAMIC_STATE, u8:6, u16:0);
        let c_halt = CpFrontEndIn {
            ring_base: u64:0x2000_0000, ring_size: u32:16, wptr: u32:14,
            dword0: dw_set, has_cpu: true, halt: true,
        };
        let tok = send(join(), cmd_p, c_halt);
        let (tok, d_halt) = recv(tok, disp_c);
        assert_eq(d_halt.valid, false);

        // 2. Normal 6-dw SET_DYNAMIC_STATE decoded from AmbRsp.rdata[0] (dword0 == 0) at rptr=0 -> rptr_after=6
        let c1 = CpFrontEndIn { halt: false, dword0: u32:0, ..c_halt };
        let tok = send(tok, cmd_p, c1);
        let (tok, ar1) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: ar1.tag, rdata: u32[8]:[dw_set, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0], error: false,
        });
        let (tok, d1) = recv(tok, disp_c);
        assert_eq(d1.valid, true);
        assert_eq(d1.write_state, true);
        assert_eq(d1.rptr_after, u32:6);

        // 3. Ring-wrap split packet (rptr=6, size=16, wptr=4, need=12 -> 6+12=18 > 16) -> BAD_REG fault (§6.2), write_state/kicks cleared
        let dw_split = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_BLIT, u8:12, u16:0);
        let tok = send(tok, cmd_p, CpFrontEndIn { wptr: u32:4, dword0: dw_split, ..c1 });
        let (tok, ar2) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: ar2.tag, rdata: u32[8]:[u32:0, ...], error: false,
        });
        let (tok, d_split) = recv(tok, disp_c);
        assert_eq(d_split.fault, true);
        assert_eq(d_split.fault_kind, gpu_types::GHCI_FAULT_KIND_BAD_REG);
        assert_eq(d_split.kick_draw, false);

        // 4. AmbRsp.error == true -> AXI_ERROR fault, write_state cleared
        let tok = send(tok, cmd_p, CpFrontEndIn { wptr: u32:14, dword0: dw_set, ..c1 });
        let (tok, ar3) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: ar3.tag, rdata: u32[8]:[u32:0, ...], error: true,
        });
        let (tok, d_err) = recv(tok, disp_c);
        assert_eq(d_err.fault, true);
        assert_eq(d_err.fault_kind, gpu_types::GHCI_FAULT_KIND_AXI_ERROR);
        assert_eq(d_err.write_state, false);

        send(tok, terminator, true);
    }
}

#[test]
fn test_cp_ghci_1_1_query_caps_and_fmt2() {
    let caps = CpCapConfig {
        fmt_count: u16:160,
        max_color_attachments: u4:8,
        max_viewports: u5:16,
        max_fb_layers: u16:256,
        max_tex_depth_3d: u16:256,
        num_su: u8:4,
        cap_vk13_profile: true,
        cap_sync2: true,
        cap_depth_bounds: true,
        cap_dynamic_rendering: true,
        cap_bda: true,
        cap_draw_indirect_count: true,
        cap_mirror_clamp_to_edge: true,
        cap_separate_ds_layouts: true,
        cap_terminate_inv: true,
        cap_demote_helper: true,
        cap_storage_16bit: false,
        cap_storage_8bit: false,
        cap_shader_int8: false,
        cap_shader_int64_atomic: false,
        cap_shader_int_dot_product: false,
        cap_astc: false,
        cap_astc_hdr: false,
        cap_sampler_minmax: false,
        cap_sampler_ycbcr: false,
        cap_inline_ubo: false,
        cap_zero_init_wgm: false,
        cap_multiview: false,
        cap_protected_memory: false,
        cap_vulkan_memory_model: false,
        cap_subgroup_size_ctrl: true,
        cap_disp_protected: false,
        cap_non_uniform_tex_idx: true,
        cap_tessellation: true,
        cap_geometry_shader: true,
    };

    assert_eq(cp_query_caps_word1(u16:160), u32:0x0200_0002);
    assert_eq(cp_query_caps_word15(caps), u32:0x00C0_00F8);
    assert_eq(cp_query_caps_word18(caps), u32:0x0080_03FF);
    assert_eq(cp_query_caps_word26(caps)[20:21], u1:1);
    assert_eq(cp_query_caps_word31(caps)[16:28], u12:255);

    // LINEAR >= OPTIMAL rule
    assert_eq(cp_fmt_valid_linear_ge_opt(u32:0x0002_0201), true);
    assert_eq(cp_fmt_valid_linear_ge_opt(u32:0x0000_0100), false);

    let f2 = cp_build_fmt2(u32:0x0004_0301, u12:0x003, u12:0x003, u4:0x3);
    assert_eq(f2[0:32], u32:0x0004_0301);
    assert_eq((f2 & gpu_types::FMT2_OPT_TRANSFER_SRC) != u64:0, true);

    let (fk, bytes) = cp_query_caps_bytes(u32:0x1000, u32:4096, u16:512, false);
    assert_eq(fk, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(bytes, u32:2048);

    let (fk_sec, _) = cp_query_caps_bytes(u32:0x1000, u32:4096, u16:512, true);
    assert_eq(fk_sec, gpu_types::GHCI_FAULT_KIND_PROT_FAULT);
}

#[test]
fn test_cp_ghci_1_1_vp_scissor_and_dyn_state() {
    // 2 viewports starting at 1 -> 1 + 6*2 = 13 dwords
    let vp_ok = cp_validate_vp_scissor(false, u16:0x0011, u9:13, u5:16);
    assert_eq(vp_ok.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(vp_ok.first, u4:1);
    assert_eq(vp_ok.count, u5:2);

    // Length mismatch -> BAD_REG
    assert_eq(cp_validate_vp_scissor(false, u16:0x0011, u9:7, u5:16).fault_kind, gpu_types::GHCI_FAULT_KIND_BAD_REG);
    // SET_COUNT with first != 0 -> INVALID_OP
    assert_eq(cp_validate_vp_scissor(true, u16:0x0101, u9:5, u5:16).fault_kind, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    // Exceeds MAX_VIEWPORTS -> INVALID_OP
    assert_eq(cp_validate_vp_scissor(true, u16:0x001F, u9:9, u5:16).fault_kind, gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    let caps_no_db = CpCapConfig {
        fmt_count: u16:160, max_color_attachments: u4:4, max_viewports: u5:16,
        max_fb_layers: u16:256, max_tex_depth_3d: u16:256, num_su: u8:4,
        cap_vk13_profile: true, cap_sync2: true, cap_depth_bounds: false,
        cap_dynamic_rendering: true, cap_bda: false, cap_draw_indirect_count: true,
        cap_mirror_clamp_to_edge: true, cap_separate_ds_layouts: true,
        cap_terminate_inv: false, cap_demote_helper: false,
        cap_storage_16bit: false, cap_storage_8bit: false, cap_shader_int8: false,
        cap_shader_int64_atomic: false, cap_shader_int_dot_product: false,
        cap_astc: false, cap_astc_hdr: false, cap_sampler_minmax: false,
        cap_sampler_ycbcr: false, cap_inline_ubo: false, cap_zero_init_wgm: false,
        cap_multiview: false, cap_protected_memory: false, cap_vulkan_memory_model: false,
        cap_subgroup_size_ctrl: false, cap_disp_protected: false, cap_non_uniform_tex_idx: false,
        cap_tessellation: false, cap_geometry_shader: false,
    };
    let st0 = cp_init_dynamic_state();
    // Enabling depth bounds when CAP_DEPTH_BOUNDS == 0 -> KICK_ABSENT
    let r_db = cp_apply_dynamic_state(st0, caps_no_db, gpu_types::GHCI_DYN_STATE_DEPTH_BOUNDS, u32:0, u32:0x3F800000, u32:0x00000102);
    assert_eq(r_db.fault_kind, gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);

    // Dynamic vertex stride > 4095 (in dw2) -> INVALID_OP, and valid stride in dw2 -> NONE
    let r_vs = cp_apply_dynamic_state(st0, caps_no_db, gpu_types::GHCI_DYN_STATE_VERTEX_STRIDE, u32:2, u32:4096, u32:0);
    assert_eq(r_vs.fault_kind, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    let r_vs_ok = cp_apply_dynamic_state(st0, caps_no_db, gpu_types::GHCI_DYN_STATE_VERTEX_STRIDE, u32:2, u32:32, u32:0);
    assert_eq(r_vs_ok.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(r_vs_ok.state.vertex_strides[2], u32:32);

    // Dynamic viewport/scissor count (dw1 = update_mask, dw2 = {scissor_count[15:8], viewport_count[7:0]})
    let r_vp_cnt = cp_apply_dynamic_state(st0, caps_no_db, gpu_types::GHCI_DYN_STATE_VP_SCISSOR_COUNT, u32:0x3, u32:0x0402, u32:0);
    assert_eq(r_vp_cnt.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(r_vp_cnt.state.viewport_count, u5:2);
    assert_eq(r_vp_cnt.state.scissor_count, u5:4);
    assert_eq(cp_apply_dynamic_state(st0, caps_no_db, gpu_types::GHCI_DYN_STATE_VP_SCISSOR_COUNT, u32:0x1, u32:0x0400, u32:0).fault_kind, gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // Valid dynamic raster (mask[0]=cull, [1]=front, [2]=discard, [3]=depth_bias)
    let r1 = cp_apply_dynamic_state(st0, caps_no_db, gpu_types::GHCI_DYN_STATE_RASTER_EXT, u32:0xF, u32:0x0000_0026, u32:0);
    assert_eq(r1.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(r1.state.cull_mode, u2:2);
    assert_eq(r1.state.front_face_cw, true);
    assert_eq(r1.state.depth_bias_en, true);
    assert_eq(r1.state.rasterizer_discard_en, false);
}

#[test]
fn test_cp_ghci_1_1_dispatch_base_barrier2_and_rp_ext() {
    // Draw indirect count guard
    assert_eq(cp_validate_draw_indirect(u16:0x02, u9:8, u64:0, u32:16, u32:1, u64:0x1000, true, false), gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);
    assert_eq(cp_validate_draw_indirect(u16:0x02, u9:8, u64:0, u32:16, u32:1, u64:0x1000, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_validate_draw_indirect(u16:0x02, u9:8, u64:2, u32:16, u32:1, u64:0x1000, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // Dispatch base 64-bit overflow check on Y even when cnt_y == 0
    let db_ok = cp_decode_dispatch_base(u32:100, u32:0, u32:0, u32:200, u32:1, u32:1, u8:4);
    assert_eq(db_ok.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    let db_ov = cp_decode_dispatch_base(u32:0, u32:65536, u32:0, u32:1, u32:0, u32:1, u8:4);
    assert_eq(db_ov.fault_kind, gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // Barrier2 AUTO_CACHE_OPS
    let b2 = cp_decode_barrier2(
        u64:0, BARRIER2_STAGE_HOST,
        BARRIER2_ACC_STORAGE_WRITE, BARRIER2_ACC_HOST_READ | BARRIER2_ACC_DESC_READ,
        u32:0x80, true
    );
    assert_eq(b2.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq((b2.effective_cache_ops & BARRIER_FLAG_FLUSH_L1_DATA) != u8:0, true);
    assert_eq((b2.effective_cache_ops & BARRIER_FLAG_FLUSH_L2) != u8:0, true);
    assert_eq((b2.effective_cache_ops & BARRIER_FLAG_INVAL_DESCRIPTOR) != u8:0, true);
    assert_eq((b2.effective_cache_ops & BARRIER_FLAG_INVAL_ICACHE) == u8:0, true);

    // BARRIER2 INPUT_ATTACHMENT_READ (bit 18), explicit INVAL_L2 (bit 8), and HOST_WRITE -> INVAL_L2
    let b2_ia = cp_decode_barrier2(
        u64:0, u64:0, BARRIER2_ACC_HOST_WRITE, BARRIER2_ACC_INPUT_ATTACH_READ, u32:0x80, true,
    );
    assert_eq(b2_ia.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq((b2_ia.effective_cache_ops & BARRIER_FLAG_INVAL_TEX) != u8:0, true);
    assert_eq((b2_ia.effective_cache_ops & BARRIER_FLAG_INVAL_L2) != u8:0, true);
    let b2_l2_exp = cp_decode_barrier2(u64:0, u64:0, u64:0, u64:0, u32:0x100, true);
    assert_eq(b2_l2_exp.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq((b2_l2_exp.effective_cache_ops & BARRIER_FLAG_INVAL_L2) != u8:0, true);
    // CMD_DRAW_INDIRECT draw_count == 1 ignores stride_bytes
    assert_eq(cp_validate_draw_indirect(u16:0, u9:7, u64:0x100, u32:3, u32:1, u64:0, true, true), gpu_types::GHCI_FAULT_KIND_NONE);

    // RenderPassExt validation
    let caps = CpCapConfig {
        fmt_count: u16:160, max_color_attachments: u4:4, max_viewports: u5:16,
        max_fb_layers: u16:256, max_tex_depth_3d: u16:256, num_su: u8:4,
        cap_vk13_profile: true, cap_sync2: true, cap_depth_bounds: true,
        cap_dynamic_rendering: true, cap_bda: true, cap_draw_indirect_count: true,
        cap_mirror_clamp_to_edge: true, cap_separate_ds_layouts: true,
        cap_terminate_inv: true, cap_demote_helper: true,
        cap_storage_16bit: true, cap_storage_8bit: true, cap_shader_int8: true,
        cap_shader_int64_atomic: true, cap_shader_int_dot_product: true,
        cap_astc: true, cap_astc_hdr: true, cap_sampler_minmax: true,
        cap_sampler_ycbcr: true, cap_inline_ubo: true, cap_zero_init_wgm: false,
        cap_multiview: false, cap_protected_memory: true, cap_vulkan_memory_model: true,
        cap_subgroup_size_ctrl: true, cap_disp_protected: false, cap_non_uniform_tex_idx: true,
        cap_tessellation: true, cap_geometry_shader: true,
    };
    let rp_ok = gpu_types::GhciRenderPassDescExt {
        width: u16:64, height: u16:64, samples: u8:4,
        layers: u16:4,
        rp_flags: gpu_types::GHCI_RP_FLAG_HAS_EXT | gpu_types::GHCI_RP_FLAG_DYNAMIC_RENDERING,
        ds_format: gpu_types::GHCI_FMT_D32_SFLOAT,
        ds_va: u64:0x1000_0000,
        ds_row_pitch_bytes: u32:256,
        ds_height: u16:64,
        color_va: u64[8]:[u64:0, ...],
        color_row_pitch_bytes: u32[8]:[u32:0, ...],
        color_height: u16[8]:[u16:0, ...],
        resolve_va: u64:0, resolve_row_pitch_bytes: u32:0, resolve_format: u8:0,
        depth_stencil_resolve: gpu_types::GhciDepthStencilResolveDesc {
            resolve_va: u64:0x2000_0000,
            row_pitch_bytes: u32:256,
            format: gpu_types::GHCI_FMT_D32_SFLOAT,
            depth_resolve_mode: gpu_types::GHCI_RESOLVE_MIN,
            stencil_resolve_mode: gpu_types::GHCI_RESOLVE_NONE,
            resolve_modes_rsvd: u2:0, mip_level: u8:0, base_array_layer: u8:0,
        },
        color_layer_stride_bytes: u32[8]:[u32:0, ...],
        ds_layer_stride_bytes: u32:16384,
        resolve_layer_stride_bytes: u32:0,
        ds_resolve_layer_stride_bytes: u32:16384,
        view_mask: u32:0,
        render_area_x: u16:0, render_area_y: u16:0, render_area_w: u16:64, render_area_h: u16:64,
        color_load_op: u2[8]:[u2:0, ...], color_store_op: u2[8]:[gpu_types::GHCI_STORE_OP_NONE, ...],
        ds_load_op: u2:0, ds_store_op: gpu_types::GHCI_STORE_OP_NONE,
        stencil_load_op: u2:0, stencil_store_op: gpu_types::GHCI_STORE_OP_NONE,
    };
    assert_eq(cp_validate_render_pass_ext(rp_ok, caps), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_validate_render_pass_ext(gpu_types::GhciRenderPassDescExt { render_area_x: u16:1, ..rp_ok }, caps), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_validate_render_pass_ext(gpu_types::GhciRenderPassDescExt { render_area_x: u16:1, render_area_w: u16:0, ..rp_ok }, caps), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_validate_render_pass_ext(gpu_types::GhciRenderPassDescExt { ds_store_op: u2:3, ..rp_ok }, caps), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_validate_render_pass_ext(gpu_types::GhciRenderPassDescExt { rp_flags: u8:0, layers: u16:1, view_mask: u32:0, ds_layer_stride_bytes: u32:0, color_layer_stride_bytes: u32[8]:[u32:0, ...], ds_resolve_layer_stride_bytes: u32:0, depth_stencil_resolve: gpu_types::GhciDepthStencilResolveDesc { resolve_va: u64:0, row_pitch_bytes: u32:0, format: u8:0, depth_resolve_mode: u3:0, stencil_resolve_mode: u3:0, resolve_modes_rsvd: u2:0, mip_level: u8:0, base_array_layer: u8:0 }, ..rp_ok }, caps), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_validate_render_pass_ext(gpu_types::GhciRenderPassDescExt { rp_flags: u8:0, layers: u16:1, ds_store_op: u2:3, ..rp_ok }, caps), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_validate_pso_dw15(gpu_types::GHCI_PSO_DW15_FS_FORCE_EARLY_TESTS, false), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_validate_pso_dw15(gpu_types::GHCI_PSO_DW15_FS_FORCE_EARLY_TESTS, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_validate_pso_dw15(gpu_types::GHCI_PSO_DW15_FS_FORCE_EARLY_TESTS | gpu_types::GHCI_PSO_DW15_FS_DEPTH_EXPORT, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // Non-zero view_mask -> KICK_ABSENT
    let rp_mv = gpu_types::GhciRenderPassDescExt { view_mask: u32:0x3, ..rp_ok };
    assert_eq(cp_validate_render_pass_ext(rp_mv, caps), gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);

    // AVERAGE resolve mode on D/S -> INVALID_OP
    let rp_avg = gpu_types::GhciRenderPassDescExt {
        depth_stencil_resolve: gpu_types::GhciDepthStencilResolveDesc {
            depth_resolve_mode: gpu_types::GHCI_RESOLVE_AVERAGE,
            ..rp_ok.depth_stencil_resolve
        },
        ..rp_ok
    };
    assert_eq(cp_validate_render_pass_ext(rp_avg, caps), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
}

#[test]
fn test_cp_ghci_1_1_optional_features() {
    let caps_all = CpCapConfig {
        fmt_count: gpu_types::GHCI_CAP_OPT_FMT_COUNT, max_color_attachments: u4:8,
        max_viewports: u5:16, max_fb_layers: u16:256, max_tex_depth_3d: u16:256, num_su: u8:4,
        cap_vk13_profile: true, cap_sync2: true, cap_depth_bounds: true,
        cap_dynamic_rendering: true, cap_bda: true, cap_draw_indirect_count: true,
        cap_mirror_clamp_to_edge: true, cap_separate_ds_layouts: true,
        cap_terminate_inv: true, cap_demote_helper: true,
        cap_storage_16bit: true, cap_storage_8bit: true, cap_shader_int8: true,
        cap_shader_int64_atomic: true, cap_shader_int_dot_product: true,
        cap_astc: true, cap_astc_hdr: true, cap_sampler_minmax: true,
        cap_sampler_ycbcr: true, cap_inline_ubo: true, cap_zero_init_wgm: true,
        cap_multiview: true, cap_protected_memory: true, cap_vulkan_memory_model: true,
        cap_subgroup_size_ctrl: true, cap_disp_protected: false, cap_non_uniform_tex_idx: true,
        cap_tessellation: true, cap_geometry_shader: true,
    };
    assert_eq(cp_query_caps_word18(caps_all), u32:0x00FF_FFFF);
    assert_eq(cp_query_caps_word4_astc(caps_all), u32:0x0000_0100);
    assert_eq(cp_validate_caps_invariants(caps_all), true);
    assert_eq(cp_validate_caps_invariants(CpCapConfig { cap_astc: false, ..caps_all }), false);
    assert_eq(cp_validate_caps_invariants(CpCapConfig { cap_bda: false, ..caps_all }), false);
    assert_eq(cp_validate_caps_invariants(CpCapConfig { cap_draw_indirect_count: false, ..caps_all }), false);
    assert_eq(cp_validate_caps_invariants(CpCapConfig { cap_demote_helper: false, ..caps_all }), false);
    assert_eq(cp_fmt2_valid_linear_ge_opt(u12:0x004, u12:0x004), true);
    assert_eq(cp_fmt2_valid_linear_ge_opt(u12:0x004, u12:0x000), false);

    // Y'CbCr dynamic state 0x17
    let st0 = cp_init_dynamic_state();
    let y_ok = cp_apply_dynamic_state(st0, caps_all, gpu_types::GHCI_DYN_STATE_YCBCR_TABLE, u32:0x1000, u32:0, u32:0);
    assert_eq(y_ok.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(y_ok.state.ycbcr_table_va, u64:0x1000);
    assert_eq(cp_apply_dynamic_state(st0, caps_all, gpu_types::GHCI_DYN_STATE_YCBCR_TABLE, u32:0x1010, u32:0, u32:0).fault_kind, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_apply_dynamic_state(st0, caps_all, gpu_types::GHCI_DYN_STATE_YCBCR_TABLE, u32:0x1000, u32:0, u32:1).fault_kind, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_apply_dynamic_state(st0, CpCapConfig { cap_sampler_ycbcr: false, ..caps_all }, gpu_types::GHCI_DYN_STATE_YCBCR_TABLE, u32:0x1000, u32:0, u32:0).fault_kind, gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);

    // Inline UBO CMD_LOAD_CONST (including 32-bit wraparound & BAD_REG precedence)
    assert_eq(cp_validate_load_const(gpu_types::GHCI_LOAD_CONST_FLAG_INLINE_UBO, u9:67, u32:32, u32:64, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_validate_load_const(gpu_types::GHCI_LOAD_CONST_FLAG_INLINE_UBO, u9:67, u32:32, u32:64, false), gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);
    assert_eq(cp_validate_load_const(u16:0, u9:36, u32:0, u32:33, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_validate_load_const(gpu_types::GHCI_LOAD_CONST_FLAG_INLINE_UBO, u9:68, u32:0, u32:65, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_validate_load_const(u16:0, u9:4, u32:0xFFFF_FFFF, u32:1, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_validate_load_const(u16:0, u9:0, u32:0, u32:100, true), gpu_types::GHCI_FAULT_KIND_BAD_REG);
    assert_eq(cp_validate_load_const(u16:2, u9:4, u32:0, u32:1, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // Protected session open & VM map (MMU & PROT unidirectional read-only sharing)
    assert_eq(cp_validate_session_open(u32:1, gpu_types::GHCI_SESSION_FLAG_PROTECTED, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_validate_session_open(u32:1, gpu_types::GHCI_SESSION_FLAG_PROTECTED, false, true), gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);
    assert_eq(cp_validate_session_open(u32:0, u32:0, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_validate_session_open(u32:1, u32:0, true, false), gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);
    assert_eq(cp_validate_vm_map_protected(u32:1, gpu_types::GHCI_VM_FLAG_PROTECTED | u32:3, true, true, true, true, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_validate_vm_map_protected(u32:0x0001_0001, u32:3, true, true, true, true, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_validate_vm_map_protected(u32:1, gpu_types::GHCI_VM_FLAG_PROTECTED | u32:3, false, true, true, true, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_validate_vm_map_protected(u32:1, gpu_types::GHCI_VM_FLAG_PROTECTED | u32:3, true, true, false, true, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(cp_validate_vm_map_protected(u32:1, u32:3, true, true, true, false, false, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    // CAP_PROT: protected session READ-only map of unprotected/PUBLIC range is valid!
    assert_eq(cp_validate_vm_map_protected(u32:1, u32:1, true, false, true, false, false, true), gpu_types::GHCI_FAULT_KIND_NONE);

    // Multiview active when cap_multiview == true
    let rp_mv_ok = gpu_types::GhciRenderPassDescExt {
        width: u16:64, height: u16:64, samples: u8:1,
        layers: u16:4, rp_flags: gpu_types::GHCI_RP_FLAG_HAS_EXT,
        ds_format: u8:0, ds_va: u64:0, ds_row_pitch_bytes: u32:0, ds_height: u16:0,
        color_va: u64[8]:[u64:0, ...], color_row_pitch_bytes: u32[8]:[u32:0, ...], color_height: u16[8]:[u16:0, ...],
        resolve_va: u64:0, resolve_row_pitch_bytes: u32:0, resolve_format: u8:0,
        depth_stencil_resolve: gpu_types::GhciDepthStencilResolveDesc {
            resolve_va: u64:0, row_pitch_bytes: u32:0, format: u8:0, depth_resolve_mode: u3:0, stencil_resolve_mode: u3:0,
            resolve_modes_rsvd: u2:0, mip_level: u8:0, base_array_layer: u8:0,
        },
        color_layer_stride_bytes: u32[8]:[u32:0, ...], ds_layer_stride_bytes: u32:0,
        resolve_layer_stride_bytes: u32:0, ds_resolve_layer_stride_bytes: u32:0, view_mask: u32:0x5,
        render_area_x: u16:0, render_area_y: u16:0, render_area_w: u16:64, render_area_h: u16:64,
        color_load_op: u2[8]:[u2:0, ...], color_store_op: u2[8]:[u2:0, ...],
        ds_load_op: u2:0, ds_store_op: u2:0, stencil_load_op: u2:0, stencil_store_op: u2:0,
    };
    assert_eq(cp_validate_render_pass_ext(rp_mv_ok, caps_all), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_validate_render_pass_ext(gpu_types::GhciRenderPassDescExt { layers: u16:32, view_mask: u32:0x8000_0000, ..rp_mv_ok }, caps_all), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_validate_render_pass_ext(gpu_types::GhciRenderPassDescExt { layers: u16:1, view_mask: u32:0x2, ..rp_mv_ok }, caps_all), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    let rp_mv_oob = gpu_types::GhciRenderPassDescExt { view_mask: u32:0x10, ..rp_mv_ok };
    assert_eq(cp_validate_render_pass_ext(rp_mv_oob, caps_all), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
}

#[test]
fn test_cp_cfg_gating_enabled_and_disabled() {
    let def_caps = cp_default_cap_config();
    assert_eq(cp_validate_caps_invariants(def_caps), true);
    assert_eq(cp_query_caps_word18(def_caps) & u32:0x00FF_FFFF, u32:0x00FF_FFFF);

    // Disabled EDS rejects EDS state IDs with KICK_ABSENT; enabled accepts them
    let st0 = cp_init_dynamic_state();
    let eds_on = cp_apply_dynamic_state_cfg(st0, def_caps, gpu_types::GHCI_DYN_STATE_RASTER_EXT, u32:1, u32:2, u32:0, true);
    assert_eq(eds_on.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    let eds_off = cp_apply_dynamic_state_cfg(st0, def_caps, gpu_types::GHCI_DYN_STATE_RASTER_EXT, u32:1, u32:2, u32:0, false);
    assert_eq(eds_off.fault_kind, gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);

    // Disabled DISPATCH_BASE rejects with KICK_ABSENT; enabled succeeds
    let db_on = cp_decode_dispatch_base_cfg(u32:1, u32:2, u32:0, u32:4, u32:4, u32:1, u8:4, true);
    assert_eq(db_on.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    let db_off = cp_decode_dispatch_base_cfg(u32:1, u32:2, u32:0, u32:4, u32:4, u32:1, u8:4, false);
    assert_eq(db_off.fault_kind, gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);

    // Disabled DS_RESOLVE rejects D/S resolve slot with KICK_ABSENT; enabled succeeds
    let rp_dsr = gpu_types::GhciRenderPassDescExt {
        width: u16:4, height: u16:4, samples: u8:4,
        layers: u16:1, rp_flags: gpu_types::GHCI_RP_FLAG_HAS_EXT,
        ds_format: gpu_types::GHCI_FMT_D32_SFLOAT, ds_va: u64:0x1000, ds_row_pitch_bytes: u32:64, ds_height: u16:4,
        color_va: u64[8]:[u64:0, ...], color_row_pitch_bytes: u32[8]:[u32:0, ...], color_height: u16[8]:[u16:0, ...],
        resolve_va: u64:0, resolve_row_pitch_bytes: u32:0, resolve_format: u8:0,
        depth_stencil_resolve: gpu_types::GhciDepthStencilResolveDesc {
            resolve_va: u64:0x2000, row_pitch_bytes: u32:64,
            format: gpu_types::GHCI_FMT_D32_SFLOAT, depth_resolve_mode: gpu_types::GHCI_RESOLVE_MIN, stencil_resolve_mode: u3:0,
            resolve_modes_rsvd: u2:0, mip_level: u8:0, base_array_layer: u8:0,
        },
        color_layer_stride_bytes: u32[8]:[u32:0, ...], ds_layer_stride_bytes: u32:0,
        resolve_layer_stride_bytes: u32:0, ds_resolve_layer_stride_bytes: u32:0, view_mask: u32:0,
        render_area_x: u16:0, render_area_y: u16:0, render_area_w: u16:4, render_area_h: u16:4,
        color_load_op: u2[8]:[u2:0, ...], color_store_op: u2[8]:[u2:0, ...],
        ds_load_op: u2:0, ds_store_op: u2:0, stencil_load_op: u2:0, stencil_store_op: u2:0,
    };
    assert_eq(cp_validate_render_pass_ext_cfg(rp_dsr, def_caps, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp_validate_render_pass_ext_cfg(rp_dsr, def_caps, false), gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);
}
