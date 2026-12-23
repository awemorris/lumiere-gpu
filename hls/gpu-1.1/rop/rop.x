// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Raster Operations (ROP) Functional & Pipeline Model

import common.gpu_types;
import common.fp_lib;

// ============================================================================
// Constants
// ============================================================================

//
// Stencil Ops (VkStencilOp, spec/gpu/rop/atg_rop_dtest.md)
//

pub const STENCIL_KEEP: u3 = u3:0;          // Keep existing stencil value
pub const STENCIL_ZERO: u3 = u3:1;          // Set stencil value to 0
pub const STENCIL_REPLACE: u3 = u3:2;       // Replace with stencil reference
pub const STENCIL_INCR: u3 = u3:3;          // Saturating increment (clamp 255)
pub const STENCIL_DECR: u3 = u3:4;          // Saturating decrement (clamp 0)
pub const STENCIL_INVERT: u3 = u3:5;        // Bitwise invert stencil value
pub const STENCIL_INCR_WRAP: u3 = u3:6;     // Wrapping 8-bit increment
pub const STENCIL_DECR_WRAP: u3 = u3:7;     // Wrapping 8-bit decrement

//
// Alpha Blend Factors (VkBlendFactor, spec/gpu/rop/atg_rop_blend.md)
//

pub const BLEND_FACTOR_ZERO: u5 = u5:0;                     // 0
pub const BLEND_FACTOR_ONE: u5 = u5:1;                      // 1
pub const BLEND_FACTOR_SRC_COLOR: u5 = u5:2;                // src.rgb
pub const BLEND_FACTOR_ONE_MINUS_SRC_COLOR: u5 = u5:3;      // 1 - src.rgb
pub const BLEND_FACTOR_DST_COLOR: u5 = u5:4;                // dst.rgb
pub const BLEND_FACTOR_ONE_MINUS_DST_COLOR: u5 = u5:5;      // 1 - dst.rgb
pub const BLEND_FACTOR_SRC_ALPHA: u5 = u5:6;                // src.a
pub const BLEND_FACTOR_ONE_MINUS_SRC_ALPHA: u5 = u5:7;      // 1 - src.a
pub const BLEND_FACTOR_DST_ALPHA: u5 = u5:8;                // dst.a
pub const BLEND_FACTOR_ONE_MINUS_DST_ALPHA: u5 = u5:9;      // 1 - dst.a
pub const BLEND_FACTOR_CONSTANT_COLOR: u5 = u5:10;          // const.rgb
pub const BLEND_FACTOR_ONE_MINUS_CONSTANT_COLOR: u5 = u5:11;// 1 - const.rgb
pub const BLEND_FACTOR_CONSTANT_ALPHA: u5 = u5:12;          // const.a
pub const BLEND_FACTOR_ONE_MINUS_CONSTANT_ALPHA: u5 = u5:13;// 1 - const.a
pub const BLEND_FACTOR_SRC_ALPHA_SATURATE: u5 = u5:14;      // min(src.a, 1 - dst.a) for RGB, 1 for A
pub const BLEND_FACTOR_SRC1_COLOR: u5 = u5:15;              // src1.rgb (dual-source)
pub const BLEND_FACTOR_ONE_MINUS_SRC1_COLOR: u5 = u5:16;    // 1 - src1.rgb
pub const BLEND_FACTOR_SRC1_ALPHA: u5 = u5:17;              // src1.a (dual-source)
pub const BLEND_FACTOR_ONE_MINUS_SRC1_ALPHA: u5 = u5:18;    // 1 - src1.a

//
// Alpha Blend Equations (VkBlendOp)
//

pub const BLEND_OP_ADD: u3 = u3:0;              // src * sf + dst * df
pub const BLEND_OP_SUBTRACT: u3 = u3:1;         // src * sf - dst * df
pub const BLEND_OP_REVERSE_SUBTRACT: u3 = u3:2; // dst * df - src * sf
pub const BLEND_OP_MIN: u3 = u3:3;              // min(src, dst)
pub const BLEND_OP_MAX: u3 = u3:4;              // max(src, dst)

// ============================================================================
// Structs
// ============================================================================

//
// Depth / Stencil & Alpha Blend Configuration Structures
//

// Depth and stencil test/update configuration.
pub struct RopDepthStencilCfg {
    depth_test_en: bool,                // Enable depth comparison
    depth_write_en: bool,               // Enable depth buffer write on pass
    depth_cmp_op: u3,                   // Depth compare op (gpu_types::CMP_*)
    stencil_test_en: bool,              // Enable stencil test and update
    stencil_cmp_op: u3,                 // Stencil compare op (gpu_types::CMP_*)
    stencil_ref: u8,                    // Stencil reference value
    stencil_cmp_mask: u8,               // Stencil compare mask
    stencil_write_mask: u8,             // Stencil write mask
    stencil_fail_op: u3,                // Op when stencil test fails
    stencil_pass_op: u3,                // Op when stencil and depth both pass
    stencil_zfail_op: u3,               // Op when stencil passes but depth fails
}

// Result of per-pixel depth and stencil evaluation.
pub struct RopDsResult {
    pass: bool,                         // True if both stencil and depth tests pass
    new_depth: u32,                     // Resulting depth value (FP32)
    new_stencil: u8,                    // Resulting 8-bit stencil value
    depth_written: bool,                // True if depth buffer was updated
    stencil_written: bool,              // True if stencil value changed
}

// Per-channel alpha blend and color write-mask configuration.
pub struct RopBlendCfg {
    enable: bool,                       // Enable alpha blending (false = bypass src)
    src_color_factor: u5,               // RGB source blend factor (BLEND_FACTOR_*)
    dst_color_factor: u5,               // RGB destination blend factor (BLEND_FACTOR_*)
    color_op: u3,                       // RGB blend equation (BLEND_OP_*)
    src_alpha_factor: u5,               // Alpha source blend factor (BLEND_FACTOR_*)
    dst_alpha_factor: u5,               // Alpha destination blend factor (BLEND_FACTOR_*)
    alpha_op: u3,                       // Alpha blend equation (BLEND_OP_*)
    blend_const: gpu_types::RgbaU8,     // Constant blend color (UNORM8)
    write_mask: u4,                     // Channel write mask: [0]=R, [1]=G, [2]=B, [3]=A
}

//
// ROP Pipeline Transaction & Tile State Structures
//

// Fragment input packet sent to RopPipeProc.
pub struct RopFragReq {
    pixel_idx: u4,                      // Target pixel index within 16-pixel tile
    frag_color: gpu_types::RgbaF32,     // Fragment source color 0 (FP32)
    frag_src1: gpu_types::RgbaF32,      // Fragment source color 1 for dual-source blend
    frag_z_fp32: u32,                   // Fragment depth (FP32)
    ds_cfg: RopDepthStencilCfg,         // Depth/stencil configuration
    blend_cfg: RopBlendCfg,             // Alpha blend configuration
}

// Fragment output packet emitted by RopPipeProc.
pub struct RopFragRsp {
    ds_pass: bool,                      // True if depth/stencil test passed
    color_out: gpu_types::RgbaU8,       // Resulting color buffer value (UNORM8)
    depth_out: u32,                     // Resulting depth buffer value (FP32)
    stencil_out: u8,                    // Resulting stencil buffer value
}

// On-chip 16-pixel tile buffers maintained by RopPipeProc.
pub struct RopTileState {
    color_buf: gpu_types::RgbaU8[16],   // 16-pixel UNORM8 color buffer
    depth_buf: u32[16],                 // 16-pixel FP32 depth buffer
    stencil_buf: u8[16],                // 16-pixel 8-bit stencil buffer
}

//
// GHCI 1.1 Dynamic Depth/Stencil/Bounds State (0x05, 0x13, 0x14)
//

// Dynamic depth, stencil, and depth-bounds overrides for ROP.
pub struct RopDynamicDsState {
    depth_test_en: bool,                // Dynamic depth_test_enable
    depth_write_en: bool,               // Dynamic depth_write_enable
    depth_cmp_op: u3,                   // Dynamic depth_compare_op
    depth_test_ovr: bool,               // Override PSO depth_test_enable
    depth_write_ovr: bool,              // Override PSO depth_write_enable
    depth_cmp_ovr: bool,                // Override PSO depth_compare_op
    stencil_test_en: bool,              // Dynamic stencil_test_enable
    stencil_front_op: u12,              // Dynamic front stencil ops [fail,pass,zfail,cmp]
    stencil_back_op: u12,               // Dynamic back stencil ops [fail,pass,zfail,cmp]
    stencil_test_ovr: bool,             // Override PSO stencil_test_enable
    stencil_front_ovr: bool,            // Override PSO front stencil ops
    stencil_back_ovr: bool,             // Override PSO back stencil ops
    depth_bounds_test_en: bool,         // Dynamic depth_bounds_test_enable (0x05)
    min_depth_bounds: u32,              // FP32 minDepthBounds
    max_depth_bounds: u32,              // FP32 maxDepthBounds
}

// Persistent state for RopNocWbProc (tile buffers, occlusion counter, tag, dynamic D/S & LogicOp).
pub struct RopNocState {
    tile: RopTileState,                 // On-chip 16-pixel color/depth/stencil tile buffers
    occ_cnt: u40,                       // 40-bit occlusion query counter
    tag_cnt: u8,                        // Monotonic AMBA NoC request tag counter
    dyn_ds: RopDynamicDsState,          // Persisted GHCI 1.1 dynamic D/S & depth-bounds state
    logic_op_en: bool,                  // Persisted LogicOp enable
    logic_op: u4,                       // Persisted 4-bit LogicOp opcode
}

// ============================================================================
// Functions
// ============================================================================

//
// Depth & Stencil Test (atg_rop_dtest, atg_rop_ds)
//

// Apply a VkStencilOp to the stored stencil value using s_ref.
pub fn rop_stencil_op(op: u3, s_val: u8, s_ref: u8) -> u8 {
    match op {
        STENCIL_KEEP => s_val,
        STENCIL_ZERO => u8:0,
        STENCIL_REPLACE => s_ref,
        STENCIL_INCR => if s_val == u8:255 { u8:255 } else { s_val + u8:1 },
        STENCIL_DECR => if s_val == u8:0 { u8:0 } else { s_val - u8:1 },
        STENCIL_INVERT => !s_val,
        STENCIL_INCR_WRAP => s_val + u8:1,
        STENCIL_DECR_WRAP => s_val - u8:1,
        _ => s_val,
    }
}

// Evaluate per-pixel D32F depth and S8 stencil tests and compute updated values.
pub fn rop_eval_depth_stencil(
    cfg: RopDepthStencilCfg,
    frag_z_fp32: u32,
    stored_z_fp32: u32,
    stored_stencil: u8
) -> RopDsResult {
    let stencil_pass = if !cfg.stencil_test_en {
        true
    } else {
        let a = (cfg.stencil_ref & cfg.stencil_cmp_mask) as s33;
        let b = (stored_stencil & cfg.stencil_cmp_mask) as s33;
        gpu_types::atg_depth_pass(cfg.stencil_cmp_op, a, b, false)
    };

    let depth_pass = if !cfg.depth_test_en {
        true
    } else {
        let is_nan = fp_lib::fp32_is_nan(frag_z_fp32) || fp_lib::fp32_is_nan(stored_z_fp32);
        let z_a = if frag_z_fp32[23:31] == u8:0 { s33:0 }
                  else if frag_z_fp32[31:32] == u1:1 { -(frag_z_fp32[0:31] as s33) }
                  else { frag_z_fp32[0:31] as s33 };
        let z_b = if stored_z_fp32[23:31] == u8:0 { s33:0 }
                  else if stored_z_fp32[31:32] == u1:1 { -(stored_z_fp32[0:31] as s33) }
                  else { stored_z_fp32[0:31] as s33 };
        gpu_types::atg_depth_pass(cfg.depth_cmp_op, z_a, z_b, is_nan)
    };

    let applied_stencil_op = if !stencil_pass {
        cfg.stencil_fail_op
    } else if depth_pass {
        cfg.stencil_pass_op
    } else {
        cfg.stencil_zfail_op
    };

    let raw_new_s = if cfg.stencil_test_en {
        rop_stencil_op(applied_stencil_op, stored_stencil, cfg.stencil_ref)
    } else {
        stored_stencil
    };
    let new_stencil = if cfg.stencil_test_en {
        (stored_stencil & !cfg.stencil_write_mask) | (raw_new_s & cfg.stencil_write_mask)
    } else {
        stored_stencil
    };

    let overall_pass = stencil_pass && depth_pass;
    let depth_written = overall_pass && cfg.depth_test_en && cfg.depth_write_en;
    let new_depth = if depth_written { frag_z_fp32 } else { stored_z_fp32 };
    let stencil_written = cfg.stencil_test_en && (new_stencil != stored_stencil);

    RopDsResult {
        pass: overall_pass,
        new_depth: new_depth,
        new_stencil: new_stencil,
        depth_written: depth_written,
        stencil_written: stencil_written,
    }
}

//
// GHCI 1.1 Dynamic D/S, Depth Bounds Test, D/S Resolve & Layered Addressing
//

// Return default-initialized RopDynamicDsState with all overrides disabled.
pub fn rop_init_dynamic_ds_state() -> RopDynamicDsState {
    RopDynamicDsState {
        depth_test_en: false,
        depth_write_en: false,
        depth_cmp_op: gpu_types::CMP_LESS,
        depth_test_ovr: false,
        depth_write_ovr: false,
        depth_cmp_ovr: false,
        stencil_test_en: false,
        stencil_front_op: u12:0,
        stencil_back_op: u12:0,
        stencil_test_ovr: false,
        stencil_front_ovr: false,
        stencil_back_ovr: false,
        depth_bounds_test_en: false,
        min_depth_bounds: u32:0x00000000,
        max_depth_bounds: u32:0x3F800000,
    }
}

// Apply CMD_SET_DYNAMIC_STATE 0x13 (DEPTH_EXT) with explicit EDS enable gate.
pub fn rop_apply_dyn_depth_ext_cfg(
    st: RopDynamicDsState,
    update_mask: u3,
    values: u32,
    enable_eds: bool,
) -> RopDynamicDsState {
    if !enable_eds {
        st
    } else {
        let u_test = update_mask[0:1] == u1:1;
        let u_write = update_mask[1:2] == u1:1;
        let u_cmp = update_mask[2:3] == u1:1;
        RopDynamicDsState {
            depth_test_en: if u_test { values[0:1] == u1:1 } else { st.depth_test_en },
            depth_write_en: if u_write { values[1:2] == u1:1 } else { st.depth_write_en },
            depth_cmp_op: if u_cmp { values[2:5] } else { st.depth_cmp_op },
            depth_test_ovr: if u_test { true } else { st.depth_test_ovr },
            depth_write_ovr: if u_write { true } else { st.depth_write_ovr },
            depth_cmp_ovr: if u_cmp { true } else { st.depth_cmp_ovr },
            ..st
        }
    }
}

// Apply CMD_SET_DYNAMIC_STATE 0x13 (DEPTH_EXT) to RopDynamicDsState.
pub fn rop_apply_dyn_depth_ext(
    st: RopDynamicDsState,
    update_mask: u3,
    values: u32,
) -> RopDynamicDsState {
    rop_apply_dyn_depth_ext_cfg(st, update_mask, values, gpu_types::CFG_ENABLE_EDS)
}

// Apply CMD_SET_DYNAMIC_STATE 0x14 (STENCIL_EXT) with explicit EDS enable gate.
pub fn rop_apply_dyn_stencil_ext_cfg(
    st: RopDynamicDsState,
    update_mask: u3,
    values: u32,
    enable_eds: bool,
) -> RopDynamicDsState {
    if !enable_eds {
        st
    } else {
        let u_test = update_mask[0:1] == u1:1;
        let u_front = update_mask[1:2] == u1:1;
        let u_back = update_mask[2:3] == u1:1;
        RopDynamicDsState {
            stencil_test_en: if u_test { values[5:6] == u1:1 } else { st.stencil_test_en },
            stencil_front_op: if u_front { values[6:18] } else { st.stencil_front_op },
            stencil_back_op: if u_back { values[18:30] } else { st.stencil_back_op },
            stencil_test_ovr: if u_test { true } else { st.stencil_test_ovr },
            stencil_front_ovr: if u_front { true } else { st.stencil_front_ovr },
            stencil_back_ovr: if u_back { true } else { st.stencil_back_ovr },
            ..st
        }
    }
}

// Apply CMD_SET_DYNAMIC_STATE 0x14 (STENCIL_EXT) to RopDynamicDsState.
pub fn rop_apply_dyn_stencil_ext(
    st: RopDynamicDsState,
    update_mask: u3,
    values: u32,
) -> RopDynamicDsState {
    rop_apply_dyn_stencil_ext_cfg(st, update_mask, values, gpu_types::CFG_ENABLE_EDS)
}

// Apply CMD_SET_DYNAMIC_STATE 0x05 (DEPTH_BOUNDS) with explicit DEPTH_BOUNDS enable gate.
pub fn rop_apply_dyn_depth_bounds_cfg(
    st: RopDynamicDsState,
    min_bounds: u32,
    max_bounds: u32,
    flags: u32,
    enable_depth_bounds: bool,
) -> RopDynamicDsState {
    if !enable_depth_bounds {
        st
    } else {
        let u_bounds = flags[0:1] == u1:1;
        let u_enable = flags[1:2] == u1:1;
        RopDynamicDsState {
            min_depth_bounds: if u_bounds { min_bounds } else { st.min_depth_bounds },
            max_depth_bounds: if u_bounds { max_bounds } else { st.max_depth_bounds },
            depth_bounds_test_en: if u_enable { flags[8:9] == u1:1 } else { st.depth_bounds_test_en },
            ..st
        }
    }
}

// Apply CMD_SET_DYNAMIC_STATE 0x05 (DEPTH_BOUNDS) to RopDynamicDsState.
pub fn rop_apply_dyn_depth_bounds(
    st: RopDynamicDsState,
    min_bounds: u32,
    max_bounds: u32,
    flags: u32,
) -> RopDynamicDsState {
    rop_apply_dyn_depth_bounds_cfg(
        st, min_bounds, max_bounds, flags, gpu_types::CFG_ENABLE_DEPTH_BOUNDS,
    )
}

// Evaluate depth bounds test with explicit DEPTH_BOUNDS enable gate.
pub fn rop_depth_bounds_pass_cfg(
    enable: bool,
    ds_bound: bool,
    min_bounds: u32,
    max_bounds: u32,
    stored_z_fp32: u32,
    enable_depth_bounds: bool,
) -> bool {
    if !enable_depth_bounds || !enable || !ds_bound {
        true
    } else if fp_lib::fp32_is_nan(min_bounds) ||
              fp_lib::fp32_is_nan(max_bounds) ||
              fp_lib::fp32_is_nan(stored_z_fp32) {
        false
    } else {
        fp_lib::fp32_le(min_bounds, stored_z_fp32) && fp_lib::fp32_le(stored_z_fp32, max_bounds)
    }
}

// Evaluate depth bounds test: min <= z_stored <= max (closed interval; NaN/min>max rejects; unbound passes).
pub fn rop_depth_bounds_pass(
    enable: bool,
    ds_bound: bool,
    min_bounds: u32,
    max_bounds: u32,
    stored_z_fp32: u32,
) -> bool {
    rop_depth_bounds_pass_cfg(
        enable, ds_bound, min_bounds, max_bounds, stored_z_fp32,
        gpu_types::CFG_ENABLE_DEPTH_BOUNDS,
    )
}

// Evaluate depth, stencil, and depth-bounds tests with explicit config gates.
pub fn rop_eval_depth_stencil_ext_cfg(
    cfg: RopDepthStencilCfg,
    dyn_st: RopDynamicDsState,
    is_front: bool,
    ds_bound: bool,
    frag_z_fp32: u32,
    stored_z_fp32: u32,
    stored_stencil: u8,
    enable_eds: bool,
    enable_depth_bounds: bool,
) -> RopDsResult {
    let use_front = enable_eds && is_front && dyn_st.stencil_front_ovr;
    let use_back = enable_eds && !is_front && dyn_st.stencil_back_ovr;
    let s_op = if use_front { dyn_st.stencil_front_op } else { dyn_st.stencil_back_op };
    let ovr_s = use_front || use_back;

    let eff_cfg = RopDepthStencilCfg {
        depth_test_en: if enable_eds && dyn_st.depth_test_ovr { dyn_st.depth_test_en } else { cfg.depth_test_en },
        depth_write_en: if enable_eds && dyn_st.depth_write_ovr { dyn_st.depth_write_en } else { cfg.depth_write_en },
        depth_cmp_op: if enable_eds && dyn_st.depth_cmp_ovr { dyn_st.depth_cmp_op } else { cfg.depth_cmp_op },
        stencil_test_en: if enable_eds && dyn_st.stencil_test_ovr { dyn_st.stencil_test_en } else { cfg.stencil_test_en },
        stencil_fail_op: if ovr_s { s_op[0:3] } else { cfg.stencil_fail_op },
        stencil_pass_op: if ovr_s { s_op[3:6] } else { cfg.stencil_pass_op },
        stencil_zfail_op: if ovr_s { s_op[6:9] } else { cfg.stencil_zfail_op },
        stencil_cmp_op: if ovr_s { s_op[9:12] } else { cfg.stencil_cmp_op },
        ..cfg
    };

    let db_pass = rop_depth_bounds_pass_cfg(
        dyn_st.depth_bounds_test_en, ds_bound,
        dyn_st.min_depth_bounds, dyn_st.max_depth_bounds, stored_z_fp32,
        enable_depth_bounds,
    );
    if !db_pass {
        RopDsResult {
            pass: false,
            new_depth: stored_z_fp32,
            new_stencil: stored_stencil,
            depth_written: false,
            stencil_written: false,
        }
    } else {
        rop_eval_depth_stencil(eff_cfg, frag_z_fp32, stored_z_fp32, stored_stencil)
    }
}

// Evaluate depth, stencil, and depth-bounds tests with GHCI 1.1 dynamic overrides.
pub fn rop_eval_depth_stencil_ext(
    cfg: RopDepthStencilCfg,
    dyn_st: RopDynamicDsState,
    is_front: bool,
    ds_bound: bool,
    frag_z_fp32: u32,
    stored_z_fp32: u32,
    stored_stencil: u8,
) -> RopDsResult {
    rop_eval_depth_stencil_ext_cfg(
        cfg, dyn_st, is_front, ds_bound, frag_z_fp32, stored_z_fp32, stored_stencil,
        gpu_types::CFG_ENABLE_EDS, gpu_types::CFG_ENABLE_DEPTH_BOUNDS,
    )
}

// Check whether layer v is active with explicit Multiview and max_fb_layers gates.
pub fn rop_multiview_layer_active_cfg(
    view_mask: u32,
    layers: u16,
    v: u16,
    enable_multiview: bool,
    max_fb_layers: u16,
) -> bool {
    let eff_layers = if layers > max_fb_layers { max_fb_layers } else { layers };
    if v >= eff_layers {
        false
    } else if !enable_multiview || view_mask == u32:0 {
        true
    } else if v >= u16:32 {
        false
    } else {
        ((view_mask >> (v as u32)) & u32:1) != u32:0
    }
}

// Check whether layer v is active for clear/resolve (sparse view_mask vs all layers).
pub fn rop_multiview_layer_active(view_mask: u32, layers: u16, v: u16) -> bool {
    rop_multiview_layer_active_cfg(
        view_mask, layers, v, gpu_types::CFG_ENABLE_MULTIVIEW, gpu_types::CFG_MAX_FB_LAYERS,
    )
}

// Check Protected Memory unidirectional write isolation with explicit enable gate.
pub fn rop_protected_write_allowed_cfg(
    is_protected_session: bool,
    is_protected_target: bool,
    is_host_visible: bool,
    enable_protected_memory: bool,
) -> bool {
    if !enable_protected_memory {
        true
    } else {
        gpu_types::ghci_vm_protected_access_ok(
            is_protected_session, true, is_protected_target, is_host_visible,
        )
    }
}

// Check Protected Memory unidirectional write isolation for ROP attachment/resolve/query writes.
pub fn rop_protected_write_allowed(
    is_protected_session: bool,
    is_protected_target: bool,
    is_host_visible: bool,
) -> bool {
    rop_protected_write_allowed_cfg(
        is_protected_session, is_protected_target, is_host_visible,
        gpu_types::CFG_ENABLE_PROTECTED_MEMORY,
    )
}

// Return fault kind on ROP Protected Memory write violation with explicit enable gate.
pub fn rop_protected_write_fault_kind_cfg(
    is_protected_session: bool,
    is_protected_target: bool,
    is_host_visible: bool,
    cap_mmu: bool,
    enable_protected_memory: bool,
) -> u4 {
    if !enable_protected_memory {
        gpu_types::GHCI_FAULT_KIND_NONE
    } else {
        gpu_types::ghci_vm_protected_fault_kind(
            is_protected_session, true, is_protected_target, is_host_visible, cap_mmu,
        )
    }
}

// Return fault kind (PERM_FAULT for MMU, PROT_FAULT for PROT) on ROP Protected Memory write violation.
pub fn rop_protected_write_fault_kind(
    is_protected_session: bool,
    is_protected_target: bool,
    is_host_visible: bool,
    cap_mmu: bool,
) -> u4 {
    rop_protected_write_fault_kind_cfg(
        is_protected_session, is_protected_target, is_host_visible, cap_mmu,
        gpu_types::CFG_ENABLE_PROTECTED_MEMORY,
    )
}

// Resolve MSAA depth samples (FP32) with explicit DS_RESOLVE enable gate.
pub fn rop_resolve_depth_samples_cfg(
    samples: u32[4],
    sample_count: u4,
    mode: u3,
    enable_ds_resolve: bool,
) -> u32 {
    if !enable_ds_resolve || mode == gpu_types::GHCI_RESOLVE_NONE ||
       mode == gpu_types::GHCI_RESOLVE_SAMPLE_ZERO || sample_count <= u4:1 {
        samples[0]
    } else if mode == gpu_types::GHCI_RESOLVE_MIN {
        let m01 = fp_lib::fp32_min(samples[0], samples[1]);
        if sample_count <= u4:2 { m01 }
        else {
            let m23 = fp_lib::fp32_min(samples[2], samples[3]);
            fp_lib::fp32_min(m01, m23)
        }
    } else if mode == gpu_types::GHCI_RESOLVE_MAX {
        let m01 = fp_lib::fp32_max(samples[0], samples[1]);
        if sample_count <= u4:2 { m01 }
        else {
            let m23 = fp_lib::fp32_max(samples[2], samples[3]);
            fp_lib::fp32_max(m01, m23)
        }
    } else {
        samples[0]
    }
}

// Resolve MSAA depth samples preserving prev_dst when mode == NONE (independentResolveNone = true).
pub fn rop_resolve_depth_preserve(
    samples: u32[4],
    prev_dst: u32,
    sample_count: u4,
    mode: u3,
    enable_ds_resolve: bool,
) -> u32 {
    if mode == gpu_types::GHCI_RESOLVE_NONE {
        prev_dst
    } else {
        rop_resolve_depth_samples_cfg(samples, sample_count, mode, enable_ds_resolve)
    }
}

// Validate blend factor against CAP_DUAL_SOURCE (factors 15..18 require cap_dual_source == true).
pub fn rop_validate_blend_factor(factor: u5, cap_dual_source: bool) -> u4 {
    let is_dual = (factor >= u5:15) && (factor <= u5:18);
    if (factor > u5:18) || (is_dual && !(cap_dual_source && gpu_types::CFG_ROP_DUAL_SOURCE)) {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Evaluate 16 Vulkan LogicOps on 32-bit packed RGBA8 (atg_rop_blend).
pub fn rop_logic_op(op: u4, src: u32, dst: u32) -> u32 {
    match op {
        u4:0 => u32:0,
        u4:1 => src & dst,
        u4:2 => src & !dst,
        u4:3 => src,
        u4:4 => !src & dst,
        u4:5 => dst,
        u4:6 => src ^ dst,
        u4:7 => src | dst,
        u4:8 => !(src | dst),
        u4:9 => !(src ^ dst),
        u4:10 => !dst,
        u4:11 => src | !dst,
        u4:12 => !src,
        u4:13 => !src | dst,
        u4:14 => !(src & dst),
        _ => u32:0xFFFFFFFF,
    }
}

// Resolve MSAA depth samples (FP32) using CFG_ENABLE_DS_RESOLVE.
pub fn rop_resolve_depth_samples(samples: u32[4], sample_count: u4, mode: u3) -> u32 {
    rop_resolve_depth_samples_cfg(samples, sample_count, mode, gpu_types::CFG_ENABLE_DS_RESOLVE)
}

// Resolve MSAA stencil samples (u8) with explicit DS_RESOLVE enable gate.
pub fn rop_resolve_stencil_samples_cfg(
    samples: u8[4],
    sample_count: u4,
    mode: u3,
    enable_ds_resolve: bool,
) -> u8 {
    if !enable_ds_resolve || mode == gpu_types::GHCI_RESOLVE_NONE ||
       mode == gpu_types::GHCI_RESOLVE_SAMPLE_ZERO || sample_count <= u4:1 {
        samples[0]
    } else if mode == gpu_types::GHCI_RESOLVE_MIN {
        let m01 = if samples[0] < samples[1] { samples[0] } else { samples[1] };
        if sample_count <= u4:2 { m01 }
        else {
            let m23 = if samples[2] < samples[3] { samples[2] } else { samples[3] };
            if m01 < m23 { m01 } else { m23 }
        }
    } else if mode == gpu_types::GHCI_RESOLVE_MAX {
        let m01 = if samples[0] > samples[1] { samples[0] } else { samples[1] };
        if sample_count <= u4:2 { m01 }
        else {
            let m23 = if samples[2] > samples[3] { samples[2] } else { samples[3] };
            if m01 > m23 { m01 } else { m23 }
        }
    } else {
        samples[0]
    }
}

// Resolve MSAA stencil samples (u8) using NONE(0), SAMPLE_ZERO(1), MIN(3), or MAX(4).
pub fn rop_resolve_stencil_samples(samples: u8[4], sample_count: u4, mode: u3) -> u8 {
    rop_resolve_stencil_samples_cfg(samples, sample_count, mode, gpu_types::CFG_ENABLE_DS_RESOLVE)
}

// Resolve MSAA stencil samples preserving prev_dst when mode == NONE (independentResolveNone = true).
pub fn rop_resolve_stencil_preserve(
    samples: u8[4],
    prev_dst: u8,
    sample_count: u4,
    mode: u3,
    enable_ds_resolve: bool,
) -> u8 {
    if mode == gpu_types::GHCI_RESOLVE_NONE {
        prev_dst
    } else {
        rop_resolve_stencil_samples_cfg(samples, sample_count, mode, enable_ds_resolve)
    }
}

// Compute layered render-target pixel byte address using layer stride (or dense 64B-aligned fallback).
pub fn rop_layer_byte_addr(
    base_va: u64,
    layer: u16,
    layer_stride_bytes: u32,
    row_pitch_bytes: u32,
    height: u16,
    x: u16,
    y: u16,
    bpp_bytes: u8,
) -> u64 {
    let dense_stride = (((height as u32) * row_pitch_bytes) + u32:63) & u32:0xFFFF_FFC0;
    let eff_stride = if layer_stride_bytes != u32:0 { layer_stride_bytes } else { dense_stride };
    base_va +
    (layer as u64) * (eff_stride as u64) +
    (y as u64) * (row_pitch_bytes as u64) +
    (x as u64) * (bpp_bytes as u64)
}

//
// Alpha Blending (atg_rop_blend)
//

// Compute round(x / 255) for x in [0, 65025] (atg_rop_div255).
pub fn rop_div255(x: u16) -> u8 {
    let t = (x as u32) + u32:128;
    let q = (t + (t >> u32:8)) >> u32:8;
    if q > u32:255 { u8:255 } else { q as u8 }
}

// Evaluate a single UNORM8 blend factor channel.
fn blend_factor_ch(
    factor: u5, is_alpha: bool,
    sc: u8, sa: u8, dc: u8, da: u8, cc: u8, ca: u8, s1c: u8, s1a: u8
) -> u8 {
    match factor {
        BLEND_FACTOR_ZERO => u8:0,
        BLEND_FACTOR_ONE => u8:255,
        BLEND_FACTOR_SRC_COLOR => sc,
        BLEND_FACTOR_ONE_MINUS_SRC_COLOR => u8:255 - sc,
        BLEND_FACTOR_DST_COLOR => dc,
        BLEND_FACTOR_ONE_MINUS_DST_COLOR => u8:255 - dc,
        BLEND_FACTOR_SRC_ALPHA => sa,
        BLEND_FACTOR_ONE_MINUS_SRC_ALPHA => u8:255 - sa,
        BLEND_FACTOR_DST_ALPHA => da,
        BLEND_FACTOR_ONE_MINUS_DST_ALPHA => u8:255 - da,
        BLEND_FACTOR_CONSTANT_COLOR => cc,
        BLEND_FACTOR_ONE_MINUS_CONSTANT_COLOR => u8:255 - cc,
        BLEND_FACTOR_CONSTANT_ALPHA => ca,
        BLEND_FACTOR_ONE_MINUS_CONSTANT_ALPHA => u8:255 - ca,
        BLEND_FACTOR_SRC_ALPHA_SATURATE => {
            if is_alpha {
                u8:255
            } else {
                let inv_da = u8:255 - da;
                if sa < inv_da { sa } else { inv_da }
            }
        },
        BLEND_FACTOR_SRC1_COLOR => s1c,
        BLEND_FACTOR_ONE_MINUS_SRC1_COLOR => u8:255 - s1c,
        BLEND_FACTOR_SRC1_ALPHA => s1a,
        BLEND_FACTOR_ONE_MINUS_SRC1_ALPHA => u8:255 - s1a,
        _ => u8:0,
    }
}

// Evaluate a single UNORM8 blend equation channel with clamping.
fn blend_eq_ch(op: u3, s: u8, d: u8, sf: u8, df: u8) -> u8 {
    let s_term = rop_div255((s as u16) * (sf as u16)) as s16;
    let d_term = rop_div255((d as u16) * (df as u16)) as s16;
    match op {
        BLEND_OP_ADD => {
            let sum = s_term + d_term;
            if sum > s16:255 { u8:255 } else { sum as u8 }
        },
        BLEND_OP_SUBTRACT => {
            let diff = s_term - d_term;
            if diff < s16:0 { u8:0 } else { diff as u8 }
        },
        BLEND_OP_REVERSE_SUBTRACT => {
            let diff = d_term - s_term;
            if diff < s16:0 { u8:0 } else { diff as u8 }
        },
        BLEND_OP_MIN => if s < d { s } else { d },
        BLEND_OP_MAX => if s > d { s } else { d },
        _ => s,
    }
}

// Blend RGBA8 source, dual-source, and destination pixels with channel write masking.
pub fn rop_blend_rgba8(
    cfg: RopBlendCfg,
    src: gpu_types::RgbaU8,
    src1: gpu_types::RgbaU8,
    dst: gpu_types::RgbaU8
) -> gpu_types::RgbaU8 {
    let blended = if !cfg.enable {
        src
    } else {
        let sf_r = blend_factor_ch(cfg.src_color_factor, false, src.r, src.a, dst.r, dst.a, cfg.blend_const.r, cfg.blend_const.a, src1.r, src1.a);
        let df_r = blend_factor_ch(cfg.dst_color_factor, false, src.r, src.a, dst.r, dst.a, cfg.blend_const.r, cfg.blend_const.a, src1.r, src1.a);
        let sf_g = blend_factor_ch(cfg.src_color_factor, false, src.g, src.a, dst.g, dst.a, cfg.blend_const.g, cfg.blend_const.a, src1.g, src1.a);
        let df_g = blend_factor_ch(cfg.dst_color_factor, false, src.g, src.a, dst.g, dst.a, cfg.blend_const.g, cfg.blend_const.a, src1.g, src1.a);
        let sf_b = blend_factor_ch(cfg.src_color_factor, false, src.b, src.a, dst.b, dst.a, cfg.blend_const.b, cfg.blend_const.a, src1.b, src1.a);
        let df_b = blend_factor_ch(cfg.dst_color_factor, false, src.b, src.a, dst.b, dst.a, cfg.blend_const.b, cfg.blend_const.a, src1.b, src1.a);
        let sf_a = blend_factor_ch(cfg.src_alpha_factor, true, src.a, src.a, dst.a, dst.a, cfg.blend_const.a, cfg.blend_const.a, src1.a, src1.a);
        let df_a = blend_factor_ch(cfg.dst_alpha_factor, true, src.a, src.a, dst.a, dst.a, cfg.blend_const.a, cfg.blend_const.a, src1.a, src1.a);

        gpu_types::RgbaU8 {
            r: blend_eq_ch(cfg.color_op, src.r, dst.r, sf_r, df_r),
            g: blend_eq_ch(cfg.color_op, src.g, dst.g, sf_g, df_g),
            b: blend_eq_ch(cfg.color_op, src.b, dst.b, sf_b, df_b),
            a: blend_eq_ch(cfg.alpha_op, src.a, dst.a, sf_a, df_a),
        }
    };

    gpu_types::RgbaU8 {
        r: if cfg.write_mask[0:1] { blended.r } else { dst.r },
        g: if cfg.write_mask[1:2] { blended.g } else { dst.g },
        b: if cfg.write_mask[2:3] { blended.b } else { dst.b },
        a: if cfg.write_mask[3:4] { blended.a } else { dst.a },
    }
}

//
// Tile Pipeline Step
//

// Return true if early-Z / Hi-Z suppression is permitted for PSO.dw15[20:17] (§8.2, §12.11).
pub fn rop_fs_early_z_allowed(pso_dw15: u32) -> bool {
    let depth_export = (pso_dw15 & gpu_types::GHCI_PSO_DW15_FS_DEPTH_EXPORT) != u32:0;
    let fs_discard = (pso_dw15 & gpu_types::GHCI_PSO_DW15_FS_DISCARD) != u32:0;
    let side_effects = (pso_dw15 & gpu_types::GHCI_PSO_DW15_FS_SIDE_EFFECTS) != u32:0;
    let force_early = (pso_dw15 & gpu_types::GHCI_PSO_DW15_FS_FORCE_EARLY_TESTS) != u32:0;
    (force_early && !depth_export) || (!side_effects && !fs_discard && !depth_export)
}

// Execute one fragment through dynamic D/S, depth-bounds, alpha blend, and LogicOp against tile state.
pub fn rop_pipe_step_ext(
    st: RopTileState,
    req: RopFragReq,
    dyn_st: RopDynamicDsState,
    is_front: bool,
    ds_bound: bool,
    logic_op_en: bool,
    logic_op: u4,
) -> (RopTileState, RopFragRsp) {
    let idx = req.pixel_idx;
    let cur_z = st.depth_buf[idx];
    let cur_s = st.stencil_buf[idx];
    let cur_c = st.color_buf[idx];

    let ds = rop_eval_depth_stencil_ext(
        req.ds_cfg, dyn_st, is_front, ds_bound, req.frag_z_fp32, cur_z, cur_s,
    );

    let src_u8 = gpu_types::RgbaU8 {
        r: fp_lib::fp32_to_unorm8(req.frag_color.r),
        g: fp_lib::fp32_to_unorm8(req.frag_color.g),
        b: fp_lib::fp32_to_unorm8(req.frag_color.b),
        a: fp_lib::fp32_to_unorm8(req.frag_color.a),
    };
    let src1_u8 = gpu_types::RgbaU8 {
        r: fp_lib::fp32_to_unorm8(req.frag_src1.r),
        g: fp_lib::fp32_to_unorm8(req.frag_src1.g),
        b: fp_lib::fp32_to_unorm8(req.frag_src1.b),
        a: fp_lib::fp32_to_unorm8(req.frag_src1.a),
    };

    let next_c = if ds.pass {
        if gpu_types::CFG_ROP_LOGICOP && logic_op_en {
            let src_p = ((src_u8.a as u32) << u32:24) | ((src_u8.b as u32) << u32:16) |
                        ((src_u8.g as u32) << u32:8) | (src_u8.r as u32);
            let dst_p = ((cur_c.a as u32) << u32:24) | ((cur_c.b as u32) << u32:16) |
                        ((cur_c.g as u32) << u32:8) | (cur_c.r as u32);
            let out_p = rop_logic_op(logic_op, src_p, dst_p);
            gpu_types::RgbaU8 {
                r: if req.blend_cfg.write_mask[0:1] { out_p[0:8] } else { cur_c.r },
                g: if req.blend_cfg.write_mask[1:2] { out_p[8:16] } else { cur_c.g },
                b: if req.blend_cfg.write_mask[2:3] { out_p[16:24] } else { cur_c.b },
                a: if req.blend_cfg.write_mask[3:4] { out_p[24:32] } else { cur_c.a },
            }
        } else {
            rop_blend_rgba8(req.blend_cfg, src_u8, src1_u8, cur_c)
        }
    } else {
        cur_c
    };

    let next_st = RopTileState {
        color_buf: update(st.color_buf, idx, next_c),
        depth_buf: update(st.depth_buf, idx, ds.new_depth),
        stencil_buf: update(st.stencil_buf, idx, ds.new_stencil),
    };
    let rsp = RopFragRsp {
        ds_pass: ds.pass,
        color_out: next_c,
        depth_out: ds.new_depth,
        stencil_out: ds.new_stencil,
    };
    (next_st, rsp)
}

// Execute one fragment through depth/stencil test and alpha blend against tile state.
pub fn rop_pipe_step(st: RopTileState, req: RopFragReq) -> (RopTileState, RopFragRsp) {
    rop_pipe_step_ext(st, req, rop_init_dynamic_ds_state(), true, true, false, u4:3)
}

// ============================================================================
// Procedures
// ============================================================================

//
// RopPipeProc (Stateful Tile/Pixel ROP Pipeline)
//

// Stateful ROP pipeline proc maintaining a 16-pixel tile color/depth/stencil buffer.
pub proc RopPipeProc {
    req_r: chan<RopFragReq> in;
    rsp_s: chan<RopFragRsp> out;

    init {
        let zero_c = gpu_types::RgbaU8 { r: u8:0, g: u8:0, b: u8:0, a: u8:0 };
        RopTileState {
            color_buf: gpu_types::RgbaU8[16]:[zero_c, ...],
            depth_buf: u32[16]:[u32:0x3F800000, ...], // 1.0f far plane
            stencil_buf: u8[16]:[u8:0, ...],
        }
    }

    config(req_r: chan<RopFragReq> in, rsp_s: chan<RopFragRsp> out) {
        (req_r, rsp_s)
    }

    next(state: RopTileState) {
        let (tok, req) = recv(join(), req_r);
        let (next_st, rsp) = rop_pipe_step(state, req);
        send(tok, rsp_s, rsp);
        next_st
    }
}

//
// RopNocWbProc (atg_rop_wb / atg_rop_occ over AMBA NoC AmbReq/AmbRsp)
//

// AMBA NoC-connected ROP writeback proc with 40-bit occlusion counter and fault propagation.
pub proc RopNocWbProc {
    req_r: chan<(u64, bool, bool, bool, RopFragReq)> in;
    dyn_in: chan<(RopDynamicDsState, bool, u4)> in;
    rsp_s: chan<(bool, u4, u40, RopFragRsp)> out;
    amb_req_s: chan<gpu_types::AmbReq> out;
    amb_rsp_r: chan<gpu_types::AmbRsp> in;

    init {
        let zero_c = gpu_types::RgbaU8 { r: u8:0, g: u8:0, b: u8:0, a: u8:0 };
        RopNocState {
            tile: RopTileState {
                color_buf: gpu_types::RgbaU8[16]:[zero_c, ...],
                depth_buf: u32[16]:[u32:0x3F800000, ...],
                stencil_buf: u8[16]:[u8:0, ...],
            },
            occ_cnt: u40:0,
            tag_cnt: u8:0,
            dyn_ds: rop_init_dynamic_ds_state(),
            logic_op_en: false,
            logic_op: u4:3,
        }
    }

    config(
        req_r: chan<(u64, bool, bool, bool, RopFragReq)> in,
        dyn_in: chan<(RopDynamicDsState, bool, u4)> in,
        rsp_s: chan<(bool, u4, u40, RopFragRsp)> out,
        amb_req_s: chan<gpu_types::AmbReq> out,
        amb_rsp_r: chan<gpu_types::AmbRsp> in,
    ) {
        (req_r, dyn_in, rsp_s, amb_req_s, amb_rsp_r)
    }

    next(state: RopNocState) {
        let (_, (dyn_msg, lop_en_msg, lop_msg), dyn_v) = recv_non_blocking(
            join(), dyn_in, (state.dyn_ds, state.logic_op_en, state.logic_op),
        );
        if dyn_v {
            RopNocState { dyn_ds: dyn_msg, logic_op_en: lop_en_msg, logic_op: lop_msg, ..state }
        } else {
            let (tok, (rt_base, is_prot_sess, rt_prot, rt_host_vis, req), req_v) = recv_non_blocking(
                join(), req_r,
                (u64:0, false, false, false, RopFragReq {
                    pixel_idx: u4:0,
                    frag_color: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
                    frag_src1: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
                    frag_z_fp32: u32:0,
                    ds_cfg: RopDepthStencilCfg {
                        depth_test_en: false, depth_write_en: false, depth_cmp_op: u3:0,
                        stencil_test_en: false, stencil_cmp_op: u3:0, stencil_ref: u8:0,
                        stencil_cmp_mask: u8:0, stencil_write_mask: u8:0,
                        stencil_fail_op: u3:0, stencil_pass_op: u3:0, stencil_zfail_op: u3:0,
                    },
                    blend_cfg: RopBlendCfg {
                        enable: false, src_color_factor: u5:1, dst_color_factor: u5:0, color_op: u3:0,
                        src_alpha_factor: u5:1, dst_alpha_factor: u5:0, alpha_op: u3:0,
                        blend_const: gpu_types::RgbaU8 { r: u8:0, g: u8:0, b: u8:0, a: u8:0 },
                        write_mask: u4:0,
                    },
                }),
            );
            if !req_v {
                state
            } else {
                let pm_fault = rop_protected_write_fault_kind(
                    is_prot_sess, rt_prot, rt_host_vis, gpu_types::CFG_CAP_MMU,
                );
                let bf_sc = rop_validate_blend_factor(req.blend_cfg.src_color_factor, gpu_types::CFG_ROP_DUAL_SOURCE);
                let bf_dc = rop_validate_blend_factor(req.blend_cfg.dst_color_factor, gpu_types::CFG_ROP_DUAL_SOURCE);
                let bf_sa = rop_validate_blend_factor(req.blend_cfg.src_alpha_factor, gpu_types::CFG_ROP_DUAL_SOURCE);
                let bf_da = rop_validate_blend_factor(req.blend_cfg.dst_alpha_factor, gpu_types::CFG_ROP_DUAL_SOURCE);
                let bf_fault = if bf_sc != gpu_types::GHCI_FAULT_KIND_NONE { bf_sc }
                               else if bf_dc != gpu_types::GHCI_FAULT_KIND_NONE { bf_dc }
                               else if bf_sa != gpu_types::GHCI_FAULT_KIND_NONE { bf_sa }
                               else { bf_da };
                let (next_tile, frag_rsp) = rop_pipe_step_ext(
                    state.tile, req, state.dyn_ds, true, true, state.logic_op_en, state.logic_op,
                );
                let next_occ = if frag_rsp.ds_pass { state.occ_cnt + u40:1 } else { state.occ_cnt };

                if !gpu_types::CFG_HAS_ROP {
                    send(tok, rsp_s, (false, gpu_types::GHCI_FAULT_KIND_KICK_ABSENT, state.occ_cnt, frag_rsp));
                    state
                } else if pm_fault != gpu_types::GHCI_FAULT_KIND_NONE {
                    send(tok, rsp_s, (false, pm_fault, state.occ_cnt, frag_rsp));
                    state
                } else if bf_fault != gpu_types::GHCI_FAULT_KIND_NONE {
                    send(tok, rsp_s, (false, bf_fault, state.occ_cnt, frag_rsp));
                    state
                } else if frag_rsp.ds_pass {
                    let px_addr = rt_base + ((req.pixel_idx as u64) << u64:2);
                    let packed = ((frag_rsp.color_out.a as u32) << u32:24) |
                                 ((frag_rsp.color_out.b as u32) << u32:16) |
                                 ((frag_rsp.color_out.g as u32) << u32:8) |
                                 (frag_rsp.color_out.r as u32);
                    let word_idx = px_addr[2:5];
                    let wdata_line = update(u32[8]:[u32:0, ...], word_idx, packed);
                    let tok = send(tok, amb_req_s, gpu_types::AmbReq {
                        write: true, line: gpu_types::amb_addr_to_line(px_addr),
                        be: u32:0x0000_000F << (px_addr[0:5] as u32),
                        wdata: wdata_line,
                        tag: state.tag_cnt, chk: false, tbl: false, slot: u6:0, session: u4:0,
                        exec_type: gpu_types::AMB_EXEC_WRITE,
                    });
                    let (tok, mrsp) = recv(tok, amb_rsp_r);
                    let fk = if mrsp.error { gpu_types::GHCI_FAULT_KIND_AXI_ERROR }
                             else { gpu_types::GHCI_FAULT_KIND_NONE };
                    let out_occ = if mrsp.error { state.occ_cnt } else { next_occ };
                    let out_tile = if mrsp.error { state.tile } else { next_tile };
                    send(tok, rsp_s, (!mrsp.error, fk, out_occ, frag_rsp));
                    RopNocState { tile: out_tile, occ_cnt: out_occ, tag_cnt: state.tag_cnt + u8:1, ..state }
                } else {
                    send(tok, rsp_s, (true, gpu_types::GHCI_FAULT_KIND_NONE, next_occ, frag_rsp));
                    RopNocState { tile: next_tile, occ_cnt: next_occ, ..state }
                }
            }
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_rop_stencil_ops() {
    assert_eq(rop_stencil_op(STENCIL_KEEP, u8:42, u8:99), u8:42);
    assert_eq(rop_stencil_op(STENCIL_ZERO, u8:42, u8:99), u8:0);
    assert_eq(rop_stencil_op(STENCIL_REPLACE, u8:42, u8:99), u8:99);
    assert_eq(rop_stencil_op(STENCIL_INCR, u8:255, u8:0), u8:255);
    assert_eq(rop_stencil_op(STENCIL_INCR, u8:10, u8:0), u8:11);
    assert_eq(rop_stencil_op(STENCIL_DECR, u8:0, u8:0), u8:0);
    assert_eq(rop_stencil_op(STENCIL_INVERT, u8:0x0F, u8:0), u8:0xF0);
    assert_eq(rop_stencil_op(STENCIL_INCR_WRAP, u8:255, u8:0), u8:0);
    assert_eq(rop_stencil_op(STENCIL_DECR_WRAP, u8:0, u8:0), u8:255);
}

#[test]
fn test_rop_depth_stencil_test() {
    let cfg = RopDepthStencilCfg {
        depth_test_en: true,
        depth_write_en: true,
        depth_cmp_op: gpu_types::CMP_LESS,
        stencil_test_en: true,
        stencil_cmp_op: gpu_types::CMP_EQUAL,
        stencil_ref: u8:1,
        stencil_cmp_mask: u8:0xFF,
        stencil_write_mask: u8:0xFF,
        stencil_fail_op: STENCIL_KEEP,
        stencil_pass_op: STENCIL_INCR,
        stencil_zfail_op: STENCIL_KEEP,
    };
    // Stencil 1 == 1, depth 0.5 < 1.0 -> pass, depth=0.5, stencil=2
    let r1 = rop_eval_depth_stencil(cfg, u32:0x3F000000, u32:0x3F800000, u8:1);
    assert_eq(r1.pass, true);
    assert_eq(r1.new_depth, u32:0x3F000000);
    assert_eq(r1.new_stencil, u8:2);

    // Stencil 0 != 1 -> fail, depth unchanged, stencil kept (0)
    let r2 = rop_eval_depth_stencil(cfg, u32:0x3F000000, u32:0x3F800000, u8:0);
    assert_eq(r2.pass, false);
    assert_eq(r2.new_depth, u32:0x3F800000);
    assert_eq(r2.new_stencil, u8:0);
}

#[test]
fn test_rop_blend_and_write_mask() {
    let src = gpu_types::RgbaU8 { r: u8:200, g: u8:100, b: u8:0, a: u8:128 };
    let dst = gpu_types::RgbaU8 { r: u8:100, g: u8:200, b: u8:50, a: u8:255 };
    let zero_c = gpu_types::RgbaU8 { r: u8:0, g: u8:0, b: u8:0, a: u8:0 };
    // SrcOver alpha blend: SRC_ALPHA, ONE_MINUS_SRC_ALPHA, write_mask = 0b0111 (mask out A)
    let cfg = RopBlendCfg {
        enable: true,
        src_color_factor: BLEND_FACTOR_SRC_ALPHA,
        dst_color_factor: BLEND_FACTOR_ONE_MINUS_SRC_ALPHA,
        color_op: BLEND_OP_ADD,
        src_alpha_factor: BLEND_FACTOR_ONE,
        dst_alpha_factor: BLEND_FACTOR_ZERO,
        alpha_op: BLEND_OP_ADD,
        blend_const: zero_c,
        write_mask: u4:0b0111,
    };
    let res = rop_blend_rgba8(cfg, src, zero_c, dst);
    // R: 200*128/255 + 100*127/255 = 100 + 50 = 150
    assert_eq(res.r, u8:150);
    assert_eq(res.g, u8:150);
    // A masked out -> stays dst.a (255)
    assert_eq(res.a, u8:255);
}

#[test_proc]
proc RopPipeProcTest {
    terminator: chan<bool> out;
    req_s: chan<RopFragReq> out;
    rsp_r: chan<RopFragRsp> in;

    config(terminator: chan<bool> out) {
        let (req_s, req_r) = chan<RopFragReq>("req");
        let (rsp_s, rsp_r) = chan<RopFragRsp>("rsp");
        spawn RopPipeProc(req_r, rsp_s);
        (terminator, req_s, rsp_r)
    }

    init { () }

    next(state: ()) {
        let ds_cfg = RopDepthStencilCfg {
            depth_test_en: true, depth_write_en: true, depth_cmp_op: gpu_types::CMP_LESS,
            stencil_test_en: true, stencil_cmp_op: gpu_types::CMP_ALWAYS,
            stencil_ref: u8:5, stencil_cmp_mask: u8:0xFF, stencil_write_mask: u8:0xFF,
            stencil_fail_op: STENCIL_KEEP, stencil_pass_op: STENCIL_REPLACE, stencil_zfail_op: STENCIL_KEEP,
        };
        let zero_c = gpu_types::RgbaU8 { r: u8:0, g: u8:0, b: u8:0, a: u8:0 };
        let blend_cfg = RopBlendCfg {
            enable: false,
            src_color_factor: BLEND_FACTOR_ONE, dst_color_factor: BLEND_FACTOR_ZERO, color_op: BLEND_OP_ADD,
            src_alpha_factor: BLEND_FACTOR_ONE, dst_alpha_factor: BLEND_FACTOR_ZERO, alpha_op: BLEND_OP_ADD,
            blend_const: zero_c, write_mask: u4:0xF,
        };
        // 1. Write red at z=0.5 to pixel 0 (initial z=1.0)
        let req1 = RopFragReq {
            pixel_idx: u4:0,
            frag_color: gpu_types::RgbaF32 { r: u32:0x3F800000, g: u32:0, b: u32:0, a: u32:0x3F800000 },
            frag_src1: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
            frag_z_fp32: u32:0x3F000000,
            ds_cfg: ds_cfg, blend_cfg: blend_cfg,
        };
        let tok = send(join(), req_s, req1);
        let (tok, rsp1) = recv(tok, rsp_r);
        assert_eq(rsp1.ds_pass, true);
        assert_eq(rsp1.color_out.r, u8:255);
        assert_eq(rsp1.stencil_out, u8:5);

        // 2. Write blue at z=0.75 (fails depth test against 0.5)
        let req2 = RopFragReq {
            pixel_idx: u4:0,
            frag_color: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0x3F800000, a: u32:0x3F800000 },
            frag_src1: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
            frag_z_fp32: u32:0x3F400000,
            ds_cfg: ds_cfg, blend_cfg: blend_cfg,
        };
        let tok = send(tok, req_s, req2);
        let (tok, rsp2) = recv(tok, rsp_r);
        assert_eq(rsp2.ds_pass, false);
        assert_eq(rsp2.color_out.r, u8:255); // Still red
        assert_eq(rsp2.depth_out, u32:0x3F000000); // Still 0.5
        send(tok, terminator, true);
    }
}

#[test]
fn test_rop_ghci_1_1_dyn_ds_bounds_resolve_and_layer() {
    let cfg = RopDepthStencilCfg {
        depth_test_en: false, depth_write_en: false, depth_cmp_op: gpu_types::CMP_ALWAYS,
        stencil_test_en: false, stencil_cmp_op: gpu_types::CMP_ALWAYS,
        stencil_ref: u8:1, stencil_cmp_mask: u8:0xFF, stencil_write_mask: u8:0xFF,
        stencil_fail_op: STENCIL_KEEP, stencil_pass_op: STENCIL_KEEP, stencil_zfail_op: STENCIL_KEEP,
    };

    let d0 = rop_init_dynamic_ds_state();
    // Dynamic depth: enable test + write + CMP_LESS (1)
    let d1 = rop_apply_dyn_depth_ext(d0, u3:0b111, u32:0b001_1_1);
    // Dynamic depth bounds: [0.25, 0.75], enable=1
    let d2 = rop_apply_dyn_depth_bounds(d1, u32:0x3E800000, u32:0x3F400000, u32:0x00000103);

    // Stored z = 0.5 (inside [0.25, 0.75]), frag z = 0.25 < 0.5 -> pass
    let r_pass = rop_eval_depth_stencil_ext(cfg, d2, true, true, u32:0x3E800000, u32:0x3F000000, u8:0);
    assert_eq(r_pass.pass, true);
    assert_eq(r_pass.depth_written, true);

    // Stored z = 0.9 (outside [0.25, 0.75]) -> reject even if frag z < stored z
    let r_fail = rop_eval_depth_stencil_ext(cfg, d2, true, true, u32:0x3E800000, u32:0x3F666666, u8:0);
    assert_eq(r_fail.pass, false);
    assert_eq(r_fail.depth_written, false);

    // NaN or min > max -> reject; unbound D/S -> pass
    assert_eq(rop_depth_bounds_pass(true, true, u32:0x3F400000, u32:0x3E800000, u32:0x3F000000), false);
    assert_eq(rop_depth_bounds_pass(true, true, u32:0x7FC00000, u32:0x3F800000, u32:0x3F000000), false);
    assert_eq(rop_depth_bounds_pass(true, false, u32:0x3F400000, u32:0x3E800000, u32:0x3F000000), true);

    // Dynamic stencil front vs back: cmp=ALWAYS(7), zfail=KEEP(0), pass=ZERO(1), fail=ZERO(1) -> 0b111_000_001_001 = 0xE09
    let d3 = rop_apply_dyn_stencil_ext(d2, u3:0b111, u32:0x0000_0020 | (u32:0xE09 << u32:6) | (u32:0xE00 << u32:18));
    let r_s_front = rop_eval_depth_stencil_ext(cfg, d3, true, true, u32:0x3E800000, u32:0x3F000000, u8:5);
    assert_eq(r_s_front.new_stencil, u8:0); // front pass=ZERO (1) -> 0

    // D/S Resolve MIN/MAX/SAMPLE_ZERO
    let ds_s = u32[4]:[u32:0x3F000000, u32:0x3E800000, u32:0x3F400000, u32:0x3F800000];
    assert_eq(rop_resolve_depth_samples(ds_s, u4:4, gpu_types::GHCI_RESOLVE_SAMPLE_ZERO), u32:0x3F000000);
    assert_eq(rop_resolve_depth_samples(ds_s, u4:4, gpu_types::GHCI_RESOLVE_MIN), u32:0x3E800000);
    assert_eq(rop_resolve_depth_samples(ds_s, u4:4, gpu_types::GHCI_RESOLVE_MAX), u32:0x3F800000);

    let st_s = u8[4]:[u8:10, u8:3, u8:20, u8:7];
    assert_eq(rop_resolve_stencil_samples(st_s, u4:4, gpu_types::GHCI_RESOLVE_MIN), u8:3);
    assert_eq(rop_resolve_stencil_samples(st_s, u4:4, gpu_types::GHCI_RESOLVE_MAX), u8:20);

    // Layered address offset
    let addr = rop_layer_byte_addr(u64:0x1000_0000, u16:2, u32:4096, u32:256, u16:16, u16:4, u16:1, u8:4);
    assert_eq(addr, u64:0x1000_0000 + u64:8192 + u64:256 + u64:16);

    // Multiview sparse view_mask (0b1010 -> layers 1 and 3 active, 0 and 2 untouched)
    assert_eq(rop_multiview_layer_active(u32:0b1010, u16:4, u16:0), false);
    assert_eq(rop_multiview_layer_active(u32:0b1010, u16:4, u16:1), true);
    assert_eq(rop_multiview_layer_active(u32:0b1010, u16:4, u16:2), false);
    assert_eq(rop_multiview_layer_active(u32:0b1010, u16:4, u16:3), true);
    assert_eq(rop_multiview_layer_active(u32:0, u16:4, u16:2), true);
    assert_eq(rop_multiview_layer_active(u32:0xFFFF_FFFF, u16:40, u16:32), false);

    // Protected Memory ROP write isolation & PERM_FAULT vs PROT_FAULT
    assert_eq(rop_protected_write_allowed(false, true, false), false);
    assert_eq(rop_protected_write_allowed(true, false, false), false);
    assert_eq(rop_protected_write_allowed(true, true, true), false);
    assert_eq(rop_protected_write_allowed(true, true, false), true);
    assert_eq(rop_protected_write_fault_kind(false, true, false, true), gpu_types::GHCI_FAULT_KIND_PERM_FAULT);
    assert_eq(rop_protected_write_fault_kind(false, true, false, false), gpu_types::GHCI_FAULT_KIND_PROT_FAULT);
    assert_eq(rop_protected_write_fault_kind(true, true, false, true), gpu_types::GHCI_FAULT_KIND_NONE);
}

#[test]
fn test_rop_cfg_gating_enabled_and_disabled() {
    let st0 = rop_init_dynamic_ds_state();
    // EDS disabled ignores depth/stencil overrides
    let st_eds_off = rop_apply_dyn_depth_ext_cfg(st0, u3:0b111, u32:0b001_1_1, false);
    assert_eq(st_eds_off.depth_test_ovr, false);
    // Depth bounds disabled passes regardless of stored_z
    assert_eq(rop_depth_bounds_pass_cfg(true, true, u32:0x3E800000, u32:0x3F400000, u32:0x3F800000, true), false);
    assert_eq(rop_depth_bounds_pass_cfg(true, true, u32:0x3E800000, u32:0x3F400000, u32:0x3F800000, false), true);
    // DS resolve disabled falls back to samples[0]
    let ds_s = u32[4]:[u32:0x3F000000, u32:0x3E800000, u32:0x3F400000, u32:0x3F800000];
    assert_eq(rop_resolve_depth_samples_cfg(ds_s, u4:4, gpu_types::GHCI_RESOLVE_MIN, true), u32:0x3E800000);
    assert_eq(rop_resolve_depth_samples_cfg(ds_s, u4:4, gpu_types::GHCI_RESOLVE_MIN, false), u32:0x3F000000);
    // Multiview disabled ignores view_mask; MAX_FB_LAYERS=1 clamps layer 1
    assert_eq(rop_multiview_layer_active_cfg(u32:0b1010, u16:4, u16:0, true, u16:256), false);
    assert_eq(rop_multiview_layer_active_cfg(u32:0b1010, u16:4, u16:0, false, u16:256), true);
    assert_eq(rop_multiview_layer_active_cfg(u32:0, u16:4, u16:1, false, u16:1), false);
    // Protected memory disabled allows access with NONE fault
    assert_eq(rop_protected_write_allowed_cfg(false, true, false, false), true);
    assert_eq(rop_protected_write_fault_kind_cfg(false, true, false, true, false), gpu_types::GHCI_FAULT_KIND_NONE);

    // independentResolveNone preserves prev_dst when mode == NONE
    assert_eq(rop_resolve_depth_preserve(ds_s, u32:0x3FC00000, u4:4, gpu_types::GHCI_RESOLVE_NONE, true), u32:0x3FC00000);
    assert_eq(rop_resolve_stencil_preserve(u8[4]:[u8:1, u8:2, u8:3, u8:4], u8:0x5A, u4:4, gpu_types::GHCI_RESOLVE_NONE, true), u8:0x5A);
    assert_eq(rop_validate_blend_factor(u5:15, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(rop_validate_blend_factor(u5:15, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(rop_logic_op(u4:6, u32:0xFF00, u32:0x0FF0), u32:0xF0F0);

    // depth_test_en == false must disable depth writes even when depth_write_en == true
    let no_dt_cfg = RopDepthStencilCfg {
        depth_test_en: false, depth_write_en: true, depth_cmp_op: gpu_types::CMP_LESS,
        stencil_test_en: false, stencil_cmp_op: gpu_types::CMP_ALWAYS,
        stencil_ref: u8:0, stencil_cmp_mask: u8:0xFF, stencil_write_mask: u8:0xFF,
        stencil_fail_op: STENCIL_KEEP, stencil_pass_op: STENCIL_KEEP, stencil_zfail_op: STENCIL_KEEP,
    };
    let no_dt_res = rop_eval_depth_stencil(no_dt_cfg, u32:0x3E800000, u32:0x3F000000, u8:0);
    assert_eq(no_dt_res.pass, true);
    assert_eq(no_dt_res.depth_written, false);
}

#[test_proc]
proc RopNocWbProcTest {
    terminator: chan<bool> out;
    req_s: chan<(u64, bool, bool, bool, RopFragReq)> out;
    dyn_s: chan<(RopDynamicDsState, bool, u4)> out;
    rsp_r: chan<(bool, u4, u40, RopFragRsp)> in;
    amb_req_r: chan<gpu_types::AmbReq> in;
    amb_rsp_s: chan<gpu_types::AmbRsp> out;

    init { () }

    config(terminator: chan<bool> out) {
        let (req_s, req_r) = chan<(u64, bool, bool, bool, RopFragReq)>("rop_req");
        let (dyn_s, dyn_r) = chan<(RopDynamicDsState, bool, u4)>("rop_dyn");
        let (rsp_s, rsp_r) = chan<(bool, u4, u40, RopFragRsp)>("rop_rsp");
        let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
        let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
        spawn RopNocWbProc(req_r, dyn_r, rsp_s, amb_req_s, amb_rsp_r);
        (terminator, req_s, dyn_s, rsp_r, amb_req_r, amb_rsp_s)
    }

    next(state: ()) {
        let ds_cfg = RopDepthStencilCfg {
            depth_test_en: true, depth_write_en: true, depth_cmp_op: gpu_types::CMP_LESS,
            stencil_test_en: false, stencil_cmp_op: gpu_types::CMP_ALWAYS,
            stencil_ref: u8:0, stencil_cmp_mask: u8:0xFF, stencil_write_mask: u8:0xFF,
            stencil_fail_op: STENCIL_KEEP, stencil_pass_op: STENCIL_KEEP, stencil_zfail_op: STENCIL_KEEP,
        };
        let zero_c = gpu_types::RgbaU8 { r: u8:0, g: u8:0, b: u8:0, a: u8:0 };
        let blend_cfg = RopBlendCfg {
            enable: false,
            src_color_factor: BLEND_FACTOR_ONE, dst_color_factor: BLEND_FACTOR_ZERO, color_op: BLEND_OP_ADD,
            src_alpha_factor: BLEND_FACTOR_ONE, dst_alpha_factor: BLEND_FACTOR_ZERO, alpha_op: BLEND_OP_ADD,
            blend_const: zero_c, write_mask: u4:0xF,
        };
        let frag = RopFragReq {
            pixel_idx: u4:0,
            frag_color: gpu_types::RgbaF32 { r: u32:0x3F800000, g: u32:0, b: u32:0, a: u32:0x3F800000 },
            frag_src1: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
            frag_z_fp32: u32:0x3F000000,
            ds_cfg: ds_cfg, blend_cfg: blend_cfg,
        };

        // 1. Passing fragment -> AmbReq write -> AmbRsp.error == true propagation
        let tok = send(join(), req_s, (u64:0x1000_0000, false, false, false, frag));
        let (tok, areq) = recv(tok, amb_req_r);
        assert_eq(areq.write, true);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: true, tag: areq.tag, rdata: u32[8]:[u32:0, ...], error: true,
        });
        let (tok, (ok1, fk1, occ1, _)) = recv(tok, rsp_r);
        assert_eq(ok1, false);
        assert_eq(fk1, gpu_types::GHCI_FAULT_KIND_AXI_ERROR);
        assert_eq(occ1, u40:0);

        // 2. Passing fragment at pixel_idx=3 -> wdata[3] populated and occ=1
        let frag3 = RopFragReq { pixel_idx: u4:3, ..frag };
        let tok = send(tok, req_s, (u64:0x1000_0000, false, false, false, frag3));
        let (tok, areq3) = recv(tok, amb_req_r);
        assert_eq(areq3.wdata[3], u32:0xFF00_00FF);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: true, tag: areq3.tag, rdata: u32[8]:[u32:0, ...], error: false,
        });
        let (tok, (ok3, fk3, occ3, _)) = recv(tok, rsp_r);
        assert_eq(ok3, true);
        assert_eq(fk3, gpu_types::GHCI_FAULT_KIND_NONE);
        assert_eq(occ3, u40:1);

        // 3. Dynamic depth-bounds reject + LogicOp persistence across fragments
        let dyn_db = RopDynamicDsState {
            depth_bounds_test_en: true,
            min_depth_bounds: u32:0x3F400000, // 0.75f (> frag_z 0.5f)
            max_depth_bounds: u32:0x3F800000,
            ..rop_init_dynamic_ds_state()
        };
        let tok = send(tok, dyn_s, (dyn_db, true, u4:10)); // INVERT (~dst)
        let tok = send(tok, req_s, (u64:0x1000_0000, false, false, false, frag3));
        let (tok, (ok_db, fk_db, occ_db, rsp_db)) = recv(tok, rsp_r);
        assert_eq(ok_db, true);
        assert_eq(fk_db, gpu_types::GHCI_FAULT_KIND_NONE);
        assert_eq(rsp_db.ds_pass, false);
        assert_eq(occ_db, u40:1);

        // 4. Disable depth_bounds, keep LogicOp INVERT persisted with write_mask=0b0111 -> preserves alpha (0x00)
        let tok = send(tok, dyn_s, (rop_init_dynamic_ds_state(), true, u4:10));
        let frag2 = RopFragReq {
            pixel_idx: u4:2,
            blend_cfg: RopBlendCfg { write_mask: u4:0b0111, ..frag.blend_cfg },
            ..frag
        };
        let tok = send(tok, req_s, (u64:0x1000_0000, false, false, false, frag2));
        let (tok, areq2) = recv(tok, amb_req_r);
        assert_eq(areq2.wdata[2], u32:0x00FF_FFFF);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: true, tag: areq2.tag, rdata: u32[8]:[u32:0, ...], error: false,
        });
        let (tok, (ok2, _, occ2, _)) = recv(tok, rsp_r);
        assert_eq(ok2, true);
        assert_eq(occ2, u40:2);
        assert_eq(rop_fs_early_z_allowed(u32:0), true);
        assert_eq(rop_fs_early_z_allowed(gpu_types::GHCI_PSO_DW15_FS_DISCARD), false);
        assert_eq(rop_fs_early_z_allowed(gpu_types::GHCI_PSO_DW15_FS_DEPTH_EXPORT), false);
        assert_eq(rop_fs_early_z_allowed(gpu_types::GHCI_PSO_DW15_FS_SIDE_EFFECTS), false);
        assert_eq(rop_fs_early_z_allowed(gpu_types::GHCI_PSO_DW15_FS_SIDE_EFFECTS | gpu_types::GHCI_PSO_DW15_FS_FORCE_EARLY_TESTS), true);
        assert_eq(rop_fs_early_z_allowed(gpu_types::GHCI_PSO_DW15_FS_DEPTH_EXPORT | gpu_types::GHCI_PSO_DW15_FS_FORCE_EARLY_TESTS), false);

        // 2. Protected-memory write violation -> rejected without AmbReq
        let tok = send(tok, req_s, (u64:0x1000_0000, false, true, false, frag));
        let (tok, (ok2, fk2, _, _)) = recv(tok, rsp_r);
        assert_eq(ok2, false);
        assert_eq(fk2, gpu_types::GHCI_FAULT_KIND_PERM_FAULT);

        send(tok, terminator, true);
    }
}
