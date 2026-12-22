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
    let depth_written = overall_pass && cfg.depth_write_en;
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

// Execute one fragment through depth/stencil test and alpha blend against tile state.
pub fn rop_pipe_step(st: RopTileState, req: RopFragReq) -> (RopTileState, RopFragRsp) {
    let idx = req.pixel_idx;
    let cur_z = st.depth_buf[idx];
    let cur_s = st.stencil_buf[idx];
    let cur_c = st.color_buf[idx];

    let ds = rop_eval_depth_stencil(req.ds_cfg, req.frag_z_fp32, cur_z, cur_s);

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
        rop_blend_rgba8(req.blend_cfg, src_u8, src1_u8, cur_c)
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
