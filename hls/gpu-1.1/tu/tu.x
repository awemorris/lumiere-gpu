// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Texture Unit (TU) Functional & Sampler Model

import common.gpu_types;
import common.fp_lib;

// ============================================================================
// Constants
// ============================================================================

//
// Texture Coordinate Wrap Modes (spec/gpu/tu/atg_tu_wrap.md)
//

pub const TU_WRAP_REPEAT: u3 = u3:0;                // Tile texture periodically
pub const TU_WRAP_MIRRORED_REPEAT: u3 = u3:1;       // Mirror every odd tile
pub const TU_WRAP_CLAMP_TO_EDGE: u3 = u3:2;         // Clamp to [0, N-1]
pub const TU_WRAP_CLAMP_TO_BORDER: u3 = u3:3;       // Out-of-bounds uses border color
pub const TU_WRAP_MIRROR_CLAMP_TO_EDGE: u3 = u3:4;  // Mirror once around 0 then clamp

// ============================================================================
// Structs
// ============================================================================

//
// Texture Footprint & Sampler Structures
//

// Wrapped 1D texel index and border-hit flag.
pub struct TuWrapOut {
    idx: u16,                           // Wrapped texel index in [0, N-1]
    border: bool,                       // True if coordinate falls outside [0, N-1] in border mode
}

// Single 2D texel tap coordinate in a bilinear footprint.
pub struct TuTapCoord {
    x: u16,                             // Wrapped texel X coordinate
    y: u16,                             // Wrapped texel Y coordinate
    border: bool,                       // True if tap samples border color
}

// 2x2 bilinear footprint coordinates and 8-bit interpolation fractions.
pub struct TuFootprint {
    t00: TuTapCoord,                    // Top-left tap (i0, j0)
    t10: TuTapCoord,                    // Top-right tap (i1, j0)
    t01: TuTapCoord,                    // Bottom-left tap (i0, j1)
    t11: TuTapCoord,                    // Bottom-right tap (i1, j1)
    fu: u8,                             // Horizontal bilinear fraction (0..255)
    fv: u8,                             // Vertical bilinear fraction (0..255)
}

// Texture sampler request packet with pre-fetched 2x2 texel/depth taps.
pub struct TuSampleReq {
    u: u32,                             // Normalized U coordinate (FP32)
    v: u32,                             // Normalized V coordinate (FP32)
    dref: u32,                          // Depth comparison reference (FP32)
    width: u16,                         // Texture width in texels
    height: u16,                        // Texture height in texels
    wrap_u: u3,                         // Horizontal wrap mode (TU_WRAP_*)
    wrap_v: u3,                         // Vertical wrap mode (TU_WRAP_*)
    bilinear: bool,                     // True for bilinear filtering, false for nearest
    compare_en: bool,                   // True to enable depth comparison sampler
    compare_op: u3,                     // Depth comparison operator (gpu_types::CMP_*)
    is_d32f: bool,                      // True for D32F depth format, false for D24
    border_color: gpu_types::RgbaU8,    // UNORM8 border color for border hits
    tex_rgba: gpu_types::RgbaU8[4],     // Pre-fetched 2x2 RGBA8 texels (00, 10, 01, 11)
    tex_depth: u32[4],                  // Pre-fetched 2x2 depth texels (00, 10, 01, 11)
}

// Texture sampler response containing computed footprint and filtered RGBA F32 color.
pub struct TuSampleRsp {
    footprint: TuFootprint,             // Computed 2x2 tap footprint and fractions
    color: gpu_types::RgbaF32,          // Filtered RGBA FP32 output color
}

//
// GHCI 1.1 Texel Buffer & Non-Uniform Indexing Structures
//

// Result of a TEXEL_BUFFER texf/fetch evaluation.
pub struct TuTexelBufOut {
    fault_kind: u4,                     // GHCI_FAULT_KIND_*
    byte_addr: u64,                     // 64-bit byte address when in-bounds
    oob: bool,                          // True if index out of [0, texel_count)
    color: gpu_types::RgbaF32,          // Fetched texel or OOB (0,0,0,1) default
}

// ============================================================================
// Functions
// ============================================================================

//
// Coordinate Wrapping (atg_tu_wrap)
//

// Compute positive modulo of signed integer i with positive period p without srem.
fn pos_mod(i: s32, p: s32) -> s32 {
    if p <= s32:1 {
        s32:0
    } else if (p & (p - s32:1)) == s32:0 {
        i & (p - s32:1)
    } else {
        // Bounded shift-subtract/add reduction (no combinational srem)
        let neg = i < s32:0;
        let mag = (if neg { -i } else { i }) as u32;
        let pu = p as u32;
        let rem = for (bit, r): (u32, u32) in u32:0..u32:24 {
            let sh = u32:23 - bit;
            let cand = (r << u32:1) | ((mag >> sh) & u32:1);
            if cand >= pu { cand - pu } else { cand }
        }(u32:0);
        if rem == u32:0 { s32:0 } else if neg { p - (rem as s32) } else { rem as s32 }
    }
}

// Wrap integer texel coordinate i into [0, n-1] or flag border hit.
pub fn tu_wrap_coord(i: s24, n: u16, mode: u3) -> TuWrapOut {
    let n_eff = if n == u16:0 { s32:1 } else { n as s32 };
    let is_i = i as s32;
    match mode {
        TU_WRAP_REPEAT => {
            let m = pos_mod(is_i, n_eff);
            TuWrapOut { idx: m as u16, border: false }
        },
        TU_WRAP_MIRRORED_REPEAT => {
            let two_n = n_eff * s32:2;
            let m = pos_mod(is_i, two_n);
            let folded = if m >= n_eff { (two_n - s32:1) - m } else { m };
            TuWrapOut { idx: folded as u16, border: false }
        },
        TU_WRAP_CLAMP_TO_EDGE => {
            let clamped = if is_i < s32:0 { s32:0 }
                          else if is_i >= n_eff { n_eff - s32:1 }
                          else { is_i };
            TuWrapOut { idx: clamped as u16, border: false }
        },
        TU_WRAP_CLAMP_TO_BORDER => {
            if is_i < s32:0 || is_i >= n_eff {
                TuWrapOut { idx: u16:0, border: true }
            } else {
                TuWrapOut { idx: is_i as u16, border: false }
            }
        },
        TU_WRAP_MIRROR_CLAMP_TO_EDGE => {
            let abs_i = if is_i < s32:0 { -s32:1 - is_i } else { is_i };
            let clamped = if abs_i >= n_eff { n_eff - s32:1 } else { abs_i };
            TuWrapOut { idx: clamped as u16, border: false }
        },
        _ => TuWrapOut { idx: u16:0, border: false },
    }
}

//
// Coordinate Conversion & 2x2 Bilinear Footprint (atg_tu_coord, atg_tu_foot)
//

// Convert normalized FP32 coordinate to Q16.8 fixed-point texel coordinate: floor(u * size * 256).
pub fn tu_norm_to_texel_q8(u_fp32: u32, size: u16) -> s32 {
    let size_fp = fp_lib::u32_to_fp32(size as u32);
    let scaled = fp_lib::fp32_mul(fp_lib::fp32_mul(u_fp32, size_fp), u32:0x43800000); // * 256.0
    let fl = fp_lib::fp32_floor(scaled);
    fp_lib::fp32_to_s32(fl)
}

// Compute nearest-neighbor tap coordinate without -0.5 half-texel offset.
pub fn tu_nearest_footprint(
    u_fp32: u32, v_fp32: u32,
    width: u16, height: u16,
    wrap_u: u3, wrap_v: u3
) -> TuFootprint {
    let cu = tu_norm_to_texel_q8(u_fp32, width);
    let cv = tu_norm_to_texel_q8(v_fp32, height);
    let i0 = (cu >> 8) as s24;
    let j0 = (cv >> 8) as s24;
    let wu0 = tu_wrap_coord(i0, width, wrap_u);
    let wv0 = tu_wrap_coord(j0, height, wrap_v);
    let t0 = TuTapCoord { x: wu0.idx, y: wv0.idx, border: wu0.border || wv0.border };
    TuFootprint {
        t00: t0, t10: t0, t01: t0, t11: t0,
        fu: u8:0, fv: u8:0,
    }
}

// Compute 2x2 bilinear tap coordinates and 8-bit fractional weights from normalized (u, v).
pub fn tu_bilinear_footprint(
    u_fp32: u32, v_fp32: u32,
    width: u16, height: u16,
    wrap_u: u3, wrap_v: u3
) -> TuFootprint {
    let cu = tu_norm_to_texel_q8(u_fp32, width);
    let cv = tu_norm_to_texel_q8(v_fp32, height);
    let cu_half = cu - s32:128;
    let cv_half = cv - s32:128;

    let i0 = (cu_half >> 8) as s24;
    let i1 = i0 + s24:1;
    let j0 = (cv_half >> 8) as s24;
    let j1 = j0 + s24:1;

    let fu = (cu_half as u32)[0:8];
    let fv = (cv_half as u32)[0:8];

    let wu0 = tu_wrap_coord(i0, width, wrap_u);
    let wu1 = tu_wrap_coord(i1, width, wrap_u);
    let wv0 = tu_wrap_coord(j0, height, wrap_v);
    let wv1 = tu_wrap_coord(j1, height, wrap_v);

    TuFootprint {
        t00: TuTapCoord { x: wu0.idx, y: wv0.idx, border: wu0.border || wv0.border },
        t10: TuTapCoord { x: wu1.idx, y: wv0.idx, border: wu1.border || wv0.border },
        t01: TuTapCoord { x: wu0.idx, y: wv1.idx, border: wu0.border || wv1.border },
        t11: TuTapCoord { x: wu1.idx, y: wv1.idx, border: wu1.border || wv1.border },
        fu: fu,
        fv: fv,
    }
}

//
// 2x2 Bilinear Tap Weights & Lerp (atg_tu_filter)
//

// Compute 2x2 bilinear tap weights summing to 65536 from 8-bit fractions (fu, fv).
pub fn tu_bilinear_weights(fu: u8, fv: u8) -> u32[4] {
    let wu0 = u32:256 - (fu as u32);
    let wu1 = fu as u32;
    let wv0 = u32:256 - (fv as u32);
    let wv1 = fv as u32;
    [wu0 * wv0, wu1 * wv0, wu0 * wv1, wu1 * wv1]
}

// Bilinearly interpolate 4 UNORM8 channel values to FP32 in [0.0, 1.0].
pub fn tu_bilinear_lerp_ch(t00: u8, t10: u8, t01: u8, t11: u8, fu: u8, fv: u8) -> u32 {
    let w = tu_bilinear_weights(fu, fv);
    let sum = (t00 as u32) * w[0] + (t10 as u32) * w[1] + (t01 as u32) * w[2] + (t11 as u32) * w[3];
    if sum == u32:0 {
        u32:0x00000000
    } else if sum == u32:255 * u32:65536 {
        u32:0x3F800000
    } else {
        // sum / (255 * 65536) = sum * (1.0 / 16711680.0)
        // 1.0 / (255 * 65536) in FP32 = 0x33808081
        let sum_fp = fp_lib::u32_to_fp32(sum);
        fp_lib::fp32_mul(sum_fp, u32:0x33808081)
    }
}

// Bilinearly interpolate 4 RGBA8 texels to RGBA FP32.
pub fn tu_bilinear_lerp_rgba8(
    t00: gpu_types::RgbaU8, t10: gpu_types::RgbaU8,
    t01: gpu_types::RgbaU8, t11: gpu_types::RgbaU8,
    fu: u8, fv: u8
) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: tu_bilinear_lerp_ch(t00.r, t10.r, t01.r, t11.r, fu, fv),
        g: tu_bilinear_lerp_ch(t00.g, t10.g, t01.g, t11.g, fu, fv),
        b: tu_bilinear_lerp_ch(t00.b, t10.b, t01.b, t11.b, fu, fv),
        a: tu_bilinear_lerp_ch(t00.a, t10.a, t01.a, t11.a, fu, fv),
    }
}

//
// Compare Sampler with atg_depth_pass (D32F / D24)
//

// Convert an FP32 value to a signed-magnitude s33 ordering key for depth comparison.
pub fn tu_fp32_order_key(raw: u32) -> s33 {
    let exp = raw[23:31];
    let sign = raw[31:32];
    if exp == u8:0 {
        s33:0  // +/-0 and denormals map to 0
    } else {
        let mag = raw[0:31] as s33;
        if sign == u1:1 { -mag } else { mag }
    }
}

// Clamp FP32 depth to [0.0, 1.0] and convert to UNORM24.
pub fn tu_fp32_to_unorm24(f: u32) -> u24 {
    let clamped = fp_lib::fp32_clamp01(f);
    let scaled = fp_lib::fp32_mul(clamped, u32:0x4B7FFFFF); // * (2^24 - 1 = 16777215.0)
    let rounded = fp_lib::fp32_add(scaled, u32:0x3F000000);
    let iv = fp_lib::fp32_to_u32(rounded);
    if iv >= u32:0x00FFFFFF { u24:0xFFFFFF } else { iv[0:24] }
}

// Evaluate depth comparison for a single texel (D32F or D24), returning 255 or 0.
pub fn tu_compare_sample(cmp_op: u3, dref: u32, texel_d: u32, is_d32f: bool) -> u8 {
    let pass = if is_d32f {
        let is_nan = fp_lib::fp32_is_nan(dref) || fp_lib::fp32_is_nan(texel_d);
        let ka = tu_fp32_order_key(dref);
        let kb = tu_fp32_order_key(texel_d);
        gpu_types::atg_depth_pass(cmp_op, ka, kb, is_nan)
    } else {
        let ref24 = tu_fp32_to_unorm24(dref) as s33;
        let tex24 = (texel_d[0:24]) as s33;
        gpu_types::atg_depth_pass(cmp_op, ref24, tex24, false)
    };
    if pass { u8:255 } else { u8:0 }
}

//
// Sampler Evaluation
//

// Evaluate a full texture sample request (footprint, border/compare, and filter).
pub fn tu_sample_eval(req: TuSampleReq) -> TuSampleRsp {
    let do_bilinear = req.bilinear && gpu_types::CFG_TU_ENABLE_BILINEAR;
    let fp = if do_bilinear {
        tu_bilinear_footprint(req.u, req.v, req.width, req.height, req.wrap_u, req.wrap_v)
    } else {
        tu_nearest_footprint(req.u, req.v, req.width, req.height, req.wrap_u, req.wrap_v)
    };
    let b00 = fp.t00.border;
    let b10 = fp.t10.border;
    let b01 = fp.t01.border;
    let b11 = fp.t11.border;

    let eff_rgba: gpu_types::RgbaU8[4] = if req.compare_en {
        let c0 = tu_compare_sample(req.compare_op, req.dref, req.tex_depth[0], req.is_d32f);
        let c1 = tu_compare_sample(req.compare_op, req.dref, req.tex_depth[1], req.is_d32f);
        let c2 = tu_compare_sample(req.compare_op, req.dref, req.tex_depth[2], req.is_d32f);
        let c3 = tu_compare_sample(req.compare_op, req.dref, req.tex_depth[3], req.is_d32f);
        [
            if b00 { req.border_color } else { gpu_types::RgbaU8 { r: c0, g: u8:0, b: u8:0, a: u8:255 } },
            if b10 { req.border_color } else { gpu_types::RgbaU8 { r: c1, g: u8:0, b: u8:0, a: u8:255 } },
            if b01 { req.border_color } else { gpu_types::RgbaU8 { r: c2, g: u8:0, b: u8:0, a: u8:255 } },
            if b11 { req.border_color } else { gpu_types::RgbaU8 { r: c3, g: u8:0, b: u8:0, a: u8:255 } },
        ]
    } else {
        [
            if b00 { req.border_color } else { req.tex_rgba[0] },
            if b10 { req.border_color } else { req.tex_rgba[1] },
            if b01 { req.border_color } else { req.tex_rgba[2] },
            if b11 { req.border_color } else { req.tex_rgba[3] },
        ]
    };

    let color = if do_bilinear {
        tu_bilinear_lerp_rgba8(eff_rgba[0], eff_rgba[1], eff_rgba[2], eff_rgba[3], fp.fu, fp.fv)
    } else {
        gpu_types::RgbaF32 {
            r: fp_lib::unorm8_to_fp32(eff_rgba[0].r),
            g: fp_lib::unorm8_to_fp32(eff_rgba[0].g),
            b: fp_lib::unorm8_to_fp32(eff_rgba[0].b),
            a: fp_lib::unorm8_to_fp32(eff_rgba[0].a),
        }
    };

    TuSampleRsp { footprint: fp, color: color }
}

//
// GHCI 1.1 Texel Buffer, MirrorClampToEdge & Non-Uniform Index Support
//

// Validate sampler wrap mode against CAP_MIRROR_CLAMP_TO_EDGE (Word 18[6]).
pub fn tu_validate_sampler_wrap(mode: u3, cap_mirror_clamp_to_edge: bool) -> u4 {
    let eff_cap = cap_mirror_clamp_to_edge && gpu_types::CFG_ENABLE_MIRROR_CLAMP_TO_EDGE;
    if mode > TU_WRAP_MIRROR_CLAMP_TO_EDGE {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if mode == TU_WRAP_MIRROR_CLAMP_TO_EDGE && !eff_cap {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Validate GhciTextureDescriptor when flags[6] (TEXEL_BUFFER) == 1 with explicit enable gate.
pub fn tu_validate_texel_buffer_desc_cfg(
    desc: gpu_types::GhciTextureDescriptor,
    element_bytes: u32,
    fmt_buf_utb: bool,
    enable_texel_buffer: bool,
) -> u4 {
    let texel_count = ((desc.height as u32) << u32:16) | (desc.width as u32);
    // max(element_bytes, 16) == 16 for all 1..16B formats -> check 16B alignment via low 4 bits
    let align_ok = (element_bytes > u32:0) && (desc.base_address[0:4] == u4:0);
    let bad_flags = (desc.flags[0:6] != u6:0) || (desc.flags[7:16] != u9:0) ||
                    (desc.flags[6:7] != u1:1);
    let swiz_bad = (desc.component_swizzle[12:32] != u20:0) ||
                   (desc.component_swizzle[0:3] > u3:5) ||
                   (desc.component_swizzle[3:6] > u3:5) ||
                   (desc.component_swizzle[6:9] > u3:5) ||
                   (desc.component_swizzle[9:12] > u3:5);
    if !enable_texel_buffer || texel_count == u32:0 || !align_ok || desc.dimension != u8:0 ||
       bad_flags || swiz_bad || desc.mip_levels != u8:1 || desc.sample_count != u8:1 ||
       desc.depth != u16:1 || desc.row_pitch_bytes != u32:0 || desc.slice_pitch_bytes != u32:0 ||
       !fmt_buf_utb {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Validate GhciTextureDescriptor when flags[6] (TEXEL_BUFFER) == 1.
pub fn tu_validate_texel_buffer_desc(
    desc: gpu_types::GhciTextureDescriptor,
    element_bytes: u32,
    fmt_buf_utb: bool,
) -> u4 {
    tu_validate_texel_buffer_desc_cfg(
        desc, element_bytes, fmt_buf_utb, gpu_types::CFG_ENABLE_TEXEL_BUFFER,
    )
}

// Evaluate texf on a TEXEL_BUFFER descriptor with explicit enable gate.
pub fn tu_texel_buffer_fetch_cfg(
    desc: gpu_types::GhciTextureDescriptor,
    idx: s32,
    element_bytes: u32,
    is_int: bool,
    texel_val: gpu_types::RgbaF32,
    has_const_offset: bool,
    is_texf: bool,
    enable_texel_buffer: bool,
) -> TuTexelBufOut {
    if !enable_texel_buffer || !is_texf || has_const_offset {
        TuTexelBufOut {
            fault_kind: gpu_types::GHCI_FAULT_KIND_INVALID_OP,
            byte_addr: u64:0,
            oob: false,
            color: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0 },
        }
    } else {
        let texel_count = ((desc.height as u32) << u32:16) | (desc.width as u32);
        let oob = (idx as u32) >= texel_count;
        let one = if is_int { u32:1 } else { u32:0x3F800000 };
        if oob {
            TuTexelBufOut {
                fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
                byte_addr: u64:0,
                oob: true,
                color: gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: one },
            }
        } else {
            let addr = desc.base_address + ((idx as u32) as u64) * (element_bytes as u64);
            TuTexelBufOut {
                fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
                byte_addr: addr,
                oob: false,
                color: texel_val,
            }
        }
    }
}

// Evaluate texf on a TEXEL_BUFFER descriptor (64-bit byte address + typed OOB (0,0,0,1)).
pub fn tu_texel_buffer_fetch(
    desc: gpu_types::GhciTextureDescriptor,
    idx: s32,
    element_bytes: u32,
    is_int: bool,
    texel_val: gpu_types::RgbaF32,
    has_const_offset: bool,
    is_texf: bool,
) -> TuTexelBufOut {
    tu_texel_buffer_fetch_cfg(
        desc, idx, element_bytes, is_int, texel_val, has_const_offset, is_texf,
        gpu_types::CFG_ENABLE_TEXEL_BUFFER,
    )
}

// Evaluate texsz on a TEXEL_BUFFER descriptor with explicit enable gate (0=w, 1=h, 2=d, 3=s).
pub fn tu_texel_buffer_size_cfg(
    desc: gpu_types::GhciTextureDescriptor,
    sub_imm: u2,
    rs1: u32,
    cap_msaa: bool,
    enable_texel_buffer: bool,
) -> (u4, u32) {
    if !enable_texel_buffer {
        (gpu_types::GHCI_FAULT_KIND_INVALID_OP, u32:0)
    } else {
        match sub_imm {
            u2:0 => (gpu_types::GHCI_FAULT_KIND_NONE,
                     if rs1 == u32:0 { ((desc.height as u32) << u32:16) | (desc.width as u32) } else { u32:0 }),
            u2:1 => (gpu_types::GHCI_FAULT_KIND_NONE, u32:1), // .l (levels)
            u2:2 => (gpu_types::GHCI_FAULT_KIND_NONE, u32:1), // .d (depth)
            _ => if cap_msaa { (gpu_types::GHCI_FAULT_KIND_NONE, u32:1) } // .s (samples)
                 else { (gpu_types::GHCI_FAULT_KIND_INVALID_OP, u32:0) },
        }
    }
}

// Evaluate texsz on a TEXEL_BUFFER descriptor (sub_imm: 0=size, 1=.l, 2=.d, 3=.s).
pub fn tu_texel_buffer_size(desc: gpu_types::GhciTextureDescriptor, sub_imm: u2, rs1: u32) -> u32 {
    let (_, val) = tu_texel_buffer_size_cfg(
        desc, sub_imm, rs1, gpu_types::CFG_ENABLE_MSAA, gpu_types::CFG_ENABLE_TEXEL_BUFFER,
    );
    val
}

// Validate non-uniform .idx descriptor indexing (per §12.9, divergent .idx without cap is undefined, no fault).
pub fn tu_check_non_uniform_idx(all_lanes_equal: bool, cap_non_uniform_tex_idx: bool) -> u4 {
    if all_lanes_equal || (cap_non_uniform_tex_idx && gpu_types::CFG_ENABLE_NON_UNIFORM_TEX_IDX) {
        gpu_types::GHCI_FAULT_KIND_NONE
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

//
// GHCI 1.1 Optional Sampler Features (Minmax, Y'CbCr, ASTC)
//

// Validate GhciSamplerDescriptor reduction_mode against CAP_SAMPLER_MINMAX & FMT2.
pub fn tu_validate_sampler_minmax(
    reduction_mode: u2,
    compare_en: bool,
    ycbcr_en: bool,
    fmt2_minmax_ok: bool,
    cap_sampler_minmax: bool,
) -> u4 {
    let eff_cap = cap_sampler_minmax && gpu_types::CFG_ENABLE_SAMPLER_MINMAX;
    if reduction_mode == u2:3 {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if reduction_mode != gpu_types::GHCI_SAMPLER_RED_AVG {
        if !eff_cap || compare_en || ycbcr_en || !fmt2_minmax_ok {
            gpu_types::GHCI_FAULT_KIND_INVALID_OP
        } else {
            gpu_types::GHCI_FAULT_KIND_NONE
        }
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Reduce two FP32 scalar values for Min/Max sampler, excluding zero-weight or NaN lanes.
fn tu_minmax_pair(acc_valid: bool, acc: u32, w_nz: bool, val: u32, is_max: bool) -> (bool, u32) {
    let val_is_nan = fp_lib::fp32_is_nan(val);
    if !w_nz || val_is_nan {
        (acc_valid, acc)
    } else if !acc_valid {
        (true, val)
    } else if is_max {
        (true, fp_lib::fp32_max(acc, val))
    } else {
        (true, fp_lib::fp32_min(acc, val))
    }
}

// Compute component-wise Min/Max reduction across 4 footprint texels (ignoring zero weights & NaNs).
pub fn tu_reduce_minmax_4(
    t: gpu_types::RgbaF32[4],
    w_nz: bool[4],
    is_max: bool,
) -> gpu_types::RgbaF32 {
    let (vr0, r0) = tu_minmax_pair(false, u32:0x7FC00000, w_nz[0], t[0].r, is_max);
    let (vr1, r1) = tu_minmax_pair(vr0, r0, w_nz[1], t[1].r, is_max);
    let (vr2, r2) = tu_minmax_pair(vr1, r1, w_nz[2], t[2].r, is_max);
    let (_, r3) = tu_minmax_pair(vr2, r2, w_nz[3], t[3].r, is_max);

    let (vg0, g0) = tu_minmax_pair(false, u32:0x7FC00000, w_nz[0], t[0].g, is_max);
    let (vg1, g1) = tu_minmax_pair(vg0, g0, w_nz[1], t[1].g, is_max);
    let (vg2, g2) = tu_minmax_pair(vg1, g1, w_nz[2], t[2].g, is_max);
    let (_, g3) = tu_minmax_pair(vg2, g2, w_nz[3], t[3].g, is_max);

    let (vb0, b0) = tu_minmax_pair(false, u32:0x7FC00000, w_nz[0], t[0].b, is_max);
    let (vb1, b1) = tu_minmax_pair(vb0, b0, w_nz[1], t[1].b, is_max);
    let (vb2, b2) = tu_minmax_pair(vb1, b1, w_nz[2], t[2].b, is_max);
    let (_, b3) = tu_minmax_pair(vb2, b2, w_nz[3], t[3].b, is_max);

    let (va0, a0) = tu_minmax_pair(false, u32:0x7FC00000, w_nz[0], t[0].a, is_max);
    let (va1, a1) = tu_minmax_pair(va0, a0, w_nz[1], t[1].a, is_max);
    let (va2, a2) = tu_minmax_pair(va1, a1, w_nz[2], t[2].a, is_max);
    let (_, a3) = tu_minmax_pair(va2, a2, w_nz[3], t[3].a, is_max);

    gpu_types::RgbaF32 { r: r3, g: g3, b: b3, a: a3 }
}

// Validate GhciYcbcrConversionDesc, image dimensions, and per-bit FMT2 flags against CAP_SAMPLER_YCBCR.
pub fn tu_validate_ycbcr_desc(
    format: u8,
    ycbcr: gpu_types::GhciYcbcrConversionDesc,
    width: u16,
    height: u16,
    is_tiled: bool,
    fmt2: u64,
    cap_ycbcr: bool,
) -> u4 {
    let is_ycbcr_fmt = format >= gpu_types::GHCI_FMT_G8B8G8R8_422_UNORM &&
                       format <= gpu_types::GHCI_FMT_G8_B8R8_2PLANE_422_UNORM;
    let is_1plane = format == gpu_types::GHCI_FMT_G8B8G8R8_422_UNORM ||
                    format == gpu_types::GHCI_FMT_B8G8R8G8_422_UNORM;
    let is_2plane = format == gpu_types::GHCI_FMT_G8_B8R8_2PLANE_420_UNORM ||
                    format == gpu_types::GHCI_FMT_G8_B8R8_2PLANE_422_UNORM;
    let is_420 = format == gpu_types::GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM ||
                 format == gpu_types::GHCI_FMT_G8_B8R8_2PLANE_420_UNORM;
    let dim_bad = width == u16:0 || height == u16:0 ||
                  (width & u16:1) != u16:0 || (is_420 && (height & u16:1) != u16:0);
    let swiz_bad = ycbcr.components[0:3] > u3:5 || ycbcr.components[3:6] > u3:5 ||
                   ycbcr.components[6:9] > u3:5 || ycbcr.components[9:12] > u3:5 ||
                   ycbcr.components[12:32] != u20:0;
    let fields_bad = ycbcr.ycbcr_model > u8:4 || ycbcr.ycbcr_range > u8:1 ||
                     ycbcr.x_chroma_offset > u8:1 || ycbcr.y_chroma_offset > u8:1 ||
                     ycbcr.chroma_filter > u8:1 || ycbcr.force_explicit_reconstruction > u8:1 ||
                     ycbcr.reserved0_nz || ycbcr.reserved1_nz ||
                     swiz_bad;
    let shift = if is_tiled { u64:0 } else { u64:12 };
    let has_mid = (fmt2 & (gpu_types::FMT2_OPT_MIDPOINT_CHROMA << shift)) != u64:0;
    let has_cos = (fmt2 & (gpu_types::FMT2_OPT_COSITED_CHROMA << shift)) != u64:0;
    let has_lin = (fmt2 & (gpu_types::FMT2_OPT_SAMPLED_YCBCR_LINEAR << shift)) != u64:0;
    let has_disj = (fmt2 & (gpu_types::FMT2_OPT_DISJOINT << shift)) != u64:0;
    let x_ok = if ycbcr.x_chroma_offset == u8:1 { has_mid } else { has_cos };
    let y_ok = if ycbcr.y_chroma_offset == u8:1 { has_mid } else { has_cos };
    let lin_ok = ycbcr.chroma_filter == u8:0 || has_lin;
    let disj_ok = (ycbcr.plane1_va == u64:0 && ycbcr.plane2_va == u64:0) || has_disj;
    let p1_bad = if is_1plane {
        ycbcr.plane1_offset_bytes != u32:0 || ycbcr.plane1_va != u64:0 || ycbcr.chroma_row_pitch_bytes != u32:0
    } else if ycbcr.plane1_va != u64:0 {
        ycbcr.plane1_offset_bytes != u32:0 || ycbcr.plane1_va[0:6] != u6:0
    } else {
        ycbcr.plane1_offset_bytes == u32:0 || ycbcr.plane1_offset_bytes[0:6] != u6:0
    };
    let p2_bad = if is_1plane || is_2plane {
        ycbcr.plane2_offset_bytes != u32:0 || ycbcr.plane2_va != u64:0
    } else if ycbcr.plane2_va != u64:0 {
        ycbcr.plane2_offset_bytes != u32:0 || ycbcr.plane2_va[0:6] != u6:0
    } else {
        ycbcr.plane2_offset_bytes == u32:0 || ycbcr.plane2_offset_bytes[0:6] != u6:0
    };
    let eff_ycbcr = cap_ycbcr && gpu_types::CFG_ENABLE_SAMPLER_YCBCR;
    if !eff_ycbcr || !is_ycbcr_fmt || !x_ok || !y_ok || !lin_ok || !disj_ok ||
       dim_bad || fields_bad || p1_bad || p2_bad {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Validate GhciSamplerDescriptor & GhciTextureDescriptor rules for Y'CbCr sampling (§8.3).
pub fn tu_validate_ycbcr_sampler_and_tex(
    ycbcr_en: bool,
    ycbcr_conv_idx: u4,
    ycbcr_table_va: u64,
    compare_en: bool,
    reduction_mode: u2,
    unnormalized_coords: bool,
    wrap_u: u3,
    wrap_v: u3,
    wrap_w: u3,
    tex_desc: gpu_types::GhciTextureDescriptor,
    is_texl_or_texb: bool,
    cap_ycbcr: bool,
) -> u4 {
    let is_ycbcr_fmt = tex_desc.format >= gpu_types::GHCI_FMT_G8B8G8R8_422_UNORM &&
                       tex_desc.format <= gpu_types::GHCI_FMT_G8_B8R8_2PLANE_422_UNORM;
    if !ycbcr_en {
        if ycbcr_conv_idx != u4:0 || is_ycbcr_fmt {
            gpu_types::GHCI_FAULT_KIND_INVALID_OP
        } else {
            gpu_types::GHCI_FAULT_KIND_NONE
        }
    } else {
        let eff_ycbcr = cap_ycbcr && gpu_types::CFG_ENABLE_SAMPLER_YCBCR;
        let samp_bad = !eff_ycbcr || ycbcr_table_va == u64:0 || compare_en ||
                       reduction_mode != gpu_types::GHCI_SAMPLER_RED_AVG || unnormalized_coords ||
                       wrap_u != TU_WRAP_CLAMP_TO_EDGE || wrap_v != TU_WRAP_CLAMP_TO_EDGE ||
                       wrap_w != TU_WRAP_CLAMP_TO_EDGE;
        let is_array = (tex_desc.flags & (gpu_types::GHCI_TEX_FLAG_ARRAY as u16)) != u16:0;
        let is_tb = (tex_desc.flags & (gpu_types::GHCI_TEX_FLAG_TEXEL_BUFFER as u16)) != u16:0;
        let is_sten = (tex_desc.flags & (gpu_types::GHCI_TEX_FLAG_STENCIL_ASPECT as u16)) != u16:0;
        let tex_bad = !is_ycbcr_fmt || tex_desc.dimension != u8:1 || tex_desc.mip_levels != u8:1 ||
                      is_array || is_tb || is_sten || tex_desc.sample_count != u8:1 || !is_texl_or_texb;
        if samp_bad || tex_bad {
            gpu_types::GHCI_FAULT_KIND_INVALID_OP
        } else {
            gpu_types::GHCI_FAULT_KIND_NONE
        }
    }
}

// Return (bw, bh) block dimensions for ASTC formats 0xA0..0xCD (returns (0, 0) if not ASTC).
pub fn tu_astc_block_dims(format: u8) -> (u8, u8) {
    let idx = if format >= u8:0xA0 && format <= u8:0xBB {
        (format - u8:0xA0) >> u8:1
    } else if format >= u8:0xC0 && format <= u8:0xCD {
        format - u8:0xC0
    } else {
        u8:255
    };
    match idx {
        u8:0  => (u8:4,  u8:4),
        u8:1  => (u8:5,  u8:4),
        u8:2  => (u8:5,  u8:5),
        u8:3  => (u8:6,  u8:5),
        u8:4  => (u8:6,  u8:6),
        u8:5  => (u8:8,  u8:5),
        u8:6  => (u8:8,  u8:6),
        u8:7  => (u8:8,  u8:8),
        u8:8  => (u8:10, u8:5),
        u8:9  => (u8:10, u8:6),
        u8:10 => (u8:10, u8:8),
        u8:11 => (u8:10, u8:10),
        u8:12 => (u8:12, u8:10),
        u8:13 => (u8:12, u8:12),
        _     => (u8:0,  u8:0),
    }
}

// Compute ceil(width / bw) without combinational udiv for ASTC block widths {4,5,6,8,10,12}.
fn tu_astc_blocks_x(width: u16, bw: u8) -> u32 {
    let w32 = width as u32;
    let num = w32 + (bw as u32) - u32:1;
    match bw {
        u8:4 => num >> u32:2,
        u8:8 => num >> u32:3,
        u8:5 => (num * u32:52429) >> u32:18,
        u8:6 => (num * u32:43691) >> u32:18,
        u8:10 => (num * u32:52429) >> u32:19,
        u8:12 => (num * u32:43691) >> u32:19,
        _ => u32:0,
    }
}

// Validate ASTC LDR/HDR/sRGB capability and compute linear block row pitch in bytes (no udiv).
pub fn tu_astc_row_bytes(
    format: u8,
    width: u16,
    cap_astc: bool,
    cap_astc_hdr: bool,
    cap_srgb: bool,
) -> (u4, u32) {
    let eff_astc = cap_astc && gpu_types::CFG_ENABLE_ASTC;
    let eff_astc_hdr = cap_astc_hdr && gpu_types::CFG_ENABLE_ASTC_HDR;
    let is_ldr = format >= u8:0xA0 && format <= u8:0xBB;
    let is_hdr = format >= u8:0xC0 && format <= u8:0xCD;
    let is_srgb = is_ldr && ((format & u8:1) == u8:1);
    let (bw, _) = tu_astc_block_dims(format);
    if bw == u8:0 || width == u16:0 || (is_ldr && !eff_astc) ||
       (is_hdr && (!eff_astc || !eff_astc_hdr)) || (is_srgb && !cap_srgb) {
        (gpu_types::GHCI_FAULT_KIND_INVALID_OP, u32:0)
    } else {
        let blocks_x = tu_astc_blocks_x(width, bw);
        (gpu_types::GHCI_FAULT_KIND_NONE, blocks_x * u32:16)
    }
}

// Return true if all 32 bytes of GhciTextureDescriptor are 0 (GHCI 1.1 null descriptor).
pub fn tu_is_null_tex_desc(desc: gpu_types::GhciTextureDescriptor) -> bool {
    desc.base_address == u64:0 && desc.width == u16:0 && desc.height == u16:0 &&
    desc.depth == u16:0 && desc.row_pitch_bytes == u32:0 && desc.slice_pitch_bytes == u32:0 &&
    desc.format == u8:0 && desc.mip_levels == u8:0 && desc.sample_count == u8:0 &&
    desc.dimension == u8:0 && desc.flags == u16:0 && desc.component_swizzle == u32:0
}

// Compute linear texture row stride in bytes honoring flags[7] (ROW_ALIGN_16_TEXELS) or flags[4:3] (texels).
pub fn tu_tex_row_bytes(width: u16, bpe: u8, flags: u16) -> u32 {
    let w = width as u32;
    let b = bpe as u32;
    let ra16 = (flags & gpu_types::GHCI_TEX_FLAG_ROW_ALIGN_16_TEXELS) != u16:0;
    let align_texels = if ra16 { u32:16 } else { u32:1 << (flags[3:5] as u32) };
    ((w + align_texels - u32:1) & !(align_texels - u32:1)) * b
}

// Validate GHCI 1.1 baseline texture descriptor rules (null descriptor, flags[7], TILED 2B/4B, slice_pitch).
pub fn tu_validate_tex_desc_ghci11(
    desc: gpu_types::GhciTextureDescriptor,
    bpe: u8,
    is_blk: bool,
    is_ycbcr: bool,
    cap_msaa: bool,
    cap_blt_tile: bool,
) -> u4 {
    if tu_is_null_tex_desc(desc) {
        gpu_types::GHCI_FAULT_KIND_NONE
    } else {
        let is_tiled = (desc.flags & (gpu_types::GHCI_TEX_FLAG_TILED as u16)) != u16:0;
        let is_array = (desc.flags & (gpu_types::GHCI_TEX_FLAG_ARRAY as u16)) != u16:0;
        let is_tb = (desc.flags & (gpu_types::GHCI_TEX_FLAG_TEXEL_BUFFER as u16)) != u16:0;
        let is_ra16 = (desc.flags & gpu_types::GHCI_TEX_FLAG_ROW_ALIGN_16_TEXELS) != u16:0;
        let rsvd_flags = (desc.flags[8:16] != u8:0) || (desc.flags[1:2] != u1:0);
        let ra16_bad = is_ra16 && (desc.sample_count != u8:1 || is_tiled || is_blk || is_ycbcr || is_tb);
        let tiled_bad = is_tiled && (is_blk || ((bpe != u8:2) && (bpe != u8:4)));
        let array_dim_bad = is_array && ((desc.dimension == u8:2) || (desc.dimension == u8:3));
        let row_b = if desc.row_pitch_bytes != u32:0 {
            desc.row_pitch_bytes
        } else {
            tu_tex_row_bytes(desc.width, bpe, desc.flags)
        };
        let plane_bytes = ((row_b as u64) * (desc.height as u64) + u64:63) & u64:0xFFFF_FFFF_FFFF_FFC0;
        let slice_bad = if desc.slice_pitch_bytes == u32:0 {
            false
        } else if desc.dimension == u8:2 {
            (desc.slice_pitch_bytes as u64) != plane_bytes
        } else if (desc.dimension == u8:3) || is_array {
            (desc.slice_pitch_bytes[0:6] != u6:0) || ((desc.slice_pitch_bytes as u64) < plane_bytes)
        } else {
            false
        };
        if (desc.sample_count > u8:1) && !cap_msaa {
            gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
        } else if is_tiled && !cap_blt_tile {
            gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
        } else if rsvd_flags || ra16_bad || tiled_bad || array_dim_bad || slice_bad {
            gpu_types::GHCI_FAULT_KIND_INVALID_OP
        } else {
            gpu_types::GHCI_FAULT_KIND_NONE
        }
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// TuSamplerProc
//

// Texture sampler proc receiving TuSampleReq and emitting TuSampleRsp.
pub proc TuSamplerProc {
    req_r: chan<TuSampleReq> in;
    rsp_s: chan<TuSampleRsp> out;

    init { u32:0 }

    config(req_r: chan<TuSampleReq> in, rsp_s: chan<TuSampleRsp> out) {
        (req_r, rsp_s)
    }

    next(count: u32) {
        let (tok, req) = recv(join(), req_r);
        let rsp = tu_sample_eval(req);
        send(tok, rsp_s, rsp);
        count + u32:1
    }
}

// AMBA NoC-connected texture sampler proc (atg_tu_cache + filter) with AmbRsp.error propagation.
pub proc TuNocSamplerProc {
    req_r: chan<(u64, TuSampleReq)> in;
    rsp_s: chan<(bool, TuSampleRsp)> out;
    amb_req_s: chan<gpu_types::AmbReq> out;
    amb_rsp_r: chan<gpu_types::AmbRsp> in;

    init { u8:0 }

    config(
        req_r: chan<(u64, TuSampleReq)> in,
        rsp_s: chan<(bool, TuSampleRsp)> out,
        amb_req_s: chan<gpu_types::AmbReq> out,
        amb_rsp_r: chan<gpu_types::AmbRsp> in,
    ) {
        (req_r, rsp_s, amb_req_s, amb_rsp_r)
    }

    next(tag_cnt: u8) {
        let (tok, (tex_base, req)) = recv(join(), req_r);
        let wrap_u_ok = tu_validate_sampler_wrap(req.wrap_u, gpu_types::CFG_ENABLE_MIRROR_CLAMP_TO_EDGE) ==
                        gpu_types::GHCI_FAULT_KIND_NONE;
        let wrap_v_ok = tu_validate_sampler_wrap(req.wrap_v, gpu_types::CFG_ENABLE_MIRROR_CLAMP_TO_EDGE) ==
                        gpu_types::GHCI_FAULT_KIND_NONE;
        if !gpu_types::CFG_HAS_TU || !wrap_u_ok || !wrap_v_ok {
            send(tok, rsp_s, (true, tu_sample_eval(req)));
            tag_cnt
        } else {
            let do_bilinear = req.bilinear && gpu_types::CFG_TU_ENABLE_BILINEAR;
            let fp = if do_bilinear {
                tu_bilinear_footprint(req.u, req.v, req.width, req.height, req.wrap_u, req.wrap_v)
            } else {
                tu_nearest_footprint(req.u, req.v, req.width, req.height, req.wrap_u, req.wrap_v)
            };
            let taps = [fp.t00, fp.t10, fp.t01, fp.t11];
            let num_taps = if do_bilinear { u32:4 } else { u32:1 };
            let (tok, any_err, tap_rgba, tap_depth) =
                for (ti, acc): (u32, (token, bool, gpu_types::RgbaU8[4], u32[4])) in u32:0..u32:4 {
                    let (t_in, err_in, rgba_in, depth_in) = acc;
                    let tap = taps[ti];
                    if (ti >= num_taps) || err_in || tap.border {
                        (t_in, err_in, rgba_in, depth_in)
                    } else {
                        let texel_addr = tex_base + ((tap.y as u64) * (req.width as u64) + (tap.x as u64)) * u64:4;
                        let t_req = send(t_in, amb_req_s, gpu_types::AmbReq {
                            write: false, line: gpu_types::amb_addr_to_line(texel_addr),
                            be: u32:0xFFFF_FFFF, wdata: u32[8]:[u32:0, ...], tag: tag_cnt + ti[0:8],
                            chk: false, tbl: false, slot: u6:0, session: u4:0,
                            exec_type: gpu_types::AMB_EXEC_READ,
                        });
                        let (t_rsp, mrsp) = recv(t_req, amb_rsp_r);
                        let word = mrsp.rdata[texel_addr[2:5]];
                        let px = gpu_types::RgbaU8 {
                            r: word[0:8], g: word[8:16], b: word[16:24], a: word[24:32],
                        };
                        (t_rsp, err_in || mrsp.error, update(rgba_in, ti, px), update(depth_in, ti, word))
                    }
                }((tok, false, req.tex_rgba, req.tex_depth));
            let eff_req = if any_err {
                req
            } else if !do_bilinear {
                TuSampleReq {
                    tex_rgba: [tap_rgba[0], tap_rgba[0], tap_rgba[0], tap_rgba[0]],
                    tex_depth: [tap_depth[0], tap_depth[0], tap_depth[0], tap_depth[0]],
                    ..req
                }
            } else {
                TuSampleReq {
                    tex_rgba: tap_rgba,
                    tex_depth: tap_depth,
                    ..req
                }
            };
            let rsp = tu_sample_eval(eff_req);
            send(tok, rsp_s, (any_err, rsp));
            tag_cnt + u8:4
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_tu_wrap_modes() {
    // REPEAT on width 8
    assert_eq(tu_wrap_coord(s24:-1, u16:8, TU_WRAP_REPEAT), TuWrapOut { idx: u16:7, border: false });
    assert_eq(tu_wrap_coord(s24:9, u16:8, TU_WRAP_REPEAT), TuWrapOut { idx: u16:1, border: false });
    // MIRRORED_REPEAT on width 8: 8 -> 7, 15 -> 0, -1 -> 0
    assert_eq(tu_wrap_coord(s24:8, u16:8, TU_WRAP_MIRRORED_REPEAT), TuWrapOut { idx: u16:7, border: false });
    assert_eq(tu_wrap_coord(s24:-1, u16:8, TU_WRAP_MIRRORED_REPEAT), TuWrapOut { idx: u16:0, border: false });
    // CLAMP_TO_EDGE on width 8
    assert_eq(tu_wrap_coord(s24:-3, u16:8, TU_WRAP_CLAMP_TO_EDGE), TuWrapOut { idx: u16:0, border: false });
    assert_eq(tu_wrap_coord(s24:10, u16:8, TU_WRAP_CLAMP_TO_EDGE), TuWrapOut { idx: u16:7, border: false });
    // CLAMP_TO_BORDER on width 8
    assert_eq(tu_wrap_coord(s24:-1, u16:8, TU_WRAP_CLAMP_TO_BORDER), TuWrapOut { idx: u16:0, border: true });
    assert_eq(tu_wrap_coord(s24:5, u16:8, TU_WRAP_CLAMP_TO_BORDER), TuWrapOut { idx: u16:5, border: false });
}

#[test]
fn test_tu_bilinear_lerp() {
    // Equal weights (fu=128, fv=128) on (0, 255, 255, 0) -> ~0.5
    let r = tu_bilinear_lerp_ch(u8:0, u8:255, u8:255, u8:0, u8:128, u8:128);
    assert_eq(r, u32:0x3F000000);
    // All 255 -> 1.0
    assert_eq(tu_bilinear_lerp_ch(u8:255, u8:255, u8:255, u8:255, u8:64, u8:192), u32:0x3F800000);
    // Weights sum to 65536
    let w = tu_bilinear_weights(u8:73, u8:199);
    assert_eq(w[0] + w[1] + w[2] + w[3], u32:65536);
}

#[test]
fn test_tu_compare_sampler() {
    // D32F: 0.25 < 0.5 -> pass (255)
    assert_eq(tu_compare_sample(gpu_types::CMP_LESS, u32:0x3E800000, u32:0x3F000000, true), u8:255);
    // D32F: 0.75 < 0.5 -> fail (0)
    assert_eq(tu_compare_sample(gpu_types::CMP_LESS, u32:0x3F400000, u32:0x3F000000, true), u8:0);
    // D32F: NaN with CMP_NOT_EQUAL -> pass (255), with CMP_LESS -> fail (0)
    assert_eq(tu_compare_sample(gpu_types::CMP_NOT_EQUAL, u32:0x7FC00000, u32:0x3F000000, true), u8:255);
    assert_eq(tu_compare_sample(gpu_types::CMP_LESS, u32:0x7FC00000, u32:0x3F000000, true), u8:0);
    // D24: 0.5f (~0x800000) <= 0x800000 -> pass
    assert_eq(tu_compare_sample(gpu_types::CMP_LESS_OR_EQUAL, u32:0x3F000000, u32:0x00800000, false), u8:255);
}

#[test_proc]
proc TuSamplerProcTest {
    terminator: chan<bool> out;
    req_s: chan<TuSampleReq> out;
    rsp_r: chan<TuSampleRsp> in;

    config(terminator: chan<bool> out) {
        let (req_s, req_r) = chan<TuSampleReq>("req");
        let (rsp_s, rsp_r) = chan<TuSampleRsp>("rsp");
        spawn TuSamplerProc(req_r, rsp_s);
        (terminator, req_s, rsp_r)
    }

    init { () }

    next(state: ()) {
        let black = gpu_types::RgbaU8 { r: u8:0, g: u8:0, b: u8:0, a: u8:255 };
        let white = gpu_types::RgbaU8 { r: u8:255, g: u8:255, b: u8:255, a: u8:255 };
        let req1 = TuSampleReq {
            u: u32:0x3F000000, v: u32:0x3F000000, // 0.5, 0.5 on 4x4 -> texel center (1.5, 1.5)
            dref: u32:0,
            width: u16:4, height: u16:4,
            wrap_u: TU_WRAP_CLAMP_TO_EDGE, wrap_v: TU_WRAP_CLAMP_TO_EDGE,
            bilinear: true, compare_en: false, compare_op: gpu_types::CMP_LESS, is_d32f: true,
            border_color: black,
            tex_rgba: [black, white, white, black],
            tex_depth: [u32:0, u32:0, u32:0, u32:0],
        };
        let tok = send(join(), req_s, req1);
        let (tok, rsp1) = recv(tok, rsp_r);
        assert_eq(rsp1.footprint.fu, u8:128);
        assert_eq(rsp1.footprint.fv, u8:128);
        assert_eq(rsp1.color.r, u32:0x3F000000); // 0.5f
        assert_eq(rsp1.color.a, u32:0x3F800000); // 1.0f

        // Compare sampler PCF test: 2 of 4 pass -> 0.5f red
        let req2 = TuSampleReq {
            u: u32:0x3F000000, v: u32:0x3F000000,
            dref: u32:0x3F000000, // 0.5f
            width: u16:4, height: u16:4,
            wrap_u: TU_WRAP_CLAMP_TO_EDGE, wrap_v: TU_WRAP_CLAMP_TO_EDGE,
            bilinear: true, compare_en: true, compare_op: gpu_types::CMP_LESS, is_d32f: true,
            border_color: black,
            tex_rgba: [black, black, black, black],
            tex_depth: [u32:0x3E800000, u32:0x3F800000, u32:0x3F800000, u32:0x3E800000], // 0.25, 1.0, 1.0, 0.25
        };
        let tok = send(tok, req_s, req2);
        let (tok, rsp2) = recv(tok, rsp_r);
        assert_eq(rsp2.color.r, u32:0x3F000000); // 50% shadow pass
        send(tok, terminator, true);
    }
}

#[test]
fn test_tu_ghci_1_1_texel_buffer_mirror_and_non_uniform() {
    // MirrorClampToEdge wrap + capability guard
    assert_eq(tu_wrap_coord(s24:-1, u16:8, TU_WRAP_MIRROR_CLAMP_TO_EDGE), TuWrapOut { idx: u16:0, border: false });
    assert_eq(tu_wrap_coord(s24:-4, u16:8, TU_WRAP_MIRROR_CLAMP_TO_EDGE), TuWrapOut { idx: u16:3, border: false });
    assert_eq(tu_wrap_coord(s24:-10, u16:8, TU_WRAP_MIRROR_CLAMP_TO_EDGE), TuWrapOut { idx: u16:7, border: false });
    assert_eq(tu_validate_sampler_wrap(TU_WRAP_MIRROR_CLAMP_TO_EDGE, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_validate_sampler_wrap(TU_WRAP_MIRROR_CLAMP_TO_EDGE, true), gpu_types::GHCI_FAULT_KIND_NONE);

    // Non-uniform .idx (undefined without cap, no fault per §12.9)
    assert_eq(tu_check_non_uniform_idx(false, false), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(tu_check_non_uniform_idx(false, true), gpu_types::GHCI_FAULT_KIND_NONE);

    // TEXEL_BUFFER descriptor (> 65536 elements: width=0, height=1 -> 65536 elements)
    let tb_desc = gpu_types::GhciTextureDescriptor {
        base_address: u64:0x1000_0010,
        width: u16:0,
        height: u16:1,
        depth: u16:1,
        row_pitch_bytes: u32:0,
        slice_pitch_bytes: u32:0,
        format: gpu_types::GHCI_FMT_R32G32B32A32_SFLOAT,
        mip_levels: u8:1,
        sample_count: u8:1,
        dimension: u8:0,
        flags: gpu_types::GHCI_TEX_FLAG_TEXEL_BUFFER as u16,
        component_swizzle: gpu_types::GHCI_SWIZZLE_IDENTITY,
    };
    assert_eq(tu_validate_texel_buffer_desc(tb_desc, u32:16, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(tu_texel_buffer_size(tb_desc, u2:0, u32:0), u32:65536);
    assert_eq(tu_texel_buffer_size(tb_desc, u2:1, u32:0), u32:1);

    let val = gpu_types::RgbaF32 { r: u32:1, g: u32:2, b: u32:3, a: u32:4 };
    let hit = tu_texel_buffer_fetch(tb_desc, s32:10, u32:16, false, val, false, true);
    assert_eq(hit.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(hit.oob, false);
    assert_eq(hit.byte_addr, u64:0x1000_00B0);

    // OOB float -> (0,0,0,1.0f), OOB int -> (0u,0u,0u,1u)
    let oob_f = tu_texel_buffer_fetch(tb_desc, s32:65536, u32:16, false, val, false, true);
    assert_eq(oob_f.oob, true);
    assert_eq(oob_f.color.a, u32:0x3F800000);
    let oob_i = tu_texel_buffer_fetch(tb_desc, s32:-1, u32:16, true, val, false, true);
    assert_eq(oob_i.oob, true);
    assert_eq(oob_i.color.a, u32:1);

    // Non-zero ConstOffset or non-texf -> INVALID_OP
    let bad_off = tu_texel_buffer_fetch(tb_desc, s32:0, u32:16, false, val, true, true);
    assert_eq(bad_off.fault_kind, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
}

#[test]
fn test_tu_ghci_1_1_minmax_ycbcr_and_astc() {
    // Sampler Minmax validation & reduction (zero-weight exclusion + NaN skip)
    assert_eq(tu_validate_sampler_minmax(gpu_types::GHCI_SAMPLER_RED_MIN, false, false, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(tu_validate_sampler_minmax(u2:3, false, false, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_validate_sampler_minmax(gpu_types::GHCI_SAMPLER_RED_MIN, false, false, false, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_validate_sampler_minmax(gpu_types::GHCI_SAMPLER_RED_MIN, false, false, true, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_validate_sampler_minmax(gpu_types::GHCI_SAMPLER_RED_MAX, true, false, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_validate_sampler_minmax(gpu_types::GHCI_SAMPLER_RED_MAX, false, true, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    let t = [
        gpu_types::RgbaF32 { r: u32:0x3F800000, g: u32:0x40000000, b: u32:0x7FC00000, a: u32:0x3F800000 }, // 1.0, 2.0, NaN, 1.0
        gpu_types::RgbaF32 { r: u32:0x40400000, g: u32:0x3F000000, b: u32:0x3E800000, a: u32:0x3F800000 }, // 3.0, 0.5, 0.25, 1.0
        gpu_types::RgbaF32 { r: u32:0x00000000, g: u32:0x00000000, b: u32:0x00000000, a: u32:0x00000000 }, // weight=0 (excluded)
        gpu_types::RgbaF32 { r: u32:0x40800000, g: u32:0x40800000, b: u32:0x40800000, a: u32:0x3F800000 }, // 4.0, 4.0, 4.0, 1.0
    ];
    let red_min = tu_reduce_minmax_4(t, [true, true, false, true], false);
    assert_eq(red_min.r, u32:0x3F800000); // 1.0 (0.0 excluded by w_nz=false)
    assert_eq(red_min.g, u32:0x3F000000); // 0.5
    assert_eq(red_min.b, u32:0x3E800000); // 0.25 (NaN skipped)
    let red_max = tu_reduce_minmax_4(t, [true, true, false, true], true);
    assert_eq(red_max.r, u32:0x40800000); // 4.0
    assert_eq(red_max.b, u32:0x40800000); // 4.0
    let nan_only = [t[0], t[0], t[0], t[0]];
    assert_eq(tu_reduce_minmax_4(nan_only, [true, false, false, false], false).b, u32:0x7FC00000);

    // Y'CbCr validation (per-bit FMT2, swizzle bounds, 1/2/3-plane, disjoint, sampler/tex)
    let fmt2_ycbcr = gpu_types::FMT2_LIN_MIDPOINT_CHROMA | gpu_types::FMT2_LIN_COSITED_CHROMA |
                     gpu_types::FMT2_LIN_SAMPLED_YCBCR_LINEAR | gpu_types::FMT2_LIN_DISJOINT;
    let ydesc = gpu_types::GhciYcbcrConversionDesc {
        ycbcr_model: u8:2, ycbcr_range: u8:1, x_chroma_offset: u8:1, y_chroma_offset: u8:1,
        chroma_filter: u8:1, force_explicit_reconstruction: u8:0, reserved0_nz: false,
        plane1_offset_bytes: u32:0x1000, plane2_offset_bytes: u32:0,
        plane1_va: u64:0, plane2_va: u64:0, chroma_row_pitch_bytes: u32:0,
        components: u32:0, reserved1_nz: false,
    };
    assert_eq(tu_validate_ycbcr_desc(gpu_types::GHCI_FMT_G8_B8R8_2PLANE_420_UNORM, ydesc, u16:64, u16:64, false, fmt2_ycbcr, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(tu_validate_ycbcr_desc(gpu_types::GHCI_FMT_G8_B8R8_2PLANE_420_UNORM, ydesc, u16:0, u16:64, false, fmt2_ycbcr, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_validate_ycbcr_desc(gpu_types::GHCI_FMT_G8_B8R8_2PLANE_420_UNORM, ydesc, u16:64, u16:63, false, fmt2_ycbcr, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_validate_ycbcr_desc(gpu_types::GHCI_FMT_G8_B8R8_2PLANE_420_UNORM, gpu_types::GhciYcbcrConversionDesc { components: u32:6, ..ydesc }, u16:64, u16:64, false, fmt2_ycbcr, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_validate_ycbcr_desc(gpu_types::GHCI_FMT_G8_B8R8_2PLANE_420_UNORM, gpu_types::GhciYcbcrConversionDesc { ycbcr_model: u8:5, ..ydesc }, u16:64, u16:64, false, fmt2_ycbcr, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    // 1-plane 0xD0 & 3-plane 0xD2 disjoint
    let y1 = gpu_types::GhciYcbcrConversionDesc { plane1_offset_bytes: u32:0, ..ydesc };
    assert_eq(tu_validate_ycbcr_desc(gpu_types::GHCI_FMT_G8B8G8R8_422_UNORM, y1, u16:64, u16:64, false, fmt2_ycbcr, true), gpu_types::GHCI_FAULT_KIND_NONE);
    let y3 = gpu_types::GhciYcbcrConversionDesc { plane1_offset_bytes: u32:0, plane1_va: u64:0x2000_0000, plane2_va: u64:0x2001_0000, ..ydesc };
    assert_eq(tu_validate_ycbcr_desc(gpu_types::GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM, y3, u16:64, u16:64, false, fmt2_ycbcr, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(tu_validate_ycbcr_desc(gpu_types::GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM, y3, u16:64, u16:64, false, u64:0, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    let ytex = gpu_types::GhciTextureDescriptor {
        base_address: u64:0x1000_0000, width: u16:64, height: u16:64, depth: u16:1,
        row_pitch_bytes: u32:64, slice_pitch_bytes: u32:0,
        format: gpu_types::GHCI_FMT_G8_B8R8_2PLANE_420_UNORM,
        mip_levels: u8:1, sample_count: u8:1, dimension: u8:1, flags: u16:0,
        component_swizzle: gpu_types::GHCI_SWIZZLE_IDENTITY,
    };
    assert_eq(tu_validate_ycbcr_sampler_and_tex(true, u4:0, u64:0x1000, false, gpu_types::GHCI_SAMPLER_RED_AVG, false, TU_WRAP_CLAMP_TO_EDGE, TU_WRAP_CLAMP_TO_EDGE, TU_WRAP_CLAMP_TO_EDGE, ytex, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(tu_validate_ycbcr_sampler_and_tex(false, u4:0, u64:0, false, gpu_types::GHCI_SAMPLER_RED_AVG, false, TU_WRAP_CLAMP_TO_EDGE, TU_WRAP_CLAMP_TO_EDGE, TU_WRAP_CLAMP_TO_EDGE, ytex, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_validate_ycbcr_sampler_and_tex(true, u4:0, u64:0x1000, false, gpu_types::GHCI_SAMPLER_RED_AVG, false, TU_WRAP_CLAMP_TO_EDGE, TU_WRAP_CLAMP_TO_EDGE, TU_WRAP_CLAMP_TO_EDGE, ytex, false, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // ASTC LDR/HDR/sRGB block dims & pitch
    let (fk_ldr, rb_ldr) = tu_astc_row_bytes(gpu_types::GHCI_FMT_ASTC_12X12_SRGB_BLK, u16:25, true, false, true);
    assert_eq(fk_ldr, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(rb_ldr, u32:48); // ceil(25/12) * 16 = 3 * 16
    assert_eq(tu_astc_row_bytes(gpu_types::GHCI_FMT_ASTC_12X12_SRGB_BLK, u16:25, true, false, false).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_astc_row_bytes(gpu_types::GHCI_FMT_ASTC_4X4_UNORM_BLK, u16:16, false, false, true).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_astc_row_bytes(gpu_types::GHCI_FMT_ASTC_4X4_SFLOAT_BLK, u16:16, false, true, true).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_astc_row_bytes(u8:0xBC, u16:16, true, true, true).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_astc_row_bytes(gpu_types::GHCI_FMT_ASTC_4X4_UNORM_BLK, u16:0, true, true, true).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    let (fk_hdr_ok, rb_hdr) = tu_astc_row_bytes(gpu_types::GHCI_FMT_ASTC_4X4_SFLOAT_BLK, u16:16, true, true, true);
    assert_eq(fk_hdr_ok, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(rb_hdr, u32:64);
}

#[test]
fn test_tu_cfg_gating_enabled_and_disabled() {
    let tb_desc = gpu_types::GhciTextureDescriptor {
        base_address: u64:0x4000_0000,
        width: u16:1024, height: u16:0, depth: u16:1,
        row_pitch_bytes: u32:0, slice_pitch_bytes: u32:0,
        format: gpu_types::GHCI_FMT_R32G32B32A32_SFLOAT,
        mip_levels: u8:1, sample_count: u8:1, dimension: u8:0,
        flags: gpu_types::GHCI_TEX_FLAG_TEXEL_BUFFER as u16,
        component_swizzle: gpu_types::GHCI_SWIZZLE_IDENTITY,
    };
    let val = gpu_types::RgbaF32 { r: u32:0x3F800000, g: u32:0, b: u32:0, a: u32:0x3F800000 };
    assert_eq(tu_validate_texel_buffer_desc_cfg(tb_desc, u32:16, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(tu_validate_texel_buffer_desc_cfg(tb_desc, u32:16, true, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_texel_buffer_fetch_cfg(tb_desc, s32:0, u32:16, false, val, false, true, true).fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(tu_texel_buffer_fetch_cfg(tb_desc, s32:0, u32:16, false, val, false, true, false).fault_kind, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_texel_buffer_size_cfg(tb_desc, u2:0, u32:0, true, true).1, u32:1024);
    assert_eq(tu_texel_buffer_size_cfg(tb_desc, u2:0, u32:0, true, false).1, u32:0);
    assert_eq(tu_texel_buffer_size_cfg(tb_desc, u2:3, u32:0, false, true).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // Mirror clamp to edge, minmax, ASTC enabled vs disabled
    assert_eq(tu_validate_sampler_wrap(TU_WRAP_MIRROR_CLAMP_TO_EDGE, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(tu_validate_sampler_wrap(TU_WRAP_MIRROR_CLAMP_TO_EDGE, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(tu_validate_sampler_minmax(gpu_types::GHCI_SAMPLER_RED_MIN, false, false, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(tu_validate_sampler_minmax(gpu_types::GHCI_SAMPLER_RED_MIN, false, false, true, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
}

#[test_proc]
proc TuNocSamplerProcTest {
    terminator: chan<bool> out;
    req_s: chan<(u64, TuSampleReq)> out;
    rsp_r: chan<(bool, TuSampleRsp)> in;
    amb_req_r: chan<gpu_types::AmbReq> in;
    amb_rsp_s: chan<gpu_types::AmbRsp> out;

    init { () }

    config(terminator: chan<bool> out) {
        let (req_s, req_r) = chan<(u64, TuSampleReq)>("noc_req");
        let (rsp_s, rsp_r) = chan<(bool, TuSampleRsp)>("noc_rsp");
        let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
        let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
        spawn TuNocSamplerProc(req_r, rsp_s, amb_req_s, amb_rsp_r);
        (terminator, req_s, rsp_r, amb_req_r, amb_rsp_s)
    }

    next(state: ()) {
        let white = gpu_types::RgbaU8 { r: u8:255, g: u8:255, b: u8:255, a: u8:255 };
        let req = TuSampleReq {
            u: u32:0x3F000000, v: u32:0x3F000000, dref: u32:0, width: u16:4, height: u16:4,
            wrap_u: TU_WRAP_CLAMP_TO_EDGE, wrap_v: TU_WRAP_CLAMP_TO_EDGE,
            bilinear: true, compare_en: false, compare_op: gpu_types::CMP_LESS, is_d32f: true,
            border_color: white, tex_rgba: [white, white, white, white],
            tex_depth: [u32:0, u32:0, u32:0, u32:0],
        };
        let tok = send(join(), req_s, (u64:0x1000_0000, req));
        let (tok, areq) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: areq.tag, rdata: u32[8]:[u32:0, ...], error: true,
        });
        let (tok, (err, _)) = recv(tok, rsp_r);
        assert_eq(err, true);

        // Positive texel readback & decode from mrsp.rdata (nearest-neighbor at u=0.0 -> texel 0)
        let nn_req = TuSampleReq { u: u32:0, v: u32:0, bilinear: false, ..req };
        let tok = send(tok, req_s, (u64:0x1000_0000, nn_req));
        let (tok, areq2) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: areq2.tag, rdata: u32[8]:[u32:0xFF00_0080, ...], error: false,
        });
        let (tok, (err2, rsp2)) = recv(tok, rsp_r);
        assert_eq(err2, false);
        assert_eq(rsp2.footprint.t00.x, u16:0);
        assert_eq(rsp2.footprint.t00.y, u16:0);
        assert_eq(rsp2.color.g, u32:0);
        assert_eq(rsp2.color.a, u32:0x3F800000);
        assert_eq(fp_lib::fp32_gt(rsp2.color.r, u32:0x3EFC0000), true);

        // Positive 4-tap bilinear fetch returning 4 distinct texels (u=0.5, v=0.5 -> taps (1,1),(2,1),(1,2),(2,2))
        let tok = send(tok, req_s, (u64:0x1000_0000, req));
        let tap_vals = u32[4]:[u32:0xFF00_0000, u32:0xFF00_00FF, u32:0xFF00_0000, u32:0xFF00_00FF];
        let tok = for (ti, t): (u32, token) in u32:0..u32:4 {
            let (t2, aq) = recv(t, amb_req_r);
            send(t2, amb_rsp_s, gpu_types::AmbRsp {
                write: false, tag: aq.tag, rdata: u32[8]:[tap_vals[ti], ...], error: false,
            })
        }(tok);
        let (tok, (err_b, rsp_b)) = recv(tok, rsp_r);
        assert_eq(err_b, false);
        assert_eq(rsp_b.color.a, u32:0x3F800000);
        assert_eq(fp_lib::fp32_gt(rsp_b.color.r, u32:0x3E800000), true);

        // GHCI 1.1 baseline texture descriptor checks: null desc, flags[7] ROW_ALIGN_16_TEXELS, slice_pitch
        let null_desc = gpu_types::GhciTextureDescriptor {
            base_address: u64:0, width: u16:0, height: u16:0, depth: u16:0,
            row_pitch_bytes: u32:0, slice_pitch_bytes: u32:0, format: u8:0,
            mip_levels: u8:0, sample_count: u8:0, dimension: u8:0, flags: u16:0, component_swizzle: u32:0,
        };
        assert_eq(tu_is_null_tex_desc(null_desc), true);
        assert_eq(tu_validate_tex_desc_ghci11(null_desc, u8:4, false, false, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
        assert_eq(tu_tex_row_bytes(u16:17, u8:4, gpu_types::GHCI_TEX_FLAG_ROW_ALIGN_16_TEXELS), u32:128);
        assert_eq(tu_tex_row_bytes(u16:3, u8:4, u16:1 << u16:3), u32:16);  // ROW_ALIGN_LOG2=1 -> 2 texels -> 4*4=16B
        assert_eq(tu_tex_row_bytes(u16:5, u8:4, u16:2 << u16:3), u32:32);  // ROW_ALIGN_LOG2=2 -> 4 texels -> 8*4=32B
        assert_eq(tu_tex_row_bytes(u16:9, u8:2, u16:3 << u16:3), u32:32);  // ROW_ALIGN_LOG2=3 -> 8 texels -> 16*2=32B
        let d3_64 = gpu_types::GhciTextureDescriptor {
            base_address: u64:0x1000, width: u16:4, height: u16:4, depth: u16:2,
            row_pitch_bytes: u32:8, slice_pitch_bytes: u32:64, format: gpu_types::GHCI_FMT_R16_UNORM,
            mip_levels: u8:1, sample_count: u8:1, dimension: u8:3,
            flags: u16:0, component_swizzle: gpu_types::GHCI_SWIZZLE_IDENTITY,
        };
        assert_eq(tu_validate_tex_desc_ghci11(d3_64, u8:2, false, false, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
        let cube_arr = gpu_types::GhciTextureDescriptor {
            base_address: u64:0x1000, width: u16:8, height: u16:8, depth: u16:1,
            row_pitch_bytes: u32:32, slice_pitch_bytes: u32:256, format: gpu_types::GHCI_FMT_R8G8B8A8_UNORM,
            mip_levels: u8:1, sample_count: u8:1, dimension: u8:2,
            flags: gpu_types::GHCI_TEX_FLAG_ARRAY as u16, component_swizzle: gpu_types::GHCI_SWIZZLE_IDENTITY,
        };
        assert_eq(tu_validate_tex_desc_ghci11(cube_arr, u8:4, false, false, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
        let ra16_bad = gpu_types::GhciTextureDescriptor {
            base_address: u64:0x1000, width: u16:16, height: u16:16, depth: u16:1,
            row_pitch_bytes: u32:0, slice_pitch_bytes: u32:0, format: gpu_types::GHCI_FMT_R8G8B8A8_UNORM,
            mip_levels: u8:1, sample_count: u8:4, dimension: u8:1,
            flags: gpu_types::GHCI_TEX_FLAG_ROW_ALIGN_16_TEXELS,
            component_swizzle: gpu_types::GHCI_SWIZZLE_IDENTITY,
        };
        assert_eq(tu_validate_tex_desc_ghci11(ra16_bad, u8:4, false, false, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);

        send(tok, terminator, true);
    }
}
