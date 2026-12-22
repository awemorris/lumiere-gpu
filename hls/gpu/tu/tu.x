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

// ============================================================================
// Functions
// ============================================================================

//
// Coordinate Wrapping (atg_tu_wrap)
//

// Compute positive modulo of signed integer i with positive period p.
fn pos_mod(i: s32, p: s32) -> s32 {
    let r = i % p;
    if r < s32:0 { r + p } else { r }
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
    let fp = tu_bilinear_footprint(req.u, req.v, req.width, req.height, req.wrap_u, req.wrap_v);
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
            gpu_types::RgbaU8 { r: c0, g: u8:0, b: u8:0, a: u8:255 },
            gpu_types::RgbaU8 { r: c1, g: u8:0, b: u8:0, a: u8:255 },
            gpu_types::RgbaU8 { r: c2, g: u8:0, b: u8:0, a: u8:255 },
            gpu_types::RgbaU8 { r: c3, g: u8:0, b: u8:0, a: u8:255 },
        ]
    } else {
        [
            if b00 { req.border_color } else { req.tex_rgba[0] },
            if b10 { req.border_color } else { req.tex_rgba[1] },
            if b01 { req.border_color } else { req.tex_rgba[2] },
            if b11 { req.border_color } else { req.tex_rgba[3] },
        ]
    };

    let color = if req.bilinear {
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
