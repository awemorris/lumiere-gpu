// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Format Conversion & sRGB/Depth Helpers (models rtl/gpu/fmt/)

import common.gpu_types;
import common.fp_lib;
import fmt.srgb_tables;

// ============================================================================
// Structs
// ============================================================================

//
// Sequential sRGB Encoder State Machine Types
//

// FSM state for the 8-step binary-search sRGB encoder proc.
enum SrgbEncState : u2 {
    IDLE = 0,                           // Waiting for next FP32 input
    RUN = 1,                            // Executing binary search step
    OUT = 2,                            // Emitting encoded 8-bit sRGB result
}

// Persistent state for FmtSrgbEncProc.
struct SrgbEncProcState {
    fsm: SrgbEncState,                  // Current FSM state
    x: u32,                             // Latched linear FP32 input
    lo: u8,                             // Current lower bound of sRGB code
    step: u8,                           // Current binary search step mask
}

// ============================================================================
// Functions
// ============================================================================

//
// UNORM <-> FP32 Conversions (atg_fmt_unorm, atg_fmt_f2unorm)
//

// Convert w-bit UNORM code c to nearest FP32: c / (2^w - 1) (widths 1, 2, 4..8, 10, 11, 15, 16, 24).
pub fn fmt_unorm_to_fp32(c: u24, w: u6) -> u32 {
    let r: uN[80] = match w {
        u6:1 => if c[0:1] { uN[80]:0xFFFFFFFFFFFFFFFFFFFF } else { uN[80]:0 },
        u6:2 => {
            let c4 = c[0:2] ++ c[0:2];
            let c8 = c4 ++ c4;
            let c16 = c8 ++ c8;
            let c32 = c16 ++ c16;
            c32 ++ c32 ++ c16
        },
        u6:4 => {
            let c8 = c[0:4] ++ c[0:4];
            let c16 = c8 ++ c8;
            let c32 = c16 ++ c16;
            c32 ++ c32 ++ c16
        },
        u6:5 => {
            let c10 = c[0:5] ++ c[0:5];
            let c20 = c10 ++ c10;
            let c40 = c20 ++ c20;
            c40 ++ c40
        },
        u6:6 => {
            let p = c[0:6];
            let c12 = p ++ p;
            let c24 = c12 ++ c12;
            let c48 = c24 ++ c24;
            c48 ++ c24 ++ p ++ p[4:6]
        },
        u6:7 => {
            let p = c[0:7];
            let c14 = p ++ p;
            let c28 = c14 ++ c14;
            let c56 = c28 ++ c28;
            c56 ++ c14 ++ p ++ p[4:7]
        },
        u6:8 => {
            let c16 = c[0:8] ++ c[0:8];
            let c32 = c16 ++ c16;
            c32 ++ c32 ++ c16
        },
        u6:10 => {
            let c20 = c[0:10] ++ c[0:10];
            let c40 = c20 ++ c20;
            c40 ++ c40
        },
        u6:11 => {
            let p = c[0:11];
            let c22 = p ++ p;
            let c44 = c22 ++ c22;
            c44 ++ c22 ++ p ++ p[8:11]
        },
        u6:15 => {
            let p = c[0:15];
            let c30 = p ++ p;
            let c60 = c30 ++ c30;
            c60 ++ p ++ p[10:15]
        },
        u6:16 => {
            let c32 = c[0:16] ++ c[0:16];
            let c64 = c32 ++ c32;
            c64 ++ c[0:16]
        },
        _ => c ++ c ++ c ++ c[16:24],
    };

    let top24 = r[56:80];
    if top24 == u24:0 {
        u32:0
    } else {
        let lz = clz(top24) as u8;
        let mn = (r[8:80] << (lz as uN[72]));
        let round_up = mn[47:48] && (mn[0:47] != uN[47]:0 || mn[48:49]);
        let q = (mn[48:71] as u24) + (if round_up { u24:1 } else { u24:0 });
        let e = (if q[23:24] { u8:127 } else { u8:126 }) - lz;
        let mant = if q[23:24] { u23:0 } else { q[0:23] };
        ((e as u32) << u32:23) | (mant as u32)
    }
}

// Convert FP32 to w-bit UNORM (1 <= w <= 16) using RNE(clamp01(f) * (2^w - 1)).
pub fn fmt_fp32_to_unorm(f: u32, w: u6) -> u16 {
    let sign = f[31:32];
    let exp = f[23:31];
    let frac = f[0:23];
    let is_nan = (exp == u8:0xFF) && (frac != u23:0);
    let ones = !((u16:0xFFFF) << (w as u16));

    if sign || is_nan || exp < u8:103 {
        u16:0
    } else if exp >= u8:127 {
        ones
    } else {
        let m: uN[48] = (uN[48]:1 << uN[48]:23) | (frac as uN[48]);
        let p: uN[48] = (m << (w as uN[48])) - m;
        let sa: u6 = (u8:150 - exp)[0:6];
        let sa1: u6 = sa - u6:1;
        let ps: uN[48] = p >> (sa as uN[48]);
        let g = ((p >> (sa1 as uN[48])) & uN[48]:1) != uN[48]:0;
        let hi: uN[48] = uN[48]:0xFFFFFFFFFFFF << (sa1 as uN[48]);
        let st = (p & !hi) != uN[48]:0;
        let inc = if g && (st || ps[0:1]) { u16:1 } else { u16:0 };
        ps[0:16] + inc
    }
}

//
// Depth Conversions & Order Key (atg_fmt_depth_u24, atg_fmt_depth_key)
//

// Convert FP32 in [0, 1] to UNORM24: RNE(f * (2^24 - 1)).
pub fn fmt_depth_u24(f: u32) -> u24 {
    let sign = f[31:32];
    let exp = f[23:31];
    let frac = f[0:23];
    let is_nan = (exp == u8:0xFF) && (frac != u23:0);

    if exp == u8:0 || sign || is_nan || exp < u8:102 {
        u24:0
    } else if exp >= u8:127 {
        u24:0xFFFFFF
    } else {
        let m: uN[48] = (uN[48]:1 << uN[48]:23) | (frac as uN[48]);
        let p: uN[48] = (m << uN[48]:24) - m;
        let t: u5 = u5:30 - exp[0:5];
        let z: uN[72] = ((p as uN[72]) << uN[72]:24) >> (t as uN[72]);
        let round_up = z[47:48] && (z[0:47] != uN[47]:0 || z[48:49]);
        z[48:72] + (if round_up { u24:1 } else { u24:0 })
    }
}

// Compute 33-bit signed order key for FP32 depth comparison (atg_fmt_depth_key).
pub fn fmt_depth_key(f: u32) -> s33 {
    if f[23:31] == u8:0 {
        s33:0
    } else {
        let mag = f[0:31] as s33;
        if f[31:32] { -mag } else { mag }
    }
}

//
// sRGB <-> Linear FP32 Conversions (atg_srgb_dec, atg_fmt_srgbenc)
//

// Convert an 8-bit sRGB code to linear FP32 via lookup table.
pub fn fmt_srgb_to_linear(c: u8) -> u32 {
    srgb_tables::SRGB_DEC[c]
}

// Convert linear FP32 in [0, 1] to 8-bit sRGB via 8-step binary search over SRGB_THR.
pub fn fmt_linear_to_srgb(f: u32) -> u8 {
    let sign = f[31:32];
    let exp = f[23:31];
    let frac = f[0:23];
    let is_nan = (exp == u8:0xFF) && (frac != u23:0);

    if sign || is_nan {
        u8:0
    } else if f >= u32:0x3F800000 {
        u8:255
    } else {
        let (lo, _) = for (i, (acc_lo, step)): (u32, (u8, u8)) in u32:0..u32:8 {
            let idx = acc_lo | (step - u8:1);
            let next_lo = if f >= srgb_tables::SRGB_THR[idx] { acc_lo | step } else { acc_lo };
            (next_lo, step >> u8:1)
        }((u8:0, u8:128));
        lo
    }
}

//
// Pixel Format Decode / Encode
//

// Decode 32-bit R8G8B8A8_UNORM into linear FP32 RGBA.
pub fn fmt_decode_rgba8_unorm(raw: u32) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: fmt_unorm_to_fp32(raw[0:8] as u24, u6:8),
        g: fmt_unorm_to_fp32(raw[8:16] as u24, u6:8),
        b: fmt_unorm_to_fp32(raw[16:24] as u24, u6:8),
        a: fmt_unorm_to_fp32(raw[24:32] as u24, u6:8),
    }
}

// Encode FP32 RGBA into 32-bit R8G8B8A8_UNORM.
pub fn fmt_encode_rgba8_unorm(rgba: gpu_types::RgbaF32) -> u32 {
    let r = fmt_fp32_to_unorm(rgba.r, u6:8) as u32;
    let g = fmt_fp32_to_unorm(rgba.g, u6:8) as u32;
    let b = fmt_fp32_to_unorm(rgba.b, u6:8) as u32;
    let a = fmt_fp32_to_unorm(rgba.a, u6:8) as u32;
    (a << u32:24) | (b << u32:16) | (g << u32:8) | r
}

// Decode 32-bit B8G8R8A8_UNORM into linear FP32 RGBA.
pub fn fmt_decode_bgra8_unorm(raw: u32) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: fmt_unorm_to_fp32(raw[16:24] as u24, u6:8),
        g: fmt_unorm_to_fp32(raw[8:16] as u24, u6:8),
        b: fmt_unorm_to_fp32(raw[0:8] as u24, u6:8),
        a: fmt_unorm_to_fp32(raw[24:32] as u24, u6:8),
    }
}

// Encode FP32 RGBA into 32-bit B8G8R8A8_UNORM.
pub fn fmt_encode_bgra8_unorm(rgba: gpu_types::RgbaF32) -> u32 {
    let r = fmt_fp32_to_unorm(rgba.r, u6:8) as u32;
    let g = fmt_fp32_to_unorm(rgba.g, u6:8) as u32;
    let b = fmt_fp32_to_unorm(rgba.b, u6:8) as u32;
    let a = fmt_fp32_to_unorm(rgba.a, u6:8) as u32;
    (a << u32:24) | (r << u32:16) | (g << u32:8) | b
}

// Decode 32-bit R8G8B8A8_SRGB into linear FP32 RGBA.
pub fn fmt_decode_rgba8_srgb(raw: u32) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: fmt_srgb_to_linear(raw[0:8]),
        g: fmt_srgb_to_linear(raw[8:16]),
        b: fmt_srgb_to_linear(raw[16:24]),
        a: fmt_unorm_to_fp32(raw[24:32] as u24, u6:8),
    }
}

// Encode linear FP32 RGBA into 32-bit R8G8B8A8_SRGB.
pub fn fmt_encode_rgba8_srgb(rgba: gpu_types::RgbaF32) -> u32 {
    let r = fmt_linear_to_srgb(rgba.r) as u32;
    let g = fmt_linear_to_srgb(rgba.g) as u32;
    let b = fmt_linear_to_srgb(rgba.b) as u32;
    let a = fmt_fp32_to_unorm(rgba.a, u6:8) as u32;
    (a << u32:24) | (b << u32:16) | (g << u32:8) | r
}

// Decode 32-bit B8G8R8A8_SRGB into linear FP32 RGBA.
pub fn fmt_decode_bgra8_srgb(raw: u32) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: fmt_srgb_to_linear(raw[16:24]),
        g: fmt_srgb_to_linear(raw[8:16]),
        b: fmt_srgb_to_linear(raw[0:8]),
        a: fmt_unorm_to_fp32(raw[24:32] as u24, u6:8),
    }
}

// Encode linear FP32 RGBA into 32-bit B8G8R8A8_SRGB.
pub fn fmt_encode_bgra8_srgb(rgba: gpu_types::RgbaF32) -> u32 {
    let r = fmt_linear_to_srgb(rgba.r) as u32;
    let g = fmt_linear_to_srgb(rgba.g) as u32;
    let b = fmt_linear_to_srgb(rgba.b) as u32;
    let a = fmt_fp32_to_unorm(rgba.a, u6:8) as u32;
    (a << u32:24) | (r << u32:16) | (g << u32:8) | b
}

// Decode 16-bit R5G6B5_UNORM into FP32 RGBA (alpha = 1.0).
pub fn fmt_decode_r5g6b5(raw: u16) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: fmt_unorm_to_fp32(raw[11:16] as u24, u6:5),
        g: fmt_unorm_to_fp32(raw[5:11] as u24, u6:6),
        b: fmt_unorm_to_fp32(raw[0:5] as u24, u6:5),
        a: u32:0x3F800000,
    }
}

// Encode FP32 RGBA into 16-bit R5G6B5_UNORM.
pub fn fmt_encode_r5g6b5(rgba: gpu_types::RgbaF32) -> u16 {
    let r = fmt_fp32_to_unorm(rgba.r, u6:5);
    let g = fmt_fp32_to_unorm(rgba.g, u6:6);
    let b = fmt_fp32_to_unorm(rgba.b, u6:5);
    (r << u16:11) | (g << u16:5) | b
}

// Decode 16-bit B4G4R4A4_UNORM into FP32 RGBA.
pub fn fmt_decode_b4g4r4a4(raw: u16) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: fmt_unorm_to_fp32(raw[4:8] as u24, u6:4),
        g: fmt_unorm_to_fp32(raw[8:12] as u24, u6:4),
        b: fmt_unorm_to_fp32(raw[12:16] as u24, u6:4),
        a: fmt_unorm_to_fp32(raw[0:4] as u24, u6:4),
    }
}

// Encode FP32 RGBA into 16-bit B4G4R4A4_UNORM.
pub fn fmt_encode_b4g4r4a4(rgba: gpu_types::RgbaF32) -> u16 {
    let r = fmt_fp32_to_unorm(rgba.r, u6:4);
    let g = fmt_fp32_to_unorm(rgba.g, u6:4);
    let b = fmt_fp32_to_unorm(rgba.b, u6:4);
    let a = fmt_fp32_to_unorm(rgba.a, u6:4);
    (b << u16:12) | (g << u16:8) | (r << u16:4) | a
}

// Decode 16-bit A1R5G5B5_UNORM into FP32 RGBA.
pub fn fmt_decode_a1r5g5b5(raw: u16) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: fmt_unorm_to_fp32(raw[10:15] as u24, u6:5),
        g: fmt_unorm_to_fp32(raw[5:10] as u24, u6:5),
        b: fmt_unorm_to_fp32(raw[0:5] as u24, u6:5),
        a: fmt_unorm_to_fp32(raw[15:16] as u24, u6:1),
    }
}

// Encode FP32 RGBA into 16-bit A1R5G5B5_UNORM.
pub fn fmt_encode_a1r5g5b5(rgba: gpu_types::RgbaF32) -> u16 {
    let r = fmt_fp32_to_unorm(rgba.r, u6:5);
    let g = fmt_fp32_to_unorm(rgba.g, u6:5);
    let b = fmt_fp32_to_unorm(rgba.b, u6:5);
    let a = fmt_fp32_to_unorm(rgba.a, u6:1);
    (a << u16:15) | (r << u16:10) | (g << u16:5) | b
}

// Decode 32-bit A2B10G10R10_UNORM into FP32 RGBA.
pub fn fmt_decode_a2b10g10r10(raw: u32) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: fmt_unorm_to_fp32(raw[0:10] as u24, u6:10),
        g: fmt_unorm_to_fp32(raw[10:20] as u24, u6:10),
        b: fmt_unorm_to_fp32(raw[20:30] as u24, u6:10),
        a: fmt_unorm_to_fp32(raw[30:32] as u24, u6:2),
    }
}

// Encode FP32 RGBA into 32-bit A2B10G10R10_UNORM.
pub fn fmt_encode_a2b10g10r10(rgba: gpu_types::RgbaF32) -> u32 {
    let r = fmt_fp32_to_unorm(rgba.r, u6:10) as u32;
    let g = fmt_fp32_to_unorm(rgba.g, u6:10) as u32;
    let b = fmt_fp32_to_unorm(rgba.b, u6:10) as u32;
    let a = fmt_fp32_to_unorm(rgba.a, u6:2) as u32;
    (a << u32:30) | (b << u32:20) | (g << u32:10) | r
}

// Decode 64-bit R16G16B16A16_SFLOAT into FP32 RGBA (preserving FP16 denormals).
pub fn fmt_decode_rgba16_sfloat(raw: u64) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: fp_lib::fp_h2f(true, raw[0:16]),
        g: fp_lib::fp_h2f(true, raw[16:32]),
        b: fp_lib::fp_h2f(true, raw[32:48]),
        a: fp_lib::fp_h2f(true, raw[48:64]),
    }
}

// Encode FP32 RGBA into 64-bit R16G16B16A16_SFLOAT.
pub fn fmt_encode_rgba16_sfloat(rgba: gpu_types::RgbaF32) -> u64 {
    let r = fp_lib::fp_f2h(rgba.r) as u64;
    let g = fp_lib::fp_f2h(rgba.g) as u64;
    let b = fp_lib::fp_f2h(rgba.b) as u64;
    let a = fp_lib::fp_f2h(rgba.a) as u64;
    (a << u64:48) | (b << u64:32) | (g << u64:16) | r
}

// Decode 32-bit D24_UNORM_S8_UINT depth ([23:0]) or stencil ([31:24]) aspect.
pub fn fmt_decode_d24_s8(raw: u32, stencil_aspect: bool) -> gpu_types::RgbaF32 {
    if stencil_aspect {
        gpu_types::RgbaF32 {
            r: raw[24:32] as u32,
            g: u32:0,
            b: u32:0,
            a: u32:1,
        }
    } else {
        gpu_types::RgbaF32 {
            r: fmt_unorm_to_fp32(raw[0:24], u6:24),
            g: u32:0,
            b: u32:0,
            a: u32:0x3F800000,
        }
    }
}

// Encode FP32 depth and 8-bit stencil into 32-bit D24_UNORM_S8_UINT.
pub fn fmt_encode_d24_s8(depth_fp32: u32, stencil: u8) -> u32 {
    let d = fmt_depth_u24(depth_fp32) as u32;
    ((stencil as u32) << u32:24) | d
}

// Unified pixel decode by GHCI format ID.
pub fn fmt_decode_pixel(fmt: u8, raw: uN[128], sten: bool) -> gpu_types::RgbaF32 {
    match fmt {
        gpu_types::GHCI_FMT_B4G4R4A4_UNORM_P16 => fmt_decode_b4g4r4a4(raw[0:16]),
        gpu_types::GHCI_FMT_R5G6B5_UNORM_P16 => fmt_decode_r5g6b5(raw[0:16]),
        gpu_types::GHCI_FMT_A1R5G5B5_UNORM_P16 => fmt_decode_a1r5g5b5(raw[0:16]),
        gpu_types::GHCI_FMT_A2B10G10R10_UNORM_P32 => fmt_decode_a2b10g10r10(raw[0:32]),
        gpu_types::GHCI_FMT_R8G8B8A8_UNORM => fmt_decode_rgba8_unorm(raw[0:32]),
        gpu_types::GHCI_FMT_R8G8B8A8_SRGB => fmt_decode_rgba8_srgb(raw[0:32]),
        gpu_types::GHCI_FMT_B8G8R8A8_UNORM => fmt_decode_bgra8_unorm(raw[0:32]),
        gpu_types::GHCI_FMT_B8G8R8A8_SRGB => fmt_decode_bgra8_srgb(raw[0:32]),
        gpu_types::GHCI_FMT_R16G16B16A16_SFLOAT => fmt_decode_rgba16_sfloat(raw[0:64]),
        gpu_types::GHCI_FMT_D24_UNORM_S8_UINT => fmt_decode_d24_s8(raw[0:32], sten),
        _ => gpu_types::RgbaF32 { r: u32:0, g: u32:0, b: u32:0, a: u32:0x3F800000 },
    }
}

// Unified pixel encode by GHCI format ID.
pub fn fmt_encode_pixel(fmt: u8, rgba: gpu_types::RgbaF32) -> uN[128] {
    match fmt {
        gpu_types::GHCI_FMT_B4G4R4A4_UNORM_P16 => fmt_encode_b4g4r4a4(rgba) as uN[128],
        gpu_types::GHCI_FMT_R5G6B5_UNORM_P16 => fmt_encode_r5g6b5(rgba) as uN[128],
        gpu_types::GHCI_FMT_A1R5G5B5_UNORM_P16 => fmt_encode_a1r5g5b5(rgba) as uN[128],
        gpu_types::GHCI_FMT_A2B10G10R10_UNORM_P32 => fmt_encode_a2b10g10r10(rgba) as uN[128],
        gpu_types::GHCI_FMT_R8G8B8A8_UNORM => fmt_encode_rgba8_unorm(rgba) as uN[128],
        gpu_types::GHCI_FMT_R8G8B8A8_SRGB => fmt_encode_rgba8_srgb(rgba) as uN[128],
        gpu_types::GHCI_FMT_B8G8R8A8_UNORM => fmt_encode_bgra8_unorm(rgba) as uN[128],
        gpu_types::GHCI_FMT_B8G8R8A8_SRGB => fmt_encode_bgra8_srgb(rgba) as uN[128],
        gpu_types::GHCI_FMT_R16G16B16A16_SFLOAT => fmt_encode_rgba16_sfloat(rgba) as uN[128],
        gpu_types::GHCI_FMT_D24_UNORM_S8_UINT => fmt_encode_d24_s8(rgba.r, u8:0) as uN[128],
        _ => uN[128]:0,
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// FmtSrgbEncProc (atg_fmt_srgbenc)
//

// Sequential 8-step binary-search sRGB encoder proc (IDLE -> RUN -> OUT).
pub proc FmtSrgbEncProc {
    req: chan<u32> in;
    resp: chan<u8> out;

    init {
        SrgbEncProcState { fsm: SrgbEncState::IDLE, x: u32:0, lo: u8:0, step: u8:128 }
    }

    config(req: chan<u32> in, resp: chan<u8> out) {
        (req, resp)
    }

    next(state: SrgbEncProcState) {
        match state.fsm {
            SrgbEncState::IDLE => {
                let (tok, x) = recv(join(), req);
                let is_nan = (x[23:31] == u8:0xFF) && (x[0:23] != u23:0);
                if x[31:32] || is_nan {
                    SrgbEncProcState { fsm: SrgbEncState::OUT, x: x, lo: u8:0, step: u8:0 }
                } else if x >= u32:0x3F800000 {
                    SrgbEncProcState { fsm: SrgbEncState::OUT, x: x, lo: u8:255, step: u8:0 }
                } else {
                    SrgbEncProcState { fsm: SrgbEncState::RUN, x: x, lo: u8:0, step: u8:128 }
                }
            },
            SrgbEncState::RUN => {
                let idx = state.lo | (state.step - u8:1);
                let next_lo = if state.x >= srgb_tables::SRGB_THR[idx] {
                    state.lo | state.step
                } else {
                    state.lo
                };
                if state.step == u8:1 {
                    SrgbEncProcState { fsm: SrgbEncState::OUT, x: state.x, lo: next_lo, step: u8:0 }
                } else {
                    SrgbEncProcState {
                        fsm: SrgbEncState::RUN,
                        x: state.x,
                        lo: next_lo,
                        step: state.step >> u8:1,
                    }
                }
            },
            SrgbEncState::OUT => {
                send(join(), resp, state.lo);
                SrgbEncProcState { fsm: SrgbEncState::IDLE, x: u32:0, lo: u8:0, step: u8:128 }
            },
            _ => state,
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_fmt_unorm_roundtrip() {
    assert_eq(fmt_unorm_to_fp32(u24:0, u6:8), u32:0x00000000);
    assert_eq(fmt_unorm_to_fp32(u24:255, u6:8), u32:0x3F800000);
    assert_eq(fmt_fp32_to_unorm(u32:0x00000000, u6:8), u16:0);
    assert_eq(fmt_fp32_to_unorm(u32:0x3F800000, u6:8), u16:255);
    assert_eq(fmt_fp32_to_unorm(u32:0xBF800000, u6:8), u16:0);
    assert_eq(fmt_fp32_to_unorm(u32:0x7FC00000, u6:8), u16:0);
    // 5-bit and 6-bit
    assert_eq(fmt_unorm_to_fp32(u24:31, u6:5), u32:0x3F800000);
    assert_eq(fmt_fp32_to_unorm(u32:0x3F800000, u6:5), u16:31);
    assert_eq(fmt_unorm_to_fp32(u24:63, u6:6), u32:0x3F800000);
    assert_eq(fmt_fp32_to_unorm(u32:0x3F800000, u6:6), u16:63);
    // 10-bit
    assert_eq(fmt_unorm_to_fp32(u24:1023, u6:10), u32:0x3F800000);
    assert_eq(fmt_fp32_to_unorm(u32:0x3F800000, u6:10), u16:1023);
}

#[test]
fn test_fmt_rgba_bgra_packed() {
    // RGBA8_UNORM: R=255, G=0, B=0, A=255 -> 0xFF0000FF
    let rgba = fmt_decode_rgba8_unorm(u32:0xFF0000FF);
    assert_eq(rgba.r, u32:0x3F800000);
    assert_eq(rgba.g, u32:0x00000000);
    assert_eq(rgba.b, u32:0x00000000);
    assert_eq(rgba.a, u32:0x3F800000);
    assert_eq(fmt_encode_rgba8_unorm(rgba), u32:0xFF0000FF);

    // BGRA8_UNORM: 0xFF0000FF -> B=255, G=0, R=0, A=255
    let bgra = fmt_decode_bgra8_unorm(u32:0xFF0000FF);
    assert_eq(bgra.r, u32:0x00000000);
    assert_eq(bgra.b, u32:0x3F800000);
    assert_eq(fmt_encode_bgra8_unorm(bgra), u32:0xFF0000FF);

    // R5G6B5: 0xF800 -> R=1.0, G=0, B=0, A=1.0
    let c565 = fmt_decode_r5g6b5(u16:0xF800);
    assert_eq(c565.r, u32:0x3F800000);
    assert_eq(c565.g, u32:0x00000000);
    assert_eq(c565.b, u32:0x00000000);
    assert_eq(c565.a, u32:0x3F800000);
    assert_eq(fmt_encode_r5g6b5(c565), u16:0xF800);

    // B4G4R4A4: B=[15:12], G=[11:8], R=[7:4], A=[3:0]
    let c4444 = fmt_decode_b4g4r4a4(u16:0x00FF);
    assert_eq(c4444.r, u32:0x3F800000);
    assert_eq(c4444.a, u32:0x3F800000);
    assert_eq(c4444.b, u32:0x00000000);
    assert_eq(fmt_encode_b4g4r4a4(c4444), u16:0x00FF);

    // A1R5G5B5: A=[15], R=[14:10], G=[9:5], B=[4:0]
    let c1555 = fmt_decode_a1r5g5b5(u16:0x801F);
    assert_eq(c1555.a, u32:0x3F800000);
    assert_eq(c1555.b, u32:0x3F800000);
    assert_eq(c1555.r, u32:0x00000000);
    assert_eq(fmt_encode_a1r5g5b5(c1555), u16:0x801F);

    // A2B10G10R10: A=[31:30], B=[29:20], G=[19:10], R=[9:0]
    let c210 = fmt_decode_a2b10g10r10(u32:0xC00003FF);
    assert_eq(c210.r, u32:0x3F800000);
    assert_eq(c210.a, u32:0x3F800000);
    assert_eq(c210.g, u32:0x00000000);
    assert_eq(fmt_encode_a2b10g10r10(c210), u32:0xC00003FF);
}

#[test]
fn test_fmt_rgba16_sfloat() {
    let raw: u64 = (u64:0x3C00 << u64:48) | (u64:0xC000 << u64:32) | (u64:0x0001 << u64:16) | u64:0x3C00;
    let dec = fmt_decode_rgba16_sfloat(raw);
    assert_eq(dec.r, u32:0x3F800000);   // 1.0
    assert_eq(dec.g, u32:0x33800000);   // 2^-24 (denormal preserved)
    assert_eq(dec.b, u32:0xC0000000);   // -2.0
    assert_eq(dec.a, u32:0x3F800000);   // 1.0
    assert_eq(fmt_encode_rgba16_sfloat(dec), raw);
}

#[test]
fn test_fmt_srgb_roundtrip() {
    assert_eq(fmt_srgb_to_linear(u8:0), u32:0x00000000);
    assert_eq(fmt_srgb_to_linear(u8:255), u32:0x3F800000);
    assert_eq(fmt_linear_to_srgb(u32:0x00000000), u8:0);
    assert_eq(fmt_linear_to_srgb(u32:0x3F800000), u8:255);
    assert_eq(fmt_linear_to_srgb(u32:0xBF800000), u8:0);
    assert_eq(fmt_linear_to_srgb(u32:0x7FC00000), u8:0);
    // Every sRGB code round-trips through linear -> sRGB
    let ok = for (i, acc): (u32, bool) in u32:0..u32:256 {
        let lin = fmt_srgb_to_linear(i as u8);
        let code = fmt_linear_to_srgb(lin);
        acc && (code == (i as u8))
    }(true);
    assert_eq(ok, true);
}

#[test]
fn test_fmt_depth_u24_and_key() {
    assert_eq(fmt_depth_u24(u32:0x00000000), u24:0);
    assert_eq(fmt_depth_u24(u32:0x80000000), u24:0);
    assert_eq(fmt_depth_u24(u32:0x3F800000), u24:0xFFFFFF);
    assert_eq(fmt_depth_u24(u32:0x3F000000), u24:0x800000);
    assert_eq(fmt_depth_u24(u32:0x7FC00000), u24:0);

    // Depth key ordering
    let k_neg = fmt_depth_key(u32:0xBF800000); // -1.0
    let k_zero = fmt_depth_key(u32:0x80000000); // -0.0 -> 0
    let k_half = fmt_depth_key(u32:0x3F000000); // 0.5
    let k_one = fmt_depth_key(u32:0x3F800000); // 1.0
    assert_eq(k_zero, s33:0);
    assert_eq(k_neg < k_zero, true);
    assert_eq(k_zero < k_half, true);
    assert_eq(k_half < k_one, true);

    // D24_UNORM_S8_UINT encode/decode
    let d24s8 = fmt_encode_d24_s8(u32:0x3F800000, u8:0x5A);
    assert_eq(d24s8, u32:0x5AFFFFFF);
    let dec_d = fmt_decode_d24_s8(d24s8, false);
    assert_eq(dec_d.r, u32:0x3F800000);
    let dec_s = fmt_decode_d24_s8(d24s8, true);
    assert_eq(dec_s.r, u32:0x5A);
}

#[test_proc]
proc test_fmt_srgb_enc_proc {
    terminator: chan<bool> out;
    req_s: chan<u32> out;
    resp_r: chan<u8> in;

    init { () }

    config(terminator: chan<bool> out) {
        let (req_s, req_r) = chan<u32>("req");
        let (resp_s, resp_r) = chan<u8>("resp");
        spawn FmtSrgbEncProc(req_r, resp_s);
        (terminator, req_s, resp_r)
    }

    next(state: ()) {
        let tok = send(join(), req_s, u32:0x00000000);
        let (tok, c0) = recv(tok, resp_r);
        assert_eq(c0, u8:0);

        let tok = send(tok, req_s, u32:0x3F800000);
        let (tok, c1) = recv(tok, resp_r);
        assert_eq(c1, u8:255);

        let lin_128 = fmt_srgb_to_linear(u8:128);
        let tok = send(tok, req_s, lin_128);
        let (tok, c2) = recv(tok, resp_r);
        assert_eq(c2, u8:128);

        send(tok, terminator, true);
    }
}
