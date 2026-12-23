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
    REQ_ROM = 1,                        // Sending 256-entry ROM index request
    WAIT_ROM = 2,                       // Waiting for ROM threshold response
    OUT = 3,                            // Emitting encoded 8-bit sRGB result
}

// Persistent state for FmtSrgbEncProc.
struct SrgbEncProcState {
    fsm: SrgbEncState,                  // Current FSM state
    x: u32,                             // Latched linear FP32 input
    lo: u8,                             // Current lower bound of sRGB code
    step: u8,                           // Current binary search step mask
}

//
// GHCI 1.1 Format Property Descriptor (atg_fmt_info.vh, ghci-1.1.md §8.5.1)
//

// Format layout, block geometry, and type metadata for a GhciFormat ID.
pub struct FmtInfo {
    valid: bool,                        // True if format ID is assigned and supported
    bytes_per_block: u8,                // Element or compressed block size in bytes
    bw: u5,                             // Block width in texels (1 for uncompressed)
    bh: u5,                             // Block height in texels (1 for uncompressed)
    num_comp: u3,                       // Number of color/depth/stencil channels (1..4)
    fmt_type: u3,                       // ATG_FMT_* numeric interpretation
    is_depth: bool,                     // True if depth or depth-stencil format
    is_stencil: bool,                   // True if stencil or depth-stencil format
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

// Decode 16-bit D16_UNORM depth into FP32 RGBA.
pub fn fmt_decode_d16_unorm(raw: u16) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: fmt_unorm_to_fp32(raw as u24, u6:16),
        g: u32:0,
        b: u32:0,
        a: u32:0x3F800000,
    }
}

// Encode FP32 depth into 16-bit D16_UNORM.
pub fn fmt_encode_d16_unorm(depth_fp32: u32) -> u16 {
    fmt_fp32_to_unorm(depth_fp32, u6:16)
}

// Decode 11-bit unsigned float (5-bit exp, 6-bit mantissa) to FP32.
fn fmt_dec_ufloat11(v: u11) -> u32 {
    let exp = v[6:11];
    let man = v[0:6];
    if exp == u5:0 {
        if man == u6:0 {
            u32:0
        } else {
            let lz = clz(man) as u8;
            let shifted = (man << ((lz + u8:1) as u3)) as u6;
            let ed = u8:112 - lz;
            ((ed as u32) << u32:23) | ((shifted as u32) << u32:17)
        }
    } else if exp == u5:0x1F {
        if man == u6:0 { u32:0x7F800000 } else { u32:0x7FC00000 }
    } else {
        (((exp as u32) + u32:112) << u32:23) | ((man as u32) << u32:17)
    }
}

// Decode 10-bit unsigned float (5-bit exp, 5-bit mantissa) to FP32.
fn fmt_dec_ufloat10(v: u10) -> u32 {
    let exp = v[5:10];
    let man = v[0:5];
    if exp == u5:0 {
        if man == u5:0 {
            u32:0
        } else {
            let lz = clz(man) as u8;
            let shifted = (man << ((lz + u8:1) as u3)) as u5;
            let ed = u8:112 - lz;
            ((ed as u32) << u32:23) | ((shifted as u32) << u32:18)
        }
    } else if exp == u5:0x1F {
        if man == u5:0 { u32:0x7F800000 } else { u32:0x7FC00000 }
    } else {
        (((exp as u32) + u32:112) << u32:23) | ((man as u32) << u32:18)
    }
}

// Encode FP32 into 11-bit (mant=6) or 10-bit (mant=5) unsigned float (negative clamps to 0).
fn fmt_enc_ufloat11(f: u32) -> u11 {
    if f[31:32] == u1:1 {
        u11:0
    } else {
        let h = fp_lib::fp_f2h(f);
        h[4:15]
    }
}

// Encode non-negative FP32 into unsigned 10-bit float (5e5m).
fn fmt_enc_ufloat10(f: u32) -> u10 {
    if f[31:32] == u1:1 {
        u10:0
    } else {
        let h = fp_lib::fp_f2h(f);
        h[5:15]
    }
}

// Encode FP32 RGBA into 32-bit B10G11R11_UFLOAT_P32.
pub fn fmt_encode_b10g11r11(rgba: gpu_types::RgbaF32) -> u32 {
    ((fmt_enc_ufloat10(rgba.b) as u32) << u32:22) |
    ((fmt_enc_ufloat11(rgba.g) as u32) << u32:11) |
    (fmt_enc_ufloat11(rgba.r) as u32)
}

// Decode 32-bit B10G11R11_UFLOAT_P32 (R[0:11], G[11:22], B[22:32]) into FP32 RGBA.
pub fn fmt_decode_b10g11r11(raw: u32) -> gpu_types::RgbaF32 {
    gpu_types::RgbaF32 {
        r: fmt_dec_ufloat11(raw[0:11]),
        g: fmt_dec_ufloat11(raw[11:22]),
        b: fmt_dec_ufloat10(raw[22:32]),
        a: u32:0x3F800000,
    }
}

// Decode 32-bit E5B9G9R9_UFLOAT_P32 (R[0:9], G[9:18], B[18:27], Exp[27:32]) into FP32 RGBA.
pub fn fmt_decode_e5b9g9r9(raw: u32) -> gpu_types::RgbaF32 {
    let exp = raw[27:32] as s32;
    // 2^(exp - 15 - 9) = 2^(exp - 24); biased IEEE-754 exponent = exp + 103 in [103..134]
    let scale = ((exp + s32:103) as u32) << u32:23;
    gpu_types::RgbaF32 {
        r: fp_lib::fp32_mul(fp_lib::u32_to_fp32(raw[0:9] as u32), scale),
        g: fp_lib::fp32_mul(fp_lib::u32_to_fp32(raw[9:18] as u32), scale),
        b: fp_lib::fp32_mul(fp_lib::u32_to_fp32(raw[18:27] as u32), scale),
        a: u32:0x3F800000,
    }
}

// Convert 8-bit or 16-bit SNORM signed integer to IEEE-754 FP32 in [-1.0, 1.0].
pub fn fmt_snorm_to_fp32(val: s16, bit_w: u5) -> u32 {
    let neg = val < s16:0;
    let mag_raw = if neg { (-((val as s32))) as u24 } else { val as u24 };
    let w = (bit_w - u5:1) as u6;
    let max_pos = (u24:1 << (w as u24)) - u24:1;
    let mag = if mag_raw > max_pos { max_pos } else { mag_raw };
    let f = fmt_unorm_to_fp32(mag, w);
    if neg && (mag != u24:0) { f | u32:0x8000_0000 } else { f }
}

// Unified pixel decode by GHCI format ID.
pub fn fmt_decode_pixel(fmt: u8, raw: uN[128], sten: bool) -> gpu_types::RgbaF32 {
    match fmt {
        gpu_types::GHCI_FMT_B4G4R4A4_UNORM_P16 => fmt_decode_b4g4r4a4(raw[0:16]),
        gpu_types::GHCI_FMT_R5G6B5_UNORM_P16 => fmt_decode_r5g6b5(raw[0:16]),
        gpu_types::GHCI_FMT_A1R5G5B5_UNORM_P16 => fmt_decode_a1r5g5b5(raw[0:16]),
        gpu_types::GHCI_FMT_A2B10G10R10_UNORM_P32 => fmt_decode_a2b10g10r10(raw[0:32]),
        gpu_types::GHCI_FMT_A2B10G10R10_UINT_P32 => gpu_types::RgbaF32 {
            r: raw[0:10] as u32, g: raw[10:20] as u32, b: raw[20:30] as u32, a: raw[30:32] as u32,
        },
        gpu_types::GHCI_FMT_B10G11R11_UFLOAT_P32 => fmt_decode_b10g11r11(raw[0:32]),
        gpu_types::GHCI_FMT_E5B9G9R9_UFLOAT_P32 => fmt_decode_e5b9g9r9(raw[0:32]),
        gpu_types::GHCI_FMT_R8_UNORM => gpu_types::RgbaF32 {
            r: fmt_unorm_to_fp32(raw[0:8] as u24, u6:8), g: u32:0, b: u32:0, a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R8_SNORM => gpu_types::RgbaF32 {
            r: fmt_snorm_to_fp32(raw[0:8] as s8 as s16, u5:8), g: u32:0, b: u32:0, a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R8_UINT => gpu_types::RgbaF32 {
            r: raw[0:8] as u32, g: u32:0, b: u32:0, a: u32:1,
        },
        gpu_types::GHCI_FMT_R8_SINT => gpu_types::RgbaF32 {
            r: (raw[0:8] as s8) as u32, g: u32:0, b: u32:0, a: u32:1,
        },
        gpu_types::GHCI_FMT_R8G8_UNORM => gpu_types::RgbaF32 {
            r: fmt_unorm_to_fp32(raw[0:8] as u24, u6:8),
            g: fmt_unorm_to_fp32(raw[8:16] as u24, u6:8),
            b: u32:0,
            a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R8G8_SNORM => gpu_types::RgbaF32 {
            r: fmt_snorm_to_fp32(raw[0:8] as s8 as s16, u5:8),
            g: fmt_snorm_to_fp32(raw[8:16] as s8 as s16, u5:8),
            b: u32:0,
            a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R8G8_UINT => gpu_types::RgbaF32 {
            r: raw[0:8] as u32, g: raw[8:16] as u32, b: u32:0, a: u32:1,
        },
        gpu_types::GHCI_FMT_R8G8_SINT => gpu_types::RgbaF32 {
            r: (raw[0:8] as s8) as u32, g: (raw[8:16] as s8) as u32, b: u32:0, a: u32:1,
        },
        gpu_types::GHCI_FMT_R8G8B8A8_UNORM => fmt_decode_rgba8_unorm(raw[0:32]),
        gpu_types::GHCI_FMT_R8G8B8A8_SNORM => gpu_types::RgbaF32 {
            r: fmt_snorm_to_fp32(raw[0:8] as s8 as s16, u5:8),
            g: fmt_snorm_to_fp32(raw[8:16] as s8 as s16, u5:8),
            b: fmt_snorm_to_fp32(raw[16:24] as s8 as s16, u5:8),
            a: fmt_snorm_to_fp32(raw[24:32] as s8 as s16, u5:8),
        },
        gpu_types::GHCI_FMT_R8G8B8A8_UINT => gpu_types::RgbaF32 {
            r: raw[0:8] as u32, g: raw[8:16] as u32, b: raw[16:24] as u32, a: raw[24:32] as u32,
        },
        gpu_types::GHCI_FMT_R8G8B8A8_SINT => gpu_types::RgbaF32 {
            r: (raw[0:8] as s8) as u32, g: (raw[8:16] as s8) as u32,
            b: (raw[16:24] as s8) as u32, a: (raw[24:32] as s8) as u32,
        },
        gpu_types::GHCI_FMT_R8G8B8A8_SRGB => fmt_decode_rgba8_srgb(raw[0:32]),
        gpu_types::GHCI_FMT_B8G8R8A8_UNORM => fmt_decode_bgra8_unorm(raw[0:32]),
        gpu_types::GHCI_FMT_B8G8R8A8_SRGB => fmt_decode_bgra8_srgb(raw[0:32]),
        gpu_types::GHCI_FMT_R16_UNORM => gpu_types::RgbaF32 {
            r: fmt_unorm_to_fp32(raw[0:16] as u24, u6:16), g: u32:0, b: u32:0, a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R16_SNORM => gpu_types::RgbaF32 {
            r: fmt_snorm_to_fp32(raw[0:16] as s16, u5:16), g: u32:0, b: u32:0, a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R16_UINT => gpu_types::RgbaF32 {
            r: raw[0:16] as u32, g: u32:0, b: u32:0, a: u32:1,
        },
        gpu_types::GHCI_FMT_R16_SINT => gpu_types::RgbaF32 {
            r: (raw[0:16] as s16) as u32, g: u32:0, b: u32:0, a: u32:1,
        },
        gpu_types::GHCI_FMT_R16_SFLOAT => gpu_types::RgbaF32 {
            r: fp_lib::fp_h2f(true, raw[0:16]), g: u32:0, b: u32:0, a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R16G16_UNORM => gpu_types::RgbaF32 {
            r: fmt_unorm_to_fp32(raw[0:16] as u24, u6:16),
            g: fmt_unorm_to_fp32(raw[16:32] as u24, u6:16),
            b: u32:0,
            a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R16G16_SNORM => gpu_types::RgbaF32 {
            r: fmt_snorm_to_fp32(raw[0:16] as s16, u5:16),
            g: fmt_snorm_to_fp32(raw[16:32] as s16, u5:16),
            b: u32:0,
            a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R16G16_UINT => gpu_types::RgbaF32 {
            r: raw[0:16] as u32, g: raw[16:32] as u32, b: u32:0, a: u32:1,
        },
        gpu_types::GHCI_FMT_R16G16_SINT => gpu_types::RgbaF32 {
            r: (raw[0:16] as s16) as u32, g: (raw[16:32] as s16) as u32, b: u32:0, a: u32:1,
        },
        gpu_types::GHCI_FMT_R16G16_SFLOAT => gpu_types::RgbaF32 {
            r: fp_lib::fp_h2f(true, raw[0:16]),
            g: fp_lib::fp_h2f(true, raw[16:32]),
            b: u32:0,
            a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R16G16B16A16_UNORM => gpu_types::RgbaF32 {
            r: fmt_unorm_to_fp32(raw[0:16] as u24, u6:16),
            g: fmt_unorm_to_fp32(raw[16:32] as u24, u6:16),
            b: fmt_unorm_to_fp32(raw[32:48] as u24, u6:16),
            a: fmt_unorm_to_fp32(raw[48:64] as u24, u6:16),
        },
        gpu_types::GHCI_FMT_R16G16B16A16_SNORM => gpu_types::RgbaF32 {
            r: fmt_snorm_to_fp32(raw[0:16] as s16, u5:16),
            g: fmt_snorm_to_fp32(raw[16:32] as s16, u5:16),
            b: fmt_snorm_to_fp32(raw[32:48] as s16, u5:16),
            a: fmt_snorm_to_fp32(raw[48:64] as s16, u5:16),
        },
        gpu_types::GHCI_FMT_R16G16B16A16_UINT =>
            gpu_types::RgbaF32 {
                r: raw[0:16] as u32, g: raw[16:32] as u32, b: raw[32:48] as u32, a: raw[48:64] as u32,
            },
        gpu_types::GHCI_FMT_R16G16B16A16_SINT =>
            gpu_types::RgbaF32 {
                r: (raw[0:16] as s16) as u32, g: (raw[16:32] as s16) as u32,
                b: (raw[32:48] as s16) as u32, a: (raw[48:64] as s16) as u32,
            },
        gpu_types::GHCI_FMT_R16G16B16A16_SFLOAT => fmt_decode_rgba16_sfloat(raw[0:64]),
        gpu_types::GHCI_FMT_R32_UINT | gpu_types::GHCI_FMT_R32_SINT =>
            gpu_types::RgbaF32 { r: raw[0:32], g: u32:0, b: u32:0, a: u32:1 },
        gpu_types::GHCI_FMT_R32_SFLOAT =>
            gpu_types::RgbaF32 { r: raw[0:32], g: u32:0, b: u32:0, a: u32:0x3F800000 },
        gpu_types::GHCI_FMT_R32G32_UINT | gpu_types::GHCI_FMT_R32G32_SINT =>
            gpu_types::RgbaF32 { r: raw[0:32], g: raw[32:64], b: u32:0, a: u32:1 },
        gpu_types::GHCI_FMT_R32G32_SFLOAT => gpu_types::RgbaF32 {
            r: raw[0:32], g: raw[32:64], b: u32:0, a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R32G32B32_UINT | gpu_types::GHCI_FMT_R32G32B32_SINT =>
            gpu_types::RgbaF32 { r: raw[0:32], g: raw[32:64], b: raw[64:96], a: u32:1 },
        gpu_types::GHCI_FMT_R32G32B32_SFLOAT => gpu_types::RgbaF32 {
            r: raw[0:32], g: raw[32:64], b: raw[64:96], a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_R32G32B32A32_UINT | gpu_types::GHCI_FMT_R32G32B32A32_SINT |
        gpu_types::GHCI_FMT_R32G32B32A32_SFLOAT => gpu_types::RgbaF32 {
            r: raw[0:32], g: raw[32:64], b: raw[64:96], a: raw[96:128],
        },
        gpu_types::GHCI_FMT_D16_UNORM => fmt_decode_d16_unorm(raw[0:16]),
        gpu_types::GHCI_FMT_X8D24_UNORM_P32 => fmt_decode_d24_s8(raw[0:32], false),
        gpu_types::GHCI_FMT_D32_SFLOAT => gpu_types::RgbaF32 {
            r: raw[0:32], g: u32:0, b: u32:0, a: u32:0x3F800000,
        },
        gpu_types::GHCI_FMT_S8_UINT => gpu_types::RgbaF32 {
            r: raw[0:8] as u32, g: u32:0, b: u32:0, a: u32:1,
        },
        gpu_types::GHCI_FMT_D24_UNORM_S8_UINT => fmt_decode_d24_s8(raw[0:32], sten),
        gpu_types::GHCI_FMT_D32_SFLOAT_S8_UINT => {
            if sten {
                gpu_types::RgbaF32 { r: raw[32:40] as u32, g: u32:0, b: u32:0, a: u32:1 }
            } else {
                gpu_types::RgbaF32 { r: raw[0:32], g: u32:0, b: u32:0, a: u32:0x3F800000 }
            }
        },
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
        gpu_types::GHCI_FMT_A2B10G10R10_UINT_P32 =>
            (((rgba.a[0:2] as u32) << u32:30) | ((rgba.b[0:10] as u32) << u32:20) |
             ((rgba.g[0:10] as u32) << u32:10) | (rgba.r[0:10] as u32)) as uN[128],
        gpu_types::GHCI_FMT_R8_UNORM => (fmt_fp32_to_unorm(rgba.r, u6:8) as uN[128]),
        gpu_types::GHCI_FMT_R8_UINT | gpu_types::GHCI_FMT_R8_SINT => (rgba.r[0:8] as uN[128]),
        gpu_types::GHCI_FMT_R8G8_UNORM =>
            ((fmt_fp32_to_unorm(rgba.g, u6:8) as uN[128]) << uN[128]:8) |
            (fmt_fp32_to_unorm(rgba.r, u6:8) as uN[128]),
        gpu_types::GHCI_FMT_R8G8_UINT | gpu_types::GHCI_FMT_R8G8_SINT =>
            ((rgba.g[0:8] as uN[128]) << uN[128]:8) | (rgba.r[0:8] as uN[128]),
        gpu_types::GHCI_FMT_R8G8B8A8_UNORM => fmt_encode_rgba8_unorm(rgba) as uN[128],
        gpu_types::GHCI_FMT_R8G8B8A8_UINT | gpu_types::GHCI_FMT_R8G8B8A8_SINT =>
            ((rgba.a[0:8] as uN[128]) << uN[128]:24) | ((rgba.b[0:8] as uN[128]) << uN[128]:16) |
            ((rgba.g[0:8] as uN[128]) << uN[128]:8) | (rgba.r[0:8] as uN[128]),
        gpu_types::GHCI_FMT_R8G8B8A8_SRGB => fmt_encode_rgba8_srgb(rgba) as uN[128],
        gpu_types::GHCI_FMT_B8G8R8A8_UNORM => fmt_encode_bgra8_unorm(rgba) as uN[128],
        gpu_types::GHCI_FMT_B8G8R8A8_SRGB => fmt_encode_bgra8_srgb(rgba) as uN[128],
        gpu_types::GHCI_FMT_B10G11R11_UFLOAT_P32 => fmt_encode_b10g11r11(rgba) as uN[128],
        gpu_types::GHCI_FMT_R16_UNORM => (fmt_fp32_to_unorm(rgba.r, u6:16) as uN[128]),
        gpu_types::GHCI_FMT_R16_UINT | gpu_types::GHCI_FMT_R16_SINT => (rgba.r[0:16] as uN[128]),
        gpu_types::GHCI_FMT_R16_SFLOAT => (fp_lib::fp_f2h(rgba.r) as uN[128]),
        gpu_types::GHCI_FMT_R16G16_UNORM =>
            ((fmt_fp32_to_unorm(rgba.g, u6:16) as uN[128]) << uN[128]:16) |
            (fmt_fp32_to_unorm(rgba.r, u6:16) as uN[128]),
        gpu_types::GHCI_FMT_R16G16_UINT | gpu_types::GHCI_FMT_R16G16_SINT =>
            ((rgba.g[0:16] as uN[128]) << uN[128]:16) | (rgba.r[0:16] as uN[128]),
        gpu_types::GHCI_FMT_R16G16_SFLOAT =>
            ((fp_lib::fp_f2h(rgba.g) as uN[128]) << uN[128]:16) |
            (fp_lib::fp_f2h(rgba.r) as uN[128]),
        gpu_types::GHCI_FMT_R16G16B16A16_UNORM =>
            ((fmt_fp32_to_unorm(rgba.a, u6:16) as uN[128]) << uN[128]:48) |
            ((fmt_fp32_to_unorm(rgba.b, u6:16) as uN[128]) << uN[128]:32) |
            ((fmt_fp32_to_unorm(rgba.g, u6:16) as uN[128]) << uN[128]:16) |
            (fmt_fp32_to_unorm(rgba.r, u6:16) as uN[128]),
        gpu_types::GHCI_FMT_R16G16B16A16_UINT | gpu_types::GHCI_FMT_R16G16B16A16_SINT =>
            ((rgba.a[0:16] as uN[128]) << uN[128]:48) | ((rgba.b[0:16] as uN[128]) << uN[128]:32) |
            ((rgba.g[0:16] as uN[128]) << uN[128]:16) | (rgba.r[0:16] as uN[128]),
        gpu_types::GHCI_FMT_R16G16B16A16_SFLOAT => fmt_encode_rgba16_sfloat(rgba) as uN[128],
        gpu_types::GHCI_FMT_R32_UINT | gpu_types::GHCI_FMT_R32_SINT | gpu_types::GHCI_FMT_R32_SFLOAT =>
            rgba.r as uN[128],
        gpu_types::GHCI_FMT_R32G32_UINT | gpu_types::GHCI_FMT_R32G32_SINT |
        gpu_types::GHCI_FMT_R32G32_SFLOAT =>
            ((rgba.g as uN[128]) << uN[128]:32) | (rgba.r as uN[128]),
        gpu_types::GHCI_FMT_R32G32B32A32_UINT | gpu_types::GHCI_FMT_R32G32B32A32_SINT |
        gpu_types::GHCI_FMT_R32G32B32A32_SFLOAT =>
            ((rgba.a as uN[128]) << uN[128]:96) | ((rgba.b as uN[128]) << uN[128]:64) |
            ((rgba.g as uN[128]) << uN[128]:32) | (rgba.r as uN[128]),
        gpu_types::GHCI_FMT_D16_UNORM => fmt_encode_d16_unorm(rgba.r) as uN[128],
        gpu_types::GHCI_FMT_X8D24_UNORM_P32 => fmt_encode_d24_s8(rgba.r, u8:0) as uN[128],
        gpu_types::GHCI_FMT_D32_SFLOAT => rgba.r as uN[128],
        gpu_types::GHCI_FMT_S8_UINT => (rgba.r[0:8]) as uN[128],
        gpu_types::GHCI_FMT_D24_UNORM_S8_UINT => fmt_encode_d24_s8(rgba.r, u8:0) as uN[128],
        gpu_types::GHCI_FMT_D32_SFLOAT_S8_UINT => rgba.r as uN[128],
        _ => uN[128]:0,
    }
}

//
// GHCI 1.1 Format Property & FMT/FMT2 Capability Tables (atg1.md §5.7, ghci-1.1.md §3.2.5, §8.5.1)
//

// Return ASTC block dimensions (bw, bh) for ASTC LDR/HDR format IDs, or (1, 1) otherwise.
fn fmt_astc_block_dims(id: u8) -> (u5, u5) {
    let sub = if (id >= u8:0xA0) && (id <= u8:0xBB) {
        (id - u8:0xA0) >> u8:1
    } else if (id >= u8:0xC0) && (id <= u8:0xCD) {
        id - u8:0xC0
    } else {
        u8:0xFF
    };
    match sub {
        u8:0 => (u5:4, u5:4),
        u8:1 => (u5:5, u5:4),
        u8:2 => (u5:5, u5:5),
        u8:3 => (u5:6, u5:5),
        u8:4 => (u5:6, u5:6),
        u8:5 => (u5:8, u5:5),
        u8:6 => (u5:8, u5:6),
        u8:7 => (u5:8, u5:8),
        u8:8 => (u5:10, u5:5),
        u8:9 => (u5:10, u5:6),
        u8:10 => (u5:10, u5:8),
        u8:11 => (u5:10, u5:10),
        u8:12 => (u5:12, u5:10),
        u8:13 => (u5:12, u5:12),
        _ => (u5:1, u5:1),
    }
}

// Check compile-time CFG_FMT_ENABLE_* family enable for a format ID and FmtInfo.
fn fmt_family_enabled(id: u8, info: FmtInfo) -> bool {
    if id == gpu_types::GHCI_FMT_D16_UNORM {
        gpu_types::CFG_FMT_ENABLE_DEPTH16
    } else if (id == gpu_types::GHCI_FMT_X8D24_UNORM_P32) || (id == gpu_types::GHCI_FMT_D24_UNORM_S8_UINT) {
        gpu_types::CFG_FMT_ENABLE_DEPTH24_S8
    } else if (id == gpu_types::GHCI_FMT_D32_SFLOAT) || (id == gpu_types::GHCI_FMT_D32_SFLOAT_S8_UINT) {
        gpu_types::CFG_FMT_ENABLE_DEPTH32F
    } else if info.fmt_type == gpu_types::ATG_FMT_SRGB {
        gpu_types::CFG_FMT_ENABLE_SRGB
    } else if info.fmt_type == gpu_types::ATG_FMT_SFLOAT {
        let is_fp16 = (id == gpu_types::GHCI_FMT_R16_SFLOAT) ||
                      (id == gpu_types::GHCI_FMT_R16G16_SFLOAT) ||
                      (id == gpu_types::GHCI_FMT_R16G16B16A16_SFLOAT) ||
                      (id == u8:0x8D) ||
                      ((id >= u8:0xC0) && (id <= u8:0xCD));
        if is_fp16 { gpu_types::CFG_FMT_ENABLE_FP16 } else { gpu_types::CFG_FMT_ENABLE_FP32 }
    } else if id == gpu_types::GHCI_FMT_R5G6B5_UNORM_P16 {
        gpu_types::CFG_FMT_ENABLE_RGB565
    } else {
        true
    }
}

// Look up raw format layout and block properties for a GhciFormat ID.
fn fmt_get_info_raw(id: u8) -> FmtInfo {
    let inv = FmtInfo {
        valid: false, bytes_per_block: u8:0, bw: u5:1, bh: u5:1,
        num_comp: u3:0, fmt_type: gpu_types::ATG_FMT_UNORM, is_depth: false, is_stencil: false,
    };
    if id == gpu_types::GHCI_FMT_B4G4R4A4_UNORM_P16 || id == gpu_types::GHCI_FMT_R5G6B5_UNORM_P16 ||
       id == gpu_types::GHCI_FMT_A1R5G5B5_UNORM_P16 {
        FmtInfo {
            valid: true, bytes_per_block: u8:2, bw: u5:1, bh: u5:1,
            num_comp: if id == gpu_types::GHCI_FMT_R5G6B5_UNORM_P16 { u3:3 } else { u3:4 },
            fmt_type: gpu_types::ATG_FMT_UNORM, is_depth: false, is_stencil: false,
        }
    } else if id == gpu_types::GHCI_FMT_A2B10G10R10_UNORM_P32 ||
              id == gpu_types::GHCI_FMT_A2B10G10R10_UINT_P32 ||
              id == gpu_types::GHCI_FMT_B10G11R11_UFLOAT_P32 ||
              id == gpu_types::GHCI_FMT_E5B9G9R9_UFLOAT_P32 {
        FmtInfo {
            valid: true, bytes_per_block: u8:4, bw: u5:1, bh: u5:1,
            num_comp: if id == gpu_types::GHCI_FMT_A2B10G10R10_UNORM_P32 ||
                         id == gpu_types::GHCI_FMT_A2B10G10R10_UINT_P32 { u3:4 } else { u3:3 },
            fmt_type: if id == gpu_types::GHCI_FMT_A2B10G10R10_UINT_P32 { gpu_types::ATG_FMT_UINT }
                      else if id == gpu_types::GHCI_FMT_B10G11R11_UFLOAT_P32 { gpu_types::ATG_FMT_UFLOAT }
                      else if id == gpu_types::GHCI_FMT_E5B9G9R9_UFLOAT_P32 { gpu_types::ATG_FMT_E5 }
                      else { gpu_types::ATG_FMT_UNORM },
            is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x10) && (id <= u8:0x13) {
        FmtInfo {
            valid: true, bytes_per_block: u8:1, bw: u5:1, bh: u5:1,
            num_comp: u3:1, fmt_type: (id - u8:0x10) as u3, is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x18) && (id <= u8:0x1B) {
        FmtInfo {
            valid: true, bytes_per_block: u8:2, bw: u5:1, bh: u5:1,
            num_comp: u3:2, fmt_type: (id - u8:0x18) as u3, is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x20) && (id <= u8:0x24) {
        FmtInfo {
            valid: true, bytes_per_block: u8:4, bw: u5:1, bh: u5:1, num_comp: u3:4,
            fmt_type: if id == u8:0x24 { gpu_types::ATG_FMT_SRGB } else { (id - u8:0x20) as u3 },
            is_depth: false, is_stencil: false,
        }
    } else if id == u8:0x28 || id == u8:0x2C {
        FmtInfo {
            valid: true, bytes_per_block: u8:4, bw: u5:1, bh: u5:1, num_comp: u3:4,
            fmt_type: if id == u8:0x2C { gpu_types::ATG_FMT_SRGB } else { gpu_types::ATG_FMT_UNORM },
            is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x30) && (id <= u8:0x34) {
        FmtInfo {
            valid: true, bytes_per_block: u8:2, bw: u5:1, bh: u5:1,
            num_comp: u3:1, fmt_type: (id - u8:0x30) as u3, is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x38) && (id <= u8:0x3C) {
        FmtInfo {
            valid: true, bytes_per_block: u8:4, bw: u5:1, bh: u5:1,
            num_comp: u3:2, fmt_type: (id - u8:0x38) as u3, is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x40) && (id <= u8:0x44) {
        FmtInfo {
            valid: true, bytes_per_block: u8:8, bw: u5:1, bh: u5:1,
            num_comp: u3:4, fmt_type: (id - u8:0x40) as u3, is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x52) && (id <= u8:0x54) {
        FmtInfo {
            valid: true, bytes_per_block: u8:4, bw: u5:1, bh: u5:1,
            num_comp: u3:1, fmt_type: (id - u8:0x50) as u3, is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x5A) && (id <= u8:0x5C) {
        FmtInfo {
            valid: true, bytes_per_block: u8:8, bw: u5:1, bh: u5:1,
            num_comp: u3:2, fmt_type: (id - u8:0x58) as u3, is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x62) && (id <= u8:0x64) {
        FmtInfo {
            valid: true, bytes_per_block: u8:12, bw: u5:1, bh: u5:1,
            num_comp: u3:3, fmt_type: (id - u8:0x60) as u3, is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x6A) && (id <= u8:0x6C) {
        FmtInfo {
            valid: true, bytes_per_block: u8:16, bw: u5:1, bh: u5:1,
            num_comp: u3:4, fmt_type: (id - u8:0x68) as u3, is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x70) && (id <= u8:0x75) {
        FmtInfo {
            valid: true,
            bytes_per_block: if id == u8:0x70 { u8:2 } else if id == u8:0x73 { u8:1 }
                             else if id == u8:0x75 { u8:8 } else { u8:4 },
            bw: u5:1, bh: u5:1,
            num_comp: if id == u8:0x74 || id == u8:0x75 { u3:2 } else { u3:1 },
            fmt_type: if id == u8:0x72 || id == u8:0x75 { gpu_types::ATG_FMT_SFLOAT }
                      else if id == u8:0x73 { gpu_types::ATG_FMT_UINT }
                      else { gpu_types::ATG_FMT_UNORM },
            is_depth: id != u8:0x73,
            is_stencil: id >= u8:0x73,
        }
    } else if (id >= u8:0x80) && (id <= u8:0x8F) {
        let is_8b = (id <= u8:0x83) || (id == u8:0x88) || (id == u8:0x89);
        FmtInfo {
            valid: gpu_types::CFG_TU_ENABLE_BC,
            bytes_per_block: if is_8b { u8:8 } else { u8:16 },
            bw: u5:4, bh: u5:4, num_comp: u3:4,
            fmt_type: if (id == u8:0x81) || (id == u8:0x83) || (id == u8:0x85) ||
                         (id == u8:0x87) || (id == u8:0x8F) { gpu_types::ATG_FMT_SRGB }
                      else if id == u8:0x8C { gpu_types::ATG_FMT_UFLOAT }
                      else if id == u8:0x8D { gpu_types::ATG_FMT_SFLOAT }
                      else if (id == u8:0x89) || (id == u8:0x8B) { gpu_types::ATG_FMT_SNORM }
                      else { gpu_types::ATG_FMT_UNORM },
            is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0x90) && (id <= u8:0x99) {
        let is_8b = (id <= u8:0x93) || (id == u8:0x96) || (id == u8:0x97);
        let is_srgb_etc = (id == u8:0x91) || (id == u8:0x93) || (id == u8:0x95);
        FmtInfo {
            valid: gpu_types::CFG_TU_ENABLE_ETC2 && gpu_types::CFG_TU_ENABLE_FFILT &&
                   (!is_srgb_etc || gpu_types::CFG_FMT_ENABLE_SRGB),
            bytes_per_block: if is_8b { u8:8 } else { u8:16 },
            bw: u5:4, bh: u5:4, num_comp: u3:4,
            fmt_type: if is_srgb_etc { gpu_types::ATG_FMT_SRGB }
                      else if (id == u8:0x97) || (id == u8:0x99) { gpu_types::ATG_FMT_SNORM }
                      else { gpu_types::ATG_FMT_UNORM },
            is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0xA0) && (id <= u8:0xBB) {
        let (bw, bh) = fmt_astc_block_dims(id);
        FmtInfo {
            valid: gpu_types::CFG_ENABLE_ASTC && (!id[0:1] || gpu_types::CFG_FMT_ENABLE_SRGB),
            bytes_per_block: u8:16, bw: bw, bh: bh, num_comp: u3:4,
            fmt_type: if id[0:1] { gpu_types::ATG_FMT_SRGB } else { gpu_types::ATG_FMT_UNORM },
            is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0xC0) && (id <= u8:0xCD) {
        let (bw, bh) = fmt_astc_block_dims(id);
        FmtInfo {
            valid: gpu_types::CFG_ENABLE_ASTC && gpu_types::CFG_ENABLE_ASTC_HDR && gpu_types::CFG_FMT_ENABLE_FP16,
            bytes_per_block: u8:16, bw: bw, bh: bh, num_comp: u3:4,
            fmt_type: gpu_types::ATG_FMT_SFLOAT, is_depth: false, is_stencil: false,
        }
    } else if (id >= u8:0xD0) && (id <= u8:0xD5) {
        FmtInfo {
            valid: gpu_types::CFG_ENABLE_SAMPLER_YCBCR,
            bytes_per_block: u8:4, bw: u5:2, bh: if id == u8:0xD2 || id == u8:0xD3 { u5:2 } else { u5:1 },
            num_comp: u3:3, fmt_type: gpu_types::ATG_FMT_UNORM, is_depth: false, is_stencil: false,
        }
    } else {
        inv
    }
}

// Look up format layout and block properties for a GhciFormat ID (ghci-1.1.md §8.5.1).
pub fn fmt_get_info(id: u8) -> FmtInfo {
    let raw = fmt_get_info_raw(id);
    FmtInfo { valid: raw.valid && fmt_family_enabled(id, raw), ..raw }
}

// Compute 64-bit FMT2[id] capability word (FMT2[id][31:0] == FMT[id], ghci-1.1.md §3.2.5, §8.5.1).
pub fn fmt_query_cap_bits(id: u8) -> u64 {
    let info = fmt_get_info(id);
    if !info.valid {
        u64:0
    } else if (id >= u8:0xD0) && (id <= u8:0xD5) {
        // Y'CbCr formats: OPTIMAL/LINEAR sampled + transfer (when BLT) + chroma + disjoint bits
        let base32 = u64:0x0000_0201; // SAMPLED_IMAGE in OPTIMAL[0] and LINEAR[9]
        let xfer = if gpu_types::CFG_HAS_BLT {
            gpu_types::FMT2_OPT_TRANSFER_SRC | gpu_types::FMT2_OPT_TRANSFER_DST |
            gpu_types::FMT2_LIN_TRANSFER_SRC | gpu_types::FMT2_LIN_TRANSFER_DST
        } else { u64:0 };
        let ycc_opt = gpu_types::FMT2_OPT_MIDPOINT_CHROMA | gpu_types::FMT2_OPT_COSITED_CHROMA |
                      gpu_types::FMT2_OPT_SAMPLED_YCBCR_LINEAR |
                      if id >= u8:0xD2 { gpu_types::FMT2_OPT_DISJOINT } else { u64:0 };
        let ycc_lin = gpu_types::FMT2_LIN_MIDPOINT_CHROMA | gpu_types::FMT2_LIN_COSITED_CHROMA |
                      gpu_types::FMT2_LIN_SAMPLED_YCBCR_LINEAR |
                      if id >= u8:0xD2 { gpu_types::FMT2_LIN_DISJOINT } else { u64:0 };
        base32 | xfer | ycc_opt | ycc_lin
    } else if (id >= u8:0x62) && (id <= u8:0x64) {
        // 12-byte R32G32B32_*: VERTEX_BUFFER[21] only (never STORAGE_IMAGE or STORAGE_TEXEL_BUFFER)
        u64:1 << u64:21
    } else if info.bw > u5:1 {
        // Compressed block formats (BC, ETC2, ASTC): sampled + filter_linear + blit_src + transfer
        let is_flt = (info.fmt_type == gpu_types::ATG_FMT_SFLOAT) || (info.fmt_type == gpu_types::ATG_FMT_UFLOAT);
        let ffilt = gpu_types::CFG_TU_ENABLE_BILINEAR && (!is_flt || gpu_types::CFG_TU_ENABLE_FFILT);
        let opt_cmp = u64:1 |
                      (if ffilt { u64:1 << u64:1 } else { u64:0 }) |
                      (if gpu_types::CFG_HAS_BLT { u64:1 << u64:6 } else { u64:0 });
        let lin_cmp = opt_cmp << u64:9;
        let xfer = if gpu_types::CFG_HAS_BLT {
            gpu_types::FMT2_OPT_TRANSFER_SRC | gpu_types::FMT2_OPT_TRANSFER_DST |
            gpu_types::FMT2_LIN_TRANSFER_SRC | gpu_types::FMT2_LIN_TRANSFER_DST
        } else { u64:0 };
        let minmax = if gpu_types::CFG_ENABLE_SAMPLER_MINMAX {
            gpu_types::FMT2_OPT_SAMPLED_FILTER_MINMAX | gpu_types::FMT2_LIN_SAMPLED_FILTER_MINMAX
        } else { u64:0 };
        opt_cmp | lin_cmp | xfer | minmax
    } else {
        // Uncompressed formats: exact §3.2.5 / §8.5.1 bit positions
        let is_4_8_16 = (info.bytes_per_block == u8:4) || (info.bytes_per_block == u8:8) ||
                        (info.bytes_per_block == u8:16);
        let is_ds = info.is_depth || info.is_stencil;
        let is_int = (info.fmt_type == gpu_types::ATG_FMT_UINT) || (info.fmt_type == gpu_types::ATG_FMT_SINT);
        let is_snorm = info.fmt_type == gpu_types::ATG_FMT_SNORM;
        let is_srgb = info.fmt_type == gpu_types::ATG_FMT_SRGB;
        let is_e5 = info.fmt_type == gpu_types::ATG_FMT_E5;
        let is_flt = (info.fmt_type == gpu_types::ATG_FMT_SFLOAT) ||
                     (info.fmt_type == gpu_types::ATG_FMT_UFLOAT) || is_e5;
        let is_fp32_col = (info.fmt_type == gpu_types::ATG_FMT_SFLOAT) &&
                          ((id == gpu_types::GHCI_FMT_R32_SFLOAT) ||
                           (id == gpu_types::GHCI_FMT_R32G32_SFLOAT) ||
                           (id == gpu_types::GHCI_FMT_R32G32B32A32_SFLOAT));
        let storage_ok = gpu_types::CFG_ENABLE_OPT_STORAGE_IMAGE && !is_ds &&
                         is_4_8_16 && !is_srgb && !is_e5;
        let atomic_ok = storage_ok && ((id == gpu_types::GHCI_FMT_R32_UINT) ||
                                       (id == gpu_types::GHCI_FMT_R32_SINT));
        let filter_lin = gpu_types::CFG_TU_ENABLE_BILINEAR &&
                         (!is_flt || gpu_types::CFG_TU_ENABLE_FFILT) &&
                         !is_int && (id != gpu_types::GHCI_FMT_S8_UINT) &&
                         (id != gpu_types::GHCI_FMT_D32_SFLOAT_S8_UINT);
        let color_att = !is_ds && !is_e5 && !is_snorm &&
                        ((!is_int && !is_fp32_col) || gpu_types::CFG_ROP_ENABLE_PACK);
        let blend_ok = color_att && !is_int &&
                       (id != gpu_types::GHCI_FMT_B4G4R4A4_UNORM_P16) &&
                       (id != gpu_types::GHCI_FMT_B10G11R11_UFLOAT_P32) &&
                       (id != gpu_types::GHCI_FMT_R32G32_SFLOAT);
        let blit_src = gpu_types::CFG_HAS_BLT && (id != gpu_types::GHCI_FMT_S8_UINT);
        let blit_dst = gpu_types::CFG_HAS_BLT && !is_ds && !is_e5;
        let opt_bits: u64 =
            u64:1 |                                                                 // [0] SAMPLED_IMAGE
            (if filter_lin { u64:1 << u64:1 } else { u64:0 }) |                     // [1] FILTER_LINEAR
            (if color_att { u64:1 << u64:2 } else { u64:0 }) |                      // [2] COLOR_ATTACHMENT
            (if blend_ok { u64:1 << u64:3 } else { u64:0 }) |                       // [3] COLOR_ATTACHMENT_BLEND
            (if is_ds { u64:1 << u64:4 } else { u64:0 }) |                          // [4] DEPTH_STENCIL_ATTACHMENT
            (if atomic_ok { u64:1 << u64:5 } else { u64:0 }) |                      // [5] STORAGE_IMAGE_ATOMIC
            (if blit_src { u64:1 << u64:6 } else { u64:0 }) |                       // [6] BLIT_SRC
            (if blit_dst { u64:1 << u64:7 } else { u64:0 }) |                       // [7] BLIT_DST
            (if storage_ok { u64:1 << u64:8 } else { u64:0 });                      // [8] STORAGE_IMAGE
        let lin_bits: u64 = opt_bits << u64:9; // LINEAR >= OPTIMAL invariant on [8:0]
        let utb_ok = gpu_types::CFG_ENABLE_TEXEL_BUFFER && !is_ds && !is_srgb && !is_e5 &&
                     (id != gpu_types::GHCI_FMT_B4G4R4A4_UNORM_P16) &&
                     (id != gpu_types::GHCI_FMT_R5G6B5_UNORM_P16) &&
                     (id != gpu_types::GHCI_FMT_A1R5G5B5_UNORM_P16);
        let stb_ok = storage_ok && utb_ok;
        let buf_bits: u64 =
            (if utb_ok { u64:1 << u64:18 } else { u64:0 }) |                        // [18] UNIFORM_TEXEL_BUFFER
            (if stb_ok { u64:1 << u64:19 } else { u64:0 }) |                        // [19] STORAGE_TEXEL_BUFFER
            (if atomic_ok && stb_ok { u64:1 << u64:20 } else { u64:0 }) |           // [20] STORAGE_TEXEL_BUFFER_ATOMIC
            (if !is_ds && !is_srgb && !is_e5 { u64:1 << u64:21 } else { u64:0 });   // [21] VERTEX_BUFFER
        let scanout_ok = gpu_types::CFG_HAS_DISP &&
                         ((id == gpu_types::GHCI_FMT_R5G6B5_UNORM_P16) ||
                          (id == gpu_types::GHCI_FMT_A2B10G10R10_UNORM_P32) ||
                          (id == gpu_types::GHCI_FMT_R8G8B8A8_UNORM) ||
                          (id == gpu_types::GHCI_FMT_R8G8B8A8_SRGB) ||
                          (id == gpu_types::GHCI_FMT_B8G8R8A8_UNORM) ||
                          (id == gpu_types::GHCI_FMT_B8G8R8A8_SRGB));
        let scanout_bit: u64 = if scanout_ok { u64:1 << u64:22 } else { u64:0 };    // [22] FMT_SCANOUT
        let no_fmt_img = if storage_ok {
            gpu_types::FMT2_OPT_STORAGE_READ_NO_FMT | gpu_types::FMT2_OPT_STORAGE_WRITE_NO_FMT |
            gpu_types::FMT2_LIN_STORAGE_READ_NO_FMT | gpu_types::FMT2_LIN_STORAGE_WRITE_NO_FMT
        } else { u64:0 };
        let no_fmt_buf = if stb_ok {
            gpu_types::FMT2_BUF_STORAGE_READ_NO_FMT | gpu_types::FMT2_BUF_STORAGE_WRITE_NO_FMT
        } else { u64:0 };
        let xfer = if gpu_types::CFG_HAS_BLT {
            gpu_types::FMT2_OPT_TRANSFER_SRC | gpu_types::FMT2_OPT_TRANSFER_DST |
            gpu_types::FMT2_LIN_TRANSFER_SRC | gpu_types::FMT2_LIN_TRANSFER_DST
        } else { u64:0 };
        let ext_bits: u64 =
            xfer | no_fmt_img | no_fmt_buf |
            (if gpu_types::CFG_ENABLE_SAMPLER_MINMAX && !is_ds {
                gpu_types::FMT2_OPT_SAMPLED_FILTER_MINMAX | gpu_types::FMT2_LIN_SAMPLED_FILTER_MINMAX
            } else { u64:0 }) |
            (if info.is_depth {
                gpu_types::FMT2_OPT_SAMPLED_DEPTH_COMPARE | gpu_types::FMT2_LIN_SAMPLED_DEPTH_COMPARE
            } else { u64:0 });
        opt_bits | lin_bits | buf_bits | scanout_bit | ext_bits
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// FmtSrgbEncProc (atg_fmt_srgbenc)
//

// Sequential 8-step binary-search sRGB encoder proc with externalized 256-entry ROM channel.
pub proc FmtSrgbEncProc {
    req: chan<u32> in;
    resp: chan<u8> out;
    rom_req: chan<u8> out;
    rom_rsp: chan<u32> in;

    init {
        SrgbEncProcState { fsm: SrgbEncState::IDLE, x: u32:0, lo: u8:0, step: u8:128 }
    }

    config(req: chan<u32> in, resp: chan<u8> out, rom_req: chan<u8> out, rom_rsp: chan<u32> in) {
        (req, resp, rom_req, rom_rsp)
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
                    SrgbEncProcState { fsm: SrgbEncState::REQ_ROM, x: x, lo: u8:0, step: u8:128 }
                }
            },
            SrgbEncState::REQ_ROM => {
                let idx = state.lo | (state.step - u8:1);
                send(join(), rom_req, idx);
                SrgbEncProcState {
                    fsm: SrgbEncState::WAIT_ROM, x: state.x, lo: state.lo, step: state.step,
                }
            },
            SrgbEncState::WAIT_ROM => {
                let (_, thr) = recv(join(), rom_rsp);
                let next_lo = if state.x >= thr {
                    state.lo | state.step
                } else {
                    state.lo
                };
                if state.step == u8:1 {
                    SrgbEncProcState { fsm: SrgbEncState::OUT, x: state.x, lo: next_lo, step: u8:0 }
                } else {
                    SrgbEncProcState {
                        fsm: SrgbEncState::REQ_ROM,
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

// Behavioral 256-entry SRGB_THR ROM responder proc for simulation.
proc SrgbThrRomStubProc {
    rom_req: chan<u8> in;
    rom_rsp: chan<u32> out;

    init { () }

    config(rom_req: chan<u8> in, rom_rsp: chan<u32> out) {
        (rom_req, rom_rsp)
    }

    next(state: ()) {
        let (tok, idx) = recv(join(), rom_req);
        send(tok, rom_rsp, srgb_tables::SRGB_THR[idx]);
    }
}

#[test]
fn test_fmt_ghci_1_1_tables_and_pixels() {
    // Format info & FMT2 invariants (§3.2.5, §8.5.1)
    let rgba8_cap = fmt_query_cap_bits(gpu_types::GHCI_FMT_R8G8B8A8_UNORM);
    assert_eq((rgba8_cap >> u64:8) & u64:1, u64:1);   // OPTIMAL.STORAGE_IMAGE[8]
    assert_eq((rgba8_cap >> u64:17) & u64:1, u64:1);  // LINEAR.STORAGE_IMAGE[17]
    assert_eq((rgba8_cap >> u64:18) & u64:1, u64:1);  // BUFFER.UNIFORM_TEXEL_BUFFER[18]

    let r32u_cap = fmt_query_cap_bits(gpu_types::GHCI_FMT_R32_UINT);
    assert_eq((r32u_cap >> u64:5) & u64:1, u64:1);    // OPTIMAL.STORAGE_IMAGE_ATOMIC[5]

    // 12-byte R32G32B32_SFLOAT excluded from OPTIMAL/LINEAR STORAGE_IMAGE & STORAGE_TEXEL_BUFFER
    let rgb32_cap = fmt_query_cap_bits(gpu_types::GHCI_FMT_R32G32B32_SFLOAT);
    assert_eq(rgb32_cap, u64:1 << u64:21);
    let d32_cap = fmt_query_cap_bits(gpu_types::GHCI_FMT_D32_SFLOAT);
    assert_eq((d32_cap >> u64:4) & u64:1, u64:1);     // OPTIMAL.DEPTH_STENCIL_ATTACHMENT[4]
    assert_eq((d32_cap >> u64:2) & u64:1, u64:0);     // Not COLOR_ATTACHMENT[2]

    // ASTC / Y'CbCr / unassigned 0xBC..0xBF
    let astc_info = fmt_get_info(gpu_types::GHCI_FMT_ASTC_4X4_UNORM_BLK);
    assert_eq(astc_info.valid, true);
    assert_eq(astc_info.bw, u5:4);
    assert_eq(astc_info.bh, u5:4);
    assert_eq(astc_info.bytes_per_block, u8:16);
    assert_eq(fmt_get_info(u8:0xBC).valid, false);
    assert_eq(fmt_get_info(gpu_types::GHCI_FMT_G8_B8R8_2PLANE_420_UNORM).valid, true);

    // New pixel formats decode/encode
    let d16 = fmt_encode_pixel(gpu_types::GHCI_FMT_D16_UNORM, gpu_types::RgbaF32 {
        r: u32:0x3F800000, g: u32:0, b: u32:0, a: u32:0,
    });
    assert_eq(d16[0:16], u16:0xFFFF);
    let dec_d16 = fmt_decode_pixel(gpu_types::GHCI_FMT_D16_UNORM, d16, false);
    assert_eq(dec_d16.r, u32:0x3F800000);

    let s8_dec = fmt_decode_pixel(gpu_types::GHCI_FMT_S8_UINT, uN[128]:0xAB, true);
    assert_eq(s8_dec.r, u32:0xAB);

    let r11g11b10 = fmt_decode_pixel(
        gpu_types::GHCI_FMT_B10G11R11_UFLOAT_P32,
        ((u32:0x1E0 << u32:22) | (u32:0x3C0 << u32:11) | u32:0x3C0) as uN[128],
        false,
    );
    assert_eq(r11g11b10.r, u32:0x3F800000);
    assert_eq(r11g11b10.g, u32:0x3F800000);
    assert_eq(r11g11b10.b, u32:0x3F800000);

    // Round 3 checks: SINT16 sign extension, R5G6B5 COLOR_ATTACHMENT|BLEND, compressed FILTER_LINEAR|BLIT_SRC,
    // YCbCr TRANSFER_SRC|DST, and FMT2 STORAGE_*_WITHOUT_FORMAT bits
    let sint16_dec = fmt_decode_pixel(gpu_types::GHCI_FMT_R16G16B16A16_SINT, uN[128]:0xFFFF_FFFF_FFFF_FFFF, false);
    assert_eq(sint16_dec.r, u32:0xFFFF_FFFF);
    let r5g6b5_cap = fmt_query_cap_bits(gpu_types::GHCI_FMT_R5G6B5_UNORM_P16);
    assert_eq((r5g6b5_cap >> u64:2) & u64:1, u64:1); // COLOR_ATTACHMENT
    assert_eq((r5g6b5_cap >> u64:3) & u64:1, u64:1); // BLEND
    let bc1_cap = fmt_query_cap_bits(u8:0x80);
    assert_eq((bc1_cap >> u64:1) & u64:1, u64:1); // FILTER_LINEAR
    assert_eq((bc1_cap >> u64:6) & u64:1, u64:1); // BLIT_SRC
    let ycc_cap = fmt_query_cap_bits(gpu_types::GHCI_FMT_G8_B8R8_2PLANE_420_UNORM);
    assert_eq((ycc_cap & gpu_types::FMT2_OPT_TRANSFER_SRC) != u64:0, true);
    assert_eq((r32u_cap & gpu_types::FMT2_OPT_STORAGE_READ_NO_FMT) != u64:0, true);
    assert_eq((r32u_cap & gpu_types::FMT2_BUF_STORAGE_WRITE_NO_FMT) != u64:0, true);

    // Round 4 checks: depth BLIT_SRC=1 / BLIT_DST=0, R16_UNORM & B10G11R11 encode roundtrip
    let d16_cap = fmt_query_cap_bits(gpu_types::GHCI_FMT_D16_UNORM);
    assert_eq((d16_cap >> u64:6) & u64:1, u64:1);  // BLIT_SRC
    assert_eq((d16_cap >> u64:7) & u64:1, u64:0);  // BLIT_DST
    assert_eq((d32_cap >> u64:6) & u64:1, u64:1);  // BLIT_SRC
    assert_eq((d32_cap >> u64:1) & u64:1, u64:1);  // D32_SFLOAT FILTER_LINEAR=1
    let d32s8_cap = fmt_query_cap_bits(gpu_types::GHCI_FMT_D32_SFLOAT_S8_UINT);
    assert_eq((d32s8_cap >> u64:1) & u64:1, u64:0); // D32_SFLOAT_S8_UINT FILTER_LINEAR=0
    let d24s8_cap = fmt_query_cap_bits(gpu_types::GHCI_FMT_D24_UNORM_S8_UINT);
    assert_eq((d24s8_cap >> u64:6) & u64:1, u64:1);
    let r16u_enc = fmt_encode_pixel(gpu_types::GHCI_FMT_R16_UNORM, gpu_types::RgbaF32 {
        r: u32:0x3F800000, g: u32:0, b: u32:0, a: u32:0,
    });
    assert_eq(r16u_enc[0:16], u16:0xFFFF);
    let b10g11_enc = fmt_encode_pixel(gpu_types::GHCI_FMT_B10G11R11_UFLOAT_P32, gpu_types::RgbaF32 {
        r: u32:0x3F800000, g: u32:0x3F800000, b: u32:0x3F800000, a: u32:0,
    });
    assert_eq(b10g11_enc[0:32], (u32:0x1E0 << u32:22) | (u32:0x3C0 << u32:11) | u32:0x3C0);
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
        let (rom_req_s, rom_req_r) = chan<u8>("rom_req");
        let (rom_rsp_s, rom_rsp_r) = chan<u32>("rom_rsp");
        spawn FmtSrgbEncProc(req_r, resp_s, rom_req_s, rom_rsp_r);
        spawn SrgbThrRomStubProc(rom_req_r, rom_rsp_s);
        (terminator, req_s, resp_r)
    }

    next(state: ()) {
        let tok = send(join(), req_s, u32:0x00000000);
        let (tok, c0) = recv(tok, resp_r);
        assert_eq(c0, u8:0);

        let tok = send(tok, req_s, u32:0x3F800000);
        let (tok, c1) = recv(tok, resp_r);
        assert_eq(c1, u8:255);

        // Edge cases: negative (-1.0), NaN (0x7FC00000), > 1.0 (2.0)
        let tok = send(tok, req_s, u32:0xBF800000);
        let (tok, c_neg) = recv(tok, resp_r);
        assert_eq(c_neg, u8:0);

        let tok = send(tok, req_s, u32:0x7FC00000);
        let (tok, c_nan) = recv(tok, resp_r);
        assert_eq(c_nan, u8:0);

        let tok = send(tok, req_s, u32:0x40000000);
        let (tok, c_gt1) = recv(tok, resp_r);
        assert_eq(c_gt1, u8:255);

        let lin_128 = fmt_srgb_to_linear(u8:128);
        let tok = send(tok, req_s, lin_128);
        let (tok, c2) = recv(tok, resp_r);
        assert_eq(c2, u8:128);

        send(tok, terminator, true);
    }
}
