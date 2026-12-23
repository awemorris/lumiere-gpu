// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Floating-Point & Arithmetic Library (models rtl/library/fp/ and rtl/library/arith/)

import float32;
import std;

// ============================================================================
// Functions
// ============================================================================

//
// FP32 <-> XLS float32::F32 Helpers
//

// Unflatten a raw 32-bit IEEE-754 word into an XLS float32::F32 struct.
pub fn u32_to_f32(raw: u32) -> float32::F32 {
    float32::unflatten(raw)
}

// Flatten an XLS float32::F32 struct into a raw 32-bit IEEE-754 word.
pub fn f32_to_u32(f: float32::F32) -> u32 {
    float32::flatten(f)
}

// Return true if the raw 32-bit IEEE-754 value is NaN.
pub fn fp32_is_nan(raw: u32) -> bool {
    (raw[23:31] == u8:0xFF) && (raw[0:23] != u23:0)
}

// Return true if the raw 32-bit IEEE-754 value is +Inf or -Inf.
pub fn fp32_is_inf(raw: u32) -> bool {
    (raw[23:31] == u8:0xFF) && (raw[0:23] == u23:0)
}

// Return true if the raw 32-bit IEEE-754 value is +0.0 or -0.0.
pub fn fp32_is_zero(raw: u32) -> bool {
    raw[0:31] == u31:0
}

// Flush IEEE-754 FP32 denormals to signed zero (FTZ/DAZ).
pub fn fp32_ftz(raw: u32) -> u32 {
    if raw[23:31] == u8:0 { raw & u32:0x80000000 } else { raw }
}

// Canonicalize FP32 result: NaN -> 0x7FC00000, denormal -> signed zero.
pub fn fp32_canon(raw: u32) -> u32 {
    if fp32_is_nan(raw) { u32:0x7FC00000 } else { fp32_ftz(raw) }
}

// Compute the absolute value of a raw 32-bit IEEE-754 float.
pub fn fp32_abs(raw: u32) -> u32 {
    raw & u32:0x7FFFFFFF
}

// Negate a raw 32-bit IEEE-754 float by flipping its sign bit.
pub fn fp32_neg(raw: u32) -> u32 {
    raw ^ u32:0x80000000
}

//
// FP16 <-> FP32 Conversions (am_fp_h2f, am_fp_f2h)
//

// Convert IEEE-754 FP16 to FP32; denormals are normalized if denorm=true, else flushed to 0.
pub fn fp_h2f(denorm: bool, h: u16) -> u32 {
    let sign = h[15:16];
    let exp = h[10:15];
    let frac = h[0:10];
    if exp == u5:0x1F {
        if frac != u10:0 {
            u32:0x7FC00000
        } else {
            (sign as u32) << u32:31 | u32:0x7F800000
        }
    } else if exp == u5:0 {
        if !denorm || frac == u10:0 {
            (sign as u32) << u32:31
        } else {
            // Count leading zeros in 10-bit frac
            let lz = clz(frac as u10) as u8;
            let shifted = (frac << (lz + u8:1)[0:4]) as u10;
            let ed = u8:112 - lz;
            ((sign as u32) << u32:31) | ((ed as u32) << u32:23) | ((shifted as u32) << u32:13)
        }
    } else {
        let e = (exp as u8) + u8:112;
        ((sign as u32) << u32:31) | ((e as u32) << u32:23) | ((frac as u32) << u32:13)
    }
}

// Convert IEEE-754 FP32 to FP16 using round-to-nearest-even (overflow -> Inf, NaN -> 0x7E00).
pub fn fp_f2h(f: u32) -> u16 {
    let sign = f[31:32];
    let exp = f[23:31];
    let frac = f[0:23];
    if exp == u8:0xFF {
        if frac != u23:0 {
            u16:0x7E00
        } else {
            ((sign as u16) << u16:15) | u16:0x7C00
        }
    } else if exp >= u8:113 {
        let m = u24:0x800000 | (frac as u24);
        let round_up = f[12:13] && (f[0:12] != u12:0 || f[13:14]);
        let q = (m[13:24] as u12) + (if round_up { u12:1 } else { u12:0 });
        let ex = exp - (if q[11:12] { u8:111 } else { u8:112 });
        if ex >= u8:31 || exp > u8:142 {
            ((sign as u16) << u16:15) | u16:0x7C00
        } else {
            let mant = if q[10:12] != u2:1 { u10:0 } else { q[0:10] };
            ((sign as u16) << u16:15) | ((ex[0:5] as u16) << u16:10) | (mant as u16)
        }
    } else if exp <= u8:101 {
        (sign as u16) << u16:15
    } else {
        // Half denormal: 102 <= exp <= 112
        let m = u24:0x800000 | (frac as u24);
        let sh = u5:30 - (exp[0:5]);
        let sh1 = sh - u5:1;
        let ds = m >> sh;
        let g = ((m >> sh1) & u24:1) != u24:0;
        let mask = (u24:1 << sh1) - u24:1;
        let st = (m & mask) != u24:0;
        let dr = (ds[0:15]) + (if g && (st || ds[0:1]) { u15:1 } else { u15:0 });
        ((sign as u16) << u16:15) | (dr as u16)
    }
}

//
// FP32 Arithmetic (Add, Mul, FMA, Compare, Min/Max, Clamp)
//

// Compute IEEE-754 FP32 addition (a + b) with FTZ/DAZ and canonical NaN.
pub fn fp32_add(a: u32, b: u32) -> u32 {
    fp32_canon(f32_to_u32(float32::add(u32_to_f32(fp32_ftz(a)), u32_to_f32(fp32_ftz(b)))))
}

// Compute IEEE-754 FP32 subtraction (a - b) with FTZ/DAZ and canonical NaN.
pub fn fp32_sub(a: u32, b: u32) -> u32 {
    fp32_canon(f32_to_u32(float32::sub(u32_to_f32(fp32_ftz(a)), u32_to_f32(fp32_ftz(b)))))
}

// Compute IEEE-754 FP32 multiplication (a * b) with FTZ/DAZ and canonical NaN.
pub fn fp32_mul(a: u32, b: u32) -> u32 {
    fp32_canon(f32_to_u32(float32::mul(u32_to_f32(fp32_ftz(a)), u32_to_f32(fp32_ftz(b)))))
}

// Compute IEEE-754 FP32 fused multiply-add (a * b + c) with FTZ/DAZ and canonical NaN.
pub fn fp32_fma(a: u32, b: u32, c: u32) -> u32 {
    fp32_canon(f32_to_u32(float32::fma(u32_to_f32(fp32_ftz(a)), u32_to_f32(fp32_ftz(b)), u32_to_f32(fp32_ftz(c)))))
}

// Return true if FP32 a < b.
pub fn fp32_lt(a: u32, b: u32) -> bool {
    float32::lt_2(u32_to_f32(fp32_ftz(a)), u32_to_f32(fp32_ftz(b)))
}

// Return true if FP32 a == b.
pub fn fp32_eq(a: u32, b: u32) -> bool {
    float32::eq_2(u32_to_f32(fp32_ftz(a)), u32_to_f32(fp32_ftz(b)))
}

// Return true if FP32 a <= b.
pub fn fp32_le(a: u32, b: u32) -> bool {
    float32::lte_2(u32_to_f32(fp32_ftz(a)), u32_to_f32(fp32_ftz(b)))
}

// Return true if FP32 a > b.
pub fn fp32_gt(a: u32, b: u32) -> bool {
    float32::gt_2(u32_to_f32(fp32_ftz(a)), u32_to_f32(fp32_ftz(b)))
}

// Return the minimum of two FP32 values (-0.0 < +0.0, both NaN -> 0x7FC00000).
pub fn fp32_min(a: u32, b: u32) -> u32 {
    let af = fp32_ftz(a);
    let bf = fp32_ftz(b);
    let a_nan = fp32_is_nan(af);
    let b_nan = fp32_is_nan(bf);
    if a_nan && b_nan { u32:0x7FC00000 }
    else if a_nan { bf }
    else if b_nan { af }
    else if fp32_is_zero(af) && fp32_is_zero(bf) {
        if af[31:32] || bf[31:32] { u32:0x80000000 } else { u32:0x00000000 }
    }
    else if fp32_lt(af, bf) { af }
    else { bf }
}

// Return the maximum of two FP32 values (-0.0 < +0.0, both NaN -> 0x7FC00000).
pub fn fp32_max(a: u32, b: u32) -> u32 {
    let af = fp32_ftz(a);
    let bf = fp32_ftz(b);
    let a_nan = fp32_is_nan(af);
    let b_nan = fp32_is_nan(bf);
    if a_nan && b_nan { u32:0x7FC00000 }
    else if a_nan { bf }
    else if b_nan { af }
    else if fp32_is_zero(af) && fp32_is_zero(bf) {
        if !af[31:32] || !bf[31:32] { u32:0x00000000 } else { u32:0x80000000 }
    }
    else if fp32_gt(af, bf) { af }
    else { bf }
}

// Clamp an FP32 value to [0.0, 1.0]; returns 0.0 for NaN.
pub fn fp32_clamp01(a: u32) -> u32 {
    let zero = u32:0x00000000;
    let one = u32:0x3F800000;
    if fp32_is_nan(a) { zero }
    else { fp32_min(fp32_max(a, zero), one) }
}

//
// Integer / UNORM8 <-> FP32 Conversions
//

// Convert an FP32 value to signed 32-bit integer.
pub fn fp32_to_s32(a: u32) -> s32 {
    float32::to_int32(u32_to_f32(a))
}

// Convert a signed 32-bit integer to FP32.
pub fn s32_to_fp32(v: s32) -> u32 {
    f32_to_u32(float32::from_int32(v))
}

// Convert an FP32 value to unsigned 32-bit integer.
pub fn fp32_to_u32(a: u32) -> u32 {
    float32::to_uint32(u32_to_f32(a))
}

// Convert an unsigned 32-bit integer to FP32.
pub fn u32_to_fp32(v: u32) -> u32 {
    f32_to_u32(float32::from_uint32(v))
}

// Compute floor(a) in FP32 (denormals-are-zero, canonical NaN).
pub fn fp32_floor(a: u32) -> u32 {
    fp32_canon(f32_to_u32(float32::floor_daz(u32_to_f32(fp32_ftz(a)))))
}

// Compute ceil(a) in FP32 (denormals-are-zero, canonical NaN).
pub fn fp32_ceil(a: u32) -> u32 {
    fp32_canon(f32_to_u32(float32::ceil_daz(u32_to_f32(fp32_ftz(a)))))
}

// Compute fast reciprocal square root (1 / sqrt(a)) in FP32 (canonical NaN).
pub fn fp32_rsqrt(a: u32) -> u32 {
    fp32_canon(f32_to_u32(float32::fast_rsqrt(u32_to_f32(fp32_ftz(a)))))
}

// Convert FP32 in [0.0, 1.0] to 8-bit UNORM with clamping and rounding.
pub fn fp32_to_unorm8(f: u32) -> u8 {
    let clamped = fp32_clamp01(f);
    // Multiply by 255.0f (0x437F0000) and round to nearest
    let scaled = fp32_mul(clamped, u32:0x437F0000);
    let rounded = fp32_add(scaled, u32:0x3F000000);
    let iv = fp32_to_s32(rounded);
    if iv <= s32:0 { u8:0 }
    else if iv >= s32:255 { u8:255 }
    else { iv as u8 }
}

// Convert an 8-bit UNORM integer [0, 255] to FP32 in [0.0, 1.0].
pub fn unorm8_to_fp32(v: u8) -> u32 {
    if v == u8:0 {
        u32:0x00000000
    } else if v == u8:255 {
        u32:0x3F800000
    } else {
        // v * (1.0 / 255.0 = 0x3B808081)
        fp32_mul(s32_to_fp32(v as s32), u32:0x3B808081)
    }
}

//
// Bitwise / Integer Arithmetic Helpers (am_popcount, am_msb)
//

// Count the number of set bits in a 32-bit word.
pub fn popcount32(x: u32) -> u6 {
    std::popcount(x) as u6
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_fp_h2f() {
    // +1.0: 0x3C00 -> 0x3F800000
    assert_eq(fp_h2f(false, u16:0x3C00), u32:0x3F800000);
    assert_eq(fp_h2f(true, u16:0x3C00), u32:0x3F800000);
    // -2.0: 0xC000 -> 0xC0000000
    assert_eq(fp_h2f(false, u16:0xC000), u32:0xC0000000);
    // +0.0 / -0.0
    assert_eq(fp_h2f(true, u16:0x0000), u32:0x00000000);
    assert_eq(fp_h2f(true, u16:0x8000), u32:0x80000000);
    // +Inf / NaN
    assert_eq(fp_h2f(false, u16:0x7C00), u32:0x7F800000);
    assert_eq(fp_h2f(false, u16:0x7E00), u32:0x7FC00000);
    // Denormal: 0x0001 (2^-24) -> flushed when denorm=false, 0x33800000 when denorm=true
    assert_eq(fp_h2f(false, u16:0x0001), u32:0x00000000);
    assert_eq(fp_h2f(true, u16:0x0001), u32:0x33800000);
}

#[test]
fn test_fp_f2h() {
    // 1.0 -> 0x3C00
    assert_eq(fp_f2h(u32:0x3F800000), u16:0x3C00);
    // -2.0 -> 0xC000
    assert_eq(fp_f2h(u32:0xC0000000), u16:0xC000);
    // 0.0 -> 0x0000
    assert_eq(fp_f2h(u32:0x00000000), u16:0x0000);
    // NaN -> 0x7E00
    assert_eq(fp_f2h(u32:0x7FC00000), u16:0x7E00);
    // Inf -> 0x7C00
    assert_eq(fp_f2h(u32:0x7F800000), u16:0x7C00);
    // Overflow (65536.0 = 0x47800000) -> 0x7C00
    assert_eq(fp_f2h(u32:0x47800000), u16:0x7C00);
    // Smallest half denormal (2^-24 = 0x33800000) -> 0x0001
    assert_eq(fp_f2h(u32:0x33800000), u16:0x0001);
}

#[test]
fn test_fp32_ops() {
    // 1.5 + 2.5 = 4.0
    assert_eq(fp32_add(u32:0x3FC00000, u32:0x40200000), u32:0x40800000);
    // 3.0 * 4.0 = 12.0
    assert_eq(fp32_mul(u32:0x40400000, u32:0x40800000), u32:0x41400000);
    // fma(2.0, 3.0, 1.0) = 7.0
    assert_eq(fp32_fma(u32:0x40000000, u32:0x40400000, u32:0x3F800000), u32:0x40E00000);
    // clamp01
    assert_eq(fp32_clamp01(u32:0xBF800000), u32:0x00000000);
    assert_eq(fp32_clamp01(u32:0x40000000), u32:0x3F800000);
    assert_eq(fp32_clamp01(u32:0x3F000000), u32:0x3F000000);
    assert_eq(fp32_clamp01(u32:0x80000000), u32:0x00000000);
    assert_eq(fp32_clamp01(u32:0x7FC00000), u32:0x00000000);
    // min/max -0.0 vs +0.0 and NaN canonicalization (§12.7)
    assert_eq(fp32_min(u32:0x80000000, u32:0x00000000), u32:0x80000000);
    assert_eq(fp32_min(u32:0x00000000, u32:0x80000000), u32:0x80000000);
    assert_eq(fp32_max(u32:0x00000000, u32:0x80000000), u32:0x00000000);
    assert_eq(fp32_max(u32:0x80000000, u32:0x00000000), u32:0x00000000);
    assert_eq(fp32_min(u32:0x7F800001, u32:0xFFFFFFFF), u32:0x7FC00000);
    assert_eq(fp32_max(u32:0x7F800001, u32:0xFFFFFFFF), u32:0x7FC00000);
    assert_eq(fp32_min(u32:0x7F800001, u32:0x3F800000), u32:0x3F800000);
    // Denormal FTZ/DAZ
    assert_eq(fp32_add(u32:0x00000001, u32:0x3F800000), u32:0x3F800000);
    assert_eq(fp32_mul(u32:0x00000001, u32:0x40000000), u32:0x00000000);
    assert_eq(fp32_fma(u32:0x00000001, u32:0x40000000, u32:0x3F800000), u32:0x3F800000);
}

#[test]
fn test_unorm8_conv() {
    assert_eq(fp32_to_unorm8(u32:0x00000000), u8:0);
    assert_eq(fp32_to_unorm8(u32:0x3F800000), u8:255);
    assert_eq(fp32_to_unorm8(u32:0x3F000000), u8:128);
    assert_eq(unorm8_to_fp32(u8:0), u32:0x00000000);
    assert_eq(unorm8_to_fp32(u8:255), u32:0x3F800000);
}

#[test]
fn test_popcount32() {
    assert_eq(popcount32(u32:0), u6:0);
    assert_eq(popcount32(u32:0xFFFFFFFF), u6:32);
    assert_eq(popcount32(u32:0xA5A5A5A5), u6:16);
}
