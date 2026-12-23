// ATG1 (Lumiere GPU) — Format Conversion Pure Functions
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

// ============================================================================
// Constants
// ============================================================================

// Authoritative GhciFormat IDs (ghci-1.1.md §8.5.1)
pub const FMT_R8_UNORM: u8 = u8:0x10;              // 8-bit UNORM R (1B)
pub const FMT_R8G8_UNORM: u8 = u8:0x18;            // 16-bit UNORM RG (2B)
pub const FMT_R8G8B8A8_UNORM: u8 = u8:0x20;        // 32-bit UNORM RGBA (4B)
pub const FMT_R8G8B8A8_SRGB: u8 = u8:0x24;         // 32-bit sRGB RGBA (4B)
pub const FMT_B8G8R8A8_UNORM: u8 = u8:0x28;        // 32-bit UNORM BGRA (4B)
pub const FMT_B8G8R8A8_SRGB: u8 = u8:0x2C;         // 32-bit sRGB BGRA (4B)
pub const FMT_R16G16B16A16_FLOAT: u8 = u8:0x44;    // 64-bit FP16 RGBA (8B)
pub const FMT_R32G32B32A32_FLOAT: u8 = u8:0x6C;    // 128-bit FP32 RGBA (16B)
pub const FMT_D24_UNORM_S8_UINT: u8 = u8:0x74;     // 24-bit depth + 8-bit stencil (4B)

// ============================================================================
// Structs
// ============================================================================

// Unpacked 4-channel 8-bit pixel
pub struct Rgba8 {
  r: u8,                                           // Red channel
  g: u8,                                           // Green channel
  b: u8,                                           // Blue channel
  a: u8,                                           // Alpha channel
}

// Unpacked Depth24 + Stencil8 value
pub struct Depth24S8 {
  depth: u24,                                      // 24-bit UNORM depth
  stencil: u8,                                     // 8-bit stencil
}

// ============================================================================
// Functions
// ============================================================================

// Returns log2(bytes per pixel) for 1/2/4/8/16-byte formats (0..4)
pub fn fmt_bpp_log2(fmt: u8) -> u3 {
  match fmt {
    FMT_R8_UNORM => u3:0,
    FMT_R8G8_UNORM => u3:1,
    FMT_R16G16B16A16_FLOAT => u3:3,
    FMT_R32G32B32A32_FLOAT => u3:4,
    _ => u3:2,
  }
}

// Unpacks 8/16/32-bit pixel word into Rgba8 with spec channel expansion (ghci-1.1.md:3098)
pub fn unpack_rgba8(fmt: u8, word: u32) -> Rgba8 {
  let c0 = word[0+:u8];
  let c1 = word[8+:u8];
  let c2 = word[16+:u8];
  let c3 = word[24+:u8];
  match fmt {
    FMT_R8_UNORM => Rgba8 { r: c0, g: u8:0, b: u8:0, a: u8:255 },
    FMT_R8G8_UNORM => Rgba8 { r: c0, g: c1, b: u8:0, a: u8:255 },
    FMT_B8G8R8A8_UNORM => Rgba8 { r: c2, g: c1, b: c0, a: c3 },
    FMT_B8G8R8A8_SRGB => Rgba8 { r: c2, g: c1, b: c0, a: c3 },
    _ => Rgba8 { r: c0, g: c1, b: c2, a: c3 },
  }
}

// Packs Rgba8 into 32-bit pixel word (swapping R/B for BGRA8 formats)
pub fn pack_rgba8(fmt: u8, px: Rgba8) -> u32 {
  let is_bgra = (fmt == FMT_B8G8R8A8_UNORM) || (fmt == FMT_B8G8R8A8_SRGB);
  if is_bgra {
    (px.a as u32) << 24 | (px.r as u32) << 16 | (px.g as u32) << 8 | (px.b as u32)
  } else {
    (px.a as u32) << 24 | (px.b as u32) << 16 | (px.g as u32) << 8 | (px.r as u32)
  }
}

// Unpacks D24_UNORM_S8_UINT 32-bit word (depth in [23:0], stencil in [31:24])
pub fn unpack_d24s8(word: u32) -> Depth24S8 {
  Depth24S8 { depth: word[0+:u24], stencil: word[24+:u8] }
}

// Packs Depth24S8 into 32-bit word
pub fn pack_d24s8(ds: Depth24S8) -> u32 {
  (ds.stencil as u32) << 24 | (ds.depth as u32)
}

// Shift-add 3-bit multiply-round helper: (rem * slope + 4) >> 3 (0 umul)
fn pwl3_interp(rem: u3, slope: u16) -> u16 {
  let p0 = if rem[0+:u1] == u1:1 { slope } else { u16:0 };
  let p1 = if rem[1+:u1] == u1:1 { slope << 1 } else { u16:0 };
  let p2 = if rem[2+:u1] == u1:1 { slope << 2 } else { u16:0 };
  (p0 + p1 + p2 + u16:4) >> 3
}

// IEC 61966-2-1 32-segment sRGB8 -> linear8 (0 umul, monotonic, <=1 LSB)
pub fn srgb8_to_linear8(v: u8) -> u8 {
  if v == u8:255 {
    u8:255
  } else {
    let seg = v[3+:u5];
    let rem = v[0+:u3];
    let (base, slope) = match seg {
      u5:0 => (u16:0, u16:1),    u5:1 => (u16:1, u16:0),
      u5:2 => (u16:1, u16:1),    u5:3 => (u16:2, u16:2),
      u5:4 => (u16:4, u16:1),    u5:5 => (u16:5, u16:3),
      u5:6 => (u16:8, u16:2),    u5:7 => (u16:10, u16:3),
      u5:8 => (u16:13, u16:4),   u5:9 => (u16:17, u16:3),
      u5:10 => (u16:20, u16:5),  u5:11 => (u16:25, u16:5),
      u5:12 => (u16:30, u16:5),  u5:13 => (u16:35, u16:6),
      u5:14 => (u16:41, u16:7),  u5:15 => (u16:48, u16:7),
      u5:16 => (u16:55, u16:8),  u5:17 => (u16:63, u16:8),
      u5:18 => (u16:71, u16:9),  u5:19 => (u16:80, u16:10),
      u5:20 => (u16:90, u16:10), u5:21 => (u16:100, u16:11),
      u5:22 => (u16:111, u16:11),u5:23 => (u16:122, u16:12),
      u5:24 => (u16:134, u16:13),u5:25 => (u16:147, u16:14),
      u5:26 => (u16:161, u16:14),u5:27 => (u16:175, u16:15),
      u5:28 => (u16:190, u16:16),u5:29 => (u16:206, u16:16),
      u5:30 => (u16:222, u16:17),_ => (u16:239, u16:18),
    };
    let sum = base + pwl3_interp(rem, slope);
    if sum > u16:255 { u8:255 } else { sum as u8 }
  }
}

// IEC 61966-2-1 linear8 -> sRGB8 (0 umul, monotonic, |err| <= 1 across all 0..255)
pub fn linear8_to_srgb8(v: u8) -> u8 {
  if v < u8:16 {
    match v[0+:u4] {
      u4:0 => u8:0,   u4:1 => u8:13,  u4:2 => u8:22,  u4:3 => u8:28,
      u4:4 => u8:34,  u4:5 => u8:38,  u4:6 => u8:42,  u4:7 => u8:46,
      u4:8 => u8:50,  u4:9 => u8:53,  u4:10 => u8:56, u4:11 => u8:59,
      u4:12 => u8:61, u4:13 => u8:64, u4:14 => u8:66, _ => u8:69,
    }
  } else {
    let seg = v[3+:u5];
    let rem = v[0+:u3];
    let (base, slope) = match seg {
      u5:2 => (u16:71, u16:15),  u5:3 => (u16:86, u16:13),
      u5:4 => (u16:99, u16:11),  u5:5 => (u16:110, u16:10),
      u5:6 => (u16:120, u16:9),  u5:7 => (u16:129, u16:8),
      u5:8 => (u16:137, u16:8),  u5:9 => (u16:145, u16:7),
      u5:10 => (u16:152, u16:7), u5:11 => (u16:159, u16:6),
      u5:12 => (u16:165, u16:6), u5:13 => (u16:171, u16:6),
      u5:14 => (u16:177, u16:5), u5:15 => (u16:182, u16:6),
      u5:16 => (u16:188, u16:5), u5:17 => (u16:193, u16:5),
      u5:18 => (u16:198, u16:5), u5:19 => (u16:203, u16:5),
      u5:20 => (u16:208, u16:4), u5:21 => (u16:212, u16:4),
      u5:22 => (u16:216, u16:5), u5:23 => (u16:221, u16:4),
      u5:24 => (u16:225, u16:4), u5:25 => (u16:229, u16:4),
      u5:26 => (u16:233, u16:4), u5:27 => (u16:237, u16:4),
      u5:28 => (u16:241, u16:4), u5:29 => (u16:245, u16:3),
      u5:30 => (u16:248, u16:4), _ => (u16:252, u16:3),
    };
    let sum = base + pwl3_interp(rem, slope);
    if sum > u16:255 { u8:255 } else { sum as u8 }
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_fmt_ids_and_unpack() {
  assert_eq(FMT_R8_UNORM, u8:0x10);
  assert_eq(FMT_R8G8_UNORM, u8:0x18);
  assert_eq(FMT_R8G8B8A8_UNORM, u8:0x20);
  assert_eq(FMT_R8G8B8A8_SRGB, u8:0x24);
  assert_eq(FMT_B8G8R8A8_UNORM, u8:0x28);
  assert_eq(FMT_B8G8R8A8_SRGB, u8:0x2C);
  assert_eq(FMT_D24_UNORM_S8_UINT, u8:0x74);

  let w = u32:0xAA112233;
  assert_eq(unpack_rgba8(FMT_R8_UNORM, w), Rgba8 { r: u8:0x33, g: u8:0, b: u8:0, a: u8:255 });
  assert_eq(unpack_rgba8(FMT_R8G8_UNORM, w), Rgba8 { r: u8:0x33, g: u8:0x22, b: u8:0, a: u8:255 });
  let rgba = unpack_rgba8(FMT_R8G8B8A8_UNORM, w);
  assert_eq(pack_rgba8(FMT_R8G8B8A8_UNORM, rgba), w);
  let bgra = unpack_rgba8(FMT_B8G8R8A8_SRGB, w);
  assert_eq(bgra, Rgba8 { r: u8:0x11, g: u8:0x22, b: u8:0x33, a: u8:0xAA });
  assert_eq(pack_rgba8(FMT_B8G8R8A8_SRGB, bgra), w);
}

#[test]
fn test_fmt_d24s8_srgb_monotonic_and_accuracy() {
  let ds = unpack_d24s8(u32:0x5A_123456);
  assert_eq(ds.depth, u24:0x123456);
  assert_eq(ds.stencil, u8:0x5A);
  assert_eq(pack_d24s8(ds), u32:0x5A_123456);
  assert_eq(fmt_bpp_log2(FMT_R8_UNORM), u3:0);
  assert_eq(fmt_bpp_log2(FMT_R8G8_UNORM), u3:1);
  assert_eq(fmt_bpp_log2(FMT_R8G8B8A8_UNORM), u3:2);
  assert_eq(fmt_bpp_log2(FMT_R16G16B16A16_FLOAT), u3:3);
  assert_eq(fmt_bpp_log2(FMT_R32G32B32A32_FLOAT), u3:4);

  // Exact IEC 61966-2-1 checkpoints
  assert_eq(srgb8_to_linear8(u8:0), u8:0);
  assert_eq(srgb8_to_linear8(u8:128), u8:55);
  assert_eq(srgb8_to_linear8(u8:192), u8:134);
  assert_eq(srgb8_to_linear8(u8:240), u8:222);
  assert_eq(srgb8_to_linear8(u8:254), u8:253);
  assert_eq(srgb8_to_linear8(u8:255), u8:255);
  assert_eq(linear8_to_srgb8(u8:0), u8:0);
  assert_eq(linear8_to_srgb8(u8:4), u8:34);
  assert_eq(linear8_to_srgb8(u8:16), u8:71);
  assert_eq(linear8_to_srgb8(u8:255), u8:255);

  let (ok_s2l, ok_l2s) = for (i, (m1, m2)): (u32, (bool, bool)) in u32:0..u32:255 {
    let a = i as u8;
    let b = (i + u32:1) as u8;
    (m1 && (srgb8_to_linear8(a) <= srgb8_to_linear8(b)),
     m2 && (linear8_to_srgb8(a) <= linear8_to_srgb8(b)))
  }((true, true));
  assert_eq(ok_s2l, true);
  assert_eq(ok_l2s, true);
}
