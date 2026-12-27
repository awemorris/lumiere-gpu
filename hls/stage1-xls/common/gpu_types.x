// ATG1 (Lumiere GPU) — XCKU5P Common Types, Configs & Protocols
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import std;

// ============================================================================
// Constants
// ============================================================================

// XCKU5P locked build configuration (hls/stage0-spec/project_manifest.yaml)
pub const CFG_TARGET_ASIC: u1 = u1:0;              // FPGA target
pub const CFG_USE_NOC_FABRIC: u1 = u1:0;           // atg_mc_ring (not 2D Fat-Tree)
pub const CFG_NSU: u32 = u32:1;                    // 1 Shader Unit
pub const CFG_HAS_VF: u1 = u1:1;                   // Vertex Fetcher enabled
pub const CFG_HAS_RX: u1 = u1:1;                   // Rasterizer enabled
pub const CFG_HAS_TU: u1 = u1:1;                   // Texture Unit enabled
pub const CFG_HAS_ROP: u1 = u1:1;                  // Render Output enabled
pub const CFG_HAS_DISP: u1 = u1:1;                 // Display Controller enabled
pub const CFG_HAS_BLT: u1 = u1:1;                  // 2D Blitter enabled (user locked)
pub const CFG_HAS_SA: u1 = u1:0;                   // Systolic Array omitted
pub const CFG_HAS_CPU: u1 = u1:1;                  // RV32IM CP firmware unconditional
pub const CFG_HAS_JTAG: u1 = u1:1;                 // JTAG register master enabled
pub const CFG_GHCI_MINOR: u1 = u1:0;               // GHCI 1.0 caps (trimmed XCKU5P)
pub const CFG_VK13_PROFILE: u1 = u1:0;             // Vulkan 1.3 profile disabled

pub const CFG_GPU_VA_BITS: u32 = u32:30;           // 30-bit GPU VA
pub const CFG_HOST_PA_BITS: u32 = u32:40;          // 40-bit Host PA
pub const CFG_LINE_BYTES: u32 = u32:64;            // 64B cache/AMB line
pub const CFG_LINE_SHIFT: u32 = u32:6;             // log2(64)
pub const CFG_DATA_W: u32 = u32:512;               // 512-bit AXI4 master
pub const CFG_S_ID_W: u32 = u32:4;                 // Host AXI ID width
pub const CFG_S_LEN_W: u32 = u32:8;                // Host AXI LEN width (AXI4)
pub const CFG_BOARD_LOCAL_DRAM: u1 = u1:1;         // Local DDR4 attached
pub const CFG_CP_AUTONOMOUS_MMU: u1 = u1:0;        // CAP_MMU=0
pub const CFG_MC_ENABLE_PROT: u1 = u1:0;           // CAP_PROT=0
pub const CFG_MC_L2_CACHE_KB: u32 = u32:0;         // HAS_L2=0
pub const CFG_MC_L2_WAYS: u32 = u32:2;             // L2 ways (unused when HAS_L2=0)

// Local DDR4 & Host aperture (XCKU5P)
pub const LOCAL_BASE: u40 = u40:0x00_8000_0000;    // 1 GiB DDR4 base
pub const LOCAL_BYTES: u40 = u40:0x00_4000_0000;   // 1 GiB DDR4 size
pub const LOCAL_END: u40 = u40:0x00_C000_0000;     // 1 GiB DDR4 exclusive end
pub const WINDOW_BYTES: u40 = u40:0x00_0400_0000;  // 64 MiB BAR2 window
pub const HOST_LIMIT: u40 = u40:0x00_8000_0000;    // Host memory below 2 GiB

// Unit-level configuration (gfx-fpga-xcku5p.mk as of commit 2b80f4f5 + atg_xcku5p_top.v overrides)
pub const CFG_SU_NPHYS: u32 = u32:4;               // 4 SIMD lanes
pub const CFG_SU_NWARPS: u32 = u32:2;              // 2 warp slots
pub const CFG_SU_NREGS: u32 = u32:32;              // 32 GPRs/thread
pub const CFG_SU_LDS_KB: u32 = u32:1;              // 1 KiB LDS
pub const CFG_SU_VARY_WORDS: u32 = u32:64;         // 64 varying words
pub const CFG_SU_ENABLE_FP16: u1 = u1:0;           // Packed FP16x2 disabled
pub const CFG_SU_ENABLE_SUBGROUP: u1 = u1:0;       // Subgroup shfl/vote disabled
pub const CFG_SU_ENABLE_SFU: u1 = u1:1;            // Hardware SFU enabled
pub const CFG_SU_ENABLE_MESH: u1 = u1:0;           // Mesh shaders disabled
pub const CFG_RX_ENABLE_MSAA: u1 = u1:0;           // MSAA disabled
pub const CFG_RX_MSAA_SAMPLES: u32 = u32:1;        // 1 sample/pixel
pub const CFG_RX_ENABLE_EARLY_Z: u1 = u1:0;        // Hi-Z disabled
pub const CFG_RX_COARSE_SCAN: u1 = u1:0;           // Coarse scan disabled
pub const CFG_RX_ENABLE_CPOLY: u1 = u1:0;          // Guard-band bypass
pub const CFG_TU_NEAREST_ONLY: u1 = u1:1;          // Nearest-only filter
pub const CFG_TU_ONE_TAP: u1 = u1:1;               // 1-tap TU
pub const CFG_TU_L1_BANKS: u32 = u32:4;            // 4 L1$ banks
pub const CFG_TU_L1_CACHE_KB: u32 = u32:2;         // 2 KiB L1$
pub const CFG_TU_ENABLE_FFILT: u1 = u1:0;          // FP32 filter disabled
pub const CFG_FMT_ENABLE_SRGB: u1 = u1:1;          // sRGB formats enabled
pub const CFG_FMT_ENABLE_DEPTH24_S8: u1 = u1:1;    // D24S8 enabled
pub const CFG_ROP_STENCIL: u1 = u1:1;              // Stencil enabled
pub const CFG_ROP_MRT_COUNT: u32 = u32:1;          // 1 MRT
pub const CFG_BLT_ENABLE_SCALE: u1 = u1:0;         // BLT scale disabled
pub const CFG_BLT_ENABLE_BLEND: u1 = u1:0;         // BLT blend disabled
pub const CFG_BLT_ENABLE_TILE: u1 = u1:0;          // BLT tile disabled
pub const CFG_VF_CACHE_LINES: u32 = u32:2;         // 2 VF cache lines
pub const CFG_DC_FIXED_VGA: u1 = u1:1;             // 640x480@60 fixed mode
pub const CFG_DC_VGA_PCLK_KHZ: u32 = u32:25000;    // 25 MHz pixel clock
pub const CFG_DC_HAS_CURSOR: u1 = u1:0;            // Hardware cursor disabled
pub const CFG_DC_HAS_I2C: u1 = u1:0;               // I2C disabled
pub const CFG_DC_FIFO_LOG2: u32 = u32:11;          // 2048-entry pixel FIFO

// AMB Client IDs (NSU=1, HAS_BLT=1, HAS_CPU=1, HAS_DISP=1, HAS_SA=0)
pub const CLIENT_CP: u4 = u4:0;                    // Command Processor
pub const CLIENT_BLT: u4 = u4:1;                   // 2D Blitter
pub const CLIENT_CPU: u4 = u4:2;                   // RV32IM Firmware CPU
pub const CLIENT_VF: u4 = u4:3;                    // Vertex Fetcher
pub const CLIENT_TU: u4 = u4:4;                    // Texture Unit
pub const CLIENT_ROP: u4 = u4:5;                   // Render Output
pub const CLIENT_ATOM: u4 = u4:6;                  // RMW Atomic Unit
pub const CLIENT_SU_D: u4 = u4:7;                  // SU L1 D$
pub const CLIENT_SU_I: u4 = u4:8;                  // SU I$/Const
pub const CLIENT_DC: u4 = u4:9;                    // Display Controller (ROOT_CLIENT)

// GHCI Fault Kinds (ghci-1.1.md §3.5 & §12.6)
pub const FAULT_NONE: u4 = u4:0;                   // No fault
pub const FAULT_INVALID_OP: u4 = u4:1;             // Illegal opcode / SU ISA fault (§12.6)
pub const FAULT_KICK_ABSENT: u4 = u4:2;            // Disabled unit kick
pub const FAULT_BAD_REG: u4 = u4:3;                // Bad register / packet length
pub const FAULT_WDT_TIMEOUT: u4 = u4:4;            // Watchdog timeout
pub const FAULT_AXI_ERROR: u4 = u4:5;              // External bus/AXI error
pub const FAULT_PROT_FAULT: u4 = u4:6;             // Physical protection fault
pub const FAULT_LOCKED_REG: u4 = u4:7;             // Locked register write
pub const FAULT_PAGE_FAULT: u4 = u4:9;             // MMU page fault
pub const FAULT_PERM_FAULT: u4 = u4:10;            // MMU permission violation

// ============================================================================
// Structs
// ============================================================================

// Lumiere AMBA Bus Request (620 bits, Class E valid/ready)
pub struct AmbReq {
  write: u1,                                       // 1=write, 0=read
  line: u34,                                       // PA[39:6] 64B line address
  be: u64,                                         // 64-byte write strobe
  wdata: bits[512],                                // 512-bit write data
  tag: u8,                                         // 8-bit transaction tag
  nocache: u1,                                     // 1=bypass cache
}

// Lumiere AMBA Bus Response (523 bits, wrapped by hw_fifo+credits in Stage 2)
pub struct AmbRsp {
  write: u1,                                       // 1=write ack, 0=read data
  tag: u8,                                         // Matching request tag
  rdata: bits[512],                                // 512-bit read data
  error: u1,                                       // 1=AXI/aperture error
  nocache: u1,                                     // Echoed nocache flag
}

// CP -> Unit STATE/Reset Pipe Broadcast
pub struct StatePipe {
  we: u1,                                          // State write enable
  idx: u10,                                        // 0..511 units, 512..767 TU VS
  wdata: u32,                                      // 32-bit state word
  ctrl: u8,                                        // Control bits
  core_rst_n: u1,                                  // Active-low software reset
}

// CP -> VF Draw Kick
pub struct DrawKick {
  index_count: u32,                                // Vertex/index count
  instance_count: u32,                             // Instance count
  first_index: u32,                                // First index/vertex
  vertex_offset: s32,                              // Signed base vertex offset
  first_instance: u32,                             // First instance ID
  indexed: u1,                                     // 1=indexed draw
  topology: u4,                                    // Primitive topology
}

// CP -> SU Compute Dispatch Kick
pub struct CsKick {
  base_x: u32,                                     // Base workgroup X
  base_y: u32,                                     // Base workgroup Y
  base_z: u32,                                     // Base workgroup Z
  count_x: u32,                                    // Workgroup count X
  count_y: u32,                                    // Workgroup count Y
  count_z: u32,                                    // Workgroup count Z
  wg_size_x: u10,                                  // Local workgroup X
  wg_size_y: u10,                                  // Local workgroup Y
  wg_size_z: u10,                                  // Local workgroup Z
  pc: u32,                                         // Shader entry PC
}

// CP -> BLT 2D Blit Kick (protocols.md)
pub struct BltKick {
  op: u3,                                          // 0=FILL, 1=COPY
  dst_addr: u32,                                   // Destination byte address
  src_addr: u32,                                   // Source byte address
  dst_pitch: u16,                                  // Destination row pitch
  src_pitch: u16,                                  // Source row pitch
  width: u16,                                      // Width in pixels
  height: u16,                                     // Height in pixels
  color: bits[128],                                // Fill color (up to 16B)
  fmt: u8,                                         // GHCI format ID
}

// VF -> RX Primitive Command
pub struct PrimCmd {
  vtx0: u8,                                        // PT index 0
  vtx1: u8,                                        // PT index 1
  vtx2: u8,                                        // PT index 2
  kind: u2,                                        // 0=point, 1=line, 2=trig
  last: u1,                                        // Last primitive in draw
}

// RX -> ROP Sequence Allocation
pub struct OrdAlloc {
  seq: u16,                                        // 16-bit quad sequence
  draw_id: u8,                                     // Draw ID
}

// SU -> ROP Fragment Quad Export (protocols.md)
pub struct FragExport {
  x: u16,                                          // Quad X (top-left)
  y: u16,                                          // Quad Y (top-left)
  mask: u4,                                        // 4-pixel valid mask
  color: bits[128],                                // 4x RGBA8 or 1x RGBA32F
  depth: u32,                                      // Exported/interpolated depth
  seq: u16,                                        // Order sequence number
  front: u1,                                       // Front-facing flag
  aux: bits[167],                                  // Aux payload (layer[11:0] in [166:155])
}

// SU -> TU Texture Request (protocols.md)
pub struct TexReq {
  warp: u2,                                        // Requesting warp slot
  mask: u32,                                       // Active 32-lane mask
  set_id: u3,                                      // Descriptor set 0..7
  idx: u13,                                        // Descriptor index
  vs: u1,                                          // 1=vertex stage slot
  u: u32[4],                                       // U coordinates (4 lanes)
  v: u32[4],                                       // V coordinates (4 lanes)
  lod: u32[4],                                     // LOD (4 lanes)
  op: u4,                                          // Texture op (texl/texf/texsz)
}

// TU -> SU Texture Response
pub struct TexRsp {
  warp: u2,                                        // Target warp slot
  rgba: bits[128][4],                              // 4x RGBA32F texels
  fault: u1,                                       // 1=invalid/OOB image size
}

// ============================================================================
// Functions
// ============================================================================

// Returns true if 40-bit PA falls inside XCKU5P local DDR4 [0x8000_0000, 0xC000_0000)
pub fn is_local_pa(pa: u40) -> bool {
  pa >= LOCAL_BASE && pa < LOCAL_END
}

// Converts a 32-bit flat GPU address to 40-bit PA (ghci-1.1.md:813 max(VA_BITS, 32))
pub fn va32_to_pa40(va: u32) -> u40 {
  va as u40
}

// Converts a 40-bit PA to 34-bit 64B line address
pub fn pa40_to_line34(pa: u40) -> u34 {
  pa[6+:u34]
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_address_helpers_and_fault_codes() {
  assert_eq(is_local_pa(u40:0x00_7FFF_FFFF), false);
  assert_eq(is_local_pa(u40:0x00_8000_0000), true);
  assert_eq(is_local_pa(u40:0x00_BFFF_FFC0), true);
  assert_eq(is_local_pa(u40:0x00_C000_0000), false);
  // DDR4 base 0x8000_0000 must not be truncated
  assert_eq(va32_to_pa40(u32:0x8000_0040), u40:0x00_8000_0040);
  assert_eq(is_local_pa(va32_to_pa40(u32:0x8000_0040)), true);
  assert_eq(pa40_to_line34(u40:0x00_8000_0040), u34:0x00_2000_001);
  // GHCI §3.5 fault codes
  assert_eq(FAULT_INVALID_OP, u4:1);
  assert_eq(FAULT_KICK_ABSENT, u4:2);
  assert_eq(FAULT_BAD_REG, u4:3);
  assert_eq(FAULT_AXI_ERROR, u4:5);
  assert_eq(FAULT_LOCKED_REG, u4:7);
}
