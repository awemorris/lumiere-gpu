// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Common Types, Constants, Configuration Catalog, and GHCI 1.1 / ATG1 Definitions

// ============================================================================
// Constants
// ============================================================================

//
// GHCI 1.1 Packet Header & Ring Command Opcodes (ghci-1.1.md §7.1, §7.2)
//

pub const GHCI_CMD_NOP: u8 = u8:0x00;                           // No-operation (1 dw)
pub const GHCI_CMD_VM_MAP: u8 = u8:0x10;                        // Map VA range to PA (16 dw)
pub const GHCI_CMD_VM_UNMAP: u8 = u8:0x11;                      // Unmap VA range (12 dw)
pub const GHCI_CMD_SESSION_OPEN: u8 = u8:0x12;                  // Open GPU session (6 dw)
pub const GHCI_CMD_SESSION_CLOSE: u8 = u8:0x13;                 // Close GPU session (2 dw)
pub const GHCI_CMD_BIND_SESSION: u8 = u8:0x14;                  // Bind active session (2 dw)
pub const GHCI_CMD_QUERY_CAPS: u8 = u8:0x15;                    // Query capability block v1/v2 (5 dw)
pub const GHCI_CMD_FAULT_LOG_SETUP: u8 = u8:0x16;               // Configure fault log ring (7 dw)
pub const GHCI_CMD_VM_QUERY_PT_MEM: u8 = u8:0x17;               // Query PT memory usage (5 dw)
pub const GHCI_CMD_MMU_ENABLE: u8 = u8:0x18;                    // Enable/disable HW MMU (6 dw)

pub const GHCI_CMD_BIND_PIPELINE: u8 = u8:0x20;                 // Bind graphics/compute PSO (3 dw)
pub const GHCI_CMD_BIND_VERTEX_BUFFERS: u8 = u8:0x21;           // Bind vertex buffers (var dw)
pub const GHCI_CMD_BIND_INDEX_BUFFER: u8 = u8:0x22;             // Bind index buffer (4 dw)
pub const GHCI_CMD_BIND_DESCRIPTOR_TABLE: u8 = u8:0x23;         // Bind descriptor table (4 dw)
pub const GHCI_CMD_SET_VIEWPORT: u8 = u8:0x24;                  // Set 1..16 viewports (1+6N dw)
pub const GHCI_CMD_SET_SCISSOR: u8 = u8:0x25;                   // Set 1..16 scissors (1+4N dw)
pub const GHCI_CMD_SET_DYNAMIC_STATE: u8 = u8:0x26;             // Set dynamic state (6 dw)
pub const GHCI_CMD_DRAW: u8 = u8:0x27;                          // Non-indexed draw (5 dw)
pub const GHCI_CMD_DRAW_INDEXED: u8 = u8:0x28;                  // Indexed draw (6 dw)
pub const GHCI_CMD_DRAW_INDIRECT: u8 = u8:0x29;                 // Indirect draw (7 or 8 dw)
pub const GHCI_CMD_DRAW_MESH_TASKS: u8 = u8:0x2A;               // Mesh shader dispatch (4 dw)
pub const GHCI_CMD_BEGIN_RENDER_PASS: u8 = u8:0x2B;             // Begin render pass (10 dw)
pub const GHCI_CMD_END_RENDER_PASS: u8 = u8:0x2C;               // End render pass (1 dw)
pub const GHCI_CMD_LOAD_CONST: u8 = u8:0x2D;                    // Load shader constants (var dw)
pub const GHCI_CMD_DISPATCH_INDIRECT: u8 = u8:0x2E;             // Indirect compute dispatch (6 dw)
pub const GHCI_CMD_DISPATCH_BASE: u8 = u8:0x2F;                 // Compute dispatch with base offset (7 dw)

pub const GHCI_CMD_DISPATCH: u8 = u8:0x30;                      // Compute dispatch (4 dw, base=0)
pub const GHCI_CMD_BARRIER: u8 = u8:0x31;                       // Synchronization barrier (4 dw)
pub const GHCI_CMD_EXECUTE_COMMANDS: u8 = u8:0x32;              // Execute secondary cmd buf (4 dw)
pub const GHCI_CMD_FENCE: u8 = u8:0x33;                         // Write 64-bit fence (6 dw)
pub const GHCI_CMD_WAIT_FENCE: u8 = u8:0x34;                    // Wait 64-bit fence (5 dw)
pub const GHCI_CMD_WRITE_TIMESTAMP: u8 = u8:0x35;               // Write 64-bit timestamp (4 dw)
pub const GHCI_CMD_BEGIN_QUERY: u8 = u8:0x36;                   // Begin occlusion/perf query (4 dw)
pub const GHCI_CMD_END_QUERY: u8 = u8:0x37;                     // End occlusion/perf query (4 dw)
pub const GHCI_CMD_BARRIER2: u8 = u8:0x38;                      // Synchronization2 64-bit barrier (10 dw)
pub const GHCI_CMD_WRITE_MEM: u8 = u8:0x3C;                     // Write inline dwords to GPU VA (5 dw)

pub const GHCI_CMD_COPY_BUFFER: u8 = u8:0x40;                   // 1D buffer copy (8 dw)
pub const GHCI_CMD_COPY_IMAGE: u8 = u8:0x41;                    // 2D/3D image copy (11 dw)
pub const GHCI_CMD_BLIT: u8 = u8:0x42;                          // 2D scaled/filtered blit (12 dw)
pub const GHCI_CMD_FILL_BUFFER: u8 = u8:0x43;                   // Fill buffer with 32-bit pattern (5 dw)
pub const GHCI_CMD_RESOLVE_IMAGE: u8 = u8:0x44;                 // MSAA resolve image (11 dw)
pub const GHCI_CMD_COPY_BUFFER_TO_IMAGE: u8 = u8:0x45;          // Copy buffer to image (10 dw)
pub const GHCI_CMD_COPY_IMAGE_TO_BUFFER: u8 = u8:0x46;          // Copy image to buffer (10 dw)

pub const GHCI_CMD_DISP_SET: u8 = u8:0x50;                      // Display scanout configuration (6 dw)
pub const GHCI_CMD_FLIP: u8 = u8:0x51;                          // Display buffer flip (10 dw)
pub const GHCI_CMD_DISP_SET_MODE: u8 = u8:0x52;                 // Display mode set (8 dw)
pub const GHCI_CMD_DISP_QUERY_STATE: u8 = u8:0x53;              // Display query state (9 dw)
pub const GHCI_CMD_DISP_SET_CURSOR: u8 = u8:0x54;               // Display hardware cursor (4 dw)
pub const GHCI_CMD_DISP_QUERY_MODES: u8 = u8:0x55;              // Display query supported modes (9 dw)
pub const GHCI_CMD_DISP_EVENT_SETUP: u8 = u8:0x56;              // Display event setup (7 dw)
pub const GHCI_CMD_DISP_I2C_XFER: u8 = u8:0x57;                 // Display EDID/DDC I2C transfer (10 dw)

//
// GHCI BAR0 Control-Path MMIO Register Offsets (ghci-1.1.md §3.1, §4)
//

pub const GHCI_REG_MAGIC: u17 = u17:0x00000;                    // GHCI_MAGIC ("GHCI" = 0x47484349)
pub const GHCI_REG_VERSION: u17 = u17:0x00004;                  // GHCI_VERSION (0x00010001)
pub const GHCI_REG_BOOT_CAPS: u17 = u17:0x00008;                // BOOT_CAPS early capability bits
pub const GHCI_REG_STATUS: u17 = u17:0x00010;                   // STATUS register
pub const GHCI_REG_CTRL: u17 = u17:0x00014;                     // CTRL register (ENABLE, HALT, RESET)
pub const GHCI_REG_FAULT_INFO: u17 = u17:0x00018;               // FAULT_INFO (RW1C)
pub const GHCI_REG_FAULT_ADDR_LO: u17 = u17:0x0001C;            // FAULT_ADDR_LO
pub const GHCI_REG_FAULT_ADDR_HI: u17 = u17:0x00020;            // FAULT_ADDR_HI
pub const GHCI_REG_RING_BASE_LO: u17 = u17:0x00024;             // Primary ring base VA/PA [31:0]
pub const GHCI_REG_RING_BASE_HI: u17 = u17:0x00028;             // Primary ring base VA/PA [63:32]
pub const GHCI_REG_RING_SIZE: u17 = u17:0x0002C;                // Primary ring size in bytes (pow2)
pub const GHCI_REG_RING_WPTR: u17 = u17:0x00030;                // Primary ring write doorbell (dword index, RW)
pub const GHCI_REG_RING_RPTR: u17 = u17:0x00034;                // Primary ring read pointer (dword index, RO)
pub const GHCI_REG_IRQ_STATUS: u17 = u17:0x00038;               // IRQ_STATUS (RW1C)
pub const GHCI_REG_IRQ_ENABLE: u17 = u17:0x0003C;               // IRQ_ENABLE mask
pub const GHCI_REG_WDT_CYCLES: u17 = u17:0x00048;               // Watchdog timeout cycles (IDLE/RUNNING)
pub const GHCI_REG_SESSION_ACTIVE: u17 = u17:0x00058;           // SESSION_ACTIVE[15:0]
pub const GHCI_REG_FAULT_SESSION: u17 = u17:0x0005C;            // FAULT_SESSION[15:0]
pub const GHCI_REG_MEM_WIN_BASE: u17 = u17:0x00100;             // MEM Window base (0x100..0x13F)
pub const GHCI_REG_BOOT_DISP_BASE: u17 = u17:0x00140;           // BOOT_DISP Window base (0x140..0x15F)
pub const GHCI_CPFW_CTRL: u17 = u17:0x00170;                    // CPFW Window control reg (0x170..0x17F)
pub const GHCI_CPFW_STATUS: u17 = u17:0x00174;                  // CPFW Window status reg
pub const GHCI_CPFW_VERSION: u17 = u17:0x00178;                 // CPFW Window version reg
pub const GHCI_REG_PROT_CAPS: u17 = u17:0x001D0;                // PROT Window PROT_CAPS
pub const GHCI_REG_PROT_TABLE_BYTES: u17 = u17:0x001D4;         // PROT Window PROT_TABLE_BYTES
pub const GHCI_REG_PROT_TABLE_LO: u17 = u17:0x001D8;            // PROT Window PROT_TABLE_LO (bit 0 ENABLE)
pub const GHCI_REG_PROT_TABLE_HI: u17 = u17:0x001DC;            // PROT Window PROT_TABLE_HI
pub const GHCI_STATE_BASE: u17 = u17:0x01000;                   // Internal STATE[0..767] bank base

//
// GHCI 1.1 Format Type Constants & Format IDs (ghci-1.1.md §8.5.1, atg_fmt_info.vh)
//

pub const ATG_FMT_UNORM: u3 = u3:0;                             // Unsigned normalized [0, 1]
pub const ATG_FMT_SNORM: u3 = u3:1;                             // Signed normalized [-1, 1]
pub const ATG_FMT_UINT: u3 = u3:2;                              // Unsigned integer
pub const ATG_FMT_SINT: u3 = u3:3;                              // Signed integer
pub const ATG_FMT_SFLOAT: u3 = u3:4;                            // Signed IEEE-754 float
pub const ATG_FMT_SRGB: u3 = u3:5;                              // sRGB nonlinear UNORM
pub const ATG_FMT_UFLOAT: u3 = u3:6;                            // Unsigned float (B10G11R11)
pub const ATG_FMT_E5: u3 = u3:7;                                // Shared exponent (E5B9G9R9)

pub const GHCI_FMT_NONE: u8 = u8:0x00;                          // Undefined / disabled format
pub const GHCI_FMT_B4G4R4A4_UNORM_P16: u8 = u8:0x01;            // 16-bit B4G4R4A4 UNORM
pub const GHCI_FMT_R5G6B5_UNORM_P16: u8 = u8:0x02;              // 16-bit R5G6B5 UNORM
pub const GHCI_FMT_A1R5G5B5_UNORM_P16: u8 = u8:0x03;            // 16-bit A1R5G5B5 UNORM
pub const GHCI_FMT_A2B10G10R10_UNORM_P32: u8 = u8:0x04;         // 32-bit A2B10G10R10 UNORM
pub const GHCI_FMT_A2B10G10R10_UINT_P32: u8 = u8:0x05;          // 32-bit A2B10G10R10 UINT
pub const GHCI_FMT_B10G11R11_UFLOAT_P32: u8 = u8:0x06;          // 32-bit B10G11R11 UFLOAT
pub const GHCI_FMT_E5B9G9R9_UFLOAT_P32: u8 = u8:0x07;          // 32-bit E5B9G9R9 UFLOAT
pub const GHCI_FMT_R8_UNORM: u8 = u8:0x10;                      // 8-bit R8 UNORM
pub const GHCI_FMT_R8_SNORM: u8 = u8:0x11;                      // 8-bit R8 SNORM
pub const GHCI_FMT_R8_UINT: u8 = u8:0x12;                       // 8-bit R8 UINT
pub const GHCI_FMT_R8_SINT: u8 = u8:0x13;                       // 8-bit R8 SINT
pub const GHCI_FMT_R8G8_UNORM: u8 = u8:0x18;                    // 16-bit R8G8 UNORM
pub const GHCI_FMT_R8G8_SNORM: u8 = u8:0x19;                    // 16-bit R8G8 SNORM
pub const GHCI_FMT_R8G8_UINT: u8 = u8:0x1A;                     // 16-bit R8G8 UINT
pub const GHCI_FMT_R8G8_SINT: u8 = u8:0x1B;                     // 16-bit R8G8 SINT
pub const GHCI_FMT_R8G8B8A8_UNORM: u8 = u8:0x20;                // 32-bit R8G8B8A8 UNORM
pub const GHCI_FMT_R8G8B8A8_SNORM: u8 = u8:0x21;                // 32-bit R8G8B8A8 SNORM
pub const GHCI_FMT_R8G8B8A8_UINT: u8 = u8:0x22;                 // 32-bit R8G8B8A8 UINT
pub const GHCI_FMT_R8G8B8A8_SINT: u8 = u8:0x23;                 // 32-bit R8G8B8A8 SINT
pub const GHCI_FMT_R8G8B8A8_SRGB: u8 = u8:0x24;                 // 32-bit R8G8B8A8 sRGB
pub const GHCI_FMT_B8G8R8A8_UNORM: u8 = u8:0x28;                // 32-bit B8G8R8A8 UNORM
pub const GHCI_FMT_B8G8R8A8_SRGB: u8 = u8:0x2C;                 // 32-bit B8G8R8A8 sRGB
pub const GHCI_FMT_R16_UNORM: u8 = u8:0x30;                     // 16-bit R16 UNORM
pub const GHCI_FMT_R16_SNORM: u8 = u8:0x31;                     // 16-bit R16 SNORM
pub const GHCI_FMT_R16_UINT: u8 = u8:0x32;                      // 16-bit R16 UINT
pub const GHCI_FMT_R16_SINT: u8 = u8:0x33;                      // 16-bit R16 SINT
pub const GHCI_FMT_R16_SFLOAT: u8 = u8:0x34;                    // 16-bit R16 SFLOAT
pub const GHCI_FMT_R16G16_UNORM: u8 = u8:0x38;                  // 32-bit R16G16 UNORM
pub const GHCI_FMT_R16G16_SNORM: u8 = u8:0x39;                  // 32-bit R16G16 SNORM
pub const GHCI_FMT_R16G16_UINT: u8 = u8:0x3A;                   // 32-bit R16G16 UINT
pub const GHCI_FMT_R16G16_SINT: u8 = u8:0x3B;                   // 32-bit R16G16 SINT
pub const GHCI_FMT_R16G16_SFLOAT: u8 = u8:0x3C;                 // 32-bit R16G16 SFLOAT
pub const GHCI_FMT_R16G16B16A16_UNORM: u8 = u8:0x40;            // 64-bit R16G16B16A16 UNORM
pub const GHCI_FMT_R16G16B16A16_SNORM: u8 = u8:0x41;            // 64-bit R16G16B16A16 SNORM
pub const GHCI_FMT_R16G16B16A16_UINT: u8 = u8:0x42;             // 64-bit R16G16B16A16 UINT
pub const GHCI_FMT_R16G16B16A16_SINT: u8 = u8:0x43;             // 64-bit R16G16B16A16 SINT
pub const GHCI_FMT_R16G16B16A16_SFLOAT: u8 = u8:0x44;           // 64-bit R16G16B16A16 SFLOAT
pub const GHCI_FMT_R32_UINT: u8 = u8:0x52;                      // 32-bit R32 UINT
pub const GHCI_FMT_R32_SINT: u8 = u8:0x53;                      // 32-bit R32 SINT
pub const GHCI_FMT_R32_SFLOAT: u8 = u8:0x54;                    // 32-bit R32 SFLOAT
pub const GHCI_FMT_R32G32_UINT: u8 = u8:0x5A;                   // 64-bit R32G32 UINT
pub const GHCI_FMT_R32G32_SINT: u8 = u8:0x5B;                   // 64-bit R32G32 SINT
pub const GHCI_FMT_R32G32_SFLOAT: u8 = u8:0x5C;                 // 64-bit R32G32 SFLOAT
pub const GHCI_FMT_R32G32B32_UINT: u8 = u8:0x62;                // 96-bit R32G32B32 UINT (VB only)
pub const GHCI_FMT_R32G32B32_SINT: u8 = u8:0x63;                // 96-bit R32G32B32 SINT (VB only)
pub const GHCI_FMT_R32G32B32_SFLOAT: u8 = u8:0x64;              // 96-bit R32G32B32 SFLOAT (VB only)
pub const GHCI_FMT_R32G32B32A32_UINT: u8 = u8:0x6A;             // 128-bit R32G32B32A32 UINT
pub const GHCI_FMT_R32G32B32A32_SINT: u8 = u8:0x6B;             // 128-bit R32G32B32A32 SINT
pub const GHCI_FMT_R32G32B32A32_SFLOAT: u8 = u8:0x6C;           // 128-bit R32G32B32A32 SFLOAT
pub const GHCI_FMT_D16_UNORM: u8 = u8:0x70;                     // 16-bit D16 UNORM depth
pub const GHCI_FMT_X8D24_UNORM_P32: u8 = u8:0x71;               // 32-bit X8D24 UNORM depth
pub const GHCI_FMT_D32_SFLOAT: u8 = u8:0x72;                    // 32-bit D32 SFLOAT depth
pub const GHCI_FMT_S8_UINT: u8 = u8:0x73;                       // 8-bit S8 UINT stencil
pub const GHCI_FMT_D24_UNORM_S8_UINT: u8 = u8:0x74;             // 32-bit D24 UNORM + S8 UINT
pub const GHCI_FMT_D32_SFLOAT_S8_UINT: u8 = u8:0x75;            // 64-bit D32 SFLOAT + S8 UINT
pub const GHCI_FMT_BC1_RGB_UNORM_BLK: u8 = u8:0x80;             // BC1 RGB UNORM 4x4 (8B)
pub const GHCI_FMT_BC1_RGB_SRGB_BLK: u8 = u8:0x81;              // BC1 RGB sRGB 4x4 (8B)
pub const GHCI_FMT_BC1_RGBA_UNORM_BLK: u8 = u8:0x82;            // BC1 RGBA UNORM 4x4 (8B)
pub const GHCI_FMT_BC1_RGBA_SRGB_BLK: u8 = u8:0x83;             // BC1 RGBA sRGB 4x4 (8B)
pub const GHCI_FMT_BC2_UNORM_BLK: u8 = u8:0x84;                 // BC2 UNORM 4x4 (16B)
pub const GHCI_FMT_BC2_SRGB_BLK: u8 = u8:0x85;                  // BC2 sRGB 4x4 (16B)
pub const GHCI_FMT_BC3_UNORM_BLK: u8 = u8:0x86;                 // BC3 UNORM 4x4 (16B)
pub const GHCI_FMT_BC3_SRGB_BLK: u8 = u8:0x87;                  // BC3 sRGB 4x4 (16B)
pub const GHCI_FMT_BC4_UNORM_BLK: u8 = u8:0x88;                 // BC4 UNORM 4x4 (8B)
pub const GHCI_FMT_BC4_SNORM_BLK: u8 = u8:0x89;                 // BC4 SNORM 4x4 (8B)
pub const GHCI_FMT_BC5_UNORM_BLK: u8 = u8:0x8A;                 // BC5 UNORM 4x4 (16B)
pub const GHCI_FMT_BC5_SNORM_BLK: u8 = u8:0x8B;                 // BC5 SNORM 4x4 (16B)
pub const GHCI_FMT_BC6H_UFLOAT_BLK: u8 = u8:0x8C;               // BC6H UFLOAT 4x4 (16B)
pub const GHCI_FMT_BC6H_SFLOAT_BLK: u8 = u8:0x8D;               // BC6H SFLOAT 4x4 (16B)
pub const GHCI_FMT_BC7_UNORM_BLK: u8 = u8:0x8E;                 // BC7 UNORM 4x4 (16B)
pub const GHCI_FMT_BC7_SRGB_BLK: u8 = u8:0x8F;                  // BC7 sRGB 4x4 (16B)
pub const GHCI_FMT_ETC2_R8G8B8_UNORM_BLK: u8 = u8:0x90;         // ETC2 RGB8 UNORM 4x4 (8B)
pub const GHCI_FMT_ETC2_R8G8B8_SRGB_BLK: u8 = u8:0x91;          // ETC2 RGB8 sRGB 4x4 (8B)
pub const GHCI_FMT_ETC2_R8G8B8A1_UNORM_BLK: u8 = u8:0x92;       // ETC2 RGB8A1 UNORM 4x4 (8B)
pub const GHCI_FMT_ETC2_R8G8B8A1_SRGB_BLK: u8 = u8:0x93;        // ETC2 RGB8A1 sRGB 4x4 (8B)
pub const GHCI_FMT_ETC2_R8G8B8A8_UNORM_BLK: u8 = u8:0x94;       // ETC2 RGBA8 UNORM 4x4 (16B)
pub const GHCI_FMT_ETC2_R8G8B8A8_SRGB_BLK: u8 = u8:0x95;        // ETC2 RGBA8 sRGB 4x4 (16B)
pub const GHCI_FMT_EAC_R11_UNORM_BLK: u8 = u8:0x96;             // EAC R11 UNORM 4x4 (8B)
pub const GHCI_FMT_EAC_R11_SNORM_BLK: u8 = u8:0x97;             // EAC R11 SNORM 4x4 (8B)
pub const GHCI_FMT_EAC_R11G11_UNORM_BLK: u8 = u8:0x98;          // EAC RG11 UNORM 4x4 (16B)
pub const GHCI_FMT_EAC_R11G11_SNORM_BLK: u8 = u8:0x99;          // EAC RG11 SNORM 4x4 (16B)
pub const GHCI_FMT_ASTC_4X4_UNORM_BLK: u8 = u8:0xA0;            // ASTC 4x4 UNORM (16B)
pub const GHCI_FMT_ASTC_4X4_SRGB_BLK: u8 = u8:0xA1;             // ASTC 4x4 sRGB (16B)
pub const GHCI_FMT_ASTC_5X4_UNORM_BLK: u8 = u8:0xA2;            // ASTC 5x4 UNORM (16B)
pub const GHCI_FMT_ASTC_5X4_SRGB_BLK: u8 = u8:0xA3;             // ASTC 5x4 sRGB (16B)
pub const GHCI_FMT_ASTC_5X5_UNORM_BLK: u8 = u8:0xA4;            // ASTC 5x5 UNORM (16B)
pub const GHCI_FMT_ASTC_5X5_SRGB_BLK: u8 = u8:0xA5;             // ASTC 5x5 sRGB (16B)
pub const GHCI_FMT_ASTC_6X5_UNORM_BLK: u8 = u8:0xA6;            // ASTC 6x5 UNORM (16B)
pub const GHCI_FMT_ASTC_6X5_SRGB_BLK: u8 = u8:0xA7;             // ASTC 6x5 sRGB (16B)
pub const GHCI_FMT_ASTC_6X6_UNORM_BLK: u8 = u8:0xA8;            // ASTC 6x6 UNORM (16B)
pub const GHCI_FMT_ASTC_6X6_SRGB_BLK: u8 = u8:0xA9;             // ASTC 6x6 sRGB (16B)
pub const GHCI_FMT_ASTC_8X5_UNORM_BLK: u8 = u8:0xAA;            // ASTC 8x5 UNORM (16B)
pub const GHCI_FMT_ASTC_8X5_SRGB_BLK: u8 = u8:0xAB;             // ASTC 8x5 sRGB (16B)
pub const GHCI_FMT_ASTC_8X6_UNORM_BLK: u8 = u8:0xAC;            // ASTC 8x6 UNORM (16B)
pub const GHCI_FMT_ASTC_8X6_SRGB_BLK: u8 = u8:0xAD;             // ASTC 8x6 sRGB (16B)
pub const GHCI_FMT_ASTC_8X8_UNORM_BLK: u8 = u8:0xAE;            // ASTC 8x8 UNORM (16B)
pub const GHCI_FMT_ASTC_8X8_SRGB_BLK: u8 = u8:0xAF;             // ASTC 8x8 sRGB (16B)
pub const GHCI_FMT_ASTC_10X5_UNORM_BLK: u8 = u8:0xB0;           // ASTC 10x5 UNORM (16B)
pub const GHCI_FMT_ASTC_10X5_SRGB_BLK: u8 = u8:0xB1;            // ASTC 10x5 sRGB (16B)
pub const GHCI_FMT_ASTC_10X6_UNORM_BLK: u8 = u8:0xB2;           // ASTC 10x6 UNORM (16B)
pub const GHCI_FMT_ASTC_10X6_SRGB_BLK: u8 = u8:0xB3;            // ASTC 10x6 sRGB (16B)
pub const GHCI_FMT_ASTC_10X8_UNORM_BLK: u8 = u8:0xB4;           // ASTC 10x8 UNORM (16B)
pub const GHCI_FMT_ASTC_10X8_SRGB_BLK: u8 = u8:0xB5;            // ASTC 10x8 sRGB (16B)
pub const GHCI_FMT_ASTC_10X10_UNORM_BLK: u8 = u8:0xB6;          // ASTC 10x10 UNORM (16B)
pub const GHCI_FMT_ASTC_10X10_SRGB_BLK: u8 = u8:0xB7;           // ASTC 10x10 sRGB (16B)
pub const GHCI_FMT_ASTC_12X10_UNORM_BLK: u8 = u8:0xB8;          // ASTC 12x10 UNORM (16B)
pub const GHCI_FMT_ASTC_12X10_SRGB_BLK: u8 = u8:0xB9;           // ASTC 12x10 sRGB (16B)
pub const GHCI_FMT_ASTC_12X12_UNORM_BLK: u8 = u8:0xBA;          // ASTC 12x12 UNORM (16B)
pub const GHCI_FMT_ASTC_12X12_SRGB_BLK: u8 = u8:0xBB;           // ASTC 12x12 sRGB (16B)
pub const GHCI_FMT_ASTC_4X4_SFLOAT_BLK: u8 = u8:0xC0;           // ASTC 4x4 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_5X4_SFLOAT_BLK: u8 = u8:0xC1;           // ASTC 5x4 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_5X5_SFLOAT_BLK: u8 = u8:0xC2;           // ASTC 5x5 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_6X5_SFLOAT_BLK: u8 = u8:0xC3;           // ASTC 6x5 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_6X6_SFLOAT_BLK: u8 = u8:0xC4;           // ASTC 6x6 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_8X5_SFLOAT_BLK: u8 = u8:0xC5;           // ASTC 8x5 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_8X6_SFLOAT_BLK: u8 = u8:0xC6;           // ASTC 8x6 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_8X8_SFLOAT_BLK: u8 = u8:0xC7;           // ASTC 8x8 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_10X5_SFLOAT_BLK: u8 = u8:0xC8;          // ASTC 10x5 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_10X6_SFLOAT_BLK: u8 = u8:0xC9;          // ASTC 10x6 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_10X8_SFLOAT_BLK: u8 = u8:0xCA;          // ASTC 10x8 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_10X10_SFLOAT_BLK: u8 = u8:0xCB;         // ASTC 10x10 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_12X10_SFLOAT_BLK: u8 = u8:0xCC;         // ASTC 12x10 HDR SFLOAT (16B)
pub const GHCI_FMT_ASTC_12X12_SFLOAT_BLK: u8 = u8:0xCD;         // ASTC 12x12 HDR SFLOAT (16B)
pub const GHCI_FMT_G8B8G8R8_422_UNORM: u8 = u8:0xD0;            // 1-plane 4:2:2 Y'CbCr (G0,B,G1,R)
pub const GHCI_FMT_B8G8R8G8_422_UNORM: u8 = u8:0xD1;            // 1-plane 4:2:2 Y'CbCr (B,G0,R,G1)
pub const GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM: u8 = u8:0xD2;     // 3-plane 4:2:0 Y'CbCr
pub const GHCI_FMT_G8_B8R8_2PLANE_420_UNORM: u8 = u8:0xD3;      // 2-plane NV12 4:2:0 Y'CbCr
pub const GHCI_FMT_G8_B8_R8_3PLANE_422_UNORM: u8 = u8:0xD4;     // 3-plane 4:2:2 Y'CbCr
pub const GHCI_FMT_G8_B8R8_2PLANE_422_UNORM: u8 = u8:0xD5;      // 2-plane NV16 4:2:2 Y'CbCr
pub const GHCI_FMT_INVALID: u8 = u8:0xFF;                       // Invalid format sentinel

//
// Depth Compare Operators (atg_depth.vh, VkCompareOp)
//

pub const CMP_NEVER: u3 = u3:0;                                 // Always fail
pub const CMP_LESS: u3 = u3:1;                                  // Pass if a < b
pub const CMP_EQUAL: u3 = u3:2;                                 // Pass if a == b
pub const CMP_LESS_OR_EQUAL: u3 = u3:3;                         // Pass if a <= b
pub const CMP_GREATER: u3 = u3:4;                               // Pass if a > b
pub const CMP_NOT_EQUAL: u3 = u3:5;                             // Pass if a != b
pub const CMP_GREATER_OR_EQUAL: u3 = u3:6;                      // Pass if a >= b
pub const CMP_ALWAYS: u3 = u3:7;                                // Always pass

//
// GSI-1 Shader ISA Constants (gsi1_isa.h)
//

pub const GSI1_STAGE_VERTEX: u2 = u2:0;                         // Vertex shader stage
pub const GSI1_STAGE_FRAGMENT: u2 = u2:1;                       // Fragment shader stage
pub const GSI1_STAGE_COMPUTE: u2 = u2:2;                        // Compute shader stage

//
// ATG1 §2.1 Platform, Top-Level & Address Space Parameters
//

pub const CFG_TARGET_ASIC: bool = false;                        // false=fpga, true=asic
pub const CFG_USE_NOC_FABRIC: bool = false;                     // 1=2D Fat-Tree NoC, 0=tree/ring
pub const CFG_NSU: u8 = u8:4;                                   // Shader Units (1..128)
pub const CFG_HAS_VF: bool = true;                              // Vertex Fetcher present
pub const CFG_HAS_RX: bool = true;                              // Rasterizer present
pub const CFG_HAS_TU: bool = true;                              // Texture Unit present
pub const CFG_HAS_ROP: bool = true;                             // Render Output Backend present
pub const CFG_HAS_DISP: bool = true;                            // Internal Display Controller present
pub const CFG_HAS_BLT: bool = true;                             // Hardware 2D/Resolve Blitter present
pub const CFG_NUM_DC: u8 = u8:1;                                // Number of Display Controllers (1..7)
pub const CFG_EXT_CLIENT: bool = false;                         // External MC client (mutually excl w/ DISP)
pub const CFG_HAS_JTAG: bool = false;                           // JTAG second register master
pub const CFG_GPU_VA_BITS: u8 = u8:40;                          // GPU VA width (30,32,36,40; >32 for BDA)
pub const CFG_DWORD_ADDR_BITS: u8 = CFG_GPU_VA_BITS - u8:2;     // Dword address width
pub const CFG_LINE_ADDR_BITS: u8 = CFG_GPU_VA_BITS - u8:6;      // 64B line address width
pub const CFG_VPN_BITS: u8 = CFG_GPU_VA_BITS - u8:12;           // Virtual page number bits (VA - 12)
pub const CFG_HOST_PA_BITS: u8 = u8:40;                         // Host PA width (40,44,48)
pub const CFG_PPN_BITS: u8 = CFG_HOST_PA_BITS - u8:12;          // Physical page number bits (PA - 12)
pub const CFG_LINE_BYTES: u8 = u8:32;                           // AMB cache-line width in bytes (32 or 64)
pub const CFG_LINE_SHIFT: u8 = u8:5;                            // log2(CFG_LINE_BYTES) (5 or 6)
pub const CFG_DATA_W: u16 = u16:64;                             // External AXI4 master data width (64 or 512)
pub const CFG_S_ID_W: u8 = u8:12;                               // Host AXI slave ID width (4..12)
pub const CFG_S_LEN_W: u8 = u8:4;                               // Host AXI slave AxLEN width (4 or 8)
pub const CFG_BOARD_LOCAL_DRAM: bool = false;                   // Board local VRAM aperture enable
pub const CFG_LOCAL_BASE: u64 = u64:0x0000_0000;                // Local VRAM base physical address
pub const CFG_LOCAL_BYTES: u64 = u64:0x1000_0000;               // Local VRAM size (256 MiB sim default)
pub const CFG_WINDOW_BYTES: u64 = u64:0x0400_0000;              // BAR2 aperture size (64 MiB)
pub const CFG_HOST_LIMIT: u64 = u64:0x8000_0000;                // Host memory limit

//
// ATG1 §2.2 Shader Unit (SU) Parameters
//

pub const CFG_SU_NPHYS: u8 = u8:8;                              // Physical SIMD lanes per SU (4,8,16,32)
pub const CFG_SU_GRP_W: u8 = u8:2;                              // log2(32 / CFG_SU_NPHYS)
pub const CFG_SU_NWARPS: u8 = u8:4;                             // Resident warp slots per SU (2,4,8)
pub const CFG_SU_NREGS: u8 = u8:64;                             // GPRs per thread (32 or 64)
pub const CFG_ENABLE_FP16: bool = true;                         // Packed FP16x2 arithmetic
pub const CFG_ENABLE_SUBGROUP: bool = true;                     // Optional shfl/vote/ballot
pub const CFG_ENABLE_SFU: bool = true;                          // Hardware SFU (mandatory for GHCI)
pub const CFG_SU_LDS_KB: u8 = u8:16;                            // LDS KB per SU (>= 16 for VK13)
pub const CFG_SU_ENABLE_SA: bool = false;                       // Systolic Array (0 in v1)
pub const CFG_SU_ENABLE_MESH: bool = false;                     // VK_EXT_mesh_shader
pub const CFG_SU_SKIP_EMPTY: bool = true;                       // Empty-lane skip
pub const CFG_SU_VARY_WORDS: u8 = u8:64;                        // Varying words (>= 64 for CORE1)
pub const CFG_SU_SB_ENTRIES: u8 = u8:4;                         // Scoreboard entries (4 or 8)
pub const CFG_SU_FRAG_RESERVE: u8 = u8:1;                       // Reserved fragment warp slots (1 or 2)

//
// ATG1 §2.3 Rasterizer, Texture Unit, ROP, Formats & Blitter Parameters
//

pub const CFG_ENABLE_MSAA: bool = true;                         // MSAA enable
pub const CFG_MSAA_SAMPLES: u8 = u8:4;                          // MSAA sample count (1,2,4)
pub const CFG_ENABLE_EARLY_Z: bool = true;                      // Hierarchical Hi-Z RAM
pub const CFG_COARSE_SCAN: bool = true;                         // 8x8 coarse tile traversal
pub const CFG_RX_ENABLE_CPOLY: bool = true;                     // Sutherland-Hodgman clipper
pub const CFG_ENABLE_MULTIVIEWPORT: bool = true;                // Multi-viewport array support
pub const CFG_TU_ENABLE_BC: bool = true;                        // BC1-BC7 decompression
pub const CFG_TU_ENABLE_ETC2: bool = true;                      // ETC2/EAC decompression
pub const CFG_TU_ENABLE_ANISO: bool = true;                     // Anisotropic filtering
pub const CFG_TU_ENABLE_SEAMLESS_CUBE: bool = true;             // Seamless cube-map interpolation
pub const CFG_TU_ENABLE_FP_FILTER: bool = true;                 // FP32 filter capability
pub const CFG_TU_ENABLE_ARRAY: bool = true;                     // 1D/2D texture arrays
pub const CFG_TU_ENABLE_TRILINEAR: bool = true;                 // Mipmap trilinear filtering
pub const CFG_TU_ENABLE_BILINEAR: bool = true;                  // 4-texel bilinear footprint
pub const CFG_TU_ENABLE_MIPMAP: bool = true;                    // Mipmap enable
pub const CFG_TU_ENABLE_3D_CUBE: bool = true;                   // 3D & Cube map addressing
pub const CFG_TU_L1_BANKS: u8 = u8:4;                           // Texture L1 cache banks (1,2,4)
pub const CFG_TU_CACHE_KB: u8 = u8:8;                           // Texture L1 cache KB (2,4,8,16)
pub const CFG_TU_ENABLE_MSHR: bool = true;                      // MSHR config flag
pub const CFG_TU_ENABLE_FFILT: bool = true;                     // FP32 filter path (required for ETC2/VK13)
pub const CFG_FMT_ENABLE_FP16: bool = true;                     // FP16 format family
pub const CFG_FMT_ENABLE_FP32: bool = true;                     // FP32 format family
pub const CFG_FMT_ENABLE_SRGB: bool = true;                     // sRGB format family
pub const CFG_FMT_ENABLE_RGB565: bool = true;                   // RGB565 format family
pub const CFG_FMT_ENABLE_DEPTH24_S8: bool = true;               // D24_S8 format
pub const CFG_FMT_ENABLE_DEPTH32F: bool = true;                 // D32F format
pub const CFG_FMT_ENABLE_DEPTH16: bool = true;                  // D16 format
pub const CFG_ROP_ENABLE_FBLEND: bool = true;                   // Float blend
pub const CFG_ROP_ENABLE_PACK: bool = true;                     // Path 2 integer/float packing
pub const CFG_ROP_DUAL_SOURCE: bool = true;                     // Dual-source blending
pub const CFG_ROP_LOGICOP: bool = true;                         // 16 LogicOps
pub const CFG_ROP_FAST_CLEAR: bool = false;                     // Fast clear (hardcoded 0 in atg_cp_caps)
pub const CFG_ROP_MRT_COUNT: u8 = u8:8;                         // Simultaneous MRTs (>= 4 for VK13)
pub const CFG_BLT_ENABLE_SCALE: bool = true;                    // Blitter scaling
pub const CFG_BLT_ENABLE_BLEND: bool = true;                    // Blitter blend-over
pub const CFG_BLT_ENABLE_TILE: bool = true;                     // 4x4 tile/untile (mandatory VK13)

//
// ATG1 §2.4 CP, MMU, Memory Hierarchy & Display Parameters
//

pub const CFG_CP_AUTONOMOUS_MMU: bool = true;                   // CAP_MMU=1 (HAS_HW_WALKER=1)
pub const CFG_CP_USE_RV32_CORE: bool = true;                    // atg_cpu RV32IM firmware core
pub const CFG_HAS_INDIRECT_DRAW: bool = true;                   // Indirect draw support
pub const CFG_HAS_SECONDARY_RING: bool = true;                  // Secondary command buffer support
pub const CFG_MC_ENABLE_PROT: bool = false;                     // Non-MMU PROT (mutually excl w/ MMU)
pub const CFG_PROT_SLOTS: u8 = u8:31;                           // PROT table slots
pub const CFG_PROT_GRANTS: u8 = u8:8;                           // PROT Grant CAM entries (8 or 64)
pub const CFG_PROT_PLB: u8 = u8:4;                              // PROT PLB lines (4 or 16)
pub const CFG_MC_L2_CACHE_KB: u16 = u16:64;                     // Shared L2 cache KB (0, 4..256)
pub const CFG_MC_L2_WAYS: u8 = u8:16;                           // L2 associativity (4 or 16)
pub const CFG_VF_CACHE_LINES: u8 = u8:8;                        // VF fetch cache lines (2,4,8)
pub const CFG_DC_ENABLE_CURSOR: bool = true;                    // Hardware cursor plane (plane 1)
pub const CFG_DC_FIFO_LOG2: u8 = u8:11;                         // DC pixel FIFO log2 depth (2048 words)
pub const CFG_DC_HAS_I2C: bool = true;                          // DC EDID/DDC I2C controller
pub const CFG_DC_PX_FMT: bool = false;                          // 0=RGB, 1=YCbCr 4:2:2
pub const CFG_DC_TEST_MODE: bool = false;                       // DC test pattern mode
pub const CFG_DC_FIXED_VGA: bool = false;                       // Lock 640x480@60 fixed VGA
pub const CFG_DC_ARBITRARY_PCLK: bool = true;                   // Arbitrary HDMI pixel clock
pub const CFG_DC_TMDS_SCRAMBLE: bool = true;                    // HDMI 2.0 TMDS scrambling
pub const CFG_DC_HAS_SENSE: bool = true;                        // Hotplug/sense detect
pub const CFG_DC_VGA_PCLK_KHZ: u32 = u32:25200;                 // Fixed VGA pixel clock (kHz)

//
// ATG1 §2.5 GHCI 1.1 / Vulkan 1.3 Configuration Additions
//

pub const CFG_VK13_PROFILE: bool = true;                        // Vulkan 1.3 mandatory compliance profile
pub const CFG_MAX_VIEWPORTS: u5 = u5:16;                        // Maximum simultaneous viewports/scissors (1..16)
pub const CFG_MAX_FB_LAYERS: u16 = u16:256;                     // Maximum framebuffer layers (1..4096)
pub const CFG_ENABLE_EDS: bool = true;                          // Extended Dynamic State 1 & 2
pub const CFG_ENABLE_DISPATCH_BASE: bool = true;                // CMD_DISPATCH_BASE (0x2F)
pub const CFG_ENABLE_TEXEL_BUFFER: bool = true;                 // Uniform/storage texel buffer descriptors
pub const CFG_ENABLE_DS_RESOLVE: bool = true;                   // Depth/Stencil MSAA resolve in RenderPassExt
pub const CFG_ENABLE_OPT_STORAGE_IMAGE: bool = true;            // OPTIMAL.STORAGE_IMAGE format support
pub const CFG_ENABLE_SYNC2: bool = true;                        // Synchronization2 (CMD_BARRIER2 0x38)
pub const CFG_ENABLE_DEPTH_BOUNDS: bool = true;                 // Dynamic depth_bounds_test_enable
pub const CFG_ENABLE_DYNAMIC_RENDERING: bool = true;            // Dynamic rendering (rp_flags[1])
pub const CFG_ENABLE_BDA: bool = true;                          // 64-bit Buffer Device Address (.a64)
pub const CFG_ENABLE_DRAW_INDIRECT_COUNT: bool = true;          // CMD_DRAW_INDIRECT 8-dw count buffer
pub const CFG_ENABLE_MIRROR_CLAMP_TO_EDGE: bool = true;         // Sampler wrap mode MIRROR_CLAMP_TO_EDGE
pub const CFG_ENABLE_SEPARATE_DS_LAYOUTS: bool = true;          // Separate depth/stencil image layouts
pub const CFG_ENABLE_TERMINATE_INVOCATION: bool = true;         // Shader terminate invocation
pub const CFG_ENABLE_DEMOTE_HELPER: bool = true;                // Shader demote to helper invocation
pub const CFG_ENABLE_NON_UNIFORM_TEX_IDX: bool = true;          // Non-uniform .idx descriptor indexing
pub const CFG_ENABLE_ZERO_INIT_WG_MEM: bool = true;             // Deterministic HW LDS zero-init
pub const CFG_ENABLE_SUBGROUP_SIZE_CONTROL: bool = true;        // Fixed subgroup size control (32)
pub const CFG_ENABLE_STORAGE_8BIT: bool = true;                 // 8-bit global/LDS storage
pub const CFG_ENABLE_STORAGE_16BIT: bool = true;                // 16-bit global/LDS storage
pub const CFG_ENABLE_SHADER_INT8: bool = true;                  // Packed 4x8-bit Int8 arithmetic
pub const CFG_ENABLE_INT64_ATOMIC: bool = true;                 // 64-bit global/LDS atomics
pub const CFG_ENABLE_INT_DOT_PRODUCT: bool = true;              // Integer dot product (sdot4..sudot2)
pub const CFG_ENABLE_ASTC: bool = true;                         // ASTC LDR texture compression
pub const CFG_ENABLE_ASTC_HDR: bool = true;                     // ASTC HDR SFLOAT_BLK compression
pub const CFG_ENABLE_SAMPLER_MINMAX: bool = true;               // Sampler Min/Max reduction mode
pub const CFG_ENABLE_SAMPLER_YCBCR: bool = true;                // Sampler Y'CbCr conversion & formats
pub const CFG_ENABLE_INLINE_UNIFORM_BLOCK: bool = true;         // Inline Uniform Block (CMD_LOAD_CONST flags[0])
pub const CFG_ENABLE_MULTIVIEW: bool = true;                    // Multiview rendering (view_mask + view_idx)
pub const CFG_ENABLE_PROTECTED_MEMORY: bool = true;             // Protected Memory unidirectional isolation
pub const CFG_ENABLE_DISP_PROTECTED: bool = false;              // Display scanout of PROTECTED surfaces (Word 18[24])
pub const CFG_ENABLE_VULKAN_MEMORY_MODEL: bool = true;          // Vulkan Memory Model (fence + acq/rel)

//
// ATG1 §2 Derived Configuration Invariants
//

pub const CFG_CORE1: bool = CFG_HAS_VF && CFG_HAS_RX && CFG_HAS_ROP && CFG_HAS_TU &&
                            (CFG_NSU > u8:0) && (CFG_SU_VARY_WORDS >= u8:64); // 3D core present
pub const CFG_MS4: bool = CFG_ENABLE_MSAA && (CFG_MSAA_SAMPLES == u8:4);       // 4x MSAA resolve
pub const CFG_SU_NOC_ACTIVE: bool = (CFG_NSU > u8:0) && (CFG_USE_NOC_FABRIC || (CFG_NSU > u8:2)); // NoC active
pub const CFG_CAP_MMU: bool = CFG_CP_AUTONOMOUS_MMU;                           // BOOT_CAPS[1] CAP_MMU
pub const CFG_PROT_ACTIVE: bool = CFG_MC_ENABLE_PROT && CFG_CP_USE_RV32_CORE && !CFG_CP_AUTONOMOUS_MMU; // BOOT_CAPS[2] CAP_PROT
pub const CFG_VK13_PREREQS_OK: bool =
    (CFG_NSU >= u8:1) && CFG_HAS_BLT && CFG_BLT_ENABLE_TILE && CFG_HAS_INDIRECT_DRAW &&
    CFG_ENABLE_MSAA && CFG_ROP_ENABLE_PACK && CFG_TU_ENABLE_FFILT && CFG_FMT_ENABLE_SRGB &&
    CFG_FMT_ENABLE_FP16 && CFG_RX_ENABLE_CPOLY && CFG_ENABLE_SEPARATE_DS_LAYOUTS &&
    CFG_ENABLE_MULTIVIEW && (CFG_TU_ENABLE_BC || CFG_TU_ENABLE_ETC2 || CFG_ENABLE_ASTC) &&
    (CFG_GPU_VA_BITS >= u8:32) && (CFG_SU_NWARPS >= u8:4) &&
    CFG_TU_ENABLE_BILINEAR && CFG_TU_ENABLE_ARRAY && CFG_TU_ENABLE_3D_CUBE &&
    CFG_TU_ENABLE_SEAMLESS_CUBE && CFG_TU_ENABLE_TRILINEAR && (CFG_MAX_FB_LAYERS >= u16:256) &&
    (CFG_ROP_MRT_COUNT >= u8:4) && (CFG_SU_LDS_KB >= u8:16) && CFG_ENABLE_EDS &&
    CFG_ENABLE_DISPATCH_BASE && CFG_ENABLE_TEXEL_BUFFER && CFG_ENABLE_OPT_STORAGE_IMAGE; // VK13 profile check

//
// AMBA NoC Client Numbering & Execution Types (atg1.md §3.2)
//

pub const AMB_CLIENT_CP: u8 = u8:0;                             // Command Processor (HIGH_MASK, QUIESCE_EXEMPT)
pub const AMB_CLIENT_BLT: u8 = u8:1;                            // 2D/Resolve Blitter
pub const AMB_CLIENT_CPU: u8 = u8:2;                            // RV32IM Firmware Processor (C_CPU)
pub const AMB_CLIENT_VF: u8 = u8:3;                             // Vertex Fetcher (C_VF)
pub const AMB_CLIENT_TU: u8 = u8:4;                             // Texture Unit (C_TU)
pub const AMB_CLIENT_ROP: u8 = u8:5;                            // Render Output Backend (C_ROP)
pub const AMB_CLIENT_ATOM: u8 = u8:6;                           // Atomic RMW Unit (C_ATOM)
pub const AMB_CLIENT_SA: u8 = u8:7;                             // Systolic Array (C_SA)
pub const AMB_CLIENT_EXT: u8 = u8:8;                            // External MC client / DC base (C_EXT)
pub const AMB_CLIENT_DC: u8 = u8:8;                             // Display Controller base (C_DC, ROOT_CLIENT)
pub const AMB_CLIENT_SU_BASE: u8 = u8:9;                        // Shader Unit trunks/ports base (C_SU)
pub const AMB_MMU_WALK_KEY: u8 = u8:0xFE;                       // MMU Page Table Walker MC tag
pub const AMB_PROT_WALK_CLIENT: u8 = u8:0xFF;                   // PROT Table Walker client ID

pub const AMB_EXEC_READ: u2 = u2:0;                             // AMB exec_type: Read
pub const AMB_EXEC_WRITE: u2 = u2:1;                            // AMB exec_type: Write
pub const AMB_EXEC_EXEC: u2 = u2:2;                             // AMB exec_type: Instruction fetch / Exec

//
// GHCI 1.1 Version, Capability Block Format Version 2 & Feature Bits
//

pub const GHCI_VERSION: u32 = u32:0x00010001;                   // GHCI 1.1 (major 1, minor 1)
pub const GHCI_CAP_BLOCK_FMT_VER1: u16 = u16:1;                 // GHCI 1.0 capability block version
pub const GHCI_CAP_BLOCK_FMT_VER2: u16 = u16:2;                 // GHCI 1.1 capability block version 2
pub const GHCI_CAP_STD_FMT_COUNT: u16 = u16:160;                // Standard format table count (0x00..0x9F)
pub const GHCI_CAP_OPT_FMT_COUNT: u16 = u16:214;                // Extended format count (with ASTC + Y'CbCr)
pub const GHCI_CAP_FMT2_FIRST_REG_STD: u16 = u16:192;           // Standard FMT2 start dword index
pub const GHCI_CAP_DWORDS_STD_V2: u16 = u16:512;                // Standard v2 cap block dwords (2048B)

pub const CAP_FMT0_ASTC: u5 = u5:8;                             // Word 4[8]: ASTC LDR texture compression

pub const CAP_FEAT2_VK13_PROFILE: u5 = u5:0;                    // Vulkan 1.3 mandatory compliance profile
pub const CAP_FEAT2_SYNC2: u5 = u5:1;                           // CMD_BARRIER2 (0x38) supported
pub const CAP_FEAT2_DEPTH_BOUNDS: u5 = u5:2;                    // Dynamic depth_bounds_test_enable supported
pub const CAP_FEAT2_DYNAMIC_RENDERING: u5 = u5:3;               // Dynamic rendering (rp_flags[1]) supported
pub const CAP_FEAT2_BUFFER_DEVICE_ADDRESS: u5 = u5:4;           // 64-bit Buffer Device Address supported
pub const CAP_FEAT2_DRAW_INDIRECT_COUNT: u5 = u5:5;             // CMD_DRAW_INDIRECT 8-dw count buffer form
pub const CAP_FEAT2_MIRROR_CLAMP_TO_EDGE: u5 = u5:6;            // Sampler address_mode == 4 supported
pub const CAP_FEAT2_SEPARATE_DS_LAYOUTS: u5 = u5:7;             // Separate depth/stencil image layouts
pub const CAP_FEAT2_SHADER_TERMINATE_INVOCATION: u5 = u5:8;     // Shader terminate invocation
pub const CAP_FEAT2_SHADER_DEMOTE_HELPER: u5 = u5:9;            // Shader demote to helper invocation
pub const CAP_FEAT2_STORAGE_16BIT: u5 = u5:10;                  // 16-bit global/LDS storage (lh/lhu/sh/ldsh/stsh)
pub const CAP_FEAT2_STORAGE_8BIT: u5 = u5:11;                   // 8-bit global/LDS storage (lb/lbu/sb/ldsb/stsb)
pub const CAP_FEAT2_SHADER_INT8: u5 = u5:12;                    // Packed 4x8-bit Int8 arithmetic & extend/pack
pub const CAP_FEAT2_SHADER_INT64_ATOMIC: u5 = u5:13;            // 64-bit global/LDS atomics (atom64/atoms64)
pub const CAP_FEAT2_SHADER_INT_DOT_PRODUCT: u5 = u5:14;         // Integer dot product (sdot4..sudot2)
pub const CAP_FEAT2_ASTC_HDR: u5 = u5:15;                       // ASTC HDR SFLOAT_BLK (0xC0..0xCD)
pub const CAP_FEAT2_SAMPLER_MINMAX: u5 = u5:16;                 // Sampler Min/Max reduction mode
pub const CAP_FEAT2_SAMPLER_YCBCR: u5 = u5:17;                  // Sampler Y'CbCr conversion & formats (0xD0..0xD5)
pub const CAP_FEAT2_INLINE_UNIFORM_BLOCK: u5 = u5:18;           // Inline Uniform Block (CMD_LOAD_CONST flags[0])
pub const CAP_FEAT2_ZERO_INIT_WORKGROUP_MEM: u5 = u5:19;        // Deterministic HW LDS zero-init
pub const CAP_FEAT2_MULTIVIEW: u5 = u5:20;                      // Multiview rendering (view_mask + view_idx)
pub const CAP_FEAT2_PROTECTED_MEMORY: u5 = u5:21;               // Protected Memory unidirectional isolation
pub const CAP_FEAT2_VULKAN_MEMORY_MODEL: u5 = u5:22;            // Vulkan Memory Model (fence + acq/rel)
pub const CAP_FEAT2_SUBGROUP_SIZE_CONTROL: u5 = u5:23;          // Fixed subgroup size control (32)
pub const CAP_FEAT2_DISP_PROTECTED: u5 = u5:24;                 // Display scanout of PROTECTED surfaces

pub const GHCI_PSO_DW15_FS_DEPTH_EXPORT: u32 = u32:1 << u32:17; // PSO.dw15[17] FS depth export
pub const GHCI_PSO_DW15_FS_DISCARD: u32 = u32:1 << u32:18;      // PSO.dw15[18] FS discard/kill
pub const GHCI_PSO_DW15_FS_SIDE_EFFECTS: u32 = u32:1 << u32:19; // PSO.dw15[19] FS side-effects (disable early-Z suppress)
pub const GHCI_PSO_DW15_FS_FORCE_EARLY_TESTS: u32 = u32:1 << u32:20; // PSO.dw15[20] FS force early fragment tests

pub const GHCI_LOAD_OP_LOAD: u2 = u2:0;                         // Attachment LoadOp: Load
pub const GHCI_LOAD_OP_CLEAR: u2 = u2:1;                        // Attachment LoadOp: Clear
pub const GHCI_LOAD_OP_DONT_CARE: u2 = u2:2;                    // Attachment LoadOp: DontCare
pub const GHCI_STORE_OP_STORE: u2 = u2:0;                       // Attachment StoreOp: Store
pub const GHCI_STORE_OP_DONT_CARE: u2 = u2:1;                   // Attachment StoreOp: DontCare
pub const GHCI_STORE_OP_NONE: u2 = u2:2;                        // Attachment StoreOp: None (VK13 baseline)

pub const CAP_DESC_NON_UNIFORM_TEX_IDX_BIT: u5 = u5:20;         // Word 26[20] non-uniform .idx indexing

pub const FMT_OPT_STORAGE_IMAGE_ATOMIC: u5 = u5:5;              // FMT[id] OPTIMAL.STORAGE_IMAGE_ATOMIC
pub const FMT_OPT_STORAGE_IMAGE: u5 = u5:8;                     // FMT[id] OPTIMAL.STORAGE_IMAGE
pub const FMT_BUF_UNIFORM_TEXEL_BUFFER: u5 = u5:18;             // FMT[id] BUFFER.UNIFORM_TEXEL_BUFFER

pub const FMT2_OPT_TRANSFER_SRC: u64 = u64:1 << u64:32;         // FMT2[32] OPTIMAL TRANSFER_SRC
pub const FMT2_OPT_TRANSFER_DST: u64 = u64:1 << u64:33;         // FMT2[33] OPTIMAL TRANSFER_DST
pub const FMT2_OPT_SAMPLED_FILTER_MINMAX: u64 = u64:1 << u64:34;// FMT2[34] OPTIMAL SAMPLED_FILTER_MINMAX
pub const FMT2_OPT_SAMPLED_DEPTH_COMPARE: u64 = u64:1 << u64:35;// FMT2[35] OPTIMAL SAMPLED_DEPTH_COMPARE
pub const FMT2_OPT_STORAGE_READ_NO_FMT: u64 = u64:1 << u64:36;  // FMT2[36] OPTIMAL STORAGE_READ_WITHOUT_FORMAT
pub const FMT2_OPT_STORAGE_WRITE_NO_FMT: u64 = u64:1 << u64:37; // FMT2[37] OPTIMAL STORAGE_WRITE_WITHOUT_FORMAT
pub const FMT2_OPT_MIDPOINT_CHROMA: u64 = u64:1 << u64:38;      // FMT2[38] OPTIMAL MIDPOINT_CHROMA_SAMPLES
pub const FMT2_OPT_COSITED_CHROMA: u64 = u64:1 << u64:39;       // FMT2[39] OPTIMAL COSITED_CHROMA_SAMPLES
pub const FMT2_OPT_SAMPLED_YCBCR_LINEAR: u64 = u64:1 << u64:40; // FMT2[40] OPTIMAL SAMPLED_YCBCR_LINEAR_FILTER
pub const FMT2_OPT_DISJOINT: u64 = u64:1 << u64:41;             // FMT2[41] OPTIMAL DISJOINT
pub const FMT2_LIN_TRANSFER_SRC: u64 = u64:1 << u64:44;         // FMT2[44] LINEAR TRANSFER_SRC
pub const FMT2_LIN_TRANSFER_DST: u64 = u64:1 << u64:45;         // FMT2[45] LINEAR TRANSFER_DST
pub const FMT2_LIN_SAMPLED_FILTER_MINMAX: u64 = u64:1 << u64:46;// FMT2[46] LINEAR SAMPLED_FILTER_MINMAX
pub const FMT2_LIN_SAMPLED_DEPTH_COMPARE: u64 = u64:1 << u64:47;// FMT2[47] LINEAR SAMPLED_DEPTH_COMPARE
pub const FMT2_LIN_STORAGE_READ_NO_FMT: u64 = u64:1 << u64:48;  // FMT2[48] LINEAR STORAGE_READ_WITHOUT_FORMAT
pub const FMT2_LIN_STORAGE_WRITE_NO_FMT: u64 = u64:1 << u64:49; // FMT2[49] LINEAR STORAGE_WRITE_WITHOUT_FORMAT
pub const FMT2_LIN_MIDPOINT_CHROMA: u64 = u64:1 << u64:50;      // FMT2[50] LINEAR MIDPOINT_CHROMA_SAMPLES
pub const FMT2_LIN_COSITED_CHROMA: u64 = u64:1 << u64:51;       // FMT2[51] LINEAR COSITED_CHROMA_SAMPLES
pub const FMT2_LIN_SAMPLED_YCBCR_LINEAR: u64 = u64:1 << u64:52; // FMT2[52] LINEAR SAMPLED_YCBCR_LINEAR_FILTER
pub const FMT2_LIN_DISJOINT: u64 = u64:1 << u64:53;             // FMT2[53] LINEAR DISJOINT
pub const FMT2_BUF_STORAGE_READ_NO_FMT: u64 = u64:1 << u64:56;  // FMT2[56] BUFFER STORAGE_READ_WITHOUT_FORMAT
pub const FMT2_BUF_STORAGE_WRITE_NO_FMT: u64 = u64:1 << u64:57; // FMT2[57] BUFFER STORAGE_WRITE_WITHOUT_FORMAT

//
// Dynamic State IDs, Flags & Fault Kinds (ghci-1.1.md §3.5, §7.3)
//

pub const GHCI_DYN_STATE_DEPTH_BOUNDS: u8 = u8:0x05;            // Min/max depth bounds + test enable
pub const GHCI_DYN_STATE_RASTER_EXT: u8 = u8:0x11;              // EDS1 cull/front_face/depth_bias_en/discard
pub const GHCI_DYN_STATE_PRIMITIVE_EXT: u8 = u8:0x12;           // EDS1/2 topology/prim_restart/adj_topology
pub const GHCI_DYN_STATE_DEPTH_EXT: u8 = u8:0x13;               // EDS1 depth_test/depth_write/compare_op
pub const GHCI_DYN_STATE_STENCIL_EXT: u8 = u8:0x14;             // EDS1 stencil_test/front_op/back_op
pub const GHCI_DYN_STATE_VERTEX_STRIDE: u8 = u8:0x15;           // EDS1 dynamic vertex buffer stride
pub const GHCI_DYN_STATE_VP_SCISSOR_COUNT: u8 = u8:0x16;        // EDS1 dynamic viewport/scissor count
pub const GHCI_DYN_STATE_YCBCR_TABLE: u8 = u8:0x17;             // Y'CbCr conversion descriptor table (16x64B)

pub const GHCI_LOAD_CONST_FLAG_INLINE_UBO: u16 = u16:1 << u16:0;// Inline uniform block (1..64 dwords)
pub const GHCI_SESSION_FLAG_PROTECTED: u32 = u32:1 << u32:0;    // Protected client session flag
pub const GHCI_VM_FLAG_PROTECTED: u32 = u32:1 << u32:5;         // Protected memory page/range attribute

pub const GHCI_SAMPLER_RED_AVG: u2 = u2:0;                      // WeightedAverage sampler reduction (default)
pub const GHCI_SAMPLER_RED_MIN: u2 = u2:1;                      // Component-wise Min reduction (CAP_SAMPLER_MINMAX)
pub const GHCI_SAMPLER_RED_MAX: u2 = u2:2;                      // Component-wise Max reduction (CAP_SAMPLER_MINMAX)

pub const GHCI_FAULT_KIND_NONE: u4 = u4:0;                      // No fault
pub const GHCI_FAULT_KIND_INVALID_OP: u4 = u4:1;                // Illegal opcode, field, or alignment
pub const GHCI_FAULT_KIND_KICK_ABSENT: u4 = u4:2;               // Absent HW block / unsupported feature
pub const GHCI_FAULT_KIND_BAD_REG: u4 = u4:3;                   // Framing or packet length mismatch
pub const GHCI_FAULT_KIND_WATCHDOG: u4 = u4:4;                  // Command execution watchdog expired
pub const GHCI_FAULT_KIND_AXI_ERROR: u4 = u4:5;                 // Physical bus / AXI SLVERR/DECERR
pub const GHCI_FAULT_KIND_PROT_FAULT: u4 = u4:6;                // Privilege / session protection fault
pub const GHCI_FAULT_KIND_LOCKED_REG: u4 = u4:7;                // Write to locked MMIO register
pub const GHCI_FAULT_KIND_PAGE_FAULT: u4 = u4:9;                // MMU unmapped VA / page fault
pub const GHCI_FAULT_KIND_PERM_FAULT: u4 = u4:10;               // MMU permission or alignment fault

pub const GHCI_UNIT_CP: u4 = u4:0;                              // FAULT_INFO.UNIT: Command Processor
pub const GHCI_UNIT_VF: u4 = u4:1;                              // FAULT_INFO.UNIT: Vertex Fetcher
pub const GHCI_UNIT_SU: u4 = u4:2;                              // FAULT_INFO.UNIT: Shader Unit
pub const GHCI_UNIT_RX: u4 = u4:3;                              // FAULT_INFO.UNIT: Rasterizer
pub const GHCI_UNIT_TU: u4 = u4:4;                              // FAULT_INFO.UNIT: Texture Unit
pub const GHCI_UNIT_ROP: u4 = u4:5;                             // FAULT_INFO.UNIT: Render Output
pub const GHCI_UNIT_BLT: u4 = u4:6;                             // FAULT_INFO.UNIT: 2D Blitter

pub const GHCI_RP_FLAG_HAS_EXT: u8 = u8:0x01;                   // 256B GhciRenderPassDescExt present
pub const GHCI_RP_FLAG_DYNAMIC_RENDERING: u8 = u8:0x02;         // Dynamic rendering pass (VK_KHR_dynamic_rendering)

pub const GHCI_RESOLVE_NONE: u3 = u3:0;                         // No D/S resolve
pub const GHCI_RESOLVE_SAMPLE_ZERO: u3 = u3:1;                  // Sample 0 resolve
pub const GHCI_RESOLVE_AVERAGE: u3 = u3:2;                      // Unsupported for D/S (INVALID_OP)
pub const GHCI_RESOLVE_MIN: u3 = u3:3;                          // Minimum across samples
pub const GHCI_RESOLVE_MAX: u3 = u3:4;                          // Maximum across samples

pub const GHCI_TEX_FLAG_TILED: u8 = u8:0x01;                    // Optimal tiled image layout
pub const GHCI_TEX_FLAG_STENCIL_ASPECT: u8 = u8:0x04;           // Sample stencil aspect of D24S8/D32S8
pub const GHCI_TEX_FLAG_ARRAY: u8 = u8:0x20;                    // Arrayed texture
pub const GHCI_TEX_FLAG_TEXEL_BUFFER: u8 = u8:0x40;             // 1D typed UNIFORM_TEXEL_BUFFER descriptor
pub const GHCI_TEX_FLAG_ROW_ALIGN_16: u8 = u8:0x80;             // 16-texel row alignment (linear)
pub const GHCI_TEX_FLAG_ROW_ALIGN_16_TEXELS: u16 = u16:0x0080;  // 16-texel row alignment (16-bit flag mask)
pub const GHCI_SWIZZLE_IDENTITY: u32 = u32:0x0000_0B1A;         // Identity 3-bit swizzle {A=5,B=4,G=3,R=2}

// ============================================================================
// Structs
// ============================================================================

//
// GHCI 1.1 Packet Header (ghci-1.1.md §7.1)
//

// Decoded 32-bit normative GHCI 1.1 packet header (DWORD 0: {flags[31:16], dwords[15:8], opcode[7:0]}).
pub struct GhciPktHeader {
    flags: u16,                         // Command-specific control flags [31:16]
    dwords: u8,                         // Total packet size in 32-bit dwords (>= 1) [15:8]
    opcode: u8,                         // Command opcode (GHCI_CMD_*) [7:0]
}

//
// Common Pixel & Color Types
//

// Four-channel IEEE-754 FP32 color/attribute vector (raw u32 bit patterns).
pub struct RgbaF32 {
    r: u32,                             // Red / X component (FP32 or raw u32)
    g: u32,                             // Green / Y component (FP32 or raw u32)
    b: u32,                             // Blue / Z component (FP32 or raw u32)
    a: u32,                             // Alpha / W component (FP32 or raw u32)
}

// Four-channel 8-bit unsigned normalized color.
pub struct RgbaU8 {
    r: u8,                              // Red channel [0, 255]
    g: u8,                              // Green channel [0, 255]
    b: u8,                              // Blue channel [0, 255]
    a: u8,                              // Alpha channel [0, 255]
}

// Four-channel 16-bit unsigned integer / normalized color.
pub struct RgbaU16 {
    r: u16,                             // Red channel [0, 65535]
    g: u16,                             // Green channel [0, 65535]
    b: u16,                             // Blue channel [0, 65535]
    a: u16,                             // Alpha channel [0, 65535]
}

//
// AMBA NoC (AMB) Interface & Flit Structures (atg1.md §3.2, §3.3)
//

// AMBA NoC (AMB) client request channel payload.
pub struct AmbReq {
    write: bool,                        // True for write, false for read
    line: u35,                          // 32-byte aligned line address (up to 40-bit PA[39:5])
    be: u32,                            // 32-bit byte enable mask
    wdata: u32[8],                      // 256-bit (32-byte) write line payload
    tag: u8,                            // 8-bit transaction tag
    chk: bool,                          // Session protection check enable
    tbl: bool,                          // Protection table write authorization flag
    slot: u6,                           // 6-bit protection slot index (1..31)
    session: u4,                        // 4-bit hardware session ID (0..15)
    exec_type: u2,                      // Execution type (0=Read, 1=Write, 2=Exec)
}

// AMBA NoC (AMB) client response channel payload.
pub struct AmbRsp {
    write: bool,                        // True for write response, false for read data
    tag: u8,                            // 8-bit echoed transaction tag
    rdata: u32[8],                      // 256-bit (32-byte) read line payload
    error: bool,                        // True on aperture, MMU, or protection error
}

// AMBA NoC tree request header flit (atg_mc_amb2rt).
pub struct AmbFlitHeader {
    prio: bool,                         // Priority request flag (PRIO)
    write: bool,                        // True for write, false for read
    outside: bool,                      // True if line is outside VRAM window
    chk: bool,                          // Session protection check enable
    tag: u8,                            // 8-bit transaction tag
    client: u8,                         // Client ID (CLIENT)
    route: u8,                          // Tree router path bits (ROUTE)
    line: u35,                          // 32-byte aligned line address
    be: u32,                            // 32-bit byte enable mask
    tbl: bool,                          // Protection table write flag
    slot: u6,                           // 6-bit protection slot index
    client_hi: u4,                      // Extended client ID upper bits
    session: u4,                        // Session ID for protection check
    exec_type: u2,                      // Execution type (0=Read, 1=Write, 2=Exec)
}

// AMBA NoC tree response flit (atg_mc_amb2rt).
pub struct AmbFlitRsp {
    write: bool,                        // True for write response, false for read data
    error: bool,                        // True on aperture or protection error
    tag: u8,                            // 8-bit transaction tag
    route: u8,                          // Tree router return path bits
    rdata: u32[8],                      // 256-bit (32-byte) read line payload
}

//
// GHCI 1.1 Extended PSO, Descriptor & RenderPass Structures (ghci-1.1.md §8.2–§8.4)
//

// Extended graphics pipeline state fields (GhciPipelineStateExt, 256B).
pub struct GhciPipelineStateExt {
    tess_state: u32,                    // Base tessellation state (dw38)
    tess_domain_origin: u1,             // dw45[0]: 0 = UPPER_LEFT, 1 = LOWER_LEFT
}

// 32-byte texture / uniform texel buffer descriptor (GhciTextureDescriptor, §8.3).
pub struct GhciTextureDescriptor {
    base_address: u64,                  // GPU virtual address of image or texel buffer
    width: u16,                         // Width (or low 16 bits of texel_count)
    height: u16,                        // Height (or high 16 bits of texel_count)
    depth: u16,                         // Depth or array layer count (1 for texel buffer)
    row_pitch_bytes: u32,               // Row stride in bytes (0 for texel buffer)
    slice_pitch_bytes: u32,             // Slice/layer stride in bytes (0 for texel buffer)
    format: u8,                         // GhciFormat ID
    mip_levels: u8,                     // Mipmap level count (1..13, 1 for texel buffer)
    sample_count: u8,                   // MSAA sample count (1,2,4; 1 for texel buffer)
    dimension: u8,                      // 0=1D, 1=2D, 2=3D, 3=Cube
    flags: u16,                         // Descriptor flags (GHCI_TEX_FLAG_*, [7]=ROW_ALIGN_16, [15:8] reserved 0)
    component_swizzle: u32,             // Component swizzle 3-bit lanes [11:0] (0x0000_0B1A = identity)
}

// 16-byte depth/stencil MSAA resolve descriptor (GhciDepthStencilResolveDesc, §8.4).
pub struct GhciDepthStencilResolveDesc {
    resolve_va: u64,                    // Single-sample D/S resolve target GPU VA (0 = unused)
    row_pitch_bytes: u32,               // Resolve target row stride in bytes
    format: u8,                         // GhciFormat ID (must match depth_stencil.format)
    depth_resolve_mode: u3,             // Depth resolve mode (GHCI_RESOLVE_*)
    stencil_resolve_mode: u3,           // Stencil resolve mode (GHCI_RESOLVE_*)
    resolve_modes_rsvd: u2,             // Reserved bits [3] and [7] in resolve_modes byte (must be 0)
    mip_level: u8,                      // Target mip level (must be 0)
    base_array_layer: u8,               // Target base array layer (must be 0)
}

// 256-byte extended render pass descriptor (GhciRenderPassDescExt, §8.4).
pub struct GhciRenderPassDescExt {
    width: u16,                         // Render area width in pixels
    height: u16,                        // Render area height in pixels
    samples: u8,                        // Attachment MSAA sample count (1, 2, 4)
    layers: u16,                        // Framebuffer layer count (1..MAX_FB_LAYERS)
    rp_flags: u8,                       // RenderPass flags (GHCI_RP_FLAG_*)
    ds_format: u8,                      // Depth/stencil attachment GhciFormat (0 = unbound)
    ds_va: u64,                         // Depth/stencil attachment base VA (0 = unbound)
    ds_row_pitch_bytes: u32,            // Depth/stencil row stride in bytes
    ds_height: u16,                     // Depth/stencil height in pixels
    color_va: u64[8],                   // Color attachment base VAs (0 = unbound)
    color_row_pitch_bytes: u32[8],      // Color attachment row strides in bytes
    color_height: u16[8],               // Color attachment heights in pixels
    resolve_va: u64,                    // Color 0 MSAA resolve destination VA (0 = unused)
    resolve_row_pitch_bytes: u32,       // Color 0 resolve row stride in bytes
    resolve_format: u8,                 // Color 0 resolve format
    depth_stencil_resolve: GhciDepthStencilResolveDesc, // D/S resolve descriptor (0xC0..0xCF)
    color_layer_stride_bytes: u32[8],   // Per-color layer stride (0 = dense, else >= roundup(h*pitch, 64))
    ds_layer_stride_bytes: u32,         // D/S layer stride in bytes
    resolve_layer_stride_bytes: u32,    // Color 0 resolve layer stride in bytes
    ds_resolve_layer_stride_bytes: u32, // D/S resolve layer stride in bytes
    view_mask: u32,                     // Multiview mask (0 unless CAP_MULTIVIEW == 1)
    render_area_x: u16,                 // Render area offset X (pixels)
    render_area_y: u16,                 // Render area offset Y (pixels)
    render_area_w: u16,                 // Render area extent W (0 = full width)
    render_area_h: u16,                 // Render area extent H (0 = full height)
    color_load_op: u2[8],               // Per-color LoadOp (0..2, 3=rsvd)
    color_store_op: u2[8],              // Per-color StoreOp (0=Store, 1=DontCare, 2=None, 3=rsvd)
    ds_load_op: u2,                     // Depth LoadOp (0..2, 3=rsvd)
    ds_store_op: u2,                    // Depth StoreOp (0..2, 3=rsvd)
    stencil_load_op: u2,                // Stencil LoadOp (0..2, 3=rsvd)
    stencil_store_op: u2,               // Stencil StoreOp (0..2, 3=rsvd)
}

// 64-byte Y'CbCr conversion descriptor (GhciYcbcrConversionDesc, §8.3).
pub struct GhciYcbcrConversionDesc {
    ycbcr_model: u8,                    // 0=RGB_ID, 1=YCBCR_ID, 2=BT709, 3=BT601, 4=BT2020
    ycbcr_range: u8,                    // 0=ITU_FULL, 1=ITU_NARROW
    x_chroma_offset: u8,                // 0=COSITED_EVEN, 1=MIDPOINT
    y_chroma_offset: u8,                // 0=COSITED_EVEN, 1=MIDPOINT
    chroma_filter: u8,                  // 0=NEAREST, 1=LINEAR
    force_explicit_reconstruction: u8,  // 0 or 1
    reserved0_nz: bool,                 // True if reserved0[1:0] bytes at 0x06..0x07 are non-zero
    plane1_offset_bytes: u32,           // Plane 1 offset (non-disjoint 2/3-plane)
    plane2_offset_bytes: u32,           // Plane 2 offset (non-disjoint 3-plane)
    plane1_va: u64,                     // Disjoint Plane 1 GPU VA (0 = use offset)
    plane2_va: u64,                     // Disjoint Plane 2 GPU VA (0 = use offset)
    chroma_row_pitch_bytes: u32,        // Chroma row pitch (0 = derived)
    components: u32,                    // Pre-conversion swizzle ([11:0])
    reserved1_nz: bool,                 // True if reserved1[5:0] dwords at 0x28..0x3F are non-zero
}

// ============================================================================
// Functions
// ============================================================================

//
// GHCI 1.1 Packet & 64-bit Fence Helpers
//

// Decode a normative 32-bit GHCI 1.1 packet header DWORD ({flags[31:16], dwords[15:8], opcode[7:0]}).
pub fn decode_ghci_pkt_header(dword0: u32) -> GhciPktHeader {
    GhciPktHeader {
        flags: dword0[16:32],
        dwords: dword0[8:16],
        opcode: dword0[0:8],
    }
}

// Encode normative GHCI 1.1 packet header fields into a 32-bit DWORD.
pub fn encode_ghci_pkt_header(opcode: u8, dwords: u8, flags: u16) -> u32 {
    ((flags as u32) << u32:16) | ((dwords as u32) << u32:8) | (opcode as u32)
}

// Return true if 64-bit fence value in memory has reached or passed target (wrap-safe, §7.3 0x34).
pub fn ghci_fence_passed(mem: u64, value: u64) -> bool {
    let diff = (mem - value) as s64;
    diff >= s64:0
}

//
// Depth Comparison
//

// Evaluate Vulkan-style depth comparison between 33-bit order keys a and b.
pub fn atg_depth_pass(cmp_op: u3, a: s33, b: s33, is_nan: bool) -> bool {
    let lt = a < b;
    let eq = a == b;
    match cmp_op {
        u3:0 => false,
        u3:1 => !is_nan && lt,
        u3:2 => !is_nan && eq,
        u3:3 => !is_nan && (lt || eq),
        u3:4 => !is_nan && !lt && !eq,
        u3:5 => is_nan || !eq,
        u3:6 => !is_nan && !lt,
        _ => true,
    }
}

//
// AMBA NoC (AMB) Helpers
//

// Construct a zeroed/idle AmbReq.
pub fn zero_amb_req() -> AmbReq {
    AmbReq {
        write: false,
        line: u35:0,
        be: u32:0,
        wdata: u32[8]:[u32:0, ...],
        tag: u8:0,
        chk: false,
        tbl: false,
        slot: u6:0,
        session: u4:0,
        exec_type: AMB_EXEC_READ,
    }
}

// Construct a zeroed/idle AmbRsp.
pub fn zero_amb_rsp() -> AmbRsp {
    AmbRsp {
        write: false,
        tag: u8:0,
        rdata: u32[8]:[u32:0, ...],
        error: false,
    }
}

// Convert a 64-bit physical byte address to a 32-byte aligned 35-bit AMB line address.
pub fn amb_addr_to_line(addr: u64) -> u35 {
    addr[5:40]
}

// Convert a 35-bit AMB line address (32-byte aligned) to a 64-bit byte address.
pub fn amb_line_to_addr(line: u35) -> u64 {
    (line as u64) << u64:5
}

//
// GHCI 1.1 Protected Memory Isolation Helpers (§11.6)
//

// Check unidirectional Protected Memory isolation (§11.6) for an MMU/PROT access.
pub fn ghci_vm_protected_access_ok(
    is_protected_session: bool, is_write: bool, is_protected_page: bool, is_host_visible: bool,
) -> bool {
    if !is_protected_session {
        // Non-protected sessions (and Session 0) fault on any access to PROTECTED pages.
        !is_protected_page
    } else {
        // Protected sessions may read unprotected pages, but cannot write/copy to unprotected or host-visible pages.
        if is_write {
            is_protected_page && !is_host_visible
        } else {
            true
        }
    }
}

// Return fault kind (PERM_FAULT for MMU, PROT_FAULT for PROT) on Protected Memory violation.
pub fn ghci_vm_protected_fault_kind(
    is_protected_session: bool,
    is_write: bool,
    is_protected_page: bool,
    is_host_visible: bool,
    cap_mmu: bool,
) -> u4 {
    if ghci_vm_protected_access_ok(
        is_protected_session, is_write, is_protected_page, is_host_visible,
    ) {
        GHCI_FAULT_KIND_NONE
    } else if cap_mmu {
        GHCI_FAULT_KIND_PERM_FAULT
    } else {
        GHCI_FAULT_KIND_PROT_FAULT
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_ghci_pkt_header() {
    let dw = encode_ghci_pkt_header(GHCI_CMD_DRAW_INDEXED, u8:6, u16:0x1234);
    let hdr = decode_ghci_pkt_header(dw);
    assert_eq(hdr.opcode, GHCI_CMD_DRAW_INDEXED);
    assert_eq(hdr.dwords, u8:6);
    assert_eq(hdr.flags, u16:0x1234);
}

#[test]
fn test_ghci_fence_passed() {
    assert_eq(ghci_fence_passed(u64:10, u64:10), true);
    assert_eq(ghci_fence_passed(u64:11, u64:10), true);
    assert_eq(ghci_fence_passed(u64:9, u64:10), false);
    // 64-bit wrap-around: mem = 1, value = 0xFFFFFFFF_FFFFFFFF
    assert_eq(ghci_fence_passed(u64:1, u64:0xFFFFFFFF_FFFFFFFF), true);
    assert_eq(ghci_fence_passed(u64:0xFFFFFFFF_FFFFFFFE, u64:1), false);
}

#[test]
fn test_atg_depth_pass() {
    assert_eq(atg_depth_pass(CMP_NEVER, s33:10, s33:20, false), false);
    assert_eq(atg_depth_pass(CMP_LESS, s33:10, s33:20, false), true);
    assert_eq(atg_depth_pass(CMP_LESS, s33:20, s33:20, false), false);
    assert_eq(atg_depth_pass(CMP_EQUAL, s33:20, s33:20, false), true);
    assert_eq(atg_depth_pass(CMP_LESS_OR_EQUAL, s33:20, s33:20, false), true);
    assert_eq(atg_depth_pass(CMP_GREATER, s33:30, s33:20, false), true);
    assert_eq(atg_depth_pass(CMP_NOT_EQUAL, s33:10, s33:10, true), true);
    assert_eq(atg_depth_pass(CMP_LESS, s33:10, s33:20, true), false);
    assert_eq(atg_depth_pass(CMP_ALWAYS, s33:10, s33:20, true), true);
}

#[test]
fn test_amb_helpers() {
    let zr = zero_amb_req();
    assert_eq(zr.write, false);
    assert_eq(zr.line, u35:0);
    assert_eq(zr.be, u32:0);
    assert_eq(zr.tag, u8:0);
    assert_eq(zr.chk, false);
    assert_eq(zr.tbl, false);
    assert_eq(zr.slot, u6:0);
    assert_eq(zr.session, u4:0);
    assert_eq(zr.exec_type, AMB_EXEC_READ);

    let zsp = zero_amb_rsp();
    assert_eq(zsp.write, false);
    assert_eq(zsp.tag, u8:0);
    assert_eq(zsp.error, false);

    let line = amb_addr_to_line(u64:0x12_8000_1234);
    assert_eq(line, u35:0x0_9400_0091);
    assert_eq(amb_line_to_addr(line), u64:0x12_8000_1220);
}

#[test]
fn test_ghci_1_1_constants_and_structs() {
    assert_eq(GHCI_VERSION, u32:0x00010001);
    assert_eq(GHCI_CAP_BLOCK_FMT_VER2, u16:2);
    assert_eq(GHCI_CAP_FMT2_FIRST_REG_STD, u16:192);
    assert_eq(GHCI_CAP_DWORDS_STD_V2, u16:512);
    assert_eq(GHCI_CMD_DISPATCH_BASE, u8:0x2F);
    assert_eq(GHCI_CMD_BARRIER2, u8:0x38);
    assert_eq(GHCI_CMD_COPY_BUFFER, u8:0x40);
    assert_eq(GHCI_CMD_DISP_SET, u8:0x50);
    assert_eq(GHCI_FMT_B8G8R8A8_UNORM, u8:0x28);
    assert_eq(GHCI_FMT_B8G8R8A8_SRGB, u8:0x2C);
    assert_eq(GHCI_FMT_R16G16B16A16_SFLOAT, u8:0x44);
    assert_eq(GHCI_FMT_R32G32B32A32_SFLOAT, u8:0x6C);
    assert_eq(GHCI_FMT_D16_UNORM, u8:0x70);
    assert_eq(GHCI_FMT_D32_SFLOAT, u8:0x72);
    assert_eq(GHCI_FMT_D24_UNORM_S8_UINT, u8:0x74);
    assert_eq(CFG_CORE1, true);
    assert_eq(CFG_VK13_PREREQS_OK, true);
    assert_eq(CFG_CAP_MMU && CFG_PROT_ACTIVE, false);
    assert_eq(ghci_vm_protected_access_ok(false, false, true, false), false);
    assert_eq(ghci_vm_protected_access_ok(true, false, false, true), true);
    assert_eq(ghci_vm_protected_access_ok(true, true, false, false), false);
    assert_eq(ghci_vm_protected_access_ok(true, true, true, true), false);
    assert_eq(ghci_vm_protected_access_ok(true, true, true, false), true);
    assert_eq(ghci_vm_protected_fault_kind(false, false, true, false, true), GHCI_FAULT_KIND_PERM_FAULT);
    assert_eq(ghci_vm_protected_fault_kind(false, false, true, false, false), GHCI_FAULT_KIND_PROT_FAULT);
    assert_eq(ghci_vm_protected_fault_kind(true, true, false, false, true), GHCI_FAULT_KIND_PERM_FAULT);
    assert_eq(ghci_vm_protected_fault_kind(true, true, false, false, false), GHCI_FAULT_KIND_PROT_FAULT);
    assert_eq(ghci_vm_protected_fault_kind(true, false, false, true, true), GHCI_FAULT_KIND_NONE);
    assert_eq(CFG_VK13_PROFILE, true);
    assert_eq(CFG_MAX_VIEWPORTS, u5:16);
    assert_eq(CFG_MAX_FB_LAYERS, u16:256);
    assert_eq(CFG_ENABLE_EDS, true);
    assert_eq(CFG_ENABLE_VULKAN_MEMORY_MODEL, true);
}
