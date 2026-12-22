// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Common Types, Constants, and GHCI/GSI-1 Definitions

// ============================================================================
// Constants
// ============================================================================

//
// GHCI Packet Envelope Constants (ghci_packets.h)
//

pub const GHCI_PKT_CLASS_STD: u2 = u2:0;      // Standard GHCI command packet
pub const GHCI_PKT_CLASS_VENDOR: u2 = u2:1;   // Vendor-defined packet class
pub const GHCI_PKT_CLASS_V: u2 = u2:2;        // Virtualized / V-class packet
pub const GHCI_PKT_CLASS_PAD: u2 = u2:3;      // Padding / alignment packet

pub const GHCI_OP_NOP: u6 = u6:0;             // No-operation
pub const GHCI_OP_SET_REG: u6 = u6:1;         // Write GPU register / state
pub const GHCI_OP_BLIT: u6 = u6:2;            // 2D/3D blitter operation
pub const GHCI_OP_DRAW: u6 = u6:3;            // Graphics draw call
pub const GHCI_OP_DISPATCH: u6 = u6:4;        // Compute dispatch
pub const GHCI_OP_FENCE: u6 = u6:5;           // Emit completion fence
pub const GHCI_OP_WAIT_IDLE: u6 = u6:6;       // Wait for pipeline idle
pub const GHCI_OP_LOAD_CONST: u6 = u6:7;      // Load shader constants
pub const GHCI_OP_LOAD_PROGRAM: u6 = u6:8;    // Load shader program binary
pub const GHCI_OP_WAIT_FENCE: u6 = u6:9;      // Wait on fence value
pub const GHCI_OP_PERF_RESET: u6 = u6:10;     // Reset performance counters
pub const GHCI_OP_WAIT_VSYNC: u6 = u6:11;     // Wait for display vsync
pub const GHCI_OP_INVALIDATE: u6 = u6:12;     // Invalidate GPU caches
pub const GHCI_OP_RESULT: u6 = u6:13;         // Command result notification
pub const GHCI_OP_QUERY: u6 = u6:14;          // Hardware query / timestamp
pub const GHCI_OP_DISP_SET: u6 = u6:15;       // Display controller configuration
pub const GHCI_OP_FLIP: u6 = u6:16;           // Display buffer flip
pub const GHCI_OP_BIND_DESC: u6 = u6:23;      // Bind descriptor set

//
// GHCI Register & STATE Base Addresses (atg1_regs.vh)
//

pub const GHCI_CPFW_CTRL: u17 = u17:0x00170;    // Command processor FW control reg
pub const GHCI_CPFW_STATUS: u17 = u17:0x00174;  // Command processor FW status reg
pub const GHCI_CPFW_VERSION: u17 = u17:0x00178; // Command processor FW version reg
pub const GHCI_STATE_BASE: u17 = u17:0x01000;   // Base address of STATE register bank

pub const GHCI_S_BLT: u9 = u9:0x000;          // Blitter state block offset
pub const GHCI_S_VF: u9 = u9:0x020;           // Vertex fetch state block offset

//
// Format Type Constants & Format Info (atg_fmt_info.vh)
//

pub const ATG_FMT_UNORM: u3 = u3:0;           // Unsigned normalized [0, 1]
pub const ATG_FMT_SNORM: u3 = u3:1;           // Signed normalized [-1, 1]
pub const ATG_FMT_UINT: u3 = u3:2;            // Unsigned integer
pub const ATG_FMT_SINT: u3 = u3:3;            // Signed integer
pub const ATG_FMT_SFLOAT: u3 = u3:4;          // Signed IEEE-754 float
pub const ATG_FMT_SRGB: u3 = u3:5;            // sRGB nonlinear UNORM
pub const ATG_FMT_UFLOAT: u3 = u3:6;          // Unsigned float (B10G11R11)
pub const ATG_FMT_E5: u3 = u3:7;              // Shared exponent (E5B9G9R9)

pub const GHCI_FMT_B4G4R4A4_UNORM_P16: u8 = u8:0x01;    // 16-bit B4G4R4A4 UNORM
pub const GHCI_FMT_R5G6B5_UNORM_P16: u8 = u8:0x02;      // 16-bit R5G6B5 UNORM
pub const GHCI_FMT_A1R5G5B5_UNORM_P16: u8 = u8:0x03;    // 16-bit A1R5G5B5 UNORM
pub const GHCI_FMT_A2B10G10R10_UNORM_P32: u8 = u8:0x04; // 32-bit A2B10G10R10 UNORM
pub const GHCI_FMT_B10G11R11_UFLOAT_P32: u8 = u8:0x06;  // 32-bit B10G11R11 UFLOAT
pub const GHCI_FMT_E5B9G9R9_UFLOAT_P32: u8 = u8:0x07;  // 32-bit E5B9G9R9 UFLOAT
pub const GHCI_FMT_R8_UNORM: u8 = u8:0x10;              // 8-bit R8 UNORM
pub const GHCI_FMT_R8G8_UNORM: u8 = u8:0x18;            // 16-bit R8G8 UNORM
pub const GHCI_FMT_R8G8B8A8_UNORM: u8 = u8:0x20;        // 32-bit R8G8B8A8 UNORM
pub const GHCI_FMT_R8G8B8A8_SRGB: u8 = u8:0x24;         // 32-bit R8G8B8A8 sRGB
pub const GHCI_FMT_B8G8R8A8_UNORM: u8 = u8:0x25;        // 32-bit B8G8R8A8 UNORM
pub const GHCI_FMT_B8G8R8A8_SRGB: u8 = u8:0x26;         // 32-bit B8G8R8A8 sRGB
pub const GHCI_FMT_R16G16B16A16_SFLOAT: u8 = u8:0x34;   // 64-bit R16G16B16A16 SFLOAT
pub const GHCI_FMT_R32G32B32A32_SFLOAT: u8 = u8:0x44;   // 128-bit R32G32B32A32 SFLOAT
pub const GHCI_FMT_D16_UNORM: u8 = u8:0x50;             // 16-bit D16 UNORM depth
pub const GHCI_FMT_D32_SFLOAT: u8 = u8:0x51;            // 32-bit D32 SFLOAT depth
pub const GHCI_FMT_D24_UNORM_S8_UINT: u8 = u8:0x52;     // 32-bit D24 UNORM + S8 UINT

//
// Depth Compare Operators (atg_depth.vh, VkCompareOp)
//

pub const CMP_NEVER: u3 = u3:0;               // Always fail
pub const CMP_LESS: u3 = u3:1;                // Pass if a < b
pub const CMP_EQUAL: u3 = u3:2;               // Pass if a == b
pub const CMP_LESS_OR_EQUAL: u3 = u3:3;       // Pass if a <= b
pub const CMP_GREATER: u3 = u3:4;             // Pass if a > b
pub const CMP_NOT_EQUAL: u3 = u3:5;           // Pass if a != b
pub const CMP_GREATER_OR_EQUAL: u3 = u3:6;    // Pass if a >= b
pub const CMP_ALWAYS: u3 = u3:7;              // Always pass

//
// GSI-1 Shader ISA Constants (gsi1_isa.h)
//

pub const GSI1_STAGE_VERTEX: u2 = u2:0;       // Vertex shader stage
pub const GSI1_STAGE_FRAGMENT: u2 = u2:1;     // Fragment shader stage
pub const GSI1_STAGE_COMPUTE: u2 = u2:2;      // Compute shader stage

// ============================================================================
// Structs
// ============================================================================

//
// GHCI Packet Header
//

// Decoded 32-bit GHCI packet header (DWORD 0).
pub struct GhciPktHeader {
    pkt_class: u2,                      // Packet class (GHCI_PKT_CLASS_*)
    op: u6,                             // Opcode (GHCI_OP_*)
    tag: u8,                            // Command tag for fence/completion tracking
    flags: u8,                          // Packet control flags
    payload_dwords: u8,                 // Number of trailing payload DWORDs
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
// AMBA NoC (AMB) Interface & Flit Structures (am_amb_mux.v, am_amb_to_rt.v)
//

// AMBA NoC (AMB) client request channel payload.
pub struct AmbReq {
    write: bool,                        // True for write, false for read
    line: u27,                          // 32-byte aligned line address (addr[5:32])
    be: u32,                            // 32-bit byte enable mask
    wdata: u32[8],                      // 256-bit (32-byte) write line payload
    tag: u8,                            // 8-bit transaction tag
    chk: bool,                          // Session protection check enable
}

// AMBA NoC (AMB) client response channel payload.
pub struct AmbRsp {
    write: bool,                        // True for write response, false for read data
    tag: u8,                            // 8-bit echoed transaction tag
    rdata: u32[8],                      // 256-bit (32-byte) read line payload
    error: bool,                        // True on aperture or protection error
}

// AMBA NoC tree request header flit.
pub struct AmbFlitHeader {
    prio: bool,                         // Priority request flag (PRIO)
    write: bool,                        // True for write, false for read
    outside: bool,                      // True if line is outside VRAM window
    chk: bool,                          // Session protection check enable
    tag: u8,                            // 8-bit transaction tag
    client: u8,                         // Client ID (CLIENT)
    route: u8,                          // Tree router path bits (ROUTE)
    line: u27,                          // 32-byte aligned line address within window
    be: u32,                            // 32-bit byte enable mask
    tbl: bool,                          // Protection table write flag
    slot: u6,                           // 6-bit protection slot index
    client_hi: u4,                      // Extended client ID upper bits
    session: u4,                        // Session ID for protection check
    exec_type: u2,                      // Execution type
}

// AMBA NoC tree response flit.
pub struct AmbFlitRsp {
    write: bool,                        // True for write response, false for read data
    error: bool,                        // True on aperture or protection error
    tag: u8,                            // 8-bit transaction tag
    route: u8,                          // Tree router return path bits
    rdata: u32[8],                      // 256-bit (32-byte) read line payload
}

// ============================================================================
// Functions
// ============================================================================

//
// GHCI Packet & Fence Helpers
//

// Decode a 32-bit GHCI packet header DWORD into its constituent fields.
pub fn decode_ghci_pkt_header(dword0: u32) -> GhciPktHeader {
    GhciPktHeader {
        pkt_class: dword0[30:32],
        op: dword0[24:30],
        tag: dword0[16:24],
        flags: dword0[8:16],
        payload_dwords: dword0[0:8],
    }
}

// Encode GHCI packet header fields into a 32-bit DWORD.
pub fn encode_ghci_pkt_n(pkt_class: u2, op: u6, tag: u8, flags: u8, n: u8) -> u32 {
    ((pkt_class as u32) << u32:30) | ((op as u32) << u32:24) | ((tag as u32) << u32:16) |
    ((flags as u32) << u32:8) | (n as u32)
}

// Return true if fence value in memory has reached or passed target (wrap-safe).
pub fn ghci_fence_passed(mem: u32, value: u32) -> bool {
    let diff = (mem - value) as s32;
    diff >= s32:0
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
        line: u27:0,
        be: u32:0,
        wdata: u32[8]:[u32:0, ...],
        tag: u8:0,
        chk: false,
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

// Convert a 32-bit byte address to a 32-byte aligned AMB line address.
pub fn amb_addr_to_line(addr: u32) -> u27 {
    addr[5:32]
}

// Convert a 32-byte aligned AMB line address to a 32-bit byte address.
pub fn amb_line_to_addr(line: u27) -> u32 {
    (line as u32) << u32:5
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_ghci_pkt_header() {
    let dw = encode_ghci_pkt_n(GHCI_PKT_CLASS_STD, GHCI_OP_DRAW, u8:0xAB, u8:0x01, u8:0x04);
    let hdr = decode_ghci_pkt_header(dw);
    assert_eq(hdr.pkt_class, GHCI_PKT_CLASS_STD);
    assert_eq(hdr.op, GHCI_OP_DRAW);
    assert_eq(hdr.tag, u8:0xAB);
    assert_eq(hdr.flags, u8:0x01);
    assert_eq(hdr.payload_dwords, u8:0x04);
}

#[test]
fn test_ghci_fence_passed() {
    assert_eq(ghci_fence_passed(u32:10, u32:10), true);
    assert_eq(ghci_fence_passed(u32:11, u32:10), true);
    assert_eq(ghci_fence_passed(u32:9, u32:10), false);
    // Wrap-around: mem = 1, value = 0xFFFFFFFF
    assert_eq(ghci_fence_passed(u32:1, u32:0xFFFFFFFF), true);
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
    assert_eq(zr.line, u27:0);
    assert_eq(zr.be, u32:0);
    assert_eq(zr.tag, u8:0);
    assert_eq(zr.chk, false);

    let zsp = zero_amb_rsp();
    assert_eq(zsp.write, false);
    assert_eq(zsp.tag, u8:0);
    assert_eq(zsp.error, false);

    let line = amb_addr_to_line(u32:0x8000_1234);
    assert_eq(line, u27:0x0400_0091);
    assert_eq(amb_line_to_addr(line), u32:0x8000_1220);
}
