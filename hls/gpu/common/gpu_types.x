// Lumiere GPU - Common Types, Constants, and GHCI/GSI1 Definitions
// Ported from include/ghci_packets.h, include/atg1_regs.vh,
// include/atg_fmt_info.vh, include/atg_depth.vh, include/gsi1_isa.h

// ============================================================================
// GHCI Packet Envelope Constants (ghci_packets.h)
// ============================================================================
pub const GHCI_PKT_CLASS_STD: u2 = u2:0;
pub const GHCI_PKT_CLASS_VENDOR: u2 = u2:1;
pub const GHCI_PKT_CLASS_V: u2 = u2:2;
pub const GHCI_PKT_CLASS_PAD: u2 = u2:3;

pub const GHCI_OP_NOP: u6 = u6:0;
pub const GHCI_OP_SET_REG: u6 = u6:1;
pub const GHCI_OP_BLIT: u6 = u6:2;
pub const GHCI_OP_DRAW: u6 = u6:3;
pub const GHCI_OP_DISPATCH: u6 = u6:4;
pub const GHCI_OP_FENCE: u6 = u6:5;
pub const GHCI_OP_WAIT_IDLE: u6 = u6:6;
pub const GHCI_OP_LOAD_CONST: u6 = u6:7;
pub const GHCI_OP_LOAD_PROGRAM: u6 = u6:8;
pub const GHCI_OP_WAIT_FENCE: u6 = u6:9;
pub const GHCI_OP_PERF_RESET: u6 = u6:10;
pub const GHCI_OP_WAIT_VSYNC: u6 = u6:11;
pub const GHCI_OP_INVALIDATE: u6 = u6:12;
pub const GHCI_OP_RESULT: u6 = u6:13;
pub const GHCI_OP_QUERY: u6 = u6:14;
pub const GHCI_OP_DISP_SET: u6 = u6:15;
pub const GHCI_OP_FLIP: u6 = u6:16;
pub const GHCI_OP_BIND_DESC: u6 = u6:23;

pub struct GhciPktHeader {
    pkt_class: u2,
    op: u6,
    tag: u8,
    flags: u8,
    payload_dwords: u8,
}

pub fn decode_ghci_pkt_header(dword0: u32) -> GhciPktHeader {
    GhciPktHeader {
        pkt_class: dword0[30:32],
        op: dword0[24:30],
        tag: dword0[16:24],
        flags: dword0[8:16],
        payload_dwords: dword0[0:8],
    }
}

pub fn encode_ghci_pkt_n(pkt_class: u2, op: u6, tag: u8, flags: u8, n: u8) -> u32 {
    ((pkt_class as u32) << u32:30) | ((op as u32) << u32:24) | ((tag as u32) << u32:16) |
    ((flags as u32) << u32:8) | (n as u32)
}

pub fn ghci_fence_passed(mem: u32, value: u32) -> bool {
    let diff = (mem - value) as s32;
    diff >= s32:0
}

// ============================================================================
// GHCI Register & STATE Base Addresses (atg1_regs.vh)
// ============================================================================
pub const GHCI_CPFW_CTRL: u17 = u17:0x00170;
pub const GHCI_CPFW_STATUS: u17 = u17:0x00174;
pub const GHCI_CPFW_VERSION: u17 = u17:0x00178;
pub const GHCI_STATE_BASE: u17 = u17:0x01000;

pub const GHCI_S_BLT: u9 = u9:0x000;
pub const GHCI_S_VF: u9 = u9:0x020;

// ============================================================================
// Format Type Constants & Format Info (atg_fmt_info.vh)
// ============================================================================
pub const ATG_FMT_UNORM: u3 = u3:0;
pub const ATG_FMT_SNORM: u3 = u3:1;
pub const ATG_FMT_UINT: u3 = u3:2;
pub const ATG_FMT_SINT: u3 = u3:3;
pub const ATG_FMT_SFLOAT: u3 = u3:4;
pub const ATG_FMT_SRGB: u3 = u3:5;
pub const ATG_FMT_UFLOAT: u3 = u3:6;  // B10G11R11
pub const ATG_FMT_E5: u3 = u3:7;      // E5B9G9R9

pub const GHCI_FMT_B4G4R4A4_UNORM_P16: u8 = u8:0x01;
pub const GHCI_FMT_R5G6B5_UNORM_P16: u8 = u8:0x02;
pub const GHCI_FMT_A1R5G5B5_UNORM_P16: u8 = u8:0x03;
pub const GHCI_FMT_A2B10G10R10_UNORM_P32: u8 = u8:0x04;
pub const GHCI_FMT_B10G11R11_UFLOAT_P32: u8 = u8:0x06;
pub const GHCI_FMT_E5B9G9R9_UFLOAT_P32: u8 = u8:0x07;
pub const GHCI_FMT_R8_UNORM: u8 = u8:0x10;
pub const GHCI_FMT_R8G8_UNORM: u8 = u8:0x18;
pub const GHCI_FMT_R8G8B8A8_UNORM: u8 = u8:0x20;
pub const GHCI_FMT_R8G8B8A8_SRGB: u8 = u8:0x24;
pub const GHCI_FMT_B8G8R8A8_UNORM: u8 = u8:0x25;
pub const GHCI_FMT_B8G8R8A8_SRGB: u8 = u8:0x26;
pub const GHCI_FMT_R16G16B16A16_SFLOAT: u8 = u8:0x34;
pub const GHCI_FMT_R32G32B32A32_SFLOAT: u8 = u8:0x44;
pub const GHCI_FMT_D16_UNORM: u8 = u8:0x50;
pub const GHCI_FMT_D32_SFLOAT: u8 = u8:0x51;
pub const GHCI_FMT_D24_UNORM_S8_UINT: u8 = u8:0x52;

// ============================================================================
// Depth Compare (atg_depth.vh) - VkCompareOp
// ============================================================================
pub const CMP_NEVER: u3 = u3:0;
pub const CMP_LESS: u3 = u3:1;
pub const CMP_EQUAL: u3 = u3:2;
pub const CMP_LESS_OR_EQUAL: u3 = u3:3;
pub const CMP_GREATER: u3 = u3:4;
pub const CMP_NOT_EQUAL: u3 = u3:5;
pub const CMP_GREATER_OR_EQUAL: u3 = u3:6;
pub const CMP_ALWAYS: u3 = u3:7;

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

// ============================================================================
// Common Pixel & Color Types
// ============================================================================
pub struct RgbaF32 {
    r: u32,
    g: u32,
    b: u32,
    a: u32,
}

pub struct RgbaU8 {
    r: u8,
    g: u8,
    b: u8,
    a: u8,
}

pub struct RgbaU16 {
    r: u16,
    g: u16,
    b: u16,
    a: u16,
}

// ============================================================================
// GSI-1 Shader ISA Constants (gsi1_isa.h)
// ============================================================================
pub const GSI1_STAGE_VERTEX: u2 = u2:0;
pub const GSI1_STAGE_FRAGMENT: u2 = u2:1;
pub const GSI1_STAGE_COMPUTE: u2 = u2:2;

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
