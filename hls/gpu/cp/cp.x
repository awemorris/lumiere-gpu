// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Command Processor (CP) Ring Fetch & Packet Dispatch Model

import common.gpu_types;

// ============================================================================
// Constants
// ============================================================================

//
// Target Execution Units (selected by CpDispatchOut.target_unit)
//

pub const CP_UNIT_NONE: u4 = u4:0;      // No target unit (NOP / PAD / idle)
pub const CP_UNIT_STATE: u4 = u4:1;     // Render/compute state register file
pub const CP_UNIT_BLT: u4 = u4:2;       // 2D/3D Blitter engine
pub const CP_UNIT_VF: u4 = u4:3;        // Vertex Fetch / Graphics draw pipeline
pub const CP_UNIT_SU: u4 = u4:4;        // Shader Unit / Compute dispatch
pub const CP_UNIT_FENCE: u4 = u4:5;     // Synchronization fence unit
pub const CP_UNIT_CTL: u4 = u4:6;       // Pipeline control / WAIT_IDLE
pub const CP_UNIT_CPU: u4 = u4:7;       // Host/embedded CPU coprocessor (Class V)
pub const CP_UNIT_FAULT: u4 = u4:8;     // Fault handler sink

//
// CP Fault Codes (atg_cp_ring.md / design §2.2)
//

pub const CP_FAULT_NONE: u4 = u4:0;           // No fault
pub const CP_FAULT_CLASS_V_NO_CPU: u4 = u4:2; // Class V packet when has_cpu=false
pub const CP_FAULT_RING_OVERRUN: u4 = u4:3;   // Packet spans past ring wptr
pub const CP_FAULT_ILLEGAL_OP: u4 = u4:4;     // Unsupported opcode or vendor class

// ============================================================================
// Structs
// ============================================================================

//
// Command Processor Input, Output, and State Structures
//

// Decoded dispatch signals and ring advancement produced per fetched packet.
pub struct CpDispatchOut {
    valid: bool,                        // True when a packet was fetched and decoded
    target_unit: u4,                    // Target execution unit (CP_UNIT_*)
    op: u6,                             // GHCI packet opcode
    tag: u8,                            // Packet sequence/completion tag
    total_dwords: u9,                   // Total packet length in dwords (1 + payload_dwords)
    kick_blt: bool,                     // Trigger BLT engine
    kick_draw: bool,                    // Trigger graphics draw pipeline
    kick_cs: bool,                      // Trigger compute shader dispatch
    write_state: bool,                  // Write state register file
    issue_fence: bool,                  // Issue synchronization fence
    wait_idle: bool,                    // Stall until pipeline idle
    skip_pad: bool,                     // Skip padding dwords
    to_cpu: bool,                       // Forward Class V packet to CPU
    fault: bool,                        // True if a CP fault occurred
    fault_kind: u4,                     // Fault code (CP_FAULT_*)
    rptr_after: u32,                    // Updated ring read pointer (in dwords)
    fetch_addr: u32,                    // Byte address where dword0 was fetched
}

// Input stimulus packet to CpFrontEndProc.
pub struct CpFrontEndIn {
    ring_base: u32,                     // Ring buffer base byte address
    ring_size: u32,                     // Ring size in dwords (e.g. 256, 1024)
    wptr: u32,                          // Host doorbell write pointer (in dwords)
    dword0: u32,                        // Fetched packet header dword
    has_cpu: bool,                      // HAS_CPU parameter (enables Class V packets)
    halt: bool,                         // Halt ring fetch when true
}

// Persistent state of CpFrontEndProc.
pub struct CpFrontEndState {
    rptr: u32,                          // Current ring read pointer (in dwords)
    retired_pkts: u32,                  // Cumulative non-faulting packets retired
    fault_count: u32,                   // Cumulative CP faults encountered
}

// ============================================================================
// Functions
// ============================================================================

//
// Circular Ring Buffer Addressing (spec/gpu/cp/atg_cp_ring.md)
//

// Return true if the circular ring buffer is empty (rptr == wptr).
pub fn ring_empty(rptr: u32, wptr: u32) -> bool {
    rptr == wptr
}

// Compute available dwords in circular ring buffer of size [ring_size] dwords.
pub fn ring_available_dwords(rptr: u32, wptr: u32, ring_size: u32) -> u32 {
    if ring_size == u32:0 {
        u32:0
    } else if wptr >= rptr {
        wptr - rptr
    } else {
        (ring_size - rptr) + wptr
    }
}

// Advance circular ring pointer by [delta] dwords with wrap-around at [ring_size].
pub fn ring_advance_ptr(ptr: u32, delta: u32, ring_size: u32) -> u32 {
    if ring_size == u32:0 {
        u32:0
    } else {
        let sum = ptr + delta;
        if sum >= ring_size { sum - ring_size } else { sum }
    }
}

// Compute GPU byte address of ring entry at [rptr] dwords.
pub fn ring_fetch_addr(ring_base: u32, rptr: u32) -> u32 {
    ring_base + (rptr << u32:2)
}

//
// GHCI Packet Header Decode & Dispatch (spec/gpu/cp/atg_cp.md)
//

// Decode a 32-bit GHCI packet header and classify dispatch signals.
pub fn dispatch_ghci_packet(dword0: u32, has_cpu: bool) -> CpDispatchOut {
    let hdr = gpu_types::decode_ghci_pkt_header(dword0);
    let total_dw = (hdr.payload_dwords as u9) + u9:1;

    if hdr.pkt_class == gpu_types::GHCI_PKT_CLASS_PAD {
        CpDispatchOut {
            valid: true,
            target_unit: CP_UNIT_NONE,
            op: hdr.op,
            tag: hdr.tag,
            total_dwords: total_dw,
            kick_blt: false,
            kick_draw: false,
            kick_cs: false,
            write_state: false,
            issue_fence: false,
            wait_idle: false,
            skip_pad: true,
            to_cpu: false,
            fault: false,
            fault_kind: CP_FAULT_NONE,
            rptr_after: u32:0,
            fetch_addr: u32:0,
        }
    } else if hdr.pkt_class == gpu_types::GHCI_PKT_CLASS_V {
        let fault = !has_cpu;
        CpDispatchOut {
            valid: true,
            target_unit: if has_cpu { CP_UNIT_CPU } else { CP_UNIT_FAULT },
            op: hdr.op,
            tag: hdr.tag,
            total_dwords: total_dw,
            kick_blt: false,
            kick_draw: false,
            kick_cs: false,
            write_state: false,
            issue_fence: false,
            wait_idle: false,
            skip_pad: false,
            to_cpu: has_cpu,
            fault: fault,
            fault_kind: if fault { CP_FAULT_CLASS_V_NO_CPU } else { CP_FAULT_NONE },
            rptr_after: u32:0,
            fetch_addr: u32:0,
        }
    } else if hdr.pkt_class == gpu_types::GHCI_PKT_CLASS_STD {
        let (unit, k_blt, k_draw, k_cs, w_st, i_fnce, w_idle, flt) = match hdr.op {
            u6:0 => (CP_UNIT_NONE,  false, false, false, false, false, false, false), // NOP
            u6:1 => (CP_UNIT_STATE, false, false, false, true,  false, false, false), // SET_REG
            u6:2 => (CP_UNIT_BLT,   true,  false, false, false, false, false, false), // BLIT
            u6:3 => (CP_UNIT_VF,    false, true,  false, false, false, false, false), // DRAW
            u6:4 => (CP_UNIT_SU,    false, false, true,  false, false, false, false), // DISPATCH
            u6:5 => (CP_UNIT_FENCE, false, false, false, false, true,  false, false), // FENCE
            u6:6 => (CP_UNIT_CTL,   false, false, false, false, false, true,  false), // WAIT_IDLE
            _    => (CP_UNIT_FAULT, false, false, false, false, false, false, true),
        };
        CpDispatchOut {
            valid: true,
            target_unit: unit,
            op: hdr.op,
            tag: hdr.tag,
            total_dwords: total_dw,
            kick_blt: k_blt,
            kick_draw: k_draw,
            kick_cs: k_cs,
            write_state: w_st,
            issue_fence: i_fnce,
            wait_idle: w_idle,
            skip_pad: false,
            to_cpu: false,
            fault: flt,
            fault_kind: if flt { CP_FAULT_ILLEGAL_OP } else { CP_FAULT_NONE },
            rptr_after: u32:0,
            fetch_addr: u32:0,
        }
    } else {
        // GHCI_PKT_CLASS_VENDOR
        CpDispatchOut {
            valid: true,
            target_unit: CP_UNIT_FAULT,
            op: hdr.op,
            tag: hdr.tag,
            total_dwords: total_dw,
            kick_blt: false,
            kick_draw: false,
            kick_cs: false,
            write_state: false,
            issue_fence: false,
            wait_idle: false,
            skip_pad: false,
            to_cpu: false,
            fault: true,
            fault_kind: CP_FAULT_ILLEGAL_OP,
            rptr_after: u32:0,
            fetch_addr: u32:0,
        }
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// CpFrontEndProc
//

// Command Processor ring-fetch and GHCI packet dispatch proc.
pub proc CpFrontEndProc {
    cmd_in: chan<CpFrontEndIn> in;
    disp_out: chan<CpDispatchOut> out;

    init {
        CpFrontEndState {
            rptr: u32:0,
            retired_pkts: u32:0,
            fault_count: u32:0,
        }
    }

    config(cmd_in: chan<CpFrontEndIn> in, disp_out: chan<CpDispatchOut> out) {
        (cmd_in, disp_out)
    }

    next(state: CpFrontEndState) {
        let (tok, cmd) = recv(join(), cmd_in);
        let fetch_addr = ring_fetch_addr(cmd.ring_base, state.rptr);
        let avail = ring_available_dwords(state.rptr, cmd.wptr, cmd.ring_size);

        if cmd.halt || ring_empty(state.rptr, cmd.wptr) {
            let idle_out = CpDispatchOut {
                valid: false,
                target_unit: CP_UNIT_NONE,
                op: u6:0,
                tag: u8:0,
                total_dwords: u9:0,
                kick_blt: false,
                kick_draw: false,
                kick_cs: false,
                write_state: false,
                issue_fence: false,
                wait_idle: false,
                skip_pad: false,
                to_cpu: false,
                fault: false,
                fault_kind: CP_FAULT_NONE,
                rptr_after: state.rptr,
                fetch_addr: fetch_addr,
            };
            send(tok, disp_out, idle_out);
            state
        } else {
            let dec = dispatch_ghci_packet(cmd.dword0, cmd.has_cpu);
            let need_dw = dec.total_dwords as u32;
            if need_dw > avail {
                // Packet crosses past WPTR -> ring overrun fault
                let ov_out = CpDispatchOut {
                    fault: true,
                    fault_kind: CP_FAULT_RING_OVERRUN,
                    target_unit: CP_UNIT_FAULT,
                    rptr_after: state.rptr,
                    fetch_addr: fetch_addr,
                    ..dec
                };
                send(tok, disp_out, ov_out);
                CpFrontEndState {
                    fault_count: state.fault_count + u32:1,
                    ..state
                }
            } else {
                let next_rptr = ring_advance_ptr(state.rptr, need_dw, cmd.ring_size);
                let disp_res = CpDispatchOut {
                    rptr_after: next_rptr,
                    fetch_addr: fetch_addr,
                    ..dec
                };
                send(tok, disp_out, disp_res);
                CpFrontEndState {
                    rptr: next_rptr,
                    retired_pkts: if !dec.fault { state.retired_pkts + u32:1 } else { state.retired_pkts },
                    fault_count: if dec.fault { state.fault_count + u32:1 } else { state.fault_count },
                }
            }
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_cp_ring_ptr_wrap() {
    let ring_size = u32:64;
    assert_eq(ring_empty(u32:10, u32:10), true);
    assert_eq(ring_available_dwords(u32:10, u32:25, ring_size), u32:15);
    // Wrapped: rptr = 60, wptr = 4 -> 4 + 4 = 8 dwords
    assert_eq(ring_available_dwords(u32:60, u32:4, ring_size), u32:8);
    // Advance across wrap boundary: 60 + 6 = 66 -> 2
    assert_eq(ring_advance_ptr(u32:60, u32:6, ring_size), u32:2);
    assert_eq(ring_fetch_addr(u32:0x1000_0000, u32:12), u32:0x1000_0030);
}

#[test]
fn test_cp_packet_dispatch() {
    let dw_nop = gpu_types::encode_ghci_pkt_n(gpu_types::GHCI_PKT_CLASS_STD, gpu_types::GHCI_OP_NOP, u8:1, u8:0, u8:0);
    let d_nop = dispatch_ghci_packet(dw_nop, true);
    assert_eq(d_nop.target_unit, CP_UNIT_NONE);
    assert_eq(d_nop.total_dwords, u9:1);
    assert_eq(d_nop.fault, false);

    let dw_reg = gpu_types::encode_ghci_pkt_n(gpu_types::GHCI_PKT_CLASS_STD, gpu_types::GHCI_OP_SET_REG, u8:2, u8:0, u8:2);
    let d_reg = dispatch_ghci_packet(dw_reg, true);
    assert_eq(d_reg.write_state, true);
    assert_eq(d_reg.total_dwords, u9:3);

    let dw_draw = gpu_types::encode_ghci_pkt_n(gpu_types::GHCI_PKT_CLASS_STD, gpu_types::GHCI_OP_DRAW, u8:3, u8:0, u8:3);
    assert_eq(dispatch_ghci_packet(dw_draw, true).kick_draw, true);

    let dw_cs = gpu_types::encode_ghci_pkt_n(gpu_types::GHCI_PKT_CLASS_STD, gpu_types::GHCI_OP_DISPATCH, u8:4, u8:0, u8:3);
    assert_eq(dispatch_ghci_packet(dw_cs, true).kick_cs, true);

    let dw_blt = gpu_types::encode_ghci_pkt_n(gpu_types::GHCI_PKT_CLASS_STD, gpu_types::GHCI_OP_BLIT, u8:5, u8:0, u8:4);
    assert_eq(dispatch_ghci_packet(dw_blt, true).kick_blt, true);

    let dw_fence = gpu_types::encode_ghci_pkt_n(gpu_types::GHCI_PKT_CLASS_STD, gpu_types::GHCI_OP_FENCE, u8:6, u8:0, u8:2);
    assert_eq(dispatch_ghci_packet(dw_fence, true).issue_fence, true);

    let dw_wait = gpu_types::encode_ghci_pkt_n(gpu_types::GHCI_PKT_CLASS_STD, gpu_types::GHCI_OP_WAIT_IDLE, u8:7, u8:0, u8:0);
    assert_eq(dispatch_ghci_packet(dw_wait, true).wait_idle, true);

    let dw_v = gpu_types::encode_ghci_pkt_n(gpu_types::GHCI_PKT_CLASS_V, u6:0, u8:8, u8:0, u8:1);
    assert_eq(dispatch_ghci_packet(dw_v, true).to_cpu, true);
    assert_eq(dispatch_ghci_packet(dw_v, false).fault, true);
}

#[test_proc]
proc test_cp_frontend_proc {
    terminator: chan<bool> out;
    cmd_p: chan<CpFrontEndIn> out;
    disp_c: chan<CpDispatchOut> in;

    config(terminator: chan<bool> out) {
        let (cmd_p, cmd_c) = chan<CpFrontEndIn>("cp_cmd");
        let (disp_p, disp_c) = chan<CpDispatchOut>("cp_disp");
        spawn CpFrontEndProc(cmd_c, disp_p);
        (terminator, cmd_p, disp_c)
    }

    init { () }

    next(_: ()) {
        // Ring of 16 dwords at 0x2000_0000, wptr = 14
        let dw_set = gpu_types::encode_ghci_pkt_n(gpu_types::GHCI_PKT_CLASS_STD, gpu_types::GHCI_OP_SET_REG, u8:0x10, u8:0, u8:9);
        let c1 = CpFrontEndIn {
            ring_base: u32:0x2000_0000,
            ring_size: u32:16,
            wptr: u32:14,
            dword0: dw_set,
            has_cpu: true,
            halt: false,
        };
        let tok = send(join(), cmd_p, c1);
        let (tok, d1) = recv(tok, disp_c);
        assert_eq(d1.valid, true);
        assert_eq(d1.write_state, true);
        assert_eq(d1.rptr_after, u32:10);
        assert_eq(d1.fetch_addr, u32:0x2000_0000);

        // Next packet: DRAW with 7 payload dwords (8 total), wptr wrapped to 4 (avail = 6 + 4 = 10)
        // rptr=10 + 8 = 18 -> wraps to 2!
        let dw_draw = gpu_types::encode_ghci_pkt_n(gpu_types::GHCI_PKT_CLASS_STD, gpu_types::GHCI_OP_DRAW, u8:0x11, u8:0, u8:7);
        let c2 = CpFrontEndIn {
            wptr: u32:4,
            dword0: dw_draw,
            ..c1
        };
        let tok = send(tok, cmd_p, c2);
        let (tok, d2) = recv(tok, disp_c);
        assert_eq(d2.valid, true);
        assert_eq(d2.kick_draw, true);
        assert_eq(d2.rptr_after, u32:2);
        assert_eq(d2.fetch_addr, u32:0x2000_0028);

        send(tok, terminator, true);
    }
}
