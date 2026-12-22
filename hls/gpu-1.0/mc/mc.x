// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Memory Controller (MC) Model

import common.gpu_types;

// ============================================================================
// Constants
// ============================================================================

//
// Memory Controller Client & Line Geometry Constants (spec/gpu/mc/atg_mc.md)
//

pub const MC_NUM_CLIENTS: u32 = u32:8;  // Total arbiter client slots
pub const MC_DC_CLIENT: u3 = u3:7;      // Display Controller client index
pub const MC_CP_CLIENT: u3 = u3:0;      // Command Processor client index
pub const MC_LINE_SHIFT: u32 = u32:5;   // Log2 of 32-byte AMB line size
pub const MC_LINE_BYTES: u32 = u32:32;  // AMB cache/memory line size in bytes
pub const MC_MAX_BURST: u8 = u8:8;      // Maximum AXI burst beat count

// ============================================================================
// Structs
// ============================================================================

//
// Addressing & Arbiter Structures
//

// Decoded DRAM physical address fields.
pub struct DramAddr {
    row: u16,                           // DRAM row address (addr[16:32])
    bank: u3,                           // DRAM bank index (addr[13:16])
    col: u7,                            // DRAM column address (addr[6:13])
    offset: u6,                         // Byte offset within 64B column (addr[0:6])
}

// Input vector to the 8-client MC arbiter.
pub struct McArbiterIn {
    req_valid: u8,                      // Request bitmask (1 bit per client, client 0 in bit 0)
    high_mask: u8,                      // Priority client bitmask (e.g. CP | DC)
    dc_urgent: bool,                    // DC AFIFO < 40%: hold non-DC clients
    dc_panic: bool,                     // DC AFIFO < 20%: zero-bubble preemption for DC
    quiesce: bool,                      // Hold non-exempt clients during quiesce
    quiesce_exempt: u8,                 // Exempt client bitmask (e.g. CP | DC)
}

// Combinational output of the 8-client MC arbiter.
pub struct McArbiterOut {
    grant_valid: bool,                  // True if a client was granted
    grant_client: u3,                   // Granted client index (0..7)
    next_rr_ptr: u3,                    // Updated round-robin pointer
}

// Incoming memory controller request packet.
pub struct McReq {
    req_valid: u8,                      // Pending client request bitmask
    high_mask: u8,                      // High-priority client bitmask
    dc_urgent: bool,                    // DC urgent watermark flag
    dc_panic: bool,                     // DC panic watermark flag
    write: bool,                        // True for write, false for read
    addr: u32,                          // 32-bit physical byte address
    tag: u8,                            // Caller transaction tag
    aperture_base: u32,                 // Valid address aperture inclusive base
    aperture_limit: u32,                // Valid address aperture exclusive limit
    local_base: u32,                    // Local VRAM base address
    local_bytes: u32,                   // Local VRAM byte size (0 = all local)
}

// Outgoing memory controller grant packet with decoded address and fault status.
pub struct McGrant {
    valid: bool,                        // True if request was granted
    client: u3,                         // Granted client index
    write: bool,                        // True for write, false for read
    aligned_line: u27,                  // 32-byte aligned line address (addr >> 5)
    axi_id: u1,                         // AXI master ID (0 = local VRAM, 1 = host memory)
    dram: DramAddr,                     // Decoded DRAM {row, bank, col, offset}
    fault: bool,                        // True on aperture violation
    tag: u8,                            // Echoed transaction tag
}

//
// Proc State Structure (McArbiterProc)
//

// Persistent arbiter state maintained across McArbiterProc cycles.
pub struct McArbiterState {
    rr_ptr: u3,                         // Current round-robin pointer
    grant_count: u32,                   // Cumulative non-faulting grant count
    fault_count: u32,                   // Cumulative aperture fault count
}

// ============================================================================
// Functions
// ============================================================================

//
// Address Alignment, Aperture & DRAM Decode Helpers
//

// Align byte address down to 32-byte line boundary and return line index.
pub fn align_line_addr(addr: u32) -> u27 {
    addr[5:32]
}

// Align byte address down to 32-byte boundary (byte address).
pub fn align_addr_32b(addr: u32) -> u32 {
    addr & u32:0xFFFFFFE0
}

// Align byte address down to 64-byte boundary (byte address).
pub fn align_addr_64b(addr: u32) -> u32 {
    addr & u32:0xFFFFFFC0
}

// Check whether addr is within [base, limit) (limit is exclusive).
pub fn aperture_check(addr: u32, base: u32, limit: u32) -> bool {
    (addr >= base) && (addr < limit)
}

// Determine AXI master ID: 0 for local VRAM, 1 for host memory.
pub fn classify_axi_id(addr: u32, local_base: u32, local_bytes: u32) -> u1 {
    if local_bytes == u32:0 {
        u1:0
    } else {
        let end = local_base + local_bytes;
        if (addr >= local_base) && (addr < end) { u1:0 } else { u1:1 }
    }
}

// Decode 32-bit physical address into DRAM {row[16], bank[3], col[7], offset[6]}.
pub fn decode_dram_addr(addr: u32) -> DramAddr {
    DramAddr {
        offset: addr[0:6],
        col: addr[6:13],
        bank: addr[13:16],
        row: addr[16:32],
    }
}

//
// Burst Coalescing & Round-Robin Arbitration (spec/gpu/mc/atg_mc_coalesce.md)
//

// Check if a new line request can coalesce into an active AXI burst within a 4 KiB page.
pub fn can_coalesce_burst(
    active_write: bool,
    active_line: u27,
    active_len: u8,
    new_write: bool,
    new_line: u27,
) -> bool {
    let same_dir = active_write == new_write;
    let within_max = active_len < (MC_MAX_BURST - u8:1);
    let expected_line = active_line + (active_len as u27) + u27:1;
    let is_seq = new_line == expected_line;
    // 4 KiB page = bits [12:32] of byte addr = bits [7:27] of 32-byte line addr
    let same_page = active_line[7:27] == new_line[7:27];
    same_dir && within_max && is_seq && same_page
}

// Round-robin selection over an 8-bit request mask starting at (rr_ptr + 1) mod 8.
pub fn rr_select_8(mask: u8, rr_ptr: u3) -> (bool, u3) {
    for (i, (found, winner)): (u32, (bool, u3)) in u32:0..u32:8 {
        let idx = ((rr_ptr as u4 + u4:1 + i as u4) & u4:7) as u3;
        let bit_set = ((mask >> (idx as u8)) & u8:1) != u8:0;
        if !found && bit_set {
            (true, idx)
        } else {
            (found, winner)
        }
    }((false, u3:0))
}

// Priority + Round-Robin + DC watermark preemption arbiter across 8 GPU clients.
pub fn arbitrate_mc(arb_in: McArbiterIn, rr_ptr: u3) -> McArbiterOut {
    let dc_mask = u8:1 << (MC_DC_CLIENT as u8);
    // Apply quiesce mask
    let q_mask = if arb_in.quiesce { arb_in.quiesce_exempt } else { u8:0xFF };
    // Apply DC urgent/panic preemption: hold non-DC clients
    let dc_hold_mask = if arb_in.dc_panic || arb_in.dc_urgent { dc_mask } else { u8:0xFF };
    let eligible = arb_in.req_valid & q_mask & dc_hold_mask;

    let high_eligible = eligible & arb_in.high_mask;
    let (high_hit, high_winner) = rr_select_8(high_eligible, rr_ptr);
    let (norm_hit, norm_winner) = rr_select_8(eligible, rr_ptr);

    if high_hit {
        McArbiterOut {
            grant_valid: true,
            grant_client: high_winner,
            next_rr_ptr: high_winner,
        }
    } else if norm_hit {
        McArbiterOut {
            grant_valid: true,
            grant_client: norm_winner,
            next_rr_ptr: norm_winner,
        }
    } else {
        McArbiterOut {
            grant_valid: false,
            grant_client: u3:0,
            next_rr_ptr: rr_ptr,
        }
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// McArbiterProc
//

// Stateful MC arbiter proc receiving McReq and emitting McGrant with fault checks.
pub proc McArbiterProc {
    req_in: chan<McReq> in;
    rsp_out: chan<McGrant> out;

    init {
        McArbiterState {
            rr_ptr: u3:7,
            grant_count: u32:0,
            fault_count: u32:0,
        }
    }

    config(req_in: chan<McReq> in, rsp_out: chan<McGrant> out) {
        (req_in, rsp_out)
    }

    next(state: McArbiterState) {
        let (tok, req) = recv(join(), req_in);
        let arb_in = McArbiterIn {
            req_valid: req.req_valid,
            high_mask: req.high_mask,
            dc_urgent: req.dc_urgent,
            dc_panic: req.dc_panic,
            quiesce: false,
            quiesce_exempt: u8:0x81,
        };
        let arb = arbitrate_mc(arb_in, state.rr_ptr);
        let in_aper = aperture_check(req.addr, req.aperture_base, req.aperture_limit);
        let fault = arb.grant_valid && !in_aper;

        let grant = McGrant {
            valid: arb.grant_valid,
            client: arb.grant_client,
            write: req.write,
            aligned_line: align_line_addr(req.addr),
            axi_id: classify_axi_id(req.addr, req.local_base, req.local_bytes),
            dram: decode_dram_addr(req.addr),
            fault: fault,
            tag: req.tag,
        };
        send(tok, rsp_out, grant);

        McArbiterState {
            rr_ptr: arb.next_rr_ptr,
            grant_count: if arb.grant_valid && !fault { state.grant_count + u32:1 } else { state.grant_count },
            fault_count: if fault { state.fault_count + u32:1 } else { state.fault_count },
        }
    }
}

//
// McAmbNocProc (AMBA NoC-facing Memory Controller proc)
//

// Stateful MC proc accepting AmbReq, running arbitrate_mc + aperture check, and emitting AmbRsp.
pub proc McAmbNocProc {
    amb_req_r: chan<gpu_types::AmbReq> in;
    amb_rsp_s: chan<gpu_types::AmbRsp> out;

    config(amb_req_r: chan<gpu_types::AmbReq> in, amb_rsp_s: chan<gpu_types::AmbRsp> out) {
        (amb_req_r, amb_rsp_s)
    }

    init {
        McArbiterState {
            rr_ptr: u3:7,
            grant_count: u32:0,
            fault_count: u32:0,
        }
    }

    next(state: McArbiterState) {
        let (tok, req) = recv(join(), amb_req_r);
        let arb_in = McArbiterIn {
            req_valid: u8:0b0001_0000,
            high_mask: u8:0b1000_0001,
            dc_urgent: false,
            dc_panic: false,
            quiesce: false,
            quiesce_exempt: u8:0b1000_0001,
        };
        let arb = arbitrate_mc(arb_in, state.rr_ptr);
        let addr = gpu_types::amb_line_to_addr(req.line);
        let in_aper = aperture_check(addr, u32:0x0000_0000, u32:0x1000_0000);
        let fault = arb.grant_valid && !in_aper;

        send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: req.write,
            tag: req.tag,
            rdata: if req.write { req.wdata } else { u32[8]:[u32:0, ...] },
            error: !arb.grant_valid || fault,
        });

        McArbiterState {
            rr_ptr: arb.next_rr_ptr,
            grant_count: if arb.grant_valid && !fault { state.grant_count + u32:1 } else { state.grant_count },
            fault_count: if fault { state.fault_count + u32:1 } else { state.fault_count },
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_mc_addr_align_and_dram_decode() {
    let addr = u32:0x1C00_203F;
    assert_eq(align_line_addr(addr), u27:0x00E0_0101);
    assert_eq(align_addr_32b(addr), u32:0x1C00_2020);
    assert_eq(align_addr_64b(addr), u32:0x1C00_2000);

    let dram = decode_dram_addr(u32:0x1234_A5C3);
    assert_eq(dram.offset, u6:0x03);
    assert_eq(dram.col, u7:0x17);
    assert_eq(dram.bank, u3:0x5);
    assert_eq(dram.row, u16:0x1234);
}

#[test]
fn test_mc_aperture_and_axi_id() {
    assert_eq(aperture_check(u32:0x1C00_0000, u32:0x1C00_0000, u32:0x2000_0000), true);
    assert_eq(aperture_check(u32:0x1FFF_FFE0, u32:0x1C00_0000, u32:0x2000_0000), true);
    assert_eq(aperture_check(u32:0x2000_0000, u32:0x1C00_0000, u32:0x2000_0000), false);
    assert_eq(aperture_check(u32:0x1BFF_FFE0, u32:0x1C00_0000, u32:0x2000_0000), false);

    assert_eq(classify_axi_id(u32:0x8000_1000, u32:0x8000_0000, u32:0x4000_0000), u1:0);
    assert_eq(classify_axi_id(u32:0x1C00_1000, u32:0x8000_0000, u32:0x4000_0000), u1:1);
}

#[test]
fn test_mc_coalesce_burst() {
    // 32-byte line 0x0000_0080 (byte addr 0x1000) + line 0x0000_0081 (byte addr 0x1020)
    assert_eq(can_coalesce_burst(false, u27:0x80, u8:0, false, u27:0x81), true);
    // Direction mismatch
    assert_eq(can_coalesce_burst(false, u27:0x80, u8:0, true, u27:0x81), false);
    // Non-sequential
    assert_eq(can_coalesce_burst(false, u27:0x80, u8:0, false, u27:0x82), false);
    // Crosses 4 KiB page boundary (line 0xFF -> 0x100)
    assert_eq(can_coalesce_burst(false, u27:0xFF, u8:0, false, u27:0x100), false);
    // Reaches MAX_BURST (len=7 already means 8 beats)
    assert_eq(can_coalesce_burst(false, u27:0x80, u8:7, false, u27:0x88), false);
}

#[test]
fn test_mc_arbiter_rr_and_preempt() {
    // Normal RR across clients 1, 2, 3
    let base_in = McArbiterIn {
        req_valid: u8:0b0000_1110,
        high_mask: u8:0b1000_0001, // CP(0) and DC(7)
        dc_urgent: false,
        dc_panic: false,
        quiesce: false,
        quiesce_exempt: u8:0b1000_0001,
    };
    let g0 = arbitrate_mc(base_in, u3:0);
    assert_eq(g0.grant_valid, true);
    assert_eq(g0.grant_client, u3:1);
    let g1 = arbitrate_mc(base_in, g0.next_rr_ptr);
    assert_eq(g1.grant_client, u3:2);
    let g2 = arbitrate_mc(base_in, g1.next_rr_ptr);
    assert_eq(g2.grant_client, u3:3);

    // High-priority DC (bit 7) preempts normal clients
    let hi_in = McArbiterIn { req_valid: u8:0b1000_1110, ..base_in };
    let gh = arbitrate_mc(hi_in, u3:0);
    assert_eq(gh.grant_valid, true);
    assert_eq(gh.grant_client, u3:7);

    // DC panic suppresses non-DC even if CP (bit 0, high_mask) is requesting
    let panic_in = McArbiterIn { req_valid: u8:0b0000_0001, dc_panic: true, ..base_in };
    let gp = arbitrate_mc(panic_in, u3:0);
    assert_eq(gp.grant_valid, false);
}

#[test_proc]
proc test_mc_arbiter_proc {
    terminator: chan<bool> out;
    req_p: chan<McReq> out;
    rsp_c: chan<McGrant> in;

    config(terminator: chan<bool> out) {
        let (req_p, req_c) = chan<McReq>("mc_req");
        let (rsp_p, rsp_c) = chan<McGrant>("mc_rsp");
        spawn McArbiterProc(req_c, rsp_p);
        (terminator, req_p, rsp_c)
    }

    init { () }

    next(_: ()) {
        // Request 1: clients 1 and 2, valid aperture, local memory
        let r1 = McReq {
            req_valid: u8:0b0000_0110,
            high_mask: u8:0b1000_0001,
            dc_urgent: false,
            dc_panic: false,
            write: false,
            addr: u32:0x8000_1040,
            tag: u8:0x11,
            aperture_base: u32:0x8000_0000,
            aperture_limit: u32:0x9000_0000,
            local_base: u32:0x8000_0000,
            local_bytes: u32:0x1000_0000,
        };
        let tok = send(join(), req_p, r1);
        let (tok, g1) = recv(tok, rsp_c);
        assert_eq(g1.valid, true);
        assert_eq(g1.client, u3:1);
        assert_eq(g1.axi_id, u1:0);
        assert_eq(g1.fault, false);
        assert_eq(g1.aligned_line, u27:0x0400_0082);

        // Request 2: same clients -> RR advances to client 2; out-of-aperture -> fault
        let r2 = McReq {
            addr: u32:0xA000_0000,
            tag: u8:0x22,
            ..r1
        };
        let tok = send(tok, req_p, r2);
        let (tok, g2) = recv(tok, rsp_c);
        assert_eq(g2.valid, true);
        assert_eq(g2.client, u3:2);
        assert_eq(g2.axi_id, u1:1);
        assert_eq(g2.fault, true);

        send(tok, terminator, true);
    }
}

#[test_proc]
proc test_mc_amb_noc_proc {
    terminator: chan<bool> out;
    req_s: chan<gpu_types::AmbReq> out;
    rsp_r: chan<gpu_types::AmbRsp> in;

    config(terminator: chan<bool> out) {
        let (req_s, req_r) = chan<gpu_types::AmbReq>("amb_req");
        let (rsp_s, rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
        spawn McAmbNocProc(req_r, rsp_s);
        (terminator, req_s, rsp_r)
    }

    init { () }

    next(_: ()) {
        let tok = send(join(), req_s, gpu_types::AmbReq {
            write: true,
            line: gpu_types::amb_addr_to_line(u32:0x0000_2080),
            be: u32:0xFFFF_FFFF,
            wdata: u32[8]:[u32:0xDEAD_BEEF, ...],
            tag: u8:0x07,
            chk: false,
        });
        let (tok, r1) = recv(tok, rsp_r);
        assert_eq(r1.write, true);
        assert_eq(r1.tag, u8:0x07);
        assert_eq(r1.error, false);

        // Out-of-aperture address (>= 0x1000_0000) -> error=true
        let tok = send(tok, req_s, gpu_types::AmbReq {
            write: false,
            line: gpu_types::amb_addr_to_line(u32:0x2000_0000),
            be: u32:0xFFFF_FFFF,
            wdata: u32[8]:[u32:0, ...],
            tag: u8:0x08,
            chk: false,
        });
        let (tok, r2) = recv(tok, rsp_r);
        assert_eq(r2.write, false);
        assert_eq(r2.tag, u8:0x08);
        assert_eq(r2.error, true);

        send(tok, terminator, true);
    }
}
