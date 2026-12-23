// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Memory Controller (MC) Model (atg_mc_arb, atg_mc_prot, atg_mc_cnt, atg_mc_l2, atg_mc_atom)

import common.gpu_types;
import mmu.mmu;

// ============================================================================
// Constants
// ============================================================================

//
// Memory Controller Client & Line Geometry Constants (atg1.md §3.2, §5.10)
//

pub const MC_NUM_CLIENTS: u32 = u32:8;                          // Base arbiter client slots (0..7)
pub const MC_CP_CLIENT: u3 = u3:0;                              // Command Processor client index (C_CP)
pub const MC_DC_CLIENT: u3 = u3:7;                              // Display Controller client index (C_DC)
pub const MC_ATOM_CLIENT: u3 = u3:6;                            // Atomic RMW Unit client index (C_ATOM)
pub const MC_LINE_SHIFT: u32 = gpu_types::CFG_LINE_SHIFT as u32;// Log2 of AMB line size (5=32B, 6=64B)
pub const MC_LINE_BYTES: u32 = gpu_types::CFG_LINE_BYTES as u32;// AMB cache/memory line size in bytes
pub const MC_MAX_BURST: u8 = u8:8;                              // Maximum AXI burst beat count

// ============================================================================
// Structs
// ============================================================================

//
// Addressing, Arbiter, Counter & L2 Cache Structures
//

// Decoded DRAM physical address fields.
pub struct DramAddr {
    row: u24,                           // DRAM row address (addr[16:40])
    bank: u3,                           // DRAM bank index (addr[13:16])
    col: u7,                            // DRAM column address (addr[6:13])
    offset: u6,                         // Byte offset within 64B column (addr[0:6])
}

// Input vector to the 8-client MC arbiter.
pub struct McArbiterIn {
    req_valid: u8,                      // Request bitmask (1 bit per client, client 0 in bit 0)
    high_mask: u8,                      // Priority client bitmask (CP | DC)
    dc_urgent: bool,                    // DC AFIFO < 40%: hold non-DC/non-CP clients if DC active
    dc_panic: bool,                     // DC AFIFO < 20%: zero-bubble preemption for DC if DC active
    quiesce: bool,                      // Hold non-exempt clients during quiesce
    quiesce_exempt: u8,                 // Exempt client bitmask (CP | DC)
}

// Combinational output of the 8-client MC arbiter.
pub struct McArbiterOut {
    grant_valid: bool,                  // True if a client was granted
    grant_client: u3,                   // Granted client index (0..7)
    next_rr_ptr: u3,                    // Updated round-robin pointer
}

// Incoming memory controller request packet (64-bit PA).
pub struct McReq {
    req_valid: u8,                      // Pending client request bitmask
    high_mask: u8,                      // High-priority client bitmask
    dc_urgent: bool,                    // DC urgent watermark flag
    dc_panic: bool,                     // DC panic watermark flag
    write: bool,                        // True for write, false for read
    addr: u64,                          // 40..48-bit physical byte address
    tag: u8,                            // Caller transaction tag
    aperture_base: u64,                 // Valid address aperture inclusive base
    aperture_limit: u64,                // Valid address aperture exclusive limit
    local_base: u64,                    // Local VRAM base address
    local_bytes: u64,                   // Local VRAM byte size (0 = all local)
}

// Outgoing memory controller grant packet with decoded address and fault status.
pub struct McGrant {
    valid: bool,                        // True if request was granted
    client: u3,                         // Granted client index
    write: bool,                        // True for write, false for read
    aligned_line: u35,                  // 32-byte aligned line address (addr[5:40])
    axi_id: u1,                         // AXI master ID (0 = local VRAM, 1 = host memory)
    dram: DramAddr,                     // Decoded DRAM {row, bank, col, offset}
    fault: bool,                        // True on aperture violation
    tag: u8,                            // Echoed transaction tag
}

// atg_mc_cnt in-flight transaction counters for quiesce/reset drain.
pub struct McCntState {
    axi_inflight: u8,                   // Outstanding external AXI4 transactions
    unit_inflight: u8,                  // Outstanding non-exempt unit transactions
    chk_inflight: u8,                   // Outstanding PROT-checked transactions
}

// atg_mc_prot PLB (Protection Lookaside Buffer) entry (1 line = 32 granules).
pub struct McProtPlbEntry {
    valid: bool,                        // Entry valid
    base_granule: u28,                  // 4 KiB granule base >> 5
    tbl_bytes: u8[32],                  // 32 cached PROT_TABLE bytes
}

// Runtime configuration for McAmbNocProc (aperture, PROT, quiesce).
pub struct McCtrlCfg {
    client_id: u8,                      // AMB client ID (C_CP..C_SU)
    aperture_base: u64,                 // Valid physical aperture base
    aperture_limit: u64,                // Valid physical aperture exclusive limit
    local_base: u64,                    // Local VRAM base
    local_bytes: u64,                   // Local VRAM size
    prot_enable: bool,                  // Non-MMU PROT active
    prot_table_base: u64,               // PROT_TABLE physical base (4 KiB aligned)
    prot_table_bytes: u32,              // PROT_TABLE size in bytes
    quiesce: bool,                      // CP quiesce active (blocks non-exempt clients)
    is_protected_session: bool,         // Active session PROTECTED flag
    is_protected_page: bool,            // Target granule PROTECTED flag
}

// Persistent state for McAmbNocProc (PLB cache + inflight counters).
pub struct McNocState {
    plb: McProtPlbEntry,                // Cached 32-granule PROT_TABLE PLB entry
    cnt: McCntState,                    // In-flight AXI/unit/check counters
}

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

// Align 64-bit physical byte address down to 32-byte line boundary and return 35-bit line index.
pub fn align_line_addr(addr: u64) -> u35 {
    addr[5:40]
}

// Align byte address down to 32-byte boundary (byte address).
pub fn align_addr_32b(addr: u64) -> u64 {
    addr & u64:0xFFFFFFFF_FFFFFFE0
}

// Align byte address down to 64-byte boundary (byte address).
pub fn align_addr_64b(addr: u64) -> u64 {
    addr & u64:0xFFFFFFFF_FFFFFFC0
}

// Check whether 64-bit PA is within [base, limit) (limit is exclusive).
pub fn aperture_check(addr: u64, base: u64, limit: u64) -> bool {
    (addr >= base) && (addr < limit)
}

// Determine AXI master ID: 0 for local VRAM, 1 for host memory (overflow-safe 64-bit diff).
pub fn classify_axi_id(addr: u64, local_base: u64, local_bytes: u64) -> u1 {
    if local_bytes == u64:0 {
        u1:0
    } else if (addr >= local_base) && ((addr - local_base) < local_bytes) {
        u1:0
    } else {
        u1:1
    }
}

// Decode 40-bit physical address into DRAM {row[24], bank[3], col[7], offset[6]}.
pub fn decode_dram_addr(addr: u64) -> DramAddr {
    DramAddr {
        offset: addr[0:6],
        col: addr[6:13],
        bank: addr[13:16],
        row: addr[16:40],
    }
}

// Compute burst count (1..8 beats of 32 bytes) and total byte length.
pub fn mc_burst_beats(byte_len: u16) -> u8 {
    let lines = (byte_len + u16:31) >> u16:5;
    if lines == u16:0 { u8:1 }
    else if lines > (MC_MAX_BURST as u16) { MC_MAX_BURST }
    else { lines as u8 }
}

//
// atg_mc_cnt & atg_mc_atom Helpers (atg1.md §5.10)
//

// Return true when MC is idle for quiesce/reset (ignores QUIESCE_EXEMPT clients CP and DC).
pub fn mc_cnt_is_idle(cnt: McCntState) -> bool {
    (cnt.unit_inflight == u8:0) && (cnt.chk_inflight == u8:0)
}

// Execute 32-bit atomic RMW operation (ops 0..10: AND/OR/XOR/EXCH/ADD/SUB/SMAX/SMIN/UMAX/UMIN/CMPXCHG).
pub fn mc_atom_rmw32(old_val: u32, operand: u32, op: u4, cmp_val: u32) -> u32 {
    match op {
        u4:0 => old_val & operand,
        u4:1 => old_val | operand,
        u4:2 => old_val ^ operand,
        u4:3 => operand,
        u4:4 => old_val + operand,
        u4:5 => old_val - operand,
        u4:6 => if (old_val as s32) > (operand as s32) { old_val } else { operand },
        u4:7 => if (old_val as s32) < (operand as s32) { old_val } else { operand },
        u4:8 => if old_val > operand { old_val } else { operand },
        u4:9 => if old_val < operand { old_val } else { operand },
        _ => if old_val == cmp_val { operand } else { old_val },
    }
}

// Decode active 32-bit word index [0..7] from 32-bit byte-enable mask.
pub fn mc_be_word_idx(be: u32) -> u3 {
    if (be & u32:0x0000_000F) != u32:0 { u3:0 }
    else if (be & u32:0x0000_00F0) != u32:0 { u3:1 }
    else if (be & u32:0x0000_0F00) != u32:0 { u3:2 }
    else if (be & u32:0x0000_F000) != u32:0 { u3:3 }
    else if (be & u32:0x000F_0000) != u32:0 { u3:4 }
    else if (be & u32:0x00F0_0000) != u32:0 { u3:5 }
    else if (be & u32:0x0F00_0000) != u32:0 { u3:6 }
    else { u3:7 }
}

//
// Arbiter Logic (atg_mc_arb: DC Preemption + Priority + Round-Robin)
//

// Select the first set bit in mask starting at rr_ptr (mod 8).
fn rr_pick_from(mask: u8, rr_ptr: u3) -> (bool, u3) {
    let (found, idx) = for (off, acc): (u32, (bool, u3)) in u32:0..MC_NUM_CLIENTS {
        let (done, cur_idx) = acc;
        let cand = (rr_ptr + (off as u3)) & u3:7;
        let bit = ((mask >> (cand as u8)) & u8:1) != u8:0;
        if !done && bit {
            (true, cand)
        } else {
            (done, cur_idx)
        }
    }((false, u3:0));
    (found, idx)
}

// Arbitrate among 8 MC clients: dc_panic/dc_urgent (when DC active), quiesce, high_mask, and RR.
pub fn mc_arbitrate(arb_in: McArbiterIn, rr_ptr: u3) -> McArbiterOut {
    let dc_bit = u8:1 << (MC_DC_CLIENT as u8);
    let cp_bit = u8:1 << (MC_CP_CLIENT as u8);
    let dc_active = (arb_in.req_valid & dc_bit) != u8:0;

    // atg1.md §3.3: dc_urgent holds ~((1<<RC)|1) when DC active; dc_panic holds ~(1<<RC) when DC active
    let dc_hold_mask = if dc_active && arb_in.dc_panic {
        dc_bit
    } else if dc_active && arb_in.dc_urgent {
        dc_bit | cp_bit
    } else {
        u8:0xFF
    };

    let q_mask = if arb_in.quiesce { arb_in.quiesce_exempt } else { u8:0xFF };
    let eligible = arb_in.req_valid & dc_hold_mask & q_mask;

    if eligible == u8:0 {
        McArbiterOut { grant_valid: false, grant_client: u3:0, next_rr_ptr: rr_ptr }
    } else {
        let hi_elig = eligible & arb_in.high_mask;
        let cand_mask = if hi_elig != u8:0 { hi_elig } else { eligible };
        let (found, client) = rr_pick_from(cand_mask, rr_ptr);
        let next_rr = if found { (client + u3:1) & u3:7 } else { rr_ptr };
        McArbiterOut { grant_valid: found, grant_client: client, next_rr_ptr: next_rr }
    }
}

// Process a full MC request cycle: arbitrate, check aperture, decode DRAM & AXI ID.
pub fn mc_step(req: McReq, rr_ptr: u3) -> McGrant {
    let arb_in = McArbiterIn {
        req_valid: req.req_valid,
        high_mask: req.high_mask,
        dc_urgent: req.dc_urgent,
        dc_panic: req.dc_panic,
        quiesce: false,
        quiesce_exempt: u8:0xFF,
    };
    let arb_out = mc_arbitrate(arb_in, rr_ptr);
    let ok = aperture_check(req.addr, req.aperture_base, req.aperture_limit);
    let axi_id = classify_axi_id(req.addr, req.local_base, req.local_bytes);
    McGrant {
        valid: arb_out.grant_valid && ok,
        client: arb_out.grant_client,
        write: req.write,
        aligned_line: align_line_addr(req.addr),
        axi_id: axi_id,
        dram: decode_dram_addr(req.addr),
        fault: arb_out.grant_valid && !ok,
        tag: req.tag,
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// McArbiterProc
//

// Stateful MC arbiter proc maintaining round-robin pointer and grant/fault counters.
pub proc McArbiterProc {
    req_r: chan<McReq> in;
    grant_s: chan<McGrant> out;

    init { McArbiterState { rr_ptr: u3:0, grant_count: u32:0, fault_count: u32:0 } }

    config(req_r: chan<McReq> in, grant_s: chan<McGrant> out) { (req_r, grant_s) }

    next(state: McArbiterState) {
        let (tok, req) = recv(join(), req_r);
        let arb_in = McArbiterIn {
            req_valid: req.req_valid,
            high_mask: req.high_mask,
            dc_urgent: req.dc_urgent,
            dc_panic: req.dc_panic,
            quiesce: false,
            quiesce_exempt: u8:0xFF,
        };
        let arb_out = mc_arbitrate(arb_in, state.rr_ptr);
        let grant = mc_step(req, state.rr_ptr);
        send(tok, grant_s, grant);
        McArbiterState {
            rr_ptr: arb_out.next_rr_ptr,
            grant_count: if grant.valid { state.grant_count + u32:1 } else { state.grant_count },
            fault_count: if grant.fault { state.fault_count + u32:1 } else { state.fault_count },
        }
    }
}

//
// McAmbNocProc (AMBA NoC MC Endpoint with Aperture, PROT J/P Walk & Fault Propagation)
//

// AMBA NoC MC endpoint proc receiving AmbReq, running aperture/PROT J/P checks, and issuing AXI.
pub proc McAmbNocProc {
    cfg_r: chan<McCtrlCfg> in;
    amb_req_r: chan<gpu_types::AmbReq> in;
    amb_rsp_s: chan<gpu_types::AmbRsp> out;
    axi_req_s: chan<gpu_types::AmbReq> out;
    axi_rsp_r: chan<gpu_types::AmbRsp> in;

    init {
        McNocState {
            plb: McProtPlbEntry { valid: false, base_granule: u28:0, tbl_bytes: u8[32]:[u8:0, ...] },
            cnt: McCntState { axi_inflight: u8:0, unit_inflight: u8:0, chk_inflight: u8:0 },
        }
    }

    config(
        cfg_r: chan<McCtrlCfg> in,
        amb_req_r: chan<gpu_types::AmbReq> in,
        amb_rsp_s: chan<gpu_types::AmbRsp> out,
        axi_req_s: chan<gpu_types::AmbReq> out,
        axi_rsp_r: chan<gpu_types::AmbRsp> in,
    ) {
        (cfg_r, amb_req_r, amb_rsp_s, axi_req_s, axi_rsp_r)
    }

    next(state: McNocState) {
        let (tok, cfg) = recv(join(), cfg_r);
        let (tok, req) = recv(tok, amb_req_r);
        let byte_addr = gpu_types::amb_line_to_addr(req.line);
        let exempt = (cfg.client_id == gpu_types::AMB_CLIENT_CP) ||
                     ((cfg.client_id >= gpu_types::AMB_CLIENT_DC) &&
                      (cfg.client_id < (gpu_types::AMB_CLIENT_DC + gpu_types::CFG_NUM_DC)));
        let quiesce_block = cfg.quiesce && !exempt;
        let aper_ok = aperture_check(byte_addr, cfg.aperture_base, cfg.aperture_limit);
        let in_tbl = (byte_addr >= cfg.prot_table_base) &&
                     ((byte_addr - cfg.prot_table_base) < (cfg.prot_table_bytes as u64));
        let is_rmw = cfg.client_id == gpu_types::AMB_CLIENT_ATOM;
        let tbl_write_denied = cfg.prot_enable && in_tbl && (req.write || is_rmw) && !req.tbl;
        let is_host_visible = classify_axi_id(byte_addr, cfg.local_base, cfg.local_bytes) == u1:1;

        if quiesce_block || !aper_ok || tbl_write_denied {
            let err_rsp = gpu_types::AmbRsp {
                write: req.write, tag: req.tag, rdata: u32[8]:[u32:0, ...], error: true,
            };
            send(tok, amb_rsp_s, err_rsp);
            state
        } else {
            let _idle_now = mc_cnt_is_idle(state.cnt);
            let done_cnt = McCntState {
                axi_inflight: u8:0,
                unit_inflight: u8:0,
                chk_inflight: u8:0,
            };
            let (tok, next_plb, prot_ok) = if cfg.prot_enable && req.chk {
                let granule = (byte_addr - cfg.aperture_base) >> u64:12;
                let base_gran = granule[5:33];
                let plb_hit = state.plb.valid && (state.plb.base_granule == base_gran);
                let (tok, cur_plb, walk_err) = if plb_hit {
                    (tok, state.plb, false)
                } else {
                    // atg_mc_prot J/P walk: fetch PROT_TABLE granule line with client = 0xFF
                    let tbl_addr = cfg.prot_table_base + granule;
                    let walk_req = gpu_types::AmbReq {
                        write: false,
                        line: gpu_types::amb_addr_to_line(tbl_addr),
                        be: u32:0xFFFFFFFF,
                        wdata: u32[8]:[u32:0, ...],
                        tag: gpu_types::AMB_PROT_WALK_CLIENT,
                        chk: false,
                        tbl: false,
                        slot: u6:0,
                        session: u4:0,
                        exec_type: gpu_types::AMB_EXEC_READ,
                    };
                    let tok = send(tok, axi_req_s, walk_req);
                    let (tok, walk_rsp) = recv(tok, axi_rsp_r);
                    let unpacked_bytes = for (bi, acc): (u32, u8[32]) in u32:0..u32:32 {
                        let w = walk_rsp.rdata[bi[2:5]];
                        let b = (w >> ((bi[0:2] as u32) * u32:8))[0:8];
                        update(acc, bi, b)
                    }(u8[32]:[u8:0, ...]);
                    let loaded_plb = McProtPlbEntry {
                        valid: !walk_rsp.error,
                        base_granule: base_gran,
                        tbl_bytes: unpacked_bytes,
                    };
                    (tok, loaded_plb, walk_rsp.error)
                };
                let tbl_byte = cur_plb.tbl_bytes[granule[0:5]];
                let prot_res = mmu::mc_prot_judge(
                    tbl_byte, req.slot, req.write, is_rmw, req.tbl, in_tbl,
                    cfg.is_protected_session, cfg.is_protected_page, is_host_visible,
                );
                (tok, cur_plb, !walk_err && prot_res.allowed)
            } else {
                let inv_plb = if in_tbl && req.write {
                    McProtPlbEntry { valid: false, base_granule: u28:0, tbl_bytes: u8[32]:[u8:0, ...] }
                } else {
                    state.plb
                };
                let pm_ok = !gpu_types::CFG_ENABLE_PROTECTED_MEMORY ||
                            gpu_types::ghci_vm_protected_access_ok(
                                cfg.is_protected_session, req.write || is_rmw,
                                cfg.is_protected_page, is_host_visible,
                            );
                (tok, inv_plb, pm_ok)
            };

            if !prot_ok {
                send(tok, amb_rsp_s, gpu_types::AmbRsp {
                    write: req.write, tag: req.tag, rdata: u32[8]:[u32:0, ...], error: true,
                });
                McNocState { plb: next_plb, cnt: done_cnt }
            } else if is_rmw && req.write {
                // Atomic RMW: read existing line, compute RMW on BE-addressed word, write back, return old data.
                let rd_req = gpu_types::AmbReq {
                    write: false, line: req.line, be: u32:0xFFFFFFFF,
                    wdata: u32[8]:[u32:0, ...], tag: req.tag,
                    chk: false, tbl: req.tbl, slot: req.slot, session: req.session,
                    exec_type: gpu_types::AMB_EXEC_READ,
                };
                let tok = send(tok, axi_req_s, rd_req);
                let (tok, rd_rsp) = recv(tok, axi_rsp_r);
                let _tok_atom = if rd_rsp.error {
                    send(tok, amb_rsp_s, rd_rsp)
                } else {
                    let widx = mc_be_word_idx(req.be);
                    let new_w = mc_atom_rmw32(rd_rsp.rdata[widx], req.wdata[0], req.wdata[1][0:4], req.wdata[2]);
                    let wr_wdata = update(rd_rsp.rdata, widx, new_w);
                    let wr_req = gpu_types::AmbReq {
                        write: true, line: req.line, be: req.be,
                        wdata: wr_wdata, tag: req.tag,
                        chk: false, tbl: req.tbl, slot: req.slot, session: req.session,
                        exec_type: gpu_types::AMB_EXEC_WRITE,
                    };
                    let tok = send(tok, axi_req_s, wr_req);
                    let (tok, wr_rsp) = recv(tok, axi_rsp_r);
                    send(tok, amb_rsp_s, gpu_types::AmbRsp {
                        write: true, tag: req.tag, rdata: rd_rsp.rdata, error: wr_rsp.error,
                    })
                };
                McNocState { plb: next_plb, cnt: done_cnt }
            } else {
                let tok = send(tok, axi_req_s, req);
                let (tok, axi_rsp) = recv(tok, axi_rsp_r);
                send(tok, amb_rsp_s, axi_rsp);
                McNocState { plb: next_plb, cnt: done_cnt }
            }
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_mc_addr_align_and_dram_decode() {
    assert_eq(align_line_addr(u64:0x12_8000_1234), u35:0x0_9400_0091);
    assert_eq(align_addr_32b(u64:0x8000_1234), u64:0x8000_1220);
    assert_eq(align_addr_64b(u64:0x8000_1234), u64:0x8000_1200);

    let d = decode_dram_addr(u64:0x8001_2345);
    assert_eq(d.offset, u6:0x05);
    assert_eq(d.col, u7:0x0D);
    assert_eq(d.bank, u3:0x1);
    assert_eq(d.row, u24:0x8001);

    assert_eq(mc_burst_beats(u16:32), u8:1);
    assert_eq(mc_burst_beats(u16:33), u8:2);
    assert_eq(mc_burst_beats(u16:512), u8:8);
    assert_eq(mc_cnt_is_idle(McCntState { axi_inflight: u8:1, unit_inflight: u8:0, chk_inflight: u8:0 }), true);
    assert_eq(mc_atom_rmw32(u32:10, u32:5, u4:4, u32:0), u32:15);
    assert_eq(mc_atom_rmw32(u32:10, u32:5, u4:10, u32:10), u32:5);
}

#[test]
fn test_mc_aperture_and_axi_id() {
    assert_eq(aperture_check(u64:0x1000, u64:0x1000, u64:0x2000), true);
    assert_eq(aperture_check(u64:0x2000, u64:0x1000, u64:0x2000), false);
    // 32-bit boundary wrap-safe check: local_base=0x8000_0000, local_bytes=0x8000_0000
    assert_eq(classify_axi_id(u64:0xFFFF_FFE0, u64:0x8000_0000, u64:0x8000_0000), u1:0);
    assert_eq(classify_axi_id(u64:0x1_0000_0000, u64:0x8000_0000, u64:0x8000_0000), u1:1);
    assert_eq(classify_axi_id(u64:0x7FFF_FFE0, u64:0x8000_0000, u64:0x8000_0000), u1:1);
}

#[test]
fn test_mc_arbiter_rr_and_preempt() {
    // dc_urgent allows DC (7) and CP (0) when DC is active
    let urg = mc_arbitrate(
        McArbiterIn {
            req_valid: u8:0b0000_0101, // CP(0) and CPU(2) active, DC(7) inactive
            high_mask: u8:0b1000_0001,
            dc_urgent: true,
            dc_panic: false,
            quiesce: false,
            quiesce_exempt: u8:0b1000_0001,
        },
        u3:0,
    );
    assert_eq(urg.grant_valid, true);
    assert_eq(urg.grant_client, u3:0);

    // When DC(7) is active and dc_urgent is set, CPU(2) is held, CP(0) still allowed
    let urg2 = mc_arbitrate(
        McArbiterIn {
            req_valid: u8:0b1000_0100, // DC(7) + CPU(2)
            high_mask: u8:0b1000_0001,
            dc_urgent: true,
            dc_panic: false,
            quiesce: false,
            quiesce_exempt: u8:0b1000_0001,
        },
        u3:0,
    );
    assert_eq(urg2.grant_valid, true);
    assert_eq(urg2.grant_client, MC_DC_CLIENT);

    // dc_panic preempts CP(0) when DC(7) is active
    let pan = mc_arbitrate(
        McArbiterIn {
            req_valid: u8:0b1000_0001, // DC(7) + CP(0)
            high_mask: u8:0b1000_0001,
            dc_urgent: true,
            dc_panic: true,
            quiesce: false,
            quiesce_exempt: u8:0b1000_0001,
        },
        u3:0,
    );
    assert_eq(pan.grant_valid, true);
    assert_eq(pan.grant_client, MC_DC_CLIENT);
}

#[test_proc]
proc test_mc_amb_noc_proc {
    terminator: chan<bool> out;
    cfg_s: chan<McCtrlCfg> out;
    amb_req_s: chan<gpu_types::AmbReq> out;
    amb_rsp_r: chan<gpu_types::AmbRsp> in;
    axi_req_r: chan<gpu_types::AmbReq> in;
    axi_rsp_s: chan<gpu_types::AmbRsp> out;

    init { () }

    config(terminator: chan<bool> out) {
        let (cfg_s, cfg_r) = chan<McCtrlCfg>("cfg");
        let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
        let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
        let (axi_req_s, axi_req_r) = chan<gpu_types::AmbReq>("axi_req");
        let (axi_rsp_s, axi_rsp_r) = chan<gpu_types::AmbRsp>("axi_rsp");
        spawn McAmbNocProc(cfg_r, amb_req_r, amb_rsp_s, axi_req_s, axi_rsp_r);
        (terminator, cfg_s, amb_req_s, amb_rsp_r, axi_req_r, axi_rsp_s)
    }

    next(state: ()) {
        let base_cfg = McCtrlCfg {
            client_id: gpu_types::AMB_CLIENT_TU,
            aperture_base: u64:0x0000_0000,
            aperture_limit: u64:0x1000_0000,
            local_base: u64:0x0000_0000,
            local_bytes: u64:0x1000_0000,
            prot_enable: true,
            prot_table_base: u64:0x0100_0000,
            prot_table_bytes: u32:4096,
            quiesce: false,
            is_protected_session: false,
            is_protected_page: false,
        };

        // 1. PROT walk allowed -> AXI read
        let tok = send(join(), cfg_s, base_cfg);
        let tok = send(tok, amb_req_s, gpu_types::AmbReq {
            write: false, line: gpu_types::amb_addr_to_line(u64:0x0000_1000),
            be: u32:0xFFFFFFFF, wdata: u32[8]:[u32:0, ...], tag: u8:0x42,
            chk: true, tbl: false, slot: u6:3, session: u4:1, exec_type: gpu_types::AMB_EXEC_READ,
        });
        let (tok, wreq) = recv(tok, axi_req_r);
        assert_eq(wreq.tag, gpu_types::AMB_PROT_WALK_CLIENT);
        // Byte 1 of PROT_TABLE = slot 3, RW
        let tok = send(tok, axi_rsp_s, gpu_types::AmbRsp {
            write: false, tag: wreq.tag, rdata: u32[8]:[u32:0x0000_0300, ...], error: false,
        });
        let (tok, areq) = recv(tok, axi_req_r);
        assert_eq(areq.tag, u8:0x42);
        let tok = send(tok, axi_rsp_s, gpu_types::AmbRsp {
            write: false, tag: u8:0x42, rdata: u32[8]:[u32:0xDEAD_BEEF, ...], error: false,
        });
        let (tok, rsp1) = recv(tok, amb_rsp_r);
        assert_eq(rsp1.error, false);
        assert_eq(rsp1.rdata[0], u32:0xDEAD_BEEF);

        // 2. PROT refusal via PLB hit (slot mismatch) -> error=true, rdata=0 (no extra walk)
        let tok = send(tok, cfg_s, base_cfg);
        let tok = send(tok, amb_req_s, gpu_types::AmbReq {
            write: true, line: gpu_types::amb_addr_to_line(u64:0x0000_1000),
            be: u32:0xFFFFFFFF, wdata: u32[8]:[u32:1, ...], tag: u8:0x43,
            chk: true, tbl: false, slot: u6:5, session: u4:1, exec_type: gpu_types::AMB_EXEC_WRITE,
        });
        let (tok, rsp2) = recv(tok, amb_rsp_r);
        assert_eq(rsp2.error, true);
        assert_eq(rsp2.rdata[0], u32:0);

        // 3. Write to PROT_TABLE without tbl=true denied even with chk=false
        let tok = send(tok, cfg_s, base_cfg);
        let tok = send(tok, amb_req_s, gpu_types::AmbReq {
            write: true, line: gpu_types::amb_addr_to_line(u64:0x0100_0000),
            be: u32:0xFFFFFFFF, wdata: u32[8]:[u32:1, ...], tag: u8:0x44,
            chk: false, tbl: false, slot: u6:0, session: u4:0, exec_type: gpu_types::AMB_EXEC_WRITE,
        });
        let (tok, rsp3) = recv(tok, amb_rsp_r);
        assert_eq(rsp3.error, true);

        // 4. Quiesce blocks AMB_CLIENT_SU_BASE (9)
        let su_quiesce_cfg = McCtrlCfg {
            client_id: gpu_types::AMB_CLIENT_SU_BASE,
            quiesce: true,
            ..base_cfg
        };
        let tok = send(tok, cfg_s, su_quiesce_cfg);
        let tok = send(tok, amb_req_s, gpu_types::AmbReq {
            write: false, line: gpu_types::amb_addr_to_line(u64:0x0000_2000),
            be: u32:0xFFFFFFFF, wdata: u32[8]:[u32:0, ...], tag: u8:0x45,
            chk: false, tbl: false, slot: u6:0, session: u4:0, exec_type: gpu_types::AMB_EXEC_READ,
        });
        let (tok, rsp4) = recv(tok, amb_rsp_r);
        assert_eq(rsp4.error, true);

        // 5. Non-protected access to host-visible memory (addr >= local_bytes) -> allowed
        let host_cfg = McCtrlCfg {
            aperture_limit: u64:0x2000_0000,
            local_bytes: u64:0x1000_0000,
            is_protected_session: false,
            is_protected_page: false,
            ..base_cfg
        };
        let tok = send(tok, cfg_s, host_cfg);
        let tok = send(tok, amb_req_s, gpu_types::AmbReq {
            write: false, line: gpu_types::amb_addr_to_line(u64:0x1000_1000),
            be: u32:0xFFFFFFFF, wdata: u32[8]:[u32:0, ...], tag: u8:0x46,
            chk: true, tbl: false, slot: u6:3, session: u4:1, exec_type: gpu_types::AMB_EXEC_READ,
        });
        let (tok, wreq5) = recv(tok, axi_req_r);
        let tok = send(tok, axi_rsp_s, gpu_types::AmbRsp {
            write: false, tag: wreq5.tag, rdata: u32[8]:[u32:0x0000_0300, ...], error: false,
        });
        let (tok, areq5) = recv(tok, axi_req_r);
        let tok = send(tok, axi_rsp_s, gpu_types::AmbRsp {
            write: false, tag: areq5.tag, rdata: u32[8]:[u32:0x1234_5678, ...], error: false,
        });
        let (tok, rsp5) = recv(tok, amb_rsp_r);
        assert_eq(rsp5.error, false);
        assert_eq(rsp5.rdata[0], u32:0x1234_5678);

        // 6. Protected session writing to host-visible memory -> refused
        let prot_host_cfg = McCtrlCfg { is_protected_session: true, ..host_cfg };
        let tok = send(tok, cfg_s, prot_host_cfg);
        let tok = send(tok, amb_req_s, gpu_types::AmbReq {
            write: true, line: gpu_types::amb_addr_to_line(u64:0x1000_1000),
            be: u32:0xFFFFFFFF, wdata: u32[8]:[u32:1, ...], tag: u8:0x47,
            chk: true, tbl: false, slot: u6:3, session: u4:1, exec_type: gpu_types::AMB_EXEC_WRITE,
        });
        let (tok, rsp6) = recv(tok, amb_rsp_r);
        assert_eq(rsp6.error, true);

        // 7. Non-protected session accessing PROTECTED page with prot_enable=false -> refused
        let mmu_prot_cfg = McCtrlCfg {
            prot_enable: false,
            is_protected_session: false,
            is_protected_page: true,
            ..base_cfg
        };
        let tok = send(tok, cfg_s, mmu_prot_cfg);
        let tok = send(tok, amb_req_s, gpu_types::AmbReq {
            write: false, line: gpu_types::amb_addr_to_line(u64:0x0000_2000),
            be: u32:0xFFFFFFFF, wdata: u32[8]:[u32:0, ...], tag: u8:0x48,
            chk: false, tbl: false, slot: u6:0, session: u4:0, exec_type: gpu_types::AMB_EXEC_READ,
        });
        let (tok, rsp7) = recv(tok, amb_rsp_r);
        assert_eq(rsp7.error, true);

        send(tok, terminator, true);
    }
}
