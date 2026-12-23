// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Hardware MMU (L1/L2 TLB, Multi-Level Walker, atg_cp_mmu, am_mmu_bridge) & Non-MMU PROT

import common.gpu_types;

// ============================================================================
// Constants
// ============================================================================

//
// L1 / L2 TLB Geometry & PTE Constants (atg1.md §4.1)
//

pub const L1_SETS: u32 = u32:8;                                 // L1 TLB sets (16-entry, 2-way)
pub const L1_WAYS: u32 = u32:2;                                 // L1 TLB associativity
pub const L2_SETS: u32 = u32:64;                                // L2 TLB sets (256-entry, 4-way)
pub const L2_WAYS: u32 = u32:4;                                 // L2 TLB associativity

pub const PTE_V: u6 = u6:1 << u6:0;                             // PTE Valid
pub const PTE_R: u6 = u6:1 << u6:1;                             // PTE Read permission (wire pte_local)
pub const PTE_W: u6 = u6:1 << u6:2;                             // PTE Write permission
pub const PTE_X: u6 = u6:1 << u6:3;                             // PTE Execute permission
pub const PTE_D: u6 = u6:1 << u6:4;                             // PTE Dirty
pub const PTE_A: u6 = u6:1 << u6:5;                             // PTE Accessed

//
// atg_cp_mmu Sub-Bus Register Offsets (0x36..0x3F, atg1.md §4.1)
//

pub const CP_MMU_BOOT_CAPS: u8 = u8:0x36;                       // HW_BOOT_CAPS
pub const CP_MMU_FAULT_VA_HI: u8 = u8:0x37;                     // HW_MMU_FAULT_VA_HI
pub const CP_MMU_SESSION: u8 = u8:0x38;                         // HW_MMU_SESSION
pub const CP_MMU_ROOT_PT: u8 = u8:0x39;                         // HW_MMU_ROOT_PT[31:0]
pub const CP_MMU_FLUSH: u8 = u8:0x3A;                           // HW_MMU_FLUSH ([0] trig, [1] all, [7:4] sess)
pub const CP_MMU_INFLIGHT: u8 = u8:0x3B;                        // HW_MMU_INFLIGHT
pub const CP_MMU_STATUS: u8 = u8:0x3C;                          // HW_MMU_STATUS (RW1C)
pub const CP_MMU_FAULT_VA: u8 = u8:0x3D;                        // HW_MMU_FAULT_VA[31:0]
pub const CP_MMU_DEVICE_CAPS: u8 = u8:0x3E;                     // HW_DEVICE_CAPS
pub const CP_MMU_ROOT_PT_HI: u8 = u8:0x3F;                      // HW_MMU_ROOT_PT_HI (WO; read -> UNITS)

//
// Non-MMU PROT Constants (atg1.md §4.2)
//

pub const PROT_FLAG_RO: u8 = u8:0x40;                           // PROT_TABLE byte[6]: read-only
pub const PROT_FLAG_PUBLIC: u8 = u8:0x80;                       // PROT_TABLE byte[7]: public-read

// ============================================================================
// Structs
// ============================================================================

//
// L1 & L2 TLB Entries and SRAM Externalization Channels
//

// 16-entry, 2-way set-associative L1 TLB entry (8 sets x 2 ways).
pub struct L1TlbEntry {
    valid: bool,                        // Entry valid
    session: u4,                        // 4-bit session ID
    vpn_tag: u25,                       // Upper VPN tag bits (vpn[VPN_BITS-1:3])
    ppn: u28,                           // Physical page number (PA_BITS - 12)
    flags: u6,                          // PTE permission/status flags {A,D,X,W,R,V}
    prot_page: bool,                    // GHCI 1.1 CAP_PROTECTED_MEMORY page bit
    host_visible: bool,                 // True if PPN maps outside local VRAM
}

// 16-entry, 2-way L1 TLB array with per-set MRU/PLRU replacement bit.
pub struct L1TlbState {
    ways: L1TlbEntry[2][8],             // [set 0..7][way 0..1]
    lru: u1[8],                         // Per-set victim way (0 or 1)
}

// 256-entry, 4-way L2 TLB entry stored in externalized latency=2 SRAM.
pub struct L2TlbEntry {
    valid: bool,                        // Entry valid
    session: u4,                        // 4-bit session ID
    vpn_tag: u22,                       // Upper VPN tag bits (vpn[VPN_BITS-1:6])
    ppn: u28,                           // Physical page number
    flags: u6,                          // PTE permission/status flags
    prot_page: bool,                    // Protected page attribute
    host_visible: bool,                 // Host-visible page attribute
}

// Externalized L2 TLB SRAM request (64 sets x 4 ways).
pub struct L2TlbSramReq {
    write: bool,                        // True for refill write, false for lookup read
    flush: bool,                        // True to invalidate matching L2 TLB entries
    flush_all: bool,                    // True to flush all sessions, false for flush_session
    flush_session: u4,                  // Target session ID when flush && !flush_all
    set_idx: u6,                        // Set index (vpn[5:0])
    way: u2,                            // Way index (used on write)
    wdata: L2TlbEntry,                  // Entry payload (used on write)
}

// Externalized L2 TLB SRAM response (all 4 ways of the addressed set).
pub struct L2TlbSramRsp {
    ways: L2TlbEntry[4],                // 4-way set contents
}

//
// MMU Bridge Request & Fault Status (atg_cp_mmu / am_mmu_bridge)
//

// Unit-side virtual memory request entering am_mmu_bridge.
pub struct MmuClientReq {
    write: bool,                        // Write access
    exec: bool,                         // Instruction fetch / exec access
    va: u64,                            // Full virtual address
    be: u32,                            // 32-bit byte enable
    wdata: u32[8],                      // Write data line
    tag: u8,                            // Client transaction tag
    session: u4,                        // 4-bit hardware session ID
    is_protected_session: bool,         // Session opened with PROTECTED flag
}

// MMU translation result and fault classification.
pub struct MmuTranslateResult {
    hit: bool,                          // Translation succeeded
    pa: u64,                            // Translated physical address
    fault_kind: u4,                     // GHCI_FAULT_KIND_* (0=NONE, 5=AXI, 9=PAGE, 10=PERM)
}

// atg_cp_mmu register state (sub-bus 0x36..0x3F).
pub struct CpMmuState {
    session_root_pt: u64[16],           // Per-session root page table PA
    session_protected: bool[16],        // Per-session PROTECTED attribute
    cur_session: u4,                    // HW_MMU_SESSION
    status_valid: bool,                 // HW_MMU_STATUS[0]
    status_kind: u4,                    // HW_MMU_STATUS[4:1]
    status_sess: u4,                    // HW_MMU_STATUS[8:5]
    status_client: u4,                  // HW_MMU_STATUS[12:9]
    status_write: bool,                 // HW_MMU_STATUS[13]
    fault_va: u64,                      // HW_MMU_FAULT_VA_LO/HI
    inflight: u16,                      // HW_MMU_INFLIGHT sum
    scrub_busy: bool,                   // SU memory scrub active on protected session switch
}

//
// Non-MMU PROT Structures (atg1.md §4.2)
//

// atg_cp_prot HCR & sub-bus state (0x1D0..0x1DF).
pub struct CpProtState {
    enable: bool,                       // PROT_TABLE_LO[0] (cleared on CTRL.RESET)
    table_base: u64,                    // 4 KiB-aligned PROT_TABLE_LO[31:12]/HI
    table_bytes: u32,                   // PROT_TABLE_BYTES = ceil((G1 - G0)/4096)*4096
    sess_open_mask: u64,                // Active slot bitmask (slots 1..31)
    n_slots: u6,                        // Number of open protection slots
}

// Result of atg_mc_prot J/P check on a physical request.
pub struct ProtCheckResult {
    allowed: bool,                      // True if access is permitted
    fault_kind: u4,                     // GHCI_FAULT_KIND_NONE or GHCI_FAULT_KIND_PROT_FAULT (6)
}

// ============================================================================
// Functions
// ============================================================================

//
// L1 & L2 TLB Helpers (atg1.md §4.1)
//

// Create an empty/invalid L1 TLB entry.
pub fn zero_l1_entry() -> L1TlbEntry {
    L1TlbEntry {
        valid: false, session: u4:0, vpn_tag: u25:0, ppn: u28:0,
        flags: u6:0, prot_page: false, host_visible: false,
    }
}

// Create an empty/invalid L2 TLB entry.
pub fn zero_l2_entry() -> L2TlbEntry {
    L2TlbEntry {
        valid: false, session: u4:0, vpn_tag: u22:0, ppn: u28:0,
        flags: u6:0, prot_page: false, host_visible: false,
    }
}

// Create an empty 16-entry 2-way L1 TLB.
pub fn init_l1_tlb() -> L1TlbState {
    let empty_set = L1TlbEntry[2]:[zero_l1_entry(), ...];
    L1TlbState {
        ways: L1TlbEntry[2][8]:[empty_set, ...],
        lru: u1[8]:[u1:0, ...],
    }
}

// Check PTE R/W/X permissions and CAP_PROTECTED_MEMORY unidirectional isolation.
pub fn mmu_check_access(
    flags: u6,
    prot_page: bool,
    host_visible: bool,
    is_protected_session: bool,
    write: bool,
    exec: bool,
) -> u4 {
    let v = (flags & PTE_V) != u6:0;
    let r = (flags & PTE_R) != u6:0;
    let w = (flags & PTE_W) != u6:0;
    let x = (flags & PTE_X) != u6:0;
    if !v {
        gpu_types::GHCI_FAULT_KIND_PAGE_FAULT
    } else if (write && !w) || (exec && !x) || (!write && !exec && !r) {
        gpu_types::GHCI_FAULT_KIND_PERM_FAULT
    } else {
        gpu_types::ghci_vm_protected_fault_kind(
            is_protected_session, write, prot_page, host_visible, true,
        )
    }
}

// 1-cycle combinational lookup in 16-entry 2-way L1 TLB (8 sets x 2 ways).
pub fn l1_tlb_lookup(tlb: L1TlbState, session: u4, vpn: u28) -> (bool, L1TlbEntry, u1) {
    let set_idx = vpn[0:3];
    let tag = vpn[3:28];
    let e0 = tlb.ways[set_idx][0];
    let e1 = tlb.ways[set_idx][1];
    let hit0 = e0.valid && (e0.session == session) && (e0.vpn_tag == tag);
    let hit1 = e1.valid && (e1.session == session) && (e1.vpn_tag == tag);
    if hit0 {
        (true, e0, u1:0)
    } else if hit1 {
        (true, e1, u1:1)
    } else {
        (false, zero_l1_entry(), u1:0)
    }
}

// Refill 16-entry 2-way L1 TLB on L2 hit or page-table walk completion.
pub fn l1_tlb_refill(
    tlb: L1TlbState, session: u4, vpn: u28, ppn: u28, flags: u6, prot_page: bool, host_visible: bool,
) -> L1TlbState {
    let set_idx = vpn[0:3];
    let tag = vpn[3:28];
    let victim = tlb.lru[set_idx];
    let new_e = L1TlbEntry {
        valid: true, session: session, vpn_tag: tag, ppn: ppn,
        flags: flags, prot_page: prot_page, host_visible: host_visible,
    };
    let old_set = tlb.ways[set_idx];
    let new_set = update(old_set, victim, new_e);
    L1TlbState {
        ways: update(tlb.ways, set_idx, new_set),
        lru: update(tlb.lru, set_idx, !victim),
    }
}

// Flush L1 TLB (all entries or single session).
pub fn l1_tlb_flush(tlb: L1TlbState, flush_all: bool, session: u4) -> L1TlbState {
    let new_ways = for (s, acc_s): (u32, L1TlbEntry[2][8]) in u32:0..L1_SETS {
        let new_set = for (w, acc_w): (u32, L1TlbEntry[2]) in u32:0..L1_WAYS {
            let e = tlb.ways[s][w];
            let clear = flush_all || (e.session == session);
            update(acc_w, w, if clear { zero_l1_entry() } else { e })
        }(tlb.ways[s]);
        update(acc_s, s, new_set)
    }(tlb.ways);
    L1TlbState { ways: new_ways, lru: tlb.lru }
}

//
// Multi-Level Hardware Page Table Walker Address Helpers (atg1.md §4.1)
//

// Return number of page-table levels for (pa_bits, va_bits): 2 for PA<=32 or VA<=30; 3 for VA 31..39; 4 for VA=40.
pub fn mmu_walker_levels(pa_bits: u8, va_bits: u8) -> u3 {
    if (pa_bits <= u8:32) || (va_bits <= u8:30) { u3:2 }
    else if va_bits <= u8:39 { u3:3 }
    else { u3:4 }
}

// Compute physical address of PTE/PDE at level `lvl` (0 = root, `levels-1` = leaf).
pub fn mmu_pte_addr(table_pa: u64, vpn: u28, pa_bits: u8, levels: u3, lvl: u3) -> u64 {
    if pa_bits <= u8:32 {
        // 4-byte entries, 10 bits per level
        let idx = if lvl == u3:0 { vpn[10:20] as u64 } else { vpn[0:10] as u64 };
        table_pa + (idx << u64:2)
    } else {
        // 8-byte entries, 9 bits per level
        let shift = match (levels - u3:1 - lvl) {
            u3:0 => u5:0,
            u3:1 => u5:9,
            u3:2 => u5:18,
            _ => u5:27,
        };
        let idx = ((vpn >> shift) & u28:0x1FF) as u64;
        table_pa + (idx << u64:3)
    }
}

//
// atg_cp_mmu Register Logic (sub-bus 0x36..0x3F, atg1.md §4.1)
//

// Initialize atg_cp_mmu state.
pub fn init_cp_mmu_state() -> CpMmuState {
    CpMmuState {
        session_root_pt: u64[16]:[u64:0, ...],
        session_protected: bool[16]:[false, ...],
        cur_session: u4:0,
        status_valid: false,
        status_kind: u4:0,
        status_sess: u4:0,
        status_client: u4:0,
        status_write: false,
        fault_va: u64:0,
        inflight: u16:0,
        scrub_busy: false,
    }
}

// Handle atg_cp_mmu sub-bus write (0x38..0x3F).
pub fn cp_mmu_write(st: CpMmuState, reg_addr: u8, wdata: u32) -> CpMmuState {
    match reg_addr {
        CP_MMU_SESSION => {
            let new_sess = wdata[0:4];
            let switch_prot = (new_sess != st.cur_session) &&
                              (st.session_protected[st.cur_session] || st.session_protected[new_sess]);
            CpMmuState {
                cur_session: new_sess,
                scrub_busy: st.scrub_busy || switch_prot,
                ..st
            }
        },
        CP_MMU_ROOT_PT => {
            let old = st.session_root_pt[st.cur_session];
            let next_pt = (old & u64:0xFFFFFFFF_00000000) | (wdata as u64);
            CpMmuState {
                session_root_pt: update(st.session_root_pt, st.cur_session, next_pt),
                ..st
            }
        },
        CP_MMU_ROOT_PT_HI => {
            let old = st.session_root_pt[st.cur_session];
            let next_pt = ((wdata as u64) << u64:32) | (old & u64:0x00000000_FFFFFFFF);
            CpMmuState {
                session_root_pt: update(st.session_root_pt, st.cur_session, next_pt),
                ..st
            }
        },
        CP_MMU_STATUS => {
            // RW1C on bit 0
            if wdata[0:1] {
                CpMmuState {
                    status_valid: false, status_kind: u4:0, status_sess: u4:0,
                    status_client: u4:0, status_write: false, ..st
                }
            } else {
                st
            }
        },
        _ => st,
    }
}

//
// Non-MMU PROT Logic (atg_cp_prot & atg_mc_prot, atg1.md §4.2)
//

// Check if PROT_TABLE_LO/HI is writable (only in IDLE with no open client sessions).
pub fn cp_prot_can_write_table_regs(cp_is_idle: bool, prot: CpProtState) -> bool {
    cp_is_idle && (prot.sess_open_mask[1:64] == u63:0) && (prot.n_slots == u6:0)
}

// Apply CTRL.RESET S_RS_PULSE to CpProtState: clear ENABLE bit 0, preserve base[31:12]/HI.
pub fn cp_prot_reset_pulse(prot: CpProtState) -> CpProtState {
    CpProtState {
        enable: false,
        sess_open_mask: u64:0,
        n_slots: u6:0,
        ..prot
    }
}

// Write PROT_TABLE_LO (0x1D8); returns (updated state, fault_kind: NONE or LOCKED_REG=7).
pub fn cp_prot_write_table_lo(prot: CpProtState, cp_is_idle: bool, wdata: u32) -> (CpProtState, u4) {
    if !cp_prot_can_write_table_regs(cp_is_idle, prot) {
        (prot, gpu_types::GHCI_FAULT_KIND_LOCKED_REG)
    } else {
        let next_base = (prot.table_base & u64:0xFFFFFFFF_00000000) | ((wdata & u32:0xFFFFF000) as u64);
        (CpProtState { enable: wdata[0:1], table_base: next_base, ..prot }, gpu_types::GHCI_FAULT_KIND_NONE)
    }
}

// Evaluate atg_mc_prot J/P permission for a 1-byte PROT_TABLE granule entry.
pub fn mc_prot_judge(
    tbl_byte: u8,
    req_slot: u6,
    req_write: bool,
    req_is_rmw: bool,
    req_tbl: bool,
    in_prot_table_range: bool,
    is_protected_session: bool,
    is_protected_page: bool,
    is_host_visible: bool,
) -> ProtCheckResult {
    let eff_write = req_write || req_is_rmw;
    if in_prot_table_range && eff_write && !req_tbl {
        ProtCheckResult { allowed: false, fault_kind: gpu_types::GHCI_FAULT_KIND_PROT_FAULT }
    } else {
        let owner_slot = tbl_byte[0:6];
        let ro = (tbl_byte & PROT_FLAG_RO) != u8:0;
        let pub_read = (tbl_byte & PROT_FLAG_PUBLIC) != u8:0;
        let slot_ok = (req_slot == u6:0) || (if eff_write {
            (owner_slot == req_slot) && !ro
        } else {
            pub_read || (owner_slot == req_slot)
        });
        let pm_ok = gpu_types::ghci_vm_protected_access_ok(
            is_protected_session, eff_write, is_protected_page, is_host_visible,
        );
        if slot_ok && pm_ok {
            ProtCheckResult { allowed: true, fault_kind: gpu_types::GHCI_FAULT_KIND_NONE }
        } else {
            ProtCheckResult { allowed: false, fault_kind: gpu_types::GHCI_FAULT_KIND_PROT_FAULT }
        }
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// am_mmu_bridge + atg_mmu (L1 16-entry 2-way -> L2 256-entry 4-way -> HW Walker)
//

// MMU bridge & walker proc: translates client VA requests, services atg_cp_mmu sub-bus, and forwards PAs.
pub proc MmuBridgeProc {
    cli_req: chan<MmuClientReq> in;
    cli_rsp: chan<gpu_types::AmbRsp> out;
    cp_reg_r: chan<(u8, u32)> in;
    l2_req: chan<L2TlbSramReq> out;
    l2_rsp: chan<L2TlbSramRsp> in;
    mem_req: chan<gpu_types::AmbReq> out;
    mem_rsp: chan<gpu_types::AmbRsp> in;

    init { (init_l1_tlb(), init_cp_mmu_state(), u2:0) }

    config(
        cli_req: chan<MmuClientReq> in,
        cli_rsp: chan<gpu_types::AmbRsp> out,
        cp_reg_r: chan<(u8, u32)> in,
        l2_req: chan<L2TlbSramReq> out,
        l2_rsp: chan<L2TlbSramRsp> in,
        mem_req: chan<gpu_types::AmbReq> out,
        mem_rsp: chan<gpu_types::AmbRsp> in,
    ) {
        (cli_req, cli_rsp, cp_reg_r, l2_req, l2_rsp, mem_req, mem_rsp)
    }

    next(state: (L1TlbState, CpMmuState, u2)) {
        let (l1_in, cp_in, l2_rr) = state;
        // Service pending atg_cp_mmu sub-bus write (0x38..0x3F) before blocking on cli_req
        let (tok_cp, (cp_addr, cp_wdata), cp_v) = recv_non_blocking(join(), cp_reg_r, (u8:0, u32:0));
        if cp_v {
            let cp = cp_mmu_write(cp_in, cp_addr, cp_wdata);
            let do_flush = (cp_addr == CP_MMU_FLUSH) && cp_wdata[0:1];
            let l1 = if do_flush {
                l1_tlb_flush(l1_in, cp_wdata[1:2], cp_wdata[4:8])
            } else {
                l1_in
            };
            if do_flush {
                send(tok_cp, l2_req, L2TlbSramReq {
                    write: false, flush: true, flush_all: cp_wdata[1:2],
                    flush_session: cp_wdata[4:8], set_idx: u6:0, way: u2:0,
                    wdata: zero_l2_entry(),
                });
            } else {};
            (l1, cp, l2_rr)
        } else {
            let l1 = l1_in;
            let cp = cp_in;
            let zero_req = MmuClientReq {
                write: false, exec: false, va: u64:0, be: u32:0,
                wdata: u32[8]:[u32:0, ...], tag: u8:0, session: u4:0, is_protected_session: false,
            };
            let (tok, req, req_v) = recv_non_blocking(join(), cli_req, zero_req);
            if !req_v {
                state
            } else {
                let va_oob = if gpu_types::CFG_GPU_VA_BITS >= u8:64 {
                    false
                } else {
                    (req.va >> (gpu_types::CFG_GPU_VA_BITS as u64)) != u64:0
                };
                if !gpu_types::CFG_CAP_MMU {
                // Flat physical bypass when CAP_MMU == 0
                let exec_type = if req.exec { gpu_types::AMB_EXEC_EXEC }
                                else if req.write { gpu_types::AMB_EXEC_WRITE }
                                else { gpu_types::AMB_EXEC_READ };
                let tok = send(tok, mem_req, gpu_types::AmbReq {
                    write: req.write, line: gpu_types::amb_addr_to_line(req.va), be: req.be,
                    wdata: req.wdata, tag: req.tag, chk: false, tbl: false, slot: u6:0,
                    session: req.session, exec_type: exec_type,
                });
                let (tok, mrsp) = recv(tok, mem_rsp);
                send(tok, cli_rsp, mrsp);
                (l1, cp, l2_rr)
            } else if va_oob {
                // VA[63:CFG_GPU_VA_BITS] != 0 -> PAGE_FAULT (suppressed from atg_mc)
                send(tok, cli_rsp, gpu_types::AmbRsp {
                    write: req.write, tag: req.tag, rdata: u32[8]:[u32:0, ...], error: true,
                });
                (l1, CpMmuState {
                    status_valid: true, status_kind: gpu_types::GHCI_FAULT_KIND_PAGE_FAULT,
                    status_sess: req.session, status_write: req.write, fault_va: req.va, ..cp
                }, l2_rr)
            } else {
            let vpn = req.va[12:40];
            let exec_type = if req.exec { gpu_types::AMB_EXEC_EXEC }
                            else if req.write { gpu_types::AMB_EXEC_WRITE }
                            else { gpu_types::AMB_EXEC_READ };
            let (l1_hit, l1_e, hit_way) = l1_tlb_lookup(l1, req.session, vpn);

            if l1_hit {
                let set_idx = vpn[0:3];
                let l1_upd = L1TlbState { lru: update(l1.lru, set_idx, !hit_way), ..l1 };
                let fault = mmu_check_access(
                    l1_e.flags, l1_e.prot_page, l1_e.host_visible,
                    req.is_protected_session, req.write, req.exec,
                );
                if fault != gpu_types::GHCI_FAULT_KIND_NONE {
                    send(tok, cli_rsp, gpu_types::AmbRsp {
                        write: req.write, tag: req.tag, rdata: u32[8]:[u32:0, ...], error: true,
                    });
                    (l1_upd, CpMmuState {
                        status_valid: true, status_kind: fault, status_sess: req.session,
                        status_write: req.write, fault_va: req.va, ..cp
                    }, l2_rr)
                } else {
                    let pa = ((l1_e.ppn as u64) << u64:12) | (req.va & u64:0xFFF);
                    let tok = send(tok, mem_req, gpu_types::AmbReq {
                        write: req.write, line: gpu_types::amb_addr_to_line(pa), be: req.be,
                        wdata: req.wdata, tag: req.tag, chk: false, tbl: false, slot: u6:0,
                        session: req.session, exec_type: exec_type,
                    });
                    let (tok, mrsp) = recv(tok, mem_rsp);
                    send(tok, cli_rsp, mrsp);
                    (l1_upd, cp, l2_rr)
                }
            } else {
                // Query externalized 256-entry 4-way L2 TLB SRAM
                let l2_set = vpn[0:6];
                let l2_tag = vpn[6:28];
                let tok = send(tok, l2_req, L2TlbSramReq {
                    write: false, flush: false, flush_all: false, flush_session: u4:0,
                    set_idx: l2_set, way: u2:0, wdata: zero_l2_entry(),
                });
                let (tok, l2r) = recv(tok, l2_rsp);
                let h0 = l2r.ways[0].valid && (l2r.ways[0].session == req.session) && (l2r.ways[0].vpn_tag == l2_tag);
                let h1 = l2r.ways[1].valid && (l2r.ways[1].session == req.session) && (l2r.ways[1].vpn_tag == l2_tag);
                let h2 = l2r.ways[2].valid && (l2r.ways[2].session == req.session) && (l2r.ways[2].vpn_tag == l2_tag);
                let h3 = l2r.ways[3].valid && (l2r.ways[3].session == req.session) && (l2r.ways[3].vpn_tag == l2_tag);

                if h0 || h1 || h2 || h3 {
                    let le = if h0 { l2r.ways[0] } else if h1 { l2r.ways[1] }
                             else if h2 { l2r.ways[2] } else { l2r.ways[3] };
                    let next_l1 = l1_tlb_refill(
                        l1, req.session, vpn, le.ppn, le.flags, le.prot_page, le.host_visible,
                    );
                    let fault = mmu_check_access(
                        le.flags, le.prot_page, le.host_visible,
                        req.is_protected_session, req.write, req.exec,
                    );
                    if fault != gpu_types::GHCI_FAULT_KIND_NONE {
                        send(tok, cli_rsp, gpu_types::AmbRsp {
                            write: req.write, tag: req.tag, rdata: u32[8]:[u32:0, ...], error: true,
                        });
                        (next_l1, CpMmuState {
                            status_valid: true, status_kind: fault, status_sess: req.session,
                            status_write: req.write, fault_va: req.va, ..cp
                        }, l2_rr)
                    } else {
                        let pa = ((le.ppn as u64) << u64:12) | (req.va & u64:0xFFF);
                        let tok = send(tok, mem_req, gpu_types::AmbReq {
                            write: req.write, line: gpu_types::amb_addr_to_line(pa), be: req.be,
                            wdata: req.wdata, tag: req.tag, chk: false, tbl: false, slot: u6:0,
                            session: req.session, exec_type: exec_type,
                        });
                        let (tok, mrsp) = recv(tok, mem_rsp);
                        send(tok, cli_rsp, mrsp);
                        (next_l1, cp, l2_rr)
                    }
                } else {
                    // Multi-level Hardware Page Table Walker (2..4 levels, tag = AMB_MMU_WALK_KEY 0xFE)
                    let levels = mmu_walker_levels(gpu_types::CFG_HOST_PA_BITS, gpu_types::CFG_GPU_VA_BITS);
                    let root_pt = cp.session_root_pt[req.session];
                    let (tok, tbl_pa, leaf_pte, walk_err, walk_fk) =
                        for (lvl, acc): (u3, (token, u64, u64, bool, u4)) in u3:0..u3:4 {
                            let (t_in, cur_pa, cur_pte, err_in, fk_in) = acc;
                            if err_in || (lvl >= levels) {
                                (t_in, cur_pa, cur_pte, err_in, fk_in)
                            } else {
                                let waddr = mmu_pte_addr(cur_pa, vpn, gpu_types::CFG_HOST_PA_BITS, levels, lvl);
                                let t2 = send(t_in, mem_req, gpu_types::AmbReq {
                                    write: false, line: gpu_types::amb_addr_to_line(waddr), be: u32:0xFFFFFFFF,
                                    wdata: u32[8]:[u32:0, ...], tag: gpu_types::AMB_MMU_WALK_KEY,
                                    chk: false, tbl: false, slot: u6:0, session: req.session,
                                    exec_type: gpu_types::AMB_EXEC_READ,
                                });
                                let (t3, wrsp) = recv(t2, mem_rsp);
                                let word_off = waddr[2:5];
                                let pte64 = if gpu_types::CFG_HOST_PA_BITS <= u8:32 {
                                    wrsp.rdata[word_off] as u64
                                } else {
                                    let pte_lo = wrsp.rdata[word_off];
                                    let pte_hi = wrsp.rdata[word_off | u3:1];
                                    ((pte_hi as u64) << u64:32) | (pte_lo as u64)
                                };
                                let v_bit = (pte64[0:6] & PTE_V) != u6:0;
                                let next_pa = (pte64[12:40] as u64) << u64:12;
                                if wrsp.error {
                                    (t3, cur_pa, pte64, true, gpu_types::GHCI_FAULT_KIND_AXI_ERROR)
                                } else if !v_bit {
                                    (t3, cur_pa, pte64, true, gpu_types::GHCI_FAULT_KIND_PAGE_FAULT)
                                } else {
                                    (t3, next_pa, pte64, false, gpu_types::GHCI_FAULT_KIND_NONE)
                                }
                            }
                        }((tok, root_pt, u64:0, false, gpu_types::GHCI_FAULT_KIND_NONE));

                    if walk_err {
                        send(tok, cli_rsp, gpu_types::AmbRsp {
                            write: req.write, tag: req.tag, rdata: u32[8]:[u32:0, ...], error: true,
                        });
                        (l1, CpMmuState {
                            status_valid: true, status_kind: walk_fk,
                            status_sess: req.session, status_write: req.write, fault_va: req.va, ..cp
                        }, l2_rr)
                    } else {
                        let flags = leaf_pte[0:6];
                        let ppn = leaf_pte[12:40];
                        let prot_page = leaf_pte[62:63];
                        let pa_base = (ppn as u64) << u64:12;
                        let host_vis = gpu_types::CFG_BOARD_LOCAL_DRAM &&
                                       (gpu_types::CFG_LOCAL_BYTES != u64:0) &&
                                       !((pa_base >= gpu_types::CFG_LOCAL_BASE) &&
                                         ((pa_base - gpu_types::CFG_LOCAL_BASE) < gpu_types::CFG_LOCAL_BYTES));
                        let fault = mmu_check_access(
                            flags, prot_page, host_vis, req.is_protected_session, req.write, req.exec,
                        );
                        if fault != gpu_types::GHCI_FAULT_KIND_NONE {
                            send(tok, cli_rsp, gpu_types::AmbRsp {
                                write: req.write, tag: req.tag, rdata: u32[8]:[u32:0, ...], error: true,
                            });
                            (l1, CpMmuState {
                                status_valid: true, status_kind: fault, status_sess: req.session,
                                status_write: req.write, fault_va: req.va, ..cp
                            }, l2_rr)
                        } else {
                            let next_l1 = l1_tlb_refill(l1, req.session, vpn, ppn, flags, prot_page, host_vis);
                            let tok = send(tok, l2_req, L2TlbSramReq {
                                write: true, flush: false, flush_all: false, flush_session: u4:0,
                                set_idx: l2_set, way: l2_rr,
                                wdata: L2TlbEntry {
                                    valid: true, session: req.session, vpn_tag: l2_tag, ppn: ppn,
                                    flags: flags, prot_page: prot_page, host_visible: host_vis,
                                },
                            });
                            let pa = pa_base | (req.va & u64:0xFFF);
                            let tok = send(tok, mem_req, gpu_types::AmbReq {
                                write: req.write, line: gpu_types::amb_addr_to_line(pa), be: req.be,
                                wdata: req.wdata, tag: req.tag, chk: false, tbl: false, slot: u6:0,
                                session: req.session, exec_type: exec_type,
                            });
                            let (tok, mrsp) = recv(tok, mem_rsp);
                            send(tok, cli_rsp, mrsp);
                            (next_l1, cp, l2_rr + u2:1)
                        }
                    }
                }
            }
        }
    }
    }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

// Behavioral 256-entry 4-way L2 TLB SRAM stub proc for simulation.
proc L2TlbSramStubProc {
    req_r: chan<L2TlbSramReq> in;
    rsp_s: chan<L2TlbSramRsp> out;

    init {
        let empty_set = L2TlbEntry[4]:[zero_l2_entry(), ...];
        L2TlbEntry[4][64]:[empty_set, ...]
    }

    config(req_r: chan<L2TlbSramReq> in, rsp_s: chan<L2TlbSramRsp> out) {
        (req_r, rsp_s)
    }

    next(ram: L2TlbEntry[4][64]) {
        let (tok, r) = recv(join(), req_r);
        if r.flush {
            for (si, acc_ram): (u32, L2TlbEntry[4][64]) in u32:0..u32:64 {
                let upd_set = for (wi, acc_set): (u32, L2TlbEntry[4]) in u32:0..u32:4 {
                    let e = acc_set[wi];
                    if r.flush_all || (e.session == r.flush_session) {
                        update(acc_set, wi, zero_l2_entry())
                    } else {
                        acc_set
                    }
                }(acc_ram[si]);
                update(acc_ram, si, upd_set)
            }(ram)
        } else if r.write {
            let next_set = update(ram[r.set_idx], r.way, r.wdata);
            update(ram, r.set_idx, next_set)
        } else {
            send(tok, rsp_s, L2TlbSramRsp { ways: ram[r.set_idx] });
            ram
        }
    }
}

#[test]
fn test_mmu_l1_and_walker_geometry() {
    // 16-entry 2-way L1 TLB refill, lookup, and session flush
    let t0 = init_l1_tlb();
    let t1 = l1_tlb_refill(t0, u4:1, u28:0x00010, u28:0x00ABC, PTE_V | PTE_R | PTE_W, false, false);
    let (h1, e1, _) = l1_tlb_lookup(t1, u4:1, u28:0x00010);
    assert_eq(h1, true);
    assert_eq(e1.ppn, u28:0x00ABC);
    let (h_miss, _, _) = l1_tlb_lookup(t1, u4:2, u28:0x00010);
    assert_eq(h_miss, false);
    let t2 = l1_tlb_flush(t1, false, u4:1);
    let (h_flushed, _, _) = l1_tlb_lookup(t2, u4:1, u28:0x00010);
    assert_eq(h_flushed, false);

    // Multi-level walker geometry
    assert_eq(mmu_walker_levels(u8:32, u8:32), u3:2);
    assert_eq(mmu_walker_levels(u8:40, u8:40), u3:4);
    let a0 = mmu_pte_addr(u64:0x1000_0000, u28:0x0800_0001, u8:40, u3:4, u3:0);
    assert_eq(a0, u64:0x1000_0008);
}

#[test]
fn test_mmu_protected_memory_and_non_mmu_prot() {
    // CAP_PROTECTED_MEMORY isolation
    assert_eq(
        mmu_check_access(PTE_V | PTE_R | PTE_W, true, false, false, false, false),
        gpu_types::GHCI_FAULT_KIND_PERM_FAULT,
    );
    assert_eq(
        mmu_check_access(PTE_V | PTE_R | PTE_W, false, false, true, true, false),
        gpu_types::GHCI_FAULT_KIND_PERM_FAULT,
    );
    assert_eq(
        mmu_check_access(PTE_V | PTE_R | PTE_W, true, false, true, true, false),
        gpu_types::GHCI_FAULT_KIND_NONE,
    );

    // atg_cp_mmu scrub on protected session switch
    let cp0 = init_cp_mmu_state();
    let cp1 = CpMmuState { session_protected: update(cp0.session_protected, u4:1, true), ..cp0 };
    let cp2 = cp_mmu_write(cp1, CP_MMU_SESSION, u32:1);
    assert_eq(cp2.scrub_busy, true);

    // Non-MMU PROT: lock check, CTRL.RESET, and J/P judge
    let p0 = CpProtState {
        enable: true, table_base: u64:0x8000_1000, table_bytes: u32:4096,
        sess_open_mask: u64:2, n_slots: u6:1,
    };
    let (_, fk_lock) = cp_prot_write_table_lo(p0, true, u32:0x8000_2001);
    assert_eq(fk_lock, gpu_types::GHCI_FAULT_KIND_LOCKED_REG);
    let p_rst = cp_prot_reset_pulse(p0);
    assert_eq(p_rst.enable, false);
    assert_eq(p_rst.table_base, u64:0x8000_1000);

    let j_ro = mc_prot_judge(PROT_FLAG_RO | u8:3, u6:3, true, false, false, false, false, false, false);
    assert_eq(j_ro.allowed, false);
    assert_eq(j_ro.fault_kind, gpu_types::GHCI_FAULT_KIND_PROT_FAULT);
    let j_pub = mc_prot_judge(PROT_FLAG_PUBLIC | u8:3, u6:5, false, false, false, false, false, false, false);
    assert_eq(j_pub.allowed, true);
}

#[test_proc]
proc test_mmu_bridge_proc {
    terminator: chan<bool> out;
    cli_req_s: chan<MmuClientReq> out;
    cli_rsp_r: chan<gpu_types::AmbRsp> in;
    cp_reg_s: chan<(u8, u32)> out;
    mem_req_r: chan<gpu_types::AmbReq> in;
    mem_rsp_s: chan<gpu_types::AmbRsp> out;

    init { () }

    config(terminator: chan<bool> out) {
        let (cli_req_s, cli_req_r) = chan<MmuClientReq>("cli_req");
        let (cli_rsp_s, cli_rsp_r) = chan<gpu_types::AmbRsp>("cli_rsp");
        let (cp_reg_s, cp_reg_r) = chan<(u8, u32), u32:2>("cp_reg");
        let (l2_req_s, l2_req_r) = chan<L2TlbSramReq>("l2_req");
        let (l2_rsp_s, l2_rsp_r) = chan<L2TlbSramRsp>("l2_rsp");
        let (mem_req_s, mem_req_r) = chan<gpu_types::AmbReq>("mem_req");
        let (mem_rsp_s, mem_rsp_r) = chan<gpu_types::AmbRsp>("mem_rsp");
        spawn MmuBridgeProc(cli_req_r, cli_rsp_s, cp_reg_r, l2_req_s, l2_rsp_r, mem_req_s, mem_rsp_r);
        spawn L2TlbSramStubProc(l2_req_r, l2_rsp_s);
        (terminator, cli_req_s, cli_rsp_r, cp_reg_s, mem_req_r, mem_rsp_s)
    }

    next(state: ()) {
        // 0. Program session 1 root PT via atg_cp_mmu sub-bus
        let tok = send(join(), cp_reg_s, (CP_MMU_SESSION, u32:1));
        let tok = send(tok, cp_reg_s, (CP_MMU_ROOT_PT, u32:0x0010_0000));

        // 1. L1/L2 miss -> 4-level walker (4 fetches with tag 0xFE) -> refill -> translated read
        let tok = send(tok, cli_req_s, MmuClientReq {
            write: false, exec: false, va: u64:0x0000_2040, be: u32:0xFFFFFFFF,
            wdata: u32[8]:[u32:0, ...], tag: u8:0x11, session: u4:1, is_protected_session: false,
        });
        let tok = for (lvl, t): (u32, token) in u32:0..u32:4 {
            let (t2, wreq) = recv(t, mem_req_r);
            assert_eq(wreq.tag, gpu_types::AMB_MMU_WALK_KEY);
            if lvl == u32:0 {
                assert_eq(wreq.line, gpu_types::amb_addr_to_line(u64:0x0010_0000));
            } else {};
            let pte_data = if lvl < u32:3 {
                u32[8]:[u32:0x0020_0001, u32:0, u32:0x0020_0001, u32:0,
                        u32:0x0020_0001, u32:0, u32:0x0020_0001, u32:0] // PDE PPN=0x20, V=1
            } else {
                u32[8]:[u32:0x0005_0007, u32:0, u32:0x0005_0007, u32:0,
                        u32:0x0005_0007, u32:0, u32:0x0005_0007, u32:0] // Leaf PPN=0x50, V|R|W
            };
            send(t2, mem_rsp_s, gpu_types::AmbRsp {
                write: false, tag: wreq.tag, rdata: pte_data, error: false,
            })
        }(tok);
        let (tok, mreq) = recv(tok, mem_req_r);
        assert_eq(mreq.line, gpu_types::amb_addr_to_line(u64:0x0005_0040));
        let tok = send(tok, mem_rsp_s, gpu_types::AmbRsp {
            write: false, tag: mreq.tag, rdata: u32[8]:[u32:0xCAFEBABE, ...], error: false,
        });
        let (tok, crsp) = recv(tok, cli_rsp_r);
        assert_eq(crsp.error, false);
        assert_eq(crsp.rdata[0], u32:0xCAFEBABE);

        // 2. L1 hit with exec=true (X=0) -> suppressed, returns error=true without hitting mem_req
        let tok = send(tok, cli_req_s, MmuClientReq {
            write: false, exec: true, va: u64:0x0000_2040, be: u32:0xFFFFFFFF,
            wdata: u32[8]:[u32:0, ...], tag: u8:0x12, session: u4:1, is_protected_session: false,
        });
        let (tok, frsp) = recv(tok, cli_rsp_r);
        assert_eq(frsp.error, true);

        // 3. VA[63:40] != 0 -> suppressed PAGE_FAULT
        let tok = send(tok, cli_req_s, MmuClientReq {
            write: false, exec: false, va: u64:0x0100_0000_2040, be: u32:0xFFFFFFFF,
            wdata: u32[8]:[u32:0, ...], tag: u8:0x13, session: u4:1, is_protected_session: false,
        });
        let (tok, vrsp) = recv(tok, cli_rsp_r);
        assert_eq(vrsp.error, true);

        // 4. CP_MMU_FLUSH (session 1) flushes both L1 and L2 -> next access re-walks
        let tok = send(tok, cp_reg_s, (CP_MMU_FLUSH, u32:0x0000_0011));
        let tok = send(tok, cli_req_s, MmuClientReq {
            write: false, exec: false, va: u64:0x0000_2040, be: u32:0xFFFFFFFF,
            wdata: u32[8]:[u32:0, ...], tag: u8:0x14, session: u4:1, is_protected_session: false,
        });
        let tok = for (lvl, t): (u32, token) in u32:0..u32:4 {
            let (t2, wreq) = recv(t, mem_req_r);
            assert_eq(wreq.tag, gpu_types::AMB_MMU_WALK_KEY);
            let pte_data = if lvl < u32:3 {
                u32[8]:[u32:0x0020_0001, u32:0, u32:0x0020_0001, u32:0,
                        u32:0x0020_0001, u32:0, u32:0x0020_0001, u32:0]
            } else {
                u32[8]:[u32:0x0005_0007, u32:0, u32:0x0005_0007, u32:0,
                        u32:0x0005_0007, u32:0, u32:0x0005_0007, u32:0]
            };
            send(t2, mem_rsp_s, gpu_types::AmbRsp {
                write: false, tag: wreq.tag, rdata: pte_data, error: false,
            })
        }(tok);
        let (tok, mreq4) = recv(tok, mem_req_r);
        assert_eq(mreq4.line, gpu_types::amb_addr_to_line(u64:0x0005_0040));
        let tok = send(tok, mem_rsp_s, gpu_types::AmbRsp {
            write: false, tag: mreq4.tag, rdata: u32[8]:[u32:0xBEEF_CAFE, ...], error: false,
        });
        let (tok, crsp4) = recv(tok, cli_rsp_r);
        assert_eq(crsp4.error, false);
        assert_eq(crsp4.rdata[0], u32:0xBEEF_CAFE);

        send(tok, terminator, true);
    }
}

#[test]
fn test_mc_prot_session0_kernel() {
    // Session 0 (slot 0) bypasses ownership on non-protected granule
    let ok0 = mc_prot_judge(u8:0x03, u6:0, true, false, false, false, false, false, false);
    assert_eq(ok0.allowed, true);
    // Session 0 (slot 0) still refused on PROTECTED granule
    let bad0 = mc_prot_judge(u8:0x03, u6:0, false, false, false, false, false, true, false);
    assert_eq(bad0.allowed, false);
    assert_eq(bad0.fault_kind, gpu_types::GHCI_FAULT_KIND_PROT_FAULT);
}
