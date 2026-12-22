// Lumiere GPU - Memory Management Unit (MMU) Model
// Reference: spec/gpu/mmu/atg_mmu.md, rtl/gpu/mmu/atg_mmu.v, rtl/gpu/mmu/atg_tlb_l1.v

import common.gpu_types;

pub const MMU_ACC_READ: u2 = u2:0;
pub const MMU_ACC_WRITE: u2 = u2:1;
pub const MMU_ACC_EXEC: u2 = u2:2;

pub const MMU_FAULT_NONE: u4 = u4:0;
pub const MMU_FAULT_PAGE_FAULT: u4 = u4:9;      // FAULT_GPU_PAGE_FAULT
pub const MMU_FAULT_PERM_VIOLATION: u4 = u4:10; // FAULT_GPU_PERM_VIOLATION

pub const MMU_CMD_TRANSLATE: u2 = u2:0;
pub const MMU_CMD_REFILL: u2 = u2:1;
pub const MMU_CMD_FLUSH: u2 = u2:2;

// ============================================================================
// Data Types
// ============================================================================

pub struct Sv32Va {
    vpn1: u10,
    vpn0: u10,
    offset: u12,
}

pub struct TlbEntry {
    valid: bool,
    session_id: u4,
    vpn: u20,
    pfn: u20,
    perm_r: bool,
    perm_w: bool,
    perm_x: bool,
    perm_u: bool,
}

pub struct TlbLookupResult {
    hit: bool,
    hit_idx: u2,
    entry: TlbEntry,
}

pub struct MmuReq {
    cmd: u2,               // MMU_CMD_TRANSLATE / REFILL / FLUSH
    session_id: u4,
    va: u32,
    acc_type: u2,          // MMU_ACC_READ / WRITE / EXEC
    is_user: bool,
    refill_pfn: u20,
    refill_r: bool,
    refill_w: bool,
    refill_x: bool,
    refill_u: bool,
    flush_all: bool,
    flush_by_range: bool,
}

pub struct MmuRsp {
    hit: bool,
    pa: u32,
    fault: bool,
    fault_kind: u4,
}

// ============================================================================
// Combinational Helpers
// ============================================================================

pub fn empty_tlb_entry() -> TlbEntry {
    TlbEntry {
        valid: false,
        session_id: u4:0,
        vpn: u20:0,
        pfn: u20:0,
        perm_r: false,
        perm_w: false,
        perm_x: false,
        perm_u: false,
    }
}

pub fn decode_sv32_va(va: u32) -> Sv32Va {
    Sv32Va {
        offset: va[0:12],
        vpn0: va[12:22],
        vpn1: va[22:32],
    }
}

// Sv32 Level-1 Page Directory Entry physical address:
// PDE_ADDR = (root_pt_ppn << 12) + (vpn1 * 4)
pub fn sv32_pde_addr(root_pt_ppn: u20, va: u32) -> u32 {
    let dec = decode_sv32_va(va);
    ((root_pt_ppn as u32) << u32:12) + ((dec.vpn1 as u32) << u32:2)
}

// Sv32 Level-2 Page Table Entry physical address:
// PTE_ADDR = (pde_pfn << 12) + (vpn0 * 4)
pub fn sv32_pte_addr(pde: u32, va: u32) -> u32 {
    let dec = decode_sv32_va(va);
    let pde_pfn = pde[12:32];
    ((pde_pfn as u32) << u32:12) + ((dec.vpn0 as u32) << u32:2)
}

// Assemble 32-bit physical address from 20-bit PFN and 12-bit page offset.
pub fn translate_4k_pa(pfn: u20, va: u32) -> u32 {
    ((pfn as u32) << u32:12) | (va[0:12] as u32)
}

// Check R/W/X/U permissions for a page table / TLB entry.
// Returns (allowed, fault_kind).
pub fn check_permissions(
    valid: bool,
    perm_r: bool,
    perm_w: bool,
    perm_x: bool,
    perm_u: bool,
    is_user: bool,
    acc_type: u2,
) -> (bool, u4) {
    if !valid {
        (false, MMU_FAULT_PAGE_FAULT)
    } else if is_user && !perm_u {
        (false, MMU_FAULT_PERM_VIOLATION)
    } else {
        let acc_ok = match acc_type {
            u2:0 => perm_r,
            u2:1 => perm_w,
            u2:2 => perm_x,
            _ => false,
        };
        if acc_ok {
            (true, MMU_FAULT_NONE)
        } else {
            (false, MMU_FAULT_PERM_VIOLATION)
        }
    }
}

// 4-entry fully-associative TLB lookup.
pub fn tlb_lookup(entries: TlbEntry[4], session_id: u4, vpn: u20) -> TlbLookupResult {
    let (hit, idx, ent) = for (i, (h, hi, e)): (u32, (bool, u2, TlbEntry)) in u32:0..u32:4 {
        let cand = entries[i];
        let matched = cand.valid && (cand.session_id == session_id) && (cand.vpn == vpn);
        if !h && matched {
            (true, i as u2, cand)
        } else {
            (h, hi, e)
        }
    }((false, u2:0, empty_tlb_entry()));

    TlbLookupResult {
        hit: hit,
        hit_idx: idx,
        entry: ent,
    }
}

// 4-entry TLB refill: prefers first invalid slot, otherwise evicts repl_ptr (FIFO/RR).
pub fn tlb_refill(entries: TlbEntry[4], repl_ptr: u2, new_entry: TlbEntry) -> (TlbEntry[4], u2) {
    let (found_inv, inv_idx) = for (i, (f, idx)): (u32, (bool, u2)) in u32:0..u32:4 {
        if !f && !entries[i].valid {
            (true, i as u2)
        } else {
            (f, idx)
        }
    }((false, u2:0));

    let target_idx = if found_inv { inv_idx } else { repl_ptr };
    let next_ptr = if found_inv { repl_ptr } else { repl_ptr + u2:1 };
    let updated = update(entries, target_idx, new_entry);
    (updated, next_ptr)
}

// TLB invalidation supporting flush-all, per-session, and per-VPN range flush.
pub fn tlb_flush(
    entries: TlbEntry[4],
    flush_all: bool,
    flush_session: u4,
    flush_by_range: bool,
    flush_vpn: u20,
) -> TlbEntry[4] {
    for (i, acc): (u32, TlbEntry[4]) in u32:0..u32:4 {
        let e = acc[i];
        let match_sess = flush_all || (e.session_id == flush_session);
        let match_vpn = !flush_by_range || (e.vpn == flush_vpn);
        if e.valid && match_sess && match_vpn {
            update(acc, i, TlbEntry { valid: false, ..e })
        } else {
            acc
        }
    }(entries)
}

// ============================================================================
// Proc State Machine: MmuTlbProc
// ============================================================================

pub struct MmuTlbState {
    entries: TlbEntry[4],
    repl_ptr: u2,
    hit_count: u32,
    miss_count: u32,
    fault_count: u32,
}

pub proc MmuTlbProc {
    req_in: chan<MmuReq> in;
    rsp_out: chan<MmuRsp> out;

    init {
        let e = empty_tlb_entry();
        MmuTlbState {
            entries: [e, e, e, e],
            repl_ptr: u2:0,
            hit_count: u32:0,
            miss_count: u32:0,
            fault_count: u32:0,
        }
    }

    config(req_in: chan<MmuReq> in, rsp_out: chan<MmuRsp> out) {
        (req_in, rsp_out)
    }

    next(state: MmuTlbState) {
        let (tok, req) = recv(join(), req_in);
        let vpn = req.va[12:32];

        if req.cmd == MMU_CMD_REFILL {
            let new_e = TlbEntry {
                valid: true,
                session_id: req.session_id,
                vpn: vpn,
                pfn: req.refill_pfn,
                perm_r: req.refill_r,
                perm_w: req.refill_w,
                perm_x: req.refill_x,
                perm_u: req.refill_u,
            };
            let (next_entries, next_ptr) = tlb_refill(state.entries, state.repl_ptr, new_e);
            let rsp = MmuRsp {
                hit: false,
                pa: translate_4k_pa(req.refill_pfn, req.va),
                fault: false,
                fault_kind: MMU_FAULT_NONE,
            };
            send(tok, rsp_out, rsp);
            MmuTlbState {
                entries: next_entries,
                repl_ptr: next_ptr,
                ..state
            }
        } else if req.cmd == MMU_CMD_FLUSH {
            let next_entries = tlb_flush(
                state.entries,
                req.flush_all,
                req.session_id,
                req.flush_by_range,
                vpn,
            );
            let rsp = MmuRsp {
                hit: false,
                pa: u32:0,
                fault: false,
                fault_kind: MMU_FAULT_NONE,
            };
            send(tok, rsp_out, rsp);
            MmuTlbState {
                entries: next_entries,
                ..state
            }
        } else {
            // MMU_CMD_TRANSLATE
            let lk = tlb_lookup(state.entries, req.session_id, vpn);
            if !lk.hit {
                let rsp = MmuRsp {
                    hit: false,
                    pa: u32:0,
                    fault: true,
                    fault_kind: MMU_FAULT_PAGE_FAULT,
                };
                send(tok, rsp_out, rsp);
                MmuTlbState {
                    miss_count: state.miss_count + u32:1,
                    fault_count: state.fault_count + u32:1,
                    ..state
                }
            } else {
                let (ok, fkind) = check_permissions(
                    lk.entry.valid,
                    lk.entry.perm_r,
                    lk.entry.perm_w,
                    lk.entry.perm_x,
                    lk.entry.perm_u,
                    req.is_user,
                    req.acc_type,
                );
                let pa = if ok { translate_4k_pa(lk.entry.pfn, req.va) } else { u32:0 };
                let rsp = MmuRsp {
                    hit: true,
                    pa: pa,
                    fault: !ok,
                    fault_kind: fkind,
                };
                send(tok, rsp_out, rsp);
                MmuTlbState {
                    hit_count: state.hit_count + u32:1,
                    fault_count: if !ok { state.fault_count + u32:1 } else { state.fault_count },
                    ..state
                }
            }
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_mmu_sv32_walk_addrs() {
    let va = u32:0x8040_2123;
    // vpn1 = 0x201, vpn0 = 0x002, offset = 0x123
    let dec = decode_sv32_va(va);
    assert_eq(dec.vpn1, u10:0x201);
    assert_eq(dec.vpn0, u10:0x002);
    assert_eq(dec.offset, u12:0x123);

    // root_pt_ppn = 0x10000 -> base 0x10000000 + (0x201 << 2) = 0x10000804
    assert_eq(sv32_pde_addr(u20:0x10000, va), u32:0x1000_0804);
    // pde = 0x2000_0001 -> pte base 0x20000000 + (0x002 << 2) = 0x20000008
    assert_eq(sv32_pte_addr(u32:0x2000_0001, va), u32:0x2000_0008);
    assert_eq(translate_4k_pa(u20:0x34567, va), u32:0x3456_7123);
}

#[test]
fn test_mmu_permissions() {
    assert_eq(check_permissions(false, true, true, true, true, true, MMU_ACC_READ), (false, MMU_FAULT_PAGE_FAULT));
    assert_eq(check_permissions(true, true, false, false, true, true, MMU_ACC_READ), (true, MMU_FAULT_NONE));
    assert_eq(check_permissions(true, true, false, false, true, true, MMU_ACC_WRITE), (false, MMU_FAULT_PERM_VIOLATION));
    assert_eq(check_permissions(true, true, true, false, false, true, MMU_ACC_READ), (false, MMU_FAULT_PERM_VIOLATION));
    assert_eq(check_permissions(true, true, true, true, false, false, MMU_ACC_EXEC), (true, MMU_FAULT_NONE));
}

#[test]
fn test_mmu_tlb_lookup_refill_flush() {
    let e = empty_tlb_entry();
    let t0 = [e, e, e, e];
    let e1 = TlbEntry {
        valid: true,
        session_id: u4:1,
        vpn: u20:0x12345,
        pfn: u20:0xABCDE,
        perm_r: true,
        perm_w: true,
        perm_x: false,
        perm_u: true,
    };
    let (t1, ptr1) = tlb_refill(t0, u2:0, e1);
    assert_eq(ptr1, u2:0);
    let lk1 = tlb_lookup(t1, u4:1, u20:0x12345);
    assert_eq(lk1.hit, true);
    assert_eq(lk1.entry.pfn, u20:0xABCDE);

    // Wrong session misses
    let lk_miss = tlb_lookup(t1, u4:2, u20:0x12345);
    assert_eq(lk_miss.hit, false);

    // Flush session 1
    let t2 = tlb_flush(t1, false, u4:1, false, u20:0);
    let lk_after = tlb_lookup(t2, u4:1, u20:0x12345);
    assert_eq(lk_after.hit, false);
}

#[test_proc]
proc test_mmu_tlb_proc {
    terminator: chan<bool> out;
    req_p: chan<MmuReq> out;
    rsp_c: chan<MmuRsp> in;

    config(terminator: chan<bool> out) {
        let (req_p, req_c) = chan<MmuReq>("mmu_req");
        let (rsp_p, rsp_c) = chan<MmuRsp>("mmu_rsp");
        spawn MmuTlbProc(req_c, rsp_p);
        (terminator, req_p, rsp_c)
    }

    init { () }

    next(_: ()) {
        let base_req = MmuReq {
            cmd: MMU_CMD_TRANSLATE,
            session_id: u4:3,
            va: u32:0x1000_2345,
            acc_type: MMU_ACC_READ,
            is_user: true,
            refill_pfn: u20:0x55555,
            refill_r: true,
            refill_w: false,
            refill_x: false,
            refill_u: true,
            flush_all: false,
            flush_by_range: false,
        };

        // 1. Initial translate -> miss / page fault
        let tok = send(join(), req_p, base_req);
        let (tok, r1) = recv(tok, rsp_c);
        assert_eq(r1.hit, false);
        assert_eq(r1.fault, true);
        assert_eq(r1.fault_kind, MMU_FAULT_PAGE_FAULT);

        // 2. Refill TLB
        let tok = send(tok, req_p, MmuReq { cmd: MMU_CMD_REFILL, ..base_req });
        let (tok, r2) = recv(tok, rsp_c);
        assert_eq(r2.fault, false);
        assert_eq(r2.pa, u32:0x5555_5345);

        // 3. Translate read -> hit, PA = 0x55555345
        let tok = send(tok, req_p, base_req);
        let (tok, r3) = recv(tok, rsp_c);
        assert_eq(r3.hit, true);
        assert_eq(r3.fault, false);
        assert_eq(r3.pa, u32:0x5555_5345);

        // 4. Translate write -> hit, permission violation
        let tok = send(tok, req_p, MmuReq { acc_type: MMU_ACC_WRITE, ..base_req });
        let (tok, r4) = recv(tok, rsp_c);
        assert_eq(r4.hit, true);
        assert_eq(r4.fault, true);
        assert_eq(r4.fault_kind, MMU_FAULT_PERM_VIOLATION);

        // 5. Flush by range -> subsequent translate misses
        let tok = send(tok, req_p, MmuReq { cmd: MMU_CMD_FLUSH, flush_by_range: true, ..base_req });
        let (tok, _) = recv(tok, rsp_c);
        let tok = send(tok, req_p, base_req);
        let (tok, r5) = recv(tok, rsp_c);
        assert_eq(r5.hit, false);
        assert_eq(r5.fault, true);

        send(tok, terminator, true);
    }
}
