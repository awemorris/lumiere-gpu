// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// NoC / 4x2 Crossbar Interconnect Functional Model

import common.gpu_types;

// ============================================================================
// Constants
// ============================================================================

//
// Address-Map Slave IDs (returned by decode_slave)
//

pub const SLAVE_VRAM: u2 = u2:0;        // Local VRAM / Memory Controller
pub const SLAVE_MMIO: u2 = u2:1;        // Host Control Registers & Display MMIO
pub const SLAVE_SRAM: u2 = u2:2;        // On-chip SRAM / Scratchpad / CPU DMEM
pub const SLAVE_FAULT: u2 = u2:3;       // Unmapped address fault

// ============================================================================
// Structs
// ============================================================================

//
// Address Map & Arbitration Structures
//

// Programmable 3-region physical address map for slave decode.
pub struct FabricAddrMap {
    mmio_base: u32,                     // MMIO window inclusive base address
    mmio_limit: u32,                    // MMIO window exclusive limit address
    sram_base: u32,                     // On-chip SRAM inclusive base address
    sram_limit: u32,                    // On-chip SRAM exclusive limit address
    vram_base: u32,                     // Local VRAM inclusive base address
    vram_limit: u32,                    // Local VRAM exclusive limit address
}

// Output of the 4-way round-robin arbiter.
pub struct Arb4Result {
    any_grant: bool,                    // True if at least one requester was granted
    grant_idx: u2,                      // Winning master index (0..3)
    grant_1h: u4,                       // One-hot grant mask
    next_rr_ptr: u2,                    // Updated round-robin priority pointer
}

// Combined arbitration result for the 4x2 crossbar.
pub struct Xbar4x2ArbResult {
    s0_grant_valid: bool,               // True if slave port 0 granted a master
    s0_master_idx: u2,                  // Master index granted on slave port 0
    s0_next_rr: u2,                     // Next RR pointer for slave port 0
    s1_grant_valid: bool,               // True if slave port 1 granted a master
    s1_master_idx: u2,                  // Master index granted on slave port 1
    s1_next_rr: u2,                     // Next RR pointer for slave port 1
    master_grant_1h: u4,                // Combined one-hot master grant mask
}

//
// AXI-like Beat / Response & Crossbar State Structures
//

// Single AXI-like request beat routed through the fabric.
pub struct FabricBeat {
    valid: bool,                        // Beat valid flag
    write: bool,                        // True for write beat, false for read request
    addr: u32,                          // Target 32-bit byte address
    data: u64,                          // 64-bit write payload
    strb: u8,                           // 8-bit byte write strobe
    tag: u8,                            // 8-bit transaction tag (upper 2 bits = master ID)
    last: bool,                         // Final beat of burst flag
}

// Single AXI-like response beat returned from a slave port.
pub struct FabricRsp {
    valid: bool,                        // Response valid flag
    write: bool,                        // True for write response, false for read data
    data: u64,                          // 64-bit read payload
    tag: u8,                            // 8-bit transaction tag
    error: bool,                        // True on slave error response
    last: bool,                         // Final beat of response burst flag
}

// Persistent round-robin, burst-lock, and collision-response buffer state of FabricXbarProc.
pub struct FabricXbarState {
    rr_ptr_s0: u2,                      // Round-robin pointer for slave port 0
    rr_ptr_s1: u2,                      // Round-robin pointer for slave port 1
    locked_s0: bool,                    // True when slave port 0 is locked to a burst
    lock_master_s0: u2,                 // Master ID holding slave port 0 lock
    locked_s1: bool,                    // True when slave port 1 is locked to a burst
    lock_master_s1: u2,                 // Master ID holding slave port 1 lock
    pending_rsp_valid: bool,            // True if a colliding s1_rsp is buffered for next cycle
    pending_rsp_mid: u2,                // Target master ID for buffered response
    pending_rsp: FabricRsp,             // Buffered colliding response
    pending_rsp2_valid: bool,           // Secondary buffer for back-to-back collisions
    pending_rsp2_mid: u2,               // Target master ID for secondary buffered response
    pending_rsp2: FabricRsp,            // Secondary buffered colliding response
}

// Single-cycle input bundle to FabricXbarProc.
pub struct FabricXbarStepIn {
    m_beats: FabricBeat[4],             // Incoming request beats from 4 masters
    s0_rsp: FabricRsp,                  // Incoming response from slave port 0
    s1_rsp: FabricRsp,                  // Incoming response from slave port 1
}

// Single-cycle output bundle from FabricXbarProc.
pub struct FabricXbarStepOut {
    s0_beat: FabricBeat,                // Routed request beat to slave port 0
    s1_beat: FabricBeat,                // Routed request beat to slave port 1
    m_rsps: FabricRsp[4],               // Demuxed responses back to 4 masters
    m_grant_1h: u4,                     // One-hot master grant mask
    fault_1h: u4,                       // One-hot unmapped-address fault mask
}

//
// AMBA NoC (AMB) 2-to-1 Mux State Structure
//

// Pending client request & RR/tag-owner state for AmbNocMuxProc (preserves full 8-bit tag).
pub struct AmbNocMuxState {
    rr_next: u1,                        // Round-robin preference (0=c0, 1=c1)
    pending0_valid: bool,               // True if a client-0 AmbReq is buffered
    pending0_req: gpu_types::AmbReq,    // Buffered client-0 AmbReq
    pending1_valid: bool,               // True if a client-1 AmbReq is buffered
    pending1_req: gpu_types::AmbReq,    // Buffered client-1 AmbReq
    rsp_owner: u1[256],                 // Recorded client ID indexed by full 8-bit tag
    tag_busy: bool[256],                // True while an 8-bit tag has an inflight upstream req
}

// AMBA NoC topology variant selected by CFG_SU_NOC_ACTIVE (atg1.md §3.3).
pub enum NocTopology : u2 {
    TREE = 0,                           // atg_mc_tree (2-stage flat crossbar)
    NOC_FAT_TREE = 1,                   // atg_mc_noc (2D Fat-Tree for NSU > 2 or USE_NOC_FABRIC)
    RING = 2,                           // atg_mc_ring
}

// ============================================================================
// Functions
// ============================================================================

//
// Address-Map Slave Decode
//

// Return the default KC705 fabric address map (MMIO, SRAM, and VRAM windows).
pub fn default_fabric_addr_map() -> FabricAddrMap {
    FabricAddrMap {
        mmio_base: u32:0x0000_0000,
        mmio_limit: u32:0x0002_0000,  // 128 KiB HCR/DISP window
        sram_base: u32:0x0010_0000,
        sram_limit: u32:0x0020_0000,  // 1 MiB on-chip SRAM
        vram_base: u32:0x8000_0000,
        vram_limit: u32:0xC000_0000,  // 1 GiB local VRAM (KC705 LOCAL_BASE/BYTES)
    }
}

// Decode a 32-bit physical address into a target slave ID (SLAVE_*).
pub fn decode_slave(addr: u32, addr_map: FabricAddrMap) -> u2 {
    if addr >= addr_map.mmio_base && addr < addr_map.mmio_limit {
        SLAVE_MMIO
    } else if addr >= addr_map.sram_base && addr < addr_map.sram_limit {
        SLAVE_SRAM
    } else if addr >= addr_map.vram_base && addr < addr_map.vram_limit {
        SLAVE_VRAM
    } else {
        SLAVE_FAULT
    }
}

// Map 3-way slave ID into 2-port crossbar slave index (0=VRAM, 1=MMIO/SRAM) and fault flag.
pub fn slave_to_xbar_port(slave_id: u2) -> (u1, bool) {
    match slave_id {
        u2:0 => (u1:0, false),  // SLAVE_VRAM -> Xbar port 0
        u2:1 => (u1:1, false),  // SLAVE_MMIO -> Xbar port 1
        u2:2 => (u1:1, false),  // SLAVE_SRAM -> Xbar port 1
        _ => (u1:0, true),      // SLAVE_FAULT
    }
}

// Determine AXI destination ID (0 = local VRAM, 1 = host memory).
pub fn decode_axi_dest_id(addr: u32, local_base: u32, local_bytes: u32) -> u1 {
    if local_bytes == u32:0 {
        u1:0
    } else if addr >= local_base && (addr - local_base) < local_bytes {
        u1:0
    } else {
        u1:1
    }
}

//
// 4-Way Round-Robin & 4x2 Crossbar Arbitration
//

// Arbitrate 4 requesters in round-robin order starting at rr_ptr.
pub fn arb_rr_4(req: u4, rr_ptr: u2) -> Arb4Result {
    let any = req != u4:0;
    let r0 = req[0+:bool];
    let r1 = req[1+:bool];
    let r2 = req[2+:bool];
    let r3 = req[3+:bool];

    let idx = match rr_ptr {
        u2:0 => if r0 { u2:0 } else if r1 { u2:1 } else if r2 { u2:2 } else { u2:3 },
        u2:1 => if r1 { u2:1 } else if r2 { u2:2 } else if r3 { u2:3 } else { u2:0 },
        u2:2 => if r2 { u2:2 } else if r3 { u2:3 } else if r0 { u2:0 } else { u2:1 },
        _ => if r3 { u2:3 } else if r0 { u2:0 } else if r1 { u2:1 } else { u2:2 },
    };

    let g1h = if any { (u4:1 << (idx as u4)) } else { u4:0 };
    let next_ptr = if any { idx + u2:1 } else { rr_ptr };

    Arb4Result {
        any_grant: any,
        grant_idx: idx,
        grant_1h: g1h,
        next_rr_ptr: next_ptr,
    }
}

// Arbitrate 4 masters across 2 slave ports with independent round-robin pointers.
pub fn xbar_arbitrate_4x2(
    m_valid: u4,
    m_target_port: u1[4],
    rr_ptr_s0: u2,
    rr_ptr_s1: u2,
) -> Xbar4x2ArbResult {
    let req_s0 =
        ((if m_valid[0+:bool] && (m_target_port[0] == u1:0) { u4:1 } else { u4:0 })) |
        ((if m_valid[1+:bool] && (m_target_port[1] == u1:0) { u4:2 } else { u4:0 })) |
        ((if m_valid[2+:bool] && (m_target_port[2] == u1:0) { u4:4 } else { u4:0 })) |
        ((if m_valid[3+:bool] && (m_target_port[3] == u1:0) { u4:8 } else { u4:0 }));

    let req_s1 =
        ((if m_valid[0+:bool] && (m_target_port[0] == u1:1) { u4:1 } else { u4:0 })) |
        ((if m_valid[1+:bool] && (m_target_port[1] == u1:1) { u4:2 } else { u4:0 })) |
        ((if m_valid[2+:bool] && (m_target_port[2] == u1:1) { u4:4 } else { u4:0 })) |
        ((if m_valid[3+:bool] && (m_target_port[3] == u1:1) { u4:8 } else { u4:0 }));

    let arb0 = arb_rr_4(req_s0, rr_ptr_s0);
    let arb1 = arb_rr_4(req_s1, rr_ptr_s1);

    Xbar4x2ArbResult {
        s0_grant_valid: arb0.any_grant,
        s0_master_idx: arb0.grant_idx,
        s0_next_rr: arb0.next_rr_ptr,
        s1_grant_valid: arb1.any_grant,
        s1_master_idx: arb1.grant_idx,
        s1_next_rr: arb1.next_rr_ptr,
        master_grant_1h: arb0.grant_1h | arb1.grant_1h,
    }
}

//
// Beat/Response Constructors & Tag Routing (rtl/gpu/fabric/atg_tx_rt.v)
//

// Construct a zeroed/invalid FabricBeat.
pub fn zero_fabric_beat() -> FabricBeat {
    FabricBeat {
        valid: false,
        write: false,
        addr: u32:0,
        data: u64:0,
        strb: u8:0,
        tag: u8:0,
        last: false,
    }
}

// Construct a zeroed/invalid FabricRsp.
pub fn zero_fabric_rsp() -> FabricRsp {
    FabricRsp {
        valid: false,
        write: false,
        data: u64:0,
        tag: u8:0,
        error: false,
        last: false,
    }
}

// Inject 2-bit master ID into upper bits [7:6] of 8-bit tag (atg_tx_rt convention).
pub fn inject_master_tag(orig_tag: u8, master_id: u2) -> u8 {
    ((master_id as u8) << u8:6) | (orig_tag & u8:0x3F)
}

// Extract 2-bit master ID and restore lower 6-bit tag.
pub fn extract_master_tag(routed_tag: u8) -> (u2, u8) {
    let master_id = routed_tag[6:8];
    let orig_tag = routed_tag & u8:0x3F;
    (master_id, orig_tag)
}

// Inject 1-bit client ID into MSB [7] of 8-bit AMB tag (am_amb_mux N=2 convention).
pub fn inject_amb_tag(orig_tag: u8, client_id: u1) -> u8 {
    ((client_id as u8) << u8:7) | (orig_tag & u8:0x7F)
}

// Extract 1-bit client ID and restore lower 7-bit AMB tag.
pub fn extract_amb_tag(routed_tag: u8) -> (u1, u8) {
    (routed_tag[7:8], routed_tag & u8:0x7F)
}

// Route a single beat through tag injection.
pub fn prepare_slave_beat(beat: FabricBeat, master_id: u2) -> FabricBeat {
    FabricBeat {
        valid: beat.valid,
        write: beat.write,
        addr: beat.addr,
        data: beat.data,
        strb: beat.strb,
        tag: inject_master_tag(beat.tag, master_id),
        last: beat.last,
    }
}

// Route a response back to its originating master.
pub fn route_slave_rsp(rsp: FabricRsp) -> (u2, FabricRsp) {
    let (master_id, orig_tag) = extract_master_tag(rsp.tag);
    let out_rsp = FabricRsp {
        valid: rsp.valid,
        write: rsp.write,
        data: rsp.data,
        tag: orig_tag,
        error: rsp.error,
        last: rsp.last,
    };
    (master_id, out_rsp)
}

//
// 4x2 Crossbar State Initialization & Step Logic
//

// Return initial FabricXbarState with cleared RR pointers and burst locks.
pub fn init_fabric_xbar_state() -> FabricXbarState {
    FabricXbarState {
        rr_ptr_s0: u2:0,
        rr_ptr_s1: u2:0,
        locked_s0: false,
        lock_master_s0: u2:0,
        locked_s1: false,
        lock_master_s1: u2:0,
        pending_rsp_valid: false,
        pending_rsp_mid: u2:0,
        pending_rsp: zero_fabric_rsp(),
        pending_rsp2_valid: false,
        pending_rsp2_mid: u2:0,
        pending_rsp2: zero_fabric_rsp(),
    }
}

// Execute one combinational step of the 4x2 crossbar with burst-lock and response demux.
pub fn fabric_xbar_step(
    state: FabricXbarState,
    inp: FabricXbarStepIn,
    addr_map: FabricAddrMap,
) -> (FabricXbarState, FabricXbarStepOut) {
    let b0 = inp.m_beats[0];
    let b1 = inp.m_beats[1];
    let b2 = inp.m_beats[2];
    let b3 = inp.m_beats[3];

    let slv0 = decode_slave(b0.addr, addr_map);
    let slv1 = decode_slave(b1.addr, addr_map);
    let slv2 = decode_slave(b2.addr, addr_map);
    let slv3 = decode_slave(b3.addr, addr_map);

    let (p0, f0) = slave_to_xbar_port(slv0);
    let (p1, f1) = slave_to_xbar_port(slv1);
    let (p2, f2) = slave_to_xbar_port(slv2);
    let (p3, f3) = slave_to_xbar_port(slv3);

    let fault_1h =
        (if b0.valid && f0 { u4:1 } else { u4:0 }) |
        (if b1.valid && f1 { u4:2 } else { u4:0 }) |
        (if b2.valid && f2 { u4:4 } else { u4:0 }) |
        (if b3.valid && f3 { u4:8 } else { u4:0 });

    let valid_mask =
        (if b0.valid && !f0 { u4:1 } else { u4:0 }) |
        (if b1.valid && !f1 { u4:2 } else { u4:0 }) |
        (if b2.valid && !f2 { u4:4 } else { u4:0 }) |
        (if b3.valid && !f3 { u4:8 } else { u4:0 });

    let targets = u1[4]:[p0, p1, p2, p3];

    // If a slave port is locked to a multi-beat burst, mask other masters on that port.
    let eff_valid_s0 = if state.locked_s0 {
        valid_mask & (u4:1 << (state.lock_master_s0 as u4))
    } else {
        valid_mask
    };
    let eff_valid_s1 = if state.locked_s1 {
        valid_mask & (u4:1 << (state.lock_master_s1 as u4))
    } else {
        valid_mask
    };

    let arb0 = xbar_arbitrate_4x2(eff_valid_s0, targets, state.rr_ptr_s0, state.rr_ptr_s1);
    let arb1 = xbar_arbitrate_4x2(eff_valid_s1, targets, state.rr_ptr_s0, state.rr_ptr_s1);

    let s0_beat = if arb0.s0_grant_valid {
        prepare_slave_beat(inp.m_beats[arb0.s0_master_idx], arb0.s0_master_idx)
    } else {
        zero_fabric_beat()
    };

    let s1_beat = if arb1.s1_grant_valid {
        prepare_slave_beat(inp.m_beats[arb1.s1_master_idx], arb1.s1_master_idx)
    } else {
        zero_fabric_beat()
    };

    let next_locked_s0 = if arb0.s0_grant_valid {
        !s0_beat.last
    } else {
        state.locked_s0
    };
    let next_lock_m_s0 = if arb0.s0_grant_valid && !state.locked_s0 {
        arb0.s0_master_idx
    } else {
        state.lock_master_s0
    };

    let next_locked_s1 = if arb1.s1_grant_valid {
        !s1_beat.last
    } else {
        state.locked_s1
    };
    let next_lock_m_s1 = if arb1.s1_grant_valid && !state.locked_s1 {
        arb1.s1_master_idx
    } else {
        state.lock_master_s1
    };

    let next_rr_s0 = if !state.locked_s0 && arb0.s0_grant_valid && s0_beat.last {
        arb0.s0_next_rr
    } else if state.locked_s0 && arb0.s0_grant_valid && s0_beat.last {
        state.lock_master_s0 + u2:1
    } else {
        state.rr_ptr_s0
    };

    let next_rr_s1 = if !state.locked_s1 && arb1.s1_grant_valid && s1_beat.last {
        arb1.s1_next_rr
    } else if state.locked_s1 && arb1.s1_grant_valid && s1_beat.last {
        state.lock_master_s1 + u2:1
    } else {
        state.rr_ptr_s1
    };

    // Route responses from s0, s1, and any buffered collision response back to masters (never drop).
    let (r0_mid, r0_out) = route_slave_rsp(inp.s0_rsp);
    let (r1_mid, r1_out) = route_slave_rsp(inp.s1_rsp);
    let collide = inp.s0_rsp.valid && inp.s1_rsp.valid && (r0_mid == r1_mid);
    let use_pend_0 = state.pending_rsp_valid && (state.pending_rsp_mid == u2:0) &&
                     !(inp.s0_rsp.valid && r0_mid == u2:0) && !(inp.s1_rsp.valid && r1_mid == u2:0);
    let use_pend_1 = state.pending_rsp_valid && (state.pending_rsp_mid == u2:1) &&
                     !(inp.s0_rsp.valid && r0_mid == u2:1) && !(inp.s1_rsp.valid && r1_mid == u2:1);
    let use_pend_2 = state.pending_rsp_valid && (state.pending_rsp_mid == u2:2) &&
                     !(inp.s0_rsp.valid && r0_mid == u2:2) && !(inp.s1_rsp.valid && r1_mid == u2:2);
    let use_pend_3 = state.pending_rsp_valid && (state.pending_rsp_mid == u2:3) &&
                     !(inp.s0_rsp.valid && r0_mid == u2:3) && !(inp.s1_rsp.valid && r1_mid == u2:3);

    let m_rsp0 = if inp.s0_rsp.valid && r0_mid == u2:0 { r0_out }
                 else if inp.s1_rsp.valid && r1_mid == u2:0 { r1_out }
                 else if use_pend_0 { state.pending_rsp }
                 else { zero_fabric_rsp() };
    let m_rsp1 = if inp.s0_rsp.valid && r0_mid == u2:1 { r0_out }
                 else if inp.s1_rsp.valid && r1_mid == u2:1 { r1_out }
                 else if use_pend_1 { state.pending_rsp }
                 else { zero_fabric_rsp() };
    let m_rsp2 = if inp.s0_rsp.valid && r0_mid == u2:2 { r0_out }
                 else if inp.s1_rsp.valid && r1_mid == u2:2 { r1_out }
                 else if use_pend_2 { state.pending_rsp }
                 else { zero_fabric_rsp() };
    let m_rsp3 = if inp.s0_rsp.valid && r0_mid == u2:3 { r0_out }
                 else if inp.s1_rsp.valid && r1_mid == u2:3 { r1_out }
                 else if use_pend_3 { state.pending_rsp }
                 else { zero_fabric_rsp() };

    let drained_pend = use_pend_0 || use_pend_1 || use_pend_2 || use_pend_3;
    let (next_pend_v, next_pend_mid, next_pend_rsp, next_pend2_v, next_pend2_mid, next_pend2_rsp) =
        if state.pending_rsp_valid && !drained_pend {
            // Cannot drain primary pending buffer this cycle: preserve it and queue any new collision in secondary.
            let p2_v = collide || state.pending_rsp2_valid;
            let p2_mid = if collide { r1_mid } else { state.pending_rsp2_mid };
            let p2_rsp = if collide { r1_out } else { state.pending_rsp2 };
            (true, state.pending_rsp_mid, state.pending_rsp, p2_v, p2_mid, p2_rsp)
        } else if state.pending_rsp_valid && drained_pend && state.pending_rsp2_valid {
            // Primary drained, promote secondary to primary and save new collision in secondary.
            (true, state.pending_rsp2_mid, state.pending_rsp2, collide, r1_mid, r1_out)
        } else {
            // Primary either empty or drained with empty secondary.
            (collide, r1_mid, r1_out, false, u2:0, zero_fabric_rsp())
        };

    let grant_1h =
        (if arb0.s0_grant_valid { (u4:1 << (arb0.s0_master_idx as u4)) } else { u4:0 }) |
        (if arb1.s1_grant_valid { (u4:1 << (arb1.s1_master_idx as u4)) } else { u4:0 });

    let next_state = FabricXbarState {
        rr_ptr_s0: next_rr_s0,
        rr_ptr_s1: next_rr_s1,
        locked_s0: next_locked_s0,
        lock_master_s0: next_lock_m_s0,
        locked_s1: next_locked_s1,
        lock_master_s1: next_lock_m_s1,
        pending_rsp_valid: next_pend_v,
        pending_rsp_mid: next_pend_mid,
        pending_rsp: next_pend_rsp,
        pending_rsp2_valid: next_pend2_v,
        pending_rsp2_mid: next_pend2_mid,
        pending_rsp2: next_pend2_rsp,
    };

    let step_out = FabricXbarStepOut {
        s0_beat: s0_beat,
        s1_beat: s1_beat,
        m_rsps: FabricRsp[4]:[m_rsp0, m_rsp1, m_rsp2, m_rsp3],
        m_grant_1h: grant_1h,
        fault_1h: fault_1h,
    };

    (next_state, step_out)
}

//
// AMBA NoC Topology & Flit Encoding (atg1.md §3.3, atg_mc_amb2rt)
//

// Select AMBA NoC interconnect topology from CFG_SU_NOC_ACTIVE.
pub fn noc_select_topology() -> NocTopology {
    if gpu_types::CFG_SU_NOC_ACTIVE { NocTopology::NOC_FAT_TREE } else { NocTopology::TREE }
}

// Pack an AmbReq into an AMBA NoC request header flit (atg_mc_amb2rt).
pub fn amb_to_flit_header(
    req: gpu_types::AmbReq, client: u8, route: u8, prio: bool, outside: bool,
) -> gpu_types::AmbFlitHeader {
    gpu_types::AmbFlitHeader {
        prio: prio,
        write: req.write,
        outside: outside,
        chk: req.chk,
        tag: req.tag,
        client: client,
        route: route,
        line: req.line,
        be: req.be,
        tbl: req.tbl,
        slot: req.slot,
        client_hi: client[4:8],
        session: req.session,
        exec_type: req.exec_type,
    }
}

// Unpack an AMBA NoC response flit into an AmbRsp.
pub fn flit_to_amb_rsp(flit: gpu_types::AmbFlitRsp) -> gpu_types::AmbRsp {
    gpu_types::AmbRsp {
        write: flit.write,
        tag: flit.tag,
        rdata: flit.rdata,
        error: flit.error,
    }
}

// Arbitrate 4-port 2D Fat-Tree root router (atg_rt4): PRIO=1 (CP) wins, else RR.
pub fn noc_rt4_arbitrate(req_v: u4, prio_v: u4, rr_ptr: u2) -> Arb4Result {
    let hi = req_v & prio_v;
    let mask = if hi != u4:0 { hi } else { req_v };
    arb_rr_4(mask, rr_ptr)
}

// ============================================================================
// Procedures
// ============================================================================

//
// FabricXbarProc
//

// Stateful 4x2 crossbar interconnect proc with burst locking and response routing.
pub proc FabricXbarProc {
    in_ch: chan<FabricXbarStepIn> in;
    out_ch: chan<FabricXbarStepOut> out;

    config(in_ch: chan<FabricXbarStepIn> in, out_ch: chan<FabricXbarStepOut> out) {
        (in_ch, out_ch)
    }

    init { init_fabric_xbar_state() }

    next(state: FabricXbarState) {
        let (tok, inp) = recv(join(), in_ch);
        let (next_state, step_out) = fabric_xbar_step(state, inp, default_fabric_addr_map());
        send(tok, out_ch, step_out);
        next_state
    }
}

//
// AmbNocMuxProc (2-to-1 AMBA NoC Mux, rtl/library/bus/am_amb_mux.v)
//

// Merge 2 AMBA NoC client ports into 1 upstream port with fair RR arbitration and full 8-bit tag preservation.
pub proc AmbNocMuxProc {
    c0_req_r: chan<gpu_types::AmbReq> in;
    c1_req_r: chan<gpu_types::AmbReq> in;
    up_req_s: chan<gpu_types::AmbReq> out;
    up_rsp_r: chan<gpu_types::AmbRsp> in;
    c0_rsp_s: chan<gpu_types::AmbRsp> out;
    c1_rsp_s: chan<gpu_types::AmbRsp> out;

    config(
        c0_req_r: chan<gpu_types::AmbReq> in,
        c1_req_r: chan<gpu_types::AmbReq> in,
        up_req_s: chan<gpu_types::AmbReq> out,
        up_rsp_r: chan<gpu_types::AmbRsp> in,
        c0_rsp_s: chan<gpu_types::AmbRsp> out,
        c1_rsp_s: chan<gpu_types::AmbRsp> out,
    ) {
        (c0_req_r, c1_req_r, up_req_s, up_rsp_r, c0_rsp_s, c1_rsp_s)
    }

    init {
        AmbNocMuxState {
            rr_next: u1:0,
            pending0_valid: false,
            pending0_req: gpu_types::zero_amb_req(),
            pending1_valid: false,
            pending1_req: gpu_types::zero_amb_req(),
            rsp_owner: u1[256]:[u1:0, ...],
            tag_busy: bool[256]:[false, ...],
        }
    }

    next(state: AmbNocMuxState) {
        let (tok_rsp, up_rsp, rsp_v) = recv_non_blocking(join(), up_rsp_r, gpu_types::zero_amb_rsp());
        let (tok0, c0_req, c0_v) = if !state.pending0_valid {
            recv_non_blocking(join(), c0_req_r, gpu_types::zero_amb_req())
        } else {
            (join(), state.pending0_req, true)
        };
        let (tok1, c1_req, c1_v) = if !state.pending1_valid {
            recv_non_blocking(join(), c1_req_r, gpu_types::zero_amb_req())
        } else {
            (join(), state.pending1_req, true)
        };

        let c0_elig = c0_v && !state.tag_busy[c0_req.tag];
        let c1_elig = c1_v && !state.tag_busy[c1_req.tag];
        let send_req_v = c0_elig || c1_elig;
        let pick_c1 = if c0_elig && c1_elig { state.rr_next == u1:1 } else { c1_elig };
        let win_req = if pick_c1 { c1_req } else { c0_req };
        let win_id = if pick_c1 { u1:1 } else { u1:0 };
        send_if(join(tok0, tok1), up_req_s, send_req_v, win_req);

        let next_rr = if c0_elig && c1_elig { !state.rr_next } else { state.rr_next };
        let next_p0_v = c0_v && (!c0_elig || pick_c1);
        let next_p1_v = c1_v && (!c1_elig || !pick_c1);
        let next_owner = if send_req_v {
            update(state.rsp_owner, win_req.tag, win_id)
        } else {
            state.rsp_owner
        };
        let busy_after_send = if send_req_v {
            update(state.tag_busy, win_req.tag, true)
        } else {
            state.tag_busy
        };
        let next_busy = if rsp_v {
            update(busy_after_send, up_rsp.tag, false)
        } else {
            busy_after_send
        };

        let rsp_cid = next_owner[up_rsp.tag];
        send_if(tok_rsp, c0_rsp_s, rsp_v && (rsp_cid == u1:0), up_rsp);
        send_if(tok_rsp, c1_rsp_s, rsp_v && (rsp_cid == u1:1), up_rsp);

        AmbNocMuxState {
            rr_next: next_rr,
            pending0_valid: next_p0_v,
            pending0_req: if next_p0_v { c0_req } else { gpu_types::zero_amb_req() },
            pending1_valid: next_p1_v,
            pending1_req: if next_p1_v { c1_req } else { gpu_types::zero_amb_req() },
            rsp_owner: next_owner,
            tag_busy: next_busy,
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_decode_slave_and_axi_id() {
    let amap = default_fabric_addr_map();
    assert_eq(decode_slave(u32:0x0000_0038, amap), SLAVE_MMIO);
    assert_eq(decode_slave(u32:0x0001_FFFC, amap), SLAVE_MMIO);
    assert_eq(decode_slave(u32:0x0010_0000, amap), SLAVE_SRAM);
    assert_eq(decode_slave(u32:0x001F_FFF0, amap), SLAVE_SRAM);
    assert_eq(decode_slave(u32:0x8000_0000, amap), SLAVE_VRAM);
    assert_eq(decode_slave(u32:0xBFFF_FFFC, amap), SLAVE_VRAM);
    assert_eq(decode_slave(u32:0x4000_0000, amap), SLAVE_FAULT);

    assert_eq(slave_to_xbar_port(SLAVE_VRAM), (u1:0, false));
    assert_eq(slave_to_xbar_port(SLAVE_MMIO), (u1:1, false));
    assert_eq(slave_to_xbar_port(SLAVE_SRAM), (u1:1, false));
    assert_eq(slave_to_xbar_port(SLAVE_FAULT), (u1:0, true));

    // Local vs host AXI ID
    assert_eq(decode_axi_dest_id(u32:0x8000_1000, u32:0x8000_0000, u32:0x4000_0000), u1:0);
    assert_eq(decode_axi_dest_id(u32:0x1000_0000, u32:0x8000_0000, u32:0x4000_0000), u1:1);
    assert_eq(decode_axi_dest_id(u32:0x1000_0000, u32:0, u32:0), u1:0);
}

#[test]
fn test_arb_rr_4_fairness() {
    let a0 = arb_rr_4(u4:0b1111, u2:0);
    assert_eq(a0.any_grant, true);
    assert_eq(a0.grant_idx, u2:0);
    assert_eq(a0.grant_1h, u4:0b0001);
    assert_eq(a0.next_rr_ptr, u2:1);

    let a1 = arb_rr_4(u4:0b1111, a0.next_rr_ptr);
    assert_eq(a1.grant_idx, u2:1);
    assert_eq(a1.next_rr_ptr, u2:2);

    let a2 = arb_rr_4(u4:0b1111, a1.next_rr_ptr);
    assert_eq(a2.grant_idx, u2:2);
    assert_eq(a2.next_rr_ptr, u2:3);

    let a3 = arb_rr_4(u4:0b1111, a2.next_rr_ptr);
    assert_eq(a3.grant_idx, u2:3);
    assert_eq(a3.next_rr_ptr, u2:0);

    let empty = arb_rr_4(u4:0b0000, u2:2);
    assert_eq(empty.any_grant, false);
    assert_eq(empty.grant_1h, u4:0);
    assert_eq(empty.next_rr_ptr, u2:2);
}

#[test]
fn test_xbar_4x2_parallel_and_contention() {
    // Master 0 -> port 0 (VRAM), Master 2 -> port 1 (MMIO): both granted simultaneously
    let targets = u1[4]:[u1:0, u1:0, u1:1, u1:1];
    let res = xbar_arbitrate_4x2(u4:0b0101, targets, u2:0, u2:0);
    assert_eq(res.s0_grant_valid, true);
    assert_eq(res.s0_master_idx, u2:0);
    assert_eq(res.s1_grant_valid, true);
    assert_eq(res.s1_master_idx, u2:2);
    assert_eq(res.master_grant_1h, u4:0b0101);
}

#[test]
fn test_tag_injection_and_routing() {
    let tag = inject_master_tag(u8:0x2A, u2:3);
    assert_eq(tag, u8:0xEA);
    let (mid, orig) = extract_master_tag(tag);
    assert_eq(mid, u2:3);
    assert_eq(orig, u8:0x2A);
}

#[test_proc]
proc test_fabric_xbar_proc {
    terminator: chan<bool> out;
    in_ch: chan<FabricXbarStepIn> out;
    out_ch: chan<FabricXbarStepOut> in;

    config(terminator: chan<bool> out) {
        let (in_s, in_r) = chan<FabricXbarStepIn>("in_ch");
        let (out_s, out_r) = chan<FabricXbarStepOut>("out_ch");
        spawn FabricXbarProc(in_r, out_s);
        (terminator, in_s, out_r)
    }

    init { () }

    next(state: ()) {
        let zbeat = zero_fabric_beat();
        let zrsp = zero_fabric_rsp();

        // Cycle 1: Master 0 sends beat 0 of 2-beat VRAM burst; Master 1 also requests VRAM;
        //          Master 2 sends single-beat MMIO write.
        let m0_b0 = FabricBeat {
            valid: true, write: true, addr: u32:0x8000_1000,
            data: u64:0x1111_2222_3333_4444, strb: u8:0xFF, tag: u8:0x05, last: false,
        };
        let m1_b0 = FabricBeat {
            valid: true, write: false, addr: u32:0x8000_2000,
            data: u64:0, strb: u8:0, tag: u8:0x09, last: true,
        };
        let m2_b0 = FabricBeat {
            valid: true, write: true, addr: u32:0x0000_0038,
            data: u64:0x0000_0001, strb: u8:0x0F, tag: u8:0x03, last: true,
        };

        let tok = send(join(), in_ch, FabricXbarStepIn {
            m_beats: FabricBeat[4]:[m0_b0, m1_b0, m2_b0, zbeat],
            s0_rsp: zrsp,
            s1_rsp: zrsp,
        });
        let (tok, out1) = recv(tok, out_ch);
        assert_eq(out1.s0_beat.valid, true);
        assert_eq(out1.s0_beat.tag, inject_master_tag(u8:0x05, u2:0));
        assert_eq(out1.s0_beat.last, false);
        assert_eq(out1.s1_beat.valid, true);
        assert_eq(out1.s1_beat.tag, inject_master_tag(u8:0x03, u2:2));
        assert_eq(out1.m_grant_1h, u4:0b0101);
        assert_eq(out1.fault_1h, u4:0);

        // Cycle 2: Master 0 sends beat 1 (last=true); Master 1 still waiting on VRAM;
        //          Slave 1 returns response for Master 2.
        let m0_b1 = FabricBeat {
            valid: true, write: true, addr: u32:0x8000_1008,
            data: u64:0x5555_6666_7777_8888, strb: u8:0xFF, tag: u8:0x05, last: true,
        };
        let s1_r = FabricRsp {
            valid: true, write: true, data: u64:0,
            tag: inject_master_tag(u8:0x03, u2:2), error: false, last: true,
        };
        let tok = send(tok, in_ch, FabricXbarStepIn {
            m_beats: FabricBeat[4]:[m0_b1, m1_b0, zbeat, zbeat],
            s0_rsp: zrsp,
            s1_rsp: s1_r,
        });
        let (tok, out2) = recv(tok, out_ch);
        // Port 0 remains locked to Master 0 until last=true
        assert_eq(out2.s0_beat.valid, true);
        assert_eq(out2.s0_beat.tag, inject_master_tag(u8:0x05, u2:0));
        assert_eq(out2.s0_beat.last, true);
        assert_eq(out2.m_grant_1h, u4:0b0001);
        assert_eq(out2.m_rsps[2].valid, true);
        assert_eq(out2.m_rsps[2].tag, u8:0x03);

        // Cycle 3: Master 1 now wins VRAM port; Master 3 sends unmapped address (fault).
        let m3_fault = FabricBeat {
            valid: true, write: false, addr: u32:0x5000_0000,
            data: u64:0, strb: u8:0, tag: u8:0x01, last: true,
        };
        let tok = send(tok, in_ch, FabricXbarStepIn {
            m_beats: FabricBeat[4]:[zbeat, m1_b0, zbeat, m3_fault],
            s0_rsp: zrsp,
            s1_rsp: zrsp,
        });
        let (tok, out3) = recv(tok, out_ch);
        assert_eq(out3.s0_beat.valid, true);
        assert_eq(out3.s0_beat.tag, inject_master_tag(u8:0x09, u2:1));
        assert_eq(out3.fault_1h, u4:0b1000);

        send(tok, terminator, true);
    }
}

#[test_proc]
proc test_amb_noc_mux_proc {
    terminator: chan<bool> out;
    c0_req_s: chan<gpu_types::AmbReq> out;
    c1_req_s: chan<gpu_types::AmbReq> out;
    up_req_r: chan<gpu_types::AmbReq> in;
    up_rsp_s: chan<gpu_types::AmbRsp> out;
    c0_rsp_r: chan<gpu_types::AmbRsp> in;
    c1_rsp_r: chan<gpu_types::AmbRsp> in;

    config(terminator: chan<bool> out) {
        let (c0_req_s, c0_req_r) = chan<gpu_types::AmbReq>("c0_req");
        let (c1_req_s, c1_req_r) = chan<gpu_types::AmbReq>("c1_req");
        let (up_req_s, up_req_r) = chan<gpu_types::AmbReq>("up_req");
        let (up_rsp_s, up_rsp_r) = chan<gpu_types::AmbRsp>("up_rsp");
        let (c0_rsp_s, c0_rsp_r) = chan<gpu_types::AmbRsp>("c0_rsp");
        let (c1_rsp_s, c1_rsp_r) = chan<gpu_types::AmbRsp>("c1_rsp");
        spawn AmbNocMuxProc(c0_req_r, c1_req_r, up_req_s, up_rsp_r, c0_rsp_s, c1_rsp_s);
        (terminator, c0_req_s, c1_req_s, up_req_r, up_rsp_s, c0_rsp_r, c1_rsp_r)
    }

    init { () }

    next(_: ()) {
        let req0 = gpu_types::AmbReq {
            write: true, line: u35:0x100, be: u32:0xFFFF_FFFF,
            wdata: u32[8]:[u32:0xAAAA_BBBB, ...], tag: u8:0x12, chk: false,
            tbl: false, slot: u6:0, session: u4:0, exec_type: gpu_types::AMB_EXEC_WRITE,
        };
        let req1 = gpu_types::AmbReq {
            write: false, line: u35:0x200, be: u32:0,
            wdata: u32[8]:[u32:0, ...], tag: gpu_types::AMB_MMU_WALK_KEY, chk: true,
            tbl: false, slot: u6:1, session: u4:2, exec_type: gpu_types::AMB_EXEC_READ,
        };
        // Send both c0 and c1; full 8-bit tag 0xFE is preserved without bit-7 truncation
        let tok0 = send(join(), c0_req_s, req0);
        let tok1 = send(join(), c1_req_s, req1);
        let (tok, up0) = recv(join(tok0, tok1), up_req_r);
        assert_eq(up0.line, u35:0x100);
        assert_eq(up0.tag, u8:0x12);
        let (tok, up1) = recv(tok, up_req_r);
        assert_eq(up1.line, u35:0x200);
        assert_eq(up1.tag, gpu_types::AMB_MMU_WALK_KEY);

        // Route responses back to c0 and c1 (including AmbRsp.error == true propagation)
        let tok = send(tok, up_rsp_s, gpu_types::AmbRsp {
            write: true, tag: up0.tag, rdata: u32[8]:[u32:0, ...], error: false,
        });
        let (tok, r0) = recv(tok, c0_rsp_r);
        assert_eq(r0.tag, u8:0x12);
        assert_eq(r0.write, true);
        assert_eq(r0.error, false);

        let tok = send(tok, up_rsp_s, gpu_types::AmbRsp {
            write: false, tag: up1.tag, rdata: u32[8]:[u32:0, ...], error: true,
        });
        let (tok, r1) = recv(tok, c1_rsp_r);
        assert_eq(r1.tag, gpu_types::AMB_MMU_WALK_KEY);
        assert_eq(r1.error, true);

        // Colliding low-nibble tags (0x32 on c0, 0x42 on c1) must route independently
        let req0_col = gpu_types::AmbReq { tag: u8:0x32, line: u35:0x300, ..req0 };
        let req1_col = gpu_types::AmbReq { tag: u8:0x42, line: u35:0x400, ..req1 };
        let tok0c = send(tok, c0_req_s, req0_col);
        let tok1c = send(tok, c1_req_s, req1_col);
        let (tok, upc0) = recv(join(tok0c, tok1c), up_req_r);
        let (tok, upc1) = recv(tok, up_req_r);
        assert_eq(upc0.line != upc1.line, true);
        let tok = send(tok, up_rsp_s, gpu_types::AmbRsp {
            write: false, tag: u8:0x42, rdata: u32[8]:[u32:0x42, ...], error: false,
        });
        let (tok, rc1) = recv(tok, c1_rsp_r);
        assert_eq(rc1.tag, u8:0x42);
        assert_eq(rc1.rdata[0], u32:0x42);
        let tok = send(tok, up_rsp_s, gpu_types::AmbRsp {
            write: true, tag: u8:0x32, rdata: u32[8]:[u32:0x32, ...], error: false,
        });
        let (tok, rc0) = recv(tok, c0_rsp_r);
        assert_eq(rc0.tag, u8:0x32);
        assert_eq(rc0.rdata[0], u32:0x32);

        send(tok, terminator, true);
    }
}

#[test]
fn test_fabric_collision_and_noc_helpers() {
    let amap = default_fabric_addr_map();
    let st = init_fabric_xbar_state();
    let zbeat = zero_fabric_beat();
    let rsp_s0 = FabricRsp { valid: true, write: false, data: u64:0x1111, tag: u8:0x01, error: false, last: true };
    let rsp_s1 = FabricRsp { valid: true, write: false, data: u64:0x2222, tag: u8:0x02, error: false, last: true };
    let inp1 = FabricXbarStepIn {
        m_beats: FabricBeat[4]:[zbeat, ...], s0_rsp: rsp_s0, s1_rsp: rsp_s1,
    };
    let (st1, out1) = fabric_xbar_step(st, inp1, amap);
    assert_eq(out1.m_rsps[0].data, u64:0x1111);
    assert_eq(st1.pending_rsp_valid, true);

    // Back-to-back collision on master 0 must not drop buffered 0x2222
    let rsp_s0b = FabricRsp { valid: true, write: false, data: u64:0x3333, tag: u8:0x03, error: false, last: true };
    let rsp_s1b = FabricRsp { valid: true, write: false, data: u64:0x4444, tag: u8:0x04, error: false, last: true };
    let inp2 = FabricXbarStepIn {
        m_beats: FabricBeat[4]:[zbeat, ...], s0_rsp: rsp_s0b, s1_rsp: rsp_s1b,
    };
    let (st2, out2) = fabric_xbar_step(st1, inp2, amap);
    assert_eq(out2.m_rsps[0].data, u64:0x3333);
    assert_eq(st2.pending_rsp_valid, true);
    assert_eq(st2.pending_rsp.data, u64:0x2222);
    assert_eq(st2.pending_rsp2_valid, true);
    assert_eq(st2.pending_rsp2.data, u64:0x4444);

    // Drain both buffered responses cleanly
    let zrsp = zero_fabric_rsp();
    let inp3 = FabricXbarStepIn { m_beats: FabricBeat[4]:[zbeat, ...], s0_rsp: zrsp, s1_rsp: zrsp };
    let (st3, out3) = fabric_xbar_step(st2, inp3, amap);
    assert_eq(out3.m_rsps[0].data, u64:0x2222);
    let (st4, out4) = fabric_xbar_step(st3, inp3, amap);
    assert_eq(out4.m_rsps[0].data, u64:0x4444);
    assert_eq(st4.pending_rsp_valid, false);
    assert_eq(st4.pending_rsp2_valid, false);

    let topo = noc_select_topology();
    assert_eq(topo, if gpu_types::CFG_SU_NOC_ACTIVE { NocTopology::NOC_FAT_TREE } else { NocTopology::TREE });

    let req = gpu_types::AmbReq {
        write: true, line: u35:0x123, be: u32:0xFFFF_FFFF,
        wdata: u32[8]:[u32:0, ...], tag: u8:0x5A, chk: true, tbl: false,
        slot: u6:2, session: u4:1, exec_type: gpu_types::AMB_EXEC_WRITE,
    };
    let hdr = amb_to_flit_header(req, u8:3, u8:7, false, false);
    assert_eq(hdr.tag, u8:0x5A);
    assert_eq(hdr.client, u8:3);
    assert_eq(hdr.route, u8:7);

    let flit = gpu_types::AmbFlitRsp {
        write: true, error: false, tag: u8:0x5A, route: u8:7,
        rdata: u32[8]:[u32:0xCAFE, ...],
    };
    let arsp = flit_to_amb_rsp(flit);
    assert_eq(arsp.tag, u8:0x5A);
    assert_eq(arsp.rdata[0], u32:0xCAFE);

    let arb4 = noc_rt4_arbitrate(u4:0b1010, u4:0b0010, u2:0);
    assert_eq(arb4.any_grant, true);
    assert_eq(arb4.grant_idx, u2:1);
}
