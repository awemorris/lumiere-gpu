// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Top-Level GPU Pipeline, IRQ, Tile Dispatch, and BLT-NoC Integration Model

import common.gpu_types;
import fabric.fabric;
import blt.blt;
import mc.mc;

// ============================================================================
// Constants
// ============================================================================

//
// Compile-Time Feature Switches (DSLX equivalent of Verilog `ifdef ENABLE_*)
//

pub const ENABLE_BLT: bool = true;              // Enable 2D/3D Blitter NoC integration

//
// GPU_STATUS Register Bit Positions (ghci_regs.vh & atg_top.v)
//

pub const STATUS_BIT_RUNNING: u5 = u5:0;        // GPU pipeline active
pub const STATUS_BIT_HALTED: u5 = u5:1;         // Command processor halted
pub const STATUS_BIT_FAULTED: u5 = u5:2;        // Unrecoverable fault latched
pub const STATUS_BIT_BLT_BUSY: u5 = u5:3;       // Blitter engine busy
pub const STATUS_BIT_VF_BUSY: u5 = u5:4;        // Vertex Fetch unit busy
pub const STATUS_BIT_RX_BUSY: u5 = u5:5;        // Rasterizer unit busy
pub const STATUS_BIT_TU_BUSY: u5 = u5:6;        // Texture Unit busy
pub const STATUS_BIT_ROP_BUSY: u5 = u5:7;       // Render Output unit busy
pub const STATUS_BIT_MC_IDLE: u5 = u5:8;        // Memory Controller idle
pub const STATUS_BIT_SU_BUSY: u5 = u5:9;        // Shader Unit busy
pub const STATUS_BIT_SA_BUSY: u5 = u5:10;       // Scalar / Address unit busy
pub const STATUS_BIT_RING_EMPTY: u5 = u5:11;    // Command ring buffer empty
pub const STATUS_BIT_MEM_READY: u5 = u5:12;     // External memory interface ready
pub const STATUS_BIT_AXI_STUCK: u5 = u5:13;     // AXI bus timeout / stuck indicator
pub const STATUS_BIT_QUIESCE: u5 = u5:14;       // Pipeline quiesced for session switch

//
// IRQ Status / Mask Bit Positions (atg_cp_irq.md)
//

pub const IRQ_BIT_FENCE: u4 = u4:0;             // Fence completion interrupt
pub const IRQ_BIT_FAULT: u4 = u4:1;             // GPU fault interrupt
pub const IRQ_BIT_WATCHDOG: u4 = u4:2;          // Watchdog timeout interrupt
pub const IRQ_BIT_DISPLAY: u4 = u4:3;           // Primary display vsync/underflow IRQ
pub const IRQ_BIT_SOFT: u4 = u4:5;              // Software-triggered IRQ (IRQ_SET)
pub const IRQ_BIT_HALTED: u4 = u4:6;            // CP halted interrupt
pub const IRQ_DISP2_BASE: u4 = u4:9;            // Secondary display IRQ base bit

// ============================================================================
// Structs
// ============================================================================

//
// GPU Status & IRQ Structures
//

// Per-unit busy and status flags aggregated into GPU_STATUS.
pub struct GpuUnitBusy {
    running: bool,                      // Pipeline running flag
    halted: bool,                       // CP halted flag
    faulted: bool,                      // Fault latched flag
    blt_busy: bool,                     // BLT engine busy
    vf_busy: bool,                      // Vertex Fetch busy
    rx_busy: bool,                      // Rasterizer busy
    tu_busy: bool,                      // Texture Unit busy
    rop_busy: bool,                     // ROP busy
    mc_idle: bool,                      // Memory Controller idle
    su_busy: bool,                      // Shader Unit busy
    sa_busy: bool,                      // Scalar/Address unit busy
    ring_empty: bool,                   // Command ring empty
    mem_ready: bool,                    // Memory ready
    axi_stuck: bool,                    // AXI stuck indicator
    quiesce: bool,                      // Quiesce state active
}

// 13-bit interrupt status and enable mask state.
pub struct IrqState {
    status: u13,                        // Latched IRQ_STATUS bits (W1C)
    enable: u13,                        // IRQ_ENABLE mask bits
}

//
// Tile Dispatch Structures
//

// Workgroup/draw dispatch packet routed to an available shader tile.
pub struct TileDispatchPkt {
    valid: bool,                        // Packet valid flag
    op: u6,                             // GHCI dispatch opcode
    tile_mask: u4,                      // Eligible target tile bitmask
    wg_id: u16,                         // Workgroup identifier
    wg_size: u16,                       // Workgroup thread count
    pc: u32,                            // Starting shader program counter
}

// Result of 4-tile round-robin dispatch routing.
pub struct TileRouteResult {
    dispatched: bool,                   // True if packet was routed to a tile
    target_tile: u2,                    // Selected tile index (0..3)
    next_rr_ptr: u2,                    // Updated round-robin tile pointer
    tile_pkts: TileDispatchPkt[4],      // Per-tile routed output packets
}

//
// Top-Level Control Proc Structures
//

// Persistent state of GpuTopCtrlProc.
pub struct GpuTopCtrlState {
    irq: IrqState,                      // Interrupt status and enable state
    global_irq_en: bool,                // CTRL.IRQ_GLOBAL master enable
    tile_rr_ptr: u2,                    // Round-robin pointer for tile dispatch
    dispatched_count: u32,              // Cumulative dispatched tile packets
}

// Single-cycle input bundle to GpuTopCtrlProc.
pub struct GpuTopCtrlIn {
    core_rst: bool,                     // Synchronous core reset
    unit_busy: GpuUnitBusy,             // Per-unit busy/idle flags
    leaf_req_pending: bool,             // Outstanding leaf memory requests
    mc_chk_idle: bool,                  // Memory controller checker idle
    event_pulses: u13,                  // Incoming hardware IRQ event pulses
    w1c_ack: u13,                       // Host write-1-to-clear IRQ ack mask
    soft_set: bool,                     // Host IRQ_SET soft interrupt trigger
    new_enable: u13,                    // New IRQ_ENABLE mask value
    enable_we: bool,                    // Write enable for IRQ_ENABLE
    global_irq_en_we: bool,             // Write enable for CTRL.IRQ_GLOBAL
    new_global_irq_en: bool,            // New CTRL.IRQ_GLOBAL value
    dispatch_pkt: TileDispatchPkt,      // Incoming tile dispatch packet
    tile_avail: u4,                     // Bitmask of available/ready tiles
}

// Single-cycle output bundle from GpuTopCtrlProc.
pub struct GpuTopCtrlOut {
    gpu_status: u32,                    // Aggregated 32-bit GPU_STATUS register
    drain_ok: bool,                     // True when pipeline and MC are drained
    irq_level: bool,                    // Masked global interrupt output level
    irq_status: u13,                    // Current IRQ_STATUS bits
    irq_enable: u13,                    // Current IRQ_ENABLE bits
    dispatched: bool,                   // True if dispatch_pkt was accepted
    target_tile: u2,                    // Selected tile index (0..3)
    tile_pkts: TileDispatchPkt[4],      // Per-tile routed output packets
    dispatched_count: u32,              // Cumulative dispatched packet count
}

// ============================================================================
// Functions
// ============================================================================

//
// GPU_STATUS Aggregation & Drain Check (atg_top.v)
//

// Return an idle GpuUnitBusy struct with mc_idle, ring_empty, and mem_ready set.
pub fn zero_gpu_unit_busy() -> GpuUnitBusy {
    GpuUnitBusy {
        running: false,
        halted: false,
        faulted: false,
        blt_busy: false,
        vf_busy: false,
        rx_busy: false,
        tu_busy: false,
        rop_busy: false,
        mc_idle: true,
        su_busy: false,
        sa_busy: false,
        ring_empty: true,
        mem_ready: true,
        axi_stuck: false,
        quiesce: false,
    }
}

// Aggregate per-unit busy/state signals into the 32-bit GHCI GPU_STATUS word.
pub fn aggregate_gpu_status(b: GpuUnitBusy) -> u32 {
    (if b.running    { u32:1 << (STATUS_BIT_RUNNING as u32) }    else { u32:0 }) |
    (if b.halted     { u32:1 << (STATUS_BIT_HALTED as u32) }     else { u32:0 }) |
    (if b.faulted    { u32:1 << (STATUS_BIT_FAULTED as u32) }    else { u32:0 }) |
    (if b.blt_busy   { u32:1 << (STATUS_BIT_BLT_BUSY as u32) }   else { u32:0 }) |
    (if b.vf_busy    { u32:1 << (STATUS_BIT_VF_BUSY as u32) }    else { u32:0 }) |
    (if b.rx_busy    { u32:1 << (STATUS_BIT_RX_BUSY as u32) }    else { u32:0 }) |
    (if b.tu_busy    { u32:1 << (STATUS_BIT_TU_BUSY as u32) }    else { u32:0 }) |
    (if b.rop_busy   { u32:1 << (STATUS_BIT_ROP_BUSY as u32) }   else { u32:0 }) |
    (if b.mc_idle    { u32:1 << (STATUS_BIT_MC_IDLE as u32) }    else { u32:0 }) |
    (if b.su_busy    { u32:1 << (STATUS_BIT_SU_BUSY as u32) }    else { u32:0 }) |
    (if b.sa_busy    { u32:1 << (STATUS_BIT_SA_BUSY as u32) }    else { u32:0 }) |
    (if b.ring_empty { u32:1 << (STATUS_BIT_RING_EMPTY as u32) } else { u32:0 }) |
    (if b.mem_ready  { u32:1 << (STATUS_BIT_MEM_READY as u32) }  else { u32:0 }) |
    (if b.axi_stuck  { u32:1 << (STATUS_BIT_AXI_STUCK as u32) }  else { u32:0 }) |
    (if b.quiesce    { u32:1 << (STATUS_BIT_QUIESCE as u32) }    else { u32:0 })
}

// Return true if any execution unit (BLT, VF, RX, TU, ROP, SU, SA) is busy.
pub fn any_unit_busy(b: GpuUnitBusy) -> bool {
    b.blt_busy || b.vf_busy || b.rx_busy || b.tu_busy || b.rop_busy || b.su_busy || b.sa_busy
}

// Return true when all execution units and memory paths are drained for quiesce.
pub fn gpu_drain_ok(b: GpuUnitBusy, leaf_req_pending: bool, mc_chk_idle: bool) -> bool {
    !any_unit_busy(b) && !leaf_req_pending && mc_chk_idle && b.mc_idle
}

//
// IRQ Status / Mask / Ack Logic (atg_cp_irq.md)
//

// Return initial IrqState with status and enable cleared.
pub fn init_irq_state() -> IrqState {
    IrqState {
        status: u13:0,
        enable: u13:0,
    }
}

// Update IRQ_STATUS (W1C, set-wins-over-clear, IRQ_SET SOFT bit) and IRQ_ENABLE.
pub fn irq_update(
    state: IrqState,
    event_pulses: u13,
    w1c_ack: u13,
    soft_set: bool,
    new_enable: u13,
    enable_we: bool,
    core_rst: bool,
) -> IrqState {
    let soft_mask = if soft_set { (u13:1 << (IRQ_BIT_SOFT as u13)) } else { u13:0 };
    let all_sets = event_pulses | soft_mask;
    let next_status = if core_rst {
        u13:0
    } else {
        (state.status & !w1c_ack) | all_sets
    };
    let next_enable = if enable_we { new_enable } else { state.enable };
    IrqState {
        status: next_status,
        enable: next_enable,
    }
}

// Compute level interrupt output gated by CTRL.IRQ_GLOBAL.
pub fn irq_line(state: IrqState, global_irq_en: bool) -> bool {
    global_irq_en && ((state.status & state.enable) != u13:0)
}

//
// Tile Dispatch Packet Router (4-Tile Round-Robin Distributor)
//

// Construct a zeroed/invalid TileDispatchPkt.
pub fn zero_tile_dispatch_pkt() -> TileDispatchPkt {
    TileDispatchPkt {
        valid: false,
        op: gpu_types::GHCI_OP_NOP,
        tile_mask: u4:0,
        wg_id: u16:0,
        wg_size: u16:0,
        pc: u32:0,
    }
}

// Route an incoming dispatch/draw packet to one eligible available tile via round-robin.
pub fn route_tile_dispatch(
    pkt: TileDispatchPkt,
    tile_avail: u4,
    rr_ptr: u2,
) -> TileRouteResult {
    let eligible = if pkt.valid { pkt.tile_mask & tile_avail } else { u4:0 };
    let arb = fabric::arb_rr_4(eligible, rr_ptr);

    let z = zero_tile_dispatch_pkt();
    let p0 = if arb.any_grant && arb.grant_idx == u2:0 { pkt } else { z };
    let p1 = if arb.any_grant && arb.grant_idx == u2:1 { pkt } else { z };
    let p2 = if arb.any_grant && arb.grant_idx == u2:2 { pkt } else { z };
    let p3 = if arb.any_grant && arb.grant_idx == u2:3 { pkt } else { z };

    TileRouteResult {
        dispatched: arb.any_grant,
        target_tile: arb.grant_idx,
        next_rr_ptr: arb.next_rr_ptr,
        tile_pkts: TileDispatchPkt[4]:[p0, p1, p2, p3],
    }
}

//
// Top-Level Control Step
//

// Return initial GpuTopCtrlState with cleared IRQ, tile RR pointer, and dispatch counter.
pub fn init_gpu_top_ctrl_state() -> GpuTopCtrlState {
    GpuTopCtrlState {
        irq: init_irq_state(),
        global_irq_en: false,
        tile_rr_ptr: u2:0,
        dispatched_count: u32:0,
    }
}

// Execute one combinational step of GPU status, IRQ, and tile dispatch control.
pub fn gpu_top_ctrl_step(
    state: GpuTopCtrlState,
    inp: GpuTopCtrlIn,
) -> (GpuTopCtrlState, GpuTopCtrlOut) {
    let next_global_en = if inp.global_irq_en_we {
        inp.new_global_irq_en
    } else {
        state.global_irq_en
    };

    let next_irq = irq_update(
        state.irq,
        inp.event_pulses,
        inp.w1c_ack,
        inp.soft_set,
        inp.new_enable,
        inp.enable_we,
        inp.core_rst,
    );

    let route = if inp.core_rst {
        let z = zero_tile_dispatch_pkt();
        TileRouteResult {
            dispatched: false,
            target_tile: u2:0,
            next_rr_ptr: u2:0,
            tile_pkts: TileDispatchPkt[4]:[z, z, z, z],
        }
    } else {
        route_tile_dispatch(inp.dispatch_pkt, inp.tile_avail, state.tile_rr_ptr)
    };

    let next_count = if inp.core_rst {
        u32:0
    } else if route.dispatched {
        state.dispatched_count + u32:1
    } else {
        state.dispatched_count
    };

    let next_state = GpuTopCtrlState {
        irq: next_irq,
        global_irq_en: next_global_en,
        tile_rr_ptr: route.next_rr_ptr,
        dispatched_count: next_count,
    };

    let step_out = GpuTopCtrlOut {
        gpu_status: aggregate_gpu_status(inp.unit_busy),
        drain_ok: gpu_drain_ok(inp.unit_busy, inp.leaf_req_pending, inp.mc_chk_idle),
        irq_level: irq_line(next_irq, next_global_en),
        irq_status: next_irq.status,
        irq_enable: next_irq.enable,
        dispatched: route.dispatched,
        target_tile: route.target_tile,
        tile_pkts: route.tile_pkts,
        dispatched_count: next_count,
    };

    (next_state, step_out)
}

// ============================================================================
// Procedures
// ============================================================================

//
// GpuTopCtrlProc
//

// Top-level GPU control, status, IRQ, and tile dispatch proc.
pub proc GpuTopCtrlProc {
    in_ch: chan<GpuTopCtrlIn> in;
    out_ch: chan<GpuTopCtrlOut> out;

    config(in_ch: chan<GpuTopCtrlIn> in, out_ch: chan<GpuTopCtrlOut> out) {
        (in_ch, out_ch)
    }

    init { init_gpu_top_ctrl_state() }

    next(state: GpuTopCtrlState) {
        let (tok, inp) = recv(join(), in_ch);
        let (next_state, step_out) = gpu_top_ctrl_step(state, inp);
        send(tok, out_ch, step_out);
        next_state
    }
}

//
// Top-Level BLT <-> NoC/MC Integration (const if + chan + spawn)
//

// Bridge blt::BltMemReq/BltMemRsp onto mc::McArbiterProc (client 4 = BLT).
proc BltMcNocBridgeProc {
    blt_mem_req_r: chan<blt::BltMemReq> in;
    blt_mem_rsp_s: chan<blt::BltMemRsp> out;
    mc_in_s: chan<mc::McReq> out;
    mc_out_r: chan<mc::McGrant> in;

    config(
        blt_mem_req_r: chan<blt::BltMemReq> in,
        blt_mem_rsp_s: chan<blt::BltMemRsp> out,
        mc_in_s: chan<mc::McReq> out,
        mc_out_r: chan<mc::McGrant> in
    ) {
        (blt_mem_req_r, blt_mem_rsp_s, mc_in_s, mc_out_r)
    }

    init { () }

    next(state: ()) {
        let (tok, mreq) = recv(join(), blt_mem_req_r);
        let tok = send(tok, mc_in_s, mc::McReq {
            req_valid: u8:0b0001_0000,  // Client 4 = BLT
            high_mask: u8:0,
            dc_urgent: false,
            dc_panic: false,
            write: mreq.write,
            addr: mreq.addr,
            tag: u8:0,
            aperture_base: u32:0x0000_0000,
            aperture_limit: u32:0x1000_0000,
            local_base: u32:0x0000_0000,
            local_bytes: u32:0x1000_0000,
        });
        let (tok, mgrant) = recv(tok, mc_out_r);
        let granted = mgrant.valid && !mgrant.fault && (mgrant.client == u3:4);
        send(tok, blt_mem_rsp_s, blt::BltMemRsp {
            ok: granted,
            rdata: if mreq.write { mreq.wdata } else { [u32:0, u32:0, u32:0, u32:0] },
        });
    }
}

// Top-level BLT-to-MC NoC integration proc (conditionally spawns BLT/MC pipeline).
pub proc GpuTopBltNocProc {
    blt_cmd_r: chan<blt::BltCmd> in;
    blt_rsp_s: chan<blt::BltRsp> out;

    config(blt_cmd_r: chan<blt::BltCmd> in, blt_rsp_s: chan<blt::BltRsp> out) {
        const if (ENABLE_BLT) {
            let (mem_req_s, mem_req_r) = chan<blt::BltMemReq>("blt_mem_req");
            let (mem_rsp_s, mem_rsp_r) = chan<blt::BltMemRsp>("blt_mem_rsp");
            let (mc_in_s, mc_in_r) = chan<mc::McReq>("blt_mc_in");
            let (mc_out_s, mc_out_r) = chan<mc::McGrant>("blt_mc_out");
            spawn blt::BltNocProc(blt_cmd_r, blt_rsp_s, mem_req_s, mem_rsp_r);
            spawn BltMcNocBridgeProc(mem_req_r, mem_rsp_s, mc_in_s, mc_out_r);
            spawn mc::McArbiterProc(mc_in_r, mc_out_s);
        } else {
            ()
        };
        (blt_cmd_r, blt_rsp_s)
    }

    init { () }

    next(state: ()) { () }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_aggregate_gpu_status_and_drain() {
    let base = zero_gpu_unit_busy();
    // mc_idle (bit 8), ring_empty (bit 11), mem_ready (bit 12) are 1 in base
    assert_eq(aggregate_gpu_status(base), u32:0x1900);
    assert_eq(any_unit_busy(base), false);
    assert_eq(gpu_drain_ok(base, false, true), true);

    let busy_su = GpuUnitBusy {
        running: true,
        su_busy: true,
        mc_idle: false,
        ..base
    };
    let st = aggregate_gpu_status(busy_su);
    assert_eq((st & u32:1) != u32:0, true);          // RUNNING
    assert_eq((st & (u32:1 << u32:9)) != u32:0, true); // SU_BUSY
    assert_eq(any_unit_busy(busy_su), true);
    assert_eq(gpu_drain_ok(busy_su, false, true), false);
}

#[test]
fn test_irq_w1c_and_set_wins_over_clear() {
    let st0 = init_irq_state();
    // Enable FENCE (bit 0) and FAULT (bit 1), fire FENCE pulse
    let st1 = irq_update(st0, u13:0b0000_0000_0001, u13:0, false, u13:0b0000_0000_0011, true, false);
    assert_eq(st1.status, u13:0b0000_0000_0001);
    assert_eq(irq_line(st1, true), true);
    assert_eq(irq_line(st1, false), false);  // Gated by global_irq_en

    // Simultaneous W1C clear on bit 0 AND event pulse on bit 0 -> set wins over clear!
    let st2 = irq_update(st1, u13:0b0000_0000_0001, u13:0b0000_0000_0001, false, u13:0, false, false);
    assert_eq(st2.status, u13:0b0000_0000_0001);

    // W1C clear without pulse -> clears bit 0
    let st3 = irq_update(st2, u13:0, u13:0b0000_0000_0001, false, u13:0, false, false);
    assert_eq(st3.status, u13:0);
    assert_eq(irq_line(st3, true), false);

    // IRQ_SET raises SOFT (bit 5)
    let st4 = irq_update(st3, u13:0, u13:0, true, u13:0, false, false);
    assert_eq(st4.status, u13:0b0000_0010_0000);
}

#[test]
fn test_route_tile_dispatch_rr() {
    let pkt = TileDispatchPkt {
        valid: true,
        op: gpu_types::GHCI_OP_DISPATCH,
        tile_mask: u4:0b1011,  // tiles 0, 1, 3 allowed
        wg_id: u16:7,
        wg_size: u16:64,
        pc: u32:0x0000_1000,
    };

    // Only tiles 1 and 3 available -> picks 1 first when rr_ptr=0
    let r0 = route_tile_dispatch(pkt, u4:0b1110, u2:0);
    assert_eq(r0.dispatched, true);
    assert_eq(r0.target_tile, u2:1);
    assert_eq(r0.next_rr_ptr, u2:2);
    assert_eq(r0.tile_pkts[1].valid, true);
    assert_eq(r0.tile_pkts[1].wg_id, u16:7);
    assert_eq(r0.tile_pkts[0].valid, false);

    // Next dispatch with rr_ptr=2 picks tile 3
    let r1 = route_tile_dispatch(pkt, u4:0b1110, r0.next_rr_ptr);
    assert_eq(r1.dispatched, true);
    assert_eq(r1.target_tile, u2:3);
    assert_eq(r1.next_rr_ptr, u2:0);

    // No eligible available tiles -> not dispatched
    let r2 = route_tile_dispatch(pkt, u4:0b0100, u2:0);
    assert_eq(r2.dispatched, false);
}

#[test_proc]
proc test_gpu_top_ctrl_proc {
    terminator: chan<bool> out;
    in_ch: chan<GpuTopCtrlIn> out;
    out_ch: chan<GpuTopCtrlOut> in;

    config(terminator: chan<bool> out) {
        let (in_s, in_r) = chan<GpuTopCtrlIn>("in_ch");
        let (out_s, out_r) = chan<GpuTopCtrlOut>("out_ch");
        spawn GpuTopCtrlProc(in_r, out_s);
        (terminator, in_s, out_r)
    }

    init { () }

    next(state: ()) {
        let base_busy = zero_gpu_unit_busy();
        let pkt = TileDispatchPkt {
            valid: true,
            op: gpu_types::GHCI_OP_DISPATCH,
            tile_mask: u4:0b1111,
            wg_id: u16:1,
            wg_size: u16:32,
            pc: u32:0x0000_0400,
        };

        // Cycle 1: Enable global IRQ + FENCE/FAULT mask, fire FENCE event, dispatch 1st tile
        let tok = send(join(), in_ch, GpuTopCtrlIn {
            core_rst: false,
            unit_busy: GpuUnitBusy { running: true, su_busy: true, mc_idle: false, ..base_busy },
            leaf_req_pending: false,
            mc_chk_idle: true,
            event_pulses: u13:0b0000_0000_0001,  // FENCE
            w1c_ack: u13:0,
            soft_set: false,
            new_enable: u13:0b0000_0000_0011,
            enable_we: true,
            global_irq_en_we: true,
            new_global_irq_en: true,
            dispatch_pkt: pkt,
            tile_avail: u4:0b1111,
        });
        let (tok, o1) = recv(tok, out_ch);
        assert_eq(o1.irq_level, true);
        assert_eq(o1.irq_status, u13:0b0000_0000_0001);
        assert_eq(o1.drain_ok, false);
        assert_eq(o1.dispatched, true);
        assert_eq(o1.target_tile, u2:0);
        assert_eq(o1.dispatched_count, u32:1);

        // Cycle 2: Ack FENCE IRQ, dispatch 2nd tile (RR -> tile 1), units go idle
        let tok = send(tok, in_ch, GpuTopCtrlIn {
            core_rst: false,
            unit_busy: base_busy,
            leaf_req_pending: false,
            mc_chk_idle: true,
            event_pulses: u13:0,
            w1c_ack: u13:0b0000_0000_0001,
            soft_set: false,
            new_enable: u13:0,
            enable_we: false,
            global_irq_en_we: false,
            new_global_irq_en: false,
            dispatch_pkt: pkt,
            tile_avail: u4:0b1111,
        });
        let (tok, o2) = recv(tok, out_ch);
        assert_eq(o2.irq_level, false);
        assert_eq(o2.irq_status, u13:0);
        assert_eq(o2.drain_ok, true);
        assert_eq(o2.dispatched, true);
        assert_eq(o2.target_tile, u2:1);
        assert_eq(o2.dispatched_count, u32:2);

        send(tok, terminator, true);
    }
}

#[test_proc]
proc test_gpu_top_blt_noc_proc {
    terminator: chan<bool> out;
    cmd_s: chan<blt::BltCmd> out;
    rsp_r: chan<blt::BltRsp> in;

    config(terminator: chan<bool> out) {
        let (cmd_s, cmd_r) = chan<blt::BltCmd>("top_blt_cmd");
        let (rsp_s, rsp_r) = chan<blt::BltRsp>("top_blt_rsp");
        spawn GpuTopBltNocProc(cmd_r, rsp_s);
        (terminator, cmd_s, rsp_r)
    }

    init { () }

    next(state: ()) {
        let px = gpu_types::RgbaU8 { r: u8:10, g: u8:20, b: u8:30, a: u8:255 };
        let tok = send(join(), cmd_s, blt::BltCmd {
            op: blt::BLT_OP_FILL,
            px_bytes: blt::BLT_PX_32B,
            src_base: u32:0,
            dst_base: u32:0x2000,
            src_row_stride: u32:64,
            dst_row_stride: u32:64,
            src_slice_stride: u32:0,
            dst_slice_stride: u32:0,
            src_x: u16:0, src_y: u16:0, dst_x: u16:4, dst_y: u16:2, z: u16:0,
            w: u16:8, h: u16:8,
            clip_min_x: u16:0, clip_min_y: u16:0, clip_max_x: u16:32, clip_max_y: u16:32,
            fill_color: [u32:0xDEAD_BEEF, u32:0, u32:0, u32:0],
            msaa_samples: [px, px, px, px],
        });
        let (tok, rsp) = recv(tok, rsp_r);
        assert_eq(rsp.done, true);
        assert_eq(rsp.ops_completed, u32:1);
        assert_eq(rsp.dst_addr, u32:0x2090);
        send(tok, terminator, true);
    }
}
