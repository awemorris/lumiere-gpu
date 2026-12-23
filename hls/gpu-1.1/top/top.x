// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Top-Level GPU Pipeline, IRQ, Tile Dispatch, and BLT-NoC Integration Model

import common.gpu_types;
import fabric.fabric;
import blt.blt;
import mc.mc;
import cp.cp;
import vf.vf;
import rx.rx;
import rop.rop;
import su.su;
import tu.tu;

// ============================================================================
// Constants
// ============================================================================

//
// Host MMIO STATUS Register Bit Positions (ghci-1.1.md §3.3: [7:3] and [10:9] reserved 0)
//

pub const STATUS_BIT_RUNNING: u5 = u5:0;        // GPU pipeline active
pub const STATUS_BIT_HALTED: u5 = u5:1;         // Command processor halted
pub const STATUS_BIT_FAULTED: u5 = u5:2;        // Unrecoverable Session 0 / device fault latched
pub const STATUS_BIT_MC_IDLE: u5 = u5:8;        // Memory Controller / pipeline idle
pub const STATUS_BIT_RING_EMPTY: u5 = u5:11;    // Command ring buffer empty
pub const STATUS_BIT_MEM_READY: u5 = u5:12;     // External memory interface ready
pub const STATUS_BIT_AXI_STUCK: u5 = u5:13;     // AXI bus timeout / stuck indicator
pub const STATUS_BIT_QUIESCE: u5 = u5:14;       // Pipeline quiesced for session switch

//
// Normative GHCI IRQ Status / Mask Bit Positions (ghci-1.1.md §3.4, §15.2: bits 0,1,2,3,6)
//

pub const IRQ_BIT_FENCE: u4 = u4:0;             // Fence completion interrupt
pub const IRQ_BIT_FAULT: u4 = u4:1;             // GPU fault interrupt
pub const IRQ_BIT_WATCHDOG: u4 = u4:2;          // Watchdog timeout interrupt
pub const IRQ_BIT_DISPLAY: u4 = u4:3;           // Consolidated display vsync/underflow IRQ
pub const IRQ_BIT_HALTED: u4 = u4:6;            // CP halted interrupt
pub const IRQ_VALID_MASK: u13 = u13:0x004F;     // Normative GHCI IRQ bits {6,3,2,1,0}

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
    op: u8,                             // Normative GHCI dispatch opcode (GHCI_CMD_*)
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

// Aggregate per-unit busy/state signals into host MMIO STATUS (0x010; [7:3] & [10:9] reserved 0).
pub fn aggregate_gpu_status(b: GpuUnitBusy) -> u32 {
    (if b.running    { u32:1 << (STATUS_BIT_RUNNING as u32) }    else { u32:0 }) |
    (if b.halted     { u32:1 << (STATUS_BIT_HALTED as u32) }     else { u32:0 }) |
    (if b.faulted    { u32:1 << (STATUS_BIT_FAULTED as u32) }    else { u32:0 }) |
    (if b.mc_idle    { u32:1 << (STATUS_BIT_MC_IDLE as u32) }    else { u32:0 }) |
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

// Update IRQ_STATUS (W1C, set-wins-over-clear) and IRQ_ENABLE using normative GHCI bits {0,1,2,3,6}.
pub fn irq_update(
    state: IrqState,
    event_pulses: u13,
    w1c_ack: u13,
    soft_set: bool,
    new_enable: u13,
    enable_we: bool,
    core_rst: bool,
) -> IrqState {
    let soft_mask = if soft_set { (u13:1 << (IRQ_BIT_FAULT as u13)) } else { u13:0 };
    let all_sets = (event_pulses | soft_mask) & IRQ_VALID_MASK;
    let next_status = if core_rst {
        u13:0
    } else {
        ((state.status & !w1c_ack) | all_sets) & IRQ_VALID_MASK
    };
    let next_enable = if !core_rst && enable_we {
        new_enable & IRQ_VALID_MASK
    } else {
        state.enable
    };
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
        op: gpu_types::GHCI_CMD_NOP,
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
    let next_global_en = if inp.core_rst {
        false
    } else if inp.global_irq_en_we {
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
// Top-Level BLT <-> AMBA NoC/MC Integration (const if + chan + spawn)
//

// Idle client tie-off proc for unused AmbNocMuxProc client port.
proc AmbIdleClientProc {
    req_s: chan<gpu_types::AmbReq> out;
    rsp_r: chan<gpu_types::AmbRsp> in;

    config(req_s: chan<gpu_types::AmbReq> out, rsp_r: chan<gpu_types::AmbRsp> in) {
        (req_s, rsp_r)
    }

    init { () }

    next(_: ()) {
        send_if(join(), req_s, false, gpu_types::zero_amb_req());
        let (_, _, _) = recv_non_blocking(join(), rsp_r, gpu_types::zero_amb_rsp());
    }
}

// Stub proc draining blt_cmd_r with GHCI_FAULT_KIND_KICK_ABSENT when !CFG_HAS_BLT.
proc BltAbsentStubProc {
    blt_cmd_r: chan<blt::BltCmd> in;
    blt_rsp_s: chan<blt::BltRsp> out;

    config(blt_cmd_r: chan<blt::BltCmd> in, blt_rsp_s: chan<blt::BltRsp> out) {
        (blt_cmd_r, blt_rsp_s)
    }

    init { u32:0 }

    next(ops: u32) {
        let (tok, _) = recv(join(), blt_cmd_r);
        let next_ops = ops + u32:1;
        send(tok, blt_rsp_s, blt::BltRsp {
            done: false,
            fault_kind: gpu_types::GHCI_FAULT_KIND_KICK_ABSENT,
            clipped_rect: blt::BltRect { x: u16:0, y: u16:0, w: u16:0, h: u16:0, valid: false },
            src_addr: u64:0,
            dst_addr: u64:0,
            fill_data: u32[4]:[u32:0, ...],
            resolved_px: u32:0,
            ops_completed: next_ops,
        });
        next_ops
    }
}

// Top-level CP + BLT-to-MC AMBA NoC integration proc gated by gpu_types::CFG_HAS_BLT.
pub proc GpuTopBltNocProc {
    cp_cmd_r: chan<cp::CpFrontEndIn> in;
    cp_disp_s: chan<cp::CpDispatchOut> out;
    blt_cmd_r: chan<blt::BltCmd> in;
    blt_rsp_s: chan<blt::BltRsp> out;
    mc_cfg_r: chan<mc::McCtrlCfg> in;
    axi_req_s: chan<gpu_types::AmbReq> out;
    axi_rsp_r: chan<gpu_types::AmbRsp> in;

    config(
        cp_cmd_r: chan<cp::CpFrontEndIn> in,
        cp_disp_s: chan<cp::CpDispatchOut> out,
        blt_cmd_r: chan<blt::BltCmd> in,
        blt_rsp_s: chan<blt::BltRsp> out,
        mc_cfg_r: chan<mc::McCtrlCfg> in,
        axi_req_s: chan<gpu_types::AmbReq> out,
        axi_rsp_r: chan<gpu_types::AmbRsp> in,
    ) {
        let (cp_req_s, cp_req_r) = chan<gpu_types::AmbReq, u32:1>("cp_amb_req");
        let (cp_rsp_s, cp_rsp_r) = chan<gpu_types::AmbRsp, u32:1>("cp_amb_rsp");
        spawn cp::CpFrontEndProc(cp_cmd_r, cp_disp_s, cp_req_s, cp_rsp_r);

        const if (gpu_types::CFG_HAS_BLT) {
            let (blt_req_s, blt_req_r) = chan<gpu_types::AmbReq, u32:1>("blt_amb_req");
            let (blt_rsp_s_ch, blt_rsp_r_ch) = chan<gpu_types::AmbRsp, u32:1>("blt_amb_rsp");
            let (mc_req_s, mc_req_r) = chan<gpu_types::AmbReq, u32:1>("mc_amb_req");
            let (mc_rsp_s, mc_rsp_r) = chan<gpu_types::AmbRsp, u32:1>("mc_amb_rsp");
            spawn blt::BltNocProc(blt_cmd_r, blt_rsp_s, blt_req_s, blt_rsp_r_ch);
            spawn fabric::AmbNocMuxProc(cp_req_r, blt_req_r, mc_req_s, mc_rsp_r, cp_rsp_s, blt_rsp_s_ch);
            spawn mc::McAmbNocProc(mc_cfg_r, mc_req_r, mc_rsp_s, axi_req_s, axi_rsp_r);
        } else {
            let (idle_req_s, idle_req_r) = chan<gpu_types::AmbReq, u32:1>("idle_amb_req");
            let (idle_rsp_s, idle_rsp_r) = chan<gpu_types::AmbRsp, u32:1>("idle_amb_rsp");
            let (mc_req_s, mc_req_r) = chan<gpu_types::AmbReq, u32:1>("mc_amb_req");
            let (mc_rsp_s, mc_rsp_r) = chan<gpu_types::AmbRsp, u32:1>("mc_amb_rsp");
            spawn AmbIdleClientProc(idle_req_s, idle_rsp_r);
            spawn BltAbsentStubProc(blt_cmd_r, blt_rsp_s);
            spawn fabric::AmbNocMuxProc(cp_req_r, idle_req_r, mc_req_s, mc_rsp_r, cp_rsp_s, idle_rsp_s);
            spawn mc::McAmbNocProc(mc_cfg_r, mc_req_r, mc_rsp_s, axi_req_s, axi_rsp_r);
        };
        (cp_cmd_r, cp_disp_s, blt_cmd_r, blt_rsp_s, mc_cfg_r, axi_req_s, axi_rsp_r)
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
    assert_eq(st & u32:0x06F8, u32:0);               // Reserved [7:3] & [10:9] must read 0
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

    // soft_set raises FAULT (bit 1) in normative GHCI IRQ_STATUS
    let st4 = irq_update(st3, u13:0, u13:0, true, u13:0, false, false);
    assert_eq(st4.status, u13:0b0000_0000_0010);

    // core_rst clears IRQ_STATUS but preserves IRQ_ENABLE
    let st5 = irq_update(st4, u13:0, u13:0, false, u13:0, false, true);
    assert_eq(st5.status, u13:0);
    assert_eq(st5.enable, u13:0b0000_0000_0011);
}

#[test]
fn test_route_tile_dispatch_rr() {
    let pkt = TileDispatchPkt {
        valid: true,
        op: gpu_types::GHCI_CMD_DISPATCH,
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
            op: gpu_types::GHCI_CMD_DISPATCH,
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

        // Cycle 3: core_rst == true clears IRQ status & CTRL.IRQ_GLOBAL while preserving IRQ_ENABLE
        let tok = send(tok, in_ch, GpuTopCtrlIn {
            core_rst: true,
            unit_busy: GpuUnitBusy { faulted: true, ..base_busy },
            leaf_req_pending: false,
            mc_chk_idle: true,
            event_pulses: u13:0b0000_0000_0010,
            w1c_ack: u13:0,
            soft_set: false,
            new_enable: u13:0,
            enable_we: true,
            global_irq_en_we: false,
            new_global_irq_en: false,
            dispatch_pkt: zero_tile_dispatch_pkt(),
            tile_avail: u4:0b1111,
        });
        let (tok, o3) = recv(tok, out_ch);
        assert_eq(o3.irq_status, u13:0);
        assert_eq(o3.irq_enable, u13:0b0000_0000_0011);
        assert_eq(o3.irq_level, false);
        assert_eq((o3.gpu_status & (u32:1 << u32:2)) != u32:0, true); // STATUS.FAULTED

        send(tok, terminator, true);
    }
}

#[test_proc]
proc test_gpu_top_blt_noc_proc {
    terminator: chan<bool> out;
    cp_cmd_s: chan<cp::CpFrontEndIn> out;
    cp_disp_r: chan<cp::CpDispatchOut> in;
    cmd_s: chan<blt::BltCmd> out;
    rsp_r: chan<blt::BltRsp> in;
    mc_cfg_s: chan<mc::McCtrlCfg> out;
    axi_req_r: chan<gpu_types::AmbReq> in;
    axi_rsp_s: chan<gpu_types::AmbRsp> out;

    config(terminator: chan<bool> out) {
        let (cp_cmd_s, cp_cmd_r) = chan<cp::CpFrontEndIn>("top_cp_cmd");
        let (cp_disp_s, cp_disp_r) = chan<cp::CpDispatchOut>("top_cp_disp");
        let (cmd_s, cmd_r) = chan<blt::BltCmd>("top_blt_cmd");
        let (rsp_s, rsp_r) = chan<blt::BltRsp>("top_blt_rsp");
        let (mc_cfg_s, mc_cfg_r) = chan<mc::McCtrlCfg>("top_mc_cfg");
        let (axi_req_s, axi_req_r) = chan<gpu_types::AmbReq>("top_axi_req");
        let (axi_rsp_s, axi_rsp_r) = chan<gpu_types::AmbRsp>("top_axi_rsp");
        spawn GpuTopBltNocProc(cp_cmd_r, cp_disp_s, cmd_r, rsp_s, mc_cfg_r, axi_req_s, axi_rsp_r);
        (terminator, cp_cmd_s, cp_disp_r, cmd_s, rsp_r, mc_cfg_s, axi_req_r, axi_rsp_s)
    }

    init { () }

    next(state: ()) {
        let cfg = mc::McCtrlCfg {
            client_id: gpu_types::AMB_CLIENT_BLT,
            aperture_base: u64:0, aperture_limit: u64:0x1000_0000,
            local_base: u64:0, local_bytes: u64:0x1000_0000,
            prot_enable: false, prot_table_base: u64:0, prot_table_bytes: u32:0,
            quiesce: false, is_protected_session: false, is_protected_page: false,
        };

        // 1. CP ring fetch over shared NoC -> MC
        let tok = send(join(), mc_cfg_s, cfg);
        let dw_nop = gpu_types::encode_ghci_pkt_header(gpu_types::GHCI_CMD_NOP, u8:1, u16:0);
        let tok = send(tok, cp_cmd_s, cp::CpFrontEndIn {
            ring_base: u64:0x1000, ring_size: u32:16, wptr: u32:4,
            dword0: dw_nop, has_cpu: true, halt: false,
        });
        let (tok, cp_ar) = recv(tok, axi_req_r);
        let tok = send(tok, axi_rsp_s, gpu_types::AmbRsp {
            write: false, tag: cp_ar.tag, rdata: u32[8]:[u32:0, ...], error: false,
        });
        let (tok, cp_d) = recv(tok, cp_disp_r);
        assert_eq(cp_d.valid, true);
        assert_eq(cp_d.fault, false);

        // 2. BLT 1-row FILL over shared NoC -> MC with AmbRsp.error == true fault propagation
        let tok = send(tok, mc_cfg_s, cfg);
        let tok = send(tok, cmd_s, blt::BltCmd {
            op: blt::BLT_OP_FILL, px_bytes: blt::BLT_PX_32B,
            src_base: u64:0, dst_base: u64:0x2000,
            src_row_stride: u32:64, dst_row_stride: u32:64,
            src_slice_stride: u32:0, dst_slice_stride: u32:0,
            src_x: u16:0, src_y: u16:0, dst_x: u16:4, dst_y: u16:2, z: u16:0,
            w: u16:8, h: u16:1,
            clip_min_x: u16:0, clip_min_y: u16:0, clip_max_x: u16:32, clip_max_y: u16:32,
            fill_color: [u32:0xDEAD_BEEF, u32:0, u32:0, u32:0],
            msaa_samples: u32[4]:[u32:0, ...],
            resolve_fmt: gpu_types::GHCI_FMT_R8G8B8A8_UNORM, resolve_mode: u2:0, resolve_samples: u8:4,
            chk: false, slot: u6:0, session: u4:0,
            is_protected_session: false, dst_protected: false, dst_host_visible: false,
        });
        let (tok, blt_ar) = recv(tok, axi_req_r);
        let tok = send(tok, axi_rsp_s, gpu_types::AmbRsp {
            write: true, tag: blt_ar.tag, rdata: u32[8]:[u32:0, ...], error: true,
        });
        let (tok, rsp) = recv(tok, rsp_r);
        assert_eq(rsp.done, false);
        assert_eq(rsp.fault_kind, gpu_types::GHCI_FAULT_KIND_AXI_ERROR);
        send(tok, terminator, true);
    }
}

#[test]
fn test_top_ghci_1_1_e2e_graphics_eds_layered_and_ds_resolve() {
    let caps = cp::CpCapConfig {
        fmt_count: u16:160, max_color_attachments: u4:4, max_viewports: u5:16,
        max_fb_layers: u16:256, max_tex_depth_3d: u16:256, num_su: u8:4,
        cap_vk13_profile: true, cap_sync2: true, cap_depth_bounds: true,
        cap_dynamic_rendering: true, cap_bda: true, cap_draw_indirect_count: true,
        cap_mirror_clamp_to_edge: true, cap_separate_ds_layouts: true,
        cap_terminate_inv: true, cap_demote_helper: true,
        cap_storage_16bit: true, cap_storage_8bit: true, cap_shader_int8: true,
        cap_shader_int64_atomic: true, cap_shader_int_dot_product: true,
        cap_astc: true, cap_astc_hdr: true, cap_sampler_minmax: true,
        cap_sampler_ycbcr: true, cap_inline_ubo: true, cap_zero_init_wgm: false,
        cap_multiview: false, cap_protected_memory: true, cap_vulkan_memory_model: true,
        cap_subgroup_size_ctrl: true, cap_non_uniform_tex_idx: true,
        cap_tessellation: true, cap_geometry_shader: true,
        cap_disp_protected: false,
    };

    // 1. CP validates RenderPassDescExt (4 layers, dynamic rendering, D/S resolve MIN)
    let rp = gpu_types::GhciRenderPassDescExt {
        width: u16:16, height: u16:16, samples: u8:4,
        layers: u16:4,
        rp_flags: gpu_types::GHCI_RP_FLAG_HAS_EXT | gpu_types::GHCI_RP_FLAG_DYNAMIC_RENDERING,
        ds_format: gpu_types::GHCI_FMT_D32_SFLOAT,
        ds_va: u64:0x8000_0000,
        ds_row_pitch_bytes: u32:256,
        ds_height: u16:16,
        color_va: u64[8]:[u64:0x9000_0000, u64:0, u64:0, u64:0, u64:0, u64:0, u64:0, u64:0],
        color_row_pitch_bytes: u32[8]:[u32:256, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0],
        color_height: u16[8]:[u16:16, u16:0, u16:0, u16:0, u16:0, u16:0, u16:0, u16:0],
        resolve_va: u64:0, resolve_row_pitch_bytes: u32:0, resolve_format: u8:0,
        depth_stencil_resolve: gpu_types::GhciDepthStencilResolveDesc {
            resolve_va: u64:0xA000_0000,
            row_pitch_bytes: u32:256,
            format: gpu_types::GHCI_FMT_D32_SFLOAT,
            depth_resolve_mode: gpu_types::GHCI_RESOLVE_MIN,
            stencil_resolve_mode: gpu_types::GHCI_RESOLVE_NONE,
            resolve_modes_rsvd: u2:0, mip_level: u8:0, base_array_layer: u8:0,
        },
        color_layer_stride_bytes: u32[8]:[u32:4096, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0],
        ds_layer_stride_bytes: u32:4096,
        resolve_layer_stride_bytes: u32:0,
        ds_resolve_layer_stride_bytes: u32:4096,
        view_mask: u32:0,
        render_area_x: u16:0, render_area_y: u16:0, render_area_w: u16:16, render_area_h: u16:16,
        color_load_op: u2[8]:[u2:0, ...], color_store_op: u2[8]:[u2:0, ...],
        ds_load_op: u2:0, ds_store_op: u2:0, stencil_load_op: u2:0, stencil_store_op: u2:0,
    };
    assert_eq(cp::cp_validate_render_pass_ext(rp, caps), gpu_types::GHCI_FAULT_KIND_NONE);

    // 2. VF dynamic vertex stride (0x15) & primitive restart (0x12)
    let vf0 = vf::vf_init_dynamic_state();
    let (vf1, vf_fk) = vf::vf_apply_dyn_vertex_stride(vf0, u4:0, u32:24);
    assert_eq(vf_fk, gpu_types::GHCI_FAULT_KIND_NONE);
    let vf2 = vf::vf_apply_dyn_primitive_ext(vf1, u2:3, u32:0xB); // TRIANGLE(3) + restart(1)
    assert_eq(vf::vf_resolve_attr_stride(u32:16, vf2, u4:0), u32:24);
    assert_eq(vf::vf_resolve_prim_restart(false, vf2), true);

    // 3. SU emits LAYER=2 -> RX multi-scissor + dynamic raster + layer check
    let layer_out = su::su_emit_layer_output(u32:2, true);
    let rx0 = rx::rx_init_dynamic_state();
    let rx1 = rx::RxDynamicState {
        scissors: update(rx0.scissors, u4:1, rx::RxScissor { smin_x: s16:0, smin_y: s16:0, smax_x: s16:8, smax_y: s16:8 }),
        viewport_count: u5:2,
        scissor_count: u5:2,
        ..rx0
    };
    let tri_req = rx::RxTriReq {
        v0: rx::RxVertex2D { x: s24:0, y: s24:0 },
        v1: rx::RxVertex2D { x: s24:2048, y: s24:0 },
        v2: rx::RxVertex2D { x: s24:0, y: s24:2048 },
        smin_x: s16:0, smin_y: s16:0, smax_x: s16:8, smax_y: s16:8,
        rt_w: s16:16, rt_h: s16:16,
        cull: u2:0, front_cw: false,
    };
    let tri_s = rx::rx_setup_triangle_ext(tri_req, rx1, u32:1, layer_out.layer, rp.layers, false);
    assert_eq(tri_s.empty, false);

    // 4. ROP dynamic depth + depth bounds + layered addr + D/S resolve
    let rop0 = rop::rop_init_dynamic_ds_state();
    let rop1 = rop::rop_apply_dyn_depth_ext(rop0, u3:0b111, u32:0b001_1_1);
    let rop2 = rop::rop_apply_dyn_depth_bounds(rop1, u32:0x3E800000, u32:0x3F400000, u32:0x103);
    let ds_cfg = rop::RopDepthStencilCfg {
        depth_test_en: false, depth_write_en: false, depth_cmp_op: gpu_types::CMP_ALWAYS,
        stencil_test_en: false, stencil_cmp_op: gpu_types::CMP_ALWAYS,
        stencil_ref: u8:0, stencil_cmp_mask: u8:0xFF, stencil_write_mask: u8:0xFF,
        stencil_fail_op: rop::STENCIL_KEEP, stencil_pass_op: rop::STENCIL_KEEP, stencil_zfail_op: rop::STENCIL_KEEP,
    };
    let ds_res = rop::rop_eval_depth_stencil_ext(ds_cfg, rop2, true, true, u32:0x3E800000, u32:0x3F000000, u8:0);
    assert_eq(ds_res.pass, true);
    let ds_addr = rop::rop_layer_byte_addr(rp.ds_va, layer_out.layer as u16, rp.ds_layer_stride_bytes, rp.ds_row_pitch_bytes, rp.ds_height, u16:0, u16:0, u8:4);
    assert_eq(ds_addr, u64:0x8000_2000);
    let resolved_z = rop::rop_resolve_depth_samples(u32[4]:[u32:0x3F000000, u32:0x3E800000, u32:0x3F400000, u32:0x3F800000], u4:4, rp.depth_stencil_resolve.depth_resolve_mode);
    assert_eq(resolved_z, u32:0x3E800000);
}

#[test]
fn test_top_ghci_1_1_e2e_compute_dispatch_base_texel_buf_and_barrier2() {
    // 1. CP CMD_DISPATCH_BASE
    let db = cp::cp_decode_dispatch_base(u32:4, u32:8, u32:0, u32:16, u32:16, u32:1, u8:4);
    assert_eq(db.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);

    // 2. SU builtins + SUBGROUP_BASIC + TEXEL_BUFFER load
    let bi = su::su_eval_dispatch_builtins(db.wg_base_x, db.wg_base_y, db.wg_base_z, u32:1, u32:2, u32:0, db.nwg_x, db.nwg_y, db.nwg_z);
    assert_eq(bi.wgx, u32:5);
    assert_eq(bi.wgy, u32:10);
    assert_eq(su::su_check_subgroup_op(su::GSI1_SUBGROUP_BASIC, false), gpu_types::GHCI_FAULT_KIND_NONE);

    let tb_desc = gpu_types::GhciTextureDescriptor {
        base_address: u64:0x5000_0000,
        width: u16:1024, height: u16:0, depth: u16:1,
        row_pitch_bytes: u32:0, slice_pitch_bytes: u32:0,
        format: gpu_types::GHCI_FMT_R32G32B32A32_SFLOAT,
        mip_levels: u8:1, sample_count: u8:1, dimension: u8:0,
        flags: gpu_types::GHCI_TEX_FLAG_TEXEL_BUFFER as u16,
        component_swizzle: gpu_types::GHCI_SWIZZLE_IDENTITY,
    };
    assert_eq(tu::tu_validate_texel_buffer_desc(tb_desc, u32:16, true), gpu_types::GHCI_FAULT_KIND_NONE);
    let val = gpu_types::RgbaF32 { r: u32:0x3F800000, g: u32:0, b: u32:0, a: u32:0x3F800000 };
    let tb_out = su::su_texel_buffer_load(tb_desc, s32:2, u32:16, false, val);
    assert_eq(tb_out.byte_addr, u64:0x5000_0020);

    // 3. CP CMD_BARRIER2 AUTO_CACHE_OPS (STORAGE_WRITE -> HOST_READ)
    let b2 = cp::cp_decode_barrier2(
        u64:0, cp::BARRIER2_STAGE_HOST,
        cp::BARRIER2_ACC_STORAGE_WRITE, cp::BARRIER2_ACC_HOST_READ,
        u32:0x80, true
    );
    assert_eq(b2.fault_kind, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq((b2.effective_cache_ops & cp::BARRIER_FLAG_FLUSH_L1_DATA) != u8:0, true);
    assert_eq((b2.effective_cache_ops & cp::BARRIER_FLAG_FLUSH_L2) != u8:0, true);
}

#[test]
fn test_top_ghci_1_1_e2e_optional_features() {
    // 1. Multiview E2E: CP -> SU view_idx -> RX layer override -> ROP sparse view_mask resolve
    let caps = cp::CpCapConfig {
        fmt_count: gpu_types::GHCI_CAP_OPT_FMT_COUNT, max_color_attachments: u4:8,
        max_viewports: u5:16, max_fb_layers: u16:256, max_tex_depth_3d: u16:256, num_su: u8:4,
        cap_vk13_profile: true, cap_sync2: true, cap_depth_bounds: true,
        cap_dynamic_rendering: true, cap_bda: true, cap_draw_indirect_count: true,
        cap_mirror_clamp_to_edge: true, cap_separate_ds_layouts: true,
        cap_terminate_inv: true, cap_demote_helper: true,
        cap_storage_16bit: true, cap_storage_8bit: true, cap_shader_int8: true,
        cap_shader_int64_atomic: true, cap_shader_int_dot_product: true,
        cap_astc: true, cap_astc_hdr: true, cap_sampler_minmax: true,
        cap_sampler_ycbcr: true, cap_inline_ubo: true, cap_zero_init_wgm: true,
        cap_multiview: true, cap_protected_memory: true, cap_vulkan_memory_model: true,
        cap_subgroup_size_ctrl: true, cap_non_uniform_tex_idx: true,
        cap_tessellation: true, cap_geometry_shader: true,
        cap_disp_protected: false,
    };
    let rp_mv = gpu_types::GhciRenderPassDescExt {
        width: u16:16, height: u16:16, samples: u8:1,
        layers: u16:4, rp_flags: gpu_types::GHCI_RP_FLAG_HAS_EXT,
        ds_format: u8:0, ds_va: u64:0, ds_row_pitch_bytes: u32:0, ds_height: u16:0,
        color_va: u64[8]:[u64:0x9000_0000, u64:0, u64:0, u64:0, u64:0, u64:0, u64:0, u64:0],
        color_row_pitch_bytes: u32[8]:[u32:256, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0],
        color_height: u16[8]:[u16:16, u16:0, u16:0, u16:0, u16:0, u16:0, u16:0, u16:0],
        resolve_va: u64:0, resolve_row_pitch_bytes: u32:0, resolve_format: u8:0,
        depth_stencil_resolve: gpu_types::GhciDepthStencilResolveDesc {
            resolve_va: u64:0, row_pitch_bytes: u32:0, format: u8:0, depth_resolve_mode: u3:0, stencil_resolve_mode: u3:0,
            resolve_modes_rsvd: u2:0, mip_level: u8:0, base_array_layer: u8:0,
        },
        color_layer_stride_bytes: u32[8]:[u32:4096, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0],
        ds_layer_stride_bytes: u32:0, resolve_layer_stride_bytes: u32:0,
        ds_resolve_layer_stride_bytes: u32:0, view_mask: u32:0b1010,
        render_area_x: u16:0, render_area_y: u16:0, render_area_w: u16:16, render_area_h: u16:16,
        color_load_op: u2[8]:[u2:0, ...], color_store_op: u2[8]:[u2:0, ...],
        ds_load_op: u2:0, ds_store_op: u2:0, stencil_load_op: u2:0, stencil_store_op: u2:0,
    };
    assert_eq(cp::cp_validate_render_pass_ext(rp_mv, caps), gpu_types::GHCI_FAULT_KIND_NONE);
    let view = u5:3;
    assert_eq(su::su_eval_view_idx(view, true, true), u32:3);
    assert_eq(rx::rx_effective_layer(u32:0, rp_mv.view_mask, view, true), u32:3);
    assert_eq(rop::rop_multiview_layer_active(rp_mv.view_mask, rp_mv.layers, u16:2), false);
    assert_eq(rop::rop_multiview_layer_active(rp_mv.view_mask, rp_mv.layers, u16:3), true);

    // 2. Protected Memory E2E: CP session/VM -> ROP write isolation
    assert_eq(cp::cp_validate_session_open(u32:1, gpu_types::GHCI_SESSION_FLAG_PROTECTED, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(cp::cp_validate_vm_map_protected(u32:1, gpu_types::GHCI_VM_FLAG_PROTECTED | u32:3, true, true, true, true, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(rop::rop_protected_write_allowed(true, true, false), true);
    assert_eq(rop::rop_protected_write_allowed(true, false, false), false);
    assert_eq(rop::rop_protected_write_allowed(false, true, false), false);
    assert_eq(rop::rop_protected_write_fault_kind(false, true, false, true), gpu_types::GHCI_FAULT_KIND_PERM_FAULT);

    // 3. Inline UBO + Int8 + IDot + Atom64 + VMM + TU Minmax/Y'CbCr/ASTC
    assert_eq(cp::cp_validate_load_const(gpu_types::GHCI_LOAD_CONST_FLAG_INLINE_UBO, u9:67, u32:32, u32:64, true), gpu_types::GHCI_FAULT_KIND_NONE);
    let (fk_dot, dot_res) = su::su_eval_int_dot(u3:0, u32:0x01_02_03_04, u32:0x01_01_01_01, u32:5, false, true);
    assert_eq(fk_dot, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(dot_res, u32:15);
    let (fk_a64, a64_res) = su::su_eval_atom64(u4:4, u64:0x2000, u64:10, u64:20, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true);
    assert_eq(fk_a64, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(a64_res, u64:30);
    assert_eq(su::su_validate_vmm_fence(u12:0x070, u10:0, u7:0, u7:0, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(tu::tu_validate_sampler_minmax(gpu_types::GHCI_SAMPLER_RED_MAX, false, false, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    let (fk_astc, astc_rb) = tu::tu_astc_row_bytes(gpu_types::GHCI_FMT_ASTC_4X4_SFLOAT_BLK, u16:16, true, true, true);
    assert_eq(fk_astc, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(astc_rb, u32:64);
}

#[test]
fn test_top_ghci_1_1_cfg_gating_enabled_and_disabled() {
    // 1. Default CP capability config matches gpu_types::CFG_* and passes invariants
    let def_caps = cp::cp_default_cap_config();
    assert_eq(cp::cp_validate_caps_invariants(def_caps), true);
    assert_eq(cp::cp_query_caps_word18(def_caps) & u32:0x00FF_FFFF, u32:0x00FF_FFFF);

    // 2. Disabled EDS E2E: CP rejects EDS, VF/RX/ROP fall back to static PSO state
    let st_cp = cp::cp_init_dynamic_state();
    assert_eq(
        cp::cp_apply_dynamic_state_cfg(st_cp, def_caps, gpu_types::GHCI_DYN_STATE_RASTER_EXT, u32:1, u32:2, u32:0, false).fault_kind,
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT,
    );
    let vf0 = vf::vf_init_dynamic_state();
    assert_eq(vf::vf_apply_dyn_vertex_stride_cfg(vf0, u4:0, u32:24, false).1, gpu_types::GHCI_FAULT_KIND_KICK_ABSENT);
    let rx0 = rx::rx_init_dynamic_state();
    assert_eq(rx::rx_apply_dyn_raster_ext_cfg(rx0, u4:0b0100, u32:0x4000, false).discard_override, false);
    let rop0 = rop::rop_init_dynamic_ds_state();
    assert_eq(rop::rop_apply_dyn_depth_ext_cfg(rop0, u3:0b111, u32:0b111, false).depth_test_ovr, false);

    // 3. Disabled DISPATCH_BASE & TEXEL_BUFFER & DS_RESOLVE E2E
    assert_eq(
        cp::cp_decode_dispatch_base_cfg(u32:4, u32:8, u32:0, u32:16, u32:16, u32:1, u8:4, false).fault_kind,
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT,
    );
    let bi_off = su::su_eval_dispatch_builtins_cfg(u32:4, u32:8, u32:0, u32:1, u32:2, u32:0, u32:16, u32:16, u32:1, false);
    assert_eq((bi_off.wgx, bi_off.wgy), (u32:1, u32:2));
    let tb_desc = gpu_types::GhciTextureDescriptor {
        base_address: u64:0x5000_0000, width: u16:1024, height: u16:0, depth: u16:1,
        row_pitch_bytes: u32:0, slice_pitch_bytes: u32:0,
        format: gpu_types::GHCI_FMT_R32G32B32A32_SFLOAT,
        mip_levels: u8:1, sample_count: u8:1, dimension: u8:0,
        flags: gpu_types::GHCI_TEX_FLAG_TEXEL_BUFFER as u16,
        component_swizzle: gpu_types::GHCI_SWIZZLE_IDENTITY,
    };
    assert_eq(tu::tu_validate_texel_buffer_desc_cfg(tb_desc, u32:16, true, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    let ds_s = u32[4]:[u32:0x3F000000, u32:0x3E800000, u32:0x3F400000, u32:0x3F800000];
    assert_eq(rop::rop_resolve_depth_samples_cfg(ds_s, u4:4, gpu_types::GHCI_RESOLVE_MIN, false), u32:0x3F000000);
}
