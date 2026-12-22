// Lumiere GPU - Top-Level GPU Pipeline & Tile Integration Functional Model
// Models GPU_STATUS busy-bit aggregation, IRQ status/mask/ack logic (atg_cp_irq),
// tile dispatch packet router (atg_warp_dist), and GpuTopCtrlProc
// (inspired by rtl/gpu/top/atg_top.v and spec/gpu/top/atg_top.md).

import common.gpu_types;
import fabric.fabric;

// ============================================================================
// GPU_STATUS Register Bit Definitions (ghci_regs.vh & atg_top.v)
// ============================================================================
pub const STATUS_BIT_RUNNING: u5 = u5:0;
pub const STATUS_BIT_HALTED: u5 = u5:1;
pub const STATUS_BIT_FAULTED: u5 = u5:2;
pub const STATUS_BIT_BLT_BUSY: u5 = u5:3;
pub const STATUS_BIT_VF_BUSY: u5 = u5:4;
pub const STATUS_BIT_RX_BUSY: u5 = u5:5;
pub const STATUS_BIT_TU_BUSY: u5 = u5:6;
pub const STATUS_BIT_ROP_BUSY: u5 = u5:7;
pub const STATUS_BIT_MC_IDLE: u5 = u5:8;
pub const STATUS_BIT_SU_BUSY: u5 = u5:9;
pub const STATUS_BIT_SA_BUSY: u5 = u5:10;
pub const STATUS_BIT_RING_EMPTY: u5 = u5:11;
pub const STATUS_BIT_MEM_READY: u5 = u5:12;
pub const STATUS_BIT_AXI_STUCK: u5 = u5:13;
pub const STATUS_BIT_QUIESCE: u5 = u5:14;

pub struct GpuUnitBusy {
    running: bool,
    halted: bool,
    faulted: bool,
    blt_busy: bool,
    vf_busy: bool,
    rx_busy: bool,
    tu_busy: bool,
    rop_busy: bool,
    mc_idle: bool,
    su_busy: bool,
    sa_busy: bool,
    ring_empty: bool,
    mem_ready: bool,
    axi_stuck: bool,
    quiesce: bool,
}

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

// Mirrors atg_top.v `units_busy` (BLT, VF, RX, ROP, TU, SU, SA).
pub fn any_unit_busy(b: GpuUnitBusy) -> bool {
    b.blt_busy || b.vf_busy || b.rx_busy || b.tu_busy || b.rop_busy || b.su_busy || b.sa_busy
}

// Mirrors atg_top.v `drain_ok` for session protection / quiesce.
pub fn gpu_drain_ok(b: GpuUnitBusy, leaf_req_pending: bool, mc_chk_idle: bool) -> bool {
    !any_unit_busy(b) && !leaf_req_pending && mc_chk_idle && b.mc_idle
}

// ============================================================================
// IRQ Status / Mask / Ack Logic (atg_cp_irq.md)
// ============================================================================
pub const IRQ_BIT_FENCE: u4 = u4:0;
pub const IRQ_BIT_FAULT: u4 = u4:1;
pub const IRQ_BIT_WATCHDOG: u4 = u4:2;
pub const IRQ_BIT_DISPLAY: u4 = u4:3;
pub const IRQ_BIT_SOFT: u4 = u4:5;
pub const IRQ_BIT_HALTED: u4 = u4:6;
pub const IRQ_DISP2_BASE: u4 = u4:9;

pub struct IrqState {
    status: u13,
    enable: u13,
}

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

// Level interrupt output gated by CTRL.IRQ_GLOBAL.
pub fn irq_line(state: IrqState, global_irq_en: bool) -> bool {
    global_irq_en && ((state.status & state.enable) != u13:0)
}

// ============================================================================
// Tile Dispatch Packet Router (4-Tile Round-Robin Distributor)
// ============================================================================
pub struct TileDispatchPkt {
    valid: bool,
    op: u6,
    tile_mask: u4,
    wg_id: u16,
    wg_size: u16,
    pc: u32,
}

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

pub struct TileRouteResult {
    dispatched: bool,
    target_tile: u2,
    next_rr_ptr: u2,
    tile_pkts: TileDispatchPkt[4],
}

// Route an incoming dispatch/draw packet to one eligible available tile via RR.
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

// ============================================================================
// GpuTopCtrlProc: Top-Level Control, Status, IRQ, and Tile Dispatch Proc
// ============================================================================
pub struct GpuTopCtrlState {
    irq: IrqState,
    global_irq_en: bool,
    tile_rr_ptr: u2,
    dispatched_count: u32,
}

pub fn init_gpu_top_ctrl_state() -> GpuTopCtrlState {
    GpuTopCtrlState {
        irq: init_irq_state(),
        global_irq_en: false,
        tile_rr_ptr: u2:0,
        dispatched_count: u32:0,
    }
}

pub struct GpuTopCtrlIn {
    core_rst: bool,
    unit_busy: GpuUnitBusy,
    leaf_req_pending: bool,
    mc_chk_idle: bool,
    event_pulses: u13,
    w1c_ack: u13,
    soft_set: bool,
    new_enable: u13,
    enable_we: bool,
    global_irq_en_we: bool,
    new_global_irq_en: bool,
    dispatch_pkt: TileDispatchPkt,
    tile_avail: u4,
}

pub struct GpuTopCtrlOut {
    gpu_status: u32,
    drain_ok: bool,
    irq_level: bool,
    irq_status: u13,
    irq_enable: u13,
    dispatched: bool,
    target_tile: u2,
    tile_pkts: TileDispatchPkt[4],
    dispatched_count: u32,
}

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
