/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_ctl: the CP's state machine (design §2.6): CTRL (RUN, RESET,
 * HALT, STEP, WDT_EN), STATUS, HALT and quiesce, the
 * RESET order of design §1.3 (with the STATE replay), the watchdog,
 * AXI_STUCK, and FAULT_ADDR/FAULT_INFO from all
 * fault sources.
 *
 * One state register st:
 *   IDLE     →(RUN, !HALT)→ RUNNING; →(HALT)→ HALTING
 *   RUNNING  →(HALT)→ HALTING; →(!RUN and the CP not busy)→ IDLE
 *   HALTING  →(mc_idle and the ring at a packet boundary)→ HALTED (ev_halted);
 *            →(!HALT)→ RUNNING/IDLE
 *   HALTED   →(!HALT)→ RUNNING (RUN) or IDLE; STEP pulses step
 *   any but RESETTING →(a fault)→ FAULTED (first fault recorded, ev_fault)
 *   any →(CTRL.RESET)→ RS_WAIT →(mc_idle)→ RS_PULSE (core_rst_n 0, mc_flush,
 *            RUN/HALT/FAULT cleared) → RS_REPLAY →(!replay_busy)→ IDLE
 * HALT quiesces at once (the blocks freeze at their next memory
 * access): HALTED waits only for memory idle and the ring's
 * packet boundary.  quiesce is 1 in HALTING, HALTED, FAULTED and the RESET
 * order.  The watchdog counts cycles with cmd_active while WDT_EN, except
 * those with wdt_hold (the count pauses); at WDT_CYCLES it is a fault of
 * kind 4 (and ev_wdt).  The hardware never
 * resets itself.
 *
 * Faults, first one wins (priority in one cycle: the MC, this module's own
 * (locked write, watchdog), then src 0..NSRC-1):
 *   MC refusal of client c != 0: FAULT_INFO {0, c, 1, 0, write, c}
 *   src k: {tag, SRC_BLOCK[k], kind, 0, 0, SRC_CLIENT[k]}, FAULT_ADDR addr
 *   watchdog: kind 4, [31:24] wdt_tag (session protection: the session whose
 *   work the units are draining, else 0);
 *   RING_BASE_LO/HI, RING_SIZE written outside IDLE, or PROT_TABLE_LO/HI
 *   written outside IDLE / while any client session is open: kind 7 (LOCKED_REG, non-fatal).
 * MC refusals of client 0 (the CP's own port) are reported by the ring,
 * the fence unit or the debug port themselves; those of DC_CLIENT (a
 * DISP2 controller's scan-out reads) are not a device fault: the DC shows
 * black and reports them itself (design §18.2).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_ctl #(
	parameter ADDR_W = 32,
	parameter NSRC = 8,	/* Number of fault sources (0 ring, 1 seq, 2 state, 3 fence, 4 SU, 5 CPU, 6 BLT, 7 other blocks, 8 DISP) */
	parameter WDT_RESET = 32'h10000000,	/* WDT_CYCLES after reset (2^28) */
	parameter LINE_SHIFT = 5,	/* log2 of the line size */
	parameter [7:0] UNITS = 8'h03,	/* Present blocks, STATUS busy-bit order (DRAW: 2, DISPATCH: 6) */
	parameter [NSRC*8-1:0] SRC_BLOCK = 64'h00_06_00_02_00_00_00_00,	/* FAULT_INFO[7:4] per source */
	parameter [NSRC*8-1:0] SRC_CLIENT = 64'h00_01_00_00_00_00_00_00,	/* FAULT_INFO[7:0] per source */
	parameter [7:0] DC_CLIENT = 8'hFF,	/* the DC's MC client, whose refusals are not faults (0xFF: none) */
	parameter [31:0] APERTURE_BASE_INIT = 32'd0,
	parameter [31:0] APERTURE_LIMIT_INIT = 32'hFFFFFFFF,
	parameter C_CPU = 2,
	parameter C_VF = 3,
	parameter C_TU = 4,
	parameter C_ROP = 5,
	parameter C_ATOM = 6,
	parameter C_DC = 8'hFF,
	parameter C_SU = 8,
	parameter HAS_PROT = 0,
	parameter HAS_HW_WALKER = 0,
	parameter VA_BITS = 32,
	parameter HAS_HCR_REP = 0,
	parameter HAS_SF_REP = 0,
	parameter USE_SRC_TAG_NZ = 0
) (
	input wire clk,
	input wire rst_n,
	/* HCR register snoop (from atg_cp_regs) */
	input wire hcr_we,
	input wire [9:0] hcr_widx,
	input wire [31:0] hcr_wdata,
	input wire [31:0] hcr_wmask,
	input wire [9:0] hcr_ridx,
	input wire [29:0] hcr_ridx_rep,
	output wire [31:0] hcr_rdata,
	/* Inputs */
	input wire mc_idle,
	input wire l2_idle,
	input wire units_busy,
	input wire mc_bus_stall,
	input wire mem_ready,
	input wire [7:0] busy_in,
	input wire ring_empty,
	input wire ring_busy,
	input wire cmd_active,
	input wire wdt_hold,	/* the count pauses (the CPU waits on its FIFO or memory) */
	input wire replay_busy,
	input wire disp_reset_busy,
	input wire [3:0] seq_st,
	input wire f_busy,
	input wire mc_fault,
	input wire [7:0] mc_fault_client,
	input wire [ADDR_W-1:0] mc_fault_addr,
	input wire mc_fault_write,
	input wire mc_fault_prot,	/* refused for session protection: FAULT_INFO[9] */
	input wire mc_fault_mem,	/* a protection table read failed: kind 5 */
	input wire [7:0] mc_fault_tag,
	input wire [7:0] mc_fault_req_tag,
	input wire [15:0] mc_fault_sess_id,
	input wire mmu_fault,
	input wire mmu_fault_write,
	input wire [3:0] mmu_fault_kind,
	input wire [7:0] mmu_fault_client,
	input wire [3:0] mmu_fault_session,
	input wire [15:0] mmu_fault_sess_id,
	input wire [VA_BITS-1:0] mmu_fault_addr,
	input wire prot_sess_open,
	input wire [7:0] wdt_tag,	/* the job tag of a watchdog fault */
	input wire [15:0] active_sess_id,
	input wire submit_pulse,
	input wire [NSRC-1:0] src_fault,
	input wire [7*NSRC-1:0] src_fault_rep,
	input wire [NSRC*4-1:0] src_kind,
	input wire [NSRC*32-1:0] src_addr,
	input wire [NSRC*32-1:0] src_addr_hi,
	input wire [NSRC*8-1:0] src_tag,
	input wire [NSRC-1:0] src_tag_nz,
	input wire [NSRC*4-1:0] src_stage,
	input wire fault_log_en,
	input wire fault_log_irq_pulse,
	input wire [15:0] fw_fault_syndrome,
	input wire cli_fault_clr,
	input wire fw_fault_addr_ovr_v,
	input wire [63:0] fw_fault_addr_ovr,
	output reg [31:0] cli_fault_info,
	output reg [31:0] cli_fault_sess,
	output reg [63:0] cli_fault_addr,
	input wire [NSRC-1:0] src_wr,
	input wire seq_fault_is_fw,
	/* Outputs */
	output wire run,
	output wire halt,
	output wire ctrl_irq_global,
	output wire quiesce,
	output wire mc_flush,
	output wire [3:0] mc_flush_rep,
	output wire [2:0] mc_flush_state_rep,
	output wire core_rst_n,
	output wire open,
	output wire [3:0] cp_state,
	output wire [2:0] lc_state,
	output wire lc_halting_o,
	output wire lc_halted_o,
	output wire lc_abort_o,
	output wire lc_abort_seq_o,
	output wire [2:0] host_kick,
	output wire step,
	output wire ev_halted,
	output wire ev_fault,
	output wire ev_wdt,
	output wire fault_session_clear,
	output wire [7:0] fault_session_tag,
	output reg [31:0] submit_epoch,
	output reg [31:0] done_epoch,
	output wire disp_reset_wait,
	output wire disp_reset_pulse,
	output wire cp_halted,
	output wire cp_faulted,
	output reg sess_abort,
	output wire [ADDR_W-1:0] aperture_base,
	output wire [ADDR_W-1:0] aperture_limit
);
	`include "ghci_regs.vh"
	/*
	 * Legacy CP heap registers, CTRL.STEP bit, and CP state codes: no longer in the GHCI 1.0 include/ghci_regs.vh (875e54b3
	 * restore).  Module-local copies with the previous values keep the
	 * current behavior until the follow-up GHCI 1.0 alignment steps.
	 */
	/* verilator lint_off UNUSEDPARAM */
	localparam GHCI_CTRL_STEP = 3;
	localparam [3:0] GHCI_ST_IDLE     = 4'd0;
	localparam [3:0] GHCI_ST_WAIT_MEM = 4'd5;
	localparam [3:0] GHCI_ST_BLIT     = 4'd6;
	localparam [3:0] GHCI_ST_FAULT    = 4'd7;
	/* verilator lint_on UNUSEDPARAM */

	localparam [2:0] S_IDLE = 3'd0;
	localparam [2:0] S_RUN = 3'd1;
	localparam [2:0] S_HALTING = 3'd2;
	localparam [2:0] S_HALTED = 3'd3;
	localparam [2:0] S_FAULTED = 3'd4;
	localparam [2:0] S_RS_WAIT = 3'd5;
	localparam [2:0] S_RS_PULSE = 3'd6;
	localparam [2:0] S_RS_REPLAY = 3'd7;

	localparam [9:0] I_STATUS        = HCR_IDX_STATUS;
	localparam [9:0] I_CTRL          = HCR_IDX_CTRL;
	localparam [9:0] I_FAULT_INFO    = HCR_IDX_FAULT_INFO;
	localparam [9:0] I_FAULT_ADDR    = HCR_IDX_FAULT_ADDR_LO;
	localparam [9:0] I_FAULT_ADDR_HI = HCR_IDX_FAULT_ADDR_HI;
	localparam [9:0] I_FAULT_SESSION = HCR_IDX_FAULT_SESSION;
	localparam [9:0] I_WDT           = HCR_IDX_WDT_CYCLES;
	localparam [9:0] I_PROT_LO      = HCR_IDX_PROT_TABLE_LO;
	localparam [9:0] I_PROT_HI      = HCR_IDX_PROT_TABLE_HI;
	localparam [9:0] I_RING_BASE_LO = HCR_IDX_RING_BASE_LO;
	localparam [9:0] I_RING_BASE_HI = HCR_IDX_RING_BASE_HI;
	localparam [9:0] I_RING_SIZE    = HCR_IDX_RING_SIZE;
	localparam [31:0] AP_MASK = ~((32'd1 << LINE_SHIFT) - 32'd1);

	reg [2:0] st;
`ifdef SYNTH_ASIC
	reg [3:0] lc_halting_rep;
	wire lc_halting_r = lc_halting_rep[1];
	reg [1:0] lc_abort_rep;
	wire lc_abort_r = lc_abort_rep[0];
	assign lc_abort_o = lc_abort_rep[0];
	assign lc_abort_seq_o = lc_abort_rep[1];
`else
	reg lc_halting_r;
	wire [3:0] lc_halting_rep = {4{lc_halting_r}};
	reg lc_abort_r;
	assign lc_abort_o = lc_abort_r;
	assign lc_abort_seq_o = lc_abort_r;
`endif
	reg lc_halted_r;
	assign lc_halting_o = lc_halting_rep[0];
	assign lc_halted_o  = lc_halted_r;
	reg ctrl_run;
	reg ctrl_halt;
	reg ctrl_wdt_en;
	reg irq_global;
	reg [31:0] wdt_cycles;
	reg [31:0] ap_base;
	reg [31:0] ap_limit;
	reg [31:0] fault_addr;
	reg [31:0] fault_addr_hi;
	reg [31:0] fault_info;
	reg [15:0] fault_session;
	reg sess_abort_pending_r;
	reg [31:0] wdt_count;
	reg [33:0] stuck_count;
	/* The watchdog's and AXI_STUCK's counts + 1 (alternating NAND/NOR prefix, <= 6 cmos3). */
	function [31:0] fn_inc32;
		input [31:0] x;
		reg [31:0] s1_n, s2, s3_n, s4, s5_n;
		begin
			s1_n = ~(x    & {x[30:0],     1'b1});
			s2   = ~(s1_n | {s1_n[29:0],  2'b00});
			s3_n = ~(s2   & {s2[27:0],    4'hF});
			s4   = ~(s3_n | {s3_n[23:0],  8'h00});
			s5_n = ~(s4   & {s4[15:0],   16'hFFFF});
			fn_inc32 = x ^ {~s5_n[30:0], 1'b1};
		end
	endfunction

	function [33:0] fn_inc34;
		input [33:0] x;
		reg [33:0] s1_n, s2, s3_n, s4, s5_n, s6;
		begin
			s1_n = ~(x    & {x[32:0],     1'b1});
			s2   = ~(s1_n | {s1_n[31:0],  2'b00});
			s3_n = ~(s2   & {s2[29:0],    4'hF});
			s4   = ~(s3_n | {s3_n[25:0],  8'h00});
			s5_n = ~(s4   & {s4[17:0],   16'hFFFF});
			s6   = ~(s5_n | {s5_n[1:0],  32'd0});
			fn_inc34 = x ^ {s6[32:0], 1'b1};
		end
	endfunction

	function fn_cmp_ge32;
		input [31:0] a_in;
		input [31:0] b_in;
		reg [32:0] av, bv;
		reg [10:0] g1, p1;
		reg [3:0]  g2, p2;
		reg g3_0, p3_0, g3_1, p3_1;
		reg e0, e1, e2, gt;
		integer j;
		begin
			av = {1'b0, a_in};
			bv = {1'b0, b_in};
			for (j = 0; j < 11; j = j + 1) begin
				e0 = ~(av[3*j+0] ^ bv[3*j+0]);
				e1 = ~(av[3*j+1] ^ bv[3*j+1]);
				e2 = ~(av[3*j+2] ^ bv[3*j+2]);
				p1[j] = e2 & e1 & e0;
				gt = (av[3*j+2] & ~bv[3*j+2]) | (e2 & av[3*j+1] & ~bv[3*j+1]) | (e2 & e1 & av[3*j+0] & ~bv[3*j+0]);
				g1[j] = (j == 0) ? (gt | p1[0]) : gt;
			end
			g2[0] = g1[2] | (p1[2] & g1[1]) | (p1[2] & p1[1] & g1[0]);
			p2[0] = p1[2] & p1[1] & p1[0];
			g2[1] = g1[5] | (p1[5] & g1[4]) | (p1[5] & p1[4] & g1[3]);
			p2[1] = p1[5] & p1[4] & p1[3];
			g2[2] = g1[8] | (p1[8] & g1[7]) | (p1[8] & p1[7] & g1[6]);
			p2[2] = p1[8] & p1[7] & p1[6];
			g2[3] = g1[10] | (p1[10] & g1[9]);
			p2[3] = p1[10] & p1[9];
			g3_0 = g2[1] | (p2[1] & g2[0]);
			p3_0 = p2[1] & p2[0];
			g3_1 = g2[3] | (p2[3] & g2[2]);
			p3_1 = p2[3] & p2[2];
			fn_cmp_ge32 = g3_1 | (p3_1 & g3_0);
		end
	endfunction
	function fn_cmp_lt32;
		input [31:0] a_in;
		input [31:0] b_in;
		begin
			fn_cmp_lt32 = !fn_cmp_ge32(a_in, b_in);
		end
	endfunction

`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [31:0] wdt_count_n;
	wire [33:0] stuck_count_n;
	wire        wdt_co;
	wire        stuck_co;
	wire [31:0] wdt_cmp_d_ku, stuck_cmp_d_ku;
	wire        wdt_lt_ku, stuck_lt_ku;
	am_add #(.W(32)) u_wdt_inc   (.a(wdt_count),         .b(32'd1),      .ci(1'b0), .s(wdt_count_n),   .co(wdt_co));
	am_add #(.W(34)) u_stuck_inc (.a(stuck_count),       .b(34'd1),      .ci(1'b0), .s(stuck_count_n), .co(stuck_co));
	am_sub #(.W(32)) u_wdt_cmp   (.a(wdt_count),         .b(wdt_cycles), .bi(1'b0), .d(wdt_cmp_d_ku),  .bo(wdt_lt_ku));
	am_sub #(.W(32)) u_stuck_cmp (.a(stuck_count[33:2]), .b(wdt_cycles), .bi(1'b0), .d(stuck_cmp_d_ku),.bo(stuck_lt_ku));
	wire        stuck_ge_ku = !stuck_lt_ku;
	wire        unused_ctl_arith_ku = &{1'b0, wdt_cmp_d_ku, stuck_cmp_d_ku};
`else
	wire [31:0] wdt_count_n   = fn_inc32(wdt_count);
	wire [33:0] stuck_count_n = fn_inc34(stuck_count);
	wire wdt_co = 1'b0;
	wire stuck_co = 1'b0;
`endif
	reg axi_stuck;

	wire resetting = st[2] && (st[1] || st[0]);
	wire faulted = st == S_FAULTED;
	reg st_crst_n_r;
	reg st_is_rswait_r;
`ifdef SYNTH_KINTEX7
	wire rst_ctl_int;
	LUT1 #(.INIT(2'h1)) u_rst_ctl_inv (.I0(rst_n), .O(rst_ctl_int));

	wire core_rst_n_sig;
	LUT4 #(.INIT(16'h8AAA)) u_core_rst_n_lut (
		.I0(rst_n), .I1(st[0]), .I2(st[1]), .I3(st[2]), .O(core_rst_n_sig)
	);
	assign core_rst_n = core_rst_n_sig;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire rst_ctl_int;
	assign rst_ctl_int = |(((2'h1) >> (rst_n)) & 1'b1);

	/* Keep core_rst_n as a fabric net so opt_design does not insert a BUFGCE before reset syncs. */
	wire core_rst_n_sig;
	assign core_rst_n_sig = |(((4'h8) >> ({st_crst_n_r, rst_n})) & 1'b1);
	assign core_rst_n = core_rst_n_sig;
`else
	wire rst_ctl_int = ~rst_n;
	assign core_rst_n = rst_n && st_crst_n_r;
`endif

	reg [3:0] open_r;
`ifdef SYNTH_ASIC
	reg [23:0] can_fault_r;
	reg [5:0] halt_r;
	reg [6:0] st_resetting_rep;
	reg st_is_run_r;
	reg [21:0] st_mcf_rep;
`else
	reg [3:0] can_fault_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	(* MAX_FANOUT = 16 *) reg [2:0] halt_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg st_is_run_r;
	reg [3:0] st_mcf_rep;
`endif
	assign open = open_r[0];
	assign ctrl_irq_global = irq_global;
	wire halt_raw = st == S_HALTING || st == S_HALTED || faulted || resetting;
	assign run = st_is_run_r && ctrl_run && !sess_abort;
	wire halt_int = halt_r[0];
	assign halt = halt_r[1];
	assign quiesce = halt_r[2];
`ifdef SYNTH_ASIC
	assign mc_flush = st_mcf_rep[4];
	assign mc_flush_rep = st_mcf_rep[3:0];
	assign mc_flush_state_rep = st_mcf_rep[7:5];
`else
	assign mc_flush = st == S_RS_PULSE;
	assign mc_flush_rep = st_mcf_rep;
	assign mc_flush_state_rep = {3{(st == S_RS_PULSE)}};
`endif
	/* Micro-architectural CP_STATE (§3.3) — flat seq_st decode + isolate mc_idle to final 2:1 mux */
	wire cp_is_fault = faulted;
	wire cp_is_wait_halt_mc = !faulted && (st == S_HALTING) && !mc_idle;
	wire seq_is_idle    = (seq_st == 4'd0);
	wire seq_is_waitmem = (seq_st == 4'd10) || (seq_st == 4'd11);
	wire seq_is_fwait   = (seq_st == 4'd5);
	wire seq_is_decode  = (seq_st == 4'd8) || (seq_st == 4'd9);
	wire seq_is_exec    = (seq_st == 4'd1) || (seq_st == 4'd2) || (seq_st == 4'd3) ||
		(seq_st == 4'd4) || (seq_st == 4'd6) || (f_busy && !seq_is_fwait);
	wire cp_is_wait_mem_nomc = resetting || seq_is_waitmem;
	wire cp_is_blit = busy_in[1]; /* blt_busy */
	wire cp_is_wait_fence = seq_is_fwait; /* Q_FWAIT strictly */
	wire cp_is_exec = seq_is_exec;
	wire cp_is_decode = seq_is_decode;
	wire halt_ok = mc_idle && (!ring_busy || (seq_is_idle && !f_busy));
	wire cp_is_fetch = (st != S_HALTED) && (ring_busy || (!ring_empty && cmd_active));

	wire n_s_0 = !seq_st[0];
	wire n_s_2 = !seq_st[2];
	wire n_s_3 = !seq_st[3];
	wire s_hi_00 = !(seq_st[3] | seq_st[2]);
	wire s_hi_01 = !(seq_st[3] | n_s_2);
	wire s_hi_10 = !(n_s_3 | seq_st[2]);
	wire s_hi_11 = !(n_s_3 | n_s_2);
	wire s_lo_00 = !(seq_st[1] | seq_st[0]);
	wire s_def_7_12 = !(!s_hi_11 & !(s_hi_01 & seq_st[1] & seq_st[0]));
	wire df0_w = f_busy | cp_is_fetch;
	wire b0_c0_n = !(s_hi_00 & !s_lo_00);
	wire b0_c1_n = !(s_hi_01 & n_s_0);
	wire b0_c2_n = !(s_hi_10 & seq_st[1]);
	wire b0_d0_n = !(df0_w & s_hi_00 & s_lo_00);
	wire b0_d1_n = !(df0_w & s_def_7_12);
	wire b1_c2_n = !(s_hi_10 & !seq_st[1]);
	wire b1_d0_n = !(f_busy & s_hi_00 & s_lo_00);
	wire b1_d1_n = !(f_busy & s_def_7_12);
	wire seq_b2_c = !(!(s_hi_10 & seq_st[1]) & !(s_hi_01 & !seq_st[1] & seq_st[0]));
	wire b0_c_ok  = !(b0_c0_n & b0_c1_n & b0_c2_n);
	wire b0_d_ok  = !(b0_d0_n & b0_d1_n);
	wire b0_n     = !(b0_c_ok | b0_d_ok);
	wire b1_c_ok  = !(b0_c0_n & b0_c1_n & b1_c2_n);
	wire b1_d_ok  = !(b1_d0_n & b1_d1_n);
	wire b1_n     = !(b1_c_ok | b1_d_ok);
	wire use_override_st;
	wire [3:0] override_st_val;
	wire cp_nx_b0 = !(!(use_override_st & override_st_val[0]) & !( !(use_override_st | b0_n) ));
	wire cp_nx_b1 = !(!(use_override_st & override_st_val[1]) & !( !(use_override_st | b1_n) ));
	wire cp_nx_b2 = use_override_st ? override_st_val[2] : seq_b2_c;
	wire cp_nx_b3 = use_override_st ? override_st_val[3] : 1'b0;
	wire [3:0] cp_state_nx_c = {cp_nx_b3, cp_nx_b2, cp_nx_b1, cp_nx_b0};
	wire seq_nz_w = !(!(seq_st[3] | seq_st[2]) & !(seq_st[1] | seq_st[0]));
	wire ring_seq_busy_w = ring_busy && (f_busy | seq_nz_w);
	wire seq_f_idle_w = !f_busy && !seq_nz_w;
	assign use_override_st = cp_is_wait_halt_mc || cp_is_fault || resetting || cp_is_blit;
	assign override_st_val = cp_is_wait_halt_mc ? GHCI_ST_WAIT_MEM :
		cp_is_fault        ? GHCI_ST_FAULT :
		resetting          ? GHCI_ST_WAIT_MEM : GHCI_ST_BLIT;
	wire unused_cp_flags = &{1'b0, cp_is_wait_mem_nomc, cp_is_exec, cp_is_decode};
	wire [63:0] mc_fault_addr_ext = {{(64-ADDR_W){1'b0}}, mc_fault_addr};
	wire [63:0] mmu_fault_addr_ext = {{(64-VA_BITS){1'b0}}, mmu_fault_addr};
	wire [63:0] ap_base_ext = {32'd0, ap_base};
	wire [63:0] ap_limit_ext = {(&ap_limit ? 32'hFFFF_FFFF : 32'd0), ap_limit};
	reg [3:0] cp_state_r;
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int)
			cp_state_r <= GHCI_ST_IDLE;
		else
			cp_state_r <= cp_state_nx_c;
	end
	assign cp_state = cp_state_r;
	assign lc_state = resetting ? GHCI_LC_RESETTING : st;
	assign aperture_base = ap_base_ext[ADDR_W-1:0];
	assign aperture_limit = ap_limit_ext[ADDR_W-1:0];

	/* Host writes (balanced 10-bit index decode against I_CTRL). */
	wire idx_m_lo  = (hcr_widx[3:0] == I_CTRL[3:0]);
	wire idx_m_mid = (hcr_widx[6:4] == I_CTRL[6:4]);
	wire idx_m_hi  = (hcr_widx[9:7] == I_CTRL[9:7]);
	wire hcr_idx_zero = idx_m_lo && (idx_m_mid && idx_m_hi);
	wire w0 = hcr_we && hcr_wmask[0];
	wire wr_ctrl = w0 && hcr_idx_zero;
	wire wr_rst_no_idx = w0 && hcr_wdata[GHCI_CTRL_RESET];
	wire wr_reset = hcr_idx_zero && wr_rst_no_idx;
`ifdef SYNTH_ASIC
	wire [6:0] wr_reset_go_b = {7{wr_reset}} & ~st_resetting_rep;
	wire wr_reset_go = wr_reset_go_b[0];
`elsif SYNTH_KINTEX_ULTRASCALE
	wire rst_m_hi  = hcr_we && hcr_wmask[0] && hcr_wdata[GHCI_CTRL_RESET] && !resetting && idx_m_hi;
	wire rst_m_ctl = idx_m_lo && idx_m_mid && rst_m_hi;
	wire [6:0] wr_reset_go_b = {7{rst_m_ctl}};
	wire wr_reset_go = wr_reset_go_b[0];
	wire unused_wr_rst_b = &{1'b0, wr_reset_go_b[6:1]};
`else
	wire [6:0] wr_reset_go_b = {7{hcr_idx_zero && (wr_rst_no_idx && !resetting)}};
	wire wr_reset_go = wr_reset_go_b[0];
	wire unused_wr_rst_b = &{1'b0, wr_reset_go_b[6:1]};
`endif
	reg step_r;
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int)
			step_r <= 1'b0;
		else
			step_r <= 1'b0;
	end
	assign step = step_r;

	assign host_kick = 3'd0;
	wire kick_absent = 1'b0;
	wire kick_bad = 1'b0;

	/* Locked register check:
	 * - RING_BASE_LO/HI, RING_SIZE (indices 9..11): locked outside IDLE.
	 * - PROT_TABLE_LO/HI (0x1D8/0x1DC): locked outside IDLE or while any
	 *   client session is open (including faulted unclosed), when HAS_PROT!=0. */
	wire wr_locked_hi = !(hcr_widx[9] | hcr_widx[8] | hcr_widx[7] | hcr_widx[6] | hcr_widx[5]);
	wire wr_p0_we = hcr_we && wr_locked_hi;
	wire wr_locked_9_11 = !hcr_widx[4] &&  hcr_widx[3] && !hcr_widx[2] && (hcr_widx[1] | hcr_widx[0]);
	wire wr_prot_tbl = (hcr_widx == I_PROT_LO) || (hcr_widx == I_PROT_HI);
	wire locked_bad = hcr_we && (
		((st != S_IDLE) && wr_locked_hi && wr_locked_9_11) ||
		((hcr_widx == I_WDT) && (st != S_IDLE) && (st != S_RUN)) ||
		((HAS_PROT != 0) && wr_prot_tbl && ((st != S_IDLE) || prot_sess_open))
	);
	wire wr_fi_lo = (hcr_widx[4:0] == I_FAULT_INFO[4:0]);
	wire wr_fault_info = (hcr_we && wr_locked_hi) && wr_fi_lo;

`ifdef SYNTH_KINTEX7
	reg wdt_fire_r;
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int)
			wdt_fire_r <= 1'b0;
		else
			wdt_fire_r <= ctrl_wdt_en && cmd_active && !wdt_hold && !cp_is_wait_fence &&
				!mc_bus_stall && !sess_abort && !wdt_fire_r && !f_wdt_only_r &&
				(wdt_cycles != 32'd0) && !fn_cmp_lt32(wdt_count, wdt_cycles) && (st != S_FAULTED);
	end
	wire wdt_fire = wdt_fire_r;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg wdt_fire_r;
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int)
			wdt_fire_r <= 1'b0;
		else
			wdt_fire_r <= ctrl_wdt_en && cmd_active && !wdt_hold && !cp_is_wait_fence &&
				!mc_bus_stall && !sess_abort && !wdt_fire_r && !f_wdt_only_r &&
				(wdt_cycles != 32'd0) && !wdt_lt_ku && (st != S_FAULTED);
	end
	wire wdt_fire = wdt_fire_r;
`else
	reg wdt_fire_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			wdt_fire_r <= 1'b0;
		else
			wdt_fire_r <= ctrl_wdt_en && cmd_active && !wdt_hold && !cp_is_wait_fence &&
				!mc_bus_stall && !sess_abort && !wdt_fire_r && !f_wdt_only_r &&
				(wdt_cycles != 32'd0) && !fn_cmp_lt32(wdt_count, wdt_cycles) && (st != S_FAULTED);
	end
	wire wdt_fire = wdt_fire_r;
`endif

	/* The first fault of this cycle. */
	/* The MC's refusals of client 0 (the CP) are its own units' faults, except
	 * those of session protection (a firmware µop's fence or result). */
	wire mc_gpu = mc_fault && (mc_fault_client != 8'd0 || mc_fault_prot || mc_fault_mem) &&
		!(DC_CLIENT != 8'hFF && mc_fault_client == DC_CLIENT);
`ifdef SYNTH_KINTEX7
	wire [5:0] mmu_flt_b;
	genvar g_mf;
	generate
		for (g_mf = 0; g_mf < 6; g_mf = g_mf + 1) begin : g_mfb
			LUT1 #(.INIT(2'h2)) u_mfb (.I0(mmu_fault), .O(mmu_flt_b[g_mf]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [5:0] mmu_flt_b;
	genvar g_mf;
	generate
		for (g_mf = 0; g_mf < 6; g_mf = g_mf + 1) begin : g_mfb
			assign mmu_flt_b[g_mf] = mmu_fault;
		end
	endgenerate
`else
	wire [5:0] mmu_flt_b = {6{mmu_fault}};
`endif
	wire bus_fault = mc_gpu || mmu_flt_b[0];
	wire [7:0] bus_fault_client = mmu_flt_b[0] ? mmu_fault_client : mc_fault_client;
	wire [7:0] bus_fault_tag = mmu_flt_b[1] ? {4'd0, mmu_fault_session} : mc_fault_tag;
	wire [3:0] bus_fault_kind = mmu_flt_b[1] ? mmu_fault_kind :
		(mc_fault_mem ? GHCI_FAULT_KIND_AXI_ERROR :
		(mc_fault_prot ? GHCI_FAULT_KIND_PROT_FAULT : GHCI_FAULT_KIND_AXI_ERROR));
	wire bus_fault_write = mmu_flt_b[1] ? mmu_fault_write : mc_fault_write;
	wire [3:0] bus_fault_req_tag = mmu_flt_b[1] ? 4'd0 : mc_fault_req_tag[3:0];
	wire [63:0] bus_fault_addr_ext = {
		mmu_flt_b[5] ? mmu_fault_addr_ext[63:48] : mc_fault_addr_ext[63:48],
		mmu_flt_b[4] ? mmu_fault_addr_ext[47:32] : mc_fault_addr_ext[47:32],
		mmu_flt_b[3] ? mmu_fault_addr_ext[31:16] : mc_fault_addr_ext[31:16],
		mmu_flt_b[2] ? mmu_fault_addr_ext[15:0]  : mc_fault_addr_ext[15:0]
	};

	function [3:0] mc_client_to_unit;
		input [7:0] client;
		reg c0, c1, c_cpu, c_vf, c_tu, c_rop, c_pre_su, c_dc;
		reg u_blt, u_vf, u_tu, u_rop, u_su;
		begin
			c0       = (client == 8'd0);
			c1       = (client == 8'd1);
			c_cpu    = (C_CPU != C_VF) && (client == C_CPU[7:0]);
			c_vf     = (C_VF != C_TU) && (client == C_VF[7:0]);
			c_tu     = (C_TU != C_ROP) && (client == C_TU[7:0]);
			c_rop    = (C_ROP != C_ATOM) && (client == C_ROP[7:0]);
			c_pre_su = (C_ATOM != C_DC) && (client == C_ATOM[7:0]);
			c_dc     = (DC_CLIENT != 8'hFF) && (client == DC_CLIENT[7:0]);
			u_blt    = !c0 && c1;
			u_vf     = !c0 && !c1 && !c_cpu && c_vf;
			u_tu     = !(c0 | c1 | c_cpu | c_vf) && c_tu;
			u_rop    = !(c0 | c1) && !(c_cpu | c_vf | c_tu) && c_rop;
			u_su     = !(c0 | c1 | c_cpu) && !(c_vf | c_tu | c_rop) && (c_pre_su | !c_dc);
			mc_client_to_unit = {
				1'b0,
				u_blt | u_tu | u_rop,
				u_blt | u_su,
				u_vf  | u_rop
			};
		end
	endfunction
	reg any;
	reg [31:0] n_info;
	reg [31:0] n_addr;
	reg [31:0] n_addr_hi;
	integer k;

`ifdef SYNTH_KINTEX7
	wire [NSRC-1:0] sf_lo, sf_hi, sf_alo, sf_ahi;
	genvar g_sf;
	generate
		for (g_sf = 0; g_sf < NSRC; g_sf = g_sf + 1) begin : g_sf_buf
			LUT1 #(.INIT(2'h2)) u_sflo  (.I0(src_fault[g_sf]), .O(sf_lo[g_sf]));
			LUT1 #(.INIT(2'h2)) u_sfhi  (.I0(src_fault[g_sf]), .O(sf_hi[g_sf]));
			LUT1 #(.INIT(2'h2)) u_sfalo (.I0(src_fault[g_sf]), .O(sf_alo[g_sf]));
			LUT1 #(.INIT(2'h2)) u_sfahi (.I0(src_fault[g_sf]), .O(sf_ahi[g_sf]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [NSRC-1:0] sf_lo, sf_hi, sf_alo, sf_ahi;
	genvar g_sf;
	generate
		for (g_sf = 0; g_sf < NSRC; g_sf = g_sf + 1) begin : g_sf_buf
			assign sf_lo[g_sf] = src_fault[g_sf];
			assign sf_hi[g_sf] = src_fault[g_sf];
			assign sf_alo[g_sf] = src_fault[g_sf];
			assign sf_ahi[g_sf] = src_fault[g_sf];
		end
	endgenerate
`elsif SYNTH_ASIC
	wire [NSRC-1:0] sf_lo0  = (HAS_SF_REP != 0) ? src_fault_rep[0*NSRC +: NSRC] : src_fault;
	wire [NSRC-1:0] sf_lo1  = (HAS_SF_REP != 0) ? src_fault_rep[1*NSRC +: NSRC] : src_fault;
	wire [NSRC-1:0] sf_hi   = (HAS_SF_REP != 0) ? src_fault_rep[2*NSRC +: NSRC] : src_fault;
	wire [NSRC-1:0] sf_alo0 = (HAS_SF_REP != 0) ? src_fault_rep[3*NSRC +: NSRC] : src_fault;
	wire [NSRC-1:0] sf_alo1 = (HAS_SF_REP != 0) ? src_fault_rep[4*NSRC +: NSRC] : src_fault;
	wire [NSRC-1:0] sf_ahi0 = (HAS_SF_REP != 0) ? src_fault_rep[5*NSRC +: NSRC] : src_fault;
	wire [NSRC-1:0] sf_ahi1 = (HAS_SF_REP != 0) ? src_fault_rep[6*NSRC +: NSRC] : src_fault;
	wire [NSRC-1:0] sf_lo   = sf_lo0;
	wire [NSRC-1:0] sf_alo  = sf_alo0;
	wire [NSRC-1:0] sf_ahi  = sf_ahi0;
	wire unused_sf_rep_w = &{1'b0, src_fault, src_fault_rep};
`else
	wire [NSRC-1:0] sf_lo  = src_fault;
	wire [NSRC-1:0] sf_hi  = src_fault;
	wire [NSRC-1:0] sf_alo = src_fault;
	wire [NSRC-1:0] sf_ahi = src_fault;
	wire unused_sf_rep_w = &{1'b0, src_fault_rep};
`endif

`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *) reg f_s0_v_c, f_s1_v_c, f_s2_v_c;
`else
	reg f_s0_v_c, f_s1_v_c, f_s2_v_c;
`endif
	reg [31:0] f_s0_info_c, f_s1_info_c, f_s2_info_c;
	reg [15:0] f_s0_addr_lo_c, f_s2_addr_lo_c;
	reg [15:0] f_s0_addr_hi_c, f_s2_addr_hi_c;
	reg [31:0] f_s0_addr_hi32_c, f_s2_addr_hi32_c;
	reg f_s0_nz_c, f_s1_nz_c, f_s2_nz_c;
	wire [NSRC-1:0] src_nz_w;
	genvar g_snz;
	generate
		for (g_snz = 0; g_snz < NSRC; g_snz = g_snz + 1) begin : g_src_nz
			assign src_nz_w[g_snz] = ((USE_SRC_TAG_NZ != 0) ? src_tag_nz[g_snz] : (|src_tag[g_snz*8 +: 8])) || (|SRC_BLOCK[g_snz*8 +: 4]) ||
				(|src_kind[g_snz*4 +: 4]) || (|src_stage[g_snz*4 +: 4]);
		end
	endgenerate
	wire [15:0] f_s1_addr_lo_c, f_s1_addr_hi_c;
	wire [31:0] f_s1_addr_hi32_c;
`ifdef SYNTH_KINTEX7
	genvar g_s1a;
	generate
		for (g_s1a = 0; g_s1a < 16; g_s1a = g_s1a + 1) begin : g_s1_addr_mux
			LUT5 #(.INIT(32'hF0F0CCAA)) u_s1_alo (
				.I0(src_addr[5*32 + g_s1a]),
				.I1(src_addr[4*32 + g_s1a]),
				.I2(src_addr[3*32 + g_s1a]),
				.I3(sf_alo[4]),
				.I4(sf_alo[3]),
				.O(f_s1_addr_lo_c[g_s1a])
			);
			LUT5 #(.INIT(32'hF0F0CCAA)) u_s1_ahi (
				.I0(src_addr[5*32 + 16 + g_s1a]),
				.I1(src_addr[4*32 + 16 + g_s1a]),
				.I2(src_addr[3*32 + 16 + g_s1a]),
				.I3(sf_ahi[4]),
				.I4(sf_ahi[3]),
				.O(f_s1_addr_hi_c[g_s1a])
			);
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar g_s1a;
	generate
		for (g_s1a = 0; g_s1a < 16; g_s1a = g_s1a + 1) begin : g_s1_addr_mux
			assign f_s1_addr_lo_c[g_s1a] = |(((32'hF0F0CCAA) >> ({sf_alo[3], sf_alo[4], src_addr[3*32 + g_s1a], src_addr[4*32 + g_s1a], src_addr[5*32 + g_s1a]})) & 1'b1);
			assign f_s1_addr_hi_c[g_s1a] = |(((32'hF0F0CCAA) >> ({sf_ahi[3], sf_ahi[4], src_addr[3*32 + 16 + g_s1a], src_addr[4*32 + 16 + g_s1a], src_addr[5*32 + 16 + g_s1a]})) & 1'b1);
		end
	endgenerate
`elsif SYNTH_ASIC
	assign f_s1_addr_lo_c[7:0]  = sf_alo0[3] ? src_addr[3*32 +: 8]     : sf_alo0[4] ? src_addr[4*32 +: 8]     : src_addr[5*32 +: 8];
	assign f_s1_addr_lo_c[15:8] = sf_alo1[3] ? src_addr[3*32+8 +: 8]   : sf_alo1[4] ? src_addr[4*32+8 +: 8]   : src_addr[5*32+8 +: 8];
	assign f_s1_addr_hi_c[7:0]  = sf_ahi0[3] ? src_addr[3*32+16 +: 8]  : sf_ahi0[4] ? src_addr[4*32+16 +: 8]  : src_addr[5*32+16 +: 8];
	assign f_s1_addr_hi_c[15:8] = sf_ahi1[3] ? src_addr[3*32+24 +: 8]  : sf_ahi1[4] ? src_addr[4*32+24 +: 8]  : src_addr[5*32+24 +: 8];
	assign f_s1_addr_hi32_c[15:0]  = sf_ahi0[3] ? src_addr_hi[3*32 +: 16]    : sf_ahi0[4] ? src_addr_hi[4*32 +: 16]    : src_addr_hi[5*32 +: 16];
	assign f_s1_addr_hi32_c[31:16] = sf_ahi1[3] ? src_addr_hi[3*32+16 +: 16] : sf_ahi1[4] ? src_addr_hi[4*32+16 +: 16] : src_addr_hi[5*32+16 +: 16];
`else
	assign f_s1_addr_lo_c = sf_alo[3] ? src_addr[3*32 +: 16] : sf_alo[4] ? src_addr[4*32 +: 16] : src_addr[5*32 +: 16];
	assign f_s1_addr_hi_c = sf_ahi[3] ? src_addr[3*32+16 +: 16] : sf_ahi[4] ? src_addr[4*32+16 +: 16] : src_addr[5*32+16 +: 16];
	assign f_s1_addr_hi32_c = sf_ahi[3] ? src_addr_hi[3*32 +: 32] : sf_ahi[4] ? src_addr_hi[4*32 +: 32] : src_addr_hi[5*32 +: 32];
`endif
`ifndef SYNTH_ASIC
`ifdef SYNTH_KINTEX7
	assign f_s1_addr_hi32_c = sf_ahi[3] ? src_addr_hi[3*32 +: 32] : sf_ahi[4] ? src_addr_hi[4*32 +: 32] : src_addr_hi[5*32 +: 32];
`elsif SYNTH_KINTEX_ULTRASCALE
	assign f_s1_addr_hi32_c = sf_ahi[3] ? src_addr_hi[3*32 +: 32] : sf_ahi[4] ? src_addr_hi[4*32 +: 32] : src_addr_hi[5*32 +: 32];
`endif
`endif

	always @(*) begin
		f_s0_v_c = 1'b0;
		f_s0_info_c = 32'd0;
		f_s0_addr_lo_c = 16'd0;
		f_s0_addr_hi_c = 16'd0;
		f_s0_addr_hi32_c = 32'd0;
		f_s0_nz_c = 1'b0;
		for (k = 2; k >= 0; k = k - 1) begin
`ifdef SYNTH_ASIC
			if (sf_lo0[k]) begin
				f_s0_v_c = 1'b1;
				f_s0_info_c[7:0] = {SRC_BLOCK[k * 8 +: 4], src_kind[k * 4 +: 4]};
				f_s0_nz_c = src_nz_w[k];
			end
			if (sf_lo1[k]) begin
				f_s0_info_c[15:8] = src_tag[k * 8 +: 8];
			end
			if (sf_alo0[k]) begin
				f_s0_addr_lo_c[7:0] = src_addr[k * 32 +: 8];
			end
			if (sf_alo1[k]) begin
				f_s0_addr_lo_c[15:8] = src_addr[k * 32 + 8 +: 8];
			end
			if (sf_hi[k]) begin
				f_s0_info_c[31:16] = {11'd0, src_wr[k], src_stage[k * 4 +: 4]};
			end
			if (sf_ahi0[k]) begin
				f_s0_addr_hi_c[7:0] = src_addr[k * 32 + 16 +: 8];
				f_s0_addr_hi32_c[15:0] = src_addr_hi[k * 32 +: 16];
			end
			if (sf_ahi1[k]) begin
				f_s0_addr_hi_c[15:8] = src_addr[k * 32 + 24 +: 8];
				f_s0_addr_hi32_c[31:16] = src_addr_hi[k * 32 + 16 +: 16];
			end
`else
			if (sf_lo[k]) begin
				f_s0_v_c = 1'b1;
				f_s0_info_c[15:0] = {src_tag[k * 8 +: 8], SRC_BLOCK[k * 8 +: 4], src_kind[k * 4 +: 4]};
				f_s0_nz_c = src_nz_w[k];
			end
			if (sf_alo[k]) begin
				f_s0_addr_lo_c = src_addr[k * 32 +: 16];
			end
			if (sf_hi[k]) begin
				f_s0_info_c[31:16] = {11'd0, src_wr[k], src_stage[k * 4 +: 4]};
			end
			if (sf_ahi[k]) begin
				f_s0_addr_hi_c = src_addr[k * 32 + 16 +: 16];
				f_s0_addr_hi32_c = src_addr_hi[k * 32 +: 32];
			end
`endif
		end

		f_s1_v_c = 1'b0;
		f_s1_info_c = 32'd0;
		f_s1_nz_c = 1'b0;
		for (k = 5; k >= 3; k = k - 1) begin
`ifdef SYNTH_ASIC
			if (sf_lo0[k]) begin
				f_s1_v_c = 1'b1;
				f_s1_info_c[7:0] = {SRC_BLOCK[k * 8 +: 4], src_kind[k * 4 +: 4]};
				f_s1_nz_c = src_nz_w[k];
			end
			if (sf_lo1[k]) begin
				f_s1_info_c[15:8] = src_tag[k * 8 +: 8];
			end
`else
			if (sf_lo[k]) begin
				f_s1_v_c = 1'b1;
				f_s1_info_c[15:0] = {src_tag[k * 8 +: 8], SRC_BLOCK[k * 8 +: 4], src_kind[k * 4 +: 4]};
				f_s1_nz_c = src_nz_w[k];
			end
`endif
			if (sf_hi[k]) begin
				f_s1_info_c[31:16] = {11'd0, src_wr[k], src_stage[k * 4 +: 4]};
			end
		end

		f_s2_v_c = 1'b0;
		f_s2_info_c = 32'd0;
		f_s2_addr_lo_c = 16'd0;
		f_s2_addr_hi_c = 16'd0;
		f_s2_addr_hi32_c = 32'd0;
		f_s2_nz_c = 1'b0;
		for (k = NSRC - 1; k >= 6; k = k - 1) begin
`ifdef SYNTH_ASIC
			if (sf_lo0[k]) begin
				f_s2_v_c = 1'b1;
				f_s2_info_c[7:0] = {SRC_BLOCK[k * 8 +: 4], src_kind[k * 4 +: 4]};
				f_s2_nz_c = src_nz_w[k];
			end
			if (sf_lo1[k]) begin
				f_s2_info_c[15:8] = src_tag[k * 8 +: 8];
			end
			if (sf_alo0[k]) begin
				f_s2_addr_lo_c[7:0] = src_addr[k * 32 +: 8];
			end
			if (sf_alo1[k]) begin
				f_s2_addr_lo_c[15:8] = src_addr[k * 32 + 8 +: 8];
			end
			if (sf_hi[k]) begin
				f_s2_info_c[31:16] = {11'd0, src_wr[k], src_stage[k * 4 +: 4]};
			end
			if (sf_ahi0[k]) begin
				f_s2_addr_hi_c[7:0] = src_addr[k * 32 + 16 +: 8];
				f_s2_addr_hi32_c[15:0] = src_addr_hi[k * 32 +: 16];
			end
			if (sf_ahi1[k]) begin
				f_s2_addr_hi_c[15:8] = src_addr[k * 32 + 24 +: 8];
				f_s2_addr_hi32_c[31:16] = src_addr_hi[k * 32 + 16 +: 16];
			end
`else
			if (sf_lo[k]) begin
				f_s2_v_c = 1'b1;
				f_s2_info_c[15:0] = {src_tag[k * 8 +: 8], SRC_BLOCK[k * 8 +: 4], src_kind[k * 4 +: 4]};
				f_s2_nz_c = src_nz_w[k];
			end
			if (sf_alo[k]) begin
				f_s2_addr_lo_c = src_addr[k * 32 +: 16];
			end
			if (sf_hi[k]) begin
				f_s2_info_c[31:16] = {11'd0, src_wr[k], src_stage[k * 4 +: 4]};
			end
			if (sf_ahi[k]) begin
				f_s2_addr_hi_c = src_addr[k * 32 + 16 +: 16];
				f_s2_addr_hi32_c = src_addr_hi[k * 32 +: 32];
			end
`endif
		end
	end

`ifdef SYNTH_KINTEX_ULTRASCALE
	reg        f_win_v_r, f_win_nz_r, f_s1_tag_nz_ku_r, f_other_tag_nz_ku_r;
	reg        f_win_is_s0_r, f_win_s1_ovr_r, f_win_is_mc_mmu_r, f_win_is_s0_fw_r;
	reg        f_wdt_only_r, f_locked_only_r, f_win_use_s1_r;
	reg [31:0] f_s1_info_ku_r, f_other_info_ku_r, f_s1_addr_ku_r, f_other_addr_ku_r, f_s1_addr_hi_ku_r, f_other_addr_hi_ku_r;
	reg        f_win_bus_fault_r, f_win_act_sess_nz_r;
	reg [15:0] f_win_mc_sess_id_r, f_win_act_sess_id_r;
`else
`ifdef SYNTH_ASIC
	reg [13:0] f_mc_v_r, f_host_v_r, f_s0_v_r, f_s1_v_r, f_s2_v_r;
`else
	reg [7:0] f_mc_v_r, f_host_v_r, f_s0_v_r, f_s1_v_r, f_s2_v_r;
`endif
	reg f_wdt_only_r;
	reg f_locked_only_r, f_mc_is_mmu_r;
	reg f_mc_nz_r, f_s0_nz_r, f_s1_nz_r, f_s2_nz_r;
	reg f_mc_tag_nz_r, f_host_tag_nz_r, f_s0_tag_nz_r, f_s1_tag_nz_r, f_s2_tag_nz_r;
	reg [31:0] f_mc_info_r, f_mc_addr_r, f_mc_addr_hi_r;
	reg [15:0] f_mc_sess_id_r, f_other_sess_id_r;
	reg [3:0] f_host_kind_r;
	reg [7:0] f_host_tag_r;
	reg [31:0] f_s0_info_r, f_s1_info_r, f_s2_info_r;
	reg [31:0] f_s0_addr_r, f_s1_addr_r, f_s2_addr_r;
	reg [31:0] f_s0_addr_hi32_r, f_s1_addr_hi32_r, f_s2_addr_hi32_r;
	reg f_s0_fw_r;
`endif

`ifdef SYNTH_ASIC
	wire [3:0] f_mc_unit_mc_c  = mc_client_to_unit(mc_fault_client);
	wire [3:0] f_mc_unit_mmu_c = mc_client_to_unit(mmu_fault_client);
	wire [3:0] f_mc_unit_c     = mmu_flt_b[0] ? f_mc_unit_mmu_c : f_mc_unit_mc_c;
	wire f_mc_is_su_c          = !mmu_flt_b[0] && (f_mc_unit_mc_c == GHCI_FAULT_UNIT_SU);
	wire [31:0] f_mc_info_c = {11'd0, bus_fault_write,
		(f_mc_is_su_c ? {2'd0, mc_fault_req_tag[1:0]} : 4'd0),
		bus_fault_tag, f_mc_unit_c,
		bus_fault_kind};
	wire mmu_c0_c   = (mmu_fault_client == 8'd0);
	wire mmu_c1_c   = (mmu_fault_client == 8'd1);
	wire mmu_ccpu_c = (C_CPU != C_VF) && (mmu_fault_client == C_CPU[7:0]);
	wire mmu_cup_c  = ((C_VF != C_TU) && (mmu_fault_client == C_VF[7:0])) ||
		((C_TU != C_ROP) && (mmu_fault_client == C_TU[7:0])) ||
		((C_ROP != C_ATOM) && (mmu_fault_client == C_ROP[7:0])) ||
		((C_ATOM != C_DC) && (mmu_fault_client == C_ATOM[7:0]));
	wire mmu_cdc_c  = (DC_CLIENT != 8'hFF) && (mmu_fault_client == DC_CLIENT[7:0]);
	wire mmu_unit_nz_c = !mmu_c0_c && (mmu_c1_c || (!mmu_ccpu_c && (mmu_cup_c || !mmu_cdc_c)));
	wire f_mc_nz_c = mmu_flt_b[0] ?
		((|mmu_fault_kind) || mmu_unit_nz_c || (|mmu_fault_session)) : 1'b1;
	wire unused_bus_client_w = &{1'b0, bus_fault_client, f_mc_unit_mmu_c};
`else
	wire [31:0] f_mc_info_c = {11'd0, bus_fault_write,
		(mc_client_to_unit(bus_fault_client) == GHCI_FAULT_UNIT_SU ? {2'd0, bus_fault_req_tag[1:0]} : 4'd0),
		bus_fault_tag, mc_client_to_unit(bus_fault_client),
		bus_fault_kind};
	wire f_mc_nz_c = |f_mc_info_c;
`endif
	wire [7:0] f_host_tag_c = (kick_bad || kick_absent || locked_bad) ? 8'd0 : wdt_tag;
	wire [15:0] f_mc_sess_id_c = mmu_flt_b[0] ?
		((|mmu_fault_sess_id) ? mmu_fault_sess_id : {12'd0, mmu_fault_session}) :
		((|mc_fault_sess_id) ? mc_fault_sess_id : {8'd0, mc_fault_tag});

`ifdef SYNTH_KINTEX_ULTRASCALE
	/* Pre-FF priority selection (mc > host > s0 > s1 > s2) into a single winner bank. */
	(* max_fanout = 8 *) wire f_host_v_c = kick_bad || kick_absent || locked_bad || wdt_fire;
	wire [3:0]  f_host_kind_c = kick_absent ? GHCI_FAULT_KIND_KICK_ABSENT :
		kick_bad ? GHCI_FAULT_KIND_INVALID_OP :
		locked_bad ? GHCI_FAULT_KIND_LOCKED_REG : GHCI_FAULT_KIND_WATCHDOG;
	wire [31:0] f_host_info_c = {12'd0, 4'd0, f_host_tag_c, GHCI_FAULT_UNIT_CP, f_host_kind_c};
	wire        f_win_v_c     = bus_fault || f_host_v_c || f_s0_v_c || f_s1_v_c || f_s2_v_c;
	wire [31:0] f_other_info_c =
		bus_fault  ? f_mc_info_c :
		f_host_v_c ? f_host_info_c :
		f_s0_v_c   ? f_s0_info_c : f_s2_info_c;
	wire [31:0] f_other_addr_c =
		bus_fault  ? bus_fault_addr_ext[31:0] :
		f_host_v_c ? 32'd0 :
		f_s0_v_c   ? {f_s0_addr_hi_c, f_s0_addr_lo_c} : {f_s2_addr_hi_c, f_s2_addr_lo_c};
	wire [31:0] f_other_addr_hi_c =
		bus_fault  ? bus_fault_addr_ext[63:32] :
		f_host_v_c ? 32'd0 :
		f_s0_v_c   ? f_s0_addr_hi32_c : f_s2_addr_hi32_c;
	wire        f_win_nz_c     = bus_fault ? f_mc_nz_c :
		(f_host_v_c || (f_s0_v_c ? f_s0_nz_c : (f_s1_v_c ? f_s1_nz_c : f_s2_nz_c)));
	wire        f_host_tag_nz_c = wdt_fire && !kick_bad && !kick_absent && !locked_bad && (|wdt_tag);
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire f_s0_tag_nz_c = (sf_lo[2] && ((USE_SRC_TAG_NZ != 0) ? src_tag_nz[2] : (|src_tag[2*8 +: 8]))) ||
		(!sf_lo[2] && sf_lo[1] && ((USE_SRC_TAG_NZ != 0) ? src_tag_nz[1] : (|src_tag[1*8 +: 8]))) ||
		(!sf_lo[2] && !sf_lo[1] && sf_lo[0] && ((USE_SRC_TAG_NZ != 0) ? src_tag_nz[0] : (|src_tag[0*8 +: 8])));
	wire f_s1_tag_nz_c = (sf_lo[5] && ((USE_SRC_TAG_NZ != 0) ? src_tag_nz[5] : (|src_tag[5*8 +: 8]))) ||
		(!sf_lo[5] && sf_lo[4] && ((USE_SRC_TAG_NZ != 0) ? src_tag_nz[4] : (|src_tag[4*8 +: 8]))) ||
		(!sf_lo[5] && !sf_lo[4] && sf_lo[3] && ((USE_SRC_TAG_NZ != 0) ? src_tag_nz[3] : (|src_tag[3*8 +: 8])));
	reg f_s2_tag_nz_c;
	always @(*) begin
		f_s2_tag_nz_c = 1'b0;
		for (k = 6; k < NSRC; k = k + 1)
			if (sf_lo[k])
				f_s2_tag_nz_c = (USE_SRC_TAG_NZ != 0) ? src_tag_nz[k] : (|src_tag[k*8 +: 8]);
	end
	(* max_fanout = 8 *)
`endif
	wire        f_other_tag_nz_c =
		bus_fault  ? (|f_mc_info_c[15:8]) :
		f_host_v_c ? f_host_tag_nz_c :
`ifdef SYNTH_KINTEX_ULTRASCALE
		(f_s0_tag_nz_c || (!f_s0_v_c && f_s2_tag_nz_c));
`else
		f_s0_v_c   ? (|f_s0_info_c[15:8]) : (f_s2_v_c && (|f_s2_info_c[15:8]));
`endif
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			f_win_v_r           <= 1'b0;
			f_win_nz_r          <= 1'b0;
			f_s1_tag_nz_ku_r    <= 1'b0;
			f_other_tag_nz_ku_r <= 1'b0;
			f_win_is_s0_r       <= 1'b0;
			f_win_s1_ovr_r      <= 1'b0;
			f_win_is_mc_mmu_r   <= 1'b0;
			f_win_is_s0_fw_r    <= 1'b0;
			f_wdt_only_r        <= 1'b0;
			f_locked_only_r     <= 1'b0;
			f_win_use_s1_r      <= 1'b0;
			f_s1_info_ku_r      <= 32'd0;
			f_other_info_ku_r   <= 32'd0;
			f_s1_addr_ku_r      <= 32'd0;
			f_other_addr_ku_r   <= 32'd0;
			f_s1_addr_hi_ku_r   <= 32'd0;
			f_other_addr_hi_ku_r<= 32'd0;
			f_win_bus_fault_r   <= 1'b0;
			f_win_act_sess_nz_r <= 1'b0;
			f_win_mc_sess_id_r  <= 16'd0;
			f_win_act_sess_id_r <= 16'd0;
		end else begin
			f_win_v_r           <= f_win_v_c;
			f_win_nz_r          <= f_win_nz_c;
			f_s1_tag_nz_ku_r    <= f_s1_tag_nz_c;
			f_other_tag_nz_ku_r <= f_other_tag_nz_c;
			f_win_is_s0_r       <= !bus_fault && !f_host_v_c && f_s0_v_c;
			f_win_s1_ovr_r      <= !bus_fault && !f_host_v_c && !f_s0_v_c && f_s1_v_c && (f_s1_info_c[7:4] == 4'd0);
			f_win_is_mc_mmu_r   <= bus_fault && mmu_flt_b[0];
			f_win_is_s0_fw_r    <= !bus_fault && !f_host_v_c && f_s0_v_c && seq_fault_is_fw;
			f_wdt_only_r        <= wdt_fire && !bus_fault && !kick_bad && !kick_absent && !locked_bad;
			f_locked_only_r     <= locked_bad && !bus_fault && !kick_bad && !kick_absent && !f_s0_v_c && !f_s1_v_c && !f_s2_v_c;
			f_win_use_s1_r      <= !bus_fault && !f_host_v_c && !f_s0_v_c && f_s1_v_c;
			f_s1_info_ku_r      <= f_s1_info_c;
			f_other_info_ku_r   <= f_other_info_c;
			f_s1_addr_ku_r      <= {f_s1_addr_hi_c, f_s1_addr_lo_c};
			f_other_addr_ku_r   <= f_other_addr_c;
			f_s1_addr_hi_ku_r   <= f_s1_addr_hi32_c;
			f_other_addr_hi_ku_r<= f_other_addr_hi_c;
			f_win_bus_fault_r   <= bus_fault;
			f_win_act_sess_nz_r <= |active_sess_id;
			f_win_mc_sess_id_r  <= f_mc_sess_id_c;
			f_win_act_sess_id_r <= active_sess_id;
		end
	end

	wire n_info_nz_c = f_win_nz_r;
	wire f_win_addr_ovr = fw_fault_addr_ovr_v && (f_win_is_s0_r || f_win_s1_ovr_r);
	wire [31:0] f_win_info_post_w = f_win_use_s1_r ? f_s1_info_ku_r : f_other_info_ku_r;
	always @(*) begin
		any          = f_win_v_r;
		n_info[15:0] = f_win_info_post_w[15:0];
		n_info[23:16]= f_win_is_s0_r ? (f_win_info_post_w[23:16] | {fw_fault_syndrome[3:0], 4'd0}) : f_win_info_post_w[23:16];
		n_info[31:24]= f_win_is_s0_r ? (f_win_info_post_w[31:24] | fw_fault_syndrome[11:4]) : f_win_info_post_w[31:24];
		n_addr       = f_win_addr_ovr ? fw_fault_addr_ovr[31:0]  : (f_win_use_s1_r ? f_s1_addr_ku_r : f_other_addr_ku_r);
		n_addr_hi    = f_win_addr_ovr ? fw_fault_addr_ovr[63:32] : (f_win_use_s1_r ? f_s1_addr_hi_ku_r : f_other_addr_hi_ku_r);
	end
`else
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
`ifdef SYNTH_ASIC
			f_mc_v_r <= 14'd0;
			f_host_v_r <= 14'd0;
			f_s0_v_r <= 14'd0;
			f_s1_v_r <= 14'd0;
			f_s2_v_r <= 14'd0;
`else
			f_mc_v_r <= 8'd0;
			f_host_v_r <= 8'd0;
			f_s0_v_r <= 8'd0;
			f_s1_v_r <= 8'd0;
			f_s2_v_r <= 8'd0;
`endif
			f_wdt_only_r <= 1'b0;
			f_locked_only_r <= 1'b0;
			f_mc_is_mmu_r <= 1'b0;
			f_mc_nz_r <= 1'b0;
			f_s0_nz_r <= 1'b0;
			f_s1_nz_r <= 1'b0;
			f_s2_nz_r <= 1'b0;
			f_mc_tag_nz_r <= 1'b0;
			f_host_tag_nz_r <= 1'b0;
			f_s0_tag_nz_r <= 1'b0;
			f_s1_tag_nz_r <= 1'b0;
			f_s2_tag_nz_r <= 1'b0;
			f_mc_info_r <= 32'd0;
			f_mc_addr_r <= 32'd0;
			f_mc_addr_hi_r <= 32'd0;
			f_mc_sess_id_r <= 16'd0;
			f_other_sess_id_r <= 16'd0;
			f_host_kind_r <= 4'd0;
			f_host_tag_r <= 8'd0;
			f_s0_info_r <= 32'd0;
			f_s1_info_r <= 32'd0;
			f_s2_info_r <= 32'd0;
			f_s0_addr_r <= 32'd0;
			f_s1_addr_r <= 32'd0;
			f_s2_addr_r <= 32'd0;
			f_s0_addr_hi32_r <= 32'd0;
			f_s1_addr_hi32_r <= 32'd0;
			f_s2_addr_hi32_r <= 32'd0;
			f_s0_fw_r <= 1'b0;
		end else begin
`ifdef SYNTH_ASIC
			f_mc_v_r <= {14{bus_fault}};
`else
			f_mc_v_r <= {8{bus_fault}};
`endif
			f_mc_info_r <= f_mc_info_c;
			f_mc_nz_r <= f_mc_nz_c;
			f_mc_tag_nz_r <= |f_mc_info_c[15:8];
			f_mc_addr_r <= bus_fault_addr_ext[31:0];
			f_mc_addr_hi_r <= bus_fault_addr_ext[63:32];
			f_mc_is_mmu_r <= mmu_flt_b[0];
			f_mc_sess_id_r <= f_mc_sess_id_c;
			f_other_sess_id_r <= active_sess_id;

`ifdef SYNTH_ASIC
			f_host_v_r <= {14{kick_bad || kick_absent || locked_bad || wdt_fire}};
`else
			f_host_v_r <= {8{kick_bad || kick_absent || locked_bad || wdt_fire}};
`endif
			f_wdt_only_r <= wdt_fire && !bus_fault && !kick_bad && !kick_absent && !locked_bad;
			f_locked_only_r <= locked_bad && !bus_fault && !kick_bad && !kick_absent;
			f_host_kind_r <= kick_absent ? GHCI_FAULT_KIND_KICK_ABSENT :
				kick_bad ? GHCI_FAULT_KIND_INVALID_OP :
				locked_bad ? GHCI_FAULT_KIND_LOCKED_REG : GHCI_FAULT_KIND_WATCHDOG;
			f_host_tag_r <= f_host_tag_c;
			f_host_tag_nz_r <= |f_host_tag_c;

`ifdef SYNTH_ASIC
			f_s0_v_r <= {14{f_s0_v_c}};
`else
			f_s0_v_r <= {8{f_s0_v_c}};
`endif
			f_s0_info_r <= f_s0_info_c;
			f_s0_nz_r <= f_s0_nz_c;
			f_s0_tag_nz_r <= |f_s0_info_c[15:8];
			f_s0_addr_r <= {f_s0_addr_hi_c, f_s0_addr_lo_c};
			f_s0_addr_hi32_r <= f_s0_addr_hi32_c;
			f_s0_fw_r <= seq_fault_is_fw;

`ifdef SYNTH_ASIC
			f_s1_v_r <= {14{f_s1_v_c}};
`else
			f_s1_v_r <= {8{f_s1_v_c}};
`endif
			f_s1_info_r <= f_s1_info_c;
			f_s1_nz_r <= f_s1_nz_c;
			f_s1_tag_nz_r <= |f_s1_info_c[15:8];
			f_s1_addr_r <= {f_s1_addr_hi_c, f_s1_addr_lo_c};
			f_s1_addr_hi32_r <= f_s1_addr_hi32_c;

`ifdef SYNTH_ASIC
			f_s2_v_r <= {14{f_s2_v_c}};
`else
			f_s2_v_r <= {8{f_s2_v_c}};
`endif
			f_s2_info_r <= f_s2_info_c;
			f_s2_nz_r <= f_s2_nz_c;
			f_s2_tag_nz_r <= |f_s2_info_c[15:8];
			f_s2_addr_r <= {f_s2_addr_hi_c, f_s2_addr_lo_c};
			f_s2_addr_hi32_r <= f_s2_addr_hi32_c;
		end
	end

	wire [31:0] f_host_info_w = {12'd0, 4'd0, f_host_tag_r, GHCI_FAULT_UNIT_CP, f_host_kind_r};
`ifdef SYNTH_ASIC
	wire n_info_nz_c = f_mc_v_r[9] ? f_mc_nz_r :
		(f_host_v_r[9] || (f_s0_v_r[9] ? f_s0_nz_r : (f_s1_v_r[9] ? f_s1_nz_r : f_s2_nz_r)));

	always @(*) begin
		any = f_mc_v_r[8] || f_host_v_r[8] || f_s0_v_r[8] || f_s1_v_r[8] || f_s2_v_r[8];
`else
	wire n_info_nz_c = f_mc_v_r[0] ? f_mc_nz_r :
		(f_host_v_r[0] || (f_s0_v_r[0] ? f_s0_nz_r : (f_s1_v_r[0] ? f_s1_nz_r : f_s2_nz_r)));

	always @(*) begin
		any = f_mc_v_r[0] || f_host_v_r[0] || f_s0_v_r[0] || f_s1_v_r[0] || f_s2_v_r[0];
`endif
		n_info[7:0] =
			f_mc_v_r[0]   ? f_mc_info_r[7:0] :
			f_host_v_r[0] ? f_host_info_w[7:0] :
			f_s0_v_r[0]   ? f_s0_info_r[7:0] :
			f_s1_v_r[0]   ? f_s1_info_r[7:0] : f_s2_info_r[7:0];
		n_info[15:8] =
			f_mc_v_r[1]   ? f_mc_info_r[15:8] :
			f_host_v_r[1] ? f_host_info_w[15:8] :
			f_s0_v_r[1]   ? f_s0_info_r[15:8] :
			f_s1_v_r[1]   ? f_s1_info_r[15:8] : f_s2_info_r[15:8];
		n_info[23:16] =
			f_mc_v_r[2]   ? f_mc_info_r[23:16] :
			f_host_v_r[2] ? f_host_info_w[23:16] :
			f_s0_v_r[2]   ? (f_s0_info_r[23:16] | {fw_fault_syndrome[3:0], 4'd0}) :
			f_s1_v_r[2]   ? f_s1_info_r[23:16] : f_s2_info_r[23:16];
		n_info[31:24] =
			f_mc_v_r[3]   ? f_mc_info_r[31:24] :
			f_host_v_r[3] ? f_host_info_w[31:24] :
			f_s0_v_r[3]   ? (f_s0_info_r[31:24] | fw_fault_syndrome[11:4]) :
			f_s1_v_r[3]   ? f_s1_info_r[31:24] : f_s2_info_r[31:24];
		n_addr[7:0] =
			f_mc_v_r[4]   ? f_mc_addr_r[7:0] :
			f_host_v_r[4] ? 8'd0 :
			f_s0_v_r[4]   ? (fw_fault_addr_ovr_v ? fw_fault_addr_ovr[7:0] : f_s0_addr_r[7:0]) :
			f_s1_v_r[4]   ? ((fw_fault_addr_ovr_v && (f_s1_info_r[7:4] == 4'd0)) ? fw_fault_addr_ovr[7:0] : f_s1_addr_r[7:0]) : f_s2_addr_r[7:0];
		n_addr[15:8] =
			f_mc_v_r[5]   ? f_mc_addr_r[15:8] :
			f_host_v_r[5] ? 8'd0 :
			f_s0_v_r[5]   ? (fw_fault_addr_ovr_v ? fw_fault_addr_ovr[15:8] : f_s0_addr_r[15:8]) :
			f_s1_v_r[5]   ? ((fw_fault_addr_ovr_v && (f_s1_info_r[7:4] == 4'd0)) ? fw_fault_addr_ovr[15:8] : f_s1_addr_r[15:8]) : f_s2_addr_r[15:8];
		n_addr[23:16] =
			f_mc_v_r[6]   ? f_mc_addr_r[23:16] :
			f_host_v_r[6] ? 8'd0 :
			f_s0_v_r[6]   ? (fw_fault_addr_ovr_v ? fw_fault_addr_ovr[23:16] : f_s0_addr_r[23:16]) :
			f_s1_v_r[6]   ? ((fw_fault_addr_ovr_v && (f_s1_info_r[7:4] == 4'd0)) ? fw_fault_addr_ovr[23:16] : f_s1_addr_r[23:16]) : f_s2_addr_r[23:16];
		n_addr[31:24] =
			f_mc_v_r[7]   ? f_mc_addr_r[31:24] :
			f_host_v_r[7] ? 8'd0 :
			f_s0_v_r[7]   ? (fw_fault_addr_ovr_v ? fw_fault_addr_ovr[31:24] : f_s0_addr_r[31:24]) :
			f_s1_v_r[7]   ? ((fw_fault_addr_ovr_v && (f_s1_info_r[7:4] == 4'd0)) ? fw_fault_addr_ovr[31:24] : f_s1_addr_r[31:24]) : f_s2_addr_r[31:24];
		n_addr_hi[7:0] =
			f_mc_v_r[4]   ? f_mc_addr_hi_r[7:0] :
			f_host_v_r[4] ? 8'd0 :
			f_s0_v_r[4]   ? (fw_fault_addr_ovr_v ? fw_fault_addr_ovr[39:32] : f_s0_addr_hi32_r[7:0]) :
			f_s1_v_r[4]   ? ((fw_fault_addr_ovr_v && (f_s1_info_r[7:4] == 4'd0)) ? fw_fault_addr_ovr[39:32] : f_s1_addr_hi32_r[7:0]) : f_s2_addr_hi32_r[7:0];
		n_addr_hi[15:8] =
			f_mc_v_r[5]   ? f_mc_addr_hi_r[15:8] :
			f_host_v_r[5] ? 8'd0 :
			f_s0_v_r[5]   ? (fw_fault_addr_ovr_v ? fw_fault_addr_ovr[47:40] : f_s0_addr_hi32_r[15:8]) :
			f_s1_v_r[5]   ? ((fw_fault_addr_ovr_v && (f_s1_info_r[7:4] == 4'd0)) ? fw_fault_addr_ovr[47:40] : f_s1_addr_hi32_r[15:8]) : f_s2_addr_hi32_r[15:8];
		n_addr_hi[23:16] =
			f_mc_v_r[6]   ? f_mc_addr_hi_r[23:16] :
			f_host_v_r[6] ? 8'd0 :
			f_s0_v_r[6]   ? (fw_fault_addr_ovr_v ? fw_fault_addr_ovr[55:48] : f_s0_addr_hi32_r[23:16]) :
			f_s1_v_r[6]   ? ((fw_fault_addr_ovr_v && (f_s1_info_r[7:4] == 4'd0)) ? fw_fault_addr_ovr[55:48] : f_s1_addr_hi32_r[23:16]) : f_s2_addr_hi32_r[23:16];
		n_addr_hi[31:24] =
			f_mc_v_r[7]   ? f_mc_addr_hi_r[31:24] :
			f_host_v_r[7] ? 8'd0 :
			f_s0_v_r[7]   ? (fw_fault_addr_ovr_v ? fw_fault_addr_ovr[63:56] : f_s0_addr_hi32_r[31:24]) :
			f_s1_v_r[7]   ? ((fw_fault_addr_ovr_v && (f_s1_info_r[7:4] == 4'd0)) ? fw_fault_addr_ovr[63:56] : f_s1_addr_hi32_r[31:24]) : f_s2_addr_hi32_r[31:24];
	end
`endif

`ifdef SYNTH_ASIC
	reg [2:0] fault_info_nz_rep;
	wire fault_info_nz_r = fault_info_nz_rep[0];
	wire fault_info_uncleared = fault_info_nz_rep[0];
`else
	reg fault_info_nz_r;
	wire fault_info_uncleared = fault_info_nz_r;
`endif
	reg axi_stuck_set_r;
	wire axi_stuck_fault_w = axi_stuck_set_r && !axi_stuck;
	wire is_locked_fault;
	wire take_fault = any && (can_fault_r[0] || is_locked_fault);
	wire take_fault_st = any && can_fault_r[1];
	wire [7:0] win_tag = n_info[15:8];
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire win_tag_nz_c = f_win_use_s1_r ? f_s1_tag_nz_ku_r : f_other_tag_nz_ku_r;
	wire [15:0] n_fault_sess = f_win_bus_fault_r ? f_win_mc_sess_id_r :
		f_win_act_sess_nz_r ? (win_tag_nz_c ? f_win_act_sess_id_r : 16'd0) :
		{8'd0, win_tag};
	wire is_session_fault = ((HAS_PROT != 0) || (HAS_HW_WALKER != 0)) && (win_tag_nz_c || (|n_fault_sess));
	assign is_locked_fault = f_locked_only_r;
`else
	wire win_tag_nz_c =
		f_mc_v_r[1]   ? f_mc_tag_nz_r :
		f_host_v_r[1] ? f_host_tag_nz_r :
		f_s0_v_r[1]   ? f_s0_tag_nz_r :
		f_s1_v_r[1]   ? f_s1_tag_nz_r : (f_s2_v_r[1] && f_s2_tag_nz_r);
	wire [15:0] n_fault_sess =
		f_mc_v_r[1] ? f_mc_sess_id_r :
		(win_tag_nz_c ? ((|f_other_sess_id_r) ? f_other_sess_id_r : {8'd0, win_tag}) : 16'd0);
	wire is_session_fault = ((HAS_PROT != 0) || (HAS_HW_WALKER != 0)) && (win_tag_nz_c || (|n_fault_sess));
	assign is_locked_fault = f_locked_only_r && f_host_v_r[0] &&
		!f_mc_v_r[0] && !f_s0_v_r[0] && !f_s1_v_r[0] && !f_s2_v_r[0];
`endif
	wire is_nonfatal_fault = is_session_fault || is_locked_fault;
	wire suppress_mmio_fault = fault_log_en && is_session_fault;
	wire suppress_sess_abort_fault = sess_abort && is_session_fault;
	wire take_fault_info = any && (can_fault_r[2] || is_locked_fault) && !fault_info_uncleared && !suppress_mmio_fault && !suppress_sess_abort_fault;
	wire take_fault_addr = any && (can_fault_r[3] || is_locked_fault) && !fault_info_uncleared && !suppress_mmio_fault && !suppress_sess_abort_fault;
	assign ev_fault = (take_fault && !suppress_mmio_fault && !suppress_sess_abort_fault) || fault_log_irq_pulse || axi_stuck_fault_w;
	assign ev_wdt = f_wdt_only_r && take_fault;
	assign ev_halted = st == S_HALTING && ctrl_halt && halt_ok && !(take_fault && !is_nonfatal_fault) &&
		!wr_reset;
	reg fault_session_clear_r;
	reg [7:0] fault_session_tag_r;
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			fault_session_clear_r <= 1'b0;
			fault_session_tag_r <= 8'd0;
			cli_fault_info <= 32'd0;
			cli_fault_sess <= 32'd0;
			cli_fault_addr <= 64'd0;
		end else begin
			fault_session_clear_r <= can_fault_r[0] && is_session_fault;
			fault_session_tag_r <= win_tag;
`ifdef SYNTH_KINTEX_ULTRASCALE
			if (take_fault && is_session_fault && !sess_abort && !f_win_is_s0_fw_r && !f_win_is_mc_mmu_r && (!cli_fault_sess[0] || cli_fault_clr)) begin
`else
			if (take_fault && is_session_fault && !sess_abort && !(f_s0_v_r[0] && f_s0_fw_r) && !(f_mc_v_r[0] && f_mc_is_mmu_r) && (!cli_fault_sess[0] || cli_fault_clr)) begin
`endif
				cli_fault_info <= {n_info[31:16], 8'd0, n_info[7:4], n_info[3:0]};
				cli_fault_sess <= {n_fault_sess, 15'd0, 1'b1};
				cli_fault_addr <= {n_addr_hi, n_addr};
			end else if (cli_fault_clr) begin
				cli_fault_sess[0] <= 1'b0;
			end
		end
	end
	assign fault_session_clear = fault_session_clear_r;
	assign fault_session_tag = fault_session_tag_r;

	wire idle_for_stuck = mc_idle && ((st != S_RS_WAIT) || (l2_idle && !disp_reset_busy));
`ifdef SYNTH_ASIC
	reg [3:0] wdt_run_rep, wdt_step_rep;
	wire wdt_run_r = wdt_run_rep[0];
	wire wdt_step_r = wdt_step_rep[0];
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			wdt_run_rep <= 4'd0;
			wdt_step_rep <= 4'd0;
		end else begin
			wdt_run_rep <= {4{ctrl_wdt_en && cmd_active && !faulted && !sess_abort && !wdt_fire_r}};
			wdt_step_rep <= {4{ctrl_wdt_en && cmd_active && !faulted && !wdt_hold && !cp_is_wait_fence && !mc_bus_stall && !sess_abort && !wdt_fire_r}};
		end
	end

	reg [3:0] mc_idle_stuck_rep, stuck_hit_rep;
	wire mc_idle_stuck_r = mc_idle_stuck_rep[0];
	wire stuck_hit_r = stuck_hit_rep[0];
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			mc_idle_stuck_rep <= 4'hF;
			stuck_hit_rep <= 4'd0;
		end else begin
			mc_idle_stuck_rep <= {4{idle_for_stuck}};
			stuck_hit_rep <= {4{!fn_cmp_lt32(stuck_count[33:2], wdt_cycles)}};
		end
	end

	wire wr_wdt = hcr_we && (hcr_widx == I_WDT) && (st == S_IDLE || st == S_RUN);
`else
	reg wdt_run_r, wdt_step_r;
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			wdt_run_r <= 1'b0;
			wdt_step_r <= 1'b0;
		end else begin
			wdt_run_r <= ctrl_wdt_en && cmd_active && !faulted && !sess_abort && !wdt_fire_r;
			wdt_step_r <= ctrl_wdt_en && cmd_active && !faulted && !wdt_hold && !cp_is_wait_fence && !mc_bus_stall && !sess_abort && !wdt_fire_r;
		end
	end

	reg mc_idle_stuck_r;
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int)
			mc_idle_stuck_r <= 1'b1;
		else
			mc_idle_stuck_r <= idle_for_stuck;
	end

	wire wr_wdt = hcr_we && (hcr_widx == I_WDT) && (st == S_IDLE || st == S_RUN);
	reg stuck_hit_r;
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int)
			stuck_hit_r <= 1'b0;
		else
`ifdef SYNTH_KINTEX_ULTRASCALE
			stuck_hit_r <= stuck_ge_ku;
`else
			stuck_hit_r <= !fn_cmp_lt32(stuck_count[33:2], wdt_cycles);
`endif
	end
`endif
	wire stuck_en = halt_int && !mc_idle_stuck_r && !stuck_hit_r;
	wire wdt_cnt_clr = !wdt_run_r;
	wire wdt_cnt_en = wdt_step_r;

`ifdef SYNTH_KINTEX7
	wire [5:0] tf_buf;
	LUT1 #(.INIT(2'h2)) u_tf0 (.I0(take_fault_info), .O(tf_buf[0]));
	LUT1 #(.INIT(2'h2)) u_tf1 (.I0(take_fault_info), .O(tf_buf[1]));
	LUT1 #(.INIT(2'h2)) u_tf2 (.I0(take_fault_info), .O(tf_buf[2]));
	LUT1 #(.INIT(2'h2)) u_tf3 (.I0(take_fault_info), .O(tf_buf[3]));
	LUT1 #(.INIT(2'h2)) u_tf4 (.I0(take_fault_addr), .O(tf_buf[4]));
	LUT1 #(.INIT(2'h2)) u_tf5 (.I0(take_fault_addr), .O(tf_buf[5]));

	wire [5:0] fault_rst_b;
	wire rs_pulse_c = (st == S_RS_PULSE);
	LUT1 #(.INIT(2'h2)) u_frst0 (.I0(rs_pulse_c), .O(fault_rst_b[0]));
	LUT1 #(.INIT(2'h2)) u_frst1 (.I0(rs_pulse_c), .O(fault_rst_b[1]));
	LUT1 #(.INIT(2'h2)) u_frst2 (.I0(rs_pulse_c), .O(fault_rst_b[2]));
	LUT1 #(.INIT(2'h2)) u_frst3 (.I0(rs_pulse_c), .O(fault_rst_b[3]));
	LUT1 #(.INIT(2'h2)) u_frst4 (.I0(rs_pulse_c), .O(fault_rst_b[4]));
	LUT1 #(.INIT(2'h2)) u_frst5 (.I0(rs_pulse_c), .O(fault_rst_b[5]));

	wire [1:0] wdt_cnt_rst_b;
	LUT1 #(.INIT(2'h2)) u_wcr0 (.I0(wdt_cnt_clr), .O(wdt_cnt_rst_b[0]));
	LUT1 #(.INIT(2'h2)) u_wcr1 (.I0(wdt_cnt_clr), .O(wdt_cnt_rst_b[1]));

	wire [1:0] stuck_cnt_rst_b;
	LUT2 #(.INIT(4'hB)) u_scr0 (.I0(mc_idle_stuck_r), .I1(halt_int), .O(stuck_cnt_rst_b[0]));
	LUT2 #(.INIT(4'hB)) u_scr1 (.I0(mc_idle_stuck_r), .I1(halt_int), .O(stuck_cnt_rst_b[1]));

	wire [1:0] wr_fi_b;
	LUT1 #(.INIT(2'h2)) u_wfi0 (.I0(wr_fault_info), .O(wr_fi_b[0]));
	LUT1 #(.INIT(2'h2)) u_wfi1 (.I0(wr_fault_info), .O(wr_fi_b[1]));

	wire [1:0] wr_wdt_b;
	LUT1 #(.INIT(2'h2)) u_ww0 (.I0(wr_wdt), .O(wr_wdt_b[0]));
	LUT1 #(.INIT(2'h2)) u_ww1 (.I0(wr_wdt), .O(wr_wdt_b[1]));


	wire [1:0] stuck_en_b;
	LUT1 #(.INIT(2'h2)) u_stuck0 (.I0(stuck_en), .O(stuck_en_b[0]));
	LUT1 #(.INIT(2'h2)) u_stuck1 (.I0(stuck_en), .O(stuck_en_b[1]));

	wire [1:0] wdt_cnt_en_b;
	LUT1 #(.INIT(2'h2)) u_wce0 (.I0(wdt_cnt_en), .O(wdt_cnt_en_b[0]));
	LUT1 #(.INIT(2'h2)) u_wce1 (.I0(wdt_cnt_en), .O(wdt_cnt_en_b[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [5:0] tf_buf;
	assign tf_buf[0] = take_fault_info;
	assign tf_buf[1] = take_fault_info;
	assign tf_buf[2] = take_fault_info;
	assign tf_buf[3] = take_fault_info;
	assign tf_buf[4] = take_fault_addr;
	assign tf_buf[5] = take_fault_addr;

	wire [5:0] fault_rst_b;
	wire rs_pulse_c = (st == S_RS_PULSE);
	assign fault_rst_b[0] = rs_pulse_c;
	assign fault_rst_b[1] = rs_pulse_c;
	assign fault_rst_b[2] = rs_pulse_c;
	assign fault_rst_b[3] = rs_pulse_c;
	assign fault_rst_b[4] = rs_pulse_c;
	assign fault_rst_b[5] = rs_pulse_c;

	wire [1:0] wdt_cnt_rst_b;
	assign wdt_cnt_rst_b[0] = wdt_cnt_clr;
	assign wdt_cnt_rst_b[1] = wdt_cnt_clr;

	wire [1:0] stuck_cnt_rst_b;
	assign stuck_cnt_rst_b[0] = |(((4'hB) >> ({halt_int, mc_idle_stuck_r})) & 1'b1);
	assign stuck_cnt_rst_b[1] = |(((4'hB) >> ({halt_int, mc_idle_stuck_r})) & 1'b1);

	wire [1:0] wr_fi_b;
	assign wr_fi_b[0] = wr_fault_info;
	assign wr_fi_b[1] = wr_fault_info;

	wire [1:0] wr_wdt_b;
	assign wr_wdt_b[0] = wr_wdt;
	assign wr_wdt_b[1] = wr_wdt;


	wire [1:0] stuck_en_b;
	assign stuck_en_b[0] = stuck_en;
	assign stuck_en_b[1] = stuck_en;

	wire [1:0] wdt_cnt_en_b;
	assign wdt_cnt_en_b[0] = wdt_cnt_en;
	assign wdt_cnt_en_b[1] = wdt_cnt_en;
`elsif SYNTH_ASIC
	wire [16:0] tf_buf = {
		any && can_fault_r[19] && !fault_info_nz_rep[2] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && can_fault_r[18] && !fault_info_nz_rep[2] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && can_fault_r[17] && !fault_info_nz_rep[2] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && can_fault_r[16] && !fault_info_nz_rep[2] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && can_fault_r[15] && !fault_info_nz_rep[2] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && can_fault_r[14] && !fault_info_nz_rep[2] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && can_fault_r[13] && !fault_info_nz_rep[1] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && can_fault_r[12] && !fault_info_nz_rep[1] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && (can_fault_r[11] || is_locked_fault) && !fault_info_nz_rep[1] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && (can_fault_r[10] || is_locked_fault) && !fault_info_nz_rep[1] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && (can_fault_r[9]  || is_locked_fault) && !fault_info_nz_rep[1] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && (can_fault_r[8]  || is_locked_fault) && !fault_info_nz_rep[1] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && (can_fault_r[7]  || is_locked_fault) && !fault_info_nz_rep[0] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && (can_fault_r[6]  || is_locked_fault) && !fault_info_nz_rep[0] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && (can_fault_r[5]  || is_locked_fault) && !fault_info_nz_rep[0] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		any && (can_fault_r[4]  || is_locked_fault) && !fault_info_nz_rep[0] && !suppress_mmio_fault && !suppress_sess_abort_fault,
		take_fault_info
	};
	wire [12:0] fault_rst_b = st_mcf_rep[20:8];
	wire [3:0] wdt_cnt_rst_b = ~wdt_run_rep;
	wire [3:0] stuck_cnt_rst_b = {
		!halt_r[5] || mc_idle_stuck_rep[3],
		!halt_r[4] || mc_idle_stuck_rep[2],
		!halt_r[3] || mc_idle_stuck_rep[1],
		!halt_r[0] || mc_idle_stuck_rep[0]
	};
	wire [3:0] wr_fi_b = {
		wr_fault_info && (|hcr_wmask[31:24]),
		wr_fault_info && (|hcr_wmask[23:16]),
		wr_fault_info && (|hcr_wmask[15:8]),
		wr_fault_info && (|hcr_wmask[7:0])
	};
	wire [3:0] wr_wdt_b = {
		wr_wdt && (|hcr_wmask[31:24]),
		wr_wdt && (|hcr_wmask[23:16]),
		wr_wdt && (|hcr_wmask[15:8]),
		wr_wdt && (|hcr_wmask[7:0])
	};
	wire [3:0] stuck_en_b = {
		halt_r[5] && !mc_idle_stuck_rep[3] && !stuck_hit_rep[3],
		halt_r[4] && !mc_idle_stuck_rep[2] && !stuck_hit_rep[2],
		halt_r[3] && !mc_idle_stuck_rep[1] && !stuck_hit_rep[1],
		halt_r[0] && !mc_idle_stuck_rep[0] && !stuck_hit_rep[0]
	};
	wire [3:0] wdt_cnt_en_b = wdt_step_rep;
	wire unused_wdt_stuck = &{1'b0, stuck_en, wdt_cnt_clr, wdt_cnt_en};
`else
	wire [5:0] tf_buf = {{2{take_fault_addr}}, {4{take_fault_info}}};
	wire [5:0] fault_rst_b = {6{(st == S_RS_PULSE)}};
	wire [1:0] wdt_cnt_rst_b = {2{wdt_cnt_clr}};
	wire [1:0] stuck_cnt_rst_b = {2{!halt_int || mc_idle_stuck_r}};
	wire [1:0] wr_fi_b = {2{wr_fault_info}};
	wire [1:0] wr_wdt_b = {2{wr_wdt}};
	wire [1:0] stuck_en_b = {2{stuck_en}};
	wire [1:0] wdt_cnt_en_b = {2{wdt_cnt_en}};
	wire unused_k7_ctl = &{1'b0, k[0]};
`endif
	wire wr_fi_clr_all = wr_fault_info && !(|(fault_info & ~(hcr_wdata & hcr_wmask)));

	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			fault_info  <= 32'd0;
			fault_session <= 16'd0;
`ifdef SYNTH_ASIC
			fault_info_nz_rep <= 3'd0;
`else
			fault_info_nz_r <= 1'b0;
`endif
			fault_addr  <= 32'd0;
			fault_addr_hi <= 32'd0;
			wdt_count   <= 32'd0;
			stuck_count <= 34'd0;
		end else begin
			if (fault_rst_b[0]) fault_session <= 16'd0;
			else if (tf_buf[0]) fault_session <= n_fault_sess;
			else if (wr_fi_clr_all) fault_session <= 16'd0;
`ifdef SYNTH_ASIC
			if (fault_rst_b[0])
				fault_info_nz_rep <= 3'd0;
			else if (tf_buf[0])
				fault_info_nz_rep <= {3{n_info_nz_c}};
			else if (wr_fault_info)
				fault_info_nz_rep <= {3{|(fault_info & ~(hcr_wdata & hcr_wmask))}};

			if (fault_rst_b[1]) fault_info[3:0] <= 4'd0;
			else if (tf_buf[1]) fault_info[3:0] <= n_info[3:0];
			else if (wr_fi_b[0]) fault_info[3:0] <= fault_info[3:0] & ~(hcr_wdata[3:0] & hcr_wmask[3:0]);

			if (fault_rst_b[1]) fault_info[7:4] <= 4'd0;
			else if (tf_buf[2]) fault_info[7:4] <= n_info[7:4];
			else if (wr_fi_b[0]) fault_info[7:4] <= fault_info[7:4] & ~(hcr_wdata[7:4] & hcr_wmask[7:4]);

			if (fault_rst_b[2]) fault_info[11:8] <= 4'd0;
			else if (tf_buf[3]) fault_info[11:8] <= 4'd0;
			else if (wr_fi_b[1]) fault_info[11:8] <= fault_info[11:8] & ~(hcr_wdata[11:8] & hcr_wmask[11:8]);

			if (fault_rst_b[2]) fault_info[15:12] <= 4'd0;
			else if (tf_buf[4]) fault_info[15:12] <= 4'd0;
			else if (wr_fi_b[1]) fault_info[15:12] <= fault_info[15:12] & ~(hcr_wdata[15:12] & hcr_wmask[15:12]);

			if (fault_rst_b[3]) fault_info[19:16] <= 4'd0;
			else if (tf_buf[5]) fault_info[19:16] <= n_info[19:16];
			else if (wr_fi_b[2]) fault_info[19:16] <= fault_info[19:16] & ~(hcr_wdata[19:16] & hcr_wmask[19:16]);

			if (fault_rst_b[3]) fault_info[23:20] <= 4'd0;
			else if (tf_buf[6]) fault_info[23:20] <= n_info[23:20];
			else if (wr_fi_b[2]) fault_info[23:20] <= fault_info[23:20] & ~(hcr_wdata[23:20] & hcr_wmask[23:20]);

			if (fault_rst_b[4]) fault_info[27:24] <= 4'd0;
			else if (tf_buf[7]) fault_info[27:24] <= n_info[27:24];
			else if (wr_fi_b[3]) fault_info[27:24] <= fault_info[27:24] & ~(hcr_wdata[27:24] & hcr_wmask[27:24]);

			if (fault_rst_b[4]) fault_info[31:28] <= 4'd0;
			else if (tf_buf[8]) fault_info[31:28] <= n_info[31:28];
			else if (wr_fi_b[3]) fault_info[31:28] <= fault_info[31:28] & ~(hcr_wdata[31:28] & hcr_wmask[31:28]);

			if (fault_rst_b[5] || wr_fi_clr_all) fault_addr[7:0] <= 8'd0;
			else if (tf_buf[9]) fault_addr[7:0] <= n_addr[7:0];

			if (fault_rst_b[6] || wr_fi_clr_all) fault_addr[15:8] <= 8'd0;
			else if (tf_buf[10]) fault_addr[15:8] <= n_addr[15:8];

			if (fault_rst_b[7] || wr_fi_clr_all) fault_addr[23:16] <= 8'd0;
			else if (tf_buf[11]) fault_addr[23:16] <= n_addr[23:16];

			if (fault_rst_b[8] || wr_fi_clr_all) fault_addr[31:24] <= 8'd0;
			else if (tf_buf[12]) fault_addr[31:24] <= n_addr[31:24];

			if (fault_rst_b[9] || wr_fi_clr_all) fault_addr_hi[7:0] <= 8'd0;
			else if (tf_buf[13]) fault_addr_hi[7:0] <= n_addr_hi[7:0];

			if (fault_rst_b[10] || wr_fi_clr_all) fault_addr_hi[15:8] <= 8'd0;
			else if (tf_buf[14]) fault_addr_hi[15:8] <= n_addr_hi[15:8];

			if (fault_rst_b[11] || wr_fi_clr_all) fault_addr_hi[23:16] <= 8'd0;
			else if (tf_buf[15]) fault_addr_hi[23:16] <= n_addr_hi[23:16];

			if (fault_rst_b[12] || wr_fi_clr_all) fault_addr_hi[31:24] <= 8'd0;
			else if (tf_buf[16]) fault_addr_hi[31:24] <= n_addr_hi[31:24];

			if (wdt_cnt_rst_b[0]) wdt_count[7:0] <= 8'd0;
			else if (wdt_cnt_en_b[0]) wdt_count[7:0] <= wdt_count_n[7:0];

			if (wdt_cnt_rst_b[1]) wdt_count[15:8] <= 8'd0;
			else if (wdt_cnt_en_b[1]) wdt_count[15:8] <= wdt_count_n[15:8];

			if (wdt_cnt_rst_b[2]) wdt_count[23:16] <= 8'd0;
			else if (wdt_cnt_en_b[2]) wdt_count[23:16] <= wdt_count_n[23:16];

			if (wdt_cnt_rst_b[3]) wdt_count[31:24] <= 8'd0;
			else if (wdt_cnt_en_b[3]) wdt_count[31:24] <= wdt_count_n[31:24];

			if (stuck_cnt_rst_b[0]) stuck_count[8:0] <= 9'd0;
			else if (stuck_en_b[0]) stuck_count[8:0] <= stuck_count_n[8:0];

			if (stuck_cnt_rst_b[1]) stuck_count[16:9] <= 8'd0;
			else if (stuck_en_b[1]) stuck_count[16:9] <= stuck_count_n[16:9];

			if (stuck_cnt_rst_b[2]) stuck_count[25:17] <= 9'd0;
			else if (stuck_en_b[2]) stuck_count[25:17] <= stuck_count_n[25:17];

			if (stuck_cnt_rst_b[3]) stuck_count[33:26] <= 8'd0;
			else if (stuck_en_b[3]) stuck_count[33:26] <= stuck_count_n[33:26];
`else
			if (fault_rst_b[0])
				fault_info_nz_r <= 1'b0;
			else if (tf_buf[0])
				fault_info_nz_r <= n_info_nz_c;
			else if (wr_fi_b[0])
				fault_info_nz_r <= |(fault_info & ~(hcr_wdata & hcr_wmask));

			if (fault_rst_b[0]) fault_info[7:0] <= 8'd0;
			else if (tf_buf[0]) fault_info[7:0] <= n_info[7:0];
			else if (wr_fi_b[0]) fault_info[7:0] <= fault_info[7:0] & ~(hcr_wdata[7:0] & hcr_wmask[7:0]);

			if (fault_rst_b[1]) fault_info[15:8] <= 8'd0;
			else if (tf_buf[1]) fault_info[15:8] <= 8'd0;
			else if (wr_fi_b[0]) fault_info[15:8] <= fault_info[15:8] & ~(hcr_wdata[15:8] & hcr_wmask[15:8]);

			if (fault_rst_b[2]) fault_info[23:16] <= 8'd0;
			else if (tf_buf[2]) fault_info[23:16] <= n_info[23:16];
			else if (wr_fi_b[1]) fault_info[23:16] <= fault_info[23:16] & ~(hcr_wdata[23:16] & hcr_wmask[23:16]);

			if (fault_rst_b[3]) fault_info[31:24] <= 8'd0;
			else if (tf_buf[3]) fault_info[31:24] <= n_info[31:24];
			else if (wr_fi_b[1]) fault_info[31:24] <= fault_info[31:24] & ~(hcr_wdata[31:24] & hcr_wmask[31:24]);

			if (fault_rst_b[4] || wr_fi_clr_all) fault_addr[15:0] <= 16'd0;
			else if (tf_buf[4]) fault_addr[15:0] <= n_addr[15:0];

			if (fault_rst_b[5] || wr_fi_clr_all) fault_addr[31:16] <= 16'd0;
			else if (tf_buf[5]) fault_addr[31:16] <= n_addr[31:16];

			if (fault_rst_b[5] || wr_fi_clr_all) fault_addr_hi <= 32'd0;
			else if (tf_buf[5]) fault_addr_hi <= n_addr_hi;

			if (wdt_cnt_rst_b[0]) wdt_count[15:0] <= 16'd0;
			else if (wdt_cnt_en_b[0]) wdt_count[15:0] <= wdt_count_n[15:0];

			if (wdt_cnt_rst_b[1]) wdt_count[31:16] <= 16'd0;
			else if (wdt_cnt_en_b[1]) wdt_count[31:16] <= wdt_count_n[31:16];

			if (stuck_cnt_rst_b[0]) stuck_count[16:0] <= 17'd0;
			else if (stuck_en_b[0]) stuck_count[16:0] <= stuck_count_n[16:0];

			if (stuck_cnt_rst_b[1]) stuck_count[33:17] <= 17'd0;
			else if (stuck_en_b[1]) stuck_count[33:17] <= stuck_count_n[33:17];
`endif
		end
	end

	wire ctl_halt_done  = (lc_halting_rep[1] && ctrl_halt && mc_idle) && !ring_seq_busy_w;
	wire rs_wait_done   = mc_idle && l2_idle && !disp_reset_busy;
	wire rs_rep_done    = !replay_busy && l2_idle;
	wire rs_rep_busy    = replay_busy || !l2_idle;

`ifdef SYNTH_ASIC
	wire fault_abort_c = (take_fault_st && !is_nonfatal_fault) || axi_stuck_fault_w;
	wire st_not_flt_c  = !fault_abort_c;
	wire st_go_c       = st_not_flt_c && !ctl_halt_done;
	wire st_go_b_c     = !(any && can_fault_r[20] && !is_nonfatal_fault) && !axi_stuck_fault_w &&
		!(lc_halting_rep[0] && ctrl_halt && mc_idle && !ring_seq_busy_w);
	wire st_idle_c     = (st == S_IDLE);
	wire st_run_c      = (st == S_RUN);
	wire st_halted_c   = (st == S_HALTED);
	wire st_rswait_c   = (st == S_RS_WAIT);
	wire st_rspulse_c  = (st == S_RS_PULSE);
	wire st_rsrep_c    = (st == S_RS_REPLAY);
	wire st_faulted_c  = (st == S_FAULTED);

	wire lc_halting_c  = lc_halting_rep[2];
	wire any_mcf0      = f_mc_v_r[11] || f_host_v_r[11] || f_s0_v_r[11] || f_s1_v_r[11] || f_s2_v_r[11];
	wire any_mcf1      = f_mc_v_r[12] || f_host_v_r[12] || f_s0_v_r[12] || f_s1_v_r[12] || f_s2_v_r[12];
	wire any_mcf2      = f_mc_v_r[13] || f_host_v_r[13] || f_s0_v_r[13] || f_s1_v_r[13] || f_s2_v_r[13];
	wire mcf_not_flt0  = !(any_mcf0 && can_fault_r[21] && !is_nonfatal_fault) && !axi_stuck_fault_w;
	wire mcf_not_flt1  = !(any_mcf1 && can_fault_r[22] && !is_nonfatal_fault) && !axi_stuck_fault_w;
	wire mcf_not_flt2  = !(any_mcf2 && can_fault_r[23] && !is_nonfatal_fault) && !axi_stuck_fault_w;
	wire mcf_bit0_c    = mcf_not_flt0 && !(lc_halting_rep[0] && ctrl_halt && mc_idle && !ring_seq_busy_w) && !lc_halting_rep[0] && st_rswait_c && rs_wait_done;
	wire mcf_bit1_c    = mcf_not_flt1 && !(lc_halting_rep[1] && ctrl_halt && mc_idle && !ring_seq_busy_w) && !lc_halting_rep[1] && st_rswait_c && rs_wait_done;
	wire mcf_bit2_c    = mcf_not_flt2 && !(lc_halting_rep[2] && ctrl_halt && mc_idle && !ring_seq_busy_w) && !lc_halting_rep[2] && st_rswait_c && rs_wait_done;
	wire crst_n_nr     = !mcf_bit2_c;
	wire [21:0] mcf_rep_nr = {{6{mcf_bit2_c}}, {8{mcf_bit1_c}}, {8{mcf_bit0_c}}};

	wire st_is_run_nr = st_go_c && !ctrl_halt && (
		(st_run_c && (ctrl_run || busy_in[0])) ||
		((lc_halting_c || st_idle_c || st_halted_c) && ctrl_run)
	);
	wire lc_halting_nr = st_go_b_c && (lc_halting_rep[3] ? ctrl_halt : ((st_idle_c || st_run_c) && ctrl_halt));
	wire lc_abort_nr = fault_abort_c || (st_go_b_c && !lc_halting_rep[3] && (
		(st_rswait_c && (rs_wait_done || lc_abort_r)) ||
		st_rspulse_c ||
		(st_rsrep_c && rs_rep_busy) ||
		(st_faulted_c && lc_abort_r)
	));
	wire open_bit_c = !(any && can_fault_r[20] && !is_nonfatal_fault) && ((lc_halting_rep[0] && ctrl_halt && mc_idle && !ring_seq_busy_w) || (
		lc_halting_rep[3] ? (!ctrl_halt && !ctrl_run) :
		((st_idle_c && !ctrl_halt && !ctrl_run) ||
		 (st_run_c && !ctrl_halt && !ctrl_run && !busy_in[0]) ||
		 (st_halted_c && (ctrl_halt || !ctrl_run)) ||
		 (st_rsrep_c && rs_rep_done))
	));
	wire [3:0] open_nr = {4{open_bit_c}};
	wire can_fault_bit_lo_c = st_not_flt_c && (ctl_halt_done ? can_fault_r[0] : (
		lc_halting_c ? (!ctrl_halt ? can_fault_r[0] : 1'b1) :
		((st_idle_c || st_halted_c) ? ((ctrl_halt || ctrl_run) ? can_fault_r[0] : 1'b1) :
		 (st_run_c ? ((ctrl_halt || (!ctrl_run && !busy_in[0])) ? can_fault_r[0] : 1'b1) :
		  (st_rsrep_c && rs_rep_done)))
	));
	wire can_fault_bit_mid_c = st_not_flt_c && (ctl_halt_done ? can_fault_r[8] : (
		lc_halting_rep[3] ? (!ctrl_halt ? can_fault_r[8] : 1'b1) :
		((st_idle_c || st_halted_c) ? ((ctrl_halt || ctrl_run) ? can_fault_r[8] : 1'b1) :
		 (st_run_c ? ((ctrl_halt || (!ctrl_run && !busy_in[0])) ? can_fault_r[8] : 1'b1) :
		  (st_rsrep_c && rs_rep_done)))
	));
	wire can_fault_bit_hi_c = st_not_flt_c && (ctl_halt_done ? can_fault_r[16] : (
		lc_halting_rep[0] ? (!ctrl_halt ? can_fault_r[16] : 1'b1) :
		((st_idle_c || st_halted_c) ? ((ctrl_halt || ctrl_run) ? can_fault_r[16] : 1'b1) :
		 (st_run_c ? ((ctrl_halt || (!ctrl_run && !busy_in[0])) ? can_fault_r[16] : 1'b1) :
		  (st_rsrep_c && rs_rep_done)))
	));
	wire [23:0] can_fault_nr = {{8{can_fault_bit_hi_c}}, {8{can_fault_bit_mid_c}}, {8{can_fault_bit_lo_c}}};
	wire halt_bit_c = fault_abort_c || ctl_halt_done || (
		lc_halting_c ? ctrl_halt :
		((st_idle_c || st_run_c || st_halted_c) ? ctrl_halt :
		 (st_rsrep_c ? rs_rep_busy : 1'b1))
	);
	wire [5:0] halt_nr = {6{halt_bit_c}};

	wire to_run_noh_c = st_not_flt_c && !ctrl_halt && (
		(lc_halting_c && ctrl_run) ||
		(!lc_halting_c && ((st_idle_c && ctrl_run) || (st_run_c && (ctrl_run || busy_in[0])) || (st_halted_c && ctrl_run)))
	);
	wire to_halting_noh_c = st_not_flt_c && (lc_halting_c ? (ctrl_halt && (st == S_HALTING)) : ((st_idle_c || st_run_c) && ctrl_halt));
	wire to_halted_noh_c  = st_not_flt_c && !lc_halting_c && st_halted_c && ctrl_halt;
	wire to_faulted_noh_c = fault_abort_c || (st_not_flt_c && !lc_halting_c && st_faulted_c);
	wire to_rswait_noh_c  = st_not_flt_c && !lc_halting_c && st_rswait_c && !rs_wait_done;
	wire st_is_rswait_nr  = !ctl_halt_done && to_rswait_noh_c;
	wire to_rspulse_noh_c = st_not_flt_c && !lc_halting_c && st_rswait_c && rs_wait_done;
	wire to_rsrep_noh_c   = st_not_flt_c && !lc_halting_c && (st_rspulse_c || (st_rsrep_c && rs_rep_busy));
	wire [2:0] st_pre_halt_c =
		({3{to_run_noh_c}}     & S_RUN) |
		({3{to_halting_noh_c}} & S_HALTING) |
		({3{to_halted_noh_c}}  & S_HALTED) |
		({3{to_faulted_noh_c}} & S_FAULTED) |
		({3{to_rswait_noh_c}}  & S_RS_WAIT) |
		({3{to_rspulse_noh_c}} & S_RS_PULSE) |
		({3{to_rsrep_noh_c}}   & S_RS_REPLAY);
	wire [2:0] st_nr = (ctl_halt_done && st_not_flt_c) ? S_HALTED : st_pre_halt_c;
	wire st_nr_is_rs_c = st_not_flt_c && !ctl_halt_done && !lc_halting_c &&
		(st_rswait_c || st_rspulse_c || (st_rsrep_c && rs_rep_busy));
`else
	reg [2:0] st_nr;
	reg lc_halting_nr, lc_abort_nr, st_is_run_nr, st_is_rswait_nr;
	reg [3:0] open_nr, can_fault_nr, mcf_rep_nr;
	reg [2:0] halt_nr;
	reg crst_n_nr;
	always @(*) begin
		st_nr           = st;
		lc_halting_nr   = lc_halting_r;
		lc_abort_nr     = lc_abort_r;
		open_nr         = open_r;
		can_fault_nr    = can_fault_r;
		halt_nr         = halt_r;
		st_is_run_nr    = st_is_run_r;
		st_is_rswait_nr = 1'b0;
		mcf_rep_nr      = 4'd0;
		crst_n_nr       = 1'b1;
		if ((take_fault_st && !is_nonfatal_fault) || axi_stuck_fault_w) begin
			st_nr         = S_FAULTED;
			lc_halting_nr = 1'b0;
			lc_abort_nr   = 1'b1;
			open_nr       = 4'b0000;
			can_fault_nr  = 4'b0000;
			halt_nr       = 3'b111;
			st_is_run_nr  = 1'b0;
		end else if (ctl_halt_done) begin
			st_nr         = S_HALTED;
			lc_halting_nr = 1'b0;
			lc_abort_nr   = 1'b0;
			open_nr       = 4'b1111;
			halt_nr       = 3'b111;
			st_is_run_nr  = 1'b0;
		end else if (lc_halting_r) begin
			if (!ctrl_halt) begin
				st_nr         = ctrl_run ? S_RUN : S_IDLE;
				lc_halting_nr = 1'b0;
				lc_abort_nr   = 1'b0;
				open_nr       = {4{!ctrl_run}};
				halt_nr       = 3'b000;
				st_is_run_nr  = ctrl_run;
			end else begin
				open_nr       = 4'b0000;
				can_fault_nr  = 4'b1111;
				halt_nr       = 3'b111;
				st_is_run_nr  = 1'b0;
			end
		end else begin
			case (st)
			S_IDLE:
				if (ctrl_halt) begin
					st_nr         = S_HALTING;
					lc_halting_nr = 1'b1;
					lc_abort_nr   = 1'b0;
					open_nr       = 4'b0000;
					halt_nr       = 3'b111;
					st_is_run_nr  = 1'b0;
				end else if (ctrl_run) begin
					st_nr         = S_RUN;
					lc_halting_nr = 1'b0;
					lc_abort_nr   = 1'b0;
					open_nr       = 4'b0000;
					halt_nr       = 3'b000;
					st_is_run_nr  = 1'b1;
				end else begin
					open_nr       = 4'b1111;
					can_fault_nr  = 4'b1111;
					halt_nr       = 3'b000;
					st_is_run_nr  = 1'b0;
				end
			S_RUN:
				if (ctrl_halt) begin
					st_nr         = S_HALTING;
					lc_halting_nr = 1'b1;
					lc_abort_nr   = 1'b0;
					open_nr       = 4'b0000;
					halt_nr       = 3'b111;
					st_is_run_nr  = 1'b0;
				end else if (!ctrl_run && !busy_in[0]) begin
					st_nr         = S_IDLE;
					lc_halting_nr = 1'b0;
					lc_abort_nr   = 1'b0;
					open_nr       = 4'b1111;
					halt_nr       = 3'b000;
					st_is_run_nr  = 1'b0;
				end else begin
					open_nr       = 4'b0000;
					can_fault_nr  = 4'b1111;
					halt_nr       = 3'b000;
					st_is_run_nr  = 1'b1;
				end
			S_HALTED:
				if (!ctrl_halt) begin
					st_nr         = ctrl_run ? S_RUN : S_IDLE;
					lc_halting_nr = 1'b0;
					lc_abort_nr   = 1'b0;
					open_nr       = {4{!ctrl_run}};
					halt_nr       = 3'b000;
					st_is_run_nr  = ctrl_run;
				end else begin
					open_nr       = 4'b1111;
					can_fault_nr  = 4'b1111;
					halt_nr       = 3'b111;
					st_is_run_nr  = 1'b0;
				end
			S_RS_WAIT: begin
				open_nr         = 4'b0000;
				can_fault_nr    = 4'b0000;
				halt_nr         = 3'b111;
				st_is_run_nr    = 1'b0;
				st_is_rswait_nr = !rs_wait_done;
				if (rs_wait_done) begin
					st_nr         = S_RS_PULSE;
					lc_halting_nr = 1'b0;
					lc_abort_nr   = 1'b1;
					mcf_rep_nr    = 4'hF;
					crst_n_nr     = 1'b0;
				end
			end
			S_RS_PULSE: begin
				open_nr       = 4'b0000;
				can_fault_nr  = 4'b0000;
				halt_nr       = 3'b111;
				st_is_run_nr  = 1'b0;
				st_nr         = S_RS_REPLAY;
				lc_halting_nr = 1'b0;
				lc_abort_nr   = 1'b1;
			end
			S_RS_REPLAY: begin
				if (rs_rep_done) begin
					st_nr         = S_IDLE;
					lc_halting_nr = 1'b0;
					lc_abort_nr   = 1'b0;
					open_nr       = 4'b1111;
					can_fault_nr  = 4'b1111;
					halt_nr       = 3'b000;
					st_is_run_nr  = 1'b0;
				end else begin
					open_nr       = 4'b0000;
					can_fault_nr  = 4'b0000;
					halt_nr       = 3'b111;
					st_is_run_nr  = 1'b0;
				end
			end
			default: begin
				open_nr       = 4'b0000;
				can_fault_nr  = 4'b0000;
				halt_nr       = 3'b111;
				st_is_run_nr  = 1'b0;
			end
			endcase
		end
	end
`endif

	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			st <= S_IDLE;
`ifdef SYNTH_ASIC
			lc_halting_rep <= 4'd0;
			lc_abort_rep <= 2'd0;
			can_fault_r <= 24'hFFFFFF;
			st_mcf_rep <= 22'd0;
			halt_r <= 6'd0;
			st_resetting_rep <= 7'd0;
`else
			lc_halting_r <= 1'b0;
			lc_abort_r <= 1'b0;
			can_fault_r <= 4'b1111;
			st_mcf_rep <= 4'd0;
			halt_r <= 3'b000;
`endif
			lc_halted_r  <= 1'b0;
			open_r <= 4'b1111;
			st_is_run_r <= 1'b0;
			st_crst_n_r <= 1'b1;
			st_is_rswait_r <= 1'b0;
			wdt_cycles <= WDT_RESET;
			ap_base <= APERTURE_BASE_INIT;
			ap_limit <= APERTURE_LIMIT_INIT;
		end else begin
			/* Registers. */
`ifdef SYNTH_ASIC
			if (wr_wdt_b[0]) wdt_cycles[7:0]   <= (wdt_cycles[7:0]   & ~hcr_wmask[7:0])   | (hcr_wdata[7:0]   & hcr_wmask[7:0]);
			if (wr_wdt_b[1]) wdt_cycles[15:8]  <= (wdt_cycles[15:8]  & ~hcr_wmask[15:8])  | (hcr_wdata[15:8]  & hcr_wmask[15:8]);
			if (wr_wdt_b[2]) wdt_cycles[23:16] <= (wdt_cycles[23:16] & ~hcr_wmask[23:16]) | (hcr_wdata[23:16] & hcr_wmask[23:16]);
			if (wr_wdt_b[3]) wdt_cycles[31:24] <= (wdt_cycles[31:24] & ~hcr_wmask[31:24]) | (hcr_wdata[31:24] & hcr_wmask[31:24]);
`else
			if (wr_wdt_b[0]) wdt_cycles[15:0] <= (wdt_cycles[15:0] & ~hcr_wmask[15:0]) | (hcr_wdata[15:0] & hcr_wmask[15:0]);
			if (wr_wdt_b[1]) wdt_cycles[31:16] <= (wdt_cycles[31:16] & ~hcr_wmask[31:16]) | (hcr_wdata[31:16] & hcr_wmask[31:16]);
`endif

			/* The state (wr_reset_go sits at the final 2:1 mux). */
			st           <= wr_reset_go_b[0] ? S_RS_WAIT : st_nr;
`ifdef SYNTH_ASIC
			lc_halting_rep    <= wr_reset_go_b[0] ? 4'd0    : {4{lc_halting_nr}};
			lc_abort_rep      <= wr_reset_go_b[0] ? 2'b11   : {2{lc_abort_nr}};
			can_fault_r[7:0]  <= wr_reset_go_b[2] ? 8'd0    : can_fault_nr[7:0];
			can_fault_r[15:8] <= wr_reset_go_b[3] ? 8'd0    : can_fault_nr[15:8];
			can_fault_r[23:16]<= wr_reset_go_b[6] ? 8'd0    : can_fault_nr[23:16];
			st_mcf_rep[7:0]   <= wr_reset_go_b[4] ? 8'd0    : mcf_rep_nr[7:0];
			st_mcf_rep[15:8]  <= wr_reset_go_b[5] ? 8'd0    : mcf_rep_nr[15:8];
			st_mcf_rep[21:16] <= wr_reset_go_b[6] ? 6'd0    : mcf_rep_nr[21:16];
			halt_r            <= wr_reset_go_b[1] ? 6'h3F   : halt_nr;
			st_resetting_rep  <= wr_reset_go_b[1] ? 7'h7F   : {7{st_nr_is_rs_c}};
`else
			lc_halting_r <= wr_reset_go ? 1'b0      : lc_halting_nr;
			lc_abort_r   <= wr_reset_go ? 1'b1      : lc_abort_nr;
			can_fault_r  <= wr_reset_go ? 4'b0000   : can_fault_nr;
			st_mcf_rep   <= wr_reset_go ? 4'd0      : mcf_rep_nr;
			halt_r       <= wr_reset_go ? 3'b111    : halt_nr;
`endif
			open_r       <= wr_reset_go_b[0] ? 4'b0000   : open_nr;
			st_is_run_r  <= wr_reset_go_b[0] ? 1'b0      : st_is_run_nr;
			st_crst_n_r  <= wr_reset_go_b[0] ? 1'b1      : crst_n_nr;
			st_is_rswait_r <= wr_reset_go_b[0] ? 1'b1    : st_is_rswait_nr;
			begin : g_halted_next
				reg ctl_no_flt_w;
				reg halt_stay_w;
				reg halt_early_w;
				reg halt_c0_n;
				reg halt_c1_n;
				reg s32_z_w;
				reg s10_z_w;
				ctl_no_flt_w = !(take_fault_st && !is_nonfatal_fault);
				halt_stay_w  = ctrl_halt && (st == S_HALTED);
				halt_early_w = lc_halting_rep[3] && ctrl_halt && mc_idle;
				halt_c0_n = !(ctl_no_flt_w && (halt_stay_w || (halt_early_w && !ring_busy)));
				s32_z_w   = !(seq_st[3] | seq_st[2]);
				s10_z_w   = !(seq_st[1] | seq_st[0]);
				halt_c1_n = !((ctl_no_flt_w && halt_early_w && !f_busy) && s32_z_w && s10_z_w);
				lc_halted_r <= !wr_reset_go_b[0] && !(halt_c0_n & halt_c1_n);
			end
		end
	end

	wire ctl_rs_pulse_clr = (st == S_RS_PULSE) && !(take_fault_st && !is_nonfatal_fault);
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			ctrl_run    <= 1'b0;
			ctrl_halt   <= 1'b0;
			ctrl_wdt_en <= 1'b0;
			irq_global  <= 1'b0;
		end else if (ctl_rs_pulse_clr) begin
			ctrl_run    <= 1'b0;
			ctrl_halt   <= 1'b0;
			ctrl_wdt_en <= 1'b0;
			irq_global  <= 1'b0;
		end else if (wr_ctrl && !resetting) begin
			if (hcr_wdata[GHCI_CTRL_RESET]) begin
				ctrl_run    <= 1'b0;
				ctrl_halt   <= 1'b0;
				ctrl_wdt_en <= 1'b0;
				irq_global  <= 1'b0;
			end else begin
				if (hcr_wmask[GHCI_CTRL_RUN])        ctrl_run    <= hcr_wdata[GHCI_CTRL_RUN];
				if (hcr_wmask[GHCI_CTRL_HALT])       ctrl_halt   <= hcr_wdata[GHCI_CTRL_HALT];
				if (hcr_wmask[GHCI_CTRL_WDT_EN])     ctrl_wdt_en <= hcr_wdata[GHCI_CTRL_WDT_EN];
				if (hcr_wmask[GHCI_CTRL_IRQ_GLOBAL]) irq_global  <= hcr_wdata[GHCI_CTRL_IRQ_GLOBAL];
			end
		end
	end

	wire axi_stuck_clr_w = (st == S_RS_PULSE) && !(wr_reset && !resetting) && !(take_fault_st && !is_nonfatal_fault);
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire axi_stuck_ge_w  = stuck_ge_ku;
	wire [31:0] submit_epoch_n;
	wire        submit_epoch_co_ku;
	am_add #(.W(32)) u_submit_epoch_inc (.a(submit_epoch), .b(32'd1), .ci(1'b0), .s(submit_epoch_n), .co(submit_epoch_co_ku));
	wire        unused_sub_co_ku = &{1'b0, submit_epoch_co_ku};
`else
	wire axi_stuck_ge_w  = fn_cmp_ge32(stuck_count[33:2], wdt_cycles);
	wire [31:0] submit_epoch_n = fn_inc32(submit_epoch);
`endif
	wire submit_inc = submit_pulse && !faulted;
	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			axi_stuck       <= 1'b0;
			axi_stuck_set_r <= 1'b0;
			submit_epoch    <= 32'd0;
			done_epoch      <= 32'd0;
			sess_abort_pending_r <= 1'b0;
			sess_abort      <= 1'b0;
		end else begin
			axi_stuck_set_r <= halt_int && !mc_idle_stuck_r && axi_stuck_ge_w;
			if (axi_stuck_clr_w)
				axi_stuck <= 1'b0;
			else if (axi_stuck_set_r)
				axi_stuck <= 1'b1;

			if (submit_inc)
				submit_epoch <= submit_epoch_n;

			if (st == S_RS_PULSE)
				sess_abort <= 1'b0;
			else if (take_fault && is_session_fault && !sess_abort)
				sess_abort <= 1'b1;
			else if (sess_abort && !units_busy && mc_idle)
				sess_abort <= 1'b0;

			if (take_fault_st && is_session_fault)
				sess_abort_pending_r <= 1'b1;
			else if ((st == S_RS_PULSE) || (!(|busy_in) && mc_idle && (seq_st == 4'd0) && !submit_inc))
				sess_abort_pending_r <= 1'b0;

`ifdef SYNTH_KINTEX_ULTRASCALE
			if ((st == S_RS_PULSE) ||
			    (!faulted && !(|busy_in) && mc_idle_stuck_r && (seq_st == 4'd0) && !submit_inc && !sess_abort_pending_r))
				done_epoch <= submit_epoch;
`else
			if ((st == S_RS_PULSE) ||
			    (!faulted && !(|busy_in) && mc_idle && (seq_st == 4'd0) && !submit_inc && !sess_abort_pending_r))
				done_epoch <= submit_epoch;
`endif
		end
	end
	assign disp_reset_wait = st_is_rswait_r;
	assign disp_reset_pulse = (st == S_RS_PULSE);
	assign cp_halted = (st == S_HALTED);
	assign cp_faulted = faulted;

	/* Reads. */
	wire [31:0] status = {16'd0, 1'b0, quiesce, axi_stuck, mem_ready, ring_empty,
		2'd0, mc_idle, 5'd0, faulted, st == S_HALTED, st_is_run_r && ctrl_run && !halt};

`ifdef SYNTH_KINTEX7
	wire [1:0] ctl_lo_ok, sel_ctrl, sel_finfo, sel_faddr, sel_faddh, sel_fsess, sel_wdt, sel_status;
	genvar g_cs;
	generate
		for (g_cs = 0; g_cs < 2; g_cs = g_cs + 1) begin : g_ctl_sel
			LUT4 #(.INIT(16'h0001)) u_clok (.I0(hcr_ridx[6]), .I1(hcr_ridx[7]), .I2(hcr_ridx[8]), .I3(hcr_ridx[9]), .O(ctl_lo_ok[g_cs]));
			LUT6 #(.INIT(64'h0000000000000001 << I_CTRL[5:0]))          u_sctrl (.I0(hcr_ridx[0]), .I1(hcr_ridx[1]), .I2(hcr_ridx[2]), .I3(hcr_ridx[3]), .I4(hcr_ridx[4]), .I5(hcr_ridx[5]), .O(sel_ctrl[g_cs]));
			LUT6 #(.INIT(64'h0000000000000001 << I_FAULT_INFO[5:0]))    u_sfinfo(.I0(hcr_ridx[0]), .I1(hcr_ridx[1]), .I2(hcr_ridx[2]), .I3(hcr_ridx[3]), .I4(hcr_ridx[4]), .I5(hcr_ridx[5]), .O(sel_finfo[g_cs]));
			LUT6 #(.INIT(64'h0000000000000001 << I_FAULT_ADDR[5:0]))    u_sfaddr(.I0(hcr_ridx[0]), .I1(hcr_ridx[1]), .I2(hcr_ridx[2]), .I3(hcr_ridx[3]), .I4(hcr_ridx[4]), .I5(hcr_ridx[5]), .O(sel_faddr[g_cs]));
			LUT6 #(.INIT(64'h0000000000000001 << I_FAULT_ADDR_HI[5:0])) u_sfaddh(.I0(hcr_ridx[0]), .I1(hcr_ridx[1]), .I2(hcr_ridx[2]), .I3(hcr_ridx[3]), .I4(hcr_ridx[4]), .I5(hcr_ridx[5]), .O(sel_faddh[g_cs]));
			LUT6 #(.INIT(64'h0000000000000001 << I_FAULT_SESSION[5:0])) u_sfsess(.I0(hcr_ridx[0]), .I1(hcr_ridx[1]), .I2(hcr_ridx[2]), .I3(hcr_ridx[3]), .I4(hcr_ridx[4]), .I5(hcr_ridx[5]), .O(sel_fsess[g_cs]));
			LUT6 #(.INIT(64'h0000000000000001 << I_WDT[5:0]))           u_swdt  (.I0(hcr_ridx[0]), .I1(hcr_ridx[1]), .I2(hcr_ridx[2]), .I3(hcr_ridx[3]), .I4(hcr_ridx[4]), .I5(hcr_ridx[5]), .O(sel_wdt[g_cs]));
			LUT6 #(.INIT(64'h0000000000000001 << I_STATUS[5:0]))        u_sstat (.I0(hcr_ridx[0]), .I1(hcr_ridx[1]), .I2(hcr_ridx[2]), .I3(hcr_ridx[3]), .I4(hcr_ridx[4]), .I5(hcr_ridx[5]), .O(sel_status[g_cs]));
		end
	endgenerate

	wire [31:0] ctrl_word = {25'd0, irq_global, ctrl_wdt_en, 1'b0, 1'b0, ctrl_halt, ctrl_run, resetting};
	wire [31:0] rd_p0 = {
		({16{sel_ctrl[1]}}  & ctrl_word[31:16])  | ({16{sel_finfo[1]}} & fault_info[31:16]) | ({16{sel_faddr[1]}} & fault_addr[31:16]),
		({16{sel_ctrl[0]}}  & ctrl_word[15:0])   | ({16{sel_finfo[0]}} & fault_info[15:0])  | ({16{sel_faddr[0]}} & fault_addr[15:0])
	};
	wire [31:0] rd_p1 = {
		({16{sel_faddh[1]}} & fault_addr_hi[31:16]) | ({16{sel_wdt[1]}} & wdt_cycles[31:16]),
		({16{sel_faddh[0]}} & fault_addr_hi[15:0])  | ({16{sel_wdt[0]}} & wdt_cycles[15:0])
	};
	wire [31:0] rd_p2 = {
		({16{sel_status[1]}} & status[31:16]) | ({16{sel_fsess[1]}} & 16'd0),
		({16{sel_status[0]}} & status[15:0])  | ({16{sel_fsess[0]}} & fault_session)
	};

	assign hcr_rdata = {
		ctl_lo_ok[1] ? (rd_p0[31:16] | rd_p1[31:16] | rd_p2[31:16]) : 16'd0,
		ctl_lo_ok[0] ? (rd_p0[15:0]  | rd_p1[15:0]  | rd_p2[15:0])  : 16'd0
	};
	wire [31:0] unused_ctl_rd_unused = 32'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [1:0] ctl_lo_ok, sel_ctrl, sel_finfo, sel_faddr, sel_faddh, sel_fsess, sel_wdt, sel_status;
	genvar g_cs;
	generate
		for (g_cs = 0; g_cs < 2; g_cs = g_cs + 1) begin : g_ctl_sel
			assign ctl_lo_ok[g_cs] = |(((16'h0001) >> ({hcr_ridx[9], hcr_ridx[8], hcr_ridx[7], hcr_ridx[6]})) & 1'b1);
			assign sel_ctrl[g_cs] = |(((64'h0000000000000001 << I_CTRL[5:0]) >> ({hcr_ridx[5], hcr_ridx[4], hcr_ridx[3], hcr_ridx[2], hcr_ridx[1], hcr_ridx[0]})) & 1'b1);
			assign sel_finfo[g_cs] = |(((64'h0000000000000001 << I_FAULT_INFO[5:0]) >> ({hcr_ridx[5], hcr_ridx[4], hcr_ridx[3], hcr_ridx[2], hcr_ridx[1], hcr_ridx[0]})) & 1'b1);
			assign sel_faddr[g_cs] = |(((64'h0000000000000001 << I_FAULT_ADDR[5:0]) >> ({hcr_ridx[5], hcr_ridx[4], hcr_ridx[3], hcr_ridx[2], hcr_ridx[1], hcr_ridx[0]})) & 1'b1);
			assign sel_faddh[g_cs] = |(((64'h0000000000000001 << I_FAULT_ADDR_HI[5:0]) >> ({hcr_ridx[5], hcr_ridx[4], hcr_ridx[3], hcr_ridx[2], hcr_ridx[1], hcr_ridx[0]})) & 1'b1);
			assign sel_fsess[g_cs] = |(((64'h0000000000000001 << I_FAULT_SESSION[5:0]) >> ({hcr_ridx[5], hcr_ridx[4], hcr_ridx[3], hcr_ridx[2], hcr_ridx[1], hcr_ridx[0]})) & 1'b1);
			assign sel_wdt[g_cs] = |(((64'h0000000000000001 << I_WDT[5:0]) >> ({hcr_ridx[5], hcr_ridx[4], hcr_ridx[3], hcr_ridx[2], hcr_ridx[1], hcr_ridx[0]})) & 1'b1);
			assign sel_status[g_cs] = |(((64'h0000000000000001 << I_STATUS[5:0]) >> ({hcr_ridx[5], hcr_ridx[4], hcr_ridx[3], hcr_ridx[2], hcr_ridx[1], hcr_ridx[0]})) & 1'b1);
		end
	endgenerate

	wire [31:0] ctrl_word = {25'd0, irq_global, ctrl_wdt_en, 1'b0, 1'b0, ctrl_halt, ctrl_run, resetting};
	wire [31:0] rd_p0 = {
		({16{sel_ctrl[1]}}  & ctrl_word[31:16])  | ({16{sel_finfo[1]}} & fault_info[31:16]) | ({16{sel_faddr[1]}} & fault_addr[31:16]),
		({16{sel_ctrl[0]}}  & ctrl_word[15:0])   | ({16{sel_finfo[0]}} & fault_info[15:0])  | ({16{sel_faddr[0]}} & fault_addr[15:0])
	};
	wire [31:0] rd_p1 = {
		({16{sel_faddh[1]}} & fault_addr_hi[31:16]) | ({16{sel_wdt[1]}} & wdt_cycles[31:16]),
		({16{sel_faddh[0]}} & fault_addr_hi[15:0])  | ({16{sel_wdt[0]}} & wdt_cycles[15:0])
	};
	wire [31:0] rd_p2 = {
		({16{sel_status[1]}} & status[31:16]) | ({16{sel_fsess[1]}} & 16'd0),
		({16{sel_status[0]}} & status[15:0])  | ({16{sel_fsess[0]}} & fault_session)
	};

	assign hcr_rdata = {
		ctl_lo_ok[1] ? (rd_p0[31:16] | rd_p1[31:16] | rd_p2[31:16]) : 16'd0,
		ctl_lo_ok[0] ? (rd_p0[15:0]  | rd_p1[15:0]  | rd_p2[15:0])  : 16'd0
	};
	wire [31:0] unused_ctl_rd_unused = 32'd0;
`elsif SYNTH_ASIC
	wire [9:0] ridx_s0 = (HAS_HCR_REP != 0) ? hcr_ridx_rep[9:0]   : hcr_ridx;
	wire [9:0] ridx_s1 = (HAS_HCR_REP != 0) ? hcr_ridx_rep[19:10] : hcr_ridx;
	wire [9:0] ridx_s2 = (HAS_HCR_REP != 0) ? hcr_ridx_rep[29:20] : hcr_ridx;
	wire [31:0] ctrl_word = {25'd0, irq_global, ctrl_wdt_en, 1'b0, 1'b0, ctrl_halt, ctrl_run, resetting};
	reg [10:0] rd_lo;
	reg [10:0] rd_mi;
	reg [9:0]  rd_hi;
	always @(*) begin
		case (ridx_s0)
		I_CTRL:          rd_lo = ctrl_word[10:0];
		I_FAULT_INFO:    rd_lo = fault_info[10:0];
		I_FAULT_ADDR:    rd_lo = fault_addr[10:0];
		I_FAULT_ADDR_HI: rd_lo = fault_addr_hi[10:0];
		I_FAULT_SESSION: rd_lo = fault_session[10:0];
		I_WDT:           rd_lo = wdt_cycles[10:0];
		I_STATUS:        rd_lo = status[10:0];
		default:         rd_lo = 11'd0;
		endcase
		case (ridx_s1)
		I_CTRL:          rd_mi = ctrl_word[21:11];
		I_FAULT_INFO:    rd_mi = fault_info[21:11];
		I_FAULT_ADDR:    rd_mi = fault_addr[21:11];
		I_FAULT_ADDR_HI: rd_mi = fault_addr_hi[21:11];
		I_FAULT_SESSION: rd_mi = {6'd0, fault_session[15:11]};
		I_WDT:           rd_mi = wdt_cycles[21:11];
		I_STATUS:        rd_mi = status[21:11];
		default:         rd_mi = 11'd0;
		endcase
		case (ridx_s2)
		I_CTRL:          rd_hi = ctrl_word[31:22];
		I_FAULT_INFO:    rd_hi = fault_info[31:22];
		I_FAULT_ADDR:    rd_hi = fault_addr[31:22];
		I_FAULT_ADDR_HI: rd_hi = fault_addr_hi[31:22];
		I_FAULT_SESSION: rd_hi = 10'd0;
		I_WDT:           rd_hi = wdt_cycles[31:22];
		I_STATUS:        rd_hi = status[31:22];
		default:         rd_hi = 10'd0;
		endcase
	end
	assign hcr_rdata = {rd_hi, rd_mi, rd_lo};
	wire unused_ctl_rd_unused = &{1'b0, hcr_ridx_rep};
`else
	reg [31:0] rd;

	always @(*) begin
		case (hcr_ridx)
		I_CTRL:          rd = {25'd0, irq_global, ctrl_wdt_en, 1'b0, 1'b0, ctrl_halt, ctrl_run, resetting};
		I_FAULT_INFO:    rd = fault_info;
		I_FAULT_ADDR:    rd = fault_addr;
		I_FAULT_ADDR_HI: rd = fault_addr_hi;
		I_FAULT_SESSION: rd = {16'd0, fault_session};
		I_WDT:           rd = wdt_cycles;
		default:         rd = 32'd0;
		endcase
	end

	assign hcr_rdata = (hcr_ridx == I_STATUS) ? status : rd;
`endif
	wire unused_co = &{1'b0, wdt_co, stuck_co, hcr_ridx[9:6]};
endmodule

`default_nettype wire
