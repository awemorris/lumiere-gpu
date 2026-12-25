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
	parameter C_SA = 7,
	parameter C_DC = 8'hFF,
	parameter C_SU = 8,
	parameter HAS_PROT = 0,
	parameter HAS_HW_WALKER = 0,
	parameter VA_BITS = 32,
	parameter HAS_HCR_REP = 0,
	parameter HAS_SF_REP = 0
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

	(* max_fanout = 16 *) reg [2:0] st;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] lc_halting_rep;
	wire lc_halting_r = lc_halting_rep[1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] lc_abort_rep;
	wire lc_abort_r = lc_abort_rep[0];
	assign lc_abort_o = lc_abort_rep[0];
	assign lc_abort_seq_o = lc_abort_rep[1];
	reg lc_halted_r;
	assign lc_halting_o = lc_halting_rep[0];
	assign lc_halted_o  = lc_halted_r;
	reg ctrl_run;
	(* max_fanout = 16 *) reg ctrl_halt;
	reg ctrl_wdt_en;
	reg irq_global;
	reg [31:0] wdt_cycles;
	reg wdt_cycles_nz_r;
	reg [31:0] ap_base;
	reg [31:0] ap_limit;
	(* max_fanout = 16 *) reg [31:0] fault_addr;
	reg [31:0] fault_addr_hi;
	(* max_fanout = 16 *) reg [31:0] fault_info;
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

	wire [31:0] wdt_count_n   = fn_inc32(wdt_count);
	wire [33:0] stuck_count_n = fn_inc34(stuck_count);
	wire wdt_co = 1'b0;
	wire stuck_co = 1'b0;
	reg axi_stuck;

	wire resetting = st[2] && (st[1] || st[0]);
	wire faulted = st == S_FAULTED;
	reg st_crst_n_r;
	wire rst_ctl_int = ~rst_n;
	assign core_rst_n = rst_n && st_crst_n_r;

	(* max_fanout = 16 *) reg [3:0] open_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] can_fault_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] halt_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [6:0] st_resetting_rep;
	(* DONT_TOUCH = "TRUE" *) reg st_is_run_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [21:0] st_mcf_rep;
	assign open = open_r[0];
	assign ctrl_irq_global = irq_global;
	wire halt_raw = st == S_HALTING || st == S_HALTED || faulted || resetting;
	assign run = st_is_run_r && ctrl_run && !sess_abort;
	wire halt_int = halt_r[0];
	assign halt = halt_r[1];
	assign quiesce = halt_r[2];
	assign mc_flush = st_mcf_rep[4];
	assign mc_flush_rep = st_mcf_rep[3:0];
	assign mc_flush_state_rep = st_mcf_rep[7:5];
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
	wire [6:0] wr_reset_go_b = {7{wr_reset}} & ~st_resetting_rep;
	wire wr_reset_go = wr_reset_go_b[0];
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

	reg wdt_fire_r;
	wire wdt_can_fire_c = ctrl_wdt_en && cmd_active && !wdt_hold && !cp_is_wait_fence &&
		!mc_bus_stall && !sess_abort && !wdt_fire_r && !f_wdt_only_r &&
		wdt_cycles_nz_r && (st != S_FAULTED);
	wire wdt_ge_c = !fn_cmp_lt32(wdt_count, wdt_cycles);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			wdt_fire_r <= 1'b0;
		else
			wdt_fire_r <= wdt_can_fire_c && wdt_ge_c;
	end
	wire wdt_fire = wdt_fire_r;

	/* The first fault of this cycle. */
	/* The MC's refusals of client 0 (the CP) are its own units' faults, except
	 * those of session protection (a firmware µop's fence or result). */
	wire mc_gpu = mc_fault && (mc_fault_client != 8'd0 || mc_fault_prot || mc_fault_mem) &&
		!(DC_CLIENT != 8'hFF && mc_fault_client == DC_CLIENT);
	wire [5:0] mmu_flt_b = {6{mmu_fault}};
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
			c_pre_su = ((C_ATOM != C_SA) && (client == C_ATOM[7:0])) ||
			           ((C_SA != C_DC) && (client == C_SA[7:0]));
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

	reg f_s0_v_c, f_s1_v_c, f_s2_v_c;
	reg [31:0] f_s0_info_c, f_s1_info_c, f_s2_info_c;
	reg [15:0] f_s0_addr_lo_c, f_s2_addr_lo_c;
	reg [15:0] f_s0_addr_hi_c, f_s2_addr_hi_c;
	reg [31:0] f_s0_addr_hi32_c, f_s2_addr_hi32_c;
	reg f_s0_nz_c, f_s1_nz_c, f_s2_nz_c;
	wire [NSRC-1:0] src_nz_w;
	genvar g_snz;
	generate
		for (g_snz = 0; g_snz < NSRC; g_snz = g_snz + 1) begin : g_src_nz
			assign src_nz_w[g_snz] = (|src_tag[g_snz*8 +: 8]) || (|SRC_BLOCK[g_snz*8 +: 4]) ||
				(|src_kind[g_snz*4 +: 4]) || (|src_stage[g_snz*4 +: 4]);
		end
	endgenerate
	wire [15:0] f_s1_addr_lo_c, f_s1_addr_hi_c;
	wire [31:0] f_s1_addr_hi32_c;
	assign f_s1_addr_lo_c[7:0]  = sf_alo0[3] ? src_addr[3*32 +: 8]     : sf_alo0[4] ? src_addr[4*32 +: 8]     : src_addr[5*32 +: 8];
	assign f_s1_addr_lo_c[15:8] = sf_alo1[3] ? src_addr[3*32+8 +: 8]   : sf_alo1[4] ? src_addr[4*32+8 +: 8]   : src_addr[5*32+8 +: 8];
	assign f_s1_addr_hi_c[7:0]  = sf_ahi0[3] ? src_addr[3*32+16 +: 8]  : sf_ahi0[4] ? src_addr[4*32+16 +: 8]  : src_addr[5*32+16 +: 8];
	assign f_s1_addr_hi_c[15:8] = sf_ahi1[3] ? src_addr[3*32+24 +: 8]  : sf_ahi1[4] ? src_addr[4*32+24 +: 8]  : src_addr[5*32+24 +: 8];
	assign f_s1_addr_hi32_c[15:0]  = sf_ahi0[3] ? src_addr_hi[3*32 +: 16]    : sf_ahi0[4] ? src_addr_hi[4*32 +: 16]    : src_addr_hi[5*32 +: 16];
	assign f_s1_addr_hi32_c[31:16] = sf_ahi1[3] ? src_addr_hi[3*32+16 +: 16] : sf_ahi1[4] ? src_addr_hi[4*32+16 +: 16] : src_addr_hi[5*32+16 +: 16];

	always @(*) begin
		f_s0_v_c = 1'b0;
		f_s0_info_c = 32'd0;
		f_s0_addr_lo_c = 16'd0;
		f_s0_addr_hi_c = 16'd0;
		f_s0_addr_hi32_c = 32'd0;
		f_s0_nz_c = 1'b0;
		for (k = 2; k >= 0; k = k - 1) begin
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
		end

		f_s1_v_c = 1'b0;
		f_s1_info_c = 32'd0;
		f_s1_nz_c = 1'b0;
		for (k = 5; k >= 3; k = k - 1) begin
			if (sf_lo0[k]) begin
				f_s1_v_c = 1'b1;
				f_s1_info_c[7:0] = {SRC_BLOCK[k * 8 +: 4], src_kind[k * 4 +: 4]};
				f_s1_nz_c = src_nz_w[k];
			end
			if (sf_lo1[k]) begin
				f_s1_info_c[15:8] = src_tag[k * 8 +: 8];
			end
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
		end
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [13:0] f_mc_v_r, f_host_v_r, f_s0_v_r, f_s1_v_r, f_s2_v_r;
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

	wire [3:0] f_mc_unit_mc_c  = mc_client_to_unit(mc_fault_client);
	wire [3:0] f_mc_unit_mmu_c = mc_client_to_unit(mmu_fault_client);
	wire [3:0] f_mc_unit_c     = mmu_flt_b[0] ? f_mc_unit_mmu_c : f_mc_unit_mc_c;
	wire f_mc_is_su_c          = !mmu_flt_b[0] && f_mc_unit_mc_c[1] && !f_mc_unit_mc_c[2] && !f_mc_unit_mc_c[0];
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
		((C_ATOM != C_SA) && (mmu_fault_client == C_ATOM[7:0])) ||
		((C_SA != C_DC) && (mmu_fault_client == C_SA[7:0]));
	wire mmu_cdc_c  = (DC_CLIENT != 8'hFF) && (mmu_fault_client == DC_CLIENT[7:0]);
	wire mmu_unit_nz_c = !mmu_c0_c && (mmu_c1_c || (!mmu_ccpu_c && (mmu_cup_c || !mmu_cdc_c)));
	wire f_mc_nz_c = mmu_flt_b[0] ?
		((|mmu_fault_kind) || mmu_unit_nz_c || (|mmu_fault_session)) : 1'b1;
	wire unused_bus_client_w = &{1'b0, bus_fault_client, f_mc_unit_mmu_c};
	wire [7:0] f_host_tag_c = (kick_bad || kick_absent || locked_bad) ? 8'd0 : wdt_tag;
	wire [15:0] f_mc_sess_id_c = mmu_flt_b[0] ?
		((|mmu_fault_sess_id) ? mmu_fault_sess_id : {12'd0, mmu_fault_session}) :
		((|mc_fault_sess_id) ? mc_fault_sess_id : {8'd0, mc_fault_tag});

	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			f_mc_v_r <= 14'd0;
			f_host_v_r <= 14'd0;
			f_s0_v_r <= 14'd0;
			f_s1_v_r <= 14'd0;
			f_s2_v_r <= 14'd0;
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
			f_mc_v_r <= {14{bus_fault}};
			f_mc_info_r <= f_mc_info_c;
			f_mc_nz_r <= f_mc_nz_c;
			f_mc_tag_nz_r <= |f_mc_info_c[15:8];
			f_mc_addr_r <= bus_fault_addr_ext[31:0];
			f_mc_addr_hi_r <= bus_fault_addr_ext[63:32];
			f_mc_is_mmu_r <= mmu_flt_b[0];
			f_mc_sess_id_r <= f_mc_sess_id_c;
			f_other_sess_id_r <= active_sess_id;

			f_host_v_r <= {14{kick_bad || kick_absent || locked_bad || wdt_fire}};
			f_wdt_only_r <= wdt_fire && !bus_fault && !kick_bad && !kick_absent && !locked_bad;
			f_locked_only_r <= locked_bad && !bus_fault && !kick_bad && !kick_absent;
			f_host_kind_r <= kick_absent ? GHCI_FAULT_KIND_KICK_ABSENT :
				kick_bad ? GHCI_FAULT_KIND_INVALID_OP :
				locked_bad ? GHCI_FAULT_KIND_LOCKED_REG : GHCI_FAULT_KIND_WATCHDOG;
			f_host_tag_r <= f_host_tag_c;
			f_host_tag_nz_r <= |f_host_tag_c;

			f_s0_v_r <= {14{f_s0_v_c}};
			f_s0_info_r <= f_s0_info_c;
			f_s0_nz_r <= f_s0_nz_c;
			f_s0_tag_nz_r <= |f_s0_info_c[15:8];
			f_s0_addr_r <= {f_s0_addr_hi_c, f_s0_addr_lo_c};
			f_s0_addr_hi32_r <= f_s0_addr_hi32_c;
			f_s0_fw_r <= seq_fault_is_fw;

			f_s1_v_r <= {14{f_s1_v_c}};
			f_s1_info_r <= f_s1_info_c;
			f_s1_nz_r <= f_s1_nz_c;
			f_s1_tag_nz_r <= |f_s1_info_c[15:8];
			f_s1_addr_r <= {f_s1_addr_hi_c, f_s1_addr_lo_c};
			f_s1_addr_hi32_r <= f_s1_addr_hi32_c;

			f_s2_v_r <= {14{f_s2_v_c}};
			f_s2_info_r <= f_s2_info_c;
			f_s2_nz_r <= f_s2_nz_c;
			f_s2_tag_nz_r <= |f_s2_info_c[15:8];
			f_s2_addr_r <= {f_s2_addr_hi_c, f_s2_addr_lo_c};
			f_s2_addr_hi32_r <= f_s2_addr_hi32_c;
		end
	end

	wire [31:0] f_host_info_w = {12'd0, 4'd0, f_host_tag_r, GHCI_FAULT_UNIT_CP, f_host_kind_r};
	wire n_info_nz_c = f_mc_v_r[9] ? f_mc_nz_r :
		(f_host_v_r[9] || (f_s0_v_r[9] ? f_s0_nz_r : (f_s1_v_r[9] ? f_s1_nz_r : f_s2_nz_r)));

	always @(*) begin
		any = f_mc_v_r[8] || f_host_v_r[8] || f_s0_v_r[8] || f_s1_v_r[8] || f_s2_v_r[8];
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

	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] fault_info_nz_rep;
	wire fault_info_nz_r = fault_info_nz_rep[0];
	wire fault_info_uncleared = fault_info_nz_rep[0];
	reg axi_stuck_set_r;
	wire axi_stuck_fault_w = axi_stuck_set_r && !axi_stuck;
	wire is_locked_fault;
	wire take_fault = any && (can_fault_r[0] || is_locked_fault);
	wire take_fault_st = any && can_fault_r[1];
	wire [7:0] win_tag = n_info[15:8];
	wire win_tag_nz_c =
		f_mc_v_r[1]   ? f_mc_tag_nz_r :
		f_host_v_r[1] ? f_host_tag_nz_r :
		f_s0_v_r[1]   ? f_s0_tag_nz_r :
		f_s1_v_r[1]   ? f_s1_tag_nz_r : (f_s2_v_r[1] && f_s2_tag_nz_r);
	wire [15:0] n_fault_sess =
		f_mc_v_r[1] ? f_mc_sess_id_r :
		(win_tag_nz_c ? ((|f_other_sess_id_r) ? f_other_sess_id_r : {8'd0, win_tag}) : 16'd0);
	wire is_session_fault = ((HAS_PROT != 0) || (HAS_HW_WALKER != 0)) && (win_tag_nz_c || (|n_fault_sess));
	wire is_locked_n0 = !(!f_locked_only_r || !f_host_v_r[0] || f_mc_v_r[0]);
	wire is_locked_n1 = !(f_s0_v_r[0] || f_s1_v_r[0] || f_s2_v_r[0]);
	assign is_locked_fault = is_locked_n0 && is_locked_n1;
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
			if (take_fault && is_session_fault && !sess_abort && !(f_s0_v_r[0] && f_s0_fw_r) && !(f_mc_v_r[0] && f_mc_is_mmu_r) && (!cli_fault_sess[0] || cli_fault_clr)) begin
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
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] wdt_run_rep, wdt_step_rep;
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

	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] mc_idle_stuck_rep, stuck_hit_rep;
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
	wire stuck_en = halt_int && !mc_idle_stuck_r && !stuck_hit_r;
	wire wdt_cnt_clr = !wdt_run_r;
	wire wdt_cnt_en = wdt_step_r;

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
	wire [31:0] fi_clr_n = ~(fault_info & ~(hcr_wdata & hcr_wmask));
	wire [15:0] fi_z2;
	wire [7:0]  fi_z4;
	wire [3:0]  fi_z8;
	wire [1:0]  fi_z16;
	genvar g_fiz;
	generate
		for (g_fiz = 0; g_fiz < 16; g_fiz = g_fiz + 1) begin : g_fi_z2
			assign fi_z2[g_fiz] = !(fi_clr_n[2*g_fiz] & fi_clr_n[2*g_fiz + 1]);
		end
		for (g_fiz = 0; g_fiz < 8; g_fiz = g_fiz + 1) begin : g_fi_z4
			assign fi_z4[g_fiz] = !(fi_z2[2*g_fiz] | fi_z2[2*g_fiz + 1]);
		end
		for (g_fiz = 0; g_fiz < 4; g_fiz = g_fiz + 1) begin : g_fi_z8
			assign fi_z8[g_fiz] = !(fi_z4[2*g_fiz] & fi_z4[2*g_fiz + 1]);
		end
		for (g_fiz = 0; g_fiz < 2; g_fiz = g_fiz + 1) begin : g_fi_z16
			assign fi_z16[g_fiz] = !(fi_z8[2*g_fiz] | fi_z8[2*g_fiz + 1]);
		end
	endgenerate
	wire fi_nz_any_c = !(fi_z16[0] & fi_z16[1]);
	wire wr_fi_clr_all = wr_fault_info && fi_z16[0] && fi_z16[1];

	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			fault_info  <= 32'd0;
			fault_session <= 16'd0;
			fault_info_nz_rep <= 3'd0;
			fault_addr  <= 32'd0;
			fault_addr_hi <= 32'd0;
			wdt_count   <= 32'd0;
			stuck_count <= 34'd0;
		end else begin
			if (fault_rst_b[0]) fault_session <= 16'd0;
			else if (tf_buf[0]) fault_session <= n_fault_sess;
			else if (wr_fi_clr_all) fault_session <= 16'd0;
			if (fault_rst_b[0])
				fault_info_nz_rep <= 3'd0;
			else if (tf_buf[0])
				fault_info_nz_rep <= {3{n_info_nz_c}};
			else if (wr_fault_info)
				fault_info_nz_rep <= {3{fi_nz_any_c}};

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
		end
	end

	wire ctl_halt_done  = (lc_halting_rep[1] && ctrl_halt && mc_idle) && !ring_seq_busy_w;
	wire rs_wait_done   = mc_idle && l2_idle && !disp_reset_busy;
	wire rs_rep_done    = !replay_busy && l2_idle;
	wire rs_rep_busy    = replay_busy || !l2_idle;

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

	wire [31:0] wdt_cycles_nx = {
		wr_wdt_b[3] ? ((wdt_cycles[31:24] & ~hcr_wmask[31:24]) | (hcr_wdata[31:24] & hcr_wmask[31:24])) : wdt_cycles[31:24],
		wr_wdt_b[2] ? ((wdt_cycles[23:16] & ~hcr_wmask[23:16]) | (hcr_wdata[23:16] & hcr_wmask[23:16])) : wdt_cycles[23:16],
		wr_wdt_b[1] ? ((wdt_cycles[15:8]  & ~hcr_wmask[15:8])  | (hcr_wdata[15:8]  & hcr_wmask[15:8]))  : wdt_cycles[15:8],
		wr_wdt_b[0] ? ((wdt_cycles[7:0]   & ~hcr_wmask[7:0])   | (hcr_wdata[7:0]   & hcr_wmask[7:0]))   : wdt_cycles[7:0]
	};
	/* Balanced 3-input NOR3/NAND3 tree for |wdt_cycles_nx (<= 6 cmos3). */
	wire [10:0] wcn_z3;
	assign wcn_z3[0]  = !(wdt_cycles_nx[0]  | wdt_cycles_nx[1]  | wdt_cycles_nx[2]);
	assign wcn_z3[1]  = !(wdt_cycles_nx[3]  | wdt_cycles_nx[4]  | wdt_cycles_nx[5]);
	assign wcn_z3[2]  = !(wdt_cycles_nx[6]  | wdt_cycles_nx[7]  | wdt_cycles_nx[8]);
	assign wcn_z3[3]  = !(wdt_cycles_nx[9]  | wdt_cycles_nx[10] | wdt_cycles_nx[11]);
	assign wcn_z3[4]  = !(wdt_cycles_nx[12] | wdt_cycles_nx[13] | wdt_cycles_nx[14]);
	assign wcn_z3[5]  = !(wdt_cycles_nx[15] | wdt_cycles_nx[16] | wdt_cycles_nx[17]);
	assign wcn_z3[6]  = !(wdt_cycles_nx[18] | wdt_cycles_nx[19] | wdt_cycles_nx[20]);
	assign wcn_z3[7]  = !(wdt_cycles_nx[21] | wdt_cycles_nx[22] | wdt_cycles_nx[23]);
	assign wcn_z3[8]  = !(wdt_cycles_nx[24] | wdt_cycles_nx[25] | wdt_cycles_nx[26]);
	assign wcn_z3[9]  = !(wdt_cycles_nx[27] | wdt_cycles_nx[28] | wdt_cycles_nx[29]);
	assign wcn_z3[10] = !(wdt_cycles_nx[30] | wdt_cycles_nx[31]);
	wire wcn_g0 = ~(wcn_z3[0] & wcn_z3[1] & wcn_z3[2]);
	wire wcn_g1 = ~(wcn_z3[3] & wcn_z3[4] & wcn_z3[5]);
	wire wcn_g2 = ~(wcn_z3[6] & wcn_z3[7] & wcn_z3[8]);
	wire wcn_g3 = ~(wcn_z3[9] & wcn_z3[10]);
	wire wdt_cycles_nz_nx = (wcn_g0 | wcn_g1) | (wcn_g2 | wcn_g3);

	always @(posedge clk or posedge rst_ctl_int) begin
		if (rst_ctl_int) begin
			st <= S_IDLE;
			lc_halting_rep <= 4'd0;
			lc_abort_rep <= 2'd0;
			can_fault_r <= 24'hFFFFFF;
			st_mcf_rep <= 22'd0;
			halt_r <= 6'd0;
			st_resetting_rep <= 7'd0;
			lc_halted_r  <= 1'b0;
			open_r <= 4'b1111;
			st_is_run_r <= 1'b0;
			st_crst_n_r <= 1'b1;
			wdt_cycles <= WDT_RESET;
			wdt_cycles_nz_r <= (WDT_RESET != 32'd0);
			ap_base <= APERTURE_BASE_INIT;
			ap_limit <= APERTURE_LIMIT_INIT;
		end else begin
			/* Registers. */
			if (wr_wdt_b[0]) wdt_cycles[7:0]   <= wdt_cycles_nx[7:0];
			if (wr_wdt_b[1]) wdt_cycles[15:8]  <= wdt_cycles_nx[15:8];
			if (wr_wdt_b[2]) wdt_cycles[23:16] <= wdt_cycles_nx[23:16];
			if (wr_wdt_b[3]) wdt_cycles[31:24] <= wdt_cycles_nx[31:24];
			if (wr_wdt)      wdt_cycles_nz_r   <= wdt_cycles_nz_nx;

			/* The state (wr_reset_go sits at the final 2:1 mux). */
			st           <= wr_reset_go_b[0] ? S_RS_WAIT : st_nr;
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
			open_r       <= wr_reset_go_b[0] ? 4'b0000   : open_nr;
			st_is_run_r  <= wr_reset_go_b[0] ? 1'b0      : st_is_run_nr;
			st_crst_n_r  <= wr_reset_go_b[0] ? 1'b1      : crst_n_nr;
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
	wire axi_stuck_ge_w  = fn_cmp_ge32(stuck_count[33:2], wdt_cycles);
	wire [31:0] submit_epoch_n = fn_inc32(submit_epoch);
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

			if ((st == S_RS_PULSE) ||
			    (!faulted && !(|busy_in) && mc_idle && (seq_st == 4'd0) && !submit_inc && !sess_abort_pending_r))
				done_epoch <= submit_epoch;
		end
	end
	assign disp_reset_wait = (st == S_RS_WAIT);
	assign disp_reset_pulse = (st == S_RS_PULSE);
	assign cp_halted = (st == S_HALTED);
	assign cp_faulted = faulted;

	/* Reads. */
	wire [31:0] status = {16'd0, 1'b0, quiesce, axi_stuck, mem_ready, ring_empty,
		2'd0, mc_idle, 5'd0, faulted, st == S_HALTED, st_is_run_r && !halt};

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
	wire unused_co = &{1'b0, wdt_co, stuck_co, hcr_ridx[9:6]};
endmodule

`default_nettype wire
