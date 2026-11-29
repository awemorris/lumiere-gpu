/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_disp: the command processor's side of a DISP2 display controller
 * (spec/gpu/cp/atg_cp_disp.md, docs/ghci.md section 13.2, design §18.4):
 * DISP_SET and FLIP of atg_cp_seq, the host's gate to the controller's
 * registers, the plane slots and the flip records.  It reaches the DC
 * (atg_dc, a child of atg_top) through its register bus (d_*) and flips
 * (flip_*, taken).  rst_n is the board reset: CTRL.RESET of the GPU does
 * not clear the slots or the records still to write.
 *
 *   active      cp_state RUNNING or HALTING: only then do the sequencer's
 *               writes and kicks take effect; outside, disp_wait is 0.
 *   DISP_SET    a payload write 0x3C0 + k goes to the DC's word k in its
 *               cycle; K_DISP_IDLE (kick_idle) waits for dc_idle.
 *   FLIP        0x3B8-0x3BB stage plane, base, record, value; kick_flip
 *               checks them (fault 3, combinational in the kick's cycle so
 *               that the CP is FAULTED before the next header) or makes
 *               base the plane's pending image with its slot {record,
 *               value}.
 *   take        taken[p] with a slot: TAKENp = value (bit 31: cancelled),
 *               the record {TAKENp, frame_count} is due (record 0: none,
 *               ev_flip at once).
 *   records     one FSM, IDLE → REQ → RSP: a due record (plane 0 first) is
 *               written in IDLE, RUNNING or HALTING only, 8 bytes in one
 *               beat; ev_flip after the response, dc_err[0] on its error.
 *   host gate   a host write of the window by its kind: S (CTRL, FB_NEXT,
 *               FB_STRIDE, FB_SIZE, the timing, SYNC_POL, PCLK_SEL) only in
 *               IDLE, HALTED and FAULTED, else dropped with dc_err[1]; C,
 *               L, I and W always; R dropped.  A passed write goes to the
 *               DC in its cycle, or through a one-entry buffer when the
 *               sequencer writes in that cycle (the sequencer's next write
 *               waits while the buffer is full: disp_wait).
 *   reads       hcr_rdata in the window: the DC's word, STATUS[31] (a
 *               record due) and TAKEN0/1.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_disp #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter NPLANES = 1,	/* 1, or 2 with the cursor plane */
	parameter [31:0] LOCAL_BASE = 32'd0,	/* the MEM capability's local memory */
	parameter [31:0] LOCAL_BYTES = 32'd0,	/* 0: no local memory check */
	parameter [9:0] BASE_IDX = 10'h080	/* HCR word index of the window (64-word aligned) */
) (
	input wire clk,
	input wire rst_n,
	/* HCR snoop port (from atg_cp_regs) */
	input wire hcr_we,
	input wire [9:0] hcr_widx,
	input wire [31:0] hcr_wdata,
	input wire [31:0] hcr_wmask,
	input wire [9:0] hcr_ridx,
	output wire [31:0] hcr_rdata,
	input wire [2:0] lc_state,
	/* From atg_cp_seq */
	input wire uop_we,
	input wire [9:0] uop_idx,
	input wire [31:0] uop_wdata,
	input wire kick_flip,
	input wire kick_idle,
	input wire [7:0] seq_tag,
	output wire disp_wait,
	input wire [ADDR_W-1:0] aperture_base,
	input wire [ADDR_W-1:0] aperture_limit,
	output wire fault,
	output wire [3:0] fault_kind,
	output wire [31:0] fault_addr,
	output wire [7:0] fault_tag,
	/* The DC (atg_dc) */
	output wire d_we,
	output wire [5:0] d_idx,
	output wire [31:0] d_wdata,
	output wire [31:0] d_wmask,
	output wire [5:0] d_ridx,
	input wire [31:0] d_rdata,
	output wire flip_valid,
	output wire flip_plane,
	output wire [31:0] flip_base,
	input wire [1:0] taken,
	input wire [1:0] taken_cancel,
	input wire [1:0] dc_pending,
	input wire dc_idle,
	input wire [31:0] frame_count,
	output wire [1:0] dc_err,
	/* AMB client port: the record writer (a leaf of the CP's am_amb_mux) */
	output wire req_valid,
	input wire req_ready,
	output wire req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error,
	output wire ev_flip
);
	`include "ghci_regs.vh"

	localparam [32:0] LOCAL_END = {1'b0, LOCAL_BASE} + {1'b0, LOCAL_BYTES};
	localparam NW = LINE_BYTES / 8;	/* 8-byte words in a line */
	localparam WSEL = LINE_SHIFT - 3;

	/* The CP's lifecycle state (§13.2).
	 * Active while RUNNING or HALTING.
	 * Host can write Kind S in IDLE, HALTED, or FAULTED.
	 * Flip records written in IDLE, RUNNING, or HALTING; deferred in HALTED, FAULTED, RESETTING.
	 */
	wire lc_idle      = lc_state == GHCI_LC_IDLE;
	wire lc_running   = lc_state == GHCI_LC_RUNNING;
	wire lc_halting   = lc_state == GHCI_LC_HALTING;
	wire lc_halted    = lc_state == GHCI_LC_HALTED;
	wire lc_faulted   = lc_state == GHCI_LC_FAULTED;
	wire lc_resetting = lc_state == GHCI_LC_RESETTING;

	wire active = lc_running || lc_halting;
	wire host_s = lc_idle || lc_halted || lc_faulted;
	wire rec_ok = lc_idle || lc_running || lc_halting;

	/* ------------------------------------------------ the host's gate */

	wire h_in = hcr_we && hcr_widx[9:6] == BASE_IDX[9:6];
	wire [5:0] h_k = hcr_widx[5:0];
	/* S: CTRL 4, FB_NEXT 9, FB_STRIDE 10, FB_SIZE 11, timing and SYNC_POL 12-20, PCLK_SEL 22. */
	wire h_s = h_k == 6'd4 || (h_k >= 6'd9 && h_k <= 6'd20) || h_k == 6'd22;
	/* C 41-42, L 24, 25, 27, I 32, W (STATUS, DISP_IRQ_STATUS) 5, 6, RW (DISP_IRQ_ENABLE) 7. */
	wire h_any = h_k == 6'd41 || h_k == 6'd42 || h_k == 6'd24 || h_k == 6'd25 ||
		h_k == 6'd27 || h_k == 6'd32 || h_k == 6'd5 || h_k == 6'd6 || h_k == 6'd7;
`ifdef MUT_DISP_NOGATE
	wire h_pass = h_in && (h_s || h_any);
	wire h_bad = 1'b0;
`else
	wire h_pass = h_in && (h_s && host_s || h_any);
	wire h_bad = h_in && h_s && !host_s;
`endif

	/* ------------------------------------------- the sequencer's writes */

`ifdef MUT_DISP_NOEXCL
	wire s_we = uop_we && uop_idx[9:6] == 4'hF;
`else
	wire s_we = active && uop_we && uop_idx[9:6] == 4'hF;
`endif
	wire s_stage = active && uop_we && uop_idx[9:2] == 8'hEE;	/* 0x3B8-0x3BB */

	(* keep = "true", equivalent_register_removal = "no" *) reg hb_v_ctl, hb_v_idx;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] hb_v_wd, hb_v_wm;
	reg hb_v;
	reg [5:0] hb_k;
	reg [31:0] hb_data, hb_mask;

	assign d_we = s_we || hb_v_ctl || h_pass;
	assign d_idx = s_we ? uop_idx[5:0] : hb_v_idx ? hb_k : h_k;
	genvar g_hb;
	generate
		for (g_hb = 0; g_hb < 4; g_hb = g_hb + 1) begin : g_hb_mux
			assign d_wdata[g_hb*8 +: 8] = s_we ? uop_wdata[g_hb*8 +: 8] :
				(hb_v_wd[g_hb] ? hb_data[g_hb*8 +: 8] : hcr_wdata[g_hb*8 +: 8]);
			assign d_wmask[g_hb*8 +: 8] = s_we ? 8'hFF :
				(hb_v_wm[g_hb] ? hb_mask[g_hb*8 +: 8] : hcr_wmask[g_hb*8 +: 8]);
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			hb_v <= 1'b0;
			hb_v_ctl <= 1'b0;
			hb_v_idx <= 1'b0;
			hb_v_wd <= 4'd0;
			hb_v_wm <= 4'd0;
			hb_k <= 6'd0;
			hb_data <= 32'd0;
			hb_mask <= 32'd0;
		end else begin
			/* A passed write waits when the sequencer or the buffer has the bus. */
			hb_v     <= h_pass && (s_we || hb_v_ctl);
			hb_v_ctl <= h_pass && (s_we || hb_v_ctl);
			hb_v_idx <= h_pass && (s_we || hb_v_ctl);
			hb_v_wd  <= {4{h_pass && (s_we || hb_v_ctl)}};
			hb_v_wm  <= {4{h_pass && (s_we || hb_v_ctl)}};
			hb_data  <= hcr_wdata;
			hb_mask  <= hcr_wmask;
			if (h_pass)
				hb_k <= h_k;
		end
	end

	/* ---------------------------------------------------------- FLIP */

	/* Fast 32-bit Kogge-Stone unsigned comparator a < b. */
	function fn_cmp_lt32;
		input [31:0] a;
		input [31:0] b;
		reg [31:0] g0_n, t0_n, g1, t1, g2_n, t2_n, g3, t3, g4_n, t4_n, g5;
		begin
			g0_n = ~(b & ~a);
			t0_n = ~(b | ~a);
			g1   = ~(g0_n & (t0_n | {g0_n[30:0], 1'b1}));
			t1   = ~(t0_n | {t0_n[30:0], 1'b1});
			g2_n = ~(g1 | (t1 & {g1[29:0], 2'b00}));
			t2_n = ~(t1 & {t1[29:0], 2'b00});
			g3   = ~(g2_n & (t2_n | {g2_n[27:0], 4'hF}));
			t3   = ~(t2_n | {t2_n[27:0], 4'hF});
			g4_n = ~(g3 | (t3 & {g3[23:0], 8'h00}));
			t4_n = ~(t3 & {t3[23:0], 8'h00});
			g5   = ~(g4_n & (t4_n | {g4_n[15:0], 16'hFFFF}));
			fn_cmp_lt32 = g5[31];
		end
	endfunction

	reg st_v;
	reg [31:0] st_plane, st_base, st_record, st_value;
	reg [1:0] slot_v, due;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] slot_v0_g, slot_v1_g;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] slot_v0_tk, slot_v1_tk;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] sv0_due0_idle_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] sv1_due1_idle_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] due0_rep, rs_idle_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] rec0_nz_r;
	reg [31:0] slot_rec0, slot_rec1, slot_val0, slot_val1;
	reg [31:0] taken0, taken1;
	reg [31:0] fc0, fc1;
	reg idle_req;
	reg dc_idle_r;

	reg st_plane_ok_r, st_base_loc_bad_r, st_base_align6_r, st_base_alignl_r;
	reg st_rec_nz_r, st_rec_align_bad_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_plane_ok_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_base_lt_ap_rep, st_base_ge_lim_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_base_loc_rep, st_base_al_rep;
	reg st_base_lt_ap_r, st_base_ge_lim_r, st_rec_lt_ap_r, st_rec_ge_lim_r;
	wire sp = st_plane[0];
	wire plane_ok = st_plane_ok_r;
	wire busy_p = sp ? dc_pending[1] || slot_v[1] || due[1] : dc_pending[0] || slot_v[0] || due[0];

	wire base_lt_ap   = st_base_lt_ap_r;
	wire base_ge_lim  = st_base_ge_lim_r;
	wire base_align   = sp ? st_base_align6_r : st_base_alignl_r;
	wire base_bad     = base_lt_ap || base_ge_lim || st_base_loc_bad_r || base_align;

	wire rec_nz       = st_rec_nz_r;
	wire rec_bad      = rec_nz && (st_rec_align_bad_r || st_rec_lt_ap_r || st_rec_ge_lim_r);
	wire k_flip = active && kick_flip;
	wire f_bad = k_flip && (!plane_ok || base_bad || rec_bad);
	wire f_go = k_flip && plane_ok && !base_lt_ap && !base_ge_lim && !st_base_loc_bad_r && !base_align &&
		!(rec_nz && st_rec_align_bad_r) && !(rec_nz && st_rec_lt_ap_r) && !(rec_nz && st_rec_ge_lim_r);

	assign fault = f_bad;
	assign fault_kind = GHCI_FAULT_KIND_BAD_REG;
	genvar g_fa;
	generate
		for (g_fa = 0; g_fa < 4; g_fa = g_fa + 1) begin : g_faddr_b
			wire fa_base_bad = st_base_lt_ap_rep[g_fa] || st_base_ge_lim_rep[g_fa] ||
				st_base_loc_rep[g_fa] || st_base_al_rep[g_fa];
			assign fault_addr[g_fa*8 +: 8] = !st_plane_ok_rep[g_fa] ? st_plane[g_fa*8 +: 8] :
				fa_base_bad ? st_base[g_fa*8 +: 8] : st_record[g_fa*8 +: 8];
		end
	endgenerate
	assign fault_tag = seq_tag;

	assign flip_valid = f_go;
	assign flip_plane = sp;
	assign flip_base = st_base;

	assign disp_wait = active && (st_v && plane_ok && busy_p || idle_req && !dc_idle_r || hb_v);

	/* The record writer. */
	localparam [1:0] R_IDLE = 2'd0;
	localparam [1:0] R_REQ = 2'd1;
	localparam [1:0] R_RSP = 2'd2;

	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] stg0_b_r, stg1_b_r, stg2_b_r, stg3_b_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] due0_rep_a, due0_rep_b, rs_idle_rep_a, rs_idle_rep_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] rp_a_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg rp_be;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NW*8-1:0] rp_w_r;
	reg [1:0] rs;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] rs_due_r, rs_rsp_r;
	reg rp;	/* the plane of the record being written */
	reg ev_q, err_q;

	wire [1:0] take = taken & slot_v;
	/* A take with record 0: FLIP at once. */
	wire take_nr = take[0] && !rec0_nz_r[0] || take[1] && slot_rec1 == 32'd0;
	wire rec_done = rs_rsp_r == R_RSP && rsp_valid;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st_v <= 1'b0;
			slot_v <= 2'b00;
			slot_v0_g <= 2'b00;
			slot_v1_g <= 2'b00;
			slot_v0_tk <= 4'd0;
			slot_v1_tk <= 4'd0;
			sv0_due0_idle_r <= 5'h1F;
			sv1_due1_idle_r <= 4'hF;
			rec0_nz_r <= 4'd0;
			due <= 2'b00;
			due0_rep <= 8'd0;
			due0_rep_a <= 4'd0;
			due0_rep_b <= 4'd0;
			rs_idle_rep <= 8'hFF;
			rs_idle_rep_a <= 4'hF;
			rs_idle_rep_b <= 4'hF;
			taken0 <= 32'd0;
			taken1 <= 32'd0;
			idle_req <= 1'b0;
			dc_idle_r <= 1'b1;
			rs <= R_IDLE;
			rs_due_r <= R_IDLE;
			rs_rsp_r <= R_IDLE;
			rp <= 1'b0;
			rp_a_r <= 4'd0;
			rp_be <= 1'b0;
			rp_w_r <= {(NW*8){1'b0}};
			ev_q <= 1'b0;
			err_q <= 1'b0;
			st_plane <= 32'd0;
			st_plane_ok_r <= 1'b1;
			st_plane_ok_rep <= 4'hF;
			st_base <= 32'd0;
			st_base_loc_bad_r <= (LOCAL_BYTES != 32'd0) &&
				(fn_cmp_lt32(32'd0, LOCAL_BASE) || (!LOCAL_END[32] && !fn_cmp_lt32(32'd0, LOCAL_END[31:0])));
			st_base_loc_rep <= {4{(LOCAL_BYTES != 32'd0) &&
				(fn_cmp_lt32(32'd0, LOCAL_BASE) || (!LOCAL_END[32] && !fn_cmp_lt32(32'd0, LOCAL_END[31:0])))}};
			st_base_align6_r <= 1'b0;
			st_base_alignl_r <= 1'b0;
			st_base_al_rep <= 4'd0;
			st_base_lt_ap_r <= 1'b0;
			st_base_ge_lim_r <= 1'b1;
			st_base_lt_ap_rep <= 4'd0;
			st_base_ge_lim_rep <= 4'hF;
			st_record <= 32'd0;
			st_rec_nz_r <= 1'b0;
			st_rec_align_bad_r <= 1'b0;
			st_rec_lt_ap_r <= 1'b0;
			st_rec_ge_lim_r <= 1'b1;
			st_value <= 32'd0;
			slot_rec0 <= 32'd0;
			slot_rec1 <= 32'd0;
			slot_val0 <= 32'd0;
			slot_val1 <= 32'd0;
			fc0 <= 32'd0;
			fc1 <= 32'd0;
			stg0_b_r <= 4'd0;
			stg1_b_r <= 4'd0;
			stg2_b_r <= 4'd0;
			stg3_b_r <= 4'd0;
		end else begin
			stg0_b_r <= 4'd0; stg1_b_r <= 4'd0; stg2_b_r <= 4'd0; stg3_b_r <= 4'd0;
			dc_idle_r <= dc_idle;
			ev_q <= take_nr || rec_done;
			err_q <= rec_done && rsp_error;
			if (s_stage && (uop_idx[1:0] == 2'd0)) begin
				st_plane[15:0]  <= uop_wdata[15:0];
				st_plane[31:16] <= uop_wdata[31:16];
				st_plane_ok_r   <= (uop_wdata < NPLANES);
				st_plane_ok_rep <= {4{(uop_wdata < NPLANES)}};
				st_v <= 1'b1;
			end
			begin : b_ap_pre
				reg b_lt_ap_n, b_ge_lim_n, r_lt_ap_n, r_ge_lim_n;
				reg nx_sp, nx_a6, nx_al;
				b_lt_ap_n  = (s_stage && (uop_idx[1:0] == 2'd1)) ? fn_cmp_lt32(uop_wdata, aperture_base)  : fn_cmp_lt32(st_base, aperture_base);
				b_ge_lim_n = (s_stage && (uop_idx[1:0] == 2'd1)) ? !fn_cmp_lt32(uop_wdata, aperture_limit) : !fn_cmp_lt32(st_base, aperture_limit);
				r_lt_ap_n  = (s_stage && (uop_idx[1:0] == 2'd2)) ? fn_cmp_lt32(uop_wdata, aperture_base)  : fn_cmp_lt32(st_record, aperture_base);
				r_ge_lim_n = (s_stage && (uop_idx[1:0] == 2'd2)) ? !fn_cmp_lt32(uop_wdata, aperture_limit) : !fn_cmp_lt32(st_record, aperture_limit);
				st_base_lt_ap_r    <= b_lt_ap_n;
				st_base_ge_lim_r   <= b_ge_lim_n;
				st_base_lt_ap_rep  <= {4{b_lt_ap_n}};
				st_base_ge_lim_rep <= {4{b_ge_lim_n}};
				st_rec_lt_ap_r     <= r_lt_ap_n;
				st_rec_ge_lim_r    <= r_ge_lim_n;
				nx_sp  = (s_stage && (uop_idx[1:0] == 2'd0)) ? uop_wdata[0] : st_plane[0];
				nx_a6  = (s_stage && (uop_idx[1:0] == 2'd1)) ? (uop_wdata[5:0] != 6'd0) : st_base_align6_r;
				nx_al  = (s_stage && (uop_idx[1:0] == 2'd1)) ? (uop_wdata[LINE_SHIFT-1:0] != {LINE_SHIFT{1'b0}}) : st_base_alignl_r;
				st_base_al_rep <= {4{nx_sp ? nx_a6 : nx_al}};
			end
			if (s_stage && (uop_idx[1:0] == 2'd1)) begin
				st_base[15:0]  <= uop_wdata[15:0];
				st_base[31:16] <= uop_wdata[31:16];
				st_base_loc_bad_r <= (LOCAL_BYTES != 32'd0) &&
					(fn_cmp_lt32(uop_wdata, LOCAL_BASE) || (!LOCAL_END[32] && !fn_cmp_lt32(uop_wdata, LOCAL_END[31:0])));
				st_base_loc_rep <= {4{(LOCAL_BYTES != 32'd0) &&
					(fn_cmp_lt32(uop_wdata, LOCAL_BASE) || (!LOCAL_END[32] && !fn_cmp_lt32(uop_wdata, LOCAL_END[31:0])))}};
				st_base_align6_r <= (uop_wdata[5:0] != 6'd0);
				st_base_alignl_r <= (uop_wdata[LINE_SHIFT-1:0] != {LINE_SHIFT{1'b0}});
			end
			if (s_stage && (uop_idx[1:0] == 2'd2)) begin
				st_record[15:0]  <= uop_wdata[15:0];
				st_record[31:16] <= uop_wdata[31:16];
				st_rec_nz_r <= (uop_wdata != 32'd0);
				st_rec_align_bad_r <= (uop_wdata[2:0] != 3'd0);
			end
			if (s_stage && (uop_idx[1:0] == 2'd3)) begin
				st_value[15:0]  <= uop_wdata[15:0];
				st_value[31:16] <= uop_wdata[31:16];
			end
			if (k_flip || !active)
				st_v <= 1'b0;
			begin : b_sv_idle_track
				reg sv0_n, sv1_n, d0_n, d1_n;
				sv0_n = (f_go && !sp) ? 1'b1 : (take[0] ? 1'b0 : slot_v[0]);
				sv1_n = (f_go &&  sp) ? 1'b1 : (take[1] ? 1'b0 : slot_v[1]);
				d0_n  = (take[0]) ? rec0_nz_r[1] : ((rs_due_r == R_RSP && rsp_valid && !rp) ? 1'b0 : due[0]);
				d1_n  = (take[1]) ? (slot_rec1 != 32'd0) : ((rs_due_r == R_RSP && rsp_valid &&  rp) ? 1'b0 : due[1]);
				sv0_due0_idle_r <= {5{!sv0_n && !d0_n}};
				sv1_due1_idle_r <= {4{!sv1_n && !d1_n}};
			end
			if (sv0_due0_idle_r[0]) slot_rec0[15:0]  <= st_record[15:0];
			if (sv0_due0_idle_r[1]) slot_rec0[31:16] <= st_record[31:16];
			if (sv0_due0_idle_r[4]) rec0_nz_r        <= {4{st_rec_nz_r}};
			if (sv0_due0_idle_r[2]) slot_val0[15:0]  <= st_value[15:0];
			if (sv0_due0_idle_r[3]) slot_val0[31:16] <= st_value[31:16];
			if (sv1_due1_idle_r[0]) slot_rec1[15:0]  <= st_record[15:0];
			if (sv1_due1_idle_r[1]) slot_rec1[31:16] <= st_record[31:16];
			if (sv1_due1_idle_r[2]) slot_val1[15:0]  <= st_value[15:0];
			if (sv1_due1_idle_r[3]) slot_val1[31:16] <= st_value[31:16];
			if (f_go) begin
				slot_v[sp] <= 1'b1;
				if (!sp) begin
					slot_v0_g  <= 2'b11;
					slot_v0_tk <= 4'hF;
				end else begin
					slot_v1_g  <= 2'b11;
					slot_v1_tk <= 4'hF;
				end
			end
			/* kick_idle: wait for the controller's idle. */
			if (!active || dc_idle_r)
				idle_req <= 1'b0;
			if (active && kick_idle)
				idle_req <= 1'b1;
`ifdef MUT_DISP_NOTAKE
			if (1'b0) begin
`else
			if (take[0]) begin
`endif
				slot_v[0] <= 1'b0;
				slot_v0_g <= 2'b00;
				slot_v0_tk <= 4'd0;
				due[0] <= rec0_nz_r[1];
				due0_rep <= {8{rec0_nz_r[2]}};
				due0_rep_a <= {4{rec0_nz_r[2]}};
				due0_rep_b <= {4{rec0_nz_r[3]}};
			end
`ifndef MUT_DISP_NOTAKE
			if (taken[0] && slot_v0_tk[0]) begin
				taken0[15:0]  <= slot_val0[15:0];
			end
			if (taken[0] && slot_v0_tk[1]) begin
				taken0[31:16] <= {taken_cancel[0], slot_val0[30:16]};
			end
			if (taken[0] && slot_v0_tk[2]) fc0[15:0]  <= frame_count[15:0];
			if (taken[0] && slot_v0_tk[3]) fc0[31:16] <= frame_count[31:16];
`endif
			if (take[1]) begin
				slot_v[1] <= 1'b0;
				slot_v1_g <= 2'b00;
				slot_v1_tk <= 4'd0;
				due[1] <= slot_rec1 != 32'd0;
			end
			if (taken[1] && slot_v1_tk[0]) taken1[15:0]  <= slot_val1[15:0];
			if (taken[1] && slot_v1_tk[1]) taken1[31:16] <= {taken_cancel[1], slot_val1[30:16]};
			if (taken[1] && slot_v1_tk[2]) fc1[15:0]     <= frame_count[15:0];
			if (taken[1] && slot_v1_tk[3]) fc1[31:16]    <= frame_count[31:16];
			begin : b_rpw_upd
				integer rw;
				for (rw = 0; rw < NW; rw = rw + 1) begin
					if (rw < 2) begin
						if (rs_idle_rep_a[rw])
							rp_w_r[rw*8 +: 8] <= {8{!due0_rep_a[rw]}};
					end else begin
						if (rs_idle_rep_b[rw - 2])
							rp_w_r[rw*8 +: 8] <= {8{!due0_rep_b[rw - 2]}};
					end
				end
			end
			if (rs_rsp_r == R_RSP && rsp_valid && !rp_be) begin
				due0_rep   <= 8'd0;
				due0_rep_a <= 4'd0;
				due0_rep_b <= 4'd0;
			end
			if (rs_rsp_r == R_IDLE && rec_ok && due != 2'b00) begin
				rs_idle_rep_a <= 4'd0;
				rs_idle_rep_b <= 4'd0;
			end else if (rs_rsp_r == R_RSP && rsp_valid) begin
				rs_idle_rep_a <= 4'hF;
				rs_idle_rep_b <= 4'hF;
			end else if (rs_rsp_r != R_IDLE && rs_rsp_r != R_REQ && rs_rsp_r != R_RSP) begin
				rs_idle_rep_a <= 4'hF;
				rs_idle_rep_b <= 4'hF;
			end
			case (rs)
			R_IDLE:
`ifdef MUT_DISP_HALTSEND
				if (due != 2'b00) begin
`else
				if (rec_ok && due != 2'b00) begin
`endif
					rp          <= !due[0];
					rp_a_r      <= {4{!due[0]}};
					rp_be       <= !due[0];
					rs          <= R_REQ;
					rs_due_r    <= R_REQ;
					rs_rsp_r    <= R_REQ;
					rs_idle_rep <= 8'd0;
				end
			R_REQ:
				if (req_ready) begin
					rs       <= R_RSP;
					rs_due_r <= R_RSP;
					rs_rsp_r <= R_RSP;
				end
			R_RSP:
				if (rsp_valid) begin
					due[rp] <= 1'b0;
					rs <= R_IDLE;
					rs_due_r <= R_IDLE;
					rs_rsp_r <= R_IDLE;
					rs_idle_rep <= 8'hFF;
				end
			default: begin
				rs <= R_IDLE;
				rs_due_r <= R_IDLE;
				rs_rsp_r <= R_IDLE;
				rs_idle_rep <= 8'hFF;
			end
			endcase
		end
	end
	wire disp_unused_rep = &{1'b0, stg0_b_r, stg1_b_r, stg2_b_r, stg3_b_r,
		due0_rep, due0_rep_a[3:2], due0_rep_b[3:2], rs_idle_rep, rs_idle_rep_a[3:2], rs_idle_rep_b[3:2]};

	/* The record's beat: {value, frame_count}, value first, at record. */
	wire [31:0] r_addr = {
		rp_a_r[3] ? slot_rec1[31:24] : slot_rec0[31:24],
		rp_a_r[2] ? slot_rec1[23:16] : slot_rec0[23:16],
		rp_a_r[1] ? slot_rec1[15:8]  : slot_rec0[15:8],
		rp_a_r[0] ? slot_rec1[7:0]   : slot_rec0[7:0]
	};
	wire [63:0] r_addr64 = {32'd0, r_addr};
	wire [31:0] r_addr_be = rp_be ? slot_rec1 : slot_rec0;
	wire [63:0] w1_word = {fc1, taken1};
	wire [63:0] w0_word = {fc0, taken0};
	genvar w, wb;
	generate
		for (w = 0; w < NW; w = w + 1) begin : g_be
			if (NW > 1) begin : g_sel
				localparam [WSEL-1:0] WI = w;
				assign req_be[w*8 +: 8] = {8{r_addr_be[LINE_SHIFT-1:3] == WI}};
			end else begin : g_one
				assign req_be[w*8 +: 8] = 8'hFF;
			end
			for (wb = 0; wb < 8; wb = wb + 1) begin : g_wd
				assign req_wdata[w*64 + wb*8 +: 8] = rp_w_r[w*8 + wb] ? w1_word[wb*8 +: 8] : w0_word[wb*8 +: 8];
			end
		end
	endgenerate

	assign req_valid = rs == R_REQ;
	assign req_write = 1'b1;
	assign req_line = r_addr64[ADDR_W-1:LINE_SHIFT];
	assign req_tag = 8'd0;

`ifdef MUT_DISP_EARLYIRQ
	assign ev_flip = take_nr || (rs == R_REQ && req_ready);
`else
	assign ev_flip = ev_q;
`endif
	assign dc_err = {h_bad, err_q};

	/* ----------------------------------------------------------- reads */

	assign d_ridx = hcr_ridx[5:0];
	wire r_in = hcr_ridx[9:6] == BASE_IDX[9:6];
	reg [31:0] own;

	always @(*) begin
		own = 32'd0;
		case (hcr_ridx[5:0])
		6'd5: own = {due != 2'b00, 31'd0};	/* STATUS[31] */
		6'd44: own = taken0;	/* TAKEN0 0xB0 */
		6'd45: own = taken1;	/* TAKEN1 0xB4 */
		default: ;
		endcase
	end

	assign hcr_rdata = r_in ? d_rdata | own : 32'd0;

	wire unused_ok = &{1'b0, rsp_write, rsp_tag, rsp_rdata, slot_val0[31], slot_val1[31],
		r_addr[2:0], lc_resetting, disp_unused_rep};
endmodule

`default_nettype wire
