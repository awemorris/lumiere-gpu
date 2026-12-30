/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_stg_dist: STG Distributor at the FPC end of the STG Fabric (spec/atg4.md §8.10).
 *
 * - Tracks free vertex/fragment warp slots per STC (up to 4 STCs).
 * - Enforces FRAG_RESERVE on STC 0 so vertex warps cannot starve fragments.
 * - Grants Link (1) and Link (2) requests immediately when any STC has a free
 *   slot (no round-trip grant latency) and streams beats onto Lanes 1 & 2.
 * - Tracks STG busy from kick entry until the far-end status lane reports idle.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_stg_dist #(
	parameter NSTC = 2,
	parameter NWARPS = 4,
	parameter WARP_W = (NWARPS <= 2) ? 1 : ((NWARPS <= 4) ? 2 : 3),
	parameter FRAG_RESERVE = 1,
	parameter NPHYS = 4,
	parameter BEAT_W = 32
) (
	input wire clk,
	input wire rst_n,

	/* Link (1): Vertex warps from VF */
	input wire vl_req,
	output wire vl_gnt,
	output wire [WARP_W-1:0] vl_slot,
	output wire [7:0] vl_ptbase,
	output wire vl_avail,
	input wire vl_we,
	input wire [5:0] vl_reg,
	input wire [4:0] vl_lane,
	input wire [NPHYS-1:0] vl_lmask,
	input wire [BEAT_W-1:0] vl_data,
	input wire vl_go,
	input wire [31:0] vl_mask,
	input wire [7:0] vl_go_ptbase,

	/* Link (2): Fragment warps from RX */
	input wire fl_req,
	output wire fl_gnt,
	output wire [WARP_W-1:0] fl_slot,
	output wire fl_avail,
	input wire fl_we,
	input wire [5:0] fl_reg,
	input wire [4:0] fl_lane,
	input wire [NPHYS-1:0] fl_lmask,
	input wire [BEAT_W-1:0] fl_data,
	input wire fl_pw_we,
	input wire [11:0] fl_pw_addr,
	input wire [31:0] fl_pw_data,
	input wire fl_go,
	input wire [31:0] fl_mask,
	input wire [95:0] fl_info,

	/* Control from CP */
	input wire sess_abort,
	input wire cs_kick,
	input wire lc_kick,

	/* Lane 1 out (to node 0) */
	output reg l1_valid,
	output reg [1:0] l1_stc,
	output reg [WARP_W-1:0] l1_slot,
	output reg l1_we,
	output reg [5:0] l1_reg,
	output reg [4:0] l1_lane,
	output reg [NPHYS-1:0] l1_lmask,
	output reg [BEAT_W-1:0] l1_data,
	output reg l1_go,
	output reg [31:0] l1_mask,
	output reg [7:0] l1_ptbase,

	/* Lane 2 out (to node 0) */
	output reg l2_valid,
	output reg [1:0] l2_stc,
	output reg [WARP_W-1:0] l2_slot,
	output reg l2_we,
	output reg [5:0] l2_reg,
	output reg [4:0] l2_lane,
	output reg [NPHYS-1:0] l2_lmask,
	output reg [BEAT_W-1:0] l2_data,
	output reg l2_pw_we,
	output reg [11:0] l2_pw_addr,
	output reg [31:0] l2_pw_data,
	output reg l2_go,
	output reg [31:0] l2_mask,
	output reg [95:0] l2_info,

	/* Lane 8 in (status / slot returns from node 0) */
	input wire l8_ret_valid,
	input wire [1:0] l8_ret_stc,
	input wire [WARP_W-1:0] l8_ret_slot,
	input wire l8_busy,

	output wire stg_busy
);
	localparam CNT_W = WARP_W + 1;
	/* Per-STC warp slot bitmasks (1 = free) */
	reg [NWARPS-1:0] slot_free [0:NSTC-1];
	reg [WARP_W:0]   free_cnt  [0:NSTC-1];

	reg [1:0] v_cur_stc, f_cur_stc;
	reg [WARP_W-1:0] v_cur_slot, f_cur_slot;

	/* Combinational availability per STC */
	wire [NSTC-1:0] v_stc_ok, f_stc_ok;
	wire [NSTC*WARP_W-1:0] stc_first_slot_flat;
	genvar gs;
	wire [WARP_W:0] free_cnt_nxt [0:NSTC-1];
	wire [NSTC-1:0] free_cnt_co;
	generate
	for (gs = 0; gs < NSTC; gs = gs + 1) begin : g_avail
		localparam [WARP_W:0] V_MIN = (gs == 0) ? FRAG_RESERVE[WARP_W:0] : {(WARP_W+1){1'b0}};
		wire take_v_w = vl_gnt && (v_pick_stc == gs[1:0]);
		wire take_f_w = fl_gnt && (f_pick_stc == gs[1:0]);
		wire ret_s_w  = l8_ret_valid && (l8_ret_stc == gs[1:0]);
		wire [NWARPS-1:0] sf_gs = slot_free[gs];
		reg [WARP_W-1:0] first_slot_gs;
		integer wj;
		always @(*) begin
			first_slot_gs = {WARP_W{1'b0}};
			for (wj = NWARPS - 1; wj >= 0; wj = wj - 1)
				if (sf_gs[wj])
					first_slot_gs = wj[WARP_W-1:0];
		end
		assign stc_first_slot_flat[gs*WARP_W +: WARP_W] = first_slot_gs;

		reg [WARP_W:0] delta_w;
		always @(*) begin
			case ({take_v_w, take_f_w, ret_s_w})
			3'b110:  delta_w = {{(WARP_W-1){1'b1}}, 2'b10}; /* -2 */
			3'b100,
			3'b010,
			3'b111:  delta_w = {CNT_W{1'b1}};               /* -1 */
			3'b001:  delta_w = {{WARP_W{1'b0}}, 1'b1};      /* +1 */
			default: delta_w = {CNT_W{1'b0}};               /*  0 */
			endcase
		end
		am_add #(.W(CNT_W)) u_cnt_add (
			.a(free_cnt[gs]), .b(delta_w), .ci(1'b0),
			.s(free_cnt_nxt[gs]), .co(free_cnt_co[gs])
		);
		assign v_stc_ok[gs] = (free_cnt[gs] > V_MIN);
		assign f_stc_ok[gs] = (free_cnt[gs] != {CNT_W{1'b0}});
	end
	endgenerate

	assign vl_avail = |v_stc_ok;
	assign fl_avail = |f_stc_ok;

	reg [1:0] v_pick_stc, f_pick_stc;
	reg [WARP_W-1:0] v_pick_slot, f_pick_slot;
	integer si;
	always @(*) begin
		v_pick_stc  = 2'd0;
		v_pick_slot = {WARP_W{1'b0}};
		for (si = NSTC - 1; si >= 0; si = si - 1) begin
			if (v_stc_ok[si]) begin
				v_pick_stc  = si[1:0];
				v_pick_slot = stc_first_slot_flat[si*WARP_W +: WARP_W];
			end
		end
		f_pick_stc  = 2'd0;
		f_pick_slot = {WARP_W{1'b0}};
		for (si = NSTC - 1; si >= 0; si = si - 1) begin
			if (f_stc_ok[si]) begin
				f_pick_stc  = si[1:0];
				f_pick_slot = stc_first_slot_flat[si*WARP_W +: WARP_W];
			end
		end
	end

	assign vl_gnt    = vl_req && vl_avail;
	assign vl_slot   = v_pick_slot;
	assign vl_ptbase = {v_pick_stc, {(6-WARP_W){1'b0}}, v_pick_slot};

	assign fl_gnt  = fl_req && fl_avail;
	assign fl_slot = f_pick_slot;

	/* Hold busy across the pipeline delay from kick entry until status returns */
	reg [4:0] kick_hold_r;
	wire any_kick = cs_kick || lc_kick || vl_go || fl_go;
	assign stg_busy = (kick_hold_r != 5'd0) || any_kick || l8_busy || l1_valid || l2_valid;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (si = 0; si < NSTC; si = si + 1) begin
				slot_free[si] <= {NWARPS{1'b1}};
				free_cnt[si]  <= NWARPS[WARP_W:0];
			end
			v_cur_stc  <= 2'd0;
			f_cur_stc  <= 2'd0;
			v_cur_slot <= {WARP_W{1'b0}};
			f_cur_slot <= {WARP_W{1'b0}};
			l1_valid   <= 1'b0;
			l1_stc     <= 2'd0;
			l1_slot    <= {WARP_W{1'b0}};
			l1_we      <= 1'b0;
			l1_reg     <= 6'd0;
			l1_lane    <= 5'd0;
			l1_lmask   <= {NPHYS{1'b0}};
			l1_data    <= {BEAT_W{1'b0}};
			l1_go      <= 1'b0;
			l1_mask    <= 32'd0;
			l1_ptbase  <= 8'd0;
			l2_valid   <= 1'b0;
			l2_stc     <= 2'd0;
			l2_slot    <= {WARP_W{1'b0}};
			l2_we      <= 1'b0;
			l2_reg     <= 6'd0;
			l2_lane    <= 5'd0;
			l2_lmask   <= {NPHYS{1'b0}};
			l2_data    <= {BEAT_W{1'b0}};
			l2_pw_we   <= 1'b0;
			l2_pw_addr <= 12'd0;
			l2_pw_data <= 32'd0;
			l2_go      <= 1'b0;
			l2_mask    <= 32'd0;
			l2_info    <= 96'd0;
			kick_hold_r <= 5'd0;
		end else if (sess_abort) begin
			for (si = 0; si < NSTC; si = si + 1) begin
				slot_free[si] <= {NWARPS{1'b1}};
				free_cnt[si]  <= NWARPS[WARP_W:0];
			end
			l1_valid    <= 1'b0;
			l1_we       <= 1'b0;
			l1_go       <= 1'b0;
			l2_valid    <= 1'b0;
			l2_we       <= 1'b0;
			l2_pw_we    <= 1'b0;
			l2_go       <= 1'b0;
			kick_hold_r <= 5'd0;
		end else begin
			/* Kick hold counter (covers max 1-hop chain round-trip) */
			if (any_kick)
				kick_hold_r <= 5'd16;
			else if (kick_hold_r != 5'd0)
				case (kick_hold_r)
				5'd1:  kick_hold_r <= 5'd0;
				5'd2:  kick_hold_r <= 5'd1;
				5'd3:  kick_hold_r <= 5'd2;
				5'd4:  kick_hold_r <= 5'd3;
				5'd5:  kick_hold_r <= 5'd4;
				5'd6:  kick_hold_r <= 5'd5;
				5'd7:  kick_hold_r <= 5'd6;
				5'd8:  kick_hold_r <= 5'd7;
				5'd9:  kick_hold_r <= 5'd8;
				5'd10: kick_hold_r <= 5'd9;
				5'd11: kick_hold_r <= 5'd10;
				5'd12: kick_hold_r <= 5'd11;
				5'd13: kick_hold_r <= 5'd12;
				5'd14: kick_hold_r <= 5'd13;
				5'd15: kick_hold_r <= 5'd14;
				default: kick_hold_r <= 5'd15;
				endcase

			/* Slot allocation & return */
			for (si = 0; si < NSTC; si = si + 1) begin : b_slot_upd
				reg take_v, take_f, ret_s;
				take_v = vl_gnt && (v_pick_stc == si[1:0]);
				take_f = fl_gnt && (f_pick_stc == si[1:0]);
				ret_s  = l8_ret_valid && (l8_ret_stc == si[1:0]);
				if (take_v)
					slot_free[si][v_pick_slot] <= 1'b0;
				if (take_f)
					slot_free[si][f_pick_slot] <= 1'b0;
				if (ret_s)
					slot_free[si][l8_ret_slot] <= 1'b1;
				free_cnt[si] <= free_cnt_nxt[si];
			end

			if (vl_gnt) begin
				v_cur_stc  <= v_pick_stc;
				v_cur_slot <= v_pick_slot;
			end
			if (fl_gnt) begin
				f_cur_stc  <= f_pick_stc;
				f_cur_slot <= f_pick_slot;
			end

			/* Lane 1: Vertex warp stream */
			l1_valid  <= vl_gnt || vl_we || vl_go;
			l1_stc    <= vl_gnt ? v_pick_stc  : v_cur_stc;
			l1_slot   <= vl_gnt ? v_pick_slot : v_cur_slot;
			l1_we     <= vl_we;
			l1_reg    <= vl_reg;
			l1_lane   <= vl_lane;
			l1_lmask  <= vl_lmask;
			l1_data   <= vl_data;
			l1_go     <= vl_go;
			l1_mask   <= vl_mask;
			l1_ptbase <= vl_go_ptbase;

			/* Lane 2: Fragment warp stream */
			l2_valid   <= fl_gnt || fl_we || fl_pw_we || fl_go;
			l2_stc     <= fl_gnt ? f_pick_stc  : f_cur_stc;
			l2_slot    <= fl_gnt ? f_pick_slot : f_cur_slot;
			l2_we      <= fl_we;
			l2_reg     <= fl_reg;
			l2_lane    <= fl_lane;
			l2_lmask   <= fl_lmask;
			l2_data    <= fl_data;
			l2_pw_we   <= fl_pw_we;
			l2_pw_addr <= fl_pw_addr;
			l2_pw_data <= fl_pw_data;
			l2_go      <= fl_go;
			l2_mask    <= fl_mask;
			l2_info    <= fl_info;
		end
	end
	wire unused_ok = &{1'b0, free_cnt_co};
endmodule

`default_nettype wire
