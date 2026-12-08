/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_rf: The SU register file (design §3.5): two copies of
 * NWARPS × NREGS × 32 lanes × 32 bits in True Dual-Port Block RAM
 * so that two sources are read concurrently every cycle alongside
 * one writeback port, one bank per physical lane (NPHYS banks, each holding
 * 32/NPHYS architectural lanes).
 *
 * Write: w_en writes register w_reg of lane group w_grp of warp w_warp in
 * the lanes of w_lanes, in every copy.  Read: r_en reads r_reg1 and r_reg2 of
 * one lane group; r_data1 and r_data2 are valid the cycle after r_en and hold
 * until the next r_en.  A read of a register written in the same cycle
 * returns the old value (no bypass).  Address = {warp, reg, grp}.  The
 * contents are not reset.  scrub (session protection) writes 0 to every
 * address of every copy, one address per cycle through the write port,
 * while scrub_busy (the unit is idle then; it has priority over w_en).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_rf #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter NREGS = 32,	/* GPRs per thread: 32 or 64 (r0..r62 at most; 63 is rq) */
	parameter REG_IO = 0,	/* 1: register write port and read output (Rule 4 BRAM compliance) */
	parameter USE_REN_REP = 0	/* 1: use 8-slice replicated r_en_rep for fanout <= 256 */
) (
	input wire clk,
	input wire rst_n,
	/* Write (from atg_su_wb) */
	input wire w_en,
	input wire [WARP_W-1:0] w_warp,
	input wire [GRP_W-1:0] w_grp,
	input wire [5:0] w_reg,
	input wire [NPHYS*32-1:0] w_data,
	input wire [NPHYS-1:0] w_lanes,
	/* Read (from atg_su_opd) */
	input wire r_en,
	input wire [7:0] r_en_rep,
	input wire [WARP_W-1:0] r_warp,
	input wire [GRP_W-1:0] r_grp,
	input wire [5:0] r_reg1,
	input wire [5:0] r_reg2,
	output wire [NPHYS*32-1:0] r_data1,
	output wire [NPHYS*32-1:0] r_data2,
	/* Session protection: clear the contents */
	input wire scrub,
	output wire scrub_busy
);
	localparam G = 32 / NPHYS;	/* lane groups per warp */
	localparam DEPTH = NWARPS * NREGS * G;
	localparam A_W = $clog2(DEPTH);

	localparam NR_W = $clog2(NREGS);	/* NREGS and G are powers of two: the fields are disjoint */
	localparam G_W = $clog2(G);

	/* (w NREGS + r mod NREGS) G + g mod G, as its bit fields. */
	function [31:0] addr;
		input [WARP_W-1:0] w;
		input [5:0] r;
		input [GRP_W-1:0] g;
		addr = ({{(32-WARP_W){1'b0}}, w} << (NR_W + G_W)) | (({26'd0, r} % NREGS) << G_W) |
			({{(32-GRP_W){1'b0}}, g} % G);
	endfunction

	wire [31:0] wa32 = addr(w_warp, w_reg, w_grp);
	wire [31:0] ra1_32 = addr(r_warp, r_reg1, r_grp);
	wire [31:0] ra2_32 = addr(r_warp, r_reg2, r_grp);
	wire [A_W-1:0] wa = wa32[A_W-1:0];
	wire [A_W-1:0] ra1 = ra1_32[A_W-1:0];
	wire [A_W-1:0] ra2 = ra2_32[A_W-1:0];

	wire sc_on_raw;
	wire sc_on_busy, sc_on_wd, sc_on, sc_on_wa;
	wire sc_on_we_1l, sc_on_we_1h, sc_on_we_2l, sc_on_we_2h;
	wire sc_on_din_lo, sc_on_din_hi;
	wire [A_W-1:0] sc_a;

	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] en_post_rf;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*4-1:0] en_post_wd;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] en_post_sc_we;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			en_post_rf    <= 10'd0;
			en_post_wd    <= {(NPHYS*4){1'b0}};
			en_post_sc_we <= 8'd0;
		end else begin
			en_post_rf    <= 10'h3FF;
			en_post_wd    <= {(NPHYS*4){1'b1}};
			en_post_sc_we <= 8'hFF;
		end
	end

	wire scrub_sc, scrub_wd0, scrub_wd1, scrub_wd2, scrub_wd3;
	wire scrub_we_1b0, scrub_we_1b1, scrub_we_1b2, scrub_we_1b3;
	wire scrub_we_2b0, scrub_we_2b1, scrub_we_2b2, scrub_we_2b3, scrub_ctl, scrub_ctl_a, scrub_ctl_b;
	wire scrub_wd = scrub_wd0;
	wire [63:0] scrub_wd_b;
	wire [7:0] scrub_ctl_b_arr;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_sc   (.I0(scrub),     .O(scrub_sc));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_wd   (.I0(scrub),     .O(scrub_wd0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_we10 (.I0(scrub),     .O(scrub_we_1b0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_we11 (.I0(scrub),     .O(scrub_we_1b1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_we12 (.I0(scrub),     .O(scrub_we_1b2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_we13 (.I0(scrub),     .O(scrub_we_1b3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_we20 (.I0(scrub),     .O(scrub_we_2b0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_we21 (.I0(scrub),     .O(scrub_we_2b1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_we22 (.I0(scrub),     .O(scrub_we_2b2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_we23 (.I0(scrub),     .O(scrub_we_2b3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_ctl  (.I0(scrub),     .O(scrub_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_ctla (.I0(scrub),     .O(scrub_ctl_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_ctlb (.I0(scrub),     .O(scrub_ctl_b));
	genvar gswd;
	generate
		for (gswd = 0; gswd < 8; gswd = gswd + 1) begin : g_sctlb
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sctlb (.I0(scrub_ctl_b), .O(scrub_ctl_b_arr[gswd]));
		end
	endgenerate
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfsn_bs (.I0(sc_on_raw), .O(sc_on_busy));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfsn_wd (.I0(sc_on_raw), .O(sc_on_wd));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfsn_ct (.I0(sc_on_raw), .O(sc_on));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfsn_wa (.I0(sc_on_raw), .O(sc_on_wa));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfsn_w1l(.I0(sc_on_raw), .O(sc_on_we_1l));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfsn_w1h(.I0(sc_on_raw), .O(sc_on_we_1h));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfsn_w2l(.I0(sc_on_raw), .O(sc_on_we_2l));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfsn_w2h(.I0(sc_on_raw), .O(sc_on_we_2h));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfsn_dl (.I0(sc_on_raw), .O(sc_on_din_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfsn_dh (.I0(sc_on_raw), .O(sc_on_din_hi));
	wire [15:0] scrub_wd_m;
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_wd1 (.I0(scrub), .O(scrub_wd1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_wd2 (.I0(scrub), .O(scrub_wd2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_wd3 (.I0(scrub), .O(scrub_wd3));
	generate
		for (gswd = 0; gswd < 16; gswd = gswd + 1) begin : g_swd_m
			wire swd_m = (gswd < 4) ? scrub_wd0 : (gswd < 8) ? scrub_wd1 : (gswd < 12) ? scrub_wd2 : scrub_wd3;
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_swdm (.I0(swd_m), .O(scrub_wd_m[gswd]));
		end
		for (gswd = 0; gswd < 64; gswd = gswd + 1) begin : g_swd_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_swdb (.I0(scrub_wd_m[gswd >> 2]), .O(scrub_wd_b[gswd]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	assign scrub_sc = scrub;
	assign scrub_wd0 = scrub;
	assign scrub_wd1 = scrub;
	assign scrub_wd2 = scrub;
	assign scrub_wd3 = scrub;
	assign scrub_wd_b = {64{scrub}};
	assign scrub_ctl_b_arr = {8{scrub}};
	assign scrub_we_1b0 = scrub;
	assign scrub_we_1b1 = scrub;
	assign scrub_we_1b2 = scrub;
	assign scrub_we_1b3 = scrub;
	assign scrub_we_2b0 = scrub;
	assign scrub_we_2b1 = scrub;
	assign scrub_we_2b2 = scrub;
	assign scrub_we_2b3 = scrub;
	assign scrub_ctl = scrub;
	assign scrub_ctl_a = scrub;
	assign scrub_ctl_b = scrub;
	assign sc_on_busy = sc_on_raw;
	assign sc_on_wd = sc_on_raw;
	assign sc_on = sc_on_raw;
	assign sc_on_wa = sc_on_raw;
	assign sc_on_we_1l = sc_on_raw;
	assign sc_on_we_1h = sc_on_raw;
	assign sc_on_we_2l = sc_on_raw;
	assign sc_on_we_2h = sc_on_raw;
	assign sc_on_din_lo = sc_on_raw;
	assign sc_on_din_hi = sc_on_raw;
`else
	assign scrub_sc     = scrub && en_post_rf[0];
	assign scrub_wd0    = scrub && en_post_rf[1];
	assign scrub_wd1    = scrub && en_post_rf[5];
	assign scrub_wd2    = scrub && en_post_rf[6];
	assign scrub_wd3    = scrub && en_post_rf[7];
	assign scrub_wd_b   = {{16{scrub_wd3}}, {16{scrub_wd2}}, {16{scrub_wd1}}, {16{scrub_wd0}}};
	assign scrub_ctl_b_arr = {8{scrub_ctl_b}};
	assign scrub_ctl_a  = scrub && en_post_rf[2];
	assign scrub_ctl    = scrub && en_post_rf[3];
	assign scrub_ctl_b  = scrub && en_post_rf[4];
	assign scrub_we_1b0 = scrub && en_post_sc_we[0];
	assign scrub_we_1b1 = scrub && en_post_sc_we[1];
	assign scrub_we_1b2 = scrub && en_post_sc_we[2];
	assign scrub_we_1b3 = scrub && en_post_sc_we[3];
	assign scrub_we_2b0 = scrub && en_post_sc_we[4];
	assign scrub_we_2b1 = scrub && en_post_sc_we[5];
	assign scrub_we_2b2 = scrub && en_post_sc_we[6];
	assign scrub_we_2b3 = scrub && en_post_sc_we[7];
	assign sc_on_busy   = sc_on_raw;
	assign sc_on_wd     = 1'b0;
	assign sc_on        = 1'b0;
	assign sc_on_wa     = 1'b0;
	assign sc_on_we_1l  = 1'b0;
	assign sc_on_we_1h  = 1'b0;
	assign sc_on_we_2l  = 1'b0;
	assign sc_on_we_2h  = 1'b0;
	assign sc_on_din_lo = 1'b0;
	assign sc_on_din_hi = 1'b0;
`endif
	atg_su_scrub #(.DEPTH(DEPTH), .AW(A_W)) sc (
		.clk(clk), .rst_n(rst_n), .start(scrub_sc), .on(sc_on_raw), .a(sc_a)
	);

	wire [A_W-1:0] sc_a_next;
	wire sc_co_unused;
	am_add #(.W(A_W)) u_sc_next (
		.a(sc_a), .b({A_W{1'b0}}), .ci(1'b1), .s(sc_a_next), .co(sc_co_unused)
	);

	assign scrub_busy = sc_on_busy;
	/* The write port: the scrub's zeros or the write-back's data. */
	(* dont_touch = "true" *) wire rst_p = !rst_n;
	(* dont_touch = "true" *) wire wd_zero_all = scrub_wd || sc_on_wd;
	wire [NPHYS-1:0] wd_zero_lane;
	genvar lz;
	generate
		for (lz = 0; lz < NPHYS; lz = lz + 1) begin : g_wd_z_lane
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'h2)) u_buf_zl (.O(wd_zero_lane[lz]), .I0(wd_zero_all));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign wd_zero_lane[lz] = wd_zero_all && en_post_wd[lz];
`else
			assign wd_zero_lane[lz] = 1'b0;
`endif
		end
	endgenerate
	wire [A_W-1:0] wam = sc_on ? sc_a : wa;

	localparam A_LO = (A_W > 4) ? (A_W / 2) : A_W;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] we_r1_b0, we_r1_b1, we_r1_b2, we_r1_b3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] we_r2_b0, we_r2_b1, we_r2_b2, we_r2_b3;
	(* dont_touch = "true" *) reg [A_W-1:0] wa_r1;
	(* dont_touch = "true" *) reg [A_W-1:0] wa_r2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sc_on_r, sc_last_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [63:0] sc_on_wd_r, sc_last_wd_r;
	wire [NPHYS*32-1:0] wd_r;

	wire sc_last_eq = ({{(32-A_W){1'b0}}, sc_a} == DEPTH - 2);
	wire sc_last_eq_r;
	wire [3:0] sc_last_eq_wd;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scler (.I0(sc_last_eq), .O(sc_last_eq_r));
	genvar gsle;
	generate
		for (gsle = 0; gsle < 4; gsle = gsle + 1) begin : g_slew
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sclew (.I0(sc_last_eq), .O(sc_last_eq_wd[gsle]));
		end
	endgenerate
`else
	assign sc_last_eq_r  = sc_last_eq;
	assign sc_last_eq_wd = {4{sc_last_eq}};
`endif
	integer ksc;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			sc_on_r      <= 8'd0;
			sc_last_r    <= {8{(DEPTH <= 1)}};
			sc_on_wd_r   <= 64'd0;
			sc_last_wd_r <= {64{(DEPTH <= 1)}};
		end else begin
			for (ksc = 0; ksc < 6; ksc = ksc + 1) begin
				if (scrub_ctl_a) begin
					sc_on_r[ksc]   <= 1'b1;
					sc_last_r[ksc] <= (DEPTH <= 1);
				end else if (sc_on_r[ksc]) begin
					if (sc_last_r[ksc])
						sc_on_r[ksc] <= 1'b0;
					else
						sc_last_r[ksc] <= sc_last_eq_r;
				end
			end
			for (ksc = 6; ksc < 8; ksc = ksc + 1) begin
				if (scrub_ctl) begin
					sc_on_r[ksc]   <= 1'b1;
					sc_last_r[ksc] <= (DEPTH <= 1);
				end else if (sc_on_r[ksc]) begin
					if (sc_last_r[ksc])
						sc_on_r[ksc] <= 1'b0;
					else
						sc_last_r[ksc] <= sc_last_eq_r;
				end
			end
			for (ksc = 0; ksc < 64; ksc = ksc + 1) begin
				if (scrub_ctl_b_arr[ksc >> 3]) begin
					sc_on_wd_r[ksc]   <= 1'b1;
					sc_last_wd_r[ksc] <= (DEPTH <= 1);
				end else if (sc_on_wd_r[ksc]) begin
					if (sc_last_wd_r[ksc])
						sc_on_wd_r[ksc] <= 1'b0;
					else
						sc_last_wd_r[ksc] <= sc_last_eq_wd[ksc >> 4];
				end
			end
		end
	end

	wire [7:0] w_en_b;
`ifdef SYNTH_KINTEX7
	genvar gwen;
	generate
		for (gwen = 0; gwen < 8; gwen = gwen + 1) begin : g_wen_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wenb (.I0(w_en), .O(w_en_b[gwen]));
		end
	endgenerate
`else
	assign w_en_b = {8{w_en}};
`endif
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			we_r1_b0 <= {NPHYS{1'b0}};
			we_r1_b1 <= {NPHYS{1'b0}};
			we_r1_b2 <= {NPHYS{1'b0}};
			we_r1_b3 <= {NPHYS{1'b0}};
			we_r2_b0 <= {NPHYS{1'b0}};
			we_r2_b1 <= {NPHYS{1'b0}};
			we_r2_b2 <= {NPHYS{1'b0}};
			we_r2_b3 <= {NPHYS{1'b0}};
		end else begin
			we_r1_b0 <= scrub_we_1b0 ? {NPHYS{1'b1}} : (sc_on_r[0] ? (sc_last_r[0] ? {NPHYS{1'b0}} : {NPHYS{1'b1}}) : (w_en_b[0] ? w_lanes : {NPHYS{1'b0}}));
			we_r1_b1 <= scrub_we_1b1 ? {NPHYS{1'b1}} : (sc_on_r[0] ? (sc_last_r[0] ? {NPHYS{1'b0}} : {NPHYS{1'b1}}) : (w_en_b[1] ? w_lanes : {NPHYS{1'b0}}));
			we_r1_b2 <= scrub_we_1b2 ? {NPHYS{1'b1}} : (sc_on_r[1] ? (sc_last_r[1] ? {NPHYS{1'b0}} : {NPHYS{1'b1}}) : (w_en_b[2] ? w_lanes : {NPHYS{1'b0}}));
			we_r1_b3 <= scrub_we_1b3 ? {NPHYS{1'b1}} : (sc_on_r[1] ? (sc_last_r[1] ? {NPHYS{1'b0}} : {NPHYS{1'b1}}) : (w_en_b[3] ? w_lanes : {NPHYS{1'b0}}));
			we_r2_b0 <= scrub_we_2b0 ? {NPHYS{1'b1}} : (sc_on_r[2] ? (sc_last_r[2] ? {NPHYS{1'b0}} : {NPHYS{1'b1}}) : (w_en_b[4] ? w_lanes : {NPHYS{1'b0}}));
			we_r2_b1 <= scrub_we_2b1 ? {NPHYS{1'b1}} : (sc_on_r[2] ? (sc_last_r[2] ? {NPHYS{1'b0}} : {NPHYS{1'b1}}) : (w_en_b[5] ? w_lanes : {NPHYS{1'b0}}));
			we_r2_b2 <= scrub_we_2b2 ? {NPHYS{1'b1}} : (sc_on_r[3] ? (sc_last_r[3] ? {NPHYS{1'b0}} : {NPHYS{1'b1}}) : (w_en_b[6] ? w_lanes : {NPHYS{1'b0}}));
			we_r2_b3 <= scrub_we_2b3 ? {NPHYS{1'b1}} : (sc_on_r[3] ? (sc_last_r[3] ? {NPHYS{1'b0}} : {NPHYS{1'b1}}) : (w_en_b[7] ? w_lanes : {NPHYS{1'b0}}));
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			wa_r1 <= {A_W{1'b0}};
		end else begin
			if (scrub_ctl_b) begin
				wa_r1[A_LO-1:0] <= {A_LO{1'b0}};
			end else if (sc_on_r[4]) begin
				if (!sc_last_r[4])
					wa_r1[A_LO-1:0] <= sc_a_next[A_LO-1:0];
			end else begin
				wa_r1[A_LO-1:0] <= wa[A_LO-1:0];
			end
			if (A_W > A_LO) begin
				if (scrub_ctl_b) begin
					wa_r1[A_W-1:A_LO] <= {(A_W-A_LO){1'b0}};
				end else if (sc_on_r[6]) begin
					if (!sc_last_r[6])
						wa_r1[A_W-1:A_LO] <= sc_a_next[A_W-1:A_LO];
				end else begin
					wa_r1[A_W-1:A_LO] <= wa[A_W-1:A_LO];
				end
			end
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			wa_r2 <= {A_W{1'b0}};
		end else begin
			if (scrub_ctl) begin
				wa_r2[A_LO-1:0] <= {A_LO{1'b0}};
			end else if (sc_on_r[5]) begin
				if (!sc_last_r[5])
					wa_r2[A_LO-1:0] <= sc_a_next[A_LO-1:0];
			end else begin
				wa_r2[A_LO-1:0] <= wa[A_LO-1:0];
			end
			if (A_W > A_LO) begin
				if (scrub_ctl) begin
					wa_r2[A_W-1:A_LO] <= {(A_W-A_LO){1'b0}};
				end else if (sc_on_r[7]) begin
					if (!sc_last_r[7])
						wa_r2[A_W-1:A_LO] <= sc_a_next[A_W-1:A_LO];
				end else begin
					wa_r2[A_W-1:A_LO] <= wa[A_W-1:A_LO];
				end
			end
		end
	end

	/* Two copies per lane: m1 for read port 1, m2 for read port 2. Both written on write-back. */
	genvar l, glh;
	generate
		for (l = 0; l < NPHYS; l = l + 1) begin : lane
			for (glh = 0; glh < 4; glh = glh + 1) begin : g_wd_byte
				(* shreg_extract = "no" *) reg [7:0] wd_b;
				wire scrub_wd_l = scrub_wd_b[l * 2 + (glh >> 1)];
				wire wd_zero_b = (scrub_wd_l || sc_on_wd_r[l * 2 + (glh >> 1)]) && en_post_wd[l*4 + glh];
				always @(posedge clk or posedge rst_p) begin
					if (rst_p)
						wd_b <= 8'd0;
					else if (wd_zero_b)
						wd_b <= 8'd0;
					else
						wd_b <= w_data[l*32 + glh*8 +: 8];
				end
				assign wd_r[l*32 + glh*8 +: 8] = wd_b;
			end
			(* ram_style = "block" *) reg [31:0] m1 [0:DEPTH-1];
			(* ram_style = "block" *) reg [31:0] m2 [0:DEPTH-1];
			reg [31:0] q1, q2;
			(* dont_touch = "true" *) reg [31:0] q1_pipe, q2_pipe;

			wire [31:0] din = REG_IO ? wd_r[l*32 +: 32] : (sc_on ? 32'd0 : w_data[l*32 +: 32]);
			wire [A_W-1:0] waddr1 = REG_IO ? wa_r1 : wam;
			wire [A_W-1:0] waddr2 = REG_IO ? wa_r2 : wam;
			wire [A_W-1:0] ra1_l = ra1;
			wire [A_W-1:0] ra2_l = ra2;
			wire r_en_l = USE_REN_REP ? r_en_rep[(l * 8) / NPHYS] : r_en;
			wire wea1_b0 = REG_IO ? we_r1_b0[l] : (sc_on || (w_en && w_lanes[l]));
			wire wea1_b1 = REG_IO ? we_r1_b1[l] : (sc_on || (w_en && w_lanes[l]));
			wire wea1_b2 = REG_IO ? we_r1_b2[l] : (sc_on || (w_en && w_lanes[l]));
			wire wea1_b3 = REG_IO ? we_r1_b3[l] : (sc_on || (w_en && w_lanes[l]));
			wire wea2_b0 = REG_IO ? we_r2_b0[l] : (sc_on || (w_en && w_lanes[l]));
			wire wea2_b1 = REG_IO ? we_r2_b1[l] : (sc_on || (w_en && w_lanes[l]));
			wire wea2_b2 = REG_IO ? we_r2_b2[l] : (sc_on || (w_en && w_lanes[l]));
			wire wea2_b3 = REG_IO ? we_r2_b3[l] : (sc_on || (w_en && w_lanes[l]));

			always @(posedge clk) begin
				if (wea1_b0) m1[waddr1][7:0]   <= din[7:0];
				if (wea1_b1) m1[waddr1][15:8]  <= din[15:8];
				if (wea1_b2) m1[waddr1][23:16] <= din[23:16];
				if (wea1_b3) m1[waddr1][31:24] <= din[31:24];
				if (wea2_b0) m2[waddr2][7:0]   <= din[7:0];
				if (wea2_b1) m2[waddr2][15:8]  <= din[15:8];
				if (wea2_b2) m2[waddr2][23:16] <= din[23:16];
				if (wea2_b3) m2[waddr2][31:24] <= din[31:24];
				if (r_en_l) begin
					q1 <= m1[ra1_l];
					q2 <= m2[ra2_l];
				end
				q1_pipe <= q1;
				q2_pipe <= q2;
			end

			assign r_data1[l*32 +: 32] = REG_IO ? q1_pipe : q1;
			assign r_data2[l*32 +: 32] = REG_IO ? q2_pipe : q2;
		end
	endgenerate

	wire unused_ok = &{1'b0, wa32, ra1_32, ra2_32, sc_co_unused, en_post_rf[9:8],
		wd_zero_all, wd_zero_lane, sc_on_wd, sc_on_wa, sc_on_we_1l, sc_on_we_1h,
		sc_on_we_2l, sc_on_we_2h, sc_on_din_lo, sc_on_din_hi};
endmodule

`default_nettype wire
