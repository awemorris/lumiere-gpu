/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_lda: The primitive table: the three vertices' varyings of each
 * fragment warp's primitives, written by RX before the warp starts and
 * read by lda (short results).
 *
 * Writes (pw_*): varying word pw_addr[5:0] of vertex pw_addr[7:6] of
 * primitive pw_addr[10:8] of warp pw_warp; pw_addr 0xFFF instead writes
 * the warp's primitive map (bits 3q+2..3q: the primitive of quad q; RX
 * writes it for every warp, 0 in v1 where a warp holds one triangle).
 * lda rd, imm: every lane reads PT word imm[8:2] (4 + w: varying word w)
 * of vertex imm[1:0] of its quad's primitive (0 for PT words 0-3, beyond
 * 4 + VARY_WORDS or for vertex 3); the result is on s_* SHORT_LAT cycles
 * after the group was taken, for the EXEC lanes.  The table has
 * NC = min(NPHYS/4, 2) copies in block RAM (design §3.5), read
 * synchronously: copy c reads quad p * NC + c in read cycle p, so a lane
 * group takes NR = NPHYS/4/NC cycles and x_ready is 0 in its later ones.
 * scrub (session protection, the unit idle) writes 0 to every word of
 * every copy through the table's write port, one word per cycle, while
 * scrub_busy.
 * See spec/gpu/su/atg_su_lda.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_lda #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter PRIMS = 8,	/* Primitives per warp slot */
	parameter VARY_WORDS = 32,	/* Varying words per vertex, at most 64 (KC705 64) */
	parameter SHORT_LAT = 6	/* Cycles from the group's take to the short result (one fixed pipeline for classes a and f, design §3.1.1); at least 1 + NR */
) (
	input wire clk,
	input wire rst_n,
	/* Issued instruction, one lane group per cycle (from atg_su_opd, shared by all units) */
	input wire x_valid,
	input wire [WARP_W-1:0] x_warp,
	input wire [GRP_W-1:0] x_grp,
	input wire x_last,
	input wire [SBE_W:0] x_sbe,
	input wire [15:0] x_pc,
	input wire [UOP_W-1:0] x_uop,
	input wire [NPHYS*32-1:0] x_a,
	input wire [NPHYS*32-1:0] x_b,
	input wire [NPHYS*32-1:0] x_c,
	input wire [2*NPHYS-1:0] x_mask,
	input wire [31:0] x_info,
	output wire x_ready,
	/* Short result to atg_su_wb (exactly SHORT_LAT cycles after x_valid) */
	output wire s_valid,
	output wire [7:0] s_valid_rep,
	output wire [WARP_W-1:0] s_warp,
	output wire [GRP_W-1:0] s_grp,
	output wire [6:0] s_rd,
	output wire [NPHYS*32-1:0] s_data,
	output wire [NPHYS-1:0] s_lanes,
	/* Primitive table writes (from atg_rx through the atg_su ports fl_pw_*) */
	input wire pw_we,
	input wire [WARP_W-1:0] pw_warp,
	input wire [11:0] pw_addr,
	input wire [31:0] pw_data,
	/* Session protection: clear the table */
	input wire scrub,
	output wire scrub_busy
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam NQ = NPHYS < 8 ? 1 : NPHYS / 4;	/* quads per lane group */
	localparam NC = NQ < 2 ? NQ : 2;	/* table copies (read ports) */
	localparam NR = NQ / NC;	/* read cycles per group */
	localparam PW = NR > 1 ? $clog2(NR) : 1;
	localparam PRE_R = (SHORT_LAT > 6) ? 1 : 0;	/* 1-cycle pre-address pipeline stage when SHORT_LAT > 6 */
	localparam LD = SHORT_LAT - NR - 2 - PRE_R;	/* data stages after raddr_r (1) + BRAM rq (1) + rq_pipe (1) */
	localparam DEPTH = NWARPS * PRIMS * 3 * VARY_WORDS;
	localparam AW = $clog2(DEPTH);
	localparam EW = 1 + WARP_W + GRP_W + 7 + NPHYS;
	localparam PL = $clog2(PRIMS);	/* PRIMS, VARY_WORDS, NQ and NC are powers of two */
	localparam VL = $clog2(VARY_WORDS);
	localparam RY_W = (AW > VL) ? (AW - VL) : 1;

	/*
	 * A table word's address ((warp PRIMS + prim) 3 + vertex) VARY_WORDS +
	 * word, modulo 2^AW, for prim < PRIMS and word < VARY_WORDS: the 3 x by
	 * two adders, the rest disjoint bits.
	 */
	function [AW-1:0] tab_x;	/* warp PRIMS + prim */
		input [WARP_W-1:0] w;
		input [2:0] pr;
		/* verilator lint_off WIDTHTRUNC */
		tab_x = ({{(32-WARP_W){1'b0}}, w} << PL) | {29'd0, pr};
		/* verilator lint_on WIDTHTRUNC */
	endfunction

	/* The primitive maps. */
	wire rst_p = !rst_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_lda0, en_post_lda1, en_post_lda2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			en_post_lda0 <= 16'd0;
			en_post_lda1 <= 16'd0;
			en_post_lda2 <= 16'd0;
		end else begin
			en_post_lda0 <= 16'hFFFF;
			en_post_lda1 <= 16'hFFFF;
			en_post_lda2 <= 16'hFFFF;
		end
	end
	wire scrub_i;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sci (.I0(scrub), .O(scrub_i));
`else
	assign scrub_i = scrub;
`endif
	wire [NWARPS*24-1:0] pmap;
	wire map_we = pw_we && pw_addr == 12'hFFF;
	wire pos_we = pw_we && (pw_addr[11:4] == 8'hF0) && (pw_addr[3:2] < 2'd3);
	reg [7:0] pos_tab_lo0 [0:NWARPS-1][0:2][0:3];
	reg [7:0] pos_tab_lo1 [0:NWARPS-1][0:2][0:3];
	reg [7:0] pos_tab_hi0 [0:NWARPS-1][0:2][0:3];
	reg [7:0] pos_tab_hi1 [0:NWARPS-1][0:2][0:3];
	wire pos_we_lo, pos_we_hi, scrub_lo, scrub_hi;
	wire [NWARPS-1:0] pos_we_lo0_w, pos_we_lo1_w, pos_we_hi0_w, pos_we_hi1_w;
	wire [NWARPS-1:0] scrub_lo0_w, scrub_lo1_w, scrub_hi0_w, scrub_hi1_w;
	wire [WARP_W-1:0] pw_warp_lo0, pw_warp_lo1, pw_warp_hi0, pw_warp_hi1;
	wire [3:0] pw_addr_lo0, pw_addr_lo1, pw_addr_hi0, pw_addr_hi1;
	wire [3:0] pw_addr_lo0_w [0:NWARPS-1], pw_addr_lo1_w [0:NWARPS-1], pw_addr_hi0_w [0:NWARPS-1], pw_addr_hi1_w [0:NWARPS-1];
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwel (.I0(pos_we), .O(pos_we_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pweh (.I0(pos_we), .O(pos_we_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pscl (.I0(scrub_i), .O(scrub_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_psch (.I0(scrub_i), .O(scrub_hi));
	genvar gpw, gpw_a;
	for (gpw = 0; gpw < NWARPS; gpw = gpw + 1) begin : g_pwb_w
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwel0w (.I0(pos_we_lo), .O(pos_we_lo0_w[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwel1w (.I0(pos_we_lo), .O(pos_we_lo1_w[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pweh0w (.I0(pos_we_hi), .O(pos_we_hi0_w[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pweh1w (.I0(pos_we_hi), .O(pos_we_hi1_w[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pscl0w (.I0(scrub_lo),  .O(scrub_lo0_w[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pscl1w (.I0(scrub_lo),  .O(scrub_lo1_w[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_psch0w (.I0(scrub_hi),  .O(scrub_hi0_w[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_psch1w (.I0(scrub_hi),  .O(scrub_hi1_w[gpw]));
		for (gpw_a = 0; gpw_a < 4; gpw_a = gpw_a + 1) begin : g_pwaw
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwal0w (.I0(pw_addr_lo0[gpw_a]), .O(pw_addr_lo0_w[gpw][gpw_a]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwal1w (.I0(pw_addr_lo1[gpw_a]), .O(pw_addr_lo1_w[gpw][gpw_a]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwah0w (.I0(pw_addr_hi0[gpw_a]), .O(pw_addr_hi0_w[gpw][gpw_a]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwah1w (.I0(pw_addr_hi1[gpw_a]), .O(pw_addr_hi1_w[gpw][gpw_a]));
		end
	end
	for (gpw = 0; gpw < WARP_W; gpw = gpw + 1) begin : g_pwwb
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwwl0 (.I0(pw_warp[gpw]), .O(pw_warp_lo0[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwwl1 (.I0(pw_warp[gpw]), .O(pw_warp_lo1[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwwh0 (.I0(pw_warp[gpw]), .O(pw_warp_hi0[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwwh1 (.I0(pw_warp[gpw]), .O(pw_warp_hi1[gpw]));
	end
	for (gpw = 0; gpw < 4; gpw = gpw + 1) begin : g_pwab
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwal0 (.I0(pw_addr[gpw]), .O(pw_addr_lo0[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwal1 (.I0(pw_addr[gpw]), .O(pw_addr_lo1[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwah0 (.I0(pw_addr[gpw]), .O(pw_addr_hi0[gpw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pwah1 (.I0(pw_addr[gpw]), .O(pw_addr_hi1[gpw]));
	end
`else
	assign pos_we_lo = pos_we; assign pos_we_hi = pos_we;
	assign scrub_lo  = scrub_i; assign scrub_hi = scrub_i;
	assign pos_we_lo0_w = {NWARPS{pos_we}}; assign pos_we_lo1_w = {NWARPS{pos_we}};
	assign pos_we_hi0_w = {NWARPS{pos_we}}; assign pos_we_hi1_w = {NWARPS{pos_we}};
	assign scrub_lo0_w  = {NWARPS{scrub_i}}; assign scrub_lo1_w = {NWARPS{scrub_i}};
	assign scrub_hi0_w  = {NWARPS{scrub_i}}; assign scrub_hi1_w = {NWARPS{scrub_i}};
	assign pw_warp_lo0 = pw_warp; assign pw_warp_lo1 = pw_warp;
	assign pw_warp_hi0 = pw_warp; assign pw_warp_hi1 = pw_warp;
	assign pw_addr_lo0 = pw_addr[3:0]; assign pw_addr_lo1 = pw_addr[3:0];
	assign pw_addr_hi0 = pw_addr[3:0]; assign pw_addr_hi1 = pw_addr[3:0];
	genvar gpw_a;
	for (gpw_a = 0; gpw_a < NWARPS; gpw_a = gpw_a + 1) begin : g_pwaw_nb
		assign pw_addr_lo0_w[gpw_a] = pw_addr[3:0];
		assign pw_addr_lo1_w[gpw_a] = pw_addr[3:0];
		assign pw_addr_hi0_w[gpw_a] = pw_addr[3:0];
		assign pw_addr_hi1_w[gpw_a] = pw_addr[3:0];
	end
`endif
	genvar gpw_w;
	generate
		for (gpw_w = 0; gpw_w < NWARPS; gpw_w = gpw_w + 1) begin : g_ptab_w
			integer pi_v, pi_c;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					for (pi_v = 0; pi_v < 3; pi_v = pi_v + 1)
						for (pi_c = 0; pi_c < 4; pi_c = pi_c + 1)
							pos_tab_lo0[gpw_w][pi_v][pi_c] <= 8'd0;
				end else if (scrub_lo0_w[gpw_w]) begin
					for (pi_v = 0; pi_v < 3; pi_v = pi_v + 1)
						for (pi_c = 0; pi_c < 4; pi_c = pi_c + 1)
							pos_tab_lo0[gpw_w][pi_v][pi_c] <= 8'd0;
				end else if (pos_we_lo0_w[gpw_w] && (pw_warp_lo0 == gpw_w[WARP_W-1:0])) begin
					pos_tab_lo0[gpw_w][pw_addr_lo0_w[gpw_w][3:2]][pw_addr_lo0_w[gpw_w][1:0]] <= pw_data[7:0];
				end
			end
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					for (pi_v = 0; pi_v < 3; pi_v = pi_v + 1)
						for (pi_c = 0; pi_c < 4; pi_c = pi_c + 1)
							pos_tab_lo1[gpw_w][pi_v][pi_c] <= 8'd0;
				end else if (scrub_lo1_w[gpw_w]) begin
					for (pi_v = 0; pi_v < 3; pi_v = pi_v + 1)
						for (pi_c = 0; pi_c < 4; pi_c = pi_c + 1)
							pos_tab_lo1[gpw_w][pi_v][pi_c] <= 8'd0;
				end else if (pos_we_lo1_w[gpw_w] && (pw_warp_lo1 == gpw_w[WARP_W-1:0])) begin
					pos_tab_lo1[gpw_w][pw_addr_lo1_w[gpw_w][3:2]][pw_addr_lo1_w[gpw_w][1:0]] <= pw_data[15:8];
				end
			end
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					for (pi_v = 0; pi_v < 3; pi_v = pi_v + 1)
						for (pi_c = 0; pi_c < 4; pi_c = pi_c + 1)
							pos_tab_hi0[gpw_w][pi_v][pi_c] <= 8'd0;
				end else if (scrub_hi0_w[gpw_w]) begin
					for (pi_v = 0; pi_v < 3; pi_v = pi_v + 1)
						for (pi_c = 0; pi_c < 4; pi_c = pi_c + 1)
							pos_tab_hi0[gpw_w][pi_v][pi_c] <= 8'd0;
				end else if (pos_we_hi0_w[gpw_w] && (pw_warp_hi0 == gpw_w[WARP_W-1:0])) begin
					pos_tab_hi0[gpw_w][pw_addr_hi0_w[gpw_w][3:2]][pw_addr_hi0_w[gpw_w][1:0]] <= pw_data[23:16];
				end
			end
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					for (pi_v = 0; pi_v < 3; pi_v = pi_v + 1)
						for (pi_c = 0; pi_c < 4; pi_c = pi_c + 1)
							pos_tab_hi1[gpw_w][pi_v][pi_c] <= 8'd0;
				end else if (scrub_hi1_w[gpw_w]) begin
					for (pi_v = 0; pi_v < 3; pi_v = pi_v + 1)
						for (pi_c = 0; pi_c < 4; pi_c = pi_c + 1)
							pos_tab_hi1[gpw_w][pi_v][pi_c] <= 8'd0;
				end else if (pos_we_hi1_w[gpw_w] && (pw_warp_hi1 == gpw_w[WARP_W-1:0])) begin
					pos_tab_hi1[gpw_w][pw_addr_hi1_w[gpw_w][3:2]][pw_addr_hi1_w[gpw_w][1:0]] <= pw_data[31:24];
				end
			end
		end
	endgenerate
	genvar gpm;
	generate
		for (gpm = 0; gpm < NWARPS; gpm = gpm + 1) begin : g_pmap_w
			wire pm_we_b0 = map_we && (pw_warp == gpm[WARP_W-1:0]) && en_post_lda0[(gpm*3 + 0) & 15];
			wire pm_we_b1 = map_we && (pw_warp == gpm[WARP_W-1:0]) && en_post_lda0[(gpm*3 + 1) & 15];
			wire pm_we_b2 = map_we && (pw_warp == gpm[WARP_W-1:0]) && en_post_lda0[(gpm*3 + 2) & 15];
			reg [23:0] pmap_w_r;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					pmap_w_r <= 24'd0;
				end else begin
					if (pm_we_b0) pmap_w_r[7:0]   <= pw_data[7:0];
					if (pm_we_b1) pmap_w_r[15:8]  <= pw_data[15:8];
					if (pm_we_b2) pmap_w_r[23:16] <= pw_data[23:16];
				end
			end
			assign pmap[gpm*24 +: 24] = pmap_w_r;
		end
	endgenerate

	/* Table writes. */
	wire [31:0] wprim = {29'd0, pw_addr[10:8]};
	wire [31:0] wvtx = {30'd0, pw_addr[7:6]};
	wire [31:0] wword = {26'd0, pw_addr[5:0]};
	wire tab_we = pw_we && !pw_addr[11] && wvtx < 3 && wword < VARY_WORDS && wprim < PRIMS;
	wire [AW-1:0] wx = tab_x(pw_warp, wprim[2:0]);
	wire [AW-1:0] wy;
	wire wy_co_unused;
	am_add #(.W(AW)) u_wy (
		.a({wx[AW-2:0], wvtx[0] | wvtx[1]}),
		.b(wx),
		.ci(wvtx[1]),
		.s(wy),
		.co(wy_co_unused)
	);
	/* verilator lint_off WIDTHTRUNC */
	wire [AW-1:0] waddr_a = (wy << VL) | wword[AW-1:0];
	/* verilator lint_on WIDTHTRUNC */
	wire [31:0] waddr = {{(32-AW){1'b0}}, waddr_a};

	/* The write port: the RX's writes or the scrub's zeros (registered for 0-LUT BRAM ADDR, Rule 4). */
	wire sc_on, sc_on_a, sc_on_b, sc_on_c, sc_on_d;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scoa (.I0(sc_on), .O(sc_on_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scob (.I0(sc_on), .O(sc_on_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scoc (.I0(sc_on), .O(sc_on_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scod (.I0(sc_on), .O(sc_on_d));
`else
	assign sc_on_a = sc_on;
	assign sc_on_b = sc_on;
	assign sc_on_c = sc_on;
	assign sc_on_d = sc_on;
`endif
	wire [AW-1:0] sc_a;

	wire scrub_sc, scrub_we, scrub_we_a, scrub_we_b, wd_zero_lo, wd_zero_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scsc  (.I0(scrub_i),           .O(scrub_sc));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scwe  (.I0(scrub_i),           .O(scrub_we));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scwea (.I0(scrub_i),           .O(scrub_we_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scweb (.I0(scrub_i),           .O(scrub_we_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wdzl  (.I0(scrub_we || sc_on_a), .O(wd_zero_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wdzh  (.I0(scrub_we || sc_on_a), .O(wd_zero_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign scrub_sc = scrub_i;
	assign scrub_we = scrub_i;
	assign scrub_we_a = scrub_i;
	assign scrub_we_b = scrub_i;
	assign wd_zero_lo = scrub_we || sc_on;
	assign wd_zero_hi = scrub_we || sc_on;
`else
	assign scrub_sc   = scrub_i;
	assign scrub_we   = scrub_i;
	assign scrub_we_a = scrub_i;
	assign scrub_we_b = scrub_i;
	assign wd_zero_lo = scrub_i || sc_on;
	assign wd_zero_hi = scrub_i || sc_on;
`endif
	atg_su_scrub #(.DEPTH(DEPTH), .AW(AW)) sc (
		.clk(clk), .rst_n(rst_n), .start(scrub_sc), .on(sc_on), .a(sc_a)
	);

	wire [AW-1:0] sc_a_next;
	wire sc_a_co_unused;
	am_add #(.W(AW)) u_sc_a_next (.a(sc_a), .b({AW{1'b0}}), .ci(1'b1), .s(sc_a_next), .co(sc_a_co_unused));

`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scb_out (.I0(sc_on), .O(scrub_busy));
`else
	assign scrub_busy = sc_on;
`endif
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] t_we_c0, t_we_c1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [AW-1:0] t_wa_r0, t_wa_r1;
	reg sc_last_r;
	(* shreg_extract = "no", max_fanout = 12 *) reg [15:0] t_wd_lo_r, t_wd_hi_r;
	wire [31:0] t_wd_r = {t_wd_hi_r, t_wd_lo_r};
	wire wd_zero_b0 = (scrub_we   || (sc_on_b && en_post_lda1[6])) && en_post_lda1[0];
	wire wd_zero_b1 = (scrub_we   || (sc_on_b && en_post_lda1[7])) && en_post_lda1[1];
	wire wd_zero_b2 = (scrub_we_a || (sc_on_c && en_post_lda1[8])) && en_post_lda1[2];
	wire wd_zero_b3 = (scrub_we_a || (sc_on_c && en_post_lda1[9])) && en_post_lda1[3];
	wire sc_on_st = sc_on_d && en_post_lda1[5];
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			t_we_c0 <= 4'd0;
			t_we_c1 <= 4'd0;
			t_wa_r0 <= {AW{1'b0}};
			t_wa_r1 <= {AW{1'b0}};
			sc_last_r <= (DEPTH <= 1);
			t_wd_lo_r <= 16'd0;
			t_wd_hi_r <= 16'd0;
		end else begin
			if (scrub_we_b) begin
				t_we_c0 <= 4'hF;
				t_we_c1 <= 4'hF;
				t_wa_r0 <= {AW{1'b0}};
				t_wa_r1 <= {AW{1'b0}};
				sc_last_r <= (DEPTH <= 1);
			end else if (sc_on_st) begin
				t_wa_r0 <= sc_a_next;
				t_wa_r1 <= sc_a_next;
				if (sc_last_r) begin
					t_we_c0 <= 4'd0;
					t_we_c1 <= 4'd0;
				end else begin
					t_we_c0 <= 4'hF;
					t_we_c1 <= 4'hF;
					sc_last_r <= ({{(32-AW){1'b0}}, sc_a} == DEPTH - 2);
				end
			end else begin
				t_we_c0 <= {4{tab_we}};
				t_we_c1 <= {4{tab_we}};
				t_wa_r0 <= waddr[AW-1:0];
				t_wa_r1 <= waddr[AW-1:0];
			end
			t_wd_lo_r[7:0]  <= wd_zero_b0 ? 8'd0 : pw_data[7:0];
			t_wd_lo_r[15:8] <= wd_zero_b1 ? 8'd0 : pw_data[15:8];
			t_wd_hi_r[7:0]  <= wd_zero_b2 ? 8'd0 : pw_data[23:16];
			t_wd_hi_r[15:8] <= wd_zero_b3 ? 8'd0 : pw_data[31:24];
		end
	end

	/* The read cycle of the group being read: 0 takes a group from x_*. */
	(* max_fanout = 12 *) reg [PW-1:0] ph;
	wire [PW-1:0] ph_next;
	wire ph_co_unused;
	am_add #(.W(PW)) u_ph (.a(ph), .b({PW{1'b0}}), .ci(1'b1), .s(ph_next), .co(ph_co_unused));
	(* max_fanout = 12 *) wire x_ready_w = ph == {PW{1'b0}};
	assign x_ready = x_ready_w;
	wire mine = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_LDA && x_uop[ATG_UOP_WRD];
	(* max_fanout = 12 *) wire take = mine && x_ready_w;

	/* The group's warp, quads' primitives and immediate: from x_* in read cycle 0, then latched. */
	(* max_fanout = 12 *) reg [WARP_W-1:0] l_warp;
	(* max_fanout = 12 *) reg [GRP_W-1:0] l_grp;
	(* max_fanout = 12 *) reg [23:0] l_map;
	(* max_fanout = 12 *) reg [8:0] l_imm;
	reg [2:0] l_imm_hi;
	reg l_dyn;
	reg [NQ*5-1:0] l_xa;
	wire [WARP_W-1:0] x_warp_map0, x_warp_map1, x_warp_map2, x_warp_ctl;
`ifdef SYNTH_KINTEX7
	genvar glw;
	generate
		for (glw = 0; glw < WARP_W; glw = glw + 1) begin : g_buf_xwl
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_xwm0 (.I0(x_warp[glw]), .O(x_warp_map0[glw]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_xwm1 (.I0(x_warp[glw]), .O(x_warp_map1[glw]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_xwm2 (.I0(x_warp[glw]), .O(x_warp_map2[glw]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_xwc  (.I0(x_warp[glw]), .O(x_warp_ctl[glw]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar glw;
	generate
		for (glw = 0; glw < WARP_W; glw = glw + 1) begin : g_buf_xwl
			assign x_warp_map0[glw] = x_warp[glw];
			assign x_warp_map1[glw] = x_warp[glw];
			assign x_warp_map2[glw] = x_warp[glw];
			assign x_warp_ctl[glw] = x_warp[glw];
		end
	endgenerate
`else
	assign x_warp_map0 = x_warp;
	assign x_warp_map1 = x_warp;
	assign x_warp_map2 = x_warp;
	assign x_warp_ctl = x_warp;
`endif
	(* max_fanout = 12 *) wire [WARP_W-1:0] c_warp = x_ready_w ? x_warp_ctl : l_warp;
	(* max_fanout = 12 *) wire [GRP_W-1:0] c_grp = x_ready_w ? x_grp : l_grp;
	wire [23:0] c_map;
	genvar gmn;
	generate
		for (gmn = 0; gmn < 6; gmn = gmn + 1) begin : g_cmap_n
			wire [WARP_W-1:0] x_warp_mn = ((gmn < 2) ? x_warp_map0 : (gmn < 4) ? x_warp_map1 : x_warp_map2) & {WARP_W{en_post_lda2[gmn]}};
			wire xr_mn = x_ready_w && en_post_lda2[6 + gmn];
			reg [3:0] x_map_n;
			integer min_i;
			always @(*) begin
				x_map_n = pmap[gmn*4 +: 4];
				for (min_i = 1; min_i < NWARPS; min_i = min_i + 1)
					if (x_warp_mn == min_i[WARP_W-1:0])
						x_map_n = pmap[min_i*24 + gmn*4 +: 4];
			end
			assign c_map[gmn*4 +: 4] = xr_mn ? x_map_n : l_map[gmn*4 +: 4];
		end
	endgenerate
	(* max_fanout = 12 *) wire [8:0] c_imm = x_ready_w ? x_uop[ATG_UOP_IMM +: 9] : l_imm;
	wire [2:0] c_imm_hi = x_ready_w ? x_uop[ATG_UOP_IMM + 9 +: 3] : l_imm_hi;
	wire c_dyn = x_ready_w ? x_uop[ATG_UOP_SUB] : l_dyn;
	wire [NQ*5-1:0] c_xa;
	genvar gxq;
	generate
		for (gxq = 0; gxq < NQ; gxq = gxq + 1) begin : g_cxa
			assign c_xa[gxq*5 +: 5] = x_ready_w ? x_a[(gxq * 4) * 32 +: 5] : l_xa[gxq*5 +: 5];
		end
	endgenerate
	integer pi_q;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			ph <= {PW{1'b0}};
			l_warp <= {WARP_W{1'b0}};
			l_grp <= {GRP_W{1'b0}};
			l_imm <= 9'd0;
			l_imm_hi <= 3'd0;
			l_dyn <= 1'b0;
			l_xa <= {(NQ*5){1'b0}};
			l_map <= 24'd0;
		end else begin
			if (take) begin
				l_warp <= x_warp_ctl;
				l_grp <= x_grp;
				l_imm <= x_uop[ATG_UOP_IMM +: 9];
				l_imm_hi <= x_uop[ATG_UOP_IMM + 9 +: 3];
				l_dyn <= x_uop[ATG_UOP_SUB];
				for (pi_q = 0; pi_q < NQ; pi_q = pi_q + 1)
					l_xa[pi_q*5 +: 5] <= x_a[(pi_q * 4) * 32 +: 5];
			end
			if (take && en_post_lda2[12]) l_map[7:0]   <= c_map[7:0];
			if (take && en_post_lda2[13]) l_map[15:8]  <= c_map[15:8];
			if (take && en_post_lda2[14]) l_map[23:16] <= c_map[23:16];
			if (NR > 1 && (take || !x_ready_w))
				ph <= ph_next;
		end
	end

	(* max_fanout = 12 *) wire [31:0] rword = {25'd0, c_imm[8:2]};
	wire is_pos_w = (c_imm[8:4] == 5'd0);
	wire rword_ok = is_pos_w || (rword < 4 + VARY_WORDS);
	wire [6:0] rvary_sub;
	wire rv_bo_unused;
	am_sub #(.W(7)) u_rvary (.a(rword[6:0]), .b(7'd4), .bi(1'b0), .d(rvary_sub), .bo(rv_bo_unused));
	(* max_fanout = 12 *) wire [6:0] rvary = (rword[6:0] >= 7'd4) ? rvary_sub : 7'd0;
	/* the quad copy 0 reads: group NQ + ph NC (disjoint bits) */
	wire [31:0] qbase = ({{(32-GRP_W){1'b0}}, c_grp} * NQ) | ({{(32-PW){1'b0}}, ph} * NC);

	/* The copies: registered read address raddr_r + synchronous BRAM read rq + fabric rq_pipe (Rule 4). */
	reg [NC*32-1:0] rq, rq_pos;
	reg [NC-1:0] rq_is_pos, rq_is_pos_lo, rq_is_pos_hi;
	(* dont_touch = "true" *) reg [NC*32-1:0] rq_pipe;
	reg [NC*32-1:0] rq_pos_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rq_is_pos_r [0:NC-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rq_is_pos_b [0:NC-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [NC-1:0] rq_ok_lo, rq_ok_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rq_ok_p0, rq_ok_p1;
	genvar q;
	generate
	for (q = 0; q < NC; q = q + 1) begin : g_copy
		reg [31:0] m [0:DEPTH-1];
		reg [AW-1:0] raddr_r;
		reg rok_r;
		wire [3:0] t_we_q = (q == 0) ? t_we_c0 : t_we_c1;
		wire [AW-1:0] t_wa_q = (q == 0) ? t_wa_r0 : t_wa_r1;
		wire [31:0] qi = qbase | q;
`ifdef MUT_LDA_PHASE
		wire [31:0] qm = ({{(32-GRP_W){1'b0}}, c_grp} * NQ) | q;
		wire [2:0] pqi = qm[2:0];
`else
		wire [2:0] pqi = qi[2:0];
`endif
		/* The quad's primitive (a selection: 3 bits a quad). */
		reg [2:0] prim;
		integer pq;
		always @(*) begin
			prim = c_map[2:0];
			for (pq = 1; pq < 8; pq = pq + 1)
				if (pqi == pq[2:0])
					prim = c_map[3 * pq +: 3];
		end
		wire [4:0] vtx_static = {c_imm_hi, c_imm[1:0]};
		wire [4:0] vtx_dyn_q;
		wire vtx_dyn_co_unused;
		wire [4:0] xa_q = c_xa[((NR > 1) ? (q + ph * NC) : q)*5 +: 5];
		am_add #(.W(5)) u_vtx_dyn (.a(xa_q), .b(vtx_static), .ci(1'b0), .s(vtx_dyn_q), .co(vtx_dyn_co_unused));
		wire [4:0] rvtx_q = c_dyn ? vtx_dyn_q : vtx_static;
		wire rok_q = (rvtx_q < 5'd3) && rword_ok;
		wire [AW-1:0] raddr_next;
		wire rok_next;
		wire [WARP_W-1:0] pos_warp_next;
		wire [1:0] pos_vtx_next, pos_comp_next;
		wire pos_ok_next;
		wire [31:0] raddr;
		if (PRE_R != 0) begin : g_pre_r
			reg [WARP_W-1:0] p1_warp;
			reg [2:0] p1_prim;
			reg [1:0] p1_rvtx, p1_pos_comp;
			reg [6:0] p1_rvary;
			reg p1_rok, p1_is_pos;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					p1_warp     <= {WARP_W{1'b0}};
					p1_prim     <= 3'd0;
					p1_rvtx     <= 2'd0;
					p1_pos_comp <= 2'd0;
					p1_rvary    <= 7'd0;
					p1_rok      <= 1'b0;
					p1_is_pos   <= 1'b0;
				end else begin
					p1_warp     <= c_warp;
					p1_prim     <= prim;
					p1_rvtx     <= rvtx_q[1:0];
					p1_pos_comp <= c_imm[3:2];
					p1_rvary    <= rvary;
					p1_rok      <= rok_q && ({29'd0, prim} < PRIMS);
					p1_is_pos   <= is_pos_w;
				end
			end
			wire [AW-1:0] rx_full = tab_x(p1_warp, p1_prim);
			wire [RY_W-1:0] rx_n = rx_full[RY_W-1:0];
			wire [RY_W-1:0] ry_n;
			wire ry_co_unused;
			am_add #(.W(RY_W)) u_ry (
				.a({rx_n[RY_W-2:0], p1_rvtx[0] | p1_rvtx[1]}),
				.b(rx_n),
				.ci(p1_rvtx[1]),
				.s(ry_n),
				.co(ry_co_unused)
			);
			/* verilator lint_off WIDTHTRUNC */
			wire [AW-1:0] raddr_a = (ry_n << VL) | {{(AW > 7 ? AW - 7 : 0){1'b0}}, p1_rvary};
			/* verilator lint_on WIDTHTRUNC */
			assign raddr = {{(32-AW){1'b0}}, raddr_a};
			assign raddr_next = raddr[AW-1:0];
			assign rok_next = p1_rok;
			assign pos_warp_next = p1_warp;
			assign pos_vtx_next  = p1_rvtx;
			assign pos_comp_next = p1_pos_comp;
			assign pos_ok_next   = p1_rok && p1_is_pos;
			wire unused_rx_hi = &{1'b0, rx_full[AW-1:RY_W]};
		end else begin : g_no_pre_r
			wire [AW-1:0] rx = tab_x(c_warp, prim);
			wire [AW-1:0] ry;
			wire ry_co_unused;
			am_add #(.W(AW)) u_ry (
				.a({rx[AW-2:0], rvtx_q[0] | rvtx_q[1]}),
				.b(rx),
				.ci(rvtx_q[1]),
				.s(ry),
				.co(ry_co_unused)
			);
			/* verilator lint_off WIDTHTRUNC */
			wire [AW-1:0] raddr_a = (ry << VL) | {{(AW > 7 ? AW - 7 : 0){1'b0}}, rvary};
			/* verilator lint_on WIDTHTRUNC */
			assign raddr = {{(32-AW){1'b0}}, raddr_a};
			assign raddr_next = raddr[AW-1:0];
			assign rok_next = rok_q && {29'd0, prim} < PRIMS;
			assign pos_warp_next = c_warp;
			assign pos_vtx_next  = rvtx_q[1:0];
			assign pos_comp_next = c_imm[3:2];
			assign pos_ok_next   = rok_next && is_pos_w;
		end
		(* keep = "true", equivalent_register_removal = "no" *) reg [WARP_W-1:0] pos_warp_r0, pos_warp_r1, pos_warp_r2, pos_warp_r3;
		(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] pos_vtx_r0, pos_vtx_r1, pos_vtx_r2, pos_vtx_r3;
		(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] pos_comp_r0, pos_comp_r1, pos_comp_r2, pos_comp_r3;
		(* keep = "true", equivalent_register_removal = "no" *) reg pos_ok_r0, pos_ok_r1;
		wire [WARP_W-1:0] pw_r0_v [0:5], pw_r1_v [0:5], pw_r2_v [0:5], pw_r3_v [0:5];
		wire [1:0]        pc_r0_v [0:5], pc_r1_v [0:5], pc_r2_v [0:5], pc_r3_v [0:5];
		genvar gpv, gpw_b;
		for (gpv = 0; gpv < 6; gpv = gpv + 1) begin : g_pos_rb
`ifdef SYNTH_KINTEX7
			for (gpw_b = 0; gpw_b < WARP_W; gpw_b = gpw_b + 1) begin : g_pwb
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pw0 (.I0(pos_warp_r0[gpw_b]), .O(pw_r0_v[gpv][gpw_b]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pw1 (.I0(pos_warp_r1[gpw_b]), .O(pw_r1_v[gpv][gpw_b]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pw2 (.I0(pos_warp_r2[gpw_b]), .O(pw_r2_v[gpv][gpw_b]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pw3 (.I0(pos_warp_r3[gpw_b]), .O(pw_r3_v[gpv][gpw_b]));
			end
			for (gpw_b = 0; gpw_b < 2; gpw_b = gpw_b + 1) begin : g_pcb
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pc0 (.I0(pos_comp_r0[gpw_b]), .O(pc_r0_v[gpv][gpw_b]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pc1 (.I0(pos_comp_r1[gpw_b]), .O(pc_r1_v[gpv][gpw_b]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pc2 (.I0(pos_comp_r2[gpw_b]), .O(pc_r2_v[gpv][gpw_b]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pc3 (.I0(pos_comp_r3[gpw_b]), .O(pc_r3_v[gpv][gpw_b]));
			end
`else
			assign pw_r0_v[gpv] = pos_warp_r0; assign pw_r1_v[gpv] = pos_warp_r1;
			assign pw_r2_v[gpv] = pos_warp_r2; assign pw_r3_v[gpv] = pos_warp_r3;
			assign pc_r0_v[gpv] = pos_comp_r0; assign pc_r1_v[gpv] = pos_comp_r1;
			assign pc_r2_v[gpv] = pos_comp_r2; assign pc_r3_v[gpv] = pos_comp_r3;
`endif
		end
		wire [3:0] p_lo0_l = (pos_vtx_r0 == 2'd0) ? pos_tab_lo0[pw_r0_v[0]][0][pc_r0_v[0]][3:0] : (pos_vtx_r0 == 2'd1) ? pos_tab_lo0[pw_r0_v[1]][1][pc_r0_v[1]][3:0] : pos_tab_lo0[pw_r0_v[2]][2][pc_r0_v[2]][3:0];
		wire [3:0] p_lo0_h = (pos_vtx_r0 == 2'd0) ? pos_tab_lo0[pw_r0_v[3]][0][pc_r0_v[3]][7:4] : (pos_vtx_r0 == 2'd1) ? pos_tab_lo0[pw_r0_v[4]][1][pc_r0_v[4]][7:4] : pos_tab_lo0[pw_r0_v[5]][2][pc_r0_v[5]][7:4];
		wire [3:0] p_lo1_l = (pos_vtx_r1 == 2'd0) ? pos_tab_lo1[pw_r1_v[0]][0][pc_r1_v[0]][3:0] : (pos_vtx_r1 == 2'd1) ? pos_tab_lo1[pw_r1_v[1]][1][pc_r1_v[1]][3:0] : pos_tab_lo1[pw_r1_v[2]][2][pc_r1_v[2]][3:0];
		wire [3:0] p_lo1_h = (pos_vtx_r1 == 2'd0) ? pos_tab_lo1[pw_r1_v[3]][0][pc_r1_v[3]][7:4] : (pos_vtx_r1 == 2'd1) ? pos_tab_lo1[pw_r1_v[4]][1][pc_r1_v[4]][7:4] : pos_tab_lo1[pw_r1_v[5]][2][pc_r1_v[5]][7:4];
		wire [3:0] p_hi0_l = (pos_vtx_r2 == 2'd0) ? pos_tab_hi0[pw_r2_v[0]][0][pc_r2_v[0]][3:0] : (pos_vtx_r2 == 2'd1) ? pos_tab_hi0[pw_r2_v[1]][1][pc_r2_v[1]][3:0] : pos_tab_hi0[pw_r2_v[2]][2][pc_r2_v[2]][3:0];
		wire [3:0] p_hi0_h = (pos_vtx_r2 == 2'd0) ? pos_tab_hi0[pw_r2_v[3]][0][pc_r2_v[3]][7:4] : (pos_vtx_r2 == 2'd1) ? pos_tab_hi0[pw_r2_v[4]][1][pc_r2_v[4]][7:4] : pos_tab_hi0[pw_r2_v[5]][2][pc_r2_v[5]][7:4];
		wire [3:0] p_hi1_l = (pos_vtx_r3 == 2'd0) ? pos_tab_hi1[pw_r3_v[0]][0][pc_r3_v[0]][3:0] : (pos_vtx_r3 == 2'd1) ? pos_tab_hi1[pw_r3_v[1]][1][pc_r3_v[1]][3:0] : pos_tab_hi1[pw_r3_v[2]][2][pc_r3_v[2]][3:0];
		wire [3:0] p_hi1_h = (pos_vtx_r3 == 2'd0) ? pos_tab_hi1[pw_r3_v[3]][0][pc_r3_v[3]][7:4] : (pos_vtx_r3 == 2'd1) ? pos_tab_hi1[pw_r3_v[4]][1][pc_r3_v[4]][7:4] : pos_tab_hi1[pw_r3_v[5]][2][pc_r3_v[5]][7:4];
		always @(posedge clk) begin
			if (t_we_q[0]) m[t_wa_q][7:0]   <= t_wd_r[7:0];
			if (t_we_q[1]) m[t_wa_q][15:8]  <= t_wd_r[15:8];
			if (t_we_q[2]) m[t_wa_q][23:16] <= t_wd_r[23:16];
			if (t_we_q[3]) m[t_wa_q][31:24] <= t_wd_r[31:24];
			rq[32 * q +: 32] <= m[raddr_r];
			rq_pos[32 * q + 0  +: 8] <= {p_lo0_h, p_lo0_l};
			rq_pos[32 * q + 8  +: 8] <= {p_lo1_h, p_lo1_l};
			rq_pos[32 * q + 16 +: 8] <= {p_hi0_h, p_hi0_l};
			rq_pos[32 * q + 24 +: 8] <= {p_hi1_h, p_hi1_l};
			rq_is_pos_lo[q] <= pos_ok_r0;
			rq_is_pos_hi[q] <= pos_ok_r1;
		end
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				raddr_r <= {AW{1'b0}};
				rok_r <= 1'b0;
				pos_warp_r0 <= {WARP_W{1'b0}}; pos_warp_r1 <= {WARP_W{1'b0}}; pos_warp_r2 <= {WARP_W{1'b0}}; pos_warp_r3 <= {WARP_W{1'b0}};
				pos_vtx_r0  <= 2'd0; pos_vtx_r1 <= 2'd0; pos_vtx_r2 <= 2'd0; pos_vtx_r3 <= 2'd0;
				pos_comp_r0 <= 2'd0; pos_comp_r1 <= 2'd0; pos_comp_r2 <= 2'd0; pos_comp_r3 <= 2'd0;
				pos_ok_r0 <= 1'b0; pos_ok_r1 <= 1'b0;
				rq_ok_lo[q] <= 1'b0;
				rq_ok_hi[q] <= 1'b0;
			end else begin
				raddr_r <= raddr_next;
				rok_r <= rok_next;
				pos_warp_r0 <= pos_warp_next; pos_warp_r1 <= pos_warp_next; pos_warp_r2 <= pos_warp_next; pos_warp_r3 <= pos_warp_next;
				pos_vtx_r0  <= pos_vtx_next;  pos_vtx_r1  <= pos_vtx_next;  pos_vtx_r2  <= pos_vtx_next;  pos_vtx_r3  <= pos_vtx_next;
				pos_comp_r0 <= pos_comp_next; pos_comp_r1 <= pos_comp_next; pos_comp_r2 <= pos_comp_next; pos_comp_r3 <= pos_comp_next;
				pos_ok_r0 <= pos_ok_next; pos_ok_r1 <= pos_ok_next;
				rq_ok_lo[q] <= rok_r;
				rq_ok_hi[q] <= rok_r;
			end
		end
		wire unused_q = &{1'b0, qi, raddr};
	end
	endgenerate

	always @(posedge clk) begin : g_rq_pipe
		integer g_rqp;
		for (g_rqp = 0; g_rqp < NC; g_rqp = g_rqp + 1) begin
			rq_pipe[32 * g_rqp +: 32] <= rq[32 * g_rqp +: 32];
			rq_pos_r[32 * g_rqp +: 32] <= rq_pos[32 * g_rqp +: 32];
			rq_is_pos_r[g_rqp][7:0]  <= {8{rq_is_pos_lo[g_rqp]}};
			rq_is_pos_r[g_rqp][15:8] <= {8{rq_is_pos_hi[g_rqp]}};
			rq_is_pos_b[g_rqp][7:0]  <= {8{rq_is_pos_lo[g_rqp]}};
			rq_is_pos_b[g_rqp][15:8] <= {8{rq_is_pos_hi[g_rqp]}};
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			rq_ok_p0 <= 16'd0;
			rq_ok_p1 <= 16'd0;
		end else begin
			rq_ok_p0[7:0]  <= {8{rq_ok_lo[0]}};
			rq_ok_p0[15:8] <= {8{rq_ok_hi[0]}};
			if (NC > 1) begin
				rq_ok_p1[7:0]  <= {8{rq_ok_lo[(NC > 1) ? 1 : 0]}};
				rq_ok_p1[15:8] <= {8{rq_ok_hi[(NC > 1) ? 1 : 0]}};
			end
		end
	end

	/* The reads of a group gathered: read cycle p's data is in rq_pipe 3 cycles after ph. */
	(* shreg_extract = "no", max_fanout = 12 *) reg [PW-1:0] rph_p1, rph_d1, rph_d2, rph;
	always @(posedge clk or posedge rst_p)
		if (rst_p) begin
			rph_p1 <= {PW{1'b0}};
			rph_d1 <= {PW{1'b0}};
			rph_d2 <= {PW{1'b0}};
			rph    <= {PW{1'b0}};
		end else begin
			rph_p1 <= ph;
			rph_d1 <= (PRE_R != 0) ? rph_p1 : ph;
			rph_d2 <= rph_d1;
			rph    <= rph_d2;
		end
	wire [DW-1:0] y;	/* the group's data in the cycle of its last read's */
	genvar c, gs;
	generate
	for (c = 0; c < NC; c = c + 1) begin : g_last
		wire [127:0] rq_rep = {4{rq_pipe[32 * c +: 32]}};
		wire [127:0] rq_pos_rep = {4{rq_pos_r[32 * c +: 32]}};
		for (gs = 0; gs < 16; gs = gs + 1) begin : g_last_sl
			wire rq_ok_b = (c == 0) ? rq_ok_p0[gs] : rq_ok_p1[gs];
			wire [7:0] rq_sel_b = rq_is_pos_r[c][gs] ? rq_pos_rep[gs * 8 +: 8] : rq_rep[gs * 8 +: 8];
			assign y[128 * ((NR - 1) * NC + c) + gs * 8 +: 8] = rq_ok_b ? rq_sel_b : 8'd0;
		end
	end
	if (NR > 1) begin : g_buf
		/* the earlier read cycles' data, held until the last */
		wire [128*NC*(NR-1)-1:0] ybuf;
		genvar p;
		for (p = 0; p < NR - 1; p = p + 1) begin : g_ph
			localparam [PW-1:0] PV = p;
			for (c = 0; c < NC; c = c + 1) begin : g_c
				wire [127:0] rq_rep_b = {4{rq_pipe[32 * c +: 32]}};
				wire [127:0] rq_pos_rep_b = {4{rq_pos_r[32 * c +: 32]}};
				for (gs = 0; gs < 16; gs = gs + 1) begin : g_ybuf_sl
					wire ybuf_we_s = (rph == PV) && en_post_lda1[gs];
					wire ybuf_ok_s = (c == 0) ? rq_ok_p0[gs] : rq_ok_p1[gs];
					wire [7:0] rq_sel_y = rq_is_pos_b[c][gs] ? rq_pos_rep_b[gs * 8 +: 8] : rq_rep_b[gs * 8 +: 8];
					(* shreg_extract = "no" *) reg [7:0] ybuf_sl_r;
					always @(posedge clk)
						if (ybuf_we_s)
							ybuf_sl_r <= ybuf_ok_s ? rq_sel_y : 8'd0;
					assign ybuf[128 * (p * NC + c) + gs * 8 +: 8] = ybuf_sl_r;
				end
			end
		end
		assign y[128*NC*(NR-1)-1:0] = ybuf;
	end else begin : g_nobuf
		wire unused_rph = &{1'b0, rph_d1, rph_d2, rph};
	end
	endgenerate

	/* SHORT_LAT stages of the group's control; stage 0 is registered from x_*. */
	localparam integer N_PVS = (DW / 8 + 7) / 8;
	(* shreg_extract = "no", max_fanout = 12 *) reg [SHORT_LAT-1:0] pipe_v;
	(* shreg_extract = "no", keep = "true" *) reg [7:0] pipe_v_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_PVS-1:0] pipe_v_s;
	(* keep = "true", equivalent_register_removal = "no" *) reg [DW/8-1:0] pv_sl_r;
	(* shreg_extract = "no", max_fanout = 12 *) reg [EW-2:0] pipe_d [0:SHORT_LAT-1];
	integer k, kpvs;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			pipe_v <= {SHORT_LAT{1'b0}};
			pipe_v_rep <= 8'd0;
			pipe_v_s <= {N_PVS{1'b0}};
			pv_sl_r <= {(DW/8){1'b0}};
		end else begin
			pipe_v[0] <= take;
			for (k = 1; k < SHORT_LAT; k = k + 1)
				pipe_v[k] <= pipe_v[k-1];
			pipe_v_rep <= (SHORT_LAT > 1) ? {8{pipe_v[SHORT_LAT-2]}} : {8{take}};
			if (SHORT_LAT > 3)
				pipe_v_s <= {N_PVS{pipe_v[SHORT_LAT-4]}};
			else if (SHORT_LAT > 2)
				pipe_v_s <= {N_PVS{pipe_v[SHORT_LAT-3]}};
			else
				pipe_v_s <= {N_PVS{take}};
			for (kpvs = 0; kpvs < DW / 8; kpvs = kpvs + 1)
				pv_sl_r[kpvs] <= pipe_v_s[kpvs / 8];
		end
	end
	always @(posedge clk) begin
		pipe_d[0] <= {x_warp_ctl, x_grp, x_uop[ATG_UOP_RD +: 7], x_mask[NPHYS-1:0]};
		for (k = 1; k < SHORT_LAT; k = k + 1)
			pipe_d[k] <= pipe_d[k-1];
	end

	/* The data, NR+2 cycles after the take, through LD stages. */
	wire [DW-1:0] y_final;
	generate
	if (LD > 0) begin : g_dp
		wire [DW-1:0] dp_out;
		genvar gdps;
		for (gdps = 0; gdps < DW / 8; gdps = gdps + 1) begin : g_dp_sl
			wire pv_sl = pv_sl_r[gdps];
			(* shreg_extract = "no" *) reg [7:0] dp_sl [0:LD-1];
			integer kd;
			always @(posedge clk) begin
				if (LD == 1) begin
					dp_sl[0] <= pv_sl ? y[gdps*8 +: 8] : 8'd0;
				end else begin
					dp_sl[0] <= y[gdps*8 +: 8];
					for (kd = 1; kd < LD - 1; kd = kd + 1)
						dp_sl[kd] <= dp_sl[kd-1];
					dp_sl[LD-1] <= pv_sl ? dp_sl[LD-2] : 8'd0;
				end
			end
			assign dp_out[gdps*8 +: 8] = dp_sl[LD-1];
		end
		assign y_final = dp_out;
	end else begin : g_nodp
		assign y_final = y;
	end
	endgenerate

	wire [EW-1:0] o = {pipe_v[SHORT_LAT-1], pipe_d[SHORT_LAT-1]};
	assign s_valid = o[EW-1];
	assign s_valid_rep = pipe_v_rep;
	assign s_warp = o[EW-2 -: WARP_W];
	assign s_grp = o[EW-2-WARP_W -: GRP_W];
	assign s_rd = o[EW-2-WARP_W-GRP_W -: 7];
	assign s_lanes = o[NPHYS-1:0];
	generate
	if (LD > 0) begin : g_sd_direct
		assign s_data = y_final;
	end else begin : g_sd_mux
		(* dont_touch = "true" *) wire [NPHYS*2-1:0] s_val_sl;
		for (gs = 0; gs < NPHYS*2; gs = gs + 1) begin : g_sd_sl
			assign s_val_sl[gs] = o[EW-1];
			assign s_data[gs*16 +: 16] = s_val_sl[gs] ? y_final[gs*16 +: 16] : 16'd0;
		end
	end
	endgenerate

	wire unused_ok = &{1'b0, x_last, x_sbe, x_pc, x_a, x_b, x_c, x_mask[2*NPHYS-1:NPHYS],
		x_info, x_uop, waddr, qbase, rvary, sc_a_co_unused};
endmodule

`default_nettype wire
