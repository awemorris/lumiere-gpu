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
`ifdef CFG_HAS_STG
	input wire [3:0] pw_wmask,
	input wire [127:0] pw_data,
`else
	input wire [31:0] pw_data,
`endif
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
	localparam NW_W = (NWARPS > 1) ? $clog2(NWARPS) : 1;
	localparam SIDE_IN_FREE = ((PRIMS * VARY_WORDS) >= 16 && NWARPS >= 2) ? 1 : 0;
	localparam MEM_AW = SIDE_IN_FREE ? AW : (AW + 1);
	localparam MEM_DEPTH = (1 << MEM_AW);
	/* verilator lint_off WIDTHTRUNC */
	localparam [MEM_AW-1:0] SIDE_BASE = SIDE_IN_FREE ? DEPTH[MEM_AW-1:0] : (1 << AW);
	/* verilator lint_on WIDTHTRUNC */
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

	/* The primitive maps and sideband valid flags (pos/layer/vp stored in upper BRAM slots). */
	wire rst_p = !rst_n;
	wire scrub_i = scrub;
	wire [NWARPS*24-1:0] pmap;
	wire map_we = pw_we && pw_addr == 12'hFFF;
	wire pos_we = pw_we && (pw_addr[11:4] == 8'hF0) && (pw_addr[3:2] < 2'd3);
	wire layer_we = pw_we && (pw_addr == 12'hF44);
	wire vp_we    = pw_we && (pw_addr == 12'hF45);
	wire pw_warp_ok = ({{(32-WARP_W){1'b0}}, pw_warp} < NWARPS);
	wire side_we = (pos_we || layer_we || vp_we) && pw_warp_ok;
	wire [3:0] w_side_off = layer_we ? 4'd12 : vp_we ? 4'd13 : pw_addr[3:0];
	wire [31:0] w_side_idx32 = {{(32-NW_W-4){1'b0}}, pw_warp[NW_W-1:0], w_side_off};
	wire [MEM_AW-1:0] w_side_addr = SIDE_BASE | w_side_idx32[MEM_AW-1:0];
	reg [NWARPS*16-1:0] side_vld;
	integer pi_c2;
	genvar gpm;
	generate
		for (gpm = 0; gpm < NWARPS; gpm = gpm + 1) begin : g_pmap_w
			wire pm_we_b0 = map_we && (pw_warp == gpm[WARP_W-1:0]);
			wire pm_we_b1 = map_we && (pw_warp == gpm[WARP_W-1:0]);
			wire pm_we_b2 = map_we && (pw_warp == gpm[WARP_W-1:0]);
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
	wire sc_on;
`ifdef CFG_HAS_STG
	localparam SC_DEPTH = DEPTH / 4;
	localparam SC_AW = AW - 2;
	wire [SC_AW-1:0] sc_a;
`else
	localparam SC_DEPTH = DEPTH;
	localparam SC_AW = AW;
	wire [SC_AW-1:0] sc_a;
`endif

	wire scrub_sc, scrub_we, wd_zero_lo, wd_zero_hi;
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'b10)) u_scsc  (.I0(scrub_i),           .O(scrub_sc));
	LUT1 #(.INIT(2'b10)) u_scwe  (.I0(scrub_i),           .O(scrub_we));
	LUT1 #(.INIT(2'b10)) u_wdzl  (.I0(scrub_we || sc_on), .O(wd_zero_lo));
	LUT1 #(.INIT(2'b10)) u_wdzh  (.I0(scrub_we || sc_on), .O(wd_zero_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign scrub_sc = scrub_i;
	assign scrub_we = scrub_i;
	assign wd_zero_lo = scrub_we || sc_on;
	assign wd_zero_hi = scrub_we || sc_on;
`else
	assign scrub_sc   = scrub_i;
	assign scrub_we   = scrub_i;
	assign wd_zero_lo = scrub_i || sc_on;
	assign wd_zero_hi = scrub_i || sc_on;
`endif
	atg_su_scrub #(.DEPTH(SC_DEPTH), .AW(SC_AW)) sc (
		.clk(clk), .rst_n(rst_n), .start(scrub_sc), .on(sc_on), .a(sc_a)
	);

	wire [SC_AW-1:0] sc_a_next;
	wire sc_a_co_unused;
	am_add #(.W(SC_AW)) u_sc_a_next (.a(sc_a), .b({SC_AW{1'b0}}), .ci(1'b1), .s(sc_a_next), .co(sc_a_co_unused));
	wire [31:0] sc_a_next32 = {{(32-SC_AW){1'b0}}, sc_a_next};

	assign scrub_busy = sc_on;
	wire bram_we = tab_we || side_we;
	wire [MEM_AW-1:0] bram_waddr = side_we ? w_side_addr : waddr[MEM_AW-1:0];
`ifdef CFG_HAS_STG
	reg [3:0] t_we_c0, t_we_c1;
	reg [MEM_AW-3:0] t_wa_r0, t_wa_r1;
	reg [3:0] t_side_we_r;
	reg [NW_W-1:0] t_side_warp_r;
	reg [1:0] t_side_off_r;
	reg sc_last_r;
	reg [127:0] t_wd_r;
	wire wd_zero_b0 = (scrub_i || (sc_on));
	wire sc_on_st = sc_on;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			t_we_c0 <= 4'd0;
			t_we_c1 <= 4'd0;
			t_wa_r0 <= {(MEM_AW-2){1'b0}};
			t_wa_r1 <= {(MEM_AW-2){1'b0}};
			t_side_we_r <= 4'd0;
			t_side_warp_r <= {NW_W{1'b0}};
			t_side_off_r <= 2'd0;
			sc_last_r <= (SC_DEPTH <= 1);
			t_wd_r <= 128'd0;
		end else begin
			if (scrub_we) begin
				t_we_c0 <= 4'hF;
				t_we_c1 <= 4'hF;
				t_wa_r0 <= {(MEM_AW-2){1'b0}};
				t_wa_r1 <= {(MEM_AW-2){1'b0}};
				t_side_we_r <= 4'd0;
				sc_last_r <= (SC_DEPTH <= 1);
			end else if (sc_on_st) begin
				t_wa_r0 <= sc_a_next32[MEM_AW-3:0];
				t_wa_r1 <= sc_a_next32[MEM_AW-3:0];
				t_side_we_r <= 4'd0;
				if (sc_last_r) begin
					t_we_c0 <= 4'd0;
					t_we_c1 <= 4'd0;
				end else begin
					t_we_c0 <= 4'hF;
					t_we_c1 <= 4'hF;
					sc_last_r <= ({{(32-SC_AW){1'b0}}, sc_a} == SC_DEPTH - 2);
				end
			end else begin
				t_we_c0 <= bram_we ? pw_wmask : 4'd0;
				t_we_c1 <= bram_we ? pw_wmask : 4'd0;
				t_wa_r0 <= bram_waddr[MEM_AW-1:2];
				t_wa_r1 <= bram_waddr[MEM_AW-1:2];
				t_side_we_r <= side_we ? pw_wmask : 4'd0;
				t_side_warp_r <= pw_warp[NW_W-1:0];
				t_side_off_r <= w_side_idx32[3:2];
			end
			t_wd_r <= wd_zero_b0 ? 128'd0 : pw_data;
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p)
			side_vld <= {(NWARPS*16){1'b0}};
		else if (scrub_i)
			side_vld <= {(NWARPS*16){1'b0}};
		else begin
			if (t_side_we_r[0]) side_vld[{t_side_warp_r, t_side_off_r, 2'd0}] <= 1'b1;
			if (t_side_we_r[1]) side_vld[{t_side_warp_r, t_side_off_r, 2'd1}] <= 1'b1;
			if (t_side_we_r[2]) side_vld[{t_side_warp_r, t_side_off_r, 2'd2}] <= 1'b1;
			if (t_side_we_r[3]) side_vld[{t_side_warp_r, t_side_off_r, 2'd3}] <= 1'b1;
		end
	end
`else
	reg [3:0] t_we_c0, t_we_c1;
	reg [MEM_AW-1:0] t_wa_r0, t_wa_r1;
	reg t_side_we_r;
	reg sc_last_r;
	reg [15:0] t_wd_lo_r, t_wd_hi_r;
	wire [31:0] t_wd_r = {t_wd_hi_r, t_wd_lo_r};
	wire wd_zero_b0 = (scrub_i || (sc_on));
	wire wd_zero_b1 = (scrub_i || (sc_on));
	wire wd_zero_b2 = (scrub_i || (sc_on));
	wire wd_zero_b3 = (scrub_i || (sc_on));
	wire sc_on_st = sc_on;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			t_we_c0 <= 4'd0;
			t_we_c1 <= 4'd0;
			t_wa_r0 <= {MEM_AW{1'b0}};
			t_wa_r1 <= {MEM_AW{1'b0}};
			t_side_we_r <= 1'b0;
			sc_last_r <= (DEPTH <= 1);
			t_wd_lo_r <= 16'd0;
			t_wd_hi_r <= 16'd0;
		end else begin
			if (scrub_we) begin
				t_we_c0 <= 4'hF;
				t_we_c1 <= 4'hF;
				t_wa_r0 <= {MEM_AW{1'b0}};
				t_wa_r1 <= {MEM_AW{1'b0}};
				t_side_we_r <= 1'b0;
				sc_last_r <= (DEPTH <= 1);
			end else if (sc_on_st) begin
				t_wa_r0 <= sc_a_next32[MEM_AW-1:0];
				t_wa_r1 <= sc_a_next32[MEM_AW-1:0];
				t_side_we_r <= 1'b0;
				if (sc_last_r) begin
					t_we_c0 <= 4'd0;
					t_we_c1 <= 4'd0;
				end else begin
					t_we_c0 <= 4'hF;
					t_we_c1 <= 4'hF;
					sc_last_r <= ({{(32-AW){1'b0}}, sc_a} == DEPTH - 2);
				end
			end else begin
				t_we_c0 <= {4{bram_we}};
				t_we_c1 <= {4{bram_we}};
				t_wa_r0 <= bram_waddr;
				t_wa_r1 <= bram_waddr;
				t_side_we_r <= side_we;
			end
			t_wd_lo_r[7:0]  <= wd_zero_b0 ? 8'd0 : pw_data[7:0];
			t_wd_lo_r[15:8] <= wd_zero_b1 ? 8'd0 : pw_data[15:8];
			t_wd_hi_r[7:0]  <= wd_zero_b2 ? 8'd0 : pw_data[23:16];
			t_wd_hi_r[15:8] <= wd_zero_b3 ? 8'd0 : pw_data[31:24];
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p)
			side_vld <= {(NWARPS*16){1'b0}};
		else if (scrub_i)
			side_vld <= {(NWARPS*16){1'b0}};
		else if (t_side_we_r)
			side_vld[t_wa_r0[NW_W+3:0]] <= 1'b1;
	end
`endif

	/* The read cycle of the group being read: 0 takes a group from x_*. */
	reg [PW-1:0] ph;
	wire [PW-1:0] ph_next;
	wire ph_co_unused;
	am_add #(.W(PW)) u_ph (.a(ph), .b({PW{1'b0}}), .ci(1'b1), .s(ph_next), .co(ph_co_unused));
	wire x_ready_w = ph == {PW{1'b0}};
	assign x_ready = x_ready_w;
	wire mine = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_LDA && x_uop[ATG_UOP_WRD];
	wire take = mine && x_ready_w;

	/* The group's warp, quads' primitives and immediate: from x_* in read cycle 0, then latched. */
	reg [WARP_W-1:0] l_warp;
	reg [GRP_W-1:0] l_grp;
	reg [23:0] l_map;
	reg [8:0] l_imm;
	reg [2:0] l_imm_hi;
	reg l_dyn;
	reg [NQ*5-1:0] l_xa;
	wire [WARP_W-1:0] x_warp_map, x_warp_ctl;
`ifdef SYNTH_KINTEX7
	genvar glw;
	generate
		for (glw = 0; glw < WARP_W; glw = glw + 1) begin : g_buf_xwl
			LUT1 #(.INIT(2'b10)) u_b_xwm (.I0(x_warp[glw]), .O(x_warp_map[glw]));
			LUT1 #(.INIT(2'b10)) u_b_xwc (.I0(x_warp[glw]), .O(x_warp_ctl[glw]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar glw;
	generate
		for (glw = 0; glw < WARP_W; glw = glw + 1) begin : g_buf_xwl
			assign x_warp_map[glw] = x_warp[glw];
			assign x_warp_ctl[glw] = x_warp[glw];
		end
	endgenerate
`else
	assign x_warp_map = x_warp;
	assign x_warp_ctl = x_warp;
`endif
	wire [WARP_W-1:0] c_warp = x_ready_w ? x_warp_ctl : l_warp;
	wire [GRP_W-1:0] c_grp = x_ready_w ? x_grp : l_grp;
	wire [23:0] c_map;
	genvar gmn;
	generate
		for (gmn = 0; gmn < 6; gmn = gmn + 1) begin : g_cmap_n
			wire [WARP_W-1:0] x_warp_mn = x_warp_map;
			wire xr_mn = x_ready_w;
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
	wire [8:0] c_imm = x_ready_w ? x_uop[ATG_UOP_IMM +: 9] : l_imm;
	wire [2:0] c_imm_hi = x_ready_w ? x_uop[ATG_UOP_IMM + 9 +: 3] : l_imm_hi;
	wire c_dyn = x_ready_w ? x_uop[ATG_UOP_SUB] : l_dyn;
	wire [NQ*5-1:0] c_xa;
	genvar gxq;
	generate
		for (gxq = 0; gxq < NQ; gxq = gxq + 1) begin : g_cxa
			assign c_xa[gxq*5 +: 5] = x_ready_w ? x_a[(gxq * 4) * 32 +: 5] : l_xa[gxq*5 +: 5];
		end
	endgenerate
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
				for (pi_c2 = 0; pi_c2 < NQ; pi_c2 = pi_c2 + 1)
					l_xa[pi_c2*5 +: 5] <= x_a[(pi_c2 * 4) * 32 +: 5];
			end
			if (take) l_map[7:0]   <= c_map[7:0];
			if (take) l_map[15:8]  <= c_map[15:8];
			if (take) l_map[23:16] <= c_map[23:16];
			if (NR > 1 && (take || !x_ready_w))
				ph <= ph_next;
		end
	end

	wire [31:0] rword = {25'd0, c_imm[8:2]};
	wire is_pos_w   = (c_imm[8:4] == 5'd0);
	wire is_layer_w = (c_imm[8:2] == 7'd68);
	wire is_vp_w    = (c_imm[8:2] == 7'd69);
	wire is_hdr_w   = is_layer_w || is_vp_w;
	wire rword_ok   = is_pos_w || is_hdr_w || (rword < 4 + VARY_WORDS);
	wire [6:0] rvary_sub;
	wire rv_bo_unused;
	am_sub #(.W(7)) u_rvary (.a(rword[6:0]), .b(7'd4), .bi(1'b0), .d(rvary_sub), .bo(rv_bo_unused));
	wire [6:0] rvary = (rword[6:0] >= 7'd4) ? rvary_sub : 7'd0;
	/* the quad copy 0 reads: group NQ + ph NC (disjoint bits) */
	wire [31:0] qbase = ({{(32-GRP_W){1'b0}}, c_grp} * NQ) | ({{(32-PW){1'b0}}, ph} * NC);

	/* The copies: registered read address raddr_r + synchronous BRAM read rq + fabric rq_pipe (Rule 4). */
`ifndef CFG_HAS_STG
	reg [NC*32-1:0] rq;
`endif
	reg [NC*32-1:0] rq_pipe;
	reg [NC-1:0] rq_ok_r, rq_ok_p;
	genvar q;
	generate
	for (q = 0; q < NC; q = q + 1) begin : g_copy
`ifdef CFG_HAS_STG
		wire [3:0] t_we_q = (q == 0) ? t_we_c0 : t_we_c1;
		wire [MEM_AW-3:0] t_wa_q = (q == 0) ? t_wa_r0 : t_wa_r1;
		reg [MEM_AW-1:0] raddr_r;
		reg [1:0] rbank_r;
		reg rok_r;
		reg r_is_side;
`else
		(* ram_style = "block" *) reg [31:0] m [0:MEM_DEPTH-1];
		reg [MEM_AW-1:0] raddr_r;
		reg rok_r;
		reg r_is_side;
		wire [3:0] t_we_q = (q == 0) ? t_we_c0 : t_we_c1;
		wire [MEM_AW-1:0] t_wa_q = (q == 0) ? t_wa_r0 : t_wa_r1;
`endif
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
		wire rok_q = (is_hdr_w || (rvtx_q < 5'd3)) && rword_ok;
		wire c_is_side = is_pos_w || is_hdr_w;
		wire [3:0] c_side_off = is_layer_w ? 4'd12 : is_vp_w ? 4'd13 : {rvtx_q[1:0], c_imm[3:2]};
		wire [MEM_AW-1:0] raddr_next;
		wire rok_next;
		wire is_side_next;
		wire [31:0] raddr;
		if (PRE_R != 0) begin : g_pre_r
			reg [WARP_W-1:0] p1_warp;
			reg [2:0] p1_prim;
			reg [1:0] p1_rvtx;
			reg [3:0] p1_side_off;
			reg [6:0] p1_rvary;
			reg p1_rok;
			reg p1_is_side;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					p1_warp     <= {WARP_W{1'b0}};
					p1_prim     <= 3'd0;
					p1_rvtx     <= 2'd0;
					p1_side_off <= 4'd0;
					p1_rvary    <= 7'd0;
					p1_rok      <= 1'b0;
					p1_is_side  <= 1'b0;
				end else begin
					p1_warp     <= c_warp;
					p1_prim     <= prim;
					p1_rvtx     <= rvtx_q[1:0];
					p1_side_off <= c_side_off;
					p1_rvary    <= rvary;
					p1_rok      <= is_hdr_w ? 1'b1 : (rok_q && ({29'd0, prim} < PRIMS));
					p1_is_side  <= c_is_side;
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
			wire [31:0] r_side_idx32 = {{(32-NW_W-4){1'b0}}, p1_warp[NW_W-1:0], p1_side_off};
			wire [MEM_AW-1:0] r_side_addr = SIDE_BASE | r_side_idx32[MEM_AW-1:0];
			wire p1_warp_ok = ({{(32-WARP_W){1'b0}}, p1_warp} < NWARPS);
			assign raddr = {{(32-AW){1'b0}}, raddr_a};
			assign raddr_next = p1_is_side ? r_side_addr : raddr[MEM_AW-1:0];
			assign rok_next = p1_rok && (!p1_is_side || p1_warp_ok);
			assign is_side_next = p1_is_side;
			wire unused_rx_hi = &{1'b0, rx_full[AW-1:RY_W], r_side_idx32[31:MEM_AW]};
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
			wire [31:0] r_side_idx32 = {{(32-NW_W-4){1'b0}}, c_warp[NW_W-1:0], c_side_off};
			wire [MEM_AW-1:0] r_side_addr = SIDE_BASE | r_side_idx32[MEM_AW-1:0];
			wire c_warp_ok = ({{(32-WARP_W){1'b0}}, c_warp} < NWARPS);
			assign raddr = {{(32-AW){1'b0}}, raddr_a};
			assign raddr_next = c_is_side ? r_side_addr : raddr[MEM_AW-1:0];
			assign rok_next = (is_hdr_w ? 1'b1 : (rok_q && ({29'd0, prim} < PRIMS))) && (!c_is_side || c_warp_ok);
			assign is_side_next = c_is_side;
			wire unused_rs_hi = &{1'b0, r_side_idx32[31:MEM_AW]};
		end
`ifdef CFG_HAS_STG
		reg [31:0] rq_b [0:3];
		genvar gb;
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_bank
			(* ram_style = "block" *) reg [31:0] m_b [0:(MEM_DEPTH/4)-1];
			always @(posedge clk) begin
				if (t_we_q[gb])
					m_b[t_wa_q] <= t_wd_r[gb*32 +: 32];
				rq_b[gb] <= m_b[raddr_r[MEM_AW-1:2]];
			end
		end
		always @(posedge clk) begin
			rbank_r <= raddr_r[1:0];
			rq_pipe[32 * q +: 32] <= rq_b[rbank_r];
		end
`else
		always @(posedge clk) begin
			if (t_we_q[0]) m[t_wa_q][7:0]   <= t_wd_r[7:0];
			if (t_we_q[1]) m[t_wa_q][15:8]  <= t_wd_r[15:8];
			if (t_we_q[2]) m[t_wa_q][23:16] <= t_wd_r[23:16];
			if (t_we_q[3]) m[t_wa_q][31:24] <= t_wd_r[31:24];
			rq[32 * q +: 32] <= m[raddr_r];
		end
`endif
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				raddr_r <= {MEM_AW{1'b0}};
				rok_r <= 1'b0;
				r_is_side <= 1'b0;
				rq_ok_r[q] <= 1'b0;
			end else begin
				raddr_r <= raddr_next;
				rok_r <= rok_next;
				r_is_side <= is_side_next;
				rq_ok_r[q] <= rok_r && (!r_is_side || side_vld[raddr_r[NW_W+3:0]]);
			end
		end
		wire unused_q = &{1'b0, qi, raddr};
	end
	endgenerate

`ifndef CFG_HAS_STG
	always @(posedge clk)
		rq_pipe <= rq;
`endif

	always @(posedge clk or posedge rst_p) begin
		if (rst_p)
			rq_ok_p <= {NC{1'b0}};
		else
			rq_ok_p <= rq_ok_r;
	end

	/* The reads of a group gathered per quad (32b each); replicate to 4 lanes at the output. */
	reg [PW-1:0] rph_p1, rph_d1, rph_d2, rph;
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
	wire [NQ*32-1:0] y_q;
	genvar c, gq;
	generate
	for (c = 0; c < NC; c = c + 1) begin : g_last
		assign y_q[32 * ((NR - 1) * NC + c) +: 32] = rq_ok_p[c] ? rq_pipe[32 * c +: 32] : 32'd0;
	end
	if (NR > 1) begin : g_buf
		/* the earlier read cycles' data, held until the last (32b per quad) */
		wire [32*NC*(NR-1)-1:0] ybuf_q;
		genvar p;
		for (p = 0; p < NR - 1; p = p + 1) begin : g_ph
			localparam [PW-1:0] PV = p;
			for (c = 0; c < NC; c = c + 1) begin : g_c
				wire ybuf_we_s = (rph == PV);
				reg [31:0] ybuf_q_r;
				always @(posedge clk)
					if (ybuf_we_s)
						ybuf_q_r <= rq_ok_p[c] ? rq_pipe[32 * c +: 32] : 32'd0;
				assign ybuf_q[32 * (p * NC + c) +: 32] = ybuf_q_r;
			end
		end
		assign y_q[32*NC*(NR-1)-1:0] = ybuf_q;
	end else begin : g_nobuf
		wire unused_rph = &{1'b0, rph_d1, rph_d2, rph};
	end
	endgenerate

	/* SHORT_LAT stages of the group's control; stage 0 is registered from x_*. */
	(* shreg_extract = "no" *) reg [SHORT_LAT-1:0] pipe_v;
	(* shreg_extract = "no" *) reg [7:0] pipe_v_rep;
	(* shreg_extract = "no" *) reg [NQ-1:0] pv_q;
	(* shreg_extract = "no" *) reg [EW-2:0] pipe_d [0:SHORT_LAT-1];
	integer k;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			pipe_v <= {SHORT_LAT{1'b0}};
			pipe_v_rep <= 8'd0;
			pv_q <= {NQ{1'b0}};
		end else begin
			pipe_v[0] <= take;
			for (k = 1; k < SHORT_LAT; k = k + 1)
				pipe_v[k] <= pipe_v[k-1];
			pipe_v_rep <= (SHORT_LAT > 1) ? {8{pipe_v[SHORT_LAT-2]}} : {8{take}};
			pv_q <= {NQ{(SHORT_LAT > 2) ? pipe_v[SHORT_LAT-3] : take}};
		end
	end
	always @(posedge clk) begin
		pipe_d[0] <= {x_warp_ctl, x_grp, x_uop[ATG_UOP_RD +: 7], x_mask[NPHYS-1:0]};
		for (k = 1; k < SHORT_LAT; k = k + 1)
			pipe_d[k] <= pipe_d[k-1];
	end

	/* The per-quad 32b data, NR+2 cycles after the take, through LD stages. */
	wire [NQ*32-1:0] y_q_final;
	generate
	if (LD > 0) begin : g_dp
		wire [NQ*32-1:0] dp_out;
		for (gq = 0; gq < NQ; gq = gq + 1) begin : g_dp_q
			(* shreg_extract = "no" *) reg [31:0] dp_q [0:LD-1];
			integer kd;
			always @(posedge clk) begin
				if (LD == 1) begin
					dp_q[0] <= pv_q[gq] ? y_q[gq*32 +: 32] : 32'd0;
				end else begin
					dp_q[0] <= y_q[gq*32 +: 32];
					for (kd = 1; kd < LD - 1; kd = kd + 1)
						dp_q[kd] <= dp_q[kd-1];
					dp_q[LD-1] <= pv_q[gq] ? dp_q[LD-2] : 32'd0;
				end
			end
			assign dp_out[gq*32 +: 32] = dp_q[LD-1];
		end
		assign y_q_final = dp_out;
	end else begin : g_nodp
		assign y_q_final = y_q;
		wire unused_pvq = &{1'b0, pv_q};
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
		for (gq = 0; gq < NQ; gq = gq + 1) begin : g_sd_rep
			assign s_data[gq*128 +: 128] = {4{y_q_final[gq*32 +: 32]}};
		end
	end else begin : g_sd_mux
		for (gq = 0; gq < NQ; gq = gq + 1) begin : g_sd_rep
			assign s_data[gq*128 +: 128] = o[EW-1] ? {4{y_q_final[gq*32 +: 32]}} : 128'd0;
		end
	end
	endgenerate

	wire unused_ok = &{1'b0, x_last, x_sbe, x_pc, x_a, x_b, x_c, x_mask[2*NPHYS-1:NPHYS],
		x_info, x_uop, waddr, qbase, rvary, sc_a_co_unused, w_side_idx32[31:MEM_AW], sc_a_next32[31:MEM_AW],
		wd_zero_lo, wd_zero_hi};
endmodule

`default_nettype wire
