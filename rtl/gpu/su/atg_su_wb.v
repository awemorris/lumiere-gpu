/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_wb: Write-back arbitration: one RF write port shared by the short
 * pipeline (one result per cycle), the long units' beats, and the VF/RX
 * input writes; pushes rq results; releases scoreboard entries.
 *
 * The behaviour, and where it differs from
 * the design: spec/gpu/su/atg_su_wb.md (§10 Status).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_wb_skid #(
	parameter W = 32,
	parameter WIDTH = W
) (
	input wire clk,
	input wire rst_n,

	input wire in_valid,
	output wire in_ready,
	input wire [WIDTH-1:0] in_data,

	output wire out_valid,
	input wire out_ready,
	output wire [WIDTH-1:0] out_data
);
`ifdef SYNTH_ASIC
	am_skid #(
		.WIDTH(WIDTH),
		.RST_DATA(0)
	) u_am_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(in_valid),
		.in_ready(in_ready),
		.in_data(in_data),
		.out_valid(out_valid),
		.out_ready(out_ready),
		.out_data(out_data)
	);
`else
	(* keep = "true" *) reg in_ready_r;
	(* keep = "true" *) reg out_valid_r;
	assign in_ready  = in_ready_r;
	assign out_valid = out_valid_r;

	wire rst_p = !rst_n;
	(* keep = "true" *) reg skid_valid;

	wire skid_load = in_valid && in_ready;

	localparam N_SK_SL = (WIDTH + 3) / 4;
	localparam N_SK_GRP = (N_SK_SL + 7) / 8;
	localparam N_SK_RST = (N_SK_SL + 3) / 4;
	wire out_ready_lo, out_ready_hi, in_valid_lo, in_valid_hi;
	wire rst_p_lo, rst_p_hi;
	wire [3:0] rst_p_q;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rdy_lo (.I0(out_ready), .O(out_ready_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rdy_hi (.I0(out_ready), .O(out_ready_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_val_lo (.I0(in_valid),  .O(in_valid_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_val_hi (.I0(in_valid),  .O(in_valid_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rst_q0 (.I0(rst_p),     .O(rst_p_q[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rst_q1 (.I0(rst_p),     .O(rst_p_q[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rst_q2 (.I0(rst_p),     .O(rst_p_q[2]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rst_q3 (.I0(rst_p),     .O(rst_p_q[3]));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign out_ready_lo = out_ready;
	assign out_ready_hi = out_ready;
	assign in_valid_lo = in_valid;
	assign in_valid_hi = in_valid;
	assign rst_p_q = {4{rst_p}};
`else
	assign out_ready_lo = out_ready;
	assign out_ready_hi = out_ready;
	assign in_valid_lo  = in_valid;
	assign in_valid_hi  = in_valid;
	assign rst_p_q      = {4{rst_p}};
`endif
	wire [N_SK_GRP-1:0] out_ready_g;
	wire [N_SK_GRP-1:0] in_valid_g;
	wire [N_SK_RST-1:0] rst_p_g;
	genvar gkg;
	generate
		for (gkg = 0; gkg < N_SK_GRP; gkg = gkg + 1) begin : g_sk_grp
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rdy (.I0((gkg < (N_SK_GRP / 2)) ? out_ready_lo : out_ready_hi), .O(out_ready_g[gkg]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_val (.I0((gkg < (N_SK_GRP / 2)) ? in_valid_lo  : in_valid_hi),  .O(in_valid_g[gkg]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign out_ready_g[gkg] = (gkg < (N_SK_GRP / 2)) ? out_ready_lo : out_ready_hi;
			assign in_valid_g[gkg] = (gkg < (N_SK_GRP / 2)) ? in_valid_lo  : in_valid_hi;
`else
			assign out_ready_g[gkg] = out_ready;
			assign in_valid_g[gkg]  = in_valid;
`endif
		end
		for (gkg = 0; gkg < N_SK_RST; gkg = gkg + 1) begin : g_sk_rst
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rst (.I0(rst_p_q[(gkg * 4) / N_SK_RST]), .O(rst_p_g[gkg]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign rst_p_g[gkg] = rst_p_q[(gkg * 4) / N_SK_RST];
`else
			assign rst_p_g[gkg] = rst_p;
`endif
		end
	endgenerate

	genvar gsk;
	generate
	for (gsk = 0; gsk < N_SK_SL; gsk = gsk + 1) begin : g_sk_sl
		localparam SK_W = (gsk * 4 + 4 <= WIDTH) ? 4 : (WIDTH - gsk * 4);
		wire sl_out_ready, sl_in_valid;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sl_rdy (.I0(out_ready_g[gsk / 8]), .O(sl_out_ready));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sl_val (.I0(in_valid_g[gsk / 8]),  .O(sl_in_valid));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign sl_out_ready = out_ready_g[gsk / 8];
		assign sl_in_valid = in_valid_g[gsk / 8];
`else
		assign sl_out_ready = out_ready_g[gsk / 8];
		assign sl_in_valid  = in_valid_g[gsk / 8];
`endif
		wire sl_rst_p = rst_p_g[gsk / 4];
		(* dont_touch = "true" *) reg out_v_sl, skid_v_sl, in_r_sl;
		always @(posedge clk or posedge sl_rst_p) begin
			if (sl_rst_p) begin
				in_r_sl   <= 1'b1;
				out_v_sl  <= 1'b0;
				skid_v_sl <= 1'b0;
			end else begin
				if (skid_v_sl) begin
					if (sl_out_ready) begin
						out_v_sl  <= 1'b1;
						skid_v_sl <= 1'b0;
						in_r_sl   <= 1'b1;
					end
				end else begin
					if (sl_out_ready || !out_v_sl) begin
						out_v_sl <= sl_in_valid;
					end else if (sl_in_valid && in_r_sl) begin
						skid_v_sl <= 1'b1;
						in_r_sl   <= 1'b0;
					end
				end
			end
		end
		wire load_out_s = skid_v_sl ? sl_out_ready : (sl_in_valid && (sl_out_ready || !out_v_sl));
		wire skid_load_s = sl_in_valid && in_r_sl;
		(* shreg_extract = "no", dont_touch = "true" *) reg [SK_W-1:0] out_sl;
		(* shreg_extract = "no", dont_touch = "true" *) reg [SK_W-1:0] skid_sl;
		always @(posedge clk) begin
			if (load_out_s)
				out_sl <= skid_v_sl ? skid_sl : in_data[gsk*4 +: SK_W];
			if (skid_load_s)
				skid_sl <= in_data[gsk*4 +: SK_W];
		end
		assign out_data[gsk*4 +: SK_W] = out_sl;
	end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			in_ready_r  <= 1'b1;
			out_valid_r <= 1'b0;
			skid_valid  <= 1'b0;
		end else begin
			if (skid_valid) begin
				if (out_ready) begin
					out_valid_r <= 1'b1;
					skid_valid  <= 1'b0;
					in_ready_r  <= 1'b1;
				end
			end else begin
				if (out_ready || !out_valid_r) begin
					out_valid_r <= in_valid;
				end else if (skid_load) begin
					skid_valid <= 1'b1;
					in_ready_r <= 1'b0;
				end
			end
		end
	end
`endif
endmodule

module atg_su_wb_fifo #(
	parameter W = 8,
	parameter DEPTH_LOG2 = 2
) (
	input wire clk,
	input wire rst_n,
	input wire in_valid,
	output wire in_ready,
	input wire [W-1:0] in_data,
	output wire out_valid,
	output wire [15:0] out_valid_rep,
	input wire out_ready,
	output wire [W-1:0] out_data,
	output wire [DEPTH_LOG2:0] count
);
	wire rst_p = !rst_n;
	(* max_fanout = 12 *) reg [DEPTH_LOG2:0] wp;
	(* max_fanout = 12 *) reg [DEPTH_LOG2:0] rp;

	wire [DEPTH_LOG2:0] used;
	wire unused_used_bo;
	am_sub #(.W(DEPTH_LOG2 + 1)) u_used (
		.a(wp), .b(rp), .bi(1'b0), .d(used), .bo(unused_used_bo)
	);
	wire in_rdy_w = (wp[DEPTH_LOG2-1:0] != rp[DEPTH_LOG2-1:0]) || (wp[DEPTH_LOG2] == rp[DEPTH_LOG2]);
	(* keep = "true", max_fanout = 12 *) reg r_valid;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_valid_rep;
	(* dont_touch = "true" *) reg [15:0] en_post_ff, en_post_ff2;
	wire push = in_valid && in_rdy_w;
	wire pop = r_valid && out_ready;
	wire push_ctl  = push && en_post_ff[12];
	wire pop_ctl   = pop  && en_post_ff[13];
	wire push_rep0 = push && en_post_ff[14];
	wire pop_rep0  = pop  && en_post_ff[15];
	wire push_rep1 = push && en_post_ff2[12];
	wire pop_rep1  = pop  && en_post_ff2[13];

	wire [DEPTH_LOG2:0] wp_next;
	wire unused_wp_co;
	am_add #(.W(DEPTH_LOG2 + 1)) u_wp (
		.a(wp), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1), .s(wp_next), .co(unused_wp_co)
	);

	wire [DEPTH_LOG2:0] rp_next;
	wire unused_rp_co;
	am_add #(.W(DEPTH_LOG2 + 1)) u_rp (
		.a(rp), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1), .s(rp_next), .co(unused_rp_co)
	);

	wire will_empty = (rp_next == wp);
	wire will_empty_rep0 = will_empty && en_post_ff2[14];
	wire will_empty_rep1 = will_empty && en_post_ff2[15];
	assign count = used;
	assign in_ready = in_rdy_w;
	assign out_valid = r_valid;
	assign out_valid_rep = r_valid_rep;

	localparam N_FF_SL = (W + 7) / 8;
	localparam integer NG_FF = (DEPTH_LOG2 >= 6) ? 16 : (DEPTH_LOG2 >= 2) ? 4 : 1;
	localparam integer SUB_DL = (DEPTH_LOG2 >= 6) ? (DEPTH_LOG2 - 4) : (DEPTH_LOG2 >= 2) ? (DEPTH_LOG2 - 2) : DEPTH_LOG2;
	localparam integer SUB_DE = (1 << SUB_DL);
	localparam integer TOP_W = (DEPTH_LOG2 >= 6) ? 4 : 2;
	genvar gff;
	generate
	for (gff = 0; gff < N_FF_SL; gff = gff + 1) begin : g_ff_sl
		localparam FF_W = (gff * 8 + 8 <= W) ? 8 : (W - gff * 8);
		wire [FF_W-1:0] rd_sub [0:NG_FF-1];
		wire [TOP_W-1:0] rp_top_pop_s, rp_top_lo_a, rp_top_lo_b, rp_top_hi_a, rp_top_hi_b, wp_top_s;
		wire [SUB_DL-1:0] wp_next_s, rp_next_s;
		wire push_gff_s, pop_gff_s;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gpush (.I0(in_valid && in_rdy_w), .O(push_gff_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gpop  (.I0(r_valid && out_ready), .O(pop_gff_s));
		genvar gtb;
		for (gtb = 0; gtb < SUB_DL; gtb = gtb + 1) begin : g_nxtb
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wpnb (.I0(wp_next[gtb]), .O(wp_next_s[gtb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rpnb (.I0(rp_next[gtb]), .O(rp_next_s[gtb]));
		end
		if (DEPTH_LOG2 >= 2) begin : g_rpt
			for (gtb = 0; gtb < TOP_W; gtb = gtb + 1) begin : g_rptb
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rptp  (.I0(rp[SUB_DL + gtb]), .O(rp_top_pop_s[gtb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rptla (.I0(rp[SUB_DL + gtb]), .O(rp_top_lo_a[gtb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rptlb (.I0(rp[SUB_DL + gtb]), .O(rp_top_lo_b[gtb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rptha (.I0(rp[SUB_DL + gtb]), .O(rp_top_hi_a[gtb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rpthb (.I0(rp[SUB_DL + gtb]), .O(rp_top_hi_b[gtb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wpt   (.I0(wp[SUB_DL + gtb]), .O(wp_top_s[gtb]));
			end
		end else begin : g_rpt0
			assign rp_top_pop_s = {TOP_W{1'b0}};
			assign rp_top_lo_a  = {TOP_W{1'b0}};
			assign rp_top_lo_b  = {TOP_W{1'b0}};
			assign rp_top_hi_a  = {TOP_W{1'b0}};
			assign rp_top_hi_b  = {TOP_W{1'b0}};
			assign wp_top_s     = {TOP_W{1'b0}};
		end
`else
		assign push_gff_s   = in_valid && in_rdy_w;
		assign pop_gff_s    = r_valid && out_ready;
		assign wp_next_s    = wp_next[SUB_DL-1:0];
		assign rp_next_s    = rp_next[SUB_DL-1:0];
		assign rp_top_pop_s = (DEPTH_LOG2 >= 2) ? rp[DEPTH_LOG2-1:SUB_DL] : {TOP_W{1'b0}};
		assign rp_top_lo_a  = rp_top_pop_s;
		assign rp_top_lo_b  = rp_top_pop_s;
		assign rp_top_hi_a  = rp_top_pop_s;
		assign rp_top_hi_b  = rp_top_pop_s;
		assign wp_top_s     = (DEPTH_LOG2 >= 2) ? wp[DEPTH_LOG2-1:SUB_DL] : {TOP_W{1'b0}};
`endif
		genvar gfs;
		localparam integer NDG = (NG_FF >= 4) ? 4 : 1;
		wire [FF_W-1:0] in_data_g [0:NDG-1];
		for (gfs = 0; gfs < NDG; gfs = gfs + 1) begin : g_ind_buf
`ifdef SYNTH_KINTEX7
			for (gtb = 0; gtb < FF_W; gtb = gtb + 1) begin : g_idb
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_idb (.I0(in_data[gff*8 + gtb]), .O(in_data_g[gfs][gtb]));
			end
`else
			assign in_data_g[gfs] = in_data[gff*8 +: FF_W];
`endif
		end
		for (gfs = 0; gfs < NG_FF; gfs = gfs + 1) begin : g_sub
			(* ram_style = "registers" *) reg [FF_W-1:0] mem_sl [0:SUB_DE-1];
			(* dont_touch = "true" *) reg [SUB_DL-1:0] wp_sl, rp_sl;
			wire push_base = push_gff_s && ((DEPTH_LOG2 < 2) || (wp_top_s == gfs[TOP_W-1:0]));
			wire pop_base  = pop_gff_s  && ((DEPTH_LOG2 < 2) || (rp_top_pop_s == gfs[TOP_W-1:0]));
			wire push_s, push_m0_s, push_m1_s, pop_s;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_psh (.I0(push_base), .O(push_s));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_pm0 (.I0(push_base), .O(push_m0_s));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_pm1 (.I0(push_base), .O(push_m1_s));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_pop (.I0(pop_base),  .O(pop_s));
`else
			assign push_s    = push_base;
			assign push_m0_s = push_base;
			assign push_m1_s = push_base;
			assign pop_s     = pop_base;
`endif
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					wp_sl <= {SUB_DL{1'b0}};
					rp_sl <= {SUB_DL{1'b0}};
				end else begin
					if (push_s)
						wp_sl <= wp_next_s;
					if (pop_s)
						rp_sl <= rp_next_s;
				end
			end
			if (FF_W > 4) begin : g_mem_split
				always @(posedge clk) begin
					if (push_m0_s)
						mem_sl[wp_sl][3:0] <= in_data_g[gfs >> 2][3:0];
					if (push_m1_s)
						mem_sl[wp_sl][FF_W-1:4] <= in_data_g[gfs >> 2][FF_W-1:4];
				end
			end else begin : g_mem_lo
				always @(posedge clk) begin
					if (push_m0_s)
						mem_sl[wp_sl] <= in_data_g[gfs >> 2];
				end
			end
			assign rd_sub[gfs] = mem_sl[rp_sl];
		end
		if (FF_W > 4) begin : g_out_split
			assign out_data[gff*8 +: 2]     = (DEPTH_LOG2 >= 2) ? rd_sub[rp_top_lo_a][1:0] : rd_sub[0][1:0];
			assign out_data[gff*8 + 2 +: 2] = (DEPTH_LOG2 >= 2) ? rd_sub[rp_top_lo_b][3:2] : rd_sub[0][3:2];
			if (FF_W > 6) begin : g_out_hi2
				assign out_data[gff*8 + 4 +: 2] = (DEPTH_LOG2 >= 2) ? rd_sub[rp_top_hi_a][5:4] : rd_sub[0][5:4];
				assign out_data[gff*8 + 6 +: (FF_W - 6)] = (DEPTH_LOG2 >= 2) ? rd_sub[rp_top_hi_b][FF_W-1:6] : rd_sub[0][FF_W-1:6];
			end else begin : g_out_hi1
				assign out_data[gff*8 + 4 +: (FF_W - 4)] = (DEPTH_LOG2 >= 2) ? rd_sub[rp_top_hi_a][FF_W-1:4] : rd_sub[0][FF_W-1:4];
			end
		end else begin : g_out_lo
			if (FF_W > 2) begin : g_out_lo2
				assign out_data[gff*8 +: 2] = (DEPTH_LOG2 >= 2) ? rd_sub[rp_top_lo_a][1:0] : rd_sub[0][1:0];
				assign out_data[gff*8 + 2 +: (FF_W - 2)] = (DEPTH_LOG2 >= 2) ? rd_sub[rp_top_lo_b][FF_W-1:2] : rd_sub[0][FF_W-1:2];
			end else begin : g_out_lo1
				assign out_data[gff*8 +: FF_W] = (DEPTH_LOG2 >= 2) ? rd_sub[rp_top_lo_a] : rd_sub[0];
			end
		end
	end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_post_ff  <= 16'd0;
			en_post_ff2 <= 16'd0;
			wp <= {(DEPTH_LOG2 + 1){1'b0}};
			rp <= {(DEPTH_LOG2 + 1){1'b0}};
			r_valid <= 1'b0;
			r_valid_rep <= 16'd0;
		end else begin
			en_post_ff  <= 16'hFFFF;
			en_post_ff2 <= 16'hFFFF;
			if (push_ctl)
				wp <= wp_next;
			if (pop_ctl)
				rp <= rp_next;
			case ({push_ctl, pop_ctl})
			2'b10: r_valid <= 1'b1;
			2'b01: r_valid <= !will_empty;
			default: ;
			endcase
			case ({push_rep0, pop_rep0})
			2'b10: r_valid_rep[7:0] <= 8'hFF;
			2'b01: r_valid_rep[7:0] <= {8{!will_empty_rep0}};
			default: ;
			endcase
			case ({push_rep1, pop_rep1})
			2'b10: r_valid_rep[15:8] <= 8'hFF;
			2'b01: r_valid_rep[15:8] <= {8{!will_empty_rep1}};
			default: ;
			endcase
		end
	end
endmodule

module atg_su_wb #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter NS = 6,	/* Short sources (alu, fpu, pk, lane, lda, exec) */
	parameter NL = 6,	/* Long sources (lsu, lds, cbank, tex, xu, div) */
	parameter SHORT_LAT = 6,	/* Cycles from x_valid to the short result (sizes the input FIFOs) */
	parameter REG_LONG = 0,	/* 1: register long inputs via am_skid and pipeline lq/fq before RF mux */
	parameter USE_SV_REP = 0	/* 1: use replicated 8-slice s_valid_rep to bound fanout <= 256 */
) (
	input wire clk,
	input wire rst_n,
	/* Short results (packed, source 0 in the low bits; at most one valid per cycle) */
	input wire [NS-1:0] s_valid,
	input wire [NS*8-1:0] s_valid_rep,
	input wire [NS*WARP_W-1:0] s_warp,
	input wire [NS*GRP_W-1:0] s_grp,
	input wire [NS*7-1:0] s_rd,
	input wire [NS*NPHYS*32-1:0] s_data,
	input wire [NS*NPHYS-1:0] s_lanes,
	/* Long results (packed) */
	input wire [NL-1:0] l_valid,
	output wire [NL-1:0] l_ready,
	input wire [NL*WARP_W-1:0] l_warp,
	input wire [NL*GRP_W-1:0] l_grp,
	input wire [NL*7-1:0] l_rd,
	input wire [NL*NPHYS*32-1:0] l_data,
	input wire [NL*NPHYS-1:0] l_lanes,
	input wire [NL-1:0] l_wr,
	input wire [NL-1:0] l_last,
	input wire [NL*(SBE_W+1)-1:0] l_sbe,
	input wire [NL*3-1:0] l_cls,
	/* Input writes (0 VF, 1 RX: one lane word per cycle) */
	input wire [1:0] in_we,
	input wire [2*WARP_W-1:0] in_warp,
	input wire [11:0] in_reg,
	input wire [9:0] in_lane,
	input wire [63:0] in_data,
	/* Outputs */
	output wire w_en,
	output wire [WARP_W-1:0] w_warp,
	output wire [GRP_W-1:0] w_grp,
	output wire [5:0] w_reg,
	output wire [NPHYS*32-1:0] w_data,
	output wire [NPHYS-1:0] w_lanes,
	output wire rel_valid,
	output wire [WARP_W-1:0] rel_warp,
	output wire [SBE_W:0] rel_sbe,
	output wire [2:0] rel_cls,
	output wire rq_push,
	output wire [NPHYS*32-1:0] rq_data,
	output wire wb_stall
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam G = 32 / NPHYS;
	localparam LP_W = NL > 1 ? $clog2(NL) : 1;
	/* An input FIFO entry: {warp, reg, lane, data}. */
	localparam IW = WARP_W + 6 + 5 + 32;
	/*
	 * The input FIFOs' depth.  A source writes one word a cycle and cannot
	 * wait; a word waits while short results hold the port.  After the first
	 * waiting word raises wb_stall, the short results still to come are at
	 * most those in the units' pipelines (SHORT_LAT), the instruction in
	 * atg_su_opd and the one issued in that cycle (G each; a subgroup
	 * instruction's G more bus cycles carry no result) and the cycles of the
	 * stall's latency (2); source 1 also waits while source 0 has words, so
	 * twice that.  NPHYS 4 (G 8) needs 64; a fixed 16 lost RX writes there.
	 */
	localparam IN_LOG2 = $clog2(2 * (SHORT_LAT + 2 * G + 2));

	wire rst_p = !rst_n;

	/* The short result of this cycle: structured balanced 2-level MUX tree (at most one valid per cycle) */
	wire [NS-1:0] s_valid_sd, s_valid_mux, s_valid_sel;
	wire [NS-1:0] s_valid_rd, s_valid_wg, s_valid_we, s_valid_la, s_valid_lb, s_valid_sv, s_valid_sa;
	genvar gsv;
	generate
`ifdef SYNTH_KINTEX7
	for (gsv = 0; gsv < NS; gsv = gsv + 1) begin : g_buf_sv
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_sv_sd  (.I0(s_valid[gsv]), .O(s_valid_sd[gsv]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_sv_mux (.I0(s_valid[gsv]), .O(s_valid_mux[gsv]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_sv_sel (.I0(s_valid[gsv]), .O(s_valid_sel[gsv]));
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	for (gsv = 0; gsv < NS; gsv = gsv + 1) begin : g_buf_sv
		assign s_valid_sd[gsv] = s_valid[gsv];
		assign s_valid_mux[gsv] = s_valid[gsv];
		assign s_valid_sel[gsv] = s_valid[gsv];
	end
`else
	for (gsv = 0; gsv < NS; gsv = gsv + 1) begin : g_sv_rep_map
		assign s_valid_sd[gsv]  = s_valid[gsv];
		assign s_valid_mux[gsv] = s_valid[gsv];
		assign s_valid_sel[gsv] = USE_SV_REP ? s_valid_rep[gsv*8 + 7] : s_valid[gsv];
		assign s_valid_rd[gsv]  = USE_SV_REP ? s_valid_rep[gsv*8 + 7] : s_valid[gsv];
		assign s_valid_wg[gsv]  = USE_SV_REP ? s_valid_rep[gsv*8 + 1] : s_valid[gsv];
		assign s_valid_we[gsv]  = USE_SV_REP ? s_valid_rep[gsv*8 + 2] : s_valid[gsv];
		assign s_valid_la[gsv]  = USE_SV_REP ? s_valid_rep[gsv*8 + 3] : s_valid[gsv];
		assign s_valid_lb[gsv]  = USE_SV_REP ? s_valid_rep[gsv*8 + 4] : s_valid[gsv];
		assign s_valid_sv[gsv]  = USE_SV_REP ? s_valid_rep[gsv*8 + 5] : s_valid[gsv];
		assign s_valid_sa[gsv]  = USE_SV_REP ? s_valid_rep[gsv*8 + 6] : s_valid[gsv];
	end
`endif
	endgenerate

	wire v_01_q0, v_01_q1, v_01_q2, v_01_q3, v_01_c;
	wire v_23_q0, v_23_q1, v_23_q2, v_23_q3, v_23_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v01_q0 (.I0(s_valid_mux[0]), .I1(s_valid_mux[1]), .O(v_01_q0));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v01_q1 (.I0(s_valid_mux[0]), .I1(s_valid_mux[1]), .O(v_01_q1));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v01_q2 (.I0(s_valid_mux[0]), .I1(s_valid_mux[1]), .O(v_01_q2));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v01_q3 (.I0(s_valid_mux[0]), .I1(s_valid_mux[1]), .O(v_01_q3));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v01_c  (.I0(s_valid_mux[0]), .I1(s_valid_mux[1]), .O(v_01_c));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v23_q0 (.I0(s_valid_mux[2]), .I1(s_valid_mux[3]), .O(v_23_q0));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v23_q1 (.I0(s_valid_mux[2]), .I1(s_valid_mux[3]), .O(v_23_q1));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v23_q2 (.I0(s_valid_mux[2]), .I1(s_valid_mux[3]), .O(v_23_q2));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v23_q3 (.I0(s_valid_mux[2]), .I1(s_valid_mux[3]), .O(v_23_q3));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v23_c  (.I0(s_valid_mux[2]), .I1(s_valid_mux[3]), .O(v_23_c));
`elsif SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v01_q0 (.I0(s_valid_mux[0]), .I1(s_valid_mux[1]), .O(v_01_q0));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v01_q1 (.I0(s_valid_mux[0]), .I1(s_valid_mux[1]), .O(v_01_q1));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v01_q2 (.I0(s_valid_mux[0]), .I1(s_valid_mux[1]), .O(v_01_q2));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v01_q3 (.I0(s_valid_mux[0]), .I1(s_valid_mux[1]), .O(v_01_q3));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v01_c  (.I0(s_valid_mux[0]), .I1(s_valid_mux[1]), .O(v_01_c));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v23_q0 (.I0(s_valid_mux[2]), .I1(s_valid_mux[3]), .O(v_23_q0));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v23_q1 (.I0(s_valid_mux[2]), .I1(s_valid_mux[3]), .O(v_23_q1));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v23_q2 (.I0(s_valid_mux[2]), .I1(s_valid_mux[3]), .O(v_23_q2));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v23_q3 (.I0(s_valid_mux[2]), .I1(s_valid_mux[3]), .O(v_23_q3));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'he)) u_b_v23_c  (.I0(s_valid_mux[2]), .I1(s_valid_mux[3]), .O(v_23_c));
`else
	assign v_01_q0 = s_valid_rd[0] || s_valid_rd[1];
	assign v_01_q1 = s_valid_wg[0] || s_valid_wg[1];
	assign v_01_q2 = 1'b0;
	assign v_01_q3 = 1'b0;
	assign v_01_c  = s_valid_mux[0] || s_valid_mux[1];
	assign v_23_q0 = s_valid_rd[2] || s_valid_rd[3];
	assign v_23_q1 = s_valid_wg[2] || s_valid_wg[3];
	assign v_23_q2 = 1'b0;
	assign v_23_q3 = 1'b0;
	assign v_23_c  = s_valid_mux[2] || s_valid_mux[3];
`endif

	wire [DW-1:0] sd;
	(* dont_touch = "true" *) reg [15:0] en_post_wb7, en_post_wb8, en_post_wb9, en_post_wb10, en_post_wb11, en_post_wb12, en_post_wb13, en_post_wb14, en_post_wb15, en_post_wb16;
	(* dont_touch = "true" *) reg [15:0] en_post_wb17, en_post_wb18, en_post_wb19, en_post_wb20, en_post_wb21, en_post_wb22, en_post_wb23;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_post_wb7  <= 16'd0;
			en_post_wb8  <= 16'd0;
			en_post_wb9  <= 16'd0;
			en_post_wb10 <= 16'd0;
			en_post_wb11 <= 16'd0;
			en_post_wb12 <= 16'd0;
			en_post_wb13 <= 16'd0;
			en_post_wb14 <= 16'd0;
			en_post_wb15 <= 16'd0;
			en_post_wb16 <= 16'd0;
			en_post_wb17 <= 16'd0;
			en_post_wb18 <= 16'd0;
			en_post_wb19 <= 16'd0;
			en_post_wb20 <= 16'd0;
			en_post_wb21 <= 16'd0;
			en_post_wb22 <= 16'd0;
			en_post_wb23 <= 16'd0;
		end else begin
			en_post_wb7  <= 16'hFFFF;
			en_post_wb8  <= 16'hFFFF;
			en_post_wb9  <= 16'hFFFF;
			en_post_wb10 <= 16'hFFFF;
			en_post_wb11 <= 16'hFFFF;
			en_post_wb12 <= 16'hFFFF;
			en_post_wb13 <= 16'hFFFF;
			en_post_wb14 <= 16'hFFFF;
			en_post_wb15 <= 16'hFFFF;
			en_post_wb16 <= 16'hFFFF;
			en_post_wb17 <= 16'hFFFF;
			en_post_wb18 <= 16'hFFFF;
			en_post_wb19 <= 16'hFFFF;
			en_post_wb20 <= 16'hFFFF;
			en_post_wb21 <= 16'hFFFF;
			en_post_wb22 <= 16'hFFFF;
			en_post_wb23 <= 16'hFFFF;
		end
	end
	/* 8-bit byte slices for short result muxing (bounded fanout <= 9). */
	wire [DW-1:0] sd_01_bus, sd_23_bus, sd_45_bus;
`ifdef SYNTH_KINTEX7
	wire [NS*16-1:0] sv_sd_b;
	genvar gsvb;
	for (gsvb = 0; gsvb < NS*8; gsvb = gsvb + 1) begin : g_sv_sd_b
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_svsd0 (.I0(s_valid_rep[gsvb]), .O(sv_sd_b[gsvb*2 + 0]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_svsd1 (.I0(s_valid_rep[gsvb]), .O(sv_sd_b[gsvb*2 + 1]));
	end
`endif
	genvar gsd;
	generate
	for (gsd = 0; gsd < DW / 8; gsd = gsd + 1) begin : g_sd_sl
		localparam integer SV_SL = (gsd * 8) / (DW / 8);
		wire en_sd_b = ((gsd % 32) < 16) ? en_post_wb7[gsd % 16] : en_post_wb8[gsd % 16];
`ifdef SYNTH_KINTEX7
		wire sv0_s = (USE_SV_REP ? sv_sd_b[(0*8 + SV_SL)*2 + gsd[1]] : s_valid_sd[0]) && en_sd_b;
		wire sv1_s = (USE_SV_REP ? sv_sd_b[(1*8 + SV_SL)*2 + gsd[1]] : s_valid_sd[1]) && en_sd_b;
		wire sv2_s = (USE_SV_REP ? sv_sd_b[(2*8 + SV_SL)*2 + gsd[1]] : s_valid_sd[2]) && en_sd_b;
		wire sv3_s = (USE_SV_REP ? sv_sd_b[(3*8 + SV_SL)*2 + gsd[1]] : s_valid_sd[3]) && en_sd_b;
		wire sv4_s = (USE_SV_REP ? sv_sd_b[(4*8 + SV_SL)*2 + gsd[1]] : s_valid_sd[4]) && en_sd_b;
`else
		wire sv0_s = (USE_SV_REP ? s_valid_rep[0*8 + SV_SL] : s_valid_sd[0]) && en_sd_b;
		wire sv1_s = (USE_SV_REP ? s_valid_rep[1*8 + SV_SL] : s_valid_sd[1]) && en_sd_b;
		wire sv2_s = (USE_SV_REP ? s_valid_rep[2*8 + SV_SL] : s_valid_sd[2]) && en_sd_b;
		wire sv3_s = (USE_SV_REP ? s_valid_rep[3*8 + SV_SL] : s_valid_sd[3]) && en_sd_b;
		wire sv4_s = (USE_SV_REP ? s_valid_rep[4*8 + SV_SL] : s_valid_sd[4]) && en_sd_b;
`endif
		wire v01_s = sv0_s || sv1_s;
		wire v23_s = sv2_s || sv3_s;
		wire [7:0] sd_01_s = sv0_s ? s_data[0*DW + gsd*8 +: 8] : s_data[1*DW + gsd*8 +: 8];
		wire [7:0] sd_23_s = sv2_s ? s_data[2*DW + gsd*8 +: 8] : s_data[3*DW + gsd*8 +: 8];
		wire [7:0] sd_45_s = sv4_s ? s_data[4*DW + gsd*8 +: 8] : s_data[5*DW + gsd*8 +: 8];
		assign sd_01_bus[gsd*8 +: 8] = sd_01_s;
		assign sd_23_bus[gsd*8 +: 8] = sd_23_s;
		assign sd_45_bus[gsd*8 +: 8] = sd_45_s;
		assign sd[gsd*8 +: 8] = v01_s ? sd_01_s : (v23_s ? sd_23_s : sd_45_s);
	end
	endgenerate

	wire [NS-1:0] s_we_u;
	genvar gsu;
	generate
		for (gsu = 0; gsu < NS; gsu = gsu + 1) begin : g_s_we_u
			assign s_we_u[gsu] = (s_rd[gsu*7 +: 7] != 7'd63);
		end
	endgenerate
`ifndef SYNTH_ASIC
	/* s_valid is one-hot: balanced 3+3 reduction avoids deep tree on rf.we_r. */
	wire s_we_012 = (s_valid_mux[0] && s_we_u[0]) || (s_valid_mux[1] && s_we_u[1]) || (s_valid_mux[2] && s_we_u[2]);
	wire s_we_345 = (s_valid_mux[3] && s_we_u[3]) || (s_valid_mux[4] && s_we_u[4]) || (s_valid_mux[5] && s_we_u[5]);
	wire s_we_pre = s_we_012 || s_we_345;

	wire [6:0] srd_01 = s_valid_mux[0] ? s_rd[0*7 +: 7] : s_rd[1*7 +: 7];
	wire [6:0] srd_23 = s_valid_mux[2] ? s_rd[2*7 +: 7] : s_rd[3*7 +: 7];
	wire [6:0] srd_45 = s_valid_mux[4] ? s_rd[4*7 +: 7] : s_rd[5*7 +: 7];
	wire [6:0] srd = v_01_c ? srd_01 : (v_23_c ? srd_23 : srd_45);

	wire [WARP_W-1:0] sw_01 = s_valid_mux[0] ? s_warp[0*WARP_W +: WARP_W] : s_warp[1*WARP_W +: WARP_W];
	wire [WARP_W-1:0] sw_23 = s_valid_mux[2] ? s_warp[2*WARP_W +: WARP_W] : s_warp[3*WARP_W +: WARP_W];
	wire [WARP_W-1:0] sw_45 = s_valid_mux[4] ? s_warp[4*WARP_W +: WARP_W] : s_warp[5*WARP_W +: WARP_W];
	wire [WARP_W-1:0] sw = v_01_c ? sw_01 : (v_23_c ? sw_23 : sw_45);

	wire [GRP_W-1:0] sg_01 = s_valid_mux[0] ? s_grp[0*GRP_W +: GRP_W] : s_grp[1*GRP_W +: GRP_W];
	wire [GRP_W-1:0] sg_23 = s_valid_mux[2] ? s_grp[2*GRP_W +: GRP_W] : s_grp[3*GRP_W +: GRP_W];
	wire [GRP_W-1:0] sg_45 = s_valid_mux[4] ? s_grp[4*GRP_W +: GRP_W] : s_grp[5*GRP_W +: GRP_W];
	wire [GRP_W-1:0] sg = v_01_c ? sg_01 : (v_23_c ? sg_23 : sg_45);

	wire [NPHYS-1:0] sl;
	genvar gsl, gss;
	generate
		for (gsl = 0; gsl < NPHYS; gsl = gsl + 1) begin : g_sl_bit
			wire [NS-1:0] sl_v;
			for (gss = 0; gss < NS; gss = gss + 1) begin : g_sl_s
				assign sl_v[gss] = s_valid_mux[gss] && s_lanes[gss*NPHYS + gsl];
			end
			assign sl[gsl] = |sl_v;
		end
	endgenerate

	wire sv = |s_valid;
	wire sv_for_arb = sv;
`else
	wire s_we_012 = (s_valid_we[0] && s_we_u[0]) || (s_valid_we[1] && s_we_u[1]) || (s_valid_we[2] && s_we_u[2]);
	wire s_we_345 = (s_valid_we[3] && s_we_u[3]) || (s_valid_we[4] && s_we_u[4]) || (s_valid_we[5] && s_we_u[5]);
	wire s_we_pre = s_we_012 || s_we_345;

	wire [NS-1:0] s_valid_rd_g = s_valid_rd & {NS{en_post_wb12[15]}};
	wire [6:0] srd_01 = s_valid_rd_g[0] ? s_rd[0*7 +: 7] : s_rd[1*7 +: 7];
	wire [6:0] srd_23 = s_valid_rd_g[2] ? s_rd[2*7 +: 7] : s_rd[3*7 +: 7];
	wire [6:0] srd_45 = s_valid_rd_g[4] ? s_rd[4*7 +: 7] : s_rd[5*7 +: 7];
	wire [6:0] srd = v_01_q0 ? srd_01 : (v_23_q0 ? srd_23 : srd_45);

	wire [WARP_W-1:0] sw_01 = s_valid_wg[0] ? s_warp[0*WARP_W +: WARP_W] : s_warp[1*WARP_W +: WARP_W];
	wire [WARP_W-1:0] sw_23 = s_valid_wg[2] ? s_warp[2*WARP_W +: WARP_W] : s_warp[3*WARP_W +: WARP_W];
	wire [WARP_W-1:0] sw_45 = s_valid_wg[4] ? s_warp[4*WARP_W +: WARP_W] : s_warp[5*WARP_W +: WARP_W];
	wire [WARP_W-1:0] sw = v_01_q1 ? sw_01 : (v_23_q1 ? sw_23 : sw_45);

	wire [GRP_W-1:0] sg_01 = s_valid_wg[0] ? s_grp[0*GRP_W +: GRP_W] : s_grp[1*GRP_W +: GRP_W];
	wire [GRP_W-1:0] sg_23 = s_valid_wg[2] ? s_grp[2*GRP_W +: GRP_W] : s_grp[3*GRP_W +: GRP_W];
	wire [GRP_W-1:0] sg_45 = s_valid_wg[4] ? s_grp[4*GRP_W +: GRP_W] : s_grp[5*GRP_W +: GRP_W];
	wire [GRP_W-1:0] sg = v_01_q1 ? sg_01 : (v_23_q1 ? sg_23 : sg_45);

	wire [NPHYS-1:0] sl;
	genvar gsl, gss;
	generate
		for (gsl = 0; gsl < NPHYS; gsl = gsl + 1) begin : g_sl_bit
			wire [NS-1:0] sl_v;
			for (gss = 0; gss < NS; gss = gss + 1) begin : g_sl_s
				assign sl_v[gss] = ((gsl < (NPHYS / 2)) ? s_valid_la[gss] : s_valid_lb[gss]) && s_lanes[gss*NPHYS + gsl];
			end
			assign sl[gsl] = |sl_v;
		end
	endgenerate

	wire sv = |s_valid_sv;
	wire sv_for_arb = |s_valid_sa;
`endif

	/* Input writes: one FIFO per source (VF, RX), since they cannot wait. */
	(* max_fanout = 16 *) wire [1:0] fi_valid;
	(* keep = "true" *) wire [31:0] fi_valid_rep;
	wire [1:0] fi_ready;
	(* max_fanout = 16 *) wire [2*IW-1:0] fi_data;
	genvar s;
	generate
		for (s = 0; s < 2; s = s + 1) begin : inq
			wire in_rdy;
			wire [IN_LOG2:0] unused_count;
			atg_su_wb_fifo #(.W(IW), .DEPTH_LOG2(IN_LOG2)) q (
				.clk(clk), .rst_n(rst_n), .in_valid(in_we[s]), .in_ready(in_rdy),
				.in_data({in_warp[s*WARP_W +: WARP_W], in_reg[s*6 +: 6], in_lane[s*5 +: 5],
					in_data[s*32 +: 32]}),
				.out_valid(fi_valid[s]), .out_valid_rep(fi_valid_rep[s*16 +: 16]), .out_ready(fi_ready[s]),
				.out_data(fi_data[s*IW +: IW]), .count(unused_count)
			);
`ifndef SYNTHESIS
			always @(posedge clk or negedge rst_n)
				if (!rst_n) begin
				end else if (in_we[s] && !in_rdy)
					$display("ERROR atg_su_wb: input %0d FIFO full, a write lost", s);
`else
			wire unused_rdy = &{1'b0, in_rdy};
`endif
		end
	endgenerate

	wire sv_arb, sv_arb_fq, sv_arb_fq_b, sv_arb_lq, sv_arb_lq_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_sva   (.I0(sv), .O(sv_arb));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_svaf  (.I0(sv), .O(sv_arb_fq));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_svafb (.I0(sv), .O(sv_arb_fq_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_sval  (.I0(sv), .O(sv_arb_lq));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_svalc (.I0(sv), .O(sv_arb_lq_c));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign sv_arb = sv;
	assign sv_arb_fq = sv;
	assign sv_arb_fq_b = sv;
	assign sv_arb_lq = sv;
	assign sv_arb_lq_c = sv;
`else
	assign sv_arb      = sv_for_arb;
	assign sv_arb_fq   = sv_for_arb;
	assign sv_arb_fq_b = sv_for_arb;
	assign sv_arb_lq   = sv_for_arb;
	assign sv_arb_lq_c = sv_for_arb;
`endif
	/* Combinational muxes */
	(* max_fanout = 16 *) reg [2:0] wait_n;

	/* Register release and stall outputs to break long combinational path to SB and Sched */
	(* max_fanout = 16 *) reg r_rel_valid;
	(* max_fanout = 16 *) reg [WARP_W-1:0] r_rel_warp;
	(* max_fanout = 16 *) reg [SBE_W:0] r_rel_sbe;
	(* max_fanout = 16 *) reg [2:0] r_rel_cls;
	(* max_fanout = 16 *) reg r_wb_stall;

	wire in_src       = !fi_valid[0];
	wire in_src_ctl0  = !fi_valid_rep[0*16 + 10];
	wire in_src_reg0  = !fi_valid_rep[0*16 + 11];
	wire in_src_ctl1  = !fi_valid_rep[0*16 + 12];
	wire in_src_w0    = !fi_valid_rep[0*16 + 0];
	wire in_src_w1    = !fi_valid_rep[0*16 + 1];
	wire in_src_w2    = !fi_valid_rep[0*16 + 2];
	wire in_src_w3    = !fi_valid_rep[0*16 + 3];
	wire [IW-1:0] fe       = in_src      ? fi_data[IW +: IW]      : fi_data[0 +: IW];
	wire [4:0] fe_lane     = fe[36:32];
	wire [4:0] fe_lane_c0  = in_src_ctl0 ? fi_data[IW + 32 +: 5]  : fi_data[32 +: 5];
	wire [4:0] fe_lane_c1  = in_src_ctl1 ? fi_data[IW + 32 +: 5]  : fi_data[32 +: 5];
	wire [WARP_W-1:0] fe_warp_c0 = in_src_ctl0 ? fi_data[IW + IW-1 -: WARP_W] : fi_data[IW-1 -: WARP_W];
	wire [5:0] fe_reg_c0   = in_src_reg0 ? fi_data[IW + 37 +: 6]  : fi_data[37 +: 6];

	reg [DW-1:0] fe_data;
	reg [NPHYS-1:0] fe_lanes, fe_lanes_c1;
	integer l;
	always @(*) begin
		for (l = 0; l < NPHYS; l = l + 1) begin
			fe_data[l*32 +: 32] = fe[31:0];
			fe_lanes[l]    = {27'd0, fe_lane} % NPHYS == l;
			fe_lanes_c1[l] = {27'd0, fe_lane_c1} % NPHYS == l;
		end
	end
	wire [31:0] fe_grp    = {27'd0, fe_lane} / NPHYS;
	wire [31:0] fe_grp_c0 = {27'd0, fe_lane_c0} / NPHYS;

	generate
	if (REG_LONG != 0) begin : g_reg_long
		localparam LW = WARP_W + GRP_W + 7 + DW + NPHYS + 1 + 1 + (SBE_W + 1) + 3;
		wire [NL-1:0]           lk_valid;
		wire [NL-1:0]           lk_ready;
		wire [NL*WARP_W-1:0]    lk_warp;
		wire [NL*GRP_W-1:0]     lk_grp;
		wire [NL*7-1:0]         lk_rd;
		wire [NL*DW-1:0]        lk_data;
		wire [NL*NPHYS-1:0]     lk_lanes;
		wire [NL-1:0]           lk_wr;
		wire [NL-1:0]           lk_last;
		wire [NL*(SBE_W+1)-1:0] lk_sbe;
		wire [NL*3-1:0]         lk_cls;

		genvar glk;
		for (glk = 0; glk < NL; glk = glk + 1) begin : g_lskid
			atg_su_wb_skid #(.W(LW)) u_lskid (
				.clk(clk),
				.rst_n(rst_n),
				.in_valid(l_valid[glk]),
				.in_ready(l_ready[glk]),
				.in_data({
					l_warp[glk*WARP_W +: WARP_W],
					l_grp[glk*GRP_W +: GRP_W],
					l_rd[glk*7 +: 7],
					l_data[glk*DW +: DW],
					l_lanes[glk*NPHYS +: NPHYS],
					l_wr[glk],
					l_last[glk],
					l_sbe[glk*(SBE_W+1) +: (SBE_W+1)],
					l_cls[glk*3 +: 3]
				}),
				.out_valid(lk_valid[glk]),
				.out_ready(lk_ready[glk]),
				.out_data({
					lk_warp[glk*WARP_W +: WARP_W],
					lk_grp[glk*GRP_W +: GRP_W],
					lk_rd[glk*7 +: 7],
					lk_data[glk*DW +: DW],
					lk_lanes[glk*NPHYS +: NPHYS],
					lk_wr[glk],
					lk_last[glk],
					lk_sbe[glk*(SBE_W+1) +: (SBE_W+1)],
					lk_cls[glk*3 +: 3]
				})
			);
		end

		/* Constant-1 barrier FFs so ASIC synth cannot collapse replicated enables/slices. */
		(* dont_touch = "true" *) reg [15:0] en_post_wb0, en_post_wb1, en_post_wb2, en_post_wb3, en_post_wb4, en_post_wb5, en_post_wb6;
		(* dont_touch = "true" *) reg [15:0] en_post_wb24, en_post_wb25, en_post_wb26, en_post_wb27;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				en_post_wb0 <= 16'd0;
				en_post_wb1 <= 16'd0;
				en_post_wb2 <= 16'd0;
				en_post_wb3 <= 16'd0;
				en_post_wb4 <= 16'd0;
				en_post_wb5 <= 16'd0;
				en_post_wb6 <= 16'd0;
				en_post_wb24 <= 16'd0;
				en_post_wb25 <= 16'd0;
				en_post_wb26 <= 16'd0;
				en_post_wb27 <= 16'd0;
			end else begin
				en_post_wb0 <= 16'hFFFF;
				en_post_wb1 <= 16'hFFFF;
				en_post_wb2 <= 16'hFFFF;
				en_post_wb3 <= 16'hFFFF;
				en_post_wb4 <= 16'hFFFF;
				en_post_wb5 <= 16'hFFFF;
				en_post_wb6 <= 16'hFFFF;
				en_post_wb24 <= 16'hFFFF;
				en_post_wb25 <= 16'hFFFF;
				en_post_wb26 <= 16'hFFFF;
				en_post_wb27 <= 16'hFFFF;
			end
		end

		/* 1-entry registered input-FIFO output stage (fq_*) */
		(* keep = "true", max_fanout = 16 *) reg fq_valid;
		(* dont_touch = "true", equivalent_register_removal = "no" *) reg fq_valid_ctl, fq_valid_m0, fq_valid_m0b, fq_valid_m1, fq_valid_m1b, fq_valid_lq;
		(* dont_touch = "true", equivalent_register_removal = "no" *) reg [DW/4-1:0] fq_valid_sl;
		(* dont_touch = "true", equivalent_register_removal = "no" *) reg [DW/8-1:0] fq_valid_sl_ld;
		(* max_fanout = 16 *) reg [WARP_W-1:0] fq_warp;
		(* max_fanout = 16 *) reg [GRP_W-1:0]  fq_grp;
		(* max_fanout = 16 *) reg [5:0]        fq_reg;
		(* max_fanout = 16 *) reg [31:0]       fq_word;
		(* max_fanout = 16 *) reg [NPHYS-1:0]  fq_lanes;

		wire fq_can_load  = !fq_valid || !sv_arb_fq;
		wire fq_ld_ctrl   = fq_can_load;
		wire fq_ld_ctl2   = (!fq_valid_ctl || !sv_arb_fq) && en_post_wb11[12];
		wire fq_ld_lanes  = (!fq_valid_ctl || !sv_arb_fq) && en_post_wb11[13];
		wire fq_ld_w0   = (!fq_valid_ctl || !sv_arb_fq) && en_post_wb2[0];
		wire fq_ld_w1   = (!fq_valid_ctl || !sv_arb_fq) && en_post_wb2[1];
		wire fq_ld_w2   = (!fq_valid_ctl || !sv_arb_fq) && en_post_wb2[2];
		wire fq_ld_w3   = (!fq_valid_ctl || !sv_arb_fq) && en_post_wb2[3];
		wire fq_ld_vs0  = (!fq_valid_ctl || !sv_arb_fq_b) && en_post_wb2[4];
		wire fq_ld_vs1  = (!fq_valid_ctl || !sv_arb_fq_b) && en_post_wb2[5];
		wire fq_ld_vs2  = (!fq_valid_ctl || !sv_arb_fq_b) && en_post_wb2[6];
		wire fq_ld_vs3  = (!fq_valid_ctl || !sv_arb_fq_b) && en_post_wb2[7];
		wire fq_ld_vld0 = (!fq_valid_ctl || !sv_arb_fq_b) && en_post_wb3[4];
		wire fq_ld_vld1 = (!fq_valid_ctl || !sv_arb_fq_b) && en_post_wb3[5];
		wire fq_ld_vld2 = (!fq_valid_ctl || !sv_arb_fq_b) && en_post_wb3[6];
		wire fq_ld_vld3 = (!fq_valid_ctl || !sv_arb_fq_b) && en_post_wb3[7];
		wire       fi_any_c  = fi_valid_rep[0*16 + 8] || fi_valid_rep[1*16 + 8];
		wire       fi_any_st = fi_valid_rep[0*16 + 9] || fi_valid_rep[1*16 + 9];
		wire [1:0] fi_v_rdy  = {fi_valid_rep[1*16 + 9], fi_valid_rep[0*16 + 9]};
		assign fi_ready = fq_can_load ? (fi_v_rdy[0] ? 2'b01 : (fi_v_rdy[1] ? 2'b10 : 2'b00)) : 2'b00;

		wire fq_fi_any0   = (fi_valid_rep[0*16 + 4]  || fi_valid_rep[1*16 + 4])  && en_post_wb2[8];
		wire fq_fi_any1   = (fi_valid_rep[0*16 + 5]  || fi_valid_rep[1*16 + 5])  && en_post_wb2[9];
		wire fq_fi_any2   = (fi_valid_rep[0*16 + 6]  || fi_valid_rep[1*16 + 6])  && en_post_wb2[10];
		wire fq_fi_any3   = (fi_valid_rep[0*16 + 7]  || fi_valid_rep[1*16 + 7])  && en_post_wb2[11];
		wire fq_fi_any0_l = (fi_valid_rep[0*16 + 13] || fi_valid_rep[1*16 + 13]) && en_post_wb5[11];
		wire fq_fi_any1_l = (fi_valid_rep[0*16 + 14] || fi_valid_rep[1*16 + 14]) && en_post_wb5[12];
		wire fq_fi_any2_l = (fi_valid_rep[0*16 + 15] || fi_valid_rep[1*16 + 15]) && en_post_wb5[13];
		wire fq_fi_any3_l = (fi_valid_rep[0*16 + 13] || fi_valid_rep[1*16 + 13]) && en_post_wb5[14];
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				fq_valid      <= 1'b0;
				fq_valid_ctl  <= 1'b0;
				fq_valid_m0   <= 1'b0;
				fq_valid_m0b  <= 1'b0;
				fq_valid_m1   <= 1'b0;
				fq_valid_m1b  <= 1'b0;
				fq_valid_lq   <= 1'b0;
				fq_valid_sl   <= {(DW/4){1'b0}};
				fq_valid_sl_ld<= {(DW/8){1'b0}};
				fq_warp       <= {WARP_W{1'b0}};
				fq_grp        <= {GRP_W{1'b0}};
				fq_reg        <= 6'd0;
				fq_lanes      <= {NPHYS{1'b0}};
				fq_word       <= 32'd0;
			end else begin
				if (fq_ld_ctrl) begin
					fq_valid     <= fi_any_c;
					fq_valid_ctl <= fi_any_c;
					fq_valid_m0  <= fi_any_c;
					fq_valid_m0b <= fi_any_c;
					fq_valid_m1  <= fi_any_c;
					fq_valid_m1b <= fi_any_c;
					fq_valid_lq  <= fi_any_c;
				end
				if (fq_ld_ctl2) begin
					fq_warp      <= fe_warp_c0;
					fq_grp       <= fe_grp_c0[GRP_W-1:0];
					fq_reg       <= fe_reg_c0;
				end
				if (fq_ld_lanes)
					fq_lanes     <= fe_lanes_c1;
				if (fq_ld_vs0)  fq_valid_sl[DW/16*0 +: DW/16]   <= {(DW/16){fq_fi_any0}};
				if (fq_ld_vs1)  fq_valid_sl[DW/16*1 +: DW/16]   <= {(DW/16){fq_fi_any1}};
				if (fq_ld_vs2)  fq_valid_sl[DW/16*2 +: DW/16]   <= {(DW/16){fq_fi_any2}};
				if (fq_ld_vs3)  fq_valid_sl[DW/16*3 +: DW/16]   <= {(DW/16){fq_fi_any3}};
				if (fq_ld_vld0) fq_valid_sl_ld[DW/32*0 +: DW/32] <= {(DW/32){fq_fi_any0_l}};
				if (fq_ld_vld1) fq_valid_sl_ld[DW/32*1 +: DW/32] <= {(DW/32){fq_fi_any1_l}};
				if (fq_ld_vld2) fq_valid_sl_ld[DW/32*2 +: DW/32] <= {(DW/32){fq_fi_any2_l}};
				if (fq_ld_vld3) fq_valid_sl_ld[DW/32*3 +: DW/32] <= {(DW/32){fq_fi_any3_l}};
				if (fq_ld_w0)  fq_word[7:0]   <= in_src_w0 ? fi_data[IW + 0  +: 8] : fi_data[0  +: 8];
				if (fq_ld_w1)  fq_word[15:8]  <= in_src_w1 ? fi_data[IW + 8  +: 8] : fi_data[8  +: 8];
				if (fq_ld_w2)  fq_word[23:16] <= in_src_w2 ? fi_data[IW + 16 +: 8] : fi_data[16 +: 8];
				if (fq_ld_w3)  fq_word[31:24] <= in_src_w3 ? fi_data[IW + 24 +: 8] : fi_data[24 +: 8];
			end
		end

		wire [DW-1:0] fq_data = {NPHYS{fq_word}};

		wire [NL-1:0] lk_valid_rr, lk_valid_rdy, lk_valid_we, lk_valid_lq;
		genvar g_lkv;
		for (g_lkv = 0; g_lkv < NL; g_lkv = g_lkv + 1) begin : g_lkv_buf
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lkv_rr  (.I0(lk_valid[g_lkv]), .O(lk_valid_rr[g_lkv]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lkv_rdy (.I0(lk_valid[g_lkv]), .O(lk_valid_rdy[g_lkv]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lkv_we  (.I0(lk_valid[g_lkv]), .O(lk_valid_we[g_lkv]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lkv_lq  (.I0(lk_valid[g_lkv]), .O(lk_valid_lq[g_lkv]));
`else
			assign lk_valid_rr[g_lkv]  = lk_valid[g_lkv];
			assign lk_valid_rdy[g_lkv] = lk_valid[g_lkv];
			assign lk_valid_we[g_lkv]  = lk_valid[g_lkv];
			assign lk_valid_lq[g_lkv]  = lk_valid[g_lkv];
`endif
		end

		/* Pre-decoded pairwise priority matrix (<= 9 cmos3 total through u_lskid). */
		reg  [NL-1:0] rr_ge_r;
		(* keep = "true" *) reg [NL*NL-1:0] rr_before_r;
		(* keep = "true" *) wire [NL-1:0] win_fast;
		genvar g_lk, g_kk;
		for (g_lk = 0; g_lk < NL; g_lk = g_lk + 1) begin : g_lk_pe
			assign win_fast[g_lk] = lk_valid_rr[g_lk] && !(|(lk_valid_rr & rr_before_r[g_lk*NL +: NL]));
		end
		wire          ksel_v   = |lk_valid_we;
		wire [NL-1:0] lk_s_one = win_fast;

		wire [NL-1:0] lk_we_in;
		wire [NL-1:0] lk_rq_in;
		genvar gwe;
		for (gwe = 0; gwe < NL; gwe = gwe + 1) begin : g_lk_we
			assign lk_we_in[gwe] = lk_valid_we[gwe] && lk_wr[gwe] && (lk_rd[gwe*7 +: 7] != 7'd63);
			assign lk_rq_in[gwe] = lk_valid_we[gwe] && lk_wr[gwe] && (lk_rd[gwe*7 +: 7] == 7'd63);
		end

		(* keep = "true" *) wire [NL-1:0] lk_one_c0 = lk_s_one & {NL{en_post_wb17[10]}};
		(* keep = "true" *) wire [NL-1:0] lk_one_c1 = lk_s_one & {NL{en_post_wb17[11]}};
		(* keep = "true" *) wire [NL-1:0] lk_one_ln_lo = lk_s_one & {NL{en_post_wb17[12]}};
		(* keep = "true" *) wire [NL-1:0] lk_one_ln_hi = lk_s_one & {NL{en_post_wb17[12]}};
		reg [WARP_W-1:0] lk_s_warp;
		reg [GRP_W-1:0]  lk_s_grp;
		reg [5:0]        lk_s_rd;
		reg [NPHYS-1:0]  lk_s_lanes;
		reg              lk_s_wr;
		reg              lk_s_we;
		reg              lk_s_rq;
		reg              lk_s_last;
		reg [SBE_W:0]    lk_s_sbe;
		reg [2:0]        lk_s_cls;
		integer mk;
		always @(*) begin
			lk_s_warp  = {WARP_W{1'b0}};
			lk_s_grp   = {GRP_W{1'b0}};
			lk_s_rd    = 6'd0;
			lk_s_lanes = {NPHYS{1'b0}};
			lk_s_wr    = 1'b0;
			lk_s_we    = 1'b0;
			lk_s_rq    = 1'b0;
			lk_s_last  = 1'b0;
			lk_s_sbe   = {(SBE_W+1){1'b0}};
			lk_s_cls   = 3'd0;
			for (mk = 0; mk < NL; mk = mk + 1) begin
				if (lk_one_c0[mk]) begin
					lk_s_warp  = lk_s_warp  | lk_warp[mk*WARP_W +: WARP_W];
					lk_s_grp   = lk_s_grp   | lk_grp[mk*GRP_W +: GRP_W];
					lk_s_rd    = lk_s_rd    | lk_rd[mk*7 +: 6];
					lk_s_wr    = lk_s_wr    | lk_wr[mk];
				end
				if (lk_one_c1[mk]) begin
					lk_s_we    = lk_s_we    | lk_we_in[mk];
					lk_s_rq    = lk_s_rq    | lk_rq_in[mk];
					lk_s_last  = lk_s_last  | lk_last[mk];
					lk_s_sbe   = lk_s_sbe   | lk_sbe[mk*(SBE_W+1) +: (SBE_W+1)];
					lk_s_cls   = lk_s_cls   | lk_cls[mk*3 +: 3];
				end
				if (lk_one_ln_lo[mk]) begin
					lk_s_lanes[0 +: (NPHYS/2)] = lk_s_lanes[0 +: (NPHYS/2)] | lk_lanes[mk*NPHYS +: (NPHYS/2)];
				end
				if (lk_one_ln_hi[mk]) begin
					lk_s_lanes[(NPHYS/2) +: (NPHYS/2)] = lk_s_lanes[(NPHYS/2) +: (NPHYS/2)] | lk_lanes[mk*NPHYS + (NPHYS/2) +: (NPHYS/2)];
				end
			end
		end

		/* 2-stage mandatory pipeline (lq1_* -> lq_*) cuts wb.rr -> wb (20 cmos3 -> <=10). */
		(* keep = "true", max_fanout = 16 *) reg lq1_valid;
		(* dont_touch = "true", equivalent_register_removal = "no" *) reg lq1_valid_rr;
		(* dont_touch = "true", equivalent_register_removal = "no" *) reg [NL-1:0] lq1_rdy_sk;
		wire lq_in_rdy = !lq1_valid;
		reg [WARP_W-1:0] lq1_warp;
		reg [GRP_W-1:0]  lq1_grp;
		reg [5:0]        lq1_reg;
		reg [NPHYS-1:0]  lq1_lanes;
		reg              lq1_wr;
		(* dont_touch = "true", equivalent_register_removal = "no" *) reg lq1_wr_1, lq1_wr_2;
		reg              lq1_we;
		reg              lq1_rq;
		reg              lq1_last;
		reg [SBE_W:0]    lq1_sbe;
		reg [2:0]        lq1_cls;

		(* keep = "true", max_fanout = 12 *) reg lq_valid;
		(* dont_touch = "true", equivalent_register_removal = "no" *) reg [3:0] lq_valid_hw, lq_wr_hw, fq_valid_lq_hw;
		(* max_fanout = 12 *) reg [WARP_W-1:0] lq_warp;
		(* max_fanout = 12 *) reg [GRP_W-1:0]  lq_grp;
		(* max_fanout = 12 *) reg [5:0]        lq_reg;
		(* max_fanout = 12 *) reg [NPHYS-1:0]  lq_lanes;
		(* keep = "true", max_fanout = 12 *) reg lq_wr;
		(* keep = "true", max_fanout = 12 *) reg lq_we;
		(* keep = "true", max_fanout = 12 *) reg lq_rq;
		(* max_fanout = 12 *) reg              lq_last;
		(* max_fanout = 12 *) reg [SBE_W:0]    lq_sbe;
		(* max_fanout = 12 *) reg [2:0]        lq_cls;

		(* dont_touch = "true" *) reg [DW/8-1:0] lq1_valid_sl, lq_valid_sl, lq_wr_sl;
		wire lq_done    = !lq_wr || (!sv_arb_lq_c && !fq_valid_lq);
		wire lq_head_we = lq_done || !lq_valid;
		wire lq_head_we_ctl, lq_head_we_d0a, lq_head_we_d0c, lq_head_we_d0b, lq_head_we_d1, lq1_ctl_we0a, lq1_ctl_we0d, lq1_ctl_we0b, lq1_ctl_we0c, lq1_ctl_we1;
		(* keep = "true" *) wire lq1_rr_ge_we;
		(* keep = "true" *) wire [NL-1:0] lk_v_c0 = lk_valid_lq & {NL{en_post_wb12[8]}};
		(* keep = "true" *) wire [NL-1:0] lk_v_c1 = lk_valid_lq & {NL{en_post_wb12[9]}};
		(* keep = "true" *) wire [NL-1:0] lk_v_rr = lk_valid_lq & {NL{en_post_wb12[10]}};
		(* keep = "true" *) wire [NL-1:0] lk_v_sl = lk_valid_lq & {NL{en_post_wb12[11]}};
		(* keep = "true" *) wire [NL-1:0] lk_v_d0 = lk_valid_lq & {NL{en_post_wb12[12]}};
		(* keep = "true" *) wire [NL-1:0] lk_v_d1 = lk_valid_lq & {NL{en_post_wb12[13]}};
		(* keep = "true" *) wire [NL-1:0] lk_v_d2 = lk_valid_lq & {NL{en_post_wb12[14]}};
		wire lq1_take_ctl0 = (|lk_v_c0) && lq_in_rdy && en_post_wb5[0];
		wire lq1_take_ctl1 = (|lk_v_c1) && lq_in_rdy && en_post_wb11[14];
		(* keep = "true" *) wire [3:0] lq1_take_sl_g = {4{(|lk_v_sl) && lq_in_rdy}} & {en_post_wb5[7:5], en_post_wb5[1]};
		wire lq1_take_d0  = (|lk_v_d0) && lq_in_rdy && en_post_wb5[2];
		wire lq1_take_d1  = (|lk_v_d1) && lq_in_rdy && en_post_wb5[3];
		wire lq1_take_d2  = (|lk_v_d2) && lq_in_rdy && en_post_wb5[4];
		assign lq_head_we_ctl = lq_head_we && en_post_wb4[0];
		assign lq_head_we_d0a = lq_head_we && en_post_wb4[1];
		assign lq_head_we_d0c = lq_head_we && en_post_wb17[15];
		assign lq_head_we_d0b = lq_head_we && en_post_wb4[2];
		assign lq_head_we_d1  = lq_head_we && en_post_wb4[3];
		assign lq1_ctl_we0a   = lq1_take_ctl0 && en_post_wb4[4];
		assign lq1_ctl_we0d   = lq1_take_ctl0 && en_post_wb12[7];
		assign lq1_ctl_we0b   = lq1_take_ctl0 && en_post_wb4[5];
		assign lq1_ctl_we0c   = lq1_take_ctl0 && en_post_wb5[8];
		assign lq1_ctl_we1    = lq1_take_ctl1 && en_post_wb4[6];
		wire lq1_rr_we_raw = (|lk_v_rr) && !lq1_valid_rr;
		wire lq1_rr_we_a, lq1_rr_we_b;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rrwe_a (.I0(lq1_rr_we_raw), .O(lq1_rr_we_a));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rrwe_b (.I0(lq1_rr_we_raw), .O(lq1_rr_we_b));
`else
		assign lq1_rr_we_a = lq1_rr_we_raw;
		assign lq1_rr_we_b = lq1_rr_we_raw;
`endif
		assign lq1_rr_ge_we   = lq1_rr_we_a && en_post_wb4[7];
		(* keep = "true" *) wire [NL-1:0] lq1_rr_row_we;
		genvar grw;
		for (grw = 0; grw < NL; grw = grw + 1) begin : g_rr_we
			assign lq1_rr_row_we[grw] = ((grw < 3) ? lq1_rr_we_a : lq1_rr_we_b) && en_post_wb12[grw];
		end

		wire [DW/8-1:0] lq1_d_we;
		genvar glqwe;
		for (glqwe = 0; glqwe < DW / 8; glqwe = glqwe + 1) begin : g_lq1_dwe
			wire lq1_td = (glqwe < 11) ? lq1_take_d0 : (glqwe < 22) ? lq1_take_d1 : lq1_take_d2;
			assign lq1_d_we[glqwe] = lq1_td && ((glqwe < 16) ? en_post_wb0[glqwe % 16] : en_post_wb1[glqwe % 16]);
		end

		(* keep = "true" *) wire sv_arb_lq_b = sv_arb_lq && en_post_wb11[11];
		wire [NPHYS-1:0] lq1_sl_we, lq_hw_sl_we, lq_hw_sl_clr;
		genvar gslg;
		for (gslg = 0; gslg < NPHYS; gslg = gslg + 1) begin : g_lq_sl_we
			wire sv_lq_g   = (gslg < (NPHYS / 2)) ? sv_arb_lq : sv_arb_lq_b;
			wire lq_done_g = !lq_wr_hw[(gslg * 4) / NPHYS] || (!sv_lq_g && !fq_valid_lq_hw[(gslg * 4) / NPHYS]);
			wire lq_hw_g   = lq_done_g || !lq_valid_hw[(gslg * 4) / NPHYS];
			assign lq1_sl_we[gslg]    = lq1_take_sl_g[(gslg * 4) / NPHYS] && en_post_wb3[8 + (gslg % 8)];
			assign lq_hw_sl_we[gslg]  = lq_hw_g && en_post_wb4[8 + (gslg % 8)];
			assign lq_hw_sl_clr[gslg] = lq_hw_g && en_post_wb11[gslg % 8];
		end

		genvar glkr;
		for (glkr = 0; glkr < NL; glkr = glkr + 1) begin : g_lkr
			assign lk_ready[glkr] = lq1_rdy_sk[glkr] && lk_valid_rdy[glkr] && !(|(lk_valid_rdy & rr_before_r[glkr*NL +: NL]));
		end

		wire [NL-1:0] lk_s_one_b0, lk_s_one_b1, lk_s_one_b2, lk_s_one_b3;
		genvar g_lksb;
		for (g_lksb = 0; g_lksb < NL; g_lksb = g_lksb + 1) begin : g_lks_buf
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lkso0 (.I0(lk_s_one[g_lksb]), .O(lk_s_one_b0[g_lksb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lkso1 (.I0(lk_s_one[g_lksb]), .O(lk_s_one_b1[g_lksb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lkso2 (.I0(lk_s_one[g_lksb]), .O(lk_s_one_b2[g_lksb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lkso3 (.I0(lk_s_one[g_lksb]), .O(lk_s_one_b3[g_lksb]));
`else
			assign lk_s_one_b0[g_lksb] = lk_s_one[g_lksb];
			assign lk_s_one_b1[g_lksb] = lk_s_one[g_lksb];
			assign lk_s_one_b2[g_lksb] = lk_s_one[g_lksb];
			assign lk_s_one_b3[g_lksb] = lk_s_one[g_lksb];
`endif
		end
		localparam N_KS_GRP = (DW / 8 + 1) / 2;
		wire [63:0] en_ks_grp = {en_post_wb27, en_post_wb26, en_post_wb25, en_post_wb24};
		(* keep = "true" *) wire [NL-1:0] lk_one_grp [0:N_KS_GRP-1];
		genvar gkg;
		for (gkg = 0; gkg < N_KS_GRP; gkg = gkg + 1) begin : g_ksel_grp
			genvar gkb;
			for (gkb = 0; gkb < NL; gkb = gkb + 1) begin : g_ksel_grp_bit
				wire lk_so_s = (gkg < 16) ? lk_s_one_b0[gkb] : (gkg < 32) ? lk_s_one_b1[gkb] : (gkg < 48) ? lk_s_one_b2[gkb] : lk_s_one_b3[gkb];
				assign lk_one_grp[gkg][gkb] = lk_so_s && en_ks_grp[gkg];
			end
		end

`ifdef SYNTH_KINTEX7
		wire [NS*16-1:0] sv_lqd_b;
		genvar glqvb;
		for (glqvb = 0; glqvb < NS*8; glqvb = glqvb + 1) begin : g_sv_lqd_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_svlqd0 (.I0(s_valid_rep[glqvb]), .O(sv_lqd_b[glqvb*2 + 0]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_svlqd1 (.I0(s_valid_rep[glqvb]), .O(sv_lqd_b[glqvb*2 + 1]));
		end
`endif
		genvar glqd;
		for (glqd = 0; glqd < DW / 8; glqd = glqd + 1) begin : g_lqd_sl
			localparam integer LQ_SL = ((glqd * 8) / (DW / 8) + 1) % 8;
			wire en_lqd_b = ((glqd % 32) < 16) ? en_post_wb9[glqd % 16] : en_post_wb10[glqd % 16];
`ifdef SYNTH_KINTEX7
			wire [NS-1:0] sv_lqd = (USE_SV_REP ?
				{sv_lqd_b[(5*8+LQ_SL)*2 + glqd[1]], sv_lqd_b[(4*8+LQ_SL)*2 + glqd[1]], sv_lqd_b[(3*8+LQ_SL)*2 + glqd[1]],
				 sv_lqd_b[(2*8+LQ_SL)*2 + glqd[1]], sv_lqd_b[(1*8+LQ_SL)*2 + glqd[1]], sv_lqd_b[(0*8+LQ_SL)*2 + glqd[1]]} :
				s_valid_sel) & {NS{en_lqd_b}};
`else
			wire [NS-1:0] sv_lqd = (USE_SV_REP ?
				{s_valid_rep[5*8+LQ_SL], s_valid_rep[4*8+LQ_SL], s_valid_rep[3*8+LQ_SL],
				 s_valid_rep[2*8+LQ_SL], s_valid_rep[1*8+LQ_SL], s_valid_rep[0*8+LQ_SL]} :
				s_valid_sel) & {NS{en_lqd_b}};
`endif
			wire en_sel_w    = (glqd < 16) ? en_post_wb5[glqd % 16]  : en_post_wb6[glqd % 16];
			wire en_sel_w_hi = (glqd < 16) ? en_post_wb19[glqd % 16] : en_post_wb20[glqd % 16];
			wire en_sel_r    = (glqd < 16) ? en_post_wb13[glqd % 16] : en_post_wb14[glqd % 16];
			wire en_sel_r_hi = (glqd < 16) ? en_post_wb21[glqd % 16] : en_post_wb22[glqd % 16];
			wire en_sel_ld = (glqd < 16) ? en_post_wb15[glqd % 16] : en_post_wb16[glqd % 16];
			wire [NS-1:0] sv_lqd_w_lo = sv_lqd & {NS{en_sel_w}};
			wire [NS-1:0] sv_lqd_w_hi = sv_lqd & {NS{en_sel_w_hi}};
			wire [NS-1:0] sv_lqd_r_lo = sv_lqd & {NS{en_sel_r}};
			wire [NS-1:0] sv_lqd_r_hi = sv_lqd & {NS{en_sel_r_hi}};
			wire [NS-1:0] sv_lqd_ld = sv_lqd & {NS{en_sel_ld}};
			wire sv_lqd_any = |sv_lqd_ld;
			wire lq_ld_s = !lq_valid_sl[glqd] || !lq_wr_sl[glqd] || (!sv_lqd_any && !fq_valid_sl_ld[glqd]);
			wire wb_sel1_w_lo = !(sv_lqd_w_lo[0] || sv_lqd_w_lo[1] || sv_lqd_w_lo[2] || sv_lqd_w_lo[3]);
			wire wb_sel0_w_lo = !(sv_lqd_w_lo[0] || sv_lqd_w_lo[1]) && (sv_lqd_w_lo[2] || sv_lqd_w_lo[3] || !(sv_lqd_w_lo[4] || sv_lqd_w_lo[5]));
			wire wb_sel1_w_hi = !(sv_lqd_w_hi[0] || sv_lqd_w_hi[1] || sv_lqd_w_hi[2] || sv_lqd_w_hi[3]);
			wire wb_sel0_w_hi = !(sv_lqd_w_hi[0] || sv_lqd_w_hi[1]) && (sv_lqd_w_hi[2] || sv_lqd_w_hi[3] || !(sv_lqd_w_hi[4] || sv_lqd_w_hi[5]));
			wire wb_sel1_r_lo = !(sv_lqd_r_lo[0] || sv_lqd_r_lo[1] || sv_lqd_r_lo[2] || sv_lqd_r_lo[3]);
			wire wb_sel0_r_lo = !(sv_lqd_r_lo[0] || sv_lqd_r_lo[1]) && (sv_lqd_r_lo[2] || sv_lqd_r_lo[3] || !(sv_lqd_r_lo[4] || sv_lqd_r_lo[5]));
			wire wb_sel1_r_hi = !(sv_lqd_r_hi[0] || sv_lqd_r_hi[1] || sv_lqd_r_hi[2] || sv_lqd_r_hi[3]);
			wire wb_sel0_r_hi = !(sv_lqd_r_hi[0] || sv_lqd_r_hi[1]) && (sv_lqd_r_hi[2] || sv_lqd_r_hi[3] || !(sv_lqd_r_hi[4] || sv_lqd_r_hi[5]));

			(* keep = "true" *) wire [NL-1:0] lk_one_h;
			genvar ghb;
			for (ghb = 0; ghb < NL; ghb = ghb + 1) begin : g_lk1h_h_bit
				assign lk_one_h[ghb] = lk_one_grp[glqd / 2][ghb];
			end

			reg [7:0] d_h;
			integer imh;
			always @(*) begin
				d_h = 8'd0;
				for (imh = 0; imh < NL; imh = imh + 1)
					if (lk_one_h[imh])
						d_h = d_h | lk_data[imh*DW + glqd*8 +: 8];
			end

			(* shreg_extract = "no", max_fanout = 12 *) reg [7:0] lq_d_sl;
			(* shreg_extract = "no" *) reg [7:0] lq1_d_sl;
			always @(posedge clk) begin
				if (lq1_d_we[glqd])
					lq1_d_sl <= d_h;
				if (lq_ld_s && lq1_valid_sl[glqd])
					lq_d_sl <= lq1_d_sl;
			end
			wire [3:0] sd_fl_lo = fq_valid_sl[glqd*2 + 0] ? fq_data[glqd*8 + 0 +: 4] : lq_d_sl[3:0];
			wire [3:0] sd_fl_hi = fq_valid_sl[glqd*2 + 1] ? fq_data[glqd*8 + 4 +: 4] : lq_d_sl[7:4];
			assign w_data[glqd*8 +: 4]  = wb_sel1_w_lo ? (wb_sel0_w_lo ? sd_fl_lo : sd_45_bus[glqd*8 +: 4]) :
				(wb_sel0_w_lo ? sd_23_bus[glqd*8 +: 4] : sd_01_bus[glqd*8 +: 4]);
			assign w_data[glqd*8+4 +: 4] = wb_sel1_w_hi ? (wb_sel0_w_hi ? sd_fl_hi : sd_45_bus[glqd*8+4 +: 4]) :
				(wb_sel0_w_hi ? sd_23_bus[glqd*8+4 +: 4] : sd_01_bus[glqd*8+4 +: 4]);
			assign rq_data[glqd*8 +: 4]  = wb_sel1_r_lo ? (wb_sel0_r_lo ? lq_d_sl[3:0] : sd_45_bus[glqd*8 +: 4]) :
				(wb_sel0_r_lo ? sd_23_bus[glqd*8 +: 4] : sd_01_bus[glqd*8 +: 4]);
			assign rq_data[glqd*8+4 +: 4] = wb_sel1_r_hi ? (wb_sel0_r_hi ? lq_d_sl[7:4] : sd_45_bus[glqd*8+4 +: 4]) :
				(wb_sel0_r_hi ? sd_23_bus[glqd*8+4 +: 4] : sd_01_bus[glqd*8+4 +: 4]);
		end

		integer gisl;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				lq1_valid     <= 1'b0;
				lq1_valid_rr  <= 1'b0;
				lq1_rdy_sk    <= {NL{1'b1}};
				lq1_valid_sl  <= {(DW/8){1'b0}};
				lq1_warp      <= {WARP_W{1'b0}};
				lq1_grp       <= {GRP_W{1'b0}};
				lq1_reg       <= 6'd0;
				lq1_lanes     <= {NPHYS{1'b0}};
				lq1_wr        <= 1'b0;
				lq1_wr_1      <= 1'b0;
				lq1_wr_2      <= 1'b0;
				lq1_we        <= 1'b0;
				lq1_rq        <= 1'b0;
				lq1_last      <= 1'b0;
				lq1_sbe       <= {(SBE_W+1){1'b0}};
				lq1_cls       <= 3'd0;
				lq_valid      <= 1'b0;
				lq_valid_hw   <= 4'd0;
				lq_valid_sl   <= {(DW/8){1'b0}};
				lq_warp       <= {WARP_W{1'b0}};
				lq_grp        <= {GRP_W{1'b0}};
				lq_reg        <= 6'd0;
				lq_lanes      <= {NPHYS{1'b0}};
				lq_wr         <= 1'b0;
				lq_wr_hw      <= 4'd0;
				fq_valid_lq_hw <= 4'd0;
				lq_wr_sl      <= {(DW/8){1'b0}};
				lq_we         <= 1'b0;
				lq_rq         <= 1'b0;
				lq_last       <= 1'b0;
				lq_sbe        <= {(SBE_W+1){1'b0}};
				lq_cls        <= 3'd0;
			end else begin
				if (fq_ld_ctrl)
					fq_valid_lq_hw <= {4{fi_any_c}};
				if (lq1_ctl_we0a) begin
					lq1_valid    <= 1'b1;
					lq1_valid_rr <= 1'b1;
					lq1_rdy_sk   <= {NL{1'b0}};
				end else if (lq_head_we_ctl && lq1_valid) begin
					lq1_valid    <= 1'b0;
					lq1_valid_rr <= 1'b0;
					lq1_rdy_sk   <= {NL{1'b1}};
				end
				if (lq1_ctl_we0d) begin
					lq1_warp   <= lk_s_warp;
					lq1_grp    <= lk_s_grp;
					lq1_reg    <= lk_s_rd[5:0];
				end
				if (lq1_ctl_we0c) begin
					lq1_wr     <= lk_s_wr;
					lq1_wr_1   <= lk_s_wr;
					lq1_wr_2   <= lk_s_wr;
				end
				if (lq1_ctl_we0b) begin
					lq1_we    <= lk_s_we;
					lq1_rq    <= lk_s_rq;
					lq1_last  <= lk_s_last;
					lq1_sbe   <= lk_s_sbe;
					lq1_cls   <= lk_s_cls;
				end
				if (lq1_ctl_we1)
					lq1_lanes <= lk_s_lanes;
				if (lq_head_we_d0a) begin
					lq_valid    <= lq1_valid;
					lq_valid_hw <= {4{lq1_valid}};
					lq_wr       <= lq1_wr;
					lq_wr_hw    <= {4{lq1_wr}};
				end
				if (lq_head_we_d0c) begin
					lq_warp     <= lq1_warp;
					lq_grp      <= lq1_grp;
					lq_reg      <= lq1_reg;
				end
				if (lq_head_we_d0b) begin
					lq_we    <= lq1_we;
					lq_rq    <= lq1_rq;
					lq_last  <= lq1_last;
					lq_sbe   <= lq1_sbe;
					lq_cls   <= lq1_cls;
				end
				if (lq_head_we_d1)
					lq_lanes <= lq1_lanes;
				for (gisl = 0; gisl < NPHYS; gisl = gisl + 1) begin
					if (lq1_sl_we[gisl])
						lq1_valid_sl[gisl*4 +: 4] <= 4'hF;
					else if (lq_hw_sl_clr[gisl])
						lq1_valid_sl[gisl*4 +: 4] <= 4'h0;
					if (lq_hw_sl_we[gisl]) begin
						lq_valid_sl[gisl*4 +: 4] <= lq1_valid_sl[gisl*4 +: 4];
						lq_wr_sl[gisl*4 +: 4]    <= {4{(gisl < (NPHYS / 2)) ? lq1_wr_1 : lq1_wr_2}};
					end
				end
			end
		end

		(* keep = "true" *) wire [NL-1:0] lk_one_nrr_ge = lk_s_one & {NL{en_post_wb17[0]}};
		(* keep = "true" *) wire [NL-1:0] lk_one_nrr0   = lk_s_one & {NL{en_post_wb17[1]}};
		(* keep = "true" *) wire [NL-1:0] lk_one_nrr1   = lk_s_one & {NL{en_post_wb17[2]}};
		(* keep = "true" *) wire [NL-1:0] lk_one_nrr2   = lk_s_one & {NL{en_post_wb17[3]}};
		wire [NL-1:0] next_rr_ge, next_rr_ge0, next_rr_ge1, next_rr_ge2;
		assign next_rr_ge[0]  = lk_one_nrr_ge[NL - 1];
		assign next_rr_ge0[0] = lk_one_nrr0[NL - 1];
		assign next_rr_ge1[0] = lk_one_nrr1[NL - 1];
		assign next_rr_ge2[0] = lk_one_nrr2[NL - 1];
		for (g_lk = 1; g_lk < NL; g_lk = g_lk + 1) begin : g_nrr_ge
			assign next_rr_ge[g_lk]  = lk_one_nrr_ge[NL - 1] || (|lk_one_nrr_ge[g_lk-1:0]);
			assign next_rr_ge0[g_lk] = lk_one_nrr0[NL - 1]   || (|lk_one_nrr0[g_lk-1:0]);
			assign next_rr_ge1[g_lk] = lk_one_nrr1[NL - 1]   || (|lk_one_nrr1[g_lk-1:0]);
			assign next_rr_ge2[g_lk] = lk_one_nrr2[NL - 1]   || (|lk_one_nrr2[g_lk-1:0]);
		end
		wire [NL-1:0] next_rr_ge_r0 = next_rr_ge0 & en_post_wb17[9:4];
		wire [NL-1:0] next_rr_ge_c0 = next_rr_ge0 & en_post_wb18[5:0];
		wire [NL-1:0] next_rr_ge_r1 = next_rr_ge1 & en_post_wb18[11:6];
		wire [NL-1:0] next_rr_ge_c1 = next_rr_ge1 & en_post_wb23[11:6];
		wire [NL-1:0] next_rr_ge_r2 = next_rr_ge2 & en_post_wb23[5:0];
		wire [NL-1:0] next_rr_ge_c2 = next_rr_ge2 & {en_post_wb17[14:13], en_post_wb18[15:12]};
		wire [NL-1:0] next_rr_ge_r  = {next_rr_ge_r2[5:4], next_rr_ge_r1[3:2], next_rr_ge_r0[1:0]};

		wire [2:0] wait_n_p1;
		wire unused_co_wait;
		am_add #(.W(3)) u_add_wait (
			.a(wait_n),
			.b(3'd1),
			.ci(1'b0),
			.s(wait_n_p1),
			.co(unused_co_wait)
		);
		wire [2:0] wait_n_next = (&wait_n) ? 3'd7 : wait_n_p1;

		wire l_stalled = lq_valid && lq_wr && (sv_arb_lq_c || fq_valid_lq);
		integer irg, irk;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				rr_ge_r <= {NL{1'b1}};
				for (irg = 0; irg < NL; irg = irg + 1)
					for (irk = 0; irk < NL; irk = irk + 1)
						rr_before_r[irg*NL + irk] <= (irk < irg) ? 1'b1 : 1'b0;
				wait_n  <= 3'd0;
			end else begin
				if (lq1_rr_ge_we)
					rr_ge_r <= next_rr_ge;
				for (irg = 0; irg < NL; irg = irg + 1)
					if (lq1_rr_row_we[irg])
						for (irk = 0; irk < NL; irk = irk + 1) begin
							if (irk < irg)
								rr_before_r[irg*NL + irk] <= ((irg < 2) ? next_rr_ge_c0[irk] : (irg < 4) ? next_rr_ge_c1[irk] : next_rr_ge_c2[irk]) || !next_rr_ge_r[irg];
							else if (irk > irg)
								rr_before_r[irg*NL + irk] <= ((irg < 2) ? next_rr_ge_c0[irk] : (irg < 4) ? next_rr_ge_c1[irk] : next_rr_ge_c2[irk]) && !next_rr_ge_r[irg];
							else
								rr_before_r[irg*NL + irk] <= 1'b0;
						end
				if (l_stalled)
					wait_n <= wait_n_next;
				else
					wait_n <= 3'd0;
			end
		end

		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				r_rel_valid <= 1'b0;
				r_rel_warp  <= {WARP_W{1'b0}};
				r_rel_sbe   <= {(SBE_W+1){1'b0}};
				r_rel_cls   <= 3'd0;
				r_wb_stall  <= 1'b0;
			end else begin
				r_rel_valid <= lq_valid && lq_done && lq_last;
				r_rel_warp  <= lq_warp;
				r_rel_sbe   <= lq_sbe;
				r_rel_cls   <= lq_cls;
				r_wb_stall  <= (wait_n > 3'd4) || fi_any_st || fq_valid_lq;
			end
		end

		wire sv_ctl, sv_w_m0, sv_w_m1, sv_rq;
		assign sv_ctl  = sv && en_post_wb2[13];
		assign sv_w_m0 = sv && en_post_wb2[14];
		assign sv_w_m1 = sv && en_post_wb2[15];
		assign sv_rq   = sv && en_post_wb5[15];
		wire s_rq = sv_rq && !s_we_pre;
		wire non_s_we = fq_valid_m1b ? 1'b1 : (lq_valid && lq_we);

		assign w_en    = s_we_012 || s_we_345 || (!sv_ctl && non_s_we);
		assign w_warp  = sv_w_m0 ? sw       : (fq_valid_m0  ? fq_warp  : lq_warp);
		assign w_grp   = sv_w_m0 ? sg       : (fq_valid_m0  ? fq_grp   : lq_grp);
		assign w_reg   = sv_w_m0 ? srd[5:0] : (fq_valid_m0b ? fq_reg   : lq_reg);
		assign w_lanes = sv_w_m1 ? sl       : (fq_valid_m1  ? fq_lanes : lq_lanes);
		assign rq_push = sv_rq   ? s_rq     : (!fq_valid_m1b && lq_valid && lq_rq);
		wire unused_wb_post = &{1'b0, ksel_v, rr_ge_r, fi_valid, en_post_wb2[12], en_post_wb5[10:9], en_post_wb5[15], en_post_wb11[15:14], unused_co_wait};
	end else begin : g_comb_long
		(* max_fanout = 16 *) reg [LP_W-1:0] rr;
		wire port_free = !sv_arb && !(|fi_valid);

		reg lsel_free_v, lsel_free_hv;
		reg [LP_W-1:0] lsel_free, lsel_free_lo;
		reg lsel_busy_v, lsel_busy_hv;
		reg [LP_W-1:0] lsel_busy, lsel_busy_lo;
		integer k;
		always @(*) begin
			lsel_free_v = 1'b0;
			lsel_free_hv = 1'b0;
			lsel_free = {LP_W{1'b0}};
			lsel_free_lo = {LP_W{1'b0}};

			lsel_busy_v = 1'b0;
			lsel_busy_hv = 1'b0;
			lsel_busy = {LP_W{1'b0}};
			lsel_busy_lo = {LP_W{1'b0}};

			for (k = NL - 1; k >= 0; k = k - 1) begin
				if (l_valid[k]) begin
					lsel_free_v = 1'b1;
					lsel_free_lo = k[LP_W-1:0];
					if (k[LP_W-1:0] >= rr) begin
						lsel_free_hv = 1'b1;
						lsel_free = k[LP_W-1:0];
					end
				end
				if (l_valid[k] && !l_wr[k]) begin
					lsel_busy_v = 1'b1;
					lsel_busy_lo = k[LP_W-1:0];
					if (k[LP_W-1:0] >= rr) begin
						lsel_busy_hv = 1'b1;
						lsel_busy = k[LP_W-1:0];
					end
				end
			end
			if (!lsel_free_hv)
				lsel_free = lsel_free_lo;
			if (!lsel_busy_hv)
				lsel_busy = lsel_busy_lo;
		end

		wire lsel_v = port_free ? lsel_free_v : lsel_busy_v;
		wire [LP_W-1:0] lsel = port_free ? lsel_free : lsel_busy;

		reg [WARP_W-1:0] l_s_warp;
		reg [SBE_W:0] l_s_sbe;
		reg [2:0] l_s_cls;
		reg [NL-1:0] l_s_one;
		integer m;
		always @(*) begin
			l_s_warp = l_warp[WARP_W-1:0];
			l_s_sbe = l_sbe[SBE_W:0];
			l_s_cls = l_cls[2:0];
			for (m = 0; m < NL; m = m + 1) begin
				l_s_one[m] = lsel == m[LP_W-1:0];
				if (m > 0 && l_s_one[m]) begin
					l_s_warp = l_warp[m*WARP_W +: WARP_W];
					l_s_sbe = l_sbe[m*(SBE_W+1) +: SBE_W+1];
					l_s_cls = l_cls[m*3 +: 3];
				end
			end
		end
		assign l_ready = lsel_v ? l_s_one : {NL{1'b0}};

		reg [6:0] lrd_free;
		reg [WARP_W-1:0] l_s_warp_free;
		reg [GRP_W-1:0]  l_s_grp_free;
		reg [DW-1:0]     l_s_data_free;
		reg [NPHYS-1:0]  l_s_lanes_free;
		integer mf;
		always @(*) begin
			lrd_free = l_rd[6:0];
			l_s_warp_free = l_warp[WARP_W-1:0];
			l_s_grp_free = l_grp[GRP_W-1:0];
			l_s_data_free = l_data[DW-1:0];
			l_s_lanes_free = l_lanes[NPHYS-1:0];
			for (mf = 1; mf < NL; mf = mf + 1) begin
				if (lsel_free == mf[LP_W-1:0]) begin
					lrd_free = l_rd[mf*7 +: 7];
					l_s_warp_free = l_warp[mf*WARP_W +: WARP_W];
					l_s_grp_free = l_grp[mf*GRP_W +: GRP_W];
					l_s_data_free = l_data[mf*DW +: DW];
					l_s_lanes_free = l_lanes[mf*NPHYS +: NPHYS];
				end
			end
		end

		wire in_go = !sv && (|fi_valid);
		assign fi_ready = in_go ? (in_src ? 2'b10 : 2'b01) : 2'b00;

		wire fi_has = |fi_valid;
		wire lw_free = lsel_free_v && l_wr[lsel_free];
		wire s_rq = sv && !s_we_pre;
		wire l_rq_free = lw_free && (lrd_free == 7'd63);

		wire sv_ctl, sv_w0, sv_w1;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_svctl (.I0(sv), .O(sv_ctl));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_svw0  (.I0(sv), .O(sv_w0));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_svw1  (.I0(sv), .O(sv_w1));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign sv_ctl = sv;
		assign sv_w0 = sv;
		assign sv_w1 = sv;
`else
		assign sv_ctl = sv;
		assign sv_w0  = sv;
		assign sv_w1  = sv;
`endif
		wire non_s_we = fi_has ? 1'b1 : (lw_free && (lrd_free != 7'd63));
		assign w_en = s_we_012 || s_we_345 || (!sv_ctl && non_s_we);

		assign w_warp  = sv_w0  ? sw       : (fi_has ? fe[IW-1 -: WARP_W] : l_s_warp_free);
		assign w_grp   = sv_w0  ? sg       : (fi_has ? fe_grp[GRP_W-1:0]  : l_s_grp_free);
		assign w_reg   = sv_w0  ? srd[5:0] : (fi_has ? fe[42:37]          : lrd_free[5:0]);
		assign w_data  = sv ? sd           : (fi_has ? fe_data            : l_s_data_free);
		assign w_lanes = sv_w1  ? sl       : (fi_has ? fe_lanes           : l_s_lanes_free);
		assign rq_push = sv_ctl ? s_rq     : (!fi_has && l_rq_free);
		assign rq_data = sv_ctl ? sd       : l_s_data_free;

		wire [LP_W-1:0] lsel_p1;
		wire unused_co_lsel;
		am_add #(.W(LP_W)) u_add_lsel (
			.a(lsel),
			.b({{(LP_W-1){1'b0}}, 1'b1}),
			.ci(1'b0),
			.s(lsel_p1),
			.co(unused_co_lsel)
		);
		wire [LP_W-1:0] rr_l_next = ({{(32-LP_W){1'b0}}, lsel} == NL - 1) ? {LP_W{1'b0}} : lsel_p1;

		wire [2:0] wait_nl_p1;
		wire unused_co_waitl;
		am_add #(.W(3)) u_add_waitl (
			.a(wait_n),
			.b(3'd1),
			.ci(1'b0),
			.s(wait_nl_p1),
			.co(unused_co_waitl)
		);
		wire [2:0] wait_nl_next = (&wait_n) ? 3'd7 : wait_nl_p1;

		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				rr <= {LP_W{1'b0}};
				wait_n <= 3'd0;
			end else begin
				if (lsel_v)
					rr <= rr_l_next;
				if (|(l_valid & ~l_ready))
					wait_n <= wait_nl_next;
				else
					wait_n <= 3'd0;
			end
		end

		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				r_rel_valid <= 1'b0;
				r_rel_warp  <= {WARP_W{1'b0}};
				r_rel_sbe   <= {(SBE_W+1){1'b0}};
				r_rel_cls   <= 3'd0;
				r_wb_stall  <= 1'b0;
			end else begin
				r_rel_valid <= lsel_v && l_last[lsel];
				r_rel_warp  <= l_s_warp;
				r_rel_sbe   <= l_s_sbe;
				r_rel_cls   <= l_s_cls;
				r_wb_stall  <= wait_n > 3'd4 || (|fi_valid);
			end
		end
		wire unused_wb_comb = &{1'b0, unused_co_lsel, unused_co_waitl};
	end
	endgenerate

	assign rel_valid = r_rel_valid;
	assign rel_warp = r_rel_warp;
	assign rel_sbe = r_rel_sbe;
	assign rel_cls = r_rel_cls;
	assign wb_stall = r_wb_stall;

`ifndef SYNTHESIS
	/* Two short results in one cycle cannot happen (fixed latency, one issue). */
	reg s_any, s_two;
	integer si;
	always @(*) begin
		s_any = 1'b0;
		s_two = 1'b0;
		for (si = 0; si < NS; si = si + 1)
			if (s_valid[si]) begin
				s_two = s_two || s_any;
				s_any = 1'b1;
			end
	end
	/* verilator lint_off SYNCASYNCNET */
	always @(posedge clk)
		if (rst_n && s_two)
			$display("ERROR atg_su_wb: two short results in one cycle (%b)", s_valid);
	/* verilator lint_on SYNCASYNCNET */
`endif

	wire unused_ok = &{1'b0, fe_grp, (G != 0),
		s_valid_sd[5], s_valid_mux, s_valid_sel,
		s_valid_rd[5:4], s_valid_wg[5:4], s_valid_we, s_valid_la, s_valid_lb, s_valid_sv, s_valid_sa,
		v_01_q0, v_01_q1, v_01_q2, v_01_q3, v_01_c,
		v_23_q0, v_23_q1, v_23_q2, v_23_q3, v_23_c,
		en_post_wb7, en_post_wb8, en_post_wb9, en_post_wb10, en_post_wb11,
		en_post_wb12, en_post_wb13, en_post_wb14, en_post_wb15, en_post_wb16,
		en_post_wb17, en_post_wb18, en_post_wb19, en_post_wb20, en_post_wb21, en_post_wb22, en_post_wb23,
		sd_01_bus, sd_23_bus, sd_45_bus, srd[6], fi_valid_rep,
		sv_arb_fq, sv_arb_lq, in_src_w0, in_src_w1, in_src_w2, in_src_w3,
		fe_warp_c0, fe_reg_c0, fe_lanes_c1, fe_grp_c0, fe_lane_c0, fe_lane_c1};
endmodule

`default_nettype wire
