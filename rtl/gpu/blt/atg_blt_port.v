/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_port: the AMB port of the blitter's 2D engine (atg_blt_2d): the
 * request register, the outstanding reads and writes, the three line
 * buffers that the read responses fill (by tag: 0 and 1 the source lines,
 * 2 the destination line), and the error flag.
 *
 * issue (taken only while free, i.e. no request is held) loads the
 * request; it is held on req_* until the MC takes it.  rd_idle and wr_idle
 * are 1 when no read, no write is outstanding (the request register
 * included only once taken).  An error response sets fail until clr (the
 * kick).  The tag is {5'd0, write, slot}.  See spec/gpu/blt/atg_blt_port.md.
 */

`timescale 1ns / 1ps
`default_nettype none

`ifdef SYNTH_KINTEX7
(* keep_hierarchy = "yes" *)
`elsif SYNTH_KINTEX_ULTRASCALE
(* keep_hierarchy = "yes" *)
`endif
module atg_blt_port #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5	/* log2(LINE_BYTES) */
) (
	input wire clk,
	input wire rst_n,
	input wire clr,
	/* The engine's request */
	input wire issue,
	input wire i_write,
	input wire [ADDR_W-LINE_SHIFT-1:0] i_line,
	input wire [1:0] i_slot,
	input wire [LINE_BYTES-1:0] i_be,
	input wire [LINE_BYTES*8-1:0] i_wdata,
	output reg free,
	(* dont_touch = "true", equivalent_register_removal = "no" *) output reg free_leg,
	(* dont_touch = "true", equivalent_register_removal = "no" *) output reg free_st,
	(* dont_touch = "true", equivalent_register_removal = "no" *) output reg free_fsm,
	output wire rd_idle,
	output wire wr_idle,
`ifdef SYNTH_KINTEX7
	(* max_fanout = 16 *) output reg fail,
`elsif SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *) output reg fail,
`else
	output reg fail,
`endif
	output reg [LINE_BYTES*8-1:0] buf0,
	output reg [LINE_BYTES*8-1:0] buf1,
	output reg [LINE_BYTES*8-1:0] bufd,
	/* The AMB port */
	output reg req_valid,
	input wire req_ready,
	output reg req_write,
	output reg [ADDR_W-LINE_SHIFT-1:0] req_line,
	(* extract_reset = "no" *) output reg [LINE_BYTES-1:0] req_be,
	output reg [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_inhibit,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	(* max_fanout = 16 *) reg [1:0] slot;
	(* max_fanout = 16 *) reg [3:0] wr_out;
	(* max_fanout = 16 *) reg [1:0] rd_out;
	(* max_fanout = 16 *) reg rd_idle_q, wr_idle_q;
	(* max_fanout = 16 *) wire q_fire = req_valid && req_ready;
	(* keep = "true" *) wire rsp_rd = rsp_valid && !rsp_inhibit && !rsp_write;
	(* keep = "true" *) wire rsp_wr = rsp_valid && !rsp_inhibit && rsp_write;
`ifdef SYNTH_KINTEX7
	(* max_fanout = 16 *) wire can_issue_ctrl = issue;
	(* max_fanout = 16 *) wire can_issue_lo   = issue;
	(* max_fanout = 16 *) wire can_issue_hi   = issue;
`elsif SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *) wire can_issue_ctrl = issue;
	(* max_fanout = 16 *) wire can_issue_lo   = issue;
	(* max_fanout = 16 *) wire can_issue_hi   = issue;
`elsif SYNTH_ASIC
	(* keep = "true", dont_touch = "true" *) reg free_i_ctl0, free_i_ctl1, free_i_ctl2, free_i_ctl3, free_i_lo, free_i_hi;
	wire can_issue_ctrl  = issue && free_i_ctl0;
	wire can_issue_ctrl1 = issue && free_i_ctl1;
	wire can_issue_ctrl2 = issue && free_i_ctl2;
	wire can_issue_ctrl3 = issue && free_i_ctl3;
	wire can_issue_lo    = issue && free_i_lo;
	wire can_issue_hi    = issue && free_i_hi;
`else
	wire can_issue_ctrl = issue && free;
	wire can_issue_lo = issue && free;
	wire can_issue_hi = issue && free;
`endif

	assign rd_idle = rd_idle_q;
	assign wr_idle = wr_idle_q;
	assign req_tag = {5'd0, req_write, slot};

	/* The writes and the reads outstanding: parallel +1/-1 avoids serial add->sub (cuts ~19->10 cmos3). */
	wire [3:0] wr_p1, wr_m1, wr_next;
	wire [1:0] rd_p1, rd_m1, rd_next;
	wire [3:0] out_co_unused;
	wire wr_inc = q_fire && req_write;
	wire wr_dec = rsp_wr;
	wire rd_inc = q_fire && !req_write;
	wire rd_dec = rsp_rd;

	am_add #(.W(4)) a_wr (.a(wr_out), .b(4'd0), .ci(1'b1), .s(wr_p1), .co(out_co_unused[0]));
	am_sub #(.W(4)) s_wr (.a(wr_out), .b(4'd0), .bi(1'b1), .d(wr_m1), .bo(out_co_unused[1]));
	assign wr_next = (wr_inc == wr_dec) ? wr_out : (wr_inc ? wr_p1 : wr_m1);

	am_add #(.W(2)) a_rd (.a(rd_out), .b(2'd0), .ci(1'b1), .s(rd_p1), .co(out_co_unused[2]));
	am_sub #(.W(2)) s_rd (.a(rd_out), .b(2'd0), .bi(1'b1), .d(rd_m1), .bo(out_co_unused[3]));
	assign rd_next = (rd_inc == rd_dec) ? rd_out : (rd_inc ? rd_p1 : rd_m1);

	wire wr_out_is0 = (wr_out == 4'd0);
	wire wr_out_is1 = (wr_out == 4'd1);
	wire wr_idle_next = wr_inc ? 1'b0 : (wr_dec ? (wr_out_is1 || wr_out_is0) : wr_out_is0);
	wire rd_out_is0 = (rd_out == 2'd0);
	wire rd_out_is1 = (rd_out == 2'd1);
	wire rd_idle_next = rd_inc ? 1'b0 : (rd_dec ? (rd_out_is1 || rd_out_is0) : rd_out_is0);

`ifdef SYNTH_KINTEX7
	localparam NUM_SLICES = (LINE_BYTES * 8) / 16;

	(* keep = "true", dont_touch = "true" *) wire ce_b0_root_lo, ce_b0_root_hi, ce_b1_root_lo, ce_b1_root_hi, ce_bd_root_lo, ce_bd_root_hi;
	LUT5 #(.INIT(32'h00000002)) u_root_b0_lo (.I0(rsp_valid), .I1(rsp_write), .I2(rsp_tag[0]), .I3(rsp_tag[1]), .I4(rsp_inhibit), .O(ce_b0_root_lo));
	LUT5 #(.INIT(32'h00000002)) u_root_b0_hi (.I0(rsp_valid), .I1(rsp_write), .I2(rsp_tag[0]), .I3(rsp_tag[1]), .I4(rsp_inhibit), .O(ce_b0_root_hi));
	LUT5 #(.INIT(32'h00000020)) u_root_b1_lo (.I0(rsp_valid), .I1(rsp_write), .I2(rsp_tag[0]), .I3(rsp_tag[1]), .I4(rsp_inhibit), .O(ce_b1_root_lo));
	LUT5 #(.INIT(32'h00000020)) u_root_b1_hi (.I0(rsp_valid), .I1(rsp_write), .I2(rsp_tag[0]), .I3(rsp_tag[1]), .I4(rsp_inhibit), .O(ce_b1_root_hi));
	LUT5 #(.INIT(32'h00002200)) u_root_bd_lo (.I0(rsp_valid), .I1(rsp_write), .I2(rsp_tag[0]), .I3(rsp_tag[1]), .I4(rsp_inhibit), .O(ce_bd_root_lo));
	LUT5 #(.INIT(32'h00002200)) u_root_bd_hi (.I0(rsp_valid), .I1(rsp_write), .I2(rsp_tag[0]), .I3(rsp_tag[1]), .I4(rsp_inhibit), .O(ce_bd_root_hi));

	(* keep = "true", dont_touch = "true" *) wire iss_lo_root, iss_hi_root;
	LUT1 #(.INIT(2'b10)) u_iss_lo (.I0(i_write), .O(iss_lo_root));
	LUT1 #(.INIT(2'b10)) u_iss_hi (.I0(i_write), .O(iss_hi_root));

	genvar si;
	generate
		for (si = 0; si < NUM_SLICES; si = si + 1) begin : g_buf_slice
			(* keep = "true", dont_touch = "true" *) wire ce_b0;
			(* keep = "true", dont_touch = "true" *) wire ce_b1;
			(* keep = "true", dont_touch = "true" *) wire ce_bd;
			(* keep = "true", dont_touch = "true" *) wire ce_iss;

			LUT1 #(.INIT(2'b10)) u_buf_b0 (.I0((si < (NUM_SLICES / 2)) ? ce_b0_root_lo : ce_b0_root_hi), .O(ce_b0));
			LUT1 #(.INIT(2'b10)) u_buf_b1 (.I0((si < (NUM_SLICES / 2)) ? ce_b1_root_lo : ce_b1_root_hi), .O(ce_b1));
			LUT1 #(.INIT(2'b10)) u_buf_bd (.I0((si < (NUM_SLICES / 2)) ? ce_bd_root_lo : ce_bd_root_hi), .O(ce_bd));
			LUT1 #(.INIT(2'b10)) u_buf_iss (.I0(si < 8 ? iss_lo_root : iss_hi_root), .O(ce_iss));

			always @(posedge clk) begin
				if (ce_b0)
					buf0[si*16 +: 16] <= rsp_rdata[si*16 +: 16];
				if (ce_b1)
					buf1[si*16 +: 16] <= rsp_rdata[si*16 +: 16];
				if (ce_bd)
					bufd[si*16 +: 16] <= rsp_rdata[si*16 +: 16];
				if (ce_iss)
					req_wdata[si*16 +: 16] <= i_wdata[si*16 +: 16];
			end
		end
	endgenerate

	(* max_fanout = 16 *) wire can_issue_be0 = issue;
	(* max_fanout = 16 *) wire can_issue_be1 = issue;

	always @(posedge clk) begin
		if (can_issue_be0)
			req_be[LINE_BYTES/2-1:0] <= i_be[LINE_BYTES/2-1:0];
		if (can_issue_be1)
			req_be[LINE_BYTES-1:LINE_BYTES/2] <= i_be[LINE_BYTES-1:LINE_BYTES/2];
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	localparam NUM_SLICES = (LINE_BYTES * 8) / 16;

	(* keep = "true", dont_touch = "true" *) wire ce_b0_root, ce_b1_root, ce_bd_root;
	LUT5 #(.INIT(32'h00000002)) u_root_b0 (.I0(rsp_valid), .I1(rsp_write), .I2(rsp_tag[0]), .I3(rsp_tag[1]), .I4(rsp_inhibit), .O(ce_b0_root));
	LUT5 #(.INIT(32'h00000020)) u_root_b1 (.I0(rsp_valid), .I1(rsp_write), .I2(rsp_tag[0]), .I3(rsp_tag[1]), .I4(rsp_inhibit), .O(ce_b1_root));
	LUT5 #(.INIT(32'h00002200)) u_root_bd (.I0(rsp_valid), .I1(rsp_write), .I2(rsp_tag[0]), .I3(rsp_tag[1]), .I4(rsp_inhibit), .O(ce_bd_root));

	(* keep = "true", dont_touch = "true" *) wire iss_lo_root, iss_hi_root;
	assign iss_lo_root = i_write;
	assign iss_hi_root = i_write;

	genvar si;
	generate
		for (si = 0; si < NUM_SLICES; si = si + 1) begin : g_buf_slice
			(* keep = "true", dont_touch = "true" *) wire ce_b0;
			(* keep = "true", dont_touch = "true" *) wire ce_b1;
			(* keep = "true", dont_touch = "true" *) wire ce_bd;
			(* keep = "true", dont_touch = "true" *) wire ce_iss;

			assign ce_b0 = ce_b0_root;
			assign ce_b1 = ce_b1_root;
			assign ce_bd = ce_bd_root;
			assign ce_iss = si < 8 ? iss_lo_root : iss_hi_root;

			always @(posedge clk) begin
				if (ce_b0)
					buf0[si*16 +: 16] <= rsp_rdata[si*16 +: 16];
				if (ce_b1)
					buf1[si*16 +: 16] <= rsp_rdata[si*16 +: 16];
				if (ce_bd)
					bufd[si*16 +: 16] <= rsp_rdata[si*16 +: 16];
				if (ce_iss)
					req_wdata[si*16 +: 16] <= i_wdata[si*16 +: 16];
			end
		end
	endgenerate

	(* max_fanout = 16 *) wire can_issue_be0 = issue;
	(* max_fanout = 16 *) wire can_issue_be1 = issue;

	always @(posedge clk) begin
		if (can_issue_be0)
			req_be[LINE_BYTES/2-1:0] <= i_be[LINE_BYTES/2-1:0];
		if (can_issue_be1)
			req_be[LINE_BYTES-1:LINE_BYTES/2] <= i_be[LINE_BYTES-1:LINE_BYTES/2];
	end
`endif

`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`elsif SYNTH_ASIC
	localparam integer WD_SL_BITS = 16;
	localparam integer NUM_WD_SL  = (LINE_BYTES * 8) / WD_SL_BITS;
	localparam integer NUM_WD_GRP = (NUM_WD_SL + 3) / 4;
	localparam integer NUM_BE_SL  = LINE_BYTES / 8;
	localparam integer BUF_SL_BITS = 16;
	localparam integer NUM_BUF_SL  = (LINE_BYTES * 8) / BUF_SL_BITS;
	localparam integer NUM_BUF_GRP = (NUM_BUF_SL + 3) / 4;

	(* keep = "true", dont_touch = "true" *) reg [NUM_WD_GRP-1:0]  free_wd_g;
	(* keep = "true", dont_touch = "true" *) reg [NUM_WD_SL-1:0]   free_wd_sl;
	(* keep = "true", dont_touch = "true" *) reg [NUM_WD_GRP-1:0]  req_valid_wd_g;
	(* keep = "true", dont_touch = "true" *) reg [NUM_BE_SL-1:0]   free_be_sl;
	(* keep = "true", dont_touch = "true" *) reg [1:0]             rd_out_a, rd_out_b;
	(* keep = "true", dont_touch = "true" *) reg [NUM_BUF_GRP-1:0] rd_act_g;
	(* keep = "true", dont_touch = "true" *) reg [NUM_BUF_SL-1:0]  rd_act_sl;
	(* keep = "true", dont_touch = "true" *) reg [1:0]             req_valid_be;
	(* keep = "true", dont_touch = "true" *) reg                   req_valid_ctl0, req_valid_ctl1, req_valid_ctl2;
`else
	(* keep = "true" *) reg [7:0] free_wd_rep;
	(* keep = "true" *) reg [1:0] free_be_rep;
	localparam WD_SLICE_BITS = (LINE_BYTES * 8) / 8;
`endif

	always @(posedge clk) begin
		if (can_issue_lo)
			req_line[15:0] <= i_line[15:0];
		if (can_issue_hi)
			req_line[LA_W-1:16] <= i_line[LA_W-1:16];
		if (can_issue_ctrl) begin
			slot <= i_slot;
		end
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`elsif SYNTH_ASIC
`else
		if (issue && free_be_rep[0])
			req_be[LINE_BYTES/2-1:0] <= i_be[LINE_BYTES/2-1:0];
		if (issue && free_be_rep[1])
			req_be[LINE_BYTES-1:LINE_BYTES/2] <= i_be[LINE_BYTES-1:LINE_BYTES/2];
		if (rsp_rd) begin
			case (rsp_tag[1:0])
			2'd0: buf0 <= rsp_rdata;
			2'd1: buf1 <= rsp_rdata;
			default: bufd <= rsp_rdata;
			endcase
		end
`endif
	end

`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`elsif SYNTH_ASIC
	wire [NUM_WD_GRP-1:0] iss_wd_g;
	wire [NUM_WD_GRP-1:0] q_fire_wd_g;
	wire [1:0]            q_fire_be_g;
	wire                  q_fire_ctl0 = req_valid_ctl0 && req_ready;
	wire                  q_fire_ctl1 = req_valid_ctl1 && req_ready;
	wire                  q_fire_ctl2 = req_valid_ctl2 && req_ready;
	genvar gw_g, gw_sl, gb_sl, gbf_g, gbf_sl;
	generate
		for (gw_g = 0; gw_g < NUM_WD_GRP; gw_g = gw_g + 1) begin : g_wd_grp
			assign iss_wd_g[gw_g]    = issue && free_wd_g[gw_g];
			assign q_fire_wd_g[gw_g] = req_valid_wd_g[gw_g] && req_ready;
		end
		for (gw_sl = 0; gw_sl < NUM_WD_SL; gw_sl = gw_sl + 1) begin : g_wd_slice
			localparam integer WG = gw_sl / 4;
			wire we_wd = iss_wd_g[WG] && free_wd_sl[gw_sl];
			always @(posedge clk) begin
				if (we_wd)
					req_wdata[gw_sl*WD_SL_BITS +: WD_SL_BITS] <= i_wdata[gw_sl*WD_SL_BITS +: WD_SL_BITS];
			end
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					free_wd_sl[gw_sl] <= 1'b1;
				end else begin
					if (q_fire_wd_g[WG])
						free_wd_sl[gw_sl] <= 1'b1;
					if (iss_wd_g[WG])
						free_wd_sl[gw_sl] <= 1'b0;
				end
			end
		end
		for (gb_sl = 0; gb_sl < 2; gb_sl = gb_sl + 1) begin : g_be_q
			assign q_fire_be_g[gb_sl] = req_valid_be[gb_sl] && req_ready;
		end
		for (gb_sl = 0; gb_sl < NUM_BE_SL; gb_sl = gb_sl + 1) begin : g_be_slice
			localparam integer BG = (gb_sl * 2) / NUM_BE_SL;
			wire we_be = issue && free_be_sl[gb_sl];
			always @(posedge clk) begin
				if (we_be)
					req_be[gb_sl*8 +: 8] <= i_be[gb_sl*8 +: 8];
			end
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					free_be_sl[gb_sl] <= 1'b1;
				end else begin
					if (q_fire_be_g[BG])
						free_be_sl[gb_sl] <= 1'b1;
					if (can_issue_ctrl2)
						free_be_sl[gb_sl] <= 1'b0;
				end
			end
		end

		wire [NUM_BUF_GRP-1:0] grp_rd_w, grp_rd_b0, grp_rd_b1, grp_rd_bd;
		for (gbf_g = 0; gbf_g < NUM_BUF_GRP; gbf_g = gbf_g + 1) begin : g_buf_grp
			assign grp_rd_w[gbf_g]  = rsp_valid && !rsp_inhibit && !rsp_write && rd_act_g[gbf_g];
			assign grp_rd_b0[gbf_g] = grp_rd_w[gbf_g] && !rsp_tag[1] && !rsp_tag[0];
			assign grp_rd_b1[gbf_g] = grp_rd_w[gbf_g] && !rsp_tag[1] &&  rsp_tag[0];
			assign grp_rd_bd[gbf_g] = grp_rd_w[gbf_g] &&  rsp_tag[1];
		end
		for (gbf_sl = 0; gbf_sl < NUM_BUF_SL; gbf_sl = gbf_sl + 1) begin : g_buf_slice
			localparam integer BG = gbf_sl / 4;
			wire ce_b0 = grp_rd_b0[BG] && rd_act_sl[gbf_sl];
			wire ce_b1 = grp_rd_b1[BG] && rd_act_sl[gbf_sl];
			wire ce_bd = grp_rd_bd[BG] && rd_act_sl[gbf_sl];
			always @(posedge clk) begin
				if (ce_b0) buf0[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS] <= rsp_rdata[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS];
				if (ce_b1) buf1[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS] <= rsp_rdata[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS];
				if (ce_bd) bufd[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS] <= rsp_rdata[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS];
			end
		end
	endgenerate

	wire [1:0] rd_p1_a, rd_m1_a, rd_next_a;
	wire [1:0] rd_p1_b, rd_m1_b, rd_next_b;
	wire [3:0] rd_rep_co_unused;
	am_add #(.W(2)) a_rd_a (.a(rd_out_a), .b(2'd0), .ci(1'b1), .s(rd_p1_a), .co(rd_rep_co_unused[0]));
	am_sub #(.W(2)) s_rd_a (.a(rd_out_a), .b(2'd0), .bi(1'b1), .d(rd_m1_a), .bo(rd_rep_co_unused[1]));
	assign rd_next_a = (rd_inc == rd_dec) ? rd_out_a : (rd_inc ? rd_p1_a : rd_m1_a);
	am_add #(.W(2)) a_rd_b (.a(rd_out_b), .b(2'd0), .ci(1'b1), .s(rd_p1_b), .co(rd_rep_co_unused[2]));
	am_sub #(.W(2)) s_rd_b (.a(rd_out_b), .b(2'd0), .bi(1'b1), .d(rd_m1_b), .bo(rd_rep_co_unused[3]));
	assign rd_next_b = (rd_inc == rd_dec) ? rd_out_b : (rd_inc ? rd_p1_b : rd_m1_b);
	wire rd_act_next_a = (rd_next_a != 2'd0);
	wire rd_act_next_b = (rd_next_b != 2'd0);
`else
	genvar gw_sl;
	generate
		for (gw_sl = 0; gw_sl < 8; gw_sl = gw_sl + 1) begin : g_wd_slice
			wire we_wd = issue && free_wd_rep[gw_sl];
			always @(posedge clk) begin
				if (we_wd)
					req_wdata[gw_sl*WD_SLICE_BITS +: WD_SLICE_BITS] <= i_wdata[gw_sl*WD_SLICE_BITS +: WD_SLICE_BITS];
			end
		end
	endgenerate
`endif

`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) wire q_fire_free, iss_free, q_fire_rep, iss_rep;
	assign q_fire_free = q_fire;
	assign iss_free    = can_issue_ctrl;
	assign q_fire_rep  = q_fire;
	assign iss_rep     = can_issue_ctrl;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			free     <= 1'b1;
			free_leg <= 1'b1;
			free_st  <= 1'b1;
			free_fsm <= 1'b1;
		end else begin
			if (q_fire_free)
				free <= 1'b1;
			if (iss_free)
				free <= 1'b0;
			if (q_fire_rep) begin
				free_leg <= 1'b1;
				free_st  <= 1'b1;
				free_fsm <= 1'b1;
			end
			if (iss_rep) begin
				free_leg <= 1'b0;
				free_st  <= 1'b0;
				free_fsm <= 1'b0;
			end
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true" *) wire q_fire_free, iss_free, q_fire_rep, iss_rep;
	assign q_fire_free = q_fire;
	assign iss_free = can_issue_ctrl;
	assign q_fire_rep = q_fire;
	assign iss_rep = can_issue_ctrl;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			free     <= 1'b1;
			free_leg <= 1'b1;
			free_st  <= 1'b1;
			free_fsm <= 1'b1;
		end else begin
			if (q_fire_free)
				free <= 1'b1;
			if (iss_free)
				free <= 1'b0;
			if (q_fire_rep) begin
				free_leg <= 1'b1;
				free_st  <= 1'b1;
				free_fsm <= 1'b1;
			end
			if (iss_rep) begin
				free_leg <= 1'b0;
				free_st  <= 1'b0;
				free_fsm <= 1'b0;
			end
		end
	end
`endif

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			req_valid <= 1'b0;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`elsif SYNTH_ASIC
			free <= 1'b1;
			free_leg <= 1'b1;
			free_st <= 1'b1;
			free_fsm <= 1'b1;
			free_i_ctl0 <= 1'b1;
			free_i_ctl1 <= 1'b1;
			free_i_ctl2 <= 1'b1;
			free_i_ctl3 <= 1'b1;
			free_i_lo <= 1'b1;
			free_i_hi <= 1'b1;
			free_wd_g <= {NUM_WD_GRP{1'b1}};
			req_valid_wd_g <= {NUM_WD_GRP{1'b0}};
			req_valid_be <= 2'b00;
			req_valid_ctl0 <= 1'b0;
			req_valid_ctl1 <= 1'b0;
			req_valid_ctl2 <= 1'b0;
			rd_out_a <= 2'd0;
			rd_out_b <= 2'd0;
			rd_act_g <= {NUM_BUF_GRP{1'b0}};
			rd_act_sl <= {NUM_BUF_SL{1'b0}};
`else
			free <= 1'b1;
			free_leg <= 1'b1;
			free_st <= 1'b1;
			free_fsm <= 1'b1;
			free_wd_rep <= 8'hFF;
			free_be_rep <= 2'b11;
`endif
			req_write <= 1'b0;
			wr_out <= 4'd0;
			rd_out <= 2'd0;
			wr_idle_q <= 1'b1;
			rd_idle_q <= 1'b1;
			fail <= 1'b0;
		end else begin
			wr_out <= wr_next;
			rd_out <= rd_next;
			wr_idle_q <= wr_idle_next;
			rd_idle_q <= rd_idle_next;
`ifdef SYNTH_ASIC
			rd_out_a <= rd_next_a;
			rd_out_b <= rd_next_b;
			rd_act_g <= {NUM_BUF_GRP{rd_act_next_a}};
			rd_act_sl[NUM_BUF_SL/2-1:0] <= {(NUM_BUF_SL/2){rd_act_next_a}};
			rd_act_sl[NUM_BUF_SL-1:NUM_BUF_SL/2] <= {(NUM_BUF_SL - NUM_BUF_SL/2){rd_act_next_b}};
`endif
			if (clr)
				fail <= 1'b0;
			else if (rsp_valid && !rsp_inhibit && rsp_error)
				fail <= 1'b1;
			if (q_fire) begin
				req_valid <= 1'b0;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`elsif SYNTH_ASIC
`else
				free <= 1'b1;
				free_leg <= 1'b1;
				free_st <= 1'b1;
				free_fsm <= 1'b1;
				free_wd_rep <= 8'hFF;
				free_be_rep <= 2'b11;
`endif
			end
`ifdef SYNTH_ASIC
			if (q_fire_ctl0) begin
				free <= 1'b1;
				free_leg <= 1'b1;
				free_st <= 1'b1;
				free_fsm <= 1'b1;
				req_valid_ctl0 <= 1'b0;
				req_valid_ctl1 <= 1'b0;
				req_valid_ctl2 <= 1'b0;
			end
			if (q_fire_ctl1) begin
				free_i_ctl0 <= 1'b1;
				free_i_ctl1 <= 1'b1;
				free_i_ctl2 <= 1'b1;
				free_i_ctl3 <= 1'b1;
				free_i_lo <= 1'b1;
				free_i_hi <= 1'b1;
			end
			if (q_fire_ctl2) begin
				free_wd_g <= {NUM_WD_GRP{1'b1}};
				req_valid_wd_g <= {NUM_WD_GRP{1'b0}};
				req_valid_be <= 2'b00;
			end
`endif
			if (can_issue_ctrl) begin
				req_valid <= 1'b1;
				req_write <= i_write;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`elsif SYNTH_ASIC
				free <= 1'b0;
				free_leg <= 1'b0;
				free_st <= 1'b0;
				free_fsm <= 1'b0;
				req_valid_ctl0 <= 1'b1;
				req_valid_ctl1 <= 1'b1;
				req_valid_ctl2 <= 1'b1;
`else
				free <= 1'b0;
				free_leg <= 1'b0;
				free_st <= 1'b0;
				free_fsm <= 1'b0;
				free_wd_rep <= 8'd0;
				free_be_rep <= 2'b00;
`endif
			end
`ifdef SYNTH_ASIC
			if (can_issue_ctrl1) begin
				free_i_ctl0 <= 1'b0;
				free_i_ctl1 <= 1'b0;
				free_i_ctl2 <= 1'b0;
				free_i_ctl3 <= 1'b0;
				free_i_lo <= 1'b0;
				free_i_hi <= 1'b0;
			end
			if (can_issue_ctrl3) begin
				free_wd_g <= {NUM_WD_GRP{1'b0}};
				req_valid_wd_g <= {NUM_WD_GRP{1'b1}};
			end
			if (can_issue_ctrl2) begin
				req_valid_be <= 2'b11;
			end
`endif
		end
	end

`ifdef SYNTH_ASIC
	wire unused_ok = &{1'b0, rsp_tag[7:2], out_co_unused, rd_rep_co_unused};
`else
	wire unused_ok = &{1'b0, rsp_tag[7:2], out_co_unused};
`endif
endmodule

`default_nettype wire
