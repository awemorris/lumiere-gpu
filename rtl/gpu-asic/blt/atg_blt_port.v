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

(* keep_hierarchy = "yes" *)
module atg_blt_inv (
	input wire a,
	output wire y
);
	assign y = ~a;
endmodule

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
	output reg fail,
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
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] rst_s0_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [19:0] rst_s1_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_s0_q <= 5'd0;
		else
			rst_s0_q <= 5'h1F;
	end
	genvar gr_p;
	generate
		for (gr_p = 0; gr_p < 20; gr_p = gr_p + 1) begin : g_rst_s1
			wire rst_s0_w = rst_s0_q[gr_p / 4];
			always @(posedge clk or negedge rst_s0_w) begin
				if (!rst_s0_w)
					rst_s1_q[gr_p] <= 1'b0;
				else
					rst_s1_q[gr_p] <= 1'b1;
			end
		end
	endgenerate

	wire issue_n0, issue_n1, issue_n2, issue_n3, issue_n4;
	atg_blt_inv u_iss_inv0 (.a(issue), .y(issue_n0));
	atg_blt_inv u_iss_inv1 (.a(issue), .y(issue_n1));
	atg_blt_inv u_iss_inv2 (.a(issue), .y(issue_n2));
	atg_blt_inv u_iss_inv3 (.a(issue), .y(issue_n3));
	atg_blt_inv u_iss_inv4 (.a(issue), .y(issue_n4));

	(* max_fanout = 16 *) reg [1:0] slot;
	(* max_fanout = 16 *) reg [3:0] wr_out;
	(* max_fanout = 16 *) reg [1:0] rd_out;
	(* max_fanout = 16 *) reg rd_idle_q, wr_idle_q;
	(* max_fanout = 16 *) wire q_fire = req_valid && req_ready;
	(* keep = "true" *) wire rsp_rd = rsp_valid && !rsp_inhibit && !rsp_write;
	(* keep = "true" *) wire rsp_wr = rsp_valid && !rsp_inhibit && rsp_write;
	(* keep = "true", dont_touch = "true" *) reg free_i_ctl0, free_i_ctl1, free_i_ctl2, free_i_ctl3, free_i_ctl4, free_i_ctl5, free_i_ctl6, free_i_ctl7, free_i_ctl8, free_i_ctl9;
	(* keep = "true", dont_touch = "true" *) reg free_i_lo0, free_i_lo1, free_i_lo2, free_i_hi0, free_i_hi1;
	wire can_issue_ctrl  = !issue_n2 && free_i_ctl0;
	wire can_issue_ctrl1 = !issue_n2 && free_i_ctl1;
	wire can_issue_ctrl2 = !issue_n2 && free_i_ctl2;
	wire can_issue_ctrl3 = !issue_n2 && free_i_ctl3;
	wire can_issue_ctrl4 = !issue_n2 && free_i_ctl4;
	wire can_issue_ctrl5 = !issue_n2 && free_i_ctl5;
	wire can_issue_ctrl6 = !issue_n2 && free_i_ctl6;
	wire can_issue_ctrl7 = !issue_n2 && free_i_ctl7;
	wire can_issue_ctrl8 = !issue_n3 && free_i_ctl8;
	wire can_issue_ctrl9 = !issue_n3 && free_i_ctl9;
	wire can_issue_lo0   = !issue_n3 && free_i_lo0;
	wire can_issue_lo1   = !issue_n3 && free_i_lo1;
	wire can_issue_lo2   = !issue_n3 && free_i_lo2;
	wire can_issue_hi0   = !issue_n3 && free_i_hi0;
	wire can_issue_hi1   = !issue_n3 && free_i_hi1;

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


	localparam integer WD_SL_BITS = 8;
	localparam integer NUM_WD_SL  = (LINE_BYTES * 8) / WD_SL_BITS;
	localparam integer NUM_WD_GRP = (NUM_WD_SL + 1) / 2;
	localparam integer NUM_BE_SL  = LINE_BYTES / 8;
	localparam integer BUF_SL_BITS = 4;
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
	(* keep = "true", dont_touch = "true" *) reg                   req_valid_ctl0, req_valid_ctl1_n, req_valid_ctl2, req_valid_ctl3_n, req_valid_ctl4, req_valid_ctl5_n, req_valid_ctl6, req_valid_ctl7_n, req_valid_ctl8, req_valid_ctl9_n;

	always @(posedge clk) begin
		if (can_issue_lo0)
			req_line[5:0] <= i_line[5:0];
		if (can_issue_lo1)
			req_line[11:6] <= i_line[11:6];
		if (can_issue_lo2)
			req_line[17:12] <= i_line[17:12];
		if (can_issue_hi0)
			req_line[23:18] <= i_line[23:18];
		if (can_issue_hi1)
			req_line[LA_W-1:24] <= i_line[LA_W-1:24];
		if (can_issue_ctrl) begin
			slot <= i_slot;
		end
	end

	wire [NUM_WD_GRP-1:0] iss_wd_g;
	wire [NUM_WD_GRP-1:0] q_fire_wd_g;
	wire [1:0]            q_fire_be_g;
	wire req_ready_n0, req_ready_n1, req_ready_n2, req_ready_n3, req_ready_n4, req_ready_n5, req_ready_n6, req_ready_n7, req_ready_n8, req_ready_n9;
	atg_blt_inv u_rdy_inv0 (.a(req_ready), .y(req_ready_n0));
	atg_blt_inv u_rdy_inv1 (.a(req_ready), .y(req_ready_n1));
	atg_blt_inv u_rdy_inv2 (.a(req_ready), .y(req_ready_n2));
	atg_blt_inv u_rdy_inv3 (.a(req_ready), .y(req_ready_n3));
	atg_blt_inv u_rdy_inv4 (.a(req_ready), .y(req_ready_n4));
	atg_blt_inv u_rdy_inv5 (.a(req_ready), .y(req_ready_n5));
	atg_blt_inv u_rdy_inv6 (.a(req_ready), .y(req_ready_n6));
	atg_blt_inv u_rdy_inv7 (.a(req_ready), .y(req_ready_n7));
	atg_blt_inv u_rdy_inv8 (.a(req_ready), .y(req_ready_n8));
	atg_blt_inv u_rdy_inv9 (.a(req_ready), .y(req_ready_n9));

	wire                  q_fire_ctl0 =  req_valid_ctl0   && !req_ready_n2;
	wire                  q_fire_ctl1 = !req_valid_ctl1_n && !req_ready_n3;
	wire                  q_fire_ctl2 =  req_valid_ctl2   && !req_ready_n4;
	wire                  q_fire_ctl3 = !req_valid_ctl3_n && !req_ready_n5;
	wire                  q_fire_ctl4 =  req_valid_ctl4   && !req_ready_n6;
	wire                  q_fire_ctl5 = !req_valid_ctl5_n && !req_ready_n5;
	wire                  q_fire_ctl6 =  req_valid_ctl6   && !req_ready_n6;
	wire                  q_fire_ctl7 = !req_valid_ctl7_n && !req_ready_n7;
	wire                  q_fire_ctl8 =  req_valid_ctl8   && !req_ready_n8;
	wire                  q_fire_ctl9 = !req_valid_ctl9_n && !req_ready_n9;
	genvar gw_g, gw_sl, gb_sl, gbf_g, gbf_sl;
	generate
		for (gw_g = 0; gw_g < NUM_WD_GRP; gw_g = gw_g + 1) begin : g_wd_grp
			assign iss_wd_g[gw_g]    = (gw_g < NUM_WD_GRP / 2 ? !issue_n0 : !issue_n1) && free_wd_g[gw_g];
			assign q_fire_wd_g[gw_g] = req_valid_wd_g[gw_g] && (gw_g < NUM_WD_GRP / 2 ? !req_ready_n0 : !req_ready_n1);
		end
		for (gw_sl = 0; gw_sl < NUM_WD_SL; gw_sl = gw_sl + 1) begin : g_wd_slice
			localparam integer WG = gw_sl / 2;
			wire rst_wd_n = rst_s1_q[6 + (gw_sl / 8)];
			wire we_wd = iss_wd_g[WG] && ((gw_sl % 2 == 0) ? free_wd_sl[gw_sl] : !free_wd_sl[gw_sl]);
			always @(posedge clk) begin
				if (we_wd)
					req_wdata[gw_sl*WD_SL_BITS +: WD_SL_BITS] <= i_wdata[gw_sl*WD_SL_BITS +: WD_SL_BITS];
			end
			always @(posedge clk or negedge rst_wd_n) begin
				if (!rst_wd_n) begin
					free_wd_sl[gw_sl] <= (gw_sl % 2 == 0) ? 1'b1 : 1'b0;
				end else begin
					if (q_fire_wd_g[WG])
						free_wd_sl[gw_sl] <= (gw_sl % 2 == 0) ? 1'b1 : 1'b0;
					if (iss_wd_g[WG])
						free_wd_sl[gw_sl] <= (gw_sl % 2 == 0) ? 1'b0 : 1'b1;
				end
			end
		end
		for (gb_sl = 0; gb_sl < 2; gb_sl = gb_sl + 1) begin : g_be_q
			assign q_fire_be_g[gb_sl] = req_valid_be[gb_sl] && req_ready;
		end
		for (gb_sl = 0; gb_sl < NUM_BE_SL; gb_sl = gb_sl + 1) begin : g_be_slice
			localparam integer BG = (gb_sl * 2) / NUM_BE_SL;
			wire rst_be_n = rst_s1_q[0];
			wire we_be = !issue_n4 && ((gb_sl % 2 == 0) ? free_be_sl[gb_sl] : !free_be_sl[gb_sl]);
			always @(posedge clk) begin
				if (we_be)
					req_be[gb_sl*8 +: 8] <= i_be[gb_sl*8 +: 8];
			end
			always @(posedge clk or negedge rst_be_n) begin
				if (!rst_be_n) begin
					free_be_sl[gb_sl] <= (gb_sl % 2 == 0) ? 1'b1 : 1'b0;
				end else begin
					if (q_fire_be_g[BG])
						free_be_sl[gb_sl] <= (gb_sl % 2 == 0) ? 1'b1 : 1'b0;
					if (can_issue_ctrl2)
						free_be_sl[gb_sl] <= (gb_sl % 2 == 0) ? 1'b0 : 1'b1;
				end
			end
		end

		wire [NUM_BUF_GRP-1:0] grp_rd_w, grp_rd_b0, grp_rd_b1, grp_rd_bd;
		wire rsp_rd_n0, rsp_rd_n1, rsp_t0_n0, rsp_t0_n1, rsp_t0_n2, rsp_t1_n0, rsp_t1_n1, rsp_t1_n2;
		atg_blt_inv u_rsp_inv0 (.a(rsp_rd),     .y(rsp_rd_n0));
		atg_blt_inv u_rsp_inv1 (.a(rsp_rd),     .y(rsp_rd_n1));
		atg_blt_inv u_rt0_inv0 (.a(rsp_tag[0]), .y(rsp_t0_n0));
		atg_blt_inv u_rt0_inv1 (.a(rsp_tag[0]), .y(rsp_t0_n1));
		atg_blt_inv u_rt0_inv2 (.a(rsp_tag[0]), .y(rsp_t0_n2));
		atg_blt_inv u_rt1_inv0 (.a(rsp_tag[1]), .y(rsp_t1_n0));
		atg_blt_inv u_rt1_inv1 (.a(rsp_tag[1]), .y(rsp_t1_n1));
		atg_blt_inv u_rt1_inv2 (.a(rsp_tag[1]), .y(rsp_t1_n2));
		for (gbf_g = 0; gbf_g < NUM_BUF_GRP; gbf_g = gbf_g + 1) begin : g_buf_grp
			wire r_t0 = (gbf_g < 6) ? !rsp_t0_n0 : ((gbf_g < 12) ? !rsp_t0_n1 : !rsp_t0_n2);
			wire r_t1 = (gbf_g < 6) ? !rsp_t1_n0 : ((gbf_g < 12) ? !rsp_t1_n1 : !rsp_t1_n2);
			assign grp_rd_w[gbf_g]  = (gbf_g < NUM_BUF_GRP / 2 ? !rsp_rd_n0 : !rsp_rd_n1) && rd_act_g[gbf_g];
			assign grp_rd_b0[gbf_g] = grp_rd_w[gbf_g] && !r_t1 && !r_t0;
			assign grp_rd_b1[gbf_g] = grp_rd_w[gbf_g] && !r_t1 &&  r_t0;
			assign grp_rd_bd[gbf_g] = grp_rd_w[gbf_g] &&  r_t1;
		end
		for (gbf_sl = 0; gbf_sl < NUM_BUF_SL; gbf_sl = gbf_sl + 1) begin : g_buf_slice
			localparam integer BG = gbf_sl / 4;
			wire sl_act = (gbf_sl % 2 == 0) ? rd_act_sl[gbf_sl] : !rd_act_sl[gbf_sl];
			wire ce_b0 = grp_rd_b0[BG] && sl_act;
			wire ce_b1 = grp_rd_b1[BG] && sl_act;
			wire ce_bd = grp_rd_bd[BG] && sl_act;
			always @(posedge clk) begin
				if (ce_b0) buf0[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS] <= rsp_rdata[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS];
				if (ce_b1) buf1[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS] <= rsp_rdata[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS];
				if (ce_bd) bufd[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS] <= rsp_rdata[gbf_sl*BUF_SL_BITS +: BUF_SL_BITS];
			end
		end
	endgenerate

	/* Direct next-active logic from rd_out_a/b (cuts 13->4 cmos3) */
	wire rd_act_next_a = rd_inc ? 1'b1 : (rd_dec ? rd_out_a[1] : (rd_out_a != 2'd0));
	wire rd_act_next_b = rd_inc ? 1'b1 : (rd_dec ? rd_out_b[1] : (rd_out_b != 2'd0));
	wire rd_act_a_n0, rd_act_a_n1, rd_act_a_n2, rd_act_a_n3, rd_act_a_n4;
	wire rd_act_b_n0, rd_act_b_n1, rd_act_b_n2, rd_act_b_n3, rd_act_b_n4;
	atg_blt_inv u_rda_inv0 (.a(rd_act_next_a), .y(rd_act_a_n0));
	atg_blt_inv u_rda_inv1 (.a(rd_act_next_a), .y(rd_act_a_n1));
	atg_blt_inv u_rda_inv2 (.a(rd_act_next_a), .y(rd_act_a_n2));
	atg_blt_inv u_rda_inv3 (.a(rd_act_next_a), .y(rd_act_a_n3));
	atg_blt_inv u_rda_inv4 (.a(rd_act_next_a), .y(rd_act_a_n4));
	atg_blt_inv u_rdb_inv0 (.a(rd_act_next_b), .y(rd_act_b_n0));
	atg_blt_inv u_rdb_inv1 (.a(rd_act_next_b), .y(rd_act_b_n1));
	atg_blt_inv u_rdb_inv2 (.a(rd_act_next_b), .y(rd_act_b_n2));
	atg_blt_inv u_rdb_inv3 (.a(rd_act_next_b), .y(rd_act_b_n3));
	atg_blt_inv u_rdb_inv4 (.a(rd_act_next_b), .y(rd_act_b_n4));

	wire rst_ctl0_n = rst_s1_q[1];
	wire rst_ctl1_n = rst_s1_q[2];
	wire rst_ctl2_n = rst_s1_q[3];
	wire rst_ctl3_n = rst_s1_q[4];
	wire rst_ctl4_n = rst_s1_q[5];
	wire rst_ctl5_n = rst_s1_q[10];
	wire rst_ctl6_n = rst_s1_q[11];
	wire rst_ctl7_n = rst_s1_q[12];
	wire rst_ctl8_n = rst_s1_q[13];

	wire rst_ctl9_n = rst_s1_q[14];
	wire rst_ctl10_n = rst_s1_q[15];
	wire rst_ctl11_n = rst_s1_q[16];
	wire rst_ctl12_n = rst_s1_q[17];
	wire rst_ctl13_n = rst_s1_q[18];

	always @(posedge clk or negedge rst_ctl0_n) begin
		if (!rst_ctl0_n) begin
			req_valid <= 1'b0;
			free <= 1'b1;
			free_leg <= 1'b1;
			free_st <= 1'b1;
			free_fsm <= 1'b1;
			req_write <= 1'b0;
			fail <= 1'b0;
		end else begin
			if (clr)
				fail <= 1'b0;
			else if (rsp_valid && !rsp_inhibit && rsp_error)
				fail <= 1'b1;
			if (q_fire)
				req_valid <= 1'b0;
			if (q_fire_ctl0) begin
				free <= 1'b1;
				free_leg <= 1'b1;
				free_st <= 1'b1;
				free_fsm <= 1'b1;
			end
			if (can_issue_ctrl) begin
				req_valid <= 1'b1;
				req_write <= i_write;
				free <= 1'b0;
				free_leg <= 1'b0;
				free_st <= 1'b0;
				free_fsm <= 1'b0;
			end
		end
	end

	always @(posedge clk or negedge rst_ctl9_n) begin
		if (!rst_ctl9_n) begin
			req_valid_ctl0   <= 1'b0;
			req_valid_ctl1_n <= 1'b1;
			req_valid_ctl2   <= 1'b0;
			req_valid_ctl3_n <= 1'b1;
			req_valid_ctl4   <= 1'b0;
		end else begin
			if (q_fire_ctl7) begin
				req_valid_ctl0   <= 1'b0;
				req_valid_ctl1_n <= 1'b1;
				req_valid_ctl2   <= 1'b0;
				req_valid_ctl3_n <= 1'b1;
				req_valid_ctl4   <= 1'b0;
			end
			if (can_issue_ctrl5) begin
				req_valid_ctl0   <= 1'b1;
				req_valid_ctl1_n <= 1'b0;
				req_valid_ctl2   <= 1'b1;
				req_valid_ctl3_n <= 1'b0;
				req_valid_ctl4   <= 1'b1;
			end
		end
	end

	always @(posedge clk or negedge rst_ctl7_n) begin
		if (!rst_ctl7_n) begin
			req_valid_ctl5_n <= 1'b1;
			req_valid_ctl6   <= 1'b0;
			req_valid_ctl7_n <= 1'b1;
			req_valid_ctl8   <= 1'b0;
			req_valid_ctl9_n <= 1'b1;
		end else begin
			if (q_fire_ctl8) begin
				req_valid_ctl5_n <= 1'b1;
				req_valid_ctl6   <= 1'b0;
				req_valid_ctl7_n <= 1'b1;
				req_valid_ctl8   <= 1'b0;
				req_valid_ctl9_n <= 1'b1;
			end
			if (can_issue_ctrl9) begin
				req_valid_ctl5_n <= 1'b0;
				req_valid_ctl6   <= 1'b1;
				req_valid_ctl7_n <= 1'b0;
				req_valid_ctl8   <= 1'b1;
				req_valid_ctl9_n <= 1'b0;
			end
		end
	end

	always @(posedge clk or negedge rst_ctl1_n) begin
		if (!rst_ctl1_n) begin
			free_i_ctl0 <= 1'b1;
			free_i_ctl1 <= 1'b1;
			free_i_ctl2 <= 1'b1;
			free_i_ctl3 <= 1'b1;
			free_i_ctl4 <= 1'b1;
			free_i_ctl5 <= 1'b1;
		end else begin
			if (q_fire_ctl1) begin
				free_i_ctl0 <= 1'b1;
				free_i_ctl1 <= 1'b1;
				free_i_ctl2 <= 1'b1;
				free_i_ctl3 <= 1'b1;
				free_i_ctl4 <= 1'b1;
				free_i_ctl5 <= 1'b1;
			end
			if (can_issue_ctrl1) begin
				free_i_ctl0 <= 1'b0;
				free_i_ctl1 <= 1'b0;
				free_i_ctl2 <= 1'b0;
				free_i_ctl3 <= 1'b0;
				free_i_ctl4 <= 1'b0;
				free_i_ctl5 <= 1'b0;
			end
		end
	end

	always @(posedge clk or negedge rst_ctl13_n) begin
		if (!rst_ctl13_n) begin
			free_i_ctl6 <= 1'b1;
			free_i_ctl7 <= 1'b1;
			free_i_ctl8 <= 1'b1;
			free_i_ctl9 <= 1'b1;
			free_i_lo0 <= 1'b1;
		end else begin
			if (q_fire_ctl4) begin
				free_i_ctl6 <= 1'b1;
				free_i_ctl7 <= 1'b1;
				free_i_ctl8 <= 1'b1;
				free_i_ctl9 <= 1'b1;
				free_i_lo0 <= 1'b1;
			end
			if (can_issue_ctrl8) begin
				free_i_ctl6 <= 1'b0;
				free_i_ctl7 <= 1'b0;
				free_i_ctl8 <= 1'b0;
				free_i_ctl9 <= 1'b0;
				free_i_lo0 <= 1'b0;
			end
		end
	end

	always @(posedge clk or negedge rst_s1_q[19]) begin
		if (!rst_s1_q[19]) begin
			free_i_lo1 <= 1'b1;
			free_i_lo2 <= 1'b1;
			free_i_hi0 <= 1'b1;
			free_i_hi1 <= 1'b1;
		end else begin
			if (q_fire_ctl9) begin
				free_i_lo1 <= 1'b1;
				free_i_lo2 <= 1'b1;
				free_i_hi0 <= 1'b1;
				free_i_hi1 <= 1'b1;
			end
			if (can_issue_ctrl9) begin
				free_i_lo1 <= 1'b0;
				free_i_lo2 <= 1'b0;
				free_i_hi0 <= 1'b0;
				free_i_hi1 <= 1'b0;
			end
		end
	end

	always @(posedge clk or negedge rst_ctl10_n) begin
		if (!rst_ctl10_n) begin
			wr_out <= 4'd0;
			rd_out <= 2'd0;
			wr_idle_q <= 1'b1;
			rd_idle_q <= 1'b1;
		end else begin
			wr_out <= wr_next;
			rd_out <= rd_next;
			wr_idle_q <= wr_idle_next;
			rd_idle_q <= rd_idle_next;
		end
	end

	always @(posedge clk or negedge rst_ctl2_n) begin
		if (!rst_ctl2_n) begin
			free_wd_g <= {NUM_WD_GRP{1'b1}};
		end else begin
			if (q_fire_ctl2)
				free_wd_g[NUM_WD_GRP/2-1:0] <= {(NUM_WD_GRP/2){1'b1}};
			if (q_fire_ctl5)
				free_wd_g[NUM_WD_GRP-1:NUM_WD_GRP/2] <= {(NUM_WD_GRP - NUM_WD_GRP/2){1'b1}};
			if (can_issue_ctrl3)
				free_wd_g[NUM_WD_GRP/2-1:0] <= {(NUM_WD_GRP/2){1'b0}};
			if (can_issue_ctrl6)
				free_wd_g[NUM_WD_GRP-1:NUM_WD_GRP/2] <= {(NUM_WD_GRP - NUM_WD_GRP/2){1'b0}};
		end
	end

	always @(posedge clk or negedge rst_ctl8_n) begin
		if (!rst_ctl8_n) begin
			req_valid_wd_g <= {NUM_WD_GRP{1'b0}};
		end else begin
			if (q_fire_ctl3)
				req_valid_wd_g[NUM_WD_GRP/2-1:0] <= {(NUM_WD_GRP/2){1'b0}};
			if (q_fire_ctl6)
				req_valid_wd_g[NUM_WD_GRP-1:NUM_WD_GRP/2] <= {(NUM_WD_GRP - NUM_WD_GRP/2){1'b0}};
			if (can_issue_ctrl4)
				req_valid_wd_g[NUM_WD_GRP/2-1:0] <= {(NUM_WD_GRP/2){1'b1}};
			if (can_issue_ctrl7)
				req_valid_wd_g[NUM_WD_GRP-1:NUM_WD_GRP/2] <= {(NUM_WD_GRP - NUM_WD_GRP/2){1'b1}};
		end
	end

	always @(posedge clk or negedge rst_ctl7_n) begin
		if (!rst_ctl7_n) begin
			req_valid_be <= 2'b00;
		end else begin
			if (can_issue_ctrl2)
				req_valid_be <= 2'b11;
			else if (q_fire_ctl2)
				req_valid_be <= 2'b00;
		end
	end

	integer k_sl;
	always @(posedge clk or negedge rst_ctl3_n) begin
		if (!rst_ctl3_n) begin
			rd_out_a <= 2'd0;
			rd_out_b <= 2'd0;
		end else begin
			rd_out_a <= rd_next;
			rd_out_b <= rd_next;
		end
	end

	always @(posedge clk or negedge rst_ctl6_n) begin
		if (!rst_ctl6_n) begin
			rd_act_g <= {NUM_BUF_GRP{1'b0}};
		end else begin
			rd_act_g[NUM_BUF_GRP/2-1:0] <= {(NUM_BUF_GRP/2){!rd_act_a_n0}};
			rd_act_g[NUM_BUF_GRP-1:NUM_BUF_GRP/2] <= {(NUM_BUF_GRP - NUM_BUF_GRP/2){!rd_act_b_n0}};
		end
	end

	always @(posedge clk or negedge rst_ctl4_n) begin
		if (!rst_ctl4_n) begin
			for (k_sl = 0; k_sl < NUM_BUF_SL / 4; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? 1'b0 : 1'b1;
		end else begin
			for (k_sl = 0; k_sl < NUM_BUF_SL / 8; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? !rd_act_a_n1 : rd_act_a_n1;
			for (k_sl = NUM_BUF_SL / 8; k_sl < NUM_BUF_SL / 4; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? !rd_act_a_n2 : rd_act_a_n2;
		end
	end

	always @(posedge clk or negedge rst_ctl11_n) begin
		if (!rst_ctl11_n) begin
			for (k_sl = NUM_BUF_SL / 4; k_sl < NUM_BUF_SL / 2; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? 1'b0 : 1'b1;
		end else begin
			for (k_sl = NUM_BUF_SL / 4; k_sl < (3 * NUM_BUF_SL) / 8; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? !rd_act_a_n3 : rd_act_a_n3;
			for (k_sl = (3 * NUM_BUF_SL) / 8; k_sl < NUM_BUF_SL / 2; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? !rd_act_a_n4 : rd_act_a_n4;
		end
	end

	always @(posedge clk or negedge rst_ctl5_n) begin
		if (!rst_ctl5_n) begin
			for (k_sl = NUM_BUF_SL / 2; k_sl < (3 * NUM_BUF_SL) / 4; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? 1'b0 : 1'b1;
		end else begin
			for (k_sl = NUM_BUF_SL / 2; k_sl < (5 * NUM_BUF_SL) / 8; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? !rd_act_b_n1 : rd_act_b_n1;
			for (k_sl = (5 * NUM_BUF_SL) / 8; k_sl < (3 * NUM_BUF_SL) / 4; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? !rd_act_b_n2 : rd_act_b_n2;
		end
	end

	always @(posedge clk or negedge rst_ctl12_n) begin
		if (!rst_ctl12_n) begin
			for (k_sl = (3 * NUM_BUF_SL) / 4; k_sl < NUM_BUF_SL; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? 1'b0 : 1'b1;
		end else begin
			for (k_sl = (3 * NUM_BUF_SL) / 4; k_sl < (7 * NUM_BUF_SL) / 8; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? !rd_act_b_n3 : rd_act_b_n3;
			for (k_sl = (7 * NUM_BUF_SL) / 8; k_sl < NUM_BUF_SL; k_sl = k_sl + 1)
				rd_act_sl[k_sl] <= (k_sl % 2 == 0) ? !rd_act_b_n4 : rd_act_b_n4;
		end
	end

	wire unused_ok = &{1'b0, rsp_tag[7:2], out_co_unused, rd_out_a[0], rd_out_b[0]};
endmodule

`default_nettype wire
