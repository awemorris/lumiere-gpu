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
	(* max_fanout = 16 *) reg [1:0] slot;
	(* max_fanout = 16 *) reg [3:0] wr_out;
	(* max_fanout = 16 *) reg [1:0] rd_out;
	(* max_fanout = 16 *) reg rd_idle_q, wr_idle_q;
	(* max_fanout = 16 *) wire q_fire = req_valid && req_ready;
	(* keep = "true" *) wire rsp_rd = rsp_valid && !rsp_inhibit && !rsp_write;
	(* keep = "true" *) wire rsp_wr = rsp_valid && !rsp_inhibit && rsp_write;
	(* keep = "true", dont_touch = "true" *) reg free_i_ctl0, free_i_ctl1, free_i_ctl2, free_i_ctl3, free_i_lo, free_i_hi;
	wire can_issue_ctrl  = issue && free_i_ctl0;
	wire can_issue_ctrl1 = issue && free_i_ctl1;
	wire can_issue_ctrl2 = issue && free_i_ctl2;
	wire can_issue_ctrl3 = issue && free_i_ctl3;
	wire can_issue_lo    = issue && free_i_lo;
	wire can_issue_hi    = issue && free_i_hi;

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

	always @(posedge clk) begin
		if (can_issue_lo)
			req_line[15:0] <= i_line[15:0];
		if (can_issue_hi)
			req_line[LA_W-1:16] <= i_line[LA_W-1:16];
		if (can_issue_ctrl) begin
			slot <= i_slot;
		end
	end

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


	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			req_valid <= 1'b0;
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
			rd_out_a <= rd_next_a;
			rd_out_b <= rd_next_b;
			rd_act_g <= {NUM_BUF_GRP{rd_act_next_a}};
			rd_act_sl[NUM_BUF_SL/2-1:0] <= {(NUM_BUF_SL/2){rd_act_next_a}};
			rd_act_sl[NUM_BUF_SL-1:NUM_BUF_SL/2] <= {(NUM_BUF_SL - NUM_BUF_SL/2){rd_act_next_b}};
			if (clr)
				fail <= 1'b0;
			else if (rsp_valid && !rsp_inhibit && rsp_error)
				fail <= 1'b1;
			if (q_fire) begin
				req_valid <= 1'b0;
			end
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
			if (can_issue_ctrl) begin
				req_valid <= 1'b1;
				req_write <= i_write;
				free <= 1'b0;
				free_leg <= 1'b0;
				free_st <= 1'b0;
				free_fsm <= 1'b0;
				req_valid_ctl0 <= 1'b1;
				req_valid_ctl1 <= 1'b1;
				req_valid_ctl2 <= 1'b1;
			end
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
		end
	end

	wire unused_ok = &{1'b0, rsp_tag[7:2], out_co_unused, rd_rep_co_unused};
endmodule

`default_nettype wire
