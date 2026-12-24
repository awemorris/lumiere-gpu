/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_cursor: the cursor plane (plane 1 of DISP2, docs/ghci.md section
 * 13.2): a 64 x 64 BGRA8 image with premultiplied alpha, read once per flip
 * into a BRAM and blended, in gclk, over the pixels that atg_dc_dma sends
 * to the pixel FIFO.  See spec/gpu/dc/atg_dc_cursor.md.
 *
 * Flips: flip_valid makes flip_base pending (taken at once as cancelled
 * while enable is 0).  A pending image is loaded when dma_done says the
 * frame's reads are over: 16384 / LINE_BYTES line reads through a line
 * FIFO of 4 entries (a read is issued only with room for its response),
 * unpacked one word a cycle into the BRAM.  At the first frame_start after
 * the load the flip is taken and the image shown.  While a flip is being
 * loaded or waits for its frame start the cursor is not shown (the BRAM
 * holds neither image whole).  enable falling or dc_reset during a load
 * takes the flip as cancelled and hides the cursor until the next flip;
 * the reads still outstanding are counted (rst_n is the board reset) and
 * their responses dropped.  An error response pulses err and hides the
 * image of that flip.
 *
 * Blend: the module counts the stream's pixels from frame_start (x up to
 * fb_width - 1, then the next row) and blends a pixel inside the cursor
 * (pos and show taken at frame_start) as c + round(p x (255 - a) / 255)
 * per channel, saturated; BGRA8 as it is, RGBA8 with the cursor's R and B
 * swapped, RGB565 widened, blended and narrowed by rounding.  Clean
 * pipelined architecture meeting ASIC 5nm 1.5 GHz rules.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_cursor #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5	/* log2(LINE_BYTES) */
) (
	input wire clk,
	input wire rst_n,
	input wire dc_reset,
	input wire enable,
	input wire [1:0] format,
	input wire frame_start,
	input wire dma_done,
	input wire [15:0] fb_width,
	/* The DMA's pixels in, the pixel FIFO out (valid/ready) */
	input wire i_valid,
	output wire i_ready,
	input wire [31:0] i_data,
	output wire o_valid,
	input wire o_ready,
	output wire [31:0] o_data,
	/* CURSOR_POS, CURSOR_CTRL[0] */
	input wire [31:0] pos,
	input wire show,
	/* Flips of plane 1 */
	input wire flip_valid,
	input wire [31:0] flip_base,
	input wire [31:0] flip_base_hi,
	input wire flip_imm,
	output reg taken,
	output reg taken_cancel,
	output wire pending,
	output wire [31:0] cursor_base,
	output wire idle,
	output reg err,
	/* AMB client port (reads only) */
	output reg req_valid,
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
	input wire rsp_error
);
	localparam LW = LINE_BYTES * 8;
	localparam AW = ADDR_W - LINE_SHIFT;
	localparam WS = LINE_SHIFT - 2;	/* log2(words in a line) */
	localparam NL_W = 14 - LINE_SHIFT;	/* log2(lines of the image) */
	localparam [NL_W:0] NLINES = 1 << NL_W;
	localparam [NL_W:0] NLINES_M1 = (1 << NL_W) - 1;
	localparam [NL_W:0] NLINES_M2 = (1 << NL_W) - 2;
	localparam [WS-1:0] WLAST = {WS{1'b1}};
	localparam [WS-1:0] WLAST_M1 = WLAST - {{(WS-1){1'b0}}, 1'b1};

	localparam [1:0] S_IDLE = 2'd0;
	localparam [1:0] S_LOAD = 2'd1;	/* reading the pending image into the BRAM */
	localparam [1:0] S_READY = 2'd2;	/* loaded: taken at the next frame start */
	localparam [1:0] S_DRAIN = 2'd3;	/* stopped: waiting for the reads outstanding */

	assign req_write = 1'b0;
	assign req_be = {LINE_BYTES{1'b0}};
	assign req_wdata = {LW{1'b0}};
	assign req_tag = 8'd0;

	wire pipe_clr = frame_start || !enable;
	wire pipe_clr_lo = pipe_clr, pipe_clr_hi = pipe_clr;
	wire pipe_clr_c0a = pipe_clr, pipe_clr_c0b = pipe_clr, pipe_clr_c0c = pipe_clr;
	wire pipe_clr_c1a = pipe_clr, pipe_clr_c1b = pipe_clr, pipe_clr_c1c = pipe_clr;
	wire pipe_clr_c2 = pipe_clr, pipe_clr_c3 = pipe_clr, pipe_clr_c4 = pipe_clr, pipe_clr_c5 = pipe_clr;
	wire pipe_clr_s0 = pipe_clr, pipe_clr_s1 = pipe_clr, pipe_clr_s2 = pipe_clr, pipe_clr_s3 = pipe_clr;
	reg [13:0] req_line_lo;
	reg [AW-1:14] req_line_hi;
	assign req_line = {req_line_hi, req_line_lo};

	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] st_is_load_b, ff_valid_b, up_w_last_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] st_is_load_w, ff_valid_w;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_is_load_f;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] st_is_load_rl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] st_is_load_wr;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] st_idle_m;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] st_load_m;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] st_is_ready_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg req_valid_l0, req_valid_l1, req_valid_rq, used_lt4_rq;
	localparam integer NUM_FF_GRPS = (NUM_FF_SLICES + 3) / 4;
	localparam integer FF_PUSH_W = (NUM_FF_GRPS > 6) ? NUM_FF_GRPS : 6;
	localparam integer FF_WP_N   = (NUM_FF_GRPS > 4) ? NUM_FF_GRPS : 4;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FF_PUSH_W-1:0] ff_push_s;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] ff_wp_s [0:FF_WP_N-1];
	reg ff_push_d2, ff_err_q, ff_err_q2;
	reg [LW-1:0] rsp_rdata_q, rsp_rdata_q2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] ff_err_mem0a, ff_err_mem0b, ff_err_mem1a, ff_err_mem1b;
	(* max_fanout = 16 *) reg [1:0] st;
	reg pend;
	reg [15:0] pend_base_lo, pend_base_hi;
	wire [31:0] pend_base = {pend_base_hi, pend_base_lo};
	reg [15:0] cur_base_lo, cur_base_hi;
	wire [31:0] cur_base = {cur_base_hi, cur_base_lo};
	reg img_ok, load_err;
	reg [NL_W:0] rq_n, wr_n;
	reg wr_n_is_last, up_w_is_last;
	reg [2:0] inflight;
	(* max_fanout = 16 *) reg [WS-1:0] up_w;
	wire [2:0] lcount;
	wire take = req_valid && req_ready;
	wire rsp_read = rsp_valid && !rsp_write;
	wire stop = dc_reset || !enable;
	wire keep = rsp_read && st == S_LOAD && !stop;
	wire l_valid;
	wire [LW-1:0] l_data;
	wire l_in_ready;	/* always 1 when a response comes: the reads wait for room */
	wire l_pop = st == S_LOAD && l_valid && up_w_is_last;

	assign pending = pend;
	assign cursor_base = cur_base;
	assign idle = !req_valid && inflight == 3'd0;

	/* The loader's sums: the reads in flight or waiting, the next counts and the next line's address. */
	wire [2:0] infl_inc, infl_dec, used_r_inc, used_r_dec;
	reg [2:0] used_r;
	reg used_lt4_r;
	wire [NL_W:0] rq_inc, wr_inc;
	wire [WS-1:0] up_inc;
	reg [31:0] pend_base_hi32;
	reg pend_imm;
	wire [63:0] pend_base_ext = {pend_base_hi32, pend_base};
	wire [AW-1:0] rq_line;
	wire [5:0] ld_co_unused;
	wire ur_dec_co_unused;
	wire [4:0] line_lo5, line_hi5_0, line_hi5_1;
	wire line_c5, line_c10_0, line_c10_1;
	wire [4:0] rq_n_hi5 = {{(10 - NL_W){1'b0}}, rq_n[NL_W-1:5]};
	wire [AW-11:0] pb_hi_lo_p1, pb_hi_hi_p1;
	wire [1:0] pb_co_unused;
	reg [AW-11:0] pend_base_hi_p1;
	am_add #(.W(5)) a_line_lo0 (.a(pend_base_ext[LINE_SHIFT +: 5]),     .b(rq_n[4:0]), .ci(1'b0), .s(line_lo5),   .co(line_c5));
	am_add #(.W(5)) a_line_lo10 (.a(pend_base_ext[LINE_SHIFT + 5 +: 5]), .b(rq_n_hi5), .ci(1'b0), .s(line_hi5_0), .co(line_c10_0));
	am_add #(.W(5)) a_line_lo11 (.a(pend_base_ext[LINE_SHIFT + 5 +: 5]), .b(rq_n_hi5), .ci(1'b1), .s(line_hi5_1), .co(line_c10_1));
	wire line_c10 = line_c5 ? line_c10_1 : line_c10_0;
	wire [9:0] line_lo10 = {line_c5 ? line_hi5_1 : line_hi5_0, line_lo5};
	wire pb_all1_10_15 = &pend_base_ext[LINE_SHIFT + 10 +: 6];
	wire pb_all1_10_20 = pb_all1_10_15 && (&pend_base_ext[LINE_SHIFT + 16 +: 5]);
	wire line_c10_0_cmp = (pend_base_ext[LINE_SHIFT + 5 +: 5] >  ~rq_n_hi5);
	wire line_c10_1_cmp = (pend_base_ext[LINE_SHIFT + 5 +: 5] >= ~rq_n_hi5);
	wire line_c16_0 = line_c10_0_cmp && pb_all1_10_15;
	wire line_c16_1 = line_c10_1_cmp && pb_all1_10_15;
	wire line_c21_0 = line_c10_0_cmp && pb_all1_10_20;
	wire line_c21_1 = line_c10_1_cmp && pb_all1_10_20;

	am_add #(.W(8)) a_pb_p1_l (.a(pend_base_ext[LINE_SHIFT + 10 +: 8]), .b(8'd0), .ci(1'b1),
		.s(pb_hi_lo_p1[7:0]), .co(pb_co_unused[0]));
	am_add #(.W(AW - 18)) a_pb_p1_h (.a(pend_base_ext[LINE_SHIFT + 18 +: AW - 18]), .b({(AW-18){1'b0}}), .ci(1'b1),
		.s(pb_hi_hi_p1[AW-19:0]), .co(pb_co_unused[1]));
	assign pb_hi_lo_p1[AW-11:8] = {(AW-18){1'b0}};
	wire [AW-11:0] pb_hi_p1_w = {
		(&pend_base_ext[LINE_SHIFT + 10 +: 8]) ? pb_hi_hi_p1[AW-19:0] : pend_base_ext[LINE_SHIFT + 18 +: AW - 18],
		pb_hi_lo_p1[7:0]
	};
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			pend_base_hi_p1 <= {(AW-10){1'b0}};
		else
			pend_base_hi_p1 <= pb_hi_p1_w;
	end
	wire line_c16 = line_c5 ? line_c16_1 : line_c16_0;
	wire line_c21 = line_c5 ? line_c21_1 : line_c21_0;
	assign rq_line = {
		line_c21 ? pend_base_hi_p1[AW-11:11] : pend_base_ext[LINE_SHIFT + 21 +: AW - 21],
		line_c16 ? pend_base_hi_p1[10:6]     : pend_base_ext[LINE_SHIFT + 16 +: 5],
		line_c10 ? pend_base_hi_p1[5:0]      : pend_base_ext[LINE_SHIFT + 10 +: 6],
		line_lo10
	};

	am_add #(.W(3)) a_infl (.a(inflight), .b(3'd0), .ci(1'b1), .s(infl_inc), .co(ld_co_unused[0]));
	am_sub #(.W(3)) s_infl (.a(inflight), .b(3'd0), .bi(1'b1), .d(infl_dec), .bo(ld_co_unused[1]));
	am_add #(.W(3)) a_ur_i (.a(used_r),   .b(3'd0), .ci(1'b1), .s(used_r_inc), .co(ld_co_unused[2]));
	am_sub #(.W(3)) s_ur_d (.a(used_r),   .b(3'd0), .bi(1'b1), .d(used_r_dec), .bo(ur_dec_co_unused));

	/* Split NL_W+1 counters (9-10 bits) into <=8-bit chunks (LG=3) for <=10 cmos3. */
	wire [7:0] rq_lo_inc, wr_lo_inc;
	wire [NL_W-8:0] rq_hi_inc, wr_hi_inc;
	wire rq_hi_co_un, wr_hi_co_un;
	am_add #(.W(8))      a_rq_l (.a(rq_n[7:0]),      .b(8'd0),           .ci(1'b1), .s(rq_lo_inc), .co(ld_co_unused[3]));
	am_add #(.W(NL_W-7)) a_rq_h (.a(rq_n[NL_W:8]),   .b({(NL_W-7){1'b0}}), .ci(1'b1), .s(rq_hi_inc), .co(rq_hi_co_un));
	assign rq_inc = {(&rq_n[7:0]) ? rq_hi_inc : rq_n[NL_W:8], rq_lo_inc};

	am_add #(.W(8))      a_wr_l (.a(wr_n[7:0]),      .b(8'd0),           .ci(1'b1), .s(wr_lo_inc), .co(ld_co_unused[4]));
	am_add #(.W(NL_W-7)) a_wr_h (.a(wr_n[NL_W:8]),   .b({(NL_W-7){1'b0}}), .ci(1'b1), .s(wr_hi_inc), .co(wr_hi_co_un));
	assign wr_inc = {(&wr_n[7:0]) ? wr_hi_inc : wr_n[NL_W:8], wr_lo_inc};

	am_add #(.W(WS)) a_up (.a(up_w), .b({WS{1'b0}}), .ci(1'b1), .s(up_inc), .co(ld_co_unused[5]));
	wire unused_pb_hi_p1 = &{1'b0, pb_hi_lo_p1[AW-11:8], pb_co_unused, rq_hi_co_un, wr_hi_co_un, ur_dec_co_unused, lcount};

	/* Clean 4-entry flip-flop line FIFO (replaces distributed RAM am_fifo) */
	localparam integer NUM_FF_SLICES = LW / 16;
	localparam integer NUM_FF_NIB = LW / 4;
	reg [1:0] ff_wp;
	reg [2:0] ff_count;
	reg ff_valid;
	wire [1:0] ff_wp_next;
	wire [2:0] ff_cnt_inc, ff_cnt_dec;
	wire [3:0] ff_co_unused;
	assign ff_co_unused[1] = 1'b0;

	am_add #(.W(2)) u_ff_wp (.a(ff_wp), .b(2'd0), .ci(1'b1), .s(ff_wp_next), .co(ff_co_unused[0]));
	am_add #(.W(3)) u_ff_inc (.a(ff_count), .b(3'd0), .ci(1'b1), .s(ff_cnt_inc), .co(ff_co_unused[2]));
	am_sub #(.W(3)) u_ff_dec (.a(ff_count), .b(3'd0), .bi(1'b1), .d(ff_cnt_dec), .bo(ff_co_unused[3]));

	wire ff_push = rsp_read && (st == S_LOAD);
	wire ff_pop = l_pop;

	wire [9:0] ff_pop_v;
	wire [9:0] ff_clr_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] ff_clr_d1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] ff_rp_b [0:NUM_FF_NIB-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] ff_rp_err_lo, ff_rp_err_hi;
	genvar gfl;
	generate
		for (gfl = 0; gfl < 10; gfl = gfl + 1) begin : g_ff_pv
			assign ff_pop_v[gfl] = st_is_load_b[gfl] && ff_valid_b[gfl] && up_w_last_b[gfl];
			assign ff_clr_v[gfl] = !st_is_load_b[gfl];
		end
		for (gfl = 0; gfl < NUM_FF_SLICES; gfl = gfl + 1) begin : g_ff_slice
			reg [15:0] ff_mem0, ff_mem1, ff_mem2, ff_mem3;
			reg ff_we0, ff_we1, ff_we2, ff_we3;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					ff_we0 <= 1'b0; ff_we1 <= 1'b0; ff_we2 <= 1'b0; ff_we3 <= 1'b0;
				end else begin
					ff_we0 <= ff_push_s[gfl / 4] && (ff_wp_s[gfl / 4] == 2'd0);
					ff_we1 <= ff_push_s[gfl / 4] && (ff_wp_s[gfl / 4] == 2'd1);
					ff_we2 <= ff_push_s[gfl / 4] && (ff_wp_s[gfl / 4] == 2'd2);
					ff_we3 <= ff_push_s[gfl / 4] && (ff_wp_s[gfl / 4] == 2'd3);
				end
			end
			always @(posedge clk) begin
				if (ff_we0) ff_mem0 <= rsp_rdata_q2[gfl*16 +: 16];
				if (ff_we1) ff_mem1 <= rsp_rdata_q2[gfl*16 +: 16];
				if (ff_we2) ff_mem2 <= rsp_rdata_q2[gfl*16 +: 16];
				if (ff_we3) ff_mem3 <= rsp_rdata_q2[gfl*16 +: 16];
			end
			genvar gn;
			for (gn = 0; gn < 4; gn = gn + 1) begin : g_ff_nib
				localparam integer INIB = gfl * 4 + gn;
				assign l_data[INIB*4 +: 4] =
					(ff_rp_b[INIB] == 2'd0) ? ff_mem0[gn*4 +: 4] :
					(ff_rp_b[INIB] == 2'd1) ? ff_mem1[gn*4 +: 4] :
					(ff_rp_b[INIB] == 2'd2) ? ff_mem2[gn*4 +: 4] : ff_mem3[gn*4 +: 4];
			end
		end
	endgenerate

	always @(posedge clk) begin
		rsp_rdata_q  <= rsp_rdata;
		rsp_rdata_q2 <= rsp_rdata_q;
	end

	integer irp;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ff_wp <= 2'd0;
			begin : g_ff_rst_wp
				integer wi;
				for (wi = 0; wi < FF_WP_N; wi = wi + 1)
					ff_wp_s[wi] <= 2'd0;
			end
			ff_push_s <= {FF_PUSH_W{1'b0}};
			ff_push_d2 <= 1'b0;
			ff_err_q <= 1'b0;
			ff_err_q2 <= 1'b0;
			ff_err_mem0a <= 4'd0; ff_err_mem0b <= 4'd0;
			ff_err_mem1a <= 4'd0; ff_err_mem1b <= 4'd0;
			ff_clr_d1 <= 10'd0;
			ff_rp_err_lo <= 2'd0; ff_rp_err_hi <= 2'd0;
			for (irp = 0; irp < NUM_FF_NIB; irp = irp + 1)
				ff_rp_b[irp] <= 2'd0;
			ff_count <= 3'd0;
			ff_valid <= 1'b0;
			ff_valid_b <= 10'd0;
			ff_valid_w <= 8'd0;
			used_r <= 3'd0;
			used_lt4_r <= 1'b1;
			used_lt4_rq <= 1'b1;
		end else begin
			ff_err_q     <= rsp_error;
			ff_err_q2    <= ff_err_q;
			ff_clr_d1    <= ff_clr_v;

			if (ff_push_s[4]) begin
				ff_err_mem0a[ff_wp_s[0]] <= ff_err_q;
				ff_err_mem0b[ff_wp_s[0]] <= ff_err_q;
			end
			if (ff_push_s[5]) begin
				ff_err_mem1a[ff_wp_s[1]] <= ff_err_q;
				ff_err_mem1b[ff_wp_s[1]] <= ff_err_q;
			end

			if (!st_is_load_f[0]) begin
				ff_wp <= 2'd0;
				begin : g_ff_clr_wp
					integer wi;
					for (wi = 0; wi < FF_WP_N; wi = wi + 1)
						ff_wp_s[wi] <= 2'd0;
				end
				ff_push_d2 <= 1'b0;
				ff_count <= 3'd0;
				ff_valid <= 1'b0;
			end else begin
				ff_push_d2 <= ff_push_s[4];
				if (ff_push) begin
					ff_wp <= ff_wp_next;
					begin : g_ff_set_wp
						integer wi;
						for (wi = 0; wi < FF_WP_N; wi = wi + 1)
							ff_wp_s[wi] <= ff_wp;
					end
				end

				case ({ff_push_d2, ff_pop_v[9]})
				2'b10: begin
					ff_count <= ff_cnt_inc;
					ff_valid <= 1'b1;
				end
				2'b01: begin
					ff_count <= ff_cnt_dec;
					ff_valid <= (ff_count != 3'd1);
				end
				default: ;
				endcase
			end

			if (!st_is_load_f[1]) begin
				ff_push_s <= {FF_PUSH_W{1'b0}};
				used_r <= 3'd0;
				used_lt4_r <= 1'b1;
				used_lt4_rq <= 1'b1;
			end else begin
				ff_push_s  <= {FF_PUSH_W{ff_push}};
				case ({take, ff_pop_v[9]})
				2'b10: begin
					used_r <= used_r_inc;
					used_lt4_r  <= !used_r[2] && (used_r[1:0] != 2'd3);
					used_lt4_rq <= !used_r[2] && (used_r[1:0] != 2'd3);
				end
				2'b01: begin
					used_r <= used_r_dec;
					used_lt4_r  <= 1'b1;
					used_lt4_rq <= 1'b1;
				end
				default: ;
				endcase
			end

			if (!st_is_load_f[3]) begin
				ff_valid_b[4:0] <= 5'd0;
				ff_valid_w[3:0] <= 4'd0;
			end else begin
				case ({ff_push_d2, ff_pop_v[7]})
				2'b10: begin
					ff_valid_b[4:0] <= 5'h1F;
					ff_valid_w[3:0] <= 4'hF;
				end
				2'b01: begin
					ff_valid_b[4:0] <= {5{(ff_count != 3'd1)}};
					ff_valid_w[3:0] <= {4{(ff_count != 3'd1)}};
				end
				default: ;
				endcase
			end

			if (!st_is_load_f[2]) begin
				ff_valid_b[9:5] <= 5'd0;
				ff_valid_w[7:4] <= 4'd0;
			end else begin
				case ({ff_push_d2, ff_pop_v[8]})
				2'b10: begin
					ff_valid_b[9:5] <= 5'h1F;
					ff_valid_w[7:4] <= 4'hF;
				end
				2'b01: begin
					ff_valid_b[9:5] <= {5{(ff_count != 3'd1)}};
					ff_valid_w[7:4] <= {4{(ff_count != 3'd1)}};
				end
				default: ;
				endcase
			end

			if (ff_clr_d1[9]) begin
				ff_rp_err_lo <= 2'd0;
				ff_rp_err_hi <= 2'd0;
			end else if (ff_pop_v[9]) begin
				ff_rp_err_lo <= {ff_rp_err_lo[1] ^ ff_rp_err_lo[0], ~ff_rp_err_lo[0]};
				ff_rp_err_hi <= {ff_rp_err_hi[1] ^ ff_rp_err_hi[0], ~ff_rp_err_hi[0]};
			end

			for (irp = 0; irp < NUM_FF_NIB; irp = irp + 1) begin
				if (ff_clr_d1[irp / 7])
					ff_rp_b[irp] <= 2'd0;
				else if (ff_pop_v[irp / 7])
					ff_rp_b[irp] <= {ff_rp_b[irp][1] ^ ff_rp_b[irp][0], ~ff_rp_b[irp][0]};
			end
		end
	end

	assign l_valid = ff_valid;
	assign l_in_ready = (ff_count < 3'd4);
	assign lcount = ff_count;

	/* The image: split into <=3-bit BRAM banks (<=15 loads per WE/!WE) */
	(* ram_style = "block" *) reg [2:0] mem_b0 [0:4095], mem_b1 [0:4095], mem_b2 [0:4095], mem_b3 [0:4095];
	(* ram_style = "block" *) reg [2:0] mem_b4 [0:4095], mem_b5 [0:4095], mem_b6 [0:4095], mem_b7 [0:4095];
	(* ram_style = "block" *) reg [2:0] mem_b8 [0:4095], mem_b9 [0:4095];
	(* ram_style = "block" *) reg [1:0] mem_b10 [0:4095];
	wire mem_we = st == S_LOAD && l_valid && !stop;
	wire [9:0] mem_we_v;
	genvar gmw;
	generate
		for (gmw = 0; gmw < 8; gmw = gmw + 1) begin : g_mwe_fast
			assign mem_we_v[gmw] = st_is_load_w[gmw] && ff_valid_w[gmw];
		end
		assign mem_we_v[8] = st_is_load_b[9] && ff_valid_b[9] && !stop;
		assign mem_we_v[9] = st_is_load_b[8] && ff_valid_b[8];
	endgenerate
	(* keep = "true", equivalent_register_removal = "no" *) reg [10:0] mem_we_q;
	reg [11:0] mem_waddr_q_lo, mem_waddr_q_hi;
	reg [31:0] mem_wdata_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [WS-1:0] up_w_b [0:10];
	wire l_err_lo0 = ff_err_mem0a[ff_rp_err_lo];
	wire l_err_lo1 = ff_err_mem0b[ff_rp_err_lo];
	wire l_err_hi0 = ff_err_mem1a[ff_rp_err_hi];
	wire l_err_hi1 = ff_err_mem1b[ff_rp_err_hi];
	integer iw;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			mem_we_q <= 11'd0;
		else
			mem_we_q <= {11{mem_we_v[9]}};
	end
	always @(posedge clk) begin
		if (mem_we_v[0]) mem_waddr_q_lo <= {wr_n[NL_W-1:0], up_w};
		if (mem_we_v[1]) mem_waddr_q_hi <= {wr_n[NL_W-1:0], up_w};
		for (iw = 0; iw < 8; iw = iw + 1) begin
			if (mem_we_v[2]) mem_wdata_q[iw] <= l_err_lo0 ? 1'b0 : l_data[{up_w_b[iw / 3], 5'd0} + iw];
		end
		for (iw = 8; iw < 11; iw = iw + 1) begin
			if (mem_we_v[2]) mem_wdata_q[iw] <= l_err_lo1 ? 1'b0 : l_data[{up_w_b[iw / 3], 5'd0} + iw];
		end
		for (iw = 11; iw < 16; iw = iw + 1) begin
			if (mem_we_v[3]) mem_wdata_q[iw] <= l_err_lo1 ? 1'b0 : l_data[{up_w_b[iw / 3], 5'd0} + iw];
		end
		for (iw = 16; iw < 22; iw = iw + 1) begin
			if (mem_we_v[3]) mem_wdata_q[iw] <= l_err_hi0 ? 1'b0 : l_data[{up_w_b[iw / 3], 5'd0} + iw];
		end
		for (iw = 22; iw < 24; iw = iw + 1) begin
			if (mem_we_v[4]) mem_wdata_q[iw] <= l_err_hi0 ? 1'b0 : l_data[{up_w_b[iw / 3], 5'd0} + iw];
		end
		for (iw = 24; iw < 32; iw = iw + 1) begin
			if (mem_we_v[4]) mem_wdata_q[iw] <= l_err_hi1 ? 1'b0 : l_data[{up_w_b[iw / 3], 5'd0} + iw];
		end
	end
	always @(posedge clk) begin
		if (mem_we_q[0])  mem_b0[mem_waddr_q_lo]  <= mem_wdata_q[2:0];
		if (mem_we_q[1])  mem_b1[mem_waddr_q_lo]  <= mem_wdata_q[5:3];
		if (mem_we_q[2])  mem_b2[mem_waddr_q_lo]  <= mem_wdata_q[8:6];
		if (mem_we_q[3])  mem_b3[mem_waddr_q_lo]  <= mem_wdata_q[11:9];
		if (mem_we_q[4])  mem_b4[mem_waddr_q_lo]  <= mem_wdata_q[14:12];
		if (mem_we_q[5])  mem_b5[mem_waddr_q_hi]  <= mem_wdata_q[17:15];
		if (mem_we_q[6])  mem_b6[mem_waddr_q_hi]  <= mem_wdata_q[20:18];
		if (mem_we_q[7])  mem_b7[mem_waddr_q_hi]  <= mem_wdata_q[23:21];
		if (mem_we_q[8])  mem_b8[mem_waddr_q_hi]  <= mem_wdata_q[26:24];
		if (mem_we_q[9])  mem_b9[mem_waddr_q_hi]  <= mem_wdata_q[29:27];
		if (mem_we_q[10]) mem_b10[mem_waddr_q_hi] <= mem_wdata_q[31:30];
	end

	/* Base address and request line registers */
	wire pend_base_en = flip_valid && !stop;
	wire pend_base_en_lo, pend_base_en_hi;
	assign pend_base_en_lo = pend_base_en;
	assign pend_base_en_hi = pend_base_en;

	wire pend_base_en_0 = flip_valid;
	reg [31:0] flip_base_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] pend_base_en_d1;
	always @(posedge clk)
		flip_base_q <= flip_base;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			pend_base_en_d1 <= 3'd0;
			pend_base_hi32 <= 32'd0;
			pend_imm <= 1'b0;
		end else begin
			pend_base_en_d1 <= {3{pend_base_en_0}};
			if (flip_valid) begin
				pend_base_hi32 <= flip_base_hi;
				pend_imm <= flip_imm;
			end
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			pend_base_lo <= 16'd0;
			pend_base_hi <= 16'd0;
		end else begin
			if (pend_base_en_d1[0]) pend_base_lo[10:0]  <= flip_base_q[10:0];
			if (pend_base_en_d1[1]) begin
				pend_base_lo[15:11] <= flip_base_q[15:11];
				pend_base_hi[4:0]   <= flip_base_q[20:16];
			end
			if (pend_base_en_d1[2]) pend_base_hi[15:5]  <= flip_base_q[31:21];
		end
	end

	wire cur_base_en_0 = st_is_ready_b[0] && (frame_start || pend_imm);
	wire cur_base_en_1 = st_is_ready_b[1] && (frame_start || pend_imm);
	wire cur_base_en_2 = st_is_ready_b[2] && (frame_start || pend_imm);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			cur_base_lo <= 16'd0;
			cur_base_hi <= 16'd0;
		end else begin
			if (cur_base_en_0) cur_base_lo[10:0]  <= pend_base_lo[10:0];
			if (cur_base_en_1) begin
				cur_base_lo[15:11] <= pend_base_lo[15:11];
				cur_base_hi[5:0]   <= pend_base_hi[5:0];
			end
			if (cur_base_en_2) cur_base_hi[15:6]  <= pend_base_hi[15:6];
		end
	end

	wire req_line_en_lo = st_is_load_rl[0] && !req_valid_l0;
	wire req_line_en_hi = st_is_load_rl[1] && !req_valid_l1;
	wire unused_pb_en_unused = pend_base_en_0 ^ pend_base_en_lo ^ pend_base_en_hi;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			req_line_lo <= 14'd0;
		else if (req_line_en_lo)
			req_line_lo <= rq_line[13:0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			req_line_hi <= {(AW-14){1'b0}};
		else if (req_line_en_hi)
			req_line_hi <= rq_line[AW-1:14];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			taken <= 1'b0;
			taken_cancel <= 1'b0;
			err <= 1'b0;
			st <= S_IDLE;
			pend <= 1'b0;
			img_ok <= 1'b0;
			load_err <= 1'b0;
			rq_n <= {(NL_W + 1){1'b0}};
			wr_n <= {(NL_W + 1){1'b0}};
			wr_n_is_last <= 1'b0;
			up_w_is_last <= 1'b0;
			inflight <= 3'd0;
			up_w <= {WS{1'b0}};
			req_valid <= 1'b0;
			st_idle_m <= 3'b111;
			st_load_m <= 5'd0;
			st_is_load_b <= 10'd0;
			st_is_load_w <= 8'd0;
			st_is_load_f <= 4'd0;
			st_is_load_wr <= 3'd0;
			st_is_load_rl <= 2'd0;
			st_is_ready_b <= 3'd0;
			req_valid_l0 <= 1'b0;
			req_valid_l1 <= 1'b0;
			req_valid_rq <= 1'b0;
			up_w_last_b  <= 10'd0;
			for (irp = 0; irp < 11; irp = irp + 1)
				up_w_b[irp] <= {WS{1'b0}};
		end else begin
			taken <= 1'b0;
			taken_cancel <= 1'b0;
			err <= 1'b0;
			case ({take, rsp_read})
			2'b10: inflight <= infl_inc;
			2'b01: inflight <= infl_dec;
			default: ;
			endcase
			if (take) begin
				req_valid <= 1'b0;
				req_valid_l0 <= 1'b0;
				req_valid_l1 <= 1'b0;
				req_valid_rq <= 1'b0;
			end
			if (keep && rsp_error) begin
				load_err <= 1'b1;
				err <= 1'b1;
			end
			if (flip_valid) begin
				if (stop) begin
					taken <= 1'b1;
					taken_cancel <= 1'b1;
				end else begin
					pend <= 1'b1;
				end
			end
			if (dc_reset)
				img_ok <= 1'b0;
			case (st)
			S_IDLE:
				if (pend && stop) begin
					pend <= 1'b0;
					taken <= 1'b1;
					taken_cancel <= 1'b1;
				end else if (pend && dma_done) begin
					st <= S_LOAD;
					st_idle_m <= 3'd0;
					st_load_m <= 5'h1F;
					load_err <= 1'b0;
				end
			S_LOAD:
				if (stop) begin
					st <= S_DRAIN;
					st_load_m <= 5'd0;
					pend <= 1'b0;
					img_ok <= 1'b0;
					taken <= 1'b1;
					taken_cancel <= 1'b1;
				end else begin
					if (!req_valid && !rq_n[NL_W] && used_lt4_r) begin
						req_valid <= 1'b1;
					end
					if (mem_we_v[8] && up_w_is_last && wr_n_is_last) begin
						st <= S_READY;
						st_load_m <= 5'd0;
						st_is_ready_b <= 3'b111;
					end
				end
			S_READY:
				if (stop) begin
					st <= S_IDLE;
					st_idle_m <= 3'b111;
					st_is_ready_b <= 3'd0;
					pend <= 1'b0;
					img_ok <= 1'b0;
					taken <= 1'b1;
					taken_cancel <= 1'b1;
				end else if (frame_start || pend_imm) begin
					st <= S_IDLE;
					st_idle_m <= 3'b111;
					st_is_ready_b <= 3'd0;
					pend <= 1'b0;
					img_ok <= !load_err;
					taken <= 1'b1;
				end
			default:	/* S_DRAIN */
				if (idle) begin
					st <= S_IDLE;
					st_idle_m <= 3'b111;
				end
			endcase

			if (st_idle_m[0]) begin
				rq_n <= {(NL_W + 1){1'b0}};
			end else if (st_load_m[0] && !req_valid_rq && !rq_n[NL_W] && used_lt4_rq) begin
				rq_n <= rq_inc;
			end

			if (take || !st_load_m[4]) begin
				req_valid_l0 <= 1'b0;
				req_valid_l1 <= 1'b0;
			end else if (!req_valid_rq && !rq_n[NL_W] && used_lt4_rq) begin
				req_valid_l0 <= 1'b1;
				req_valid_l1 <= 1'b1;
			end

			if (take) begin
				req_valid_rq <= 1'b0;
			end else if (st_load_m[4] && !stop && !req_valid_rq && !rq_n[NL_W] && used_lt4_rq) begin
				req_valid_rq <= 1'b1;
			end

			if (st_idle_m[1]) begin
				wr_n <= {(NL_W + 1){1'b0}};
				wr_n_is_last <= (NLINES_M1 == 0);
			end else if (st_load_m[1] && mem_we_v[8] && up_w_is_last) begin
				wr_n <= wr_inc;
				wr_n_is_last <= (wr_n == NLINES_M2);
			end

			if (st_idle_m[2]) begin
				up_w <= {WS{1'b0}};
				up_w_is_last <= (WLAST == 0);
				up_w_last_b <= {10{(WLAST == 0)}};
			end else if (st_load_m[2]) begin
				if (mem_we_v[5]) begin
					up_w <= up_inc;
					up_w_is_last <= (WLAST == 0) ? 1'b1 : (up_w == WLAST_M1);
				end
				if (mem_we_v[8])
					up_w_last_b <= {10{(WLAST == 0) ? 1'b1 : (up_w == WLAST_M1)}};
			end

			if (!st_load_m[3]) begin
				st_is_load_b <= 10'd0;
				st_is_load_f <= 4'd0;
			end else begin
				st_is_load_b <= 10'h3FF;
				st_is_load_f <= 4'hF;
			end

			if (!st_load_m[4]) begin
				st_is_load_w  <= 8'd0;
				st_is_load_wr <= 3'd0;
			end else begin
				st_is_load_w  <= 8'hFF;
				st_is_load_wr <= 3'b111;
			end

			if (st_idle_m[2] && pend && dma_done)
				st_is_load_rl <= 2'b11;
			else if (!st_load_m[4])
				st_is_load_rl <= 2'd0;

			if (!st_is_load_wr[0]) begin
				for (irp = 0; irp < 4; irp = irp + 1)
					up_w_b[irp] <= {WS{1'b0}};
			end else if (mem_we_v[5]) begin
				up_w_b[0] <= up_inc; up_w_b[1] <= up_inc; up_w_b[2] <= up_inc; up_w_b[3] <= up_inc;
			end

			if (!st_is_load_wr[1]) begin
				for (irp = 4; irp < 8; irp = irp + 1)
					up_w_b[irp] <= {WS{1'b0}};
			end else if (mem_we_v[6]) begin
				up_w_b[4] <= up_inc; up_w_b[5] <= up_inc; up_w_b[6] <= up_inc; up_w_b[7] <= up_inc;
			end

			if (!st_is_load_wr[2]) begin
				for (irp = 8; irp < 11; irp = irp + 1)
					up_w_b[irp] <= {WS{1'b0}};
			end else if (mem_we_v[7]) begin
				up_w_b[8] <= up_inc; up_w_b[9] <= up_inc; up_w_b[10] <= up_inc;
			end
		end
	end

	/*
	 * Pipelined Blend Pipeline:
	 * Stage 0a: Coordinate calculation and RAM address register (Rule 4 address)
	 * Stage 0b: BRAM synchronous read (0 logic levels to RAM address)
	 * Stage 0c: Clean BRAM output register (0 logic levels from RAM DO)
	 * Stage 1:  Multiplier (am_mul LAT=1)
	 * Stage 1b: DSP output register (Rule 1: 0 LUTs after DSP)
	 * Stage 2a: Add a_t (Rule 1 Adder <= 1 LUT)
	 * Stage 2b: Add a_u and a_s (Rule 1 Adder <= 1 LUT)
	 * Stage 3a: Narrow s_vm (Rule 1 Sub <= 1 LUT)
	 * Stage 3b: Narrow a_nt (Rule 1 Add <= 1 LUT)
	 * Stage 3c: Narrow a_nu (Rule 1 Add <= 1 LUT)
	 * Output:   Mux & register to o_data
	 */
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] i_ready_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] o_valid_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] pipe_clr_pre;
	(* keep = "true", equivalent_register_removal = "no" *) reg [12:0] pipe_clr_d1;
	reg [3:0] flush_cnt;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] flush_busy_b;
	reg [5:0] used_credits, ofifo_cnt;
	reg [4:0] ofifo_wp0, ofifo_wp1, ofifo_wp2, ofifo_wp3;
	reg [4:0] ofifo_rp0, ofifo_rp1, ofifo_rp2, ofifo_rp3;
	wire [7:0] acc_v;
	genvar gacc;
	generate
		for (gacc = 0; gacc < 8; gacc = gacc + 1) begin : g_acc_v
			assign acc_v[gacc] = i_valid && i_ready_v[gacc];
		end
	endgenerate
	wire uc_ge18 = (used_credits >= 6'd18);
	wire i_ready_nxt = !pipe_clr && !pipe_clr_pre[1] && !pipe_clr_d1[11] && !uc_ge18;
	assign i_ready = i_ready_v[0];
	assign o_valid = o_valid_q[0];

	wire pipe_en = 1'b1;
	wire pe_s0a_pxl = acc_v[5], pe_s0a_pxh = acc_v[6], pe_s0a_ctl = 1'b1;
	wire pe_s0b_pxl = 1'b1, pe_s0b_pxh = 1'b1, pe_s0b_ctl = 1'b1;
	wire pe_s0c_pxl = 1'b1, pe_s0c_pxh = 1'b1, pe_s0c_ctl = 1'b1;
	wire pe_s1_pxl  = 1'b1, pe_s1_pxh  = 1'b1, pe_s1_c = 1'b1, pe_s1_ctl = 1'b1;
	wire pe_s1b_pxl = 1'b1, pe_s1b_pxh = 1'b1, pe_s1b_pa0 = 1'b1, pe_s1b_pa1 = 1'b1, pe_s1b_pa2 = 1'b1, pe_s1b_c = 1'b1, pe_s1b_ctl = 1'b1;
	wire pe_s2a_pxl = 1'b1, pe_s2a_pxh = 1'b1, pe_s2a_t0 = 1'b1, pe_s2a_t1 = 1'b1, pe_s2a_t2 = 1'b1, pe_s2a_c = 1'b1, pe_s2a_ctl = 1'b1;
	wire pe_s2b_pxl = 1'b1, pe_s2b_pxh = 1'b1, pe_s2b_u0 = 1'b1, pe_s2b_u1 = 1'b1, pe_s2b_u2 = 1'b1, pe_s2b_c = 1'b1, pe_s2b_ctl = 1'b1;
	wire pe_s2c_pxl = 1'b1, pe_s2c_pxh = 1'b1, pe_s2c_v = 1'b1, pe_s2c_ctl = 1'b1;
	wire pe_s3a_pxl = 1'b1, pe_s3a_pxh = 1'b1, pe_s3a_vm0 = 1'b1, pe_s3a_vm1 = 1'b1, pe_s3a_vm2 = 1'b1, pe_s3a_v = 1'b1, pe_s3a_ctl = 1'b1;
	wire pe_s3b_pxl = 1'b1, pe_s3b_pxh = 1'b1, pe_s3b_nt0 = 1'b1, pe_s3b_nt1 = 1'b1, pe_s3b_nt2 = 1'b1, pe_s3b_v = 1'b1, pe_s3b_ctl = 1'b1;

	/* Screen coordinate tracking */
	(* extract_reset = "no" *) reg [15:0] x, y;
	reg [15:0] pos_x, pos_y;
	reg [10:0] pos_x_hi_p1, pos_y_hi_p1;
	reg vis;

	wire [5:0] dx_lo, dy_lo;
	wire dx_bo, dy_bo;
	wire [15:0] x_inc, y_inc, x_last_w, x_last_m1_w;
	wire [10:0] pos_x_hi_p1_w, pos_y_hi_p1_w;
	reg [15:0] x_last, x_last_m1;
	reg x_last_is0, x_is_eol_r;
	wire [5:0] bl_co_unused;

	wire [3:0] x_n0, x_n1, x_n2, x_n3;
	wire [3:0] x_co_unused;
	wire [3:0] x_l_n0, x_l_n1, x_l_n2, x_l_n3, x_m_n0, x_m_n1, x_m_n2, x_m_n3;
	wire [7:0] xw_co_unused;
	am_sub #(.W(6))  s_dx_lo (.a(x[5:0]), .b(pos_x[5:0]), .bi(1'b0), .d(dx_lo), .bo(dx_bo));
	am_sub #(.W(6))  s_dy_lo (.a(y[5:0]), .b(pos_y[5:0]), .bi(1'b0), .d(dy_lo), .bo(dy_bo));
	am_add #(.W(11)) a_pxp1  (.a({pos[15], pos[15:6]}),   .b(11'd0), .ci(1'b1), .s(pos_x_hi_p1_w), .co(bl_co_unused[0]));
	am_add #(.W(11)) a_pyp1  (.a({pos[31], pos[31:22]}),  .b(11'd0), .ci(1'b1), .s(pos_y_hi_p1_w), .co(bl_co_unused[1]));
	am_add #(.W(16)) a_y     (.a(y), .b(16'd0), .ci(1'b1), .s(y_inc), .co(bl_co_unused[3]));
	am_add #(.W(4))  a_x_n0  (.a(x[3:0]),   .b(4'd0), .ci(1'b1), .s(x_n0), .co(x_co_unused[0]));
	am_add #(.W(4))  a_x_n1  (.a(x[7:4]),   .b(4'd0), .ci(1'b1), .s(x_n1), .co(x_co_unused[1]));
	am_add #(.W(4))  a_x_n2  (.a(x[11:8]),  .b(4'd0), .ci(1'b1), .s(x_n2), .co(x_co_unused[2]));
	am_add #(.W(4))  a_x_n3  (.a(x[15:12]), .b(4'd0), .ci(1'b1), .s(x_n3), .co(x_co_unused[3]));
	wire x_c4  = &x[3:0];
	wire x_c8  = x_c4 && (&x[7:4]);
	wire x_c12 = x_c8 && (&x[11:8]);
	assign x_inc = {x_c12 ? x_n3 : x[15:12], x_c8 ? x_n2 : x[11:8], x_c4 ? x_n1 : x[7:4], x_n0};
	am_sub #(.W(4)) s_w_n0 (.a(fb_width[3:0]),   .b(4'd1), .bi(1'b0), .d(x_l_n0), .bo(xw_co_unused[0]));
	am_sub #(.W(4)) s_w_n1 (.a(fb_width[7:4]),   .b(4'd1), .bi(1'b0), .d(x_l_n1), .bo(xw_co_unused[1]));
	am_sub #(.W(4)) s_w_n2 (.a(fb_width[11:8]),  .b(4'd1), .bi(1'b0), .d(x_l_n2), .bo(xw_co_unused[2]));
	am_sub #(.W(4)) s_w_n3 (.a(fb_width[15:12]), .b(4'd1), .bi(1'b0), .d(x_l_n3), .bo(xw_co_unused[3]));
	wire xw_b0 = ~(|fb_width[3:0]);
	wire xw_b1 = xw_b0 && ~(|fb_width[7:4]);
	wire xw_b2 = xw_b1 && ~(|fb_width[11:8]);
	assign x_last_w = {xw_b2 ? x_l_n3 : fb_width[15:12], xw_b1 ? x_l_n2 : fb_width[11:8], xw_b0 ? x_l_n1 : fb_width[7:4], x_l_n0};

	am_sub #(.W(4)) s_wm_n0 (.a(fb_width[3:0]),   .b(4'd2), .bi(1'b0), .d(x_m_n0), .bo(xw_co_unused[4]));
	am_sub #(.W(4)) s_wm_n1 (.a(fb_width[7:4]),   .b(4'd1), .bi(1'b0), .d(x_m_n1), .bo(xw_co_unused[5]));
	am_sub #(.W(4)) s_wm_n2 (.a(fb_width[11:8]),  .b(4'd1), .bi(1'b0), .d(x_m_n2), .bo(xw_co_unused[6]));
	am_sub #(.W(4)) s_wm_n3 (.a(fb_width[15:12]), .b(4'd1), .bi(1'b0), .d(x_m_n3), .bo(xw_co_unused[7]));
	wire xm_b0 = ~(|fb_width[3:1]);
	wire xm_b1 = xm_b0 && ~(|fb_width[7:4]);
	wire xm_b2 = xm_b1 && ~(|fb_width[11:8]);
	assign x_last_m1_w = {xm_b2 ? x_m_n3 : fb_width[15:12], xm_b1 ? x_m_n2 : fb_width[11:8], xm_b0 ? x_m_n1 : fb_width[7:4], x_m_n0};
	assign bl_co_unused[2] = (&x_co_unused[3:0]) ^ (&xw_co_unused);
	assign bl_co_unused[4] = (&x_co_unused[3:0]) ^ (&x_n0) ^ (&x_n1) ^ (&x_n2) ^ (&x_n3) ^
		(&x_l_n0) ^ (&x_l_n1) ^ (&x_l_n2) ^ (&x_l_n3) ^ (&x_m_n0) ^ (&x_m_n1) ^ (&x_m_n2) ^ (&x_m_n3) ^ (&xw_co_unused);
	assign bl_co_unused[5] = 1'b0;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			x_last     <= 16'd0;
			x_last_m1  <= 16'd0;
			x_last_is0 <= 1'b0;
		end else begin
			x_last     <= x_last_w;
			x_last_m1  <= x_last_m1_w;
			x_last_is0 <= ~(|(fb_width ^ 16'd1));
		end
	end
	reg cur_gate;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			cur_gate <= 1'b0;
		else if (pipe_clr_d1[12])
			cur_gate <= 1'b0;
		else
			cur_gate <= vis && img_ok && (st == S_IDLE);
	end
	wire dx_eq0 = ({1'b0, x[15:6]} == {pos_x[15], pos_x[15:6]});
	wire dx_eq1 = ({1'b0, x[15:6]} == pos_x_hi_p1);
	wire dy_eq0 = ({1'b0, y[15:6]} == {pos_y[15], pos_y[15:6]});
	wire dy_eq1 = ({1'b0, y[15:6]} == pos_y_hi_p1);

	wire x_eq_m1 = (x[3:0] == x_last_m1[3:0]) && (x[7:4] == x_last_m1[7:4]) &&
	               (x[11:8] == x_last_m1[11:8]) && (x[15:12] == x_last_m1[15:12]);
	wire x_is_eol = x_is_eol_r;

	/* Stage 0a: Register RAM read address (Rule 4: clean address) */
	reg st0a_valid;
	reg s0a_dx_bo, s0a_dx_eq0, s0a_dx_eq1;
	reg s0a_dy_bo, s0a_dy_eq0, s0a_dy_eq1;
	reg s0a_cur_gate;
	(* max_fanout = 16 *) reg [1:0] s0a_fmt;
	reg [15:0] s0a_px_lo, s0a_px_hi;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			vis <= 1'b0;
		else if (pipe_clr_d1[4])
			vis <= show;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			pos_x <= 16'd0;
		else begin
			if (pipe_clr_d1[3]) pos_x[12:0]  <= pos[12:0];
			if (pipe_clr_d1[4]) pos_x[15:13] <= pos[15:13];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			pos_x_hi_p1 <= 11'd0;
		else if (pipe_clr_d1[4])
			pos_x_hi_p1 <= pos_x_hi_p1_w;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			pos_y <= 16'd0;
		else begin
			if (pipe_clr_d1[5]) pos_y[14:0] <= pos[30:16];
			if (pipe_clr_d1[6]) pos_y[15]   <= pos[31];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			pos_y_hi_p1 <= 11'd0;
		else if (pipe_clr_d1[6])
			pos_y_hi_p1 <= pos_y_hi_p1_w;
	end

	wire pe_s0a_valid = pe_s0a_ctl && i_valid;
	wire pe_s0a_v_addr = pe_s0a_valid;
	wire pe_s0a_v_x = pe_s0a_valid;
	wire pe_s0a_v_y = pe_s0a_valid;
	wire pe_s0a_v_ctl = pe_s0a_valid;
	wire x_is_eol_x = x_is_eol;
	wire x_is_eol_y = x_is_eol;

	(* keep = "true", equivalent_register_removal = "no" *) reg x_is_eol_hi, x_is_eol_y0, x_is_eol_y1;
	reg [11:0] s0a_addr_lo, s0a_addr_hi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			x           <= 16'd0;
			x_is_eol_r  <= 1'b0;
			x_is_eol_hi <= 1'b0;
			x_is_eol_y0 <= 1'b0;
			x_is_eol_y1 <= 1'b0;
			y           <= 16'd0;
		end else begin
			if (pipe_clr_d1[0]) x[10:0] <= 11'd0;
			else if (acc_v[0])  x[10:0] <= x_is_eol_r ? 11'd0 : x_inc[10:0];

			if (pipe_clr_d1[1]) begin
				x[15:11]    <= 5'd0;
				x_is_eol_r  <= ~(|(fb_width ^ 16'd1));
				x_is_eol_hi <= ~(|(fb_width ^ 16'd1));
				x_is_eol_y0 <= ~(|(fb_width ^ 16'd1));
				x_is_eol_y1 <= ~(|(fb_width ^ 16'd1));
				y[2:0]      <= 3'd0;
			end else begin
				if (acc_v[1]) begin
					x[15:11]    <= x_is_eol_hi ? 5'd0 : x_inc[15:11];
					y[2:0]      <= x_is_eol_y0 ? y_inc[2:0] : y[2:0];
					x_is_eol_hi <= x_is_eol_hi ? x_last_is0 : x_eq_m1;
					x_is_eol_y0 <= x_is_eol_hi ? x_last_is0 : x_eq_m1;
					x_is_eol_y1 <= x_is_eol_hi ? x_last_is0 : x_eq_m1;
				end
				if (acc_v[0]) x_is_eol_r <= x_is_eol_r ? x_last_is0 : x_eq_m1;
			end

			if (pipe_clr_d1[2]) y[15:3] <= 13'd0;
			else begin
				if (acc_v[1] && x_is_eol_y0) y[9:3]   <= y_inc[9:3];
				if (acc_v[2] && x_is_eol_y1) y[15:10] <= y_inc[15:10];
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st0a_valid <= 1'b0;
		else if (pipe_clr)
			st0a_valid <= 1'b0;
		else
			st0a_valid <= acc_v[0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s0a_dx_bo    <= 1'b0;
			s0a_dx_eq0   <= 1'b0;
			s0a_dx_eq1   <= 1'b0;
			s0a_dy_bo    <= 1'b0;
			s0a_dy_eq0   <= 1'b0;
			s0a_dy_eq1   <= 1'b0;
			s0a_cur_gate <= 1'b0;
			s0a_fmt      <= 2'd0;
		end else begin
			if (pipe_clr_d1[12]) begin
				s0a_dx_bo    <= 1'b0;
				s0a_dx_eq0   <= 1'b0;
				s0a_dx_eq1   <= 1'b0;
				s0a_dy_bo    <= 1'b0;
				s0a_dy_eq0   <= 1'b0;
				s0a_dy_eq1   <= 1'b0;
				s0a_cur_gate <= 1'b0;
			end else if (acc_v[2]) begin
				s0a_dx_bo    <= dx_bo;
				s0a_dx_eq0   <= dx_eq0;
				s0a_dx_eq1   <= dx_eq1;
				s0a_dy_bo    <= dy_bo;
				s0a_dy_eq0   <= dy_eq0;
				s0a_dy_eq1   <= dy_eq1;
				s0a_cur_gate <= cur_gate;
			end
			if (pipe_clr_d1[3]) s0a_fmt <= 2'd0;
			else if (acc_v[3])   s0a_fmt <= format;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s0a_addr_lo <= 12'd0;
			s0a_addr_hi <= 12'd0;
		end else begin
			if (acc_v[3]) s0a_addr_lo <= {dy_lo, dx_lo};
			if (acc_v[4]) s0a_addr_hi <= {dy_lo, dx_lo};
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			s0a_px_lo <= 16'd0;
		else if (pe_s0a_pxl && i_valid)
			s0a_px_lo <= i_data[15:0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			s0a_px_hi <= 16'd0;
		else if (pe_s0a_pxh && i_valid)
			s0a_px_hi <= i_data[31:16];
	end

	/* Stage 0b: BRAM Synchronous Read (address is pure register s0a_addr) */
	reg [31:0] mem_q;
	reg st0b_valid, s0b_in;
	(* max_fanout = 16 *) reg [1:0] s0b_fmt;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] s0b_fmt_p0, s0b_fmt_p1, s0b_fmt_p2, s0b_fmt_p3;
	reg [15:0] s0b_px_lo, s0b_px_hi;

	always @(posedge clk) begin
		mem_q[2:0]   <= mem_b0[s0a_addr_lo];
		mem_q[5:3]   <= mem_b1[s0a_addr_lo];
		mem_q[8:6]   <= mem_b2[s0a_addr_lo];
		mem_q[11:9]  <= mem_b3[s0a_addr_lo];
		mem_q[14:12] <= mem_b4[s0a_addr_lo];
		mem_q[17:15] <= mem_b5[s0a_addr_hi];
		mem_q[20:18] <= mem_b6[s0a_addr_hi];
		mem_q[23:21] <= mem_b7[s0a_addr_hi];
		mem_q[26:24] <= mem_b8[s0a_addr_hi];
		mem_q[29:27] <= mem_b9[s0a_addr_hi];
		mem_q[31:30] <= mem_b10[s0a_addr_hi];
	end

	wire s0a_dx_in = s0a_dx_bo ? s0a_dx_eq1 : s0a_dx_eq0;
	wire s0a_dy_in = s0a_dy_bo ? s0a_dy_eq1 : s0a_dy_eq0;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st0b_valid <= 1'b0;
			s0b_in <= 1'b0;
			s0b_fmt <= 2'd0;
			s0b_fmt_p0 <= 2'd0; s0b_fmt_p1 <= 2'd0; s0b_fmt_p2 <= 2'd0; s0b_fmt_p3 <= 2'd0;
		end else if (pe_s0b_ctl) begin
			st0b_valid <= st0a_valid;
			s0b_in <= s0a_dx_in && s0a_dy_in && s0a_cur_gate;
			s0b_fmt <= s0a_fmt;
			s0b_fmt_p0 <= s0a_fmt; s0b_fmt_p1 <= s0a_fmt; s0b_fmt_p2 <= s0a_fmt; s0b_fmt_p3 <= s0a_fmt;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			s0b_px_lo <= 16'd0;
		else if (pe_s0b_pxl)
			s0b_px_lo <= s0a_px_lo;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			s0b_px_hi <= 16'd0;
		else if (pe_s0b_pxh)
			s0b_px_hi <= s0a_px_hi;
	end

	/* Stage 0c: Clean BRAM output register (0 logic levels from mem_q) */
	(* keep = "true" *) reg [23:0] q_direct;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] q_ca_lo0, q_ca_lo1, q_ca_lo2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] q_ca_mid0, q_ca_mid1, q_ca_mid2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] q_ca_hi0, q_ca_hi1, q_ca_hi2;
	reg st0c_valid, s0c_in;
	(* keep = "true" *) reg [1:0] s0c_fmt_p, s0c_fmt_c, s0c_fmt_st1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] s0c_fmt_c0, s0c_fmt_c1;
	reg [15:0] s0c_px_lo, s0c_px_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] s0c_mix_p_a, s0c_mix_p_b, s0c_mix_p_c;
	wire [7:0] s0b_r8 = {s0b_px_lo[15:11], s0b_px_lo[15:13]};
	wire [7:0] s0b_g8 = {s0b_px_lo[10:5], s0b_px_lo[10:9]};
	wire [7:0] s0b_b8 = {s0b_px_lo[4:0], s0b_px_lo[4:2]};
	wire [23:0] s0b_mix_p = {
		(s0b_fmt_p3 == 2'd2) ? s0b_r8[7:2]                   : s0b_px_hi[7:2],
		(s0b_fmt_p2 == 2'd2) ? {s0b_r8[1:0], s0b_g8[7:4]}    : {s0b_px_hi[1:0], s0b_px_lo[15:12]},
		(s0b_fmt_p1 == 2'd2) ? {s0b_g8[3:0], s0b_b8[7:6]}    : s0b_px_lo[11:6],
		(s0b_fmt_p0 == 2'd2) ? s0b_b8[5:0]                   : s0b_px_lo[5:0]
	};

	always @(posedge clk) begin
		q_direct  <= mem_q[23:0];
		q_ca_lo0  <= mem_q[26:24]; q_ca_lo1  <= mem_q[26:24]; q_ca_lo2  <= mem_q[26:24];
		q_ca_mid0 <= mem_q[29:27]; q_ca_mid1 <= mem_q[29:27]; q_ca_mid2 <= mem_q[29:27];
		q_ca_hi0  <= mem_q[31:30]; q_ca_hi1  <= mem_q[31:30]; q_ca_hi2  <= mem_q[31:30];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st0c_valid <= 1'b0;
			s0c_in <= 1'b0;
			s0c_fmt_p <= 2'd0;
			s0c_fmt_c <= 2'd0;
			s0c_fmt_st1 <= 2'd0;
			s0c_fmt_c0 <= 2'd0;
			s0c_fmt_c1 <= 2'd0;
		end else if (pe_s0c_ctl) begin
			st0c_valid <= st0b_valid;
			s0c_in <= s0b_in;
			s0c_fmt_p <= s0b_fmt;
			s0c_fmt_c <= s0b_fmt;
			s0c_fmt_st1 <= s0b_fmt;
			s0c_fmt_c0 <= s0b_fmt;
			s0c_fmt_c1 <= s0b_fmt;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			s0c_px_lo <= 16'd0;
		else if (pe_s0c_pxl)
			s0c_px_lo <= s0b_px_lo;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			s0c_px_hi <= 16'd0;
		else if (pe_s0c_pxh)
			s0c_px_hi <= s0b_px_hi;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s0c_mix_p_a <= 24'd0;
			s0c_mix_p_b <= 24'd0;
			s0c_mix_p_c <= 24'd0;
		end else begin
			s0c_mix_p_a <= s0b_mix_p;
			s0c_mix_p_b <= s0b_mix_p;
			s0c_mix_p_c <= s0b_mix_p;
		end
	end

	/* Stage 1: Mul (am_mul LAT=1; LAT=3 8x3+8x3+8x2 split under SYNTH_ASIC, LAT=2 DSP under SYNTH_KINTEX7) */
	wire [7:0] cb = q_direct[7:0], cg = q_direct[15:8], cr = q_direct[23:16];
	wire [23:0] mix_c = {
		(s0c_fmt_c1 == 2'd1) ? cb : cr,
		cg,
		(s0c_fmt_c0 == 2'd1) ? cr : cb
	};
	wire unused_s0c_fmt_p = &{1'b0, s0c_fmt_p, s0c_fmt_c};

	reg st1_valid, st1_in;
	reg [7:0] st1_c0, st1_c1, st1_c2;
	reg [15:0] st1_px_lo, st1_px_hi;
	(* max_fanout = 16 *) reg [1:0] st1_fmt;

	localparam CURSOR_MUL_LAT = 3;
	wire [2:0] not_ca_lo [0:2];
	wire [2:0] not_ca_mid [0:2];
	wire [1:0] not_ca_hi [0:2];
	assign not_ca_lo[0]  = ~q_ca_lo0;  assign not_ca_lo[1]  = ~q_ca_lo1;  assign not_ca_lo[2]  = ~q_ca_lo2;
	assign not_ca_mid[0] = ~q_ca_mid0; assign not_ca_mid[1] = ~q_ca_mid1; assign not_ca_mid[2] = ~q_ca_mid2;
	assign not_ca_hi[0]  = ~q_ca_hi0;  assign not_ca_hi[1]  = ~q_ca_hi1;  assign not_ca_hi[2]  = ~q_ca_hi2;

	wire [10:0] st1_pa_lo [0:2];
	wire [10:0] st1_pa_mid [0:2];
	reg  [9:0]  st1_pa_hi [0:2];
	wire [2:0]  pahi_co_un;
	genvar k;
	generate
	for (k = 0; k < 3; k = k + 1) begin : g_mul
		wire [7:0] p_a = s0c_mix_p_a[8*(2-k) +: 8];
		wire [7:0] p_b = s0c_mix_p_b[8*(2-k) +: 8];
		wire [7:0] p_c = s0c_mix_p_c[8*(2-k) +: 8];
		am_mul #(.AW(8), .BW(3), .SIGNED(0), .LAT(CURSOR_MUL_LAT)) m_pa_lo (
			.clk(clk), .en(1'b1), .a(p_a), .b(not_ca_lo[k]), .p(st1_pa_lo[k])
		);
		am_mul #(.AW(8), .BW(3), .SIGNED(0), .LAT(CURSOR_MUL_LAT)) m_pa_mid (
			.clk(clk), .en(1'b1), .a(p_b), .b(not_ca_mid[k]), .p(st1_pa_mid[k])
		);
		wire [9:0] hi_s1_w;
		am_add #(.W(10)) a_hi_s1 (
			.a(not_ca_hi[k][1] ? {1'b0, p_c, 1'b0} : 10'd0),
			.b(not_ca_hi[k][0] ? {2'b00, p_c} : 10'd0),
			.ci(1'b0), .s(hi_s1_w), .co(pahi_co_un[k])
		);
		reg [9:0] hi_s1, hi_s2;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				hi_s1 <= 10'd0; hi_s2 <= 10'd0; st1_pa_hi[k] <= 10'd0;
			end else begin
				hi_s1 <= hi_s1_w; hi_s2 <= hi_s1; st1_pa_hi[k] <= hi_s2;
			end
		end
	end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st1_valid <= 1'b0;
			st1_in <= 1'b0;
			st1_fmt <= 2'd0;
		end else if (pe_s1_ctl) begin
			st1_valid <= st0c_valid;
			st1_in <= s0c_in;
			st1_fmt <= s0c_fmt_st1;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st1_c0 <= 8'd0;
			st1_c1 <= 8'd0;
			st1_c2 <= 8'd0;
		end else if (pe_s1_c) begin
			st1_c0 <= mix_c[7:0];
			st1_c1 <= mix_c[15:8];
			st1_c2 <= mix_c[23:16];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st1_px_lo <= 16'd0;
		else if (pe_s1_pxl)
			st1_px_lo <= s0c_px_lo;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st1_px_hi <= 16'd0;
		else if (pe_s1_pxh)
			st1_px_hi <= s0c_px_hi;
	end

	/* Stage 1b/1c: Register DSP outputs (or align LAT=3 CSA+CPA under SYNTH_ASIC) */
	reg [7:0] st1b_c0, st1b_c1, st1b_c2;
	reg [15:0] st1b_px_lo, st1b_px_hi;
	reg st1b_valid, st1b_in;
	reg [1:0] st1b_fmt;

	reg [7:0] st1c_c0, st1c_c1, st1c_c2;
	reg [15:0] st1c_px_lo, st1c_px_hi;
	reg st1c_valid, st1c_in;
	reg [1:0] st1c_fmt;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st1b_valid <= 1'b0;
			st1b_in <= 1'b0;
			st1b_fmt <= 2'd0;
			st1c_valid <= 1'b0;
			st1c_in <= 1'b0;
			st1c_fmt <= 2'd0;
		end else begin
			st1b_valid <= st1_valid;
			st1b_in <= st1_in;
			st1b_fmt <= st1_fmt;
			st1c_valid <= st1b_valid;
			st1c_in <= st1b_in;
			st1c_fmt <= st1b_fmt;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st1b_c0 <= 8'd0; st1b_c1 <= 8'd0; st1b_c2 <= 8'd0;
			st1c_c0 <= 8'd0; st1c_c1 <= 8'd0; st1c_c2 <= 8'd0;
		end else begin
			st1b_c0 <= st1_c0; st1b_c1 <= st1_c1; st1b_c2 <= st1_c2;
			st1c_c0 <= st1b_c0; st1c_c1 <= st1b_c1; st1c_c2 <= st1b_c2;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st1b_px_lo <= 16'd0;
			st1c_px_lo <= 16'd0;
		end else begin
			st1b_px_lo <= st1_px_lo;
			st1c_px_lo <= st1b_px_lo;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st1b_px_hi <= 16'd0;
			st1c_px_hi <= 16'd0;
		end else begin
			st1b_px_hi <= st1_px_hi;
			st1c_px_hi <= st1b_px_hi;
		end
	end

	/* Stage 1d/1e: Combine split 8x3+8x3+8x2 partial products (<= 10 cmos3 each) */
	wire [13:0] st1d_palomid_w [0:2];
	wire [2:0] p1d_co_un, p1e_co_un;
	genvar kp;
	generate
		for (kp = 0; kp < 3; kp = kp + 1) begin : g_pa_comb
			wire [7:0] lm_mid;
			wire lm_c11;
			wire [2:0] lm_hi_p1;
			am_add #(.W(8)) a_lm_m (.a(st1_pa_lo[kp][10:3]), .b(st1_pa_mid[kp][7:0]),  .ci(1'b0), .s(lm_mid),   .co(lm_c11));
			am_add #(.W(3)) a_lm_h (.a(st1_pa_mid[kp][10:8]), .b(3'd0),                .ci(1'b1), .s(lm_hi_p1), .co(p1d_co_un[kp]));
			assign st1d_palomid_w[kp] = {lm_c11 ? lm_hi_p1 : st1_pa_mid[kp][10:8], lm_mid, st1_pa_lo[kp][2:0]};
		end
	endgenerate
	reg [13:0] st1d_palomid0, st1d_palomid1, st1d_palomid2;
	reg [9:0] st1d_pahi0, st1d_pahi1, st1d_pahi2;
	reg [7:0] st1d_c0, st1d_c1, st1d_c2;
	reg [15:0] st1d_px_lo, st1d_px_hi;
	reg st1d_valid, st1d_in;
	reg [1:0] st1d_fmt;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st1d_palomid0 <= 14'd0; st1d_palomid1 <= 14'd0; st1d_palomid2 <= 14'd0;
			st1d_pahi0 <= 10'd0; st1d_pahi1 <= 10'd0; st1d_pahi2 <= 10'd0;
			st1d_c0 <= 8'd0; st1d_c1 <= 8'd0; st1d_c2 <= 8'd0;
			st1d_px_lo <= 16'd0; st1d_px_hi <= 16'd0;
			st1d_valid <= 1'b0; st1d_in <= 1'b0; st1d_fmt <= 2'd0;
		end else begin
			st1d_palomid0 <= st1d_palomid_w[0]; st1d_palomid1 <= st1d_palomid_w[1]; st1d_palomid2 <= st1d_palomid_w[2];
			st1d_pahi0 <= st1_pa_hi[0]; st1d_pahi1 <= st1_pa_hi[1]; st1d_pahi2 <= st1_pa_hi[2];
			st1d_c0 <= st1c_c0; st1d_c1 <= st1c_c1; st1d_c2 <= st1c_c2;
			st1d_px_lo <= st1c_px_lo; st1d_px_hi <= st1c_px_hi;
			st1d_valid <= st1c_valid; st1d_in <= st1c_in; st1d_fmt <= st1c_fmt;
		end
	end

	wire [15:0] st1e_pa_w [0:2];
	wire [13:0] st1d_lm_arr [0:2];
	wire [9:0]  st1d_hi_arr [0:2];
	assign st1d_lm_arr[0] = st1d_palomid0; assign st1d_lm_arr[1] = st1d_palomid1; assign st1d_lm_arr[2] = st1d_palomid2;
	assign st1d_hi_arr[0] = st1d_pahi0;    assign st1d_hi_arr[1] = st1d_pahi1;    assign st1d_hi_arr[2] = st1d_pahi2;
	generate
		for (kp = 0; kp < 3; kp = kp + 1) begin : g_pa_comb2
			wire [7:0] fn_mid;
			wire fn_c14;
			wire [1:0] fn_hi_p1;
			am_add #(.W(8)) a_fn_m (.a(st1d_lm_arr[kp][13:6]), .b(st1d_hi_arr[kp][7:0]), .ci(1'b0), .s(fn_mid),   .co(fn_c14));
			am_add #(.W(2)) a_fn_h (.a(st1d_hi_arr[kp][9:8]),  .b(2'd0),                  .ci(1'b1), .s(fn_hi_p1), .co(p1e_co_un[kp]));
			assign st1e_pa_w[kp] = {fn_c14 ? fn_hi_p1 : st1d_hi_arr[kp][9:8], fn_mid, st1d_lm_arr[kp][5:0]};
		end
	endgenerate
	reg [15:0] st1e_pa0, st1e_pa1, st1e_pa2;
	reg [7:0] st1e_c0, st1e_c1, st1e_c2;
	reg [15:0] st1e_px_lo, st1e_px_hi;
	reg st1e_valid, st1e_in;
	reg [1:0] st1e_fmt;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st1e_pa0 <= 16'd0; st1e_pa1 <= 16'd0; st1e_pa2 <= 16'd0;
			st1e_c0 <= 8'd0; st1e_c1 <= 8'd0; st1e_c2 <= 8'd0;
			st1e_px_lo <= 16'd0; st1e_px_hi <= 16'd0;
			st1e_valid <= 1'b0; st1e_in <= 1'b0; st1e_fmt <= 2'd0;
		end else begin
			st1e_pa0 <= st1e_pa_w[0]; st1e_pa1 <= st1e_pa_w[1]; st1e_pa2 <= st1e_pa_w[2];
			st1e_c0 <= st1d_c0; st1e_c1 <= st1d_c1; st1e_c2 <= st1d_c2;
			st1e_px_lo <= st1d_px_lo; st1e_px_hi <= st1d_px_hi;
			st1e_valid <= st1d_valid; st1e_in <= st1d_in; st1e_fmt <= st1d_fmt;
		end
	end

	wire [15:0] st2a_pa0 = st1e_pa0;
	wire [15:0] st2a_pa1 = st1e_pa1;
	wire [15:0] st2a_pa2 = st1e_pa2;
	wire [7:0]  st2a_in_c0 = st1e_c0, st2a_in_c1 = st1e_c1, st2a_in_c2 = st1e_c2;
	wire [15:0] st2a_in_px_lo = st1e_px_lo, st2a_in_px_hi = st1e_px_hi;
	wire        st2a_in_valid = st1e_valid, st2a_in_in = st1e_in;
	wire [1:0]  st2a_in_fmt = st1e_fmt;
	wire unused_pe_s1b_pa = &{1'b0, pe_s1b_pa0, pe_s1b_pa1, pe_s1b_pa2};

	/* Stage 2a: Add a_t (t = pa + 128) */
	wire [15:0] st2a_t_wire [0:2];
	wire [2:0] t_co_unused;
	am_add #(.W(16)) a_t0 (.a(st2a_pa0), .b(16'd128), .ci(1'b0), .s(st2a_t_wire[0]), .co(t_co_unused[0]));
	am_add #(.W(16)) a_t1 (.a(st2a_pa1), .b(16'd128), .ci(1'b0), .s(st2a_t_wire[1]), .co(t_co_unused[1]));
	am_add #(.W(16)) a_t2 (.a(st2a_pa2), .b(16'd128), .ci(1'b0), .s(st2a_t_wire[2]), .co(t_co_unused[2]));

	reg [15:0] st2a_t0, st2a_t1, st2a_t2;
	reg [7:0] st2a_c0, st2a_c1, st2a_c2;
	reg [15:0] st2a_px_lo, st2a_px_hi;
	reg st2a_valid, st2a_in;
	reg [1:0] st2a_fmt;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st2a_valid <= 1'b0;
			st2a_in <= 1'b0;
			st2a_fmt <= 2'd0;
		end else if (pe_s2a_ctl) begin
			st2a_valid <= st2a_in_valid;
			st2a_in <= st2a_in_in;
			st2a_fmt <= st2a_in_fmt;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2a_t0 <= 16'd0;
		else if (pe_s2a_t0)
			st2a_t0 <= st2a_t_wire[0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2a_t1 <= 16'd0;
		else if (pe_s2a_t1)
			st2a_t1 <= st2a_t_wire[1];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2a_t2 <= 16'd0;
		else if (pe_s2a_t2)
			st2a_t2 <= st2a_t_wire[2];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st2a_c0 <= 8'd0;
			st2a_c1 <= 8'd0;
			st2a_c2 <= 8'd0;
		end else if (pe_s2a_c) begin
			st2a_c0 <= st2a_in_c0;
			st2a_c1 <= st2a_in_c1;
			st2a_c2 <= st2a_in_c2;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2a_px_lo <= 16'd0;
		else if (pe_s2a_pxl)
			st2a_px_lo <= st2a_in_px_lo;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2a_px_hi <= 16'd0;
		else if (pe_s2a_pxh)
			st2a_px_hi <= st2a_in_px_hi;
	end

	/* Stage 2b: Add a_u (u = t + (t >> 8)) */
	wire [15:0] st2b_u_wire [0:2];
	wire [2:0] u_co_unused;
	am_add #(.W(16)) a_u0 (.a(st2a_t0), .b({8'd0, st2a_t0[15:8]}), .ci(1'b0), .s(st2b_u_wire[0]), .co(u_co_unused[0]));
	am_add #(.W(16)) a_u1 (.a(st2a_t1), .b({8'd0, st2a_t1[15:8]}), .ci(1'b0), .s(st2b_u_wire[1]), .co(u_co_unused[1]));
	am_add #(.W(16)) a_u2 (.a(st2a_t2), .b({8'd0, st2a_t2[15:8]}), .ci(1'b0), .s(st2b_u_wire[2]), .co(u_co_unused[2]));

	reg [15:0] st2b_u0, st2b_u1, st2b_u2;
	reg [7:0] st2b_c0, st2b_c1, st2b_c2;
	reg [15:0] st2b_px_lo, st2b_px_hi;
	reg st2b_valid, st2b_in;
	reg [1:0] st2b_fmt;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st2b_valid <= 1'b0;
			st2b_in <= 1'b0;
			st2b_fmt <= 2'd0;
		end else if (pe_s2b_ctl) begin
			st2b_valid <= st2a_valid;
			st2b_in <= st2a_in;
			st2b_fmt <= st2a_fmt;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2b_u0 <= 16'd0;
		else if (pe_s2b_u0)
			st2b_u0 <= st2b_u_wire[0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2b_u1 <= 16'd0;
		else if (pe_s2b_u1)
			st2b_u1 <= st2b_u_wire[1];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2b_u2 <= 16'd0;
		else if (pe_s2b_u2)
			st2b_u2 <= st2b_u_wire[2];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st2b_c0 <= 8'd0;
			st2b_c1 <= 8'd0;
			st2b_c2 <= 8'd0;
		end else if (pe_s2b_c) begin
			st2b_c0 <= st2a_c0;
			st2b_c1 <= st2a_c1;
			st2b_c2 <= st2a_c2;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2b_px_lo <= 16'd0;
		else if (pe_s2b_pxl)
			st2b_px_lo <= st2a_px_lo;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2b_px_hi <= 16'd0;
		else if (pe_s2b_pxh)
			st2b_px_hi <= st2a_px_hi;
	end

	/* Stage 2c: Add a_s (sum = c + u[15:8]) */
	wire [8:0] st2c_sum_wire [0:2];
	am_add #(.W(8)) a_s0 (.a(st2b_c2), .b(st2b_u0[15:8]), .ci(1'b0), .s(st2c_sum_wire[0][7:0]), .co(st2c_sum_wire[0][8]));
	am_add #(.W(8)) a_s1 (.a(st2b_c1), .b(st2b_u1[15:8]), .ci(1'b0), .s(st2c_sum_wire[1][7:0]), .co(st2c_sum_wire[1][8]));
	am_add #(.W(8)) a_s2 (.a(st2b_c0), .b(st2b_u2[15:8]), .ci(1'b0), .s(st2c_sum_wire[2][7:0]), .co(st2c_sum_wire[2][8]));

	reg [7:0] st2c_v0, st2c_v1, st2c_v2;
	reg [15:0] st2c_px_lo, st2c_px_hi;
	reg st2c_valid, st2c_in;
	reg [1:0] st2c_fmt;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st2c_valid <= 1'b0;
			st2c_in <= 1'b0;
			st2c_fmt <= 2'd0;
		end else if (pe_s2c_ctl) begin
			st2c_valid <= st2b_valid;
			st2c_in <= st2b_in;
			st2c_fmt <= st2b_fmt;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st2c_v0 <= 8'd0;
			st2c_v1 <= 8'd0;
			st2c_v2 <= 8'd0;
		end else if (pe_s2c_v) begin
			st2c_v0 <= st2c_sum_wire[0][8] ? 8'hFF : st2c_sum_wire[0][7:0];
			st2c_v1 <= st2c_sum_wire[1][8] ? 8'hFF : st2c_sum_wire[1][7:0];
			st2c_v2 <= st2c_sum_wire[2][8] ? 8'hFF : st2c_sum_wire[2][7:0];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2c_px_lo <= 16'd0;
		else if (pe_s2c_pxl)
			st2c_px_lo <= st2b_px_lo;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st2c_px_hi <= 16'd0;
		else if (pe_s2c_pxh)
			st2c_px_hi <= st2b_px_hi;
	end

	/* Stage 3a: Narrow s_vm (vm = v*31 or v*63) */
	wire [15:0] st3a_vm_wire [0:2];
	wire [2:0] vm_bo_unused;
	am_sub #(.W(16)) s_vm0 (.a({3'd0, st2c_v0, 5'd0}), .b({8'd0, st2c_v0}), .bi(1'b0), .d(st3a_vm_wire[0]), .bo(vm_bo_unused[0]));
	am_sub #(.W(16)) s_vm1 (.a({2'd0, st2c_v1, 6'd0}), .b({8'd0, st2c_v1}), .bi(1'b0), .d(st3a_vm_wire[1]), .bo(vm_bo_unused[1]));
	am_sub #(.W(16)) s_vm2 (.a({3'd0, st2c_v2, 5'd0}), .b({8'd0, st2c_v2}), .bi(1'b0), .d(st3a_vm_wire[2]), .bo(vm_bo_unused[2]));

	reg [15:0] st3a_vm0, st3a_vm1, st3a_vm2;
	reg [7:0] st3a_v0, st3a_v1, st3a_v2;
	reg [15:0] st3a_px_lo, st3a_px_hi;
	reg st3a_valid, st3a_in;
	reg [1:0] st3a_fmt;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st3a_valid <= 1'b0;
			st3a_in <= 1'b0;
			st3a_fmt <= 2'd0;
		end else if (pe_s3a_ctl) begin
			st3a_valid <= st2c_valid;
			st3a_in <= st2c_in;
			st3a_fmt <= st2c_fmt;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st3a_vm0 <= 16'd0;
		else if (pe_s3a_vm0)
			st3a_vm0 <= st3a_vm_wire[0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st3a_vm1 <= 16'd0;
		else if (pe_s3a_vm1)
			st3a_vm1 <= st3a_vm_wire[1];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st3a_vm2 <= 16'd0;
		else if (pe_s3a_vm2)
			st3a_vm2 <= st3a_vm_wire[2];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st3a_v0 <= 8'd0;
			st3a_v1 <= 8'd0;
			st3a_v2 <= 8'd0;
		end else if (pe_s3a_v) begin
			st3a_v0 <= st2c_v0;
			st3a_v1 <= st2c_v1;
			st3a_v2 <= st2c_v2;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st3a_px_lo <= 16'd0;
		else if (pe_s3a_pxl)
			st3a_px_lo <= st2c_px_lo;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st3a_px_hi <= 16'd0;
		else if (pe_s3a_pxh)
			st3a_px_hi <= st2c_px_hi;
	end

	/* Stage 3b: Narrow a_nt (nt = vm + 128) */
	wire [15:0] st3b_nt_wire [0:2];
	wire [2:0] nt_co_unused;
	am_add #(.W(16)) a_nt0 (.a(st3a_vm0), .b(16'd128), .ci(1'b0), .s(st3b_nt_wire[0]), .co(nt_co_unused[0]));
	am_add #(.W(16)) a_nt1 (.a(st3a_vm1), .b(16'd128), .ci(1'b0), .s(st3b_nt_wire[1]), .co(nt_co_unused[1]));
	am_add #(.W(16)) a_nt2 (.a(st3a_vm2), .b(16'd128), .ci(1'b0), .s(st3b_nt_wire[2]), .co(nt_co_unused[2]));

	reg [15:0] st3b_nt0, st3b_nt1, st3b_nt2;
	reg [7:0] st3b_v0, st3b_v1, st3b_v2;
	reg [15:0] st3b_px_lo, st3b_px_hi;
	reg st3b_valid, st3b_in;
	reg [1:0] st3b_fmt;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] st3b_fmt_lo0, st3b_fmt_lo1, st3b_fmt_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] st3b_in_v;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st3b_valid <= 1'b0;
			st3b_in <= 1'b0;
			st3b_fmt <= 2'd0;
			st3b_fmt_lo0 <= 2'd0; st3b_fmt_lo1 <= 2'd0; st3b_fmt_hi <= 2'd0;
			st3b_in_v <= 6'd0;
		end else if (pe_s3b_ctl) begin
			st3b_valid <= st3a_valid;
			st3b_in <= st3a_in;
			st3b_fmt <= st3a_fmt;
			st3b_fmt_lo0 <= st3a_fmt; st3b_fmt_lo1 <= st3a_fmt; st3b_fmt_hi <= st3a_fmt;
			st3b_in_v <= {6{st3a_in}};
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st3b_nt0 <= 16'd0;
		else if (pe_s3b_nt0)
			st3b_nt0 <= st3b_nt_wire[0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st3b_nt1 <= 16'd0;
		else if (pe_s3b_nt1)
			st3b_nt1 <= st3b_nt_wire[1];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st3b_nt2 <= 16'd0;
		else if (pe_s3b_nt2)
			st3b_nt2 <= st3b_nt_wire[2];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st3b_v0 <= 8'd0;
			st3b_v1 <= 8'd0;
			st3b_v2 <= 8'd0;
		end else if (pe_s3b_v) begin
			st3b_v0 <= st3a_v0;
			st3b_v1 <= st3a_v1;
			st3b_v2 <= st3a_v2;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st3b_px_lo <= 16'd0;
		else if (pe_s3b_pxl)
			st3b_px_lo <= st3a_px_lo;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			st3b_px_hi <= 16'd0;
		else if (pe_s3b_pxh)
			st3b_px_hi <= st3a_px_hi;
	end

	/* Stage 3c: Narrow a_nu (nu = nt + (nt >> 8)) */
	wire [15:0] st3c_nu_wire [0:2];
	wire [2:0] nu_co_unused;
	am_add #(.W(16)) a_nu0 (.a(st3b_nt0), .b({8'd0, st3b_nt0[15:8]}), .ci(1'b0), .s(st3c_nu_wire[0]), .co(nu_co_unused[0]));
	am_add #(.W(16)) a_nu1 (.a(st3b_nt1), .b({8'd0, st3b_nt1[15:8]}), .ci(1'b0), .s(st3c_nu_wire[1]), .co(nu_co_unused[1]));
	am_add #(.W(16)) a_nu2 (.a(st3b_nt2), .b({8'd0, st3b_nt2[15:8]}), .ci(1'b0), .s(st3c_nu_wire[2]), .co(nu_co_unused[2]));

	wire [5:0] st3c_r5 = st3c_nu_wire[0][13:8];
	wire [5:0] st3c_g6 = st3c_nu_wire[1][13:8];
	wire [5:0] st3c_b5 = st3c_nu_wire[2][13:8];
	wire [23:0] mixed = {st3b_v0, st3b_v1, st3b_v2};

	/* Stage 3c: Register UNORM results before blending mux (keeps <=10 cmos3) */
	reg [4:0] st3c_r5_q, st3c_b5_q;
	reg [5:0] st3c_g6_q;
	reg [23:0] st3c_mixed_q;
	reg [15:0] st3c_px_lo_q, st3c_px_hi_q;
	reg [5:0] st3c_in_v_q;
	reg [1:0] st3c_fmt_lo0_q, st3c_fmt_lo1_q, st3c_fmt_hi_q;
	reg st3c_valid_q;
	always @(posedge clk) begin
		st3c_r5_q      <= st3c_r5[4:0];
		st3c_g6_q      <= st3c_g6;
		st3c_b5_q      <= st3c_b5[4:0];
		st3c_mixed_q   <= mixed;
		st3c_px_lo_q   <= st3b_px_lo;
		st3c_px_hi_q   <= st3b_px_hi;
		st3c_in_v_q    <= st3b_in_v;
		st3c_fmt_lo0_q <= st3b_fmt_lo0;
		st3c_fmt_lo1_q <= st3b_fmt_lo1;
		st3c_fmt_hi_q  <= st3b_fmt_hi;
	end

	wire [15:0] nxt_out_data_lo, nxt_out_data_hi;
	wire [15:0] blended_lo = {
		(st3c_fmt_lo1_q == 2'd2) ? {st3c_r5_q, st3c_g6_q[5:3]} : st3c_mixed_q[15:8],
		(st3c_fmt_lo0_q == 2'd2) ? {st3c_g6_q[2:0], st3c_b5_q} : st3c_mixed_q[7:0]
	};
	wire [15:0] blended_hi = {
		st3c_px_hi_q[15:8],
		(st3c_fmt_hi_q == 2'd2) ? st3c_px_hi_q[7:0] : st3c_mixed_q[23:16]
	};
	assign nxt_out_data_lo = {
		st3c_in_v_q[2] ? blended_lo[15:11] : st3c_px_lo_q[15:11],
		st3c_in_v_q[1] ? blended_lo[10:5]  : st3c_px_lo_q[10:5],
		st3c_in_v_q[0] ? blended_lo[4:0]   : st3c_px_lo_q[4:0]
	};
	assign nxt_out_data_hi = {
		st3c_in_v_q[5] ? blended_hi[15:11] : st3c_px_hi_q[15:11],
		st3c_in_v_q[4] ? blended_hi[10:5]  : st3c_px_hi_q[10:5],
		st3c_in_v_q[3] ? blended_hi[4:0]   : st3c_px_hi_q[4:0]
	};
	wire unused_st3b_ctl = &{1'b0, st3b_fmt, st3b_in};

	/* Stage 3d: Register final pixel and write-enables before obank SRAM write (0 logic levels on WR_DATA/WR_EN) */
	reg [15:0] st3d_out_data_lo, st3d_out_data_hi;
	reg [15:0] st3e_out_data_lo, st3e_out_data_hi;
	reg ofifo_we0_q, ofifo_we1_q, ofifo_we2_q, ofifo_we3_q, ofifo_wr_c_q;
	always @(posedge clk) begin
		st3d_out_data_lo <= nxt_out_data_lo;
		st3d_out_data_hi <= nxt_out_data_hi;
		st3e_out_data_lo <= st3d_out_data_lo;
		st3e_out_data_hi <= st3d_out_data_hi;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] st3b_valid_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] st3d_valid_b;
	reg [7:0] obank0 [0:31];
	reg [7:0] obank1 [0:31];
	reg [7:0] obank2 [0:31];
	reg [7:0] obank3 [0:31];
	wire ofifo_we0 = ofifo_we0_q;
	wire ofifo_we1 = ofifo_we1_q;
	wire ofifo_we2 = ofifo_we2_q;
	wire ofifo_we3 = ofifo_we3_q;
	wire ofifo_wr_c = ofifo_wr_c_q;
	wire ofifo_pop0 = o_valid_q[0] && o_ready && !pipe_clr;
	wire ofifo_pop1 = o_valid_q[1] && o_ready && !pipe_clr;
	wire ofifo_pop2 = o_valid_q[2] && o_ready && !pipe_clr;
	wire [3:0] fc_dec;
	wire [5:0] ocnt_inc, ocnt_dec, uc_inc, uc_dec;
	wire [4:0] owp_inc0, owp_inc1, owp_inc2, owp_inc3;
	wire [4:0] orp_inc0, orp_inc1, orp_inc2, orp_inc3;
	wire [12:0] ofifo_co_un;
	am_sub #(.W(4)) s_fc   (.a(flush_cnt),    .b(4'd0), .bi(1'b1), .d(fc_dec),   .bo(ofifo_co_un[0]));
	am_add #(.W(6)) a_ocnt (.a(ofifo_cnt),    .b(6'd0), .ci(1'b1), .s(ocnt_inc), .co(ofifo_co_un[1]));
	am_sub #(.W(6)) s_ocnt (.a(ofifo_cnt),    .b(6'd0), .bi(1'b1), .d(ocnt_dec), .bo(ofifo_co_un[2]));
	am_add #(.W(6)) a_uc   (.a(used_credits), .b(6'd0), .ci(1'b1), .s(uc_inc),   .co(ofifo_co_un[3]));
	am_sub #(.W(6)) s_uc   (.a(used_credits), .b(6'd0), .bi(1'b1), .d(uc_dec),   .bo(ofifo_co_un[4]));
	am_add #(.W(5)) a_ow0  (.a(ofifo_wp0),    .b(5'd0), .ci(1'b1), .s(owp_inc0), .co(ofifo_co_un[5]));
	am_add #(.W(5)) a_ow1  (.a(ofifo_wp1),    .b(5'd0), .ci(1'b1), .s(owp_inc1), .co(ofifo_co_un[6]));
	am_add #(.W(5)) a_ow2  (.a(ofifo_wp2),    .b(5'd0), .ci(1'b1), .s(owp_inc2), .co(ofifo_co_un[7]));
	am_add #(.W(5)) a_ow3  (.a(ofifo_wp3),    .b(5'd0), .ci(1'b1), .s(owp_inc3), .co(ofifo_co_un[8]));
	am_add #(.W(5)) a_or0  (.a(ofifo_rp0),    .b(5'd0), .ci(1'b1), .s(orp_inc0), .co(ofifo_co_un[9]));
	am_add #(.W(5)) a_or1  (.a(ofifo_rp1),    .b(5'd0), .ci(1'b1), .s(orp_inc1), .co(ofifo_co_un[10]));
	am_add #(.W(5)) a_or2  (.a(ofifo_rp2),    .b(5'd0), .ci(1'b1), .s(orp_inc2), .co(ofifo_co_un[11]));
	am_add #(.W(5)) a_or3  (.a(ofifo_rp3),    .b(5'd0), .ci(1'b1), .s(orp_inc3), .co(ofifo_co_un[12]));

	always @(posedge clk) begin
		if (ofifo_we0) obank0[ofifo_wp0] <= st3e_out_data_lo[7:0];
		if (ofifo_we1) obank1[ofifo_wp1] <= st3e_out_data_lo[15:8];
		if (ofifo_we2) obank2[ofifo_wp2] <= st3e_out_data_hi[7:0];
		if (ofifo_we3) obank3[ofifo_wp3] <= st3e_out_data_hi[15:8];
	end
	assign o_data = {obank3[ofifo_rp3], obank2[ofifo_rp2], obank1[ofifo_rp1], obank0[ofifo_rp0]};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			i_ready_v    <= 8'd0;
			o_valid_q    <= 3'd0;
			pipe_clr_pre <= 2'd0;
			pipe_clr_d1  <= 12'd0;
			flush_cnt    <= 4'd0;
			flush_busy_b <= 5'd0;
			st3b_valid_b <= 5'd0;
			st3c_valid_q <= 1'b0;
			st3d_valid_b <= 5'd0;
			ofifo_we0_q  <= 1'b0;
			ofifo_we1_q  <= 1'b0;
			ofifo_we2_q  <= 1'b0;
			ofifo_we3_q  <= 1'b0;
			ofifo_wr_c_q <= 1'b0;
			used_credits <= 6'd0;
			ofifo_cnt    <= 6'd0;
			ofifo_wp0 <= 5'd0; ofifo_wp1 <= 5'd0; ofifo_wp2 <= 5'd0; ofifo_wp3 <= 5'd0;
			ofifo_rp0 <= 5'd0; ofifo_rp1 <= 5'd0; ofifo_rp2 <= 5'd0; ofifo_rp3 <= 5'd0;
		end else begin
			i_ready_v    <= {8{i_ready_nxt}};
			pipe_clr_pre <= {2{pipe_clr}};
			pipe_clr_d1[6:0]  <= {7{pipe_clr_pre[0]}};
			pipe_clr_d1[12:7] <= {6{pipe_clr_pre[1]}};
			st3b_valid_b <= {5{st3a_valid}};
			st3c_valid_q <= st3b_valid_b[4];
			st3d_valid_b <= {5{st3c_valid_q}};
			ofifo_we0_q  <= st3d_valid_b[0] && !flush_busy_b[0];
			ofifo_we1_q  <= st3d_valid_b[1] && !flush_busy_b[1];
			ofifo_we2_q  <= st3d_valid_b[2] && !flush_busy_b[2];
			ofifo_we3_q  <= st3d_valid_b[3] && !flush_busy_b[3];
			ofifo_wr_c_q <= st3d_valid_b[4] && !flush_busy_b[4];

			if (pipe_clr_pre[0]) begin
				flush_cnt    <= 4'd15;
				flush_busy_b <= 5'h1F;
			end else if (flush_busy_b[0]) begin
				flush_cnt    <= fc_dec;
				flush_busy_b <= {5{(flush_cnt != 4'd1)}};
			end

			if (pipe_clr) o_valid_q <= 3'd0;
			else begin
				case ({ofifo_wr_c, ofifo_pop2})
				2'b10: o_valid_q <= 3'b111;
				2'b01: o_valid_q <= {3{(ofifo_cnt != 6'd1)}};
				default: ;
				endcase
			end

			if (pipe_clr_d1[7]) begin
				ofifo_cnt    <= 6'd0;
				used_credits <= 6'd0;
			end else begin
				case ({ofifo_wr_c, ofifo_pop2})
				2'b10: ofifo_cnt <= ocnt_inc;
				2'b01: ofifo_cnt <= ocnt_dec;
				default: ;
				endcase
				case ({acc_v[4], ofifo_pop2})
				2'b10: used_credits[2:0] <= uc_inc[2:0];
				2'b01: used_credits[2:0] <= uc_dec[2:0];
				default: ;
				endcase
				case ({acc_v[7], ofifo_pop2})
				2'b10: used_credits[5:3] <= uc_inc[5:3];
				2'b01: used_credits[5:3] <= uc_dec[5:3];
				default: ;
				endcase
			end

			if (pipe_clr_d1[8]) begin
				ofifo_wp0 <= 5'd0; ofifo_wp1 <= 5'd0;
			end else begin
				if (ofifo_we0) ofifo_wp0 <= owp_inc0;
				if (ofifo_we1) ofifo_wp1 <= owp_inc1;
			end
			if (pipe_clr_d1[9]) begin
				ofifo_wp2 <= 5'd0; ofifo_wp3 <= 5'd0;
			end else begin
				if (ofifo_we2) ofifo_wp2 <= owp_inc2;
				if (ofifo_we3) ofifo_wp3 <= owp_inc3;
			end
			if (pipe_clr_d1[10]) begin
				ofifo_rp0 <= 5'd0; ofifo_rp1 <= 5'd0; ofifo_rp2 <= 5'd0;
			end else begin
				if (ofifo_pop0) begin
					ofifo_rp0 <= orp_inc0;
					ofifo_rp1 <= orp_inc1;
				end
				if (ofifo_pop1) ofifo_rp2 <= orp_inc2;
			end
			if (pipe_clr_d1[11]) ofifo_rp3 <= 5'd0;
			else if (ofifo_pop1) ofifo_rp3 <= orp_inc3;
		end
	end


	wire unused_ok = &{1'b0, rsp_tag, l_in_ready, st3c_r5[5], st3c_b5[5], flip_base[5:0],
		pend_base_ext, unused_pb_hi_p1,
		ld_co_unused, bl_co_unused, t_co_unused, u_co_unused, vm_bo_unused, nt_co_unused,
		nu_co_unused, ff_co_unused
		, pipe_en, pe_s1b_ctl, pe_s1b_c, pe_s1b_pxl, pe_s1b_pxh,
		pipe_clr_lo, pipe_clr_hi, pipe_clr_c0a, pipe_clr_c0b, pipe_clr_c0c,
		pipe_clr_c1a, pipe_clr_c1b, pipe_clr_c1c, pipe_clr_c2, pipe_clr_c3,
		pipe_clr_c4, pipe_clr_c5, pipe_clr_s0, pipe_clr_s1, pipe_clr_s2, pipe_clr_s3,
		unused_s0c_fmt_p, unused_pe_s1b_pa, p1d_co_un, p1e_co_un, pahi_co_un, ofifo_co_un, unused_pb_en_unused, unused_st3b_ctl
	};
endmodule

`default_nettype wire
