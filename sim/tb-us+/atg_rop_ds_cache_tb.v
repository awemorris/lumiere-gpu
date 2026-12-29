/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_ds_cache_tb: Directed functional and memory-traffic testbench for
 * atg_rop_ds (64B line, D16/D24S8/D32F, MSAA 1x/2x/4x, layers, stencil-only,
 * discard/partial masks, eviction, flush visibility, session abort, and
 * delayed/out-of-order AMB responses).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rop_ds_cache_tb #(
	parameter HAS_DS_CACHE = 1
);
	`include "atg1_regs.vh"

	localparam [8:0] S_DS_LAYER_STRIDE = 9'h06F;
	localparam integer LINE_BYTES = 64;
	localparam integer LINE_SHIFT = 6;
	localparam integer WPL        = LINE_BYTES / 4;
	localparam integer MEM_WORDS  = 16384;
	localparam integer Q_DEPTH    = 32;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg         sess_abort = 1'b0;
	reg         up_busy = 1'b0;
	reg         flush_hint = 1'b0;
	reg         st_we = 1'b0;
	reg  [8:0]  st_idx = 9'd0;
	reg  [31:0] st_wdata = 32'd0;

	reg         q_valid = 1'b0;
	wire        q_ready;
	reg  [31:0] q_xy = 32'd0;
	reg  [15:0] q_smask = 16'd0;
	reg  [511:0] q_color = 512'd0;
	reg  [511:0] q_sdepth = 512'd0;
	reg         q_dbg = 1'b0;
	reg         q_front = 1'b1;
	reg  [4:0]  q_beat = 5'b00001;
	reg  [11:0] q_layer = 12'd0;

	wire        d_valid;
	reg         d_ready = 1'b1;
	wire [31:0] d_xy;
	wire [15:0] d_smask;
	wire [511:0] d_color;
	wire [511:0] d_color1;
	wire [4:0]  d_beat;
	wire [11:0] d_layer;
	wire        d_occ_skip;
	wire        busy;

	wire        req_valid;
	reg         req_ready = 1'b0;
	wire        req_write;
	wire [25:0] req_line;
	wire [LINE_BYTES-1:0] req_be;
	wire [LINE_BYTES*8-1:0] req_wdata;
	wire [7:0]  req_tag;

	reg         rsp_valid = 1'b0;
	reg         rsp_write = 1'b0;
	reg  [7:0]  rsp_tag = 8'd0;
	reg  [LINE_BYTES*8-1:0] rsp_rdata = 512'd0;
	reg         rsp_error = 1'b0;

	atg_rop_ds #(
		.ADDR_W(32),
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.STENCIL(1),
		.MAX_FB_LAYERS(4),
		.ENABLE_DEPTH_BOUNDS(1),
		.ENABLE_EARLY_DS(1),
		.ENABLE_DEPTH32F(1),
		.ENABLE_DEPTH24_S8(1),
		.ENABLE_DEPTH16(1),
		.ENABLE_MSAA(1),
		.HAS_DS_CACHE(HAS_DS_CACHE)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.up_busy(up_busy), .flush_hint(flush_hint),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.q_valid(q_valid), .q_ready(q_ready), .q_xy(q_xy), .q_smask(q_smask),
		.q_color(q_color), .q_color1(512'd0), .q_sdepth(q_sdepth),
		.q_dbg(q_dbg), .q_front(q_front), .q_beat(q_beat), .q_layer(q_layer),
		.eds_req_valid(1'b0), .eds_req_xy(32'd0), .eds_req_smask(16'd0),
		.eds_req_sdepth(512'd0), .eds_req_front(1'b1), .eds_req_layer(12'd0),
		.d_valid(d_valid), .d_ready(d_ready), .d_xy(d_xy), .d_smask(d_smask),
		.d_color(d_color), .d_color1(d_color1), .d_beat(d_beat),
		.d_layer(d_layer), .d_occ_skip(d_occ_skip), .busy(busy),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error)
	);

	/* Behavioral AMB memory with programmable delay and out-of-order response */
	reg [31:0] mem [0:MEM_WORDS-1];
	reg        mq_v     [0:Q_DEPTH-1];
	reg        mq_write [0:Q_DEPTH-1];
	reg [7:0]  mq_tag   [0:Q_DEPTH-1];
	reg [LINE_BYTES*8-1:0] mq_data [0:Q_DEPTH-1];
	integer    mq_due   [0:Q_DEPTH-1];

	integer cyc = 0;
	integer seed = 32'h13572468;
	integer lat_min = 4;
	integer lat_rand = 4;
	reg     ooo_en = 1'b0;
	reg     stall_en = 1'b0;

	integer cnt_rd_lines = 0;
	integer cnt_wr_lines = 0;
	integer total_err = 0;

	/* Output capture FIFO */
	reg [15:0] cap_smask [0:255];
	reg [31:0] cap_xy    [0:255];
	integer    cap_cnt = 0;

	integer mi, mb, mslot, mpick;
	reg [31:0] mbase, mw;
	reg [LINE_BYTES*8-1:0] mline;
	reg found_slot, found_pick;

	always @(posedge clk) begin
		cyc <= cyc + 1;
		rsp_valid <= 1'b0;
		rsp_error <= 1'b0;
		if (!rst_n) begin
			req_ready <= 1'b0;
			for (mi = 0; mi < Q_DEPTH; mi = mi + 1)
				mq_v[mi] = 1'b0;
		end else begin
			if (stall_en)
				d_ready <= (($unsigned($random(seed)) & 3) != 0);
			else
				d_ready <= 1'b1;

			if (d_valid && d_ready) begin
				if (cap_cnt < 256) begin
					cap_xy[cap_cnt] = d_xy;
					cap_smask[cap_cnt] = d_smask;
				end
				cap_cnt = cap_cnt + 1;
			end

			/* Accept AMB request */
			if (req_valid && req_ready) begin
				found_slot = 1'b0;
				mslot = 0;
				for (mi = 0; mi < Q_DEPTH; mi = mi + 1) begin
					if (!found_slot && !mq_v[mi]) begin
						found_slot = 1'b1;
						mslot = mi;
					end
				end
				if (found_slot) begin
					mbase = {req_line, {LINE_SHIFT{1'b0}}};
					mline = 512'd0;
					for (mi = 0; mi < WPL; mi = mi + 1) begin
						mw = ((mbase / 4 + mi) < MEM_WORDS) ? mem[mbase / 4 + mi] : 32'd0;
						if (req_write) begin
							for (mb = 0; mb < 4; mb = mb + 1) begin
								if (req_be[mi * 4 + mb])
									mw[mb * 8 +: 8] = req_wdata[(mi * 4 + mb) * 8 +: 8];
							end
							if ((mbase / 4 + mi) < MEM_WORDS)
								mem[mbase / 4 + mi] = mw;
						end
						mline[mi * 32 +: 32] = mw;
					end
					if (req_write)
						cnt_wr_lines = cnt_wr_lines + 1;
					else
						cnt_rd_lines = cnt_rd_lines + 1;

					mq_v[mslot]     = 1'b1;
					mq_write[mslot] = req_write;
					mq_tag[mslot]   = req_tag;
					mq_data[mslot]  = mline;
					mq_due[mslot]   = cyc + lat_min + ($unsigned($random(seed)) % lat_rand);
				end
			end

			/* Return one due AMB response (in-order or reversed for OOO) */
			found_pick = 1'b0;
			mpick = 0;
			if (ooo_en) begin
				for (mi = Q_DEPTH - 1; mi >= 0; mi = mi - 1) begin
					if (!found_pick && mq_v[mi] && (cyc >= mq_due[mi])) begin
						found_pick = 1'b1;
						mpick = mi;
					end
				end
			end else begin
				for (mi = 0; mi < Q_DEPTH; mi = mi + 1) begin
					if (!found_pick && mq_v[mi] && (cyc >= mq_due[mi])) begin
						found_pick = 1'b1;
						mpick = mi;
					end
				end
			end
			if (found_pick) begin
				rsp_valid <= 1'b1;
				rsp_write <= mq_write[mpick];
				rsp_tag   <= mq_tag[mpick];
				rsp_rdata <= mq_data[mpick];
				mq_v[mpick] = 1'b0;
			end

			if (stall_en)
				req_ready <= (($unsigned($random(seed)) & 3) != 0);
			else
				req_ready <= 1'b1;
		end
	end

	/* Helpers */
	task clear_mem;
		input [31:0] fill_val;
		integer k;
		begin
			for (k = 0; k < MEM_WORDS; k = k + 1)
				mem[k] = fill_val;
		end
	endtask

	task st_put;
		input [8:0] idx;
		input [31:0] val;
		begin
			st_we <= 1'b1;
			st_idx <= idx;
			st_wdata <= val;
			@(posedge clk);
			st_we <= 1'b0;
			@(posedge clk);
		end
	endtask

	task wait_idle;
		integer tw;
		begin
			tw = 0;
			@(posedge clk);
			while (busy && tw < 20000) begin
				@(posedge clk);
				tw = tw + 1;
			end
			if (busy) begin
				$display("FAIL atg_rop_ds_cache: busy timeout");
				total_err = total_err + 1;
			end
		end
	endtask

	task send_quad;
		input [15:0] sx;
		input [15:0] sy;
		input [15:0] sm;
		input [11:0] sl;
		input        sfront;
		input [31:0] z0;
		input [31:0] z1;
		input [31:0] z2;
		input [31:0] z3;
		begin
			q_valid <= 1'b1;
			q_xy    <= {sy, sx};
			q_smask <= sm;
			q_layer <= sl;
			q_front <= sfront;
			q_beat  <= 5'b00001;
			q_sdepth <= {
				z3, z3, z3, z3,
				z2, z2, z2, z2,
				z1, z1, z1, z1,
				z0, z0, z0, z0
			};
			@(posedge clk);
			while (!q_ready)
				@(posedge clk);
			q_valid <= 1'b0;
		end
	endtask

	task send_quad_ms;
		input [15:0]  sx;
		input [15:0]  sy;
		input [15:0]  sm;
		input [511:0] sdep;
		begin
			q_valid  <= 1'b1;
			q_xy     <= {sy, sx};
			q_smask  <= sm;
			q_layer  <= 12'd0;
			q_front  <= 1'b1;
			q_beat   <= 5'b00001;
			q_sdepth <= sdep;
			@(posedge clk);
			while (!q_ready)
				@(posedge clk);
			q_valid <= 1'b0;
		end
	endtask

	task check_word;
		input [31:0] byte_addr;
		input [31:0] exp_val;
		input [8*24-1:0] tag_s;
		reg [31:0] got;
		begin
			got = mem[byte_addr / 4];
			if (got !== exp_val) begin
				$display("FAIL %0s: mem[0x%0h]=0x%08h exp 0x%08h", tag_s, byte_addr, got, exp_val);
				total_err = total_err + 1;
			end
		end
	endtask

	task check_smask;
		input integer idx;
		input [15:0] exp_m;
		input [8*24-1:0] tag_s;
		begin
			if (idx >= cap_cnt || cap_smask[idx] !== exp_m) begin
				$display("FAIL %0s: out[%0d] smask=0x%04h exp 0x%04h (cap_cnt=%0d)",
					tag_s, idx, cap_smask[idx], exp_m, cap_cnt);
				total_err = total_err + 1;
			end
		end
	endtask

	/* FP32 constants */
	localparam [31:0] FP_0_25 = 32'h3E80_0000;
	localparam [31:0] FP_0_50 = 32'h3F00_0000;
	localparam [31:0] FP_0_75 = 32'h3F40_0000;
	localparam [31:0] FP_1_00 = 32'h3F80_0000;

	/* DEPTH register helper: {bounds[9], stencil[8], fmt[7:5], func[4:2], dwr[1], den[0]} */
	/* func: 1=LESS, 3=LEQUAL, 7=ALWAYS; fmt: 001=D24S8, 010=D32F, 100=D16 */
	localparam [31:0] DEP_D24_LESS_WR   = 32'h0000_0027; /* fmt=001, LESS=001, wr=1, en=1 */
	localparam [31:0] DEP_D24_STEN_ONLY = 32'h0000_0120; /* stencil=1, fmt=001, den=0, dwr=0 */
	localparam [31:0] DEP_D32_LESS_WR   = 32'h0000_0047; /* fmt=010, LESS=001, wr=1, en=1 */
	localparam [31:0] DEP_D16_LESS_WR   = 32'h0000_0087; /* fmt=100, LESS=001, wr=1, en=1 */

	localparam [31:0] BASE_A  = 32'h0000_1000;
	localparam [31:0] BASE_B  = 32'h0000_6000;
	localparam [31:0] STRIDE  = 32'd256; /* 64 px * 4 B = 4 lines/row */
	localparam [31:0] LSTRIDE = 32'h0000_1000;

	integer c0, r0, w0, qi, qx;
	integer err_before;

	task report_scene;
		input [8*24-1:0] name;
		input integer n_quads;
		begin
			$display("SCENE %-20s quads=%3d rd_lines=%4d wr_lines=%4d cyc=%6d err=%0d",
				name, n_quads, cnt_rd_lines - r0, cnt_wr_lines - w0, cyc - c0, total_err - err_before);
		end
	endtask

	initial begin
		clear_mem(32'h00FF_FFFF);
		repeat (8) @(posedge clk);
		rst_n <= 1'b1;
		repeat (4) @(posedge clk);

		st_put(GHCI_S_DS_BASE, BASE_A);
		st_put(GHCI_S_DS_BASE_HI, 32'd0);
		st_put(GHCI_S_DS_STRIDE, STRIDE);
		st_put(S_DS_LAYER_STRIDE, LSTRIDE);
		st_put(GHCI_S_MS_CTRL, 32'd0);

		/* ------------------------------------------------------------
		 * S1: Same-address back-to-back W->R (RAW ordering)
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_75, FP_0_75, FP_0_75, FP_0_75);
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_75, FP_0_75, FP_0_75, FP_0_75);
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		wait_idle();
		check_smask(0, 16'h1111, "S1_same_wr");
		check_smask(1, 16'h1111, "S1_same_wr");
		check_smask(2, 16'h1111, "S1_same_wr");
		check_word(BASE_A + 0, 32'h0040_0000, "S1_same_wr");
		check_word(BASE_A + STRIDE + 4, 32'h0040_0000, "S1_same_wr");
		report_scene("S1_same_wr", 4);

		/* ------------------------------------------------------------
		 * S2: Horizontal 16 px x 2 rows band scan (8 quads in 1 pair)
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		for (qx = 0; qx < 16; qx = qx + 2)
			send_quad(qx[15:0], 16'd2, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		wait_idle();
		check_word(BASE_A + 2 * STRIDE + 0,  32'h0080_0000, "S2_band_16px");
		check_word(BASE_A + 3 * STRIDE + 60, 32'h0080_0000, "S2_band_16px");
		report_scene("S2_band_16px", 8);

		/* ------------------------------------------------------------
		 * S3: Eviction (>4 pairs dirty write-back + re-read)
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		for (qi = 0; qi < 6; qi = qi + 1)
			send_quad(16'd0, (qi * 2), 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		/* Re-read pair 0 with z=0.75 (must fail LESS because 0.50 was preserved on eviction) */
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_75, FP_0_75, FP_0_75, FP_0_75);
		/* Re-read pair 0 with z=0.25 (must pass LESS) */
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		wait_idle();
		if (cap_cnt != 7) begin
			$display("FAIL S3_evict: cap_cnt=%0d exp 7", cap_cnt);
			total_err = total_err + 1;
		end
		check_word(BASE_A + 0, 32'h0040_0000, "S3_evict");
		check_word(BASE_A + 10 * STRIDE + 0, 32'h0080_0000, "S3_evict");
		report_scene("S3_evict", 8);

		/* ------------------------------------------------------------
		 * S4: Triangle end mid-band -> jump to disjoint triangle
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd12, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		send_quad(16'd14, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		send_quad(16'd32, 16'd8, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		wait_idle();
		check_word(BASE_A + 14 * 4, 32'h0080_0000, "S4_tri_end");
		check_word(BASE_A + 8 * STRIDE + 32 * 4, 32'h0040_0000, "S4_tri_end");
		report_scene("S4_tri_end", 3);

		/* ------------------------------------------------------------
		 * S5: Flush visibility (BLT/TU/CPU read + BLT clear -> redraw)
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd4, 16'd4, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		wait_idle();
		/* External BLT/TU/CPU sees written depth immediately once busy==0 */
		check_word(BASE_A + 4 * STRIDE + 4 * 4, 32'h0040_0000, "S5_flush_vis");
		/* External BLT clears depth buffer back to 1.0 */
		clear_mem(32'h00FF_FFFF);
		/* Next draw with z=0.75 must PASS (proving no stale cached 0.25) */
		send_quad(16'd4, 16'd4, 16'h1111, 12'd0, 1'b1, FP_0_75, FP_0_75, FP_0_75, FP_0_75);
		wait_idle();
		if (cap_cnt != 2) begin
			$display("FAIL S5_flush_vis: cap_cnt=%0d exp 2", cap_cnt);
			total_err = total_err + 1;
		end
		check_word(BASE_A + 4 * STRIDE + 4 * 4, 32'h00BF_FFFF, "S5_flush_vis");
		report_scene("S5_flush_vis", 2);

		/* ------------------------------------------------------------
		 * S6: Session abort mid-flight + clean recovery
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		lat_min = 12; lat_rand = 4;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		repeat (6) @(posedge clk);
		sess_abort <= 1'b1;
		repeat (3) @(posedge clk);
		sess_abort <= 1'b0;
		wait_idle();
		lat_min = 4; lat_rand = 4;
		clear_mem(32'h00FF_FFFF);
		cap_cnt = 0;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		wait_idle();
		check_smask(0, 16'h1111, "S6_sess_abort");
		check_word(BASE_A + 0, 32'h0040_0000, "S6_sess_abort");
		report_scene("S6_sess_abort", 2);

		/* ------------------------------------------------------------
		 * S7: Layer switching & DS_BASE switching
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		send_quad(16'd0, 16'd0, 16'h1111, 12'd1, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		send_quad(16'd0, 16'd0, 16'h1111, 12'd2, 1'b1, FP_0_75, FP_0_75, FP_0_75, FP_0_75);
		wait_idle();
		st_put(GHCI_S_DS_BASE, BASE_B);
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		wait_idle();
		check_word(BASE_A + 0,           32'h0040_0000, "S7_layer_base");
		check_word(BASE_A + LSTRIDE,     32'h0080_0000, "S7_layer_base");
		check_word(BASE_A + 2 * LSTRIDE, 32'h00BF_FFFF, "S7_layer_base");
		check_word(BASE_B + 0,           32'h0080_0000, "S7_layer_base");
		st_put(GHCI_S_DS_BASE, BASE_A);
		report_scene("S7_layer_base", 4);

		/* ------------------------------------------------------------
		 * S8: D16 format (2 B/px, 32 px/line)
		 * ------------------------------------------------------------ */
		clear_mem(32'hFFFF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D16_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_25, FP_0_75, FP_0_50);
		send_quad(16'd2, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_50, FP_0_25, FP_0_75);
		wait_idle();
		check_word(BASE_A + 0, 32'h4000_8000, "S8_d16");
		check_word(BASE_A + 4, 32'h8000_4000, "S8_d16");
		report_scene("S8_d16", 2);

		/* ------------------------------------------------------------
		 * S9: D24S8 stencil-only write (depth bytes [23:0] untouched)
		 * ------------------------------------------------------------ */
		clear_mem(32'h12AB_CDEF);
		/* sfront: func=ALWAYS(7) at [26:24], wmask=FF at [23:16], cmask=FF at [15:8], ref=0x5A at [7:0] */
		st_put(GHCI_S_STENCIL_FRONT, 32'h07FF_FF5A);
		st_put(GHCI_S_STENCIL_BACK,  32'h07FF_FF5A);
		/* sops: dpass=REPLACE(2) at [5:3] */
		st_put(GHCI_S_STENCIL_OPS,   32'h0000_0010);
		st_put(GHCI_S_DEPTH, DEP_D24_STEN_ONLY);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		wait_idle();
		check_word(BASE_A + 0, 32'h5AAB_CDEF, "S9_stencil_only");
		check_word(BASE_A + STRIDE + 4, 32'h5AAB_CDEF, "S9_stencil_only");
		report_scene("S9_stencil_only", 1);

		/* ------------------------------------------------------------
		 * S10: D32F format
		 * ------------------------------------------------------------ */
		clear_mem(FP_1_00);
		st_put(GHCI_S_DEPTH, DEP_D32_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_25, FP_0_75, FP_0_50);
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_75, FP_0_75, FP_0_25, FP_0_25);
		wait_idle();
		check_word(BASE_A + 0,          FP_0_50, "S10_d32f");
		check_word(BASE_A + 4,          FP_0_25, "S10_d32f");
		check_word(BASE_A + STRIDE + 0, FP_0_25, "S10_d32f");
		check_word(BASE_A + STRIDE + 4, FP_0_25, "S10_d32f");
		report_scene("S10_d32f", 2);

		/* ------------------------------------------------------------
		 * S11: MSAA 2x and MSAA 4x
		 * ------------------------------------------------------------ */
		clear_mem(FP_1_00);
		st_put(GHCI_S_DEPTH, DEP_D32_LESS_WR);
		st_put(GHCI_S_MS_CTRL, 32'd1); /* MSAA 2x */
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad_ms(16'd0, 16'd0, 16'h3333, {
			FP_1_00, FP_1_00, FP_0_50, FP_0_25,
			FP_1_00, FP_1_00, FP_0_75, FP_0_50,
			FP_1_00, FP_1_00, FP_0_25, FP_0_75,
			FP_1_00, FP_1_00, FP_0_50, FP_0_25
		});
		wait_idle();
		check_word(BASE_A + 0, FP_0_25, "S11_msaa2x");
		check_word(BASE_A + 4, FP_0_50, "S11_msaa2x");
		check_word(BASE_A + 8, FP_0_75, "S11_msaa2x");
		check_word(BASE_A + 12, FP_0_25, "S11_msaa2x");

		clear_mem(FP_1_00);
		st_put(GHCI_S_MS_CTRL, 32'd2); /* MSAA 4x */
		send_quad_ms(16'd0, 16'd0, 16'hFFFF, {
			FP_0_25, FP_0_50, FP_0_75, FP_0_25,
			FP_0_50, FP_0_75, FP_0_25, FP_0_50,
			FP_0_75, FP_0_25, FP_0_50, FP_0_75,
			FP_0_25, FP_0_50, FP_0_75, FP_0_25
		});
		wait_idle();
		check_word(BASE_A + 0,  FP_0_25, "S11_msaa4x");
		check_word(BASE_A + 4,  FP_0_75, "S11_msaa4x");
		check_word(BASE_A + 8,  FP_0_50, "S11_msaa4x");
		check_word(BASE_A + 12, FP_0_25, "S11_msaa4x");
		st_put(GHCI_S_MS_CTRL, 32'd0);
		report_scene("S11_msaa_2x_4x", 2);

		/* ------------------------------------------------------------
		 * S12: Discard (empty/partial smask) + high latency + OOO AMB
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		lat_min = 12; lat_rand = 12; ooo_en = 1'b1; stall_en = 1'b1;
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		/* Fully discarded quad: smask=0 -> must not write memory */
		send_quad(16'd0, 16'd0, 16'h0000, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		/* Partial discard: only lane 0 and lane 3 alive */
		send_quad(16'd0, 16'd0, 16'h1001, 12'd0, 1'b1, FP_0_50, FP_0_25, FP_0_25, FP_0_25);
		send_quad(16'd2, 16'd0, 16'h0110, 12'd0, 1'b1, FP_0_25, FP_0_50, FP_0_50, FP_0_25);
		wait_idle();
		check_word(BASE_A + 0,          32'h0080_0000, "S12_discard_ooo");
		check_word(BASE_A + 4,          32'h00FF_FFFF, "S12_discard_ooo");
		check_word(BASE_A + STRIDE + 0, 32'h00FF_FFFF, "S12_discard_ooo");
		check_word(BASE_A + STRIDE + 4, 32'h0040_0000, "S12_discard_ooo");
		report_scene("S12_discard_ooo", 3);

		lat_min = 4; lat_rand = 4; ooo_en = 1'b0; stall_en = 1'b0;

		/* ------------------------------------------------------------
		 * S13: Odd-height last row (only row 0 covered -> must read 1 line only)
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd0, 16'd6, 16'h0011, 12'd0, 1'b1, FP_0_50, FP_0_25, FP_0_25, FP_0_25);
		wait_idle();
		if ((cnt_rd_lines - r0) != 1) begin
			$display("FAIL S13_odd_h_last: rd_lines=%0d exp 1", cnt_rd_lines - r0);
			total_err = total_err + 1;
		end
		check_word(BASE_A + 6 * STRIDE + 0, 32'h0080_0000, "S13_odd_h_last");
		check_word(BASE_A + 6 * STRIDE + 4, 32'h0040_0000, "S13_odd_h_last");
		check_word(BASE_A + 7 * STRIDE + 0, 32'h00FF_FFFF, "S13_odd_h_last");
		report_scene("S13_odd_h_last", 1);

		/* ------------------------------------------------------------
		 * S14: Single-row quad followed by both-row quad in same pair (M1 refill)
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		up_busy <= 1'b1;
		send_quad(16'd0, 16'd0, 16'h0011, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		send_quad(16'd2, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_75, FP_0_75);
		up_busy <= 1'b0;
		wait_idle();
		if ((HAS_DS_CACHE != 0) && ((cnt_rd_lines - r0) != 2)) begin
			$display("FAIL S14_half_then_both: rd_lines=%0d exp 2", cnt_rd_lines - r0);
			total_err = total_err + 1;
		end
		check_word(BASE_A + 0,          32'h0080_0000, "S14_half_then_both");
		check_word(BASE_A + 8,          32'h0040_0000, "S14_half_then_both");
		check_word(BASE_A + STRIDE + 8, 32'h00BF_FFFF, "S14_half_then_both");
		report_scene("S14_half_then_both", 2);

		/* ------------------------------------------------------------
		 * S15: Non-64B-multiple stride (STRIDE=76 bytes)
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DS_STRIDE, 32'd76);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		send_quad(16'd2, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		send_quad(16'd14, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_25, FP_0_75, FP_0_50);
		wait_idle();
		check_word(BASE_A + 0,       32'h0080_0000, "S15_unaligned");
		check_word(BASE_A + 76 + 8,  32'h0040_0000, "S15_unaligned");
		check_word(BASE_A + 14 * 4,  32'h0080_0000, "S15_unaligned");
		check_word(BASE_A + 76 + 56, 32'h00BF_FFFF, "S15_unaligned");
		st_put(GHCI_S_DS_STRIDE, STRIDE);
		report_scene("S15_unaligned_str", 3);

		/* ------------------------------------------------------------
		 * S16: Both rows in the SAME 64B line (STRIDE=16 bytes)
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DS_STRIDE, 32'd16);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_25, FP_0_75, FP_0_25);
		wait_idle();
		if ((HAS_DS_CACHE != 0) && ((cnt_rd_lines - r0) != 1)) begin
			$display("FAIL S16_same_line: rd_lines=%0d exp 1", cnt_rd_lines - r0);
			total_err = total_err + 1;
		end
		check_word(BASE_A + 0,  32'h0080_0000, "S16_same_line");
		check_word(BASE_A + 4,  32'h0040_0000, "S16_same_line");
		check_word(BASE_A + 16, 32'h00BF_FFFF, "S16_same_line");
		check_word(BASE_A + 20, 32'h0040_0000, "S16_same_line");
		st_put(GHCI_S_DS_STRIDE, STRIDE);
		report_scene("S16_same_line", 1);

		/* ------------------------------------------------------------
		 * S17: >=17 cycle gap between quads (up_busy=1 keeps cache warm)
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		up_busy <= 1'b1;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		repeat (30) @(posedge clk);
		send_quad(16'd2, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		up_busy <= 1'b0;
		wait_idle();
		if ((HAS_DS_CACHE != 0) && ((cnt_rd_lines - r0) != 2)) begin
			$display("FAIL S17_gap_17cyc: rd_lines=%0d exp 2 (premature flush)", cnt_rd_lines - r0);
			total_err = total_err + 1;
		end
		check_word(BASE_A + 0, 32'h0080_0000, "S17_gap_17cyc");
		check_word(BASE_A + 8, 32'h0040_0000, "S17_gap_17cyc");
		report_scene("S17_gap_17cyc", 2);

		/* ------------------------------------------------------------
		 * S18: Quad arrives mid-flush (flush_hint triggers flush, then quad sent)
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		lat_min = 8; lat_rand = 4;
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		up_busy <= 1'b1;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		repeat (60) @(posedge clk);
		flush_hint <= 1'b1;
		repeat (2) @(posedge clk);
		flush_hint <= 1'b0;
		up_busy <= 1'b0;
		/* Send new quad immediately while flush is active */
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		wait_idle();
		lat_min = 4; lat_rand = 4;
		check_word(BASE_A + 0, 32'h0040_0000, "S18_mid_flush");
		check_word(BASE_A + STRIDE + 4, 32'h0040_0000, "S18_mid_flush");
		report_scene("S18_mid_flush", 2);

		/* ------------------------------------------------------------
		 * S19: sess_abort while 2 AMB reads are simultaneously in flight
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		lat_min = 16; lat_rand = 4; ooo_en = 1'b1;
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_50, FP_0_50, FP_0_50);
		repeat (10) @(posedge clk);
		sess_abort <= 1'b1;
		/* Hold sess_abort until busy drops (models atg_cp_ctl behavior) */
		wait_idle();
		sess_abort <= 1'b0;
		lat_min = 4; lat_rand = 4; ooo_en = 1'b0;
		clear_mem(32'h00FF_FFFF);
		cap_cnt = 0;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_25, FP_0_25, FP_0_25, FP_0_25);
		wait_idle();
		check_smask(0, 16'h1111, "S19_abort_2infl");
		check_word(BASE_A + 0, 32'h0040_0000, "S19_abort_2infl");
		report_scene("S19_abort_2infl", 2);

		/* ------------------------------------------------------------
		 * S20: 2 read responses arriving on consecutive cycles (lat_rand=1)
		 * ------------------------------------------------------------ */
		clear_mem(32'h00FF_FFFF);
		st_put(GHCI_S_DEPTH, DEP_D24_LESS_WR);
		lat_min = 6; lat_rand = 1; ooo_en = 1'b0; stall_en = 1'b0;
		cap_cnt = 0; c0 = cyc; r0 = cnt_rd_lines; w0 = cnt_wr_lines; err_before = total_err;
		send_quad(16'd0, 16'd0, 16'h1111, 12'd0, 1'b1, FP_0_50, FP_0_25, FP_0_75, FP_0_25);
		wait_idle();
		check_word(BASE_A + 0,          32'h0080_0000, "S20_b2b_rsp");
		check_word(BASE_A + 4,          32'h0040_0000, "S20_b2b_rsp");
		check_word(BASE_A + STRIDE + 0, 32'h00BF_FFFF, "S20_b2b_rsp");
		check_word(BASE_A + STRIDE + 4, 32'h0040_0000, "S20_b2b_rsp");
		lat_min = 4; lat_rand = 4;
		report_scene("S20_b2b_rsp", 1);

		if (total_err == 0) begin
			$display("PASS atg_rop_ds_cache (HAS_DS_CACHE=%0d rd_lines=%0d wr_lines=%0d cyc=%0d)",
				HAS_DS_CACHE, cnt_rd_lines, cnt_wr_lines, cyc);
		end else begin
			$display("FAIL atg_rop_ds_cache: %0d errors", total_err);
			$fatal(1);
		end
		$finish;
	end
endmodule

`default_nettype wire
