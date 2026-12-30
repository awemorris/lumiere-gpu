/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_dt_hazard_tb: verifies memory-descriptor hazard handling in atg_tu:
 *   (a) alternating mipmapped 2D textures and 3D textures back-to-back across
 *       conflicting descriptor storage slots while varying memory latency,
 *       L1 misses, and return stalls;
 *   (b) short sess_abort pulses while descriptor or texel responses are in
 *       flight, checking that discarded responses are not used and old
 *       session descriptors or texels do not leak into the next session;
 *   (c) invalidation signals coinciding with descriptor fill and valid set.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_tu_dt_hazard_tb;
	localparam LINE_BYTES = 32;
	localparam LINE_SHIFT = 5;
	localparam LB = LINE_BYTES * 8;
	localparam MAX_LAT = 64;

	localparam [63:0] TEX_TBL_VA  = 64'h0000_0000_0010_0000;
	localparam [63:0] SAMP_TBL_VA = 64'h0000_0000_0020_0000;
	localparam [63:0] TEX_TBL2_VA = 64'h0000_0000_0030_0000;

	/* Texel memory bases */
	localparam [31:0] BASE_MIP_A = 32'h0040_0000;
	localparam [31:0] BASE_MIP_B = 32'h0050_0000;
	localparam [31:0] BASE_3D_A  = 32'h0060_0000;
	localparam [31:0] BASE_3D_B  = 32'h0070_0000;
	localparam [31:0] BASE_OLD   = 32'h0080_0000;
	localparam [31:0] BASE_NEW   = 32'h0090_0000;

	/* Identity RGBA component swizzle: R=2, G=3, B=4, A=5 */
	localparam [11:0] SWIZ_ID = {3'd5, 3'd4, 3'd3, 3'd2};

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	integer cyc = 0;
	always @(posedge clk) begin
		if (!rst_n)
			cyc <= 0;
		else
			cyc <= cyc + 1;
	end

	reg        sess_abort = 1'b0;
	reg        st_we = 1'b0;
	reg [9:0]  st_idx = 10'd0;
	reg [31:0] st_wdata = 32'd0;
	reg        inv = 1'b0;

	reg        desc_bind_valid = 1'b0;
	reg        desc_bind_cs = 1'b0;
	reg        desc_bind_kind = 1'b0;
	reg [2:0]  desc_bind_set = 3'd0;
	reg [63:0] desc_bind_va = 64'd0;
	reg [15:0] desc_bind_size = 16'd0;
	reg        desc_inval = 1'b0;

	reg         tx_valid = 1'b0;
	wire        tx_ready;
	reg [7:0]   tx_op = 8'd0;
	reg [15:0]  tx_slot = 16'd0;
	reg [15:0]  tx_samp_slot = 16'd0;
	reg         tx_vs = 1'b0;
	reg         tx_cs = 1'b0;
	reg [3:0]   tx_mask = 4'hF;
	reg [639:0] tx_coord = 640'd0;
	reg [11:0]  tx_off = 12'd0;
	reg [15:0]  tx_tag = 16'd0;
	reg         tx_last = 1'b1;

	wire         tr_valid, tr_last;
	reg          tr_ready = 1'b1;
	wire [15:0]  tr_tag;
	wire [511:0] tr_data;

	wire                   req_valid, req_write, busy, dt_fault;
	reg                    req_ready = 1'b1;
	wire [31-LINE_SHIFT:0] req_line;
	wire [LINE_BYTES-1:0]  req_be;
	wire [LB-1:0]          req_wdata;
	wire [7:0]             req_tag;
	wire [63:0]            dt_fault_addr;

	reg          rsp_valid = 1'b0;
	reg [7:0]    rsp_tag = 8'd0;
	reg [LB-1:0] rsp_rdata = {LB{1'b0}};
	reg          rsp_error = 1'b0;

	atg_tu #(
		.ADDR_W(32), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.L1_CACHE_KB(2), .L1_BANKS(4),
		.ENABLE_BILINEAR(1), .ENABLE_MIPMAP(1), .ENABLE_TRILINEAR(1),
		.ENABLE_3D_CUBE(1), .ENABLE_BC(0), .ENABLE_ETC2(0), .ENABLE_ASTC(0),
		.ENABLE_ANISO(0), .ENABLE_SEAMLESS_CUBE(0), .ENABLE_ARRAY(1),
		.ENABLE_MSAA(0), .ENABLE_FFILT(0), .GHCI_MINOR(1),
		.ENABLE_TEXEL_BUFFER(1), .ENABLE_SAMPLER_MINMAX(1),
		.ENABLE_MIRROR_CLAMP_TO_EDGE(1), .ENABLE_SAMPLER_YCBCR(0)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.inv(inv), .busy(busy),
		.desc_bind_valid(desc_bind_valid), .desc_bind_cs(desc_bind_cs),
		.desc_bind_kind(desc_bind_kind), .desc_bind_set(desc_bind_set),
		.desc_bind_va(desc_bind_va), .desc_bind_size(desc_bind_size),
		.desc_inval(desc_inval),
		.tx_valid(tx_valid), .tx_ready(tx_ready), .tx_op(tx_op),
		.tx_slot(tx_slot), .tx_samp_slot(tx_samp_slot), .tx_slot_oob(2'd0),
		.tx_cs(tx_cs), .tx_vs(tx_vs),
		.tx_mask(tx_mask), .tx_coord(tx_coord), .tx_off(tx_off),
		.tx_tag(tx_tag), .tx_last(tx_last),
		.tr_valid(tr_valid), .tr_ready(tr_ready),
		.tr_tag(tr_tag), .tr_data(tr_data), .tr_last(tr_last),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(1'b0), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error),
		.dt_fault(dt_fault), .dt_fault_addr(dt_fault_addr)
	);

	/* Descriptor storage and programmable-latency memory model */
	reg [255:0] tex_desc  [0:31];
	reg [255:0] tex_desc2 [0:31];
	reg [127:0] samp_desc [0:31];

	integer mem_lat = 1;
	reg          pipe_vld  [0:MAX_LAT-1];
	reg [7:0]    pipe_tag  [0:MAX_LAT-1];
	reg [LB-1:0] pipe_data [0:MAX_LAT-1];
	integer pi;

	function [LB-1:0] mem_read_line(input [26:0] line_addr);
		reg [31:0] addr;
		reg [31:0] px;
		begin
			addr = {line_addr, 5'd0};
			if (addr >= 32'h0010_0000 && addr < 32'h0010_0400) begin
				mem_read_line = tex_desc[addr[9:5]];
			end else if (addr >= 32'h0030_0000 && addr < 32'h0030_0400) begin
				mem_read_line = tex_desc2[addr[9:5]];
			end else if (addr >= 32'h0020_0000 && addr < 32'h0020_0200) begin
				mem_read_line = {samp_desc[{addr[8:5], 1'b1}], samp_desc[{addr[8:5], 1'b0}]};
			end else begin
				px = 32'hFF00_00FF;
				if (addr >= BASE_MIP_A && addr < BASE_MIP_A + 32'h0001_0000) begin
					if (addr < BASE_MIP_A + 32'h0000_4000)      px = 32'hFF11_1111;
					else if (addr < BASE_MIP_A + 32'h0000_5000) px = 32'hFF22_3344;
					else if (addr < BASE_MIP_A + 32'h0000_5400) px = 32'hFF55_6677;
					else if (addr < BASE_MIP_A + 32'h0000_5500) px = 32'hFF88_99AA;
					else                                        px = 32'hFF01_0203;
				end else if (addr >= BASE_MIP_B && addr < BASE_MIP_B + 32'h0001_0000) begin
					if (addr < BASE_MIP_B + 32'h0000_0400)      px = 32'hFF80_8080;
					else if (addr < BASE_MIP_B + 32'h0000_0500) px = 32'hFFAA_BBCC;
					else if (addr < BASE_MIP_B + 32'h0000_0540) px = 32'hFFDD_EEFF;
					else if (addr < BASE_MIP_B + 32'h0000_0580) px = 32'hFF12_3456;
					else                                        px = 32'hFF04_0506;
				end else if (addr >= BASE_3D_A && addr < BASE_3D_A + 32'h0001_0000) begin
					if (addr < BASE_3D_A + 32'h0000_0400)      px = 32'hFF10_2030;
					else if (addr < BASE_3D_A + 32'h0000_0800) px = 32'hFF40_5060;
					else if (addr < BASE_3D_A + 32'h0000_0C00) px = 32'hFF70_8090;
					else if (addr < BASE_3D_A + 32'h0000_1000) px = 32'hFFA0_B0C0;
					else                                       px = 32'hFF07_0809;
				end else if (addr >= BASE_3D_B && addr < BASE_3D_B + 32'h0001_0000) begin
					if (addr < BASE_3D_B + 32'h0000_1000)      px = 32'hFF12_3456;
					else if (addr < BASE_3D_B + 32'h0000_2000) px = 32'hFF23_4567;
					else if (addr < BASE_3D_B + 32'h0000_3000) px = 32'hFF34_5678;
					else if (addr < BASE_3D_B + 32'h0000_4000) px = 32'hFF45_6789;
					else                                       px = 32'hFF0A_0B0C;
				end else if (addr >= BASE_OLD && addr < BASE_OLD + 32'h0001_0000) begin
					px = 32'hFF11_2233;
				end else if (addr >= BASE_NEW && addr < BASE_NEW + 32'h0001_0000) begin
					px = 32'hFFCC_DDEE;
				end
				mem_read_line = {8{px}};
			end
		end
	endfunction

	integer inflight_cnt = 0;
	always @(posedge clk) begin
		if (!rst_n) begin
			rsp_valid <= 1'b0;
			rsp_tag   <= 8'd0;
			rsp_rdata <= {LB{1'b0}};
			rsp_error <= 1'b0;
			inflight_cnt <= 0;
			for (pi = 0; pi < MAX_LAT; pi = pi + 1) begin
				pipe_vld[pi]  <= 1'b0;
				pipe_tag[pi]  <= 8'd0;
				pipe_data[pi] <= {LB{1'b0}};
			end
		end else begin
			rsp_valid <= pipe_vld[mem_lat - 1];
			rsp_tag   <= pipe_tag[mem_lat - 1];
			rsp_rdata <= pipe_data[mem_lat - 1];
			rsp_error <= 1'b0;

			for (pi = MAX_LAT - 1; pi > 0; pi = pi - 1) begin
				pipe_vld[pi]  <= pipe_vld[pi - 1];
				pipe_tag[pi]  <= pipe_tag[pi - 1];
				pipe_data[pi] <= pipe_data[pi - 1];
			end
			pipe_vld[0]  <= req_valid && req_ready;
			pipe_tag[0]  <= req_tag;
			pipe_data[0] <= mem_read_line(req_line);

			inflight_cnt <= inflight_cnt + ((req_valid && req_ready) ? 1 : 0) - (pipe_vld[mem_lat - 1] ? 1 : 0);
		end
	end

	/* Return capture FIFO */
	localparam CAP_N = 64;
	reg [15:0]  cap_tag  [0:CAP_N-1];
	reg [511:0] cap_data [0:CAP_N-1];
	integer     cap_cyc  [0:CAP_N-1];
	integer     cap_wr = 0;
	integer     faults_seen = 0;

	always @(posedge clk) begin
		if (!rst_n) begin
			cap_wr <= 0;
			faults_seen <= 0;
		end else begin
			if (tr_valid && tr_ready) begin
				if (cap_wr < CAP_N) begin
					cap_tag[cap_wr]  <= tr_tag;
					cap_data[cap_wr] <= tr_data;
					cap_cyc[cap_wr]  <= cyc;
					cap_wr <= cap_wr + 1;
				end
			end
			if (dt_fault)
				faults_seen <= faults_seen + 1;
		end
	end

	function [255:0] mk_tex(
		input [31:0] base, input [7:0] fmt,
		input [15:0] w, input [15:0] h, input [15:0] d,
		input [3:0] levels, input [1:0] dim
	);
		reg [255:0] v;
		begin
			v = 256'd0;
			v[31:0]    = base;
			v[79:64]   = w;
			v[95:80]   = h;
			v[111:96]  = d;
			v[119:112] = fmt;
			v[123:120] = levels;
			v[199:192] = 8'd1;
			v[201:200] = dim;
			v[235:224] = SWIZ_ID;
			mk_tex = v;
		end
	endfunction

	function [127:0] mk_samp(
		input lin, input miplin, input [7:0] addr_mode,
		input [7:0] min_l, input [7:0] max_l, input [7:0] btype
	);
		reg [127:0] s;
		begin
			s = 128'd0;
			s[0]       = lin;
			s[8]       = lin;
			s[16]      = miplin;
			s[31:24]   = addr_mode;
			s[39:32]   = addr_mode;
			s[47:40]   = addr_mode;
			s[87:80]   = min_l;
			s[95:88]   = max_l;
			s[103:96]  = 8'd1;
			s[111:104] = btype;
			mk_samp = s;
		end
	endfunction

	function [639:0] mk_coord_same(
		input [31:0] u, input [31:0] v, input [31:0] lod, input [31:0] w
	);
		reg [159:0] lane;
		begin
			lane = {w, 32'd0, lod, v, u};
			mk_coord_same = {4{lane}};
		end
	endfunction

	function [639:0] mk_coord_spread(input [31:0] lod, input [31:0] w);
		reg [159:0] l0, l1, l2, l3;
		begin
			l0 = {w, 32'd0, lod, 32'h3D80_0000, 32'h3D80_0000};
			l1 = {w, 32'd0, lod, 32'h3E80_0000, 32'h3E80_0000};
			l2 = {w, 32'd0, lod, 32'h3F00_0000, 32'h3F00_0000};
			l3 = {w, 32'd0, lod, 32'h3F40_0000, 32'h3F40_0000};
			mk_coord_spread = {l3, l2, l1, l0};
		end
	endfunction

	task clear_cap;
		begin
			@(negedge clk);
			cap_wr = 0;
		end
	endtask

	task do_reset;
		begin
			@(negedge clk);
			rst_n = 1'b0;
			sess_abort = 1'b0;
			st_we = 1'b0;
			inv = 1'b0;
			desc_bind_valid = 1'b0;
			desc_inval = 1'b0;
			tx_valid = 1'b0;
			tr_ready = 1'b1;
			req_ready = 1'b1;
			repeat (4) @(posedge clk);
			@(negedge clk);
			rst_n = 1'b1;
			repeat (2) @(posedge clk);
			clear_cap;
		end
	endtask

	task bind_tbl(input kind, input [63:0] va, input [15:0] sz);
		begin
			@(negedge clk);
			desc_bind_valid = 1'b1;
			desc_bind_cs    = 1'b0;
			desc_bind_kind  = kind;
			desc_bind_set   = 3'd0;
			desc_bind_va    = va;
			desc_bind_size  = sz;
			@(posedge clk);
			@(negedge clk);
			desc_bind_valid = 1'b0;
		end
	endtask

	task pulse_inv;
		begin
			@(negedge clk);
			inv = 1'b1;
			@(posedge clk);
			@(negedge clk);
			inv = 1'b0;
			repeat (2) @(posedge clk);
		end
	endtask

	task wait_idle;
		integer to;
		begin
			to = 0;
			while ((busy || inflight_cnt != 0) && to < 2000) begin
				@(posedge clk);
				to = to + 1;
			end
			if (busy || inflight_cnt != 0) begin
				$display("FAIL atg_tu_dt_hazard: timeout waiting for idle at cyc=%0d busy=%b inflight=%0d",
					cyc, busy, inflight_cnt);
				$fatal(1);
			end
			repeat (2) @(posedge clk);
		end
	endtask

	task send_quad(
		input [7:0] op, input [15:0] slot, input [15:0] samp,
		input [3:0] mask, input [639:0] crd, input [15:0] tag
	);
		integer to;
		begin
			@(negedge clk);
			tx_valid     = 1'b1;
			tx_op        = op;
			tx_slot      = slot;
			tx_samp_slot = samp;
			tx_vs        = 1'b0;
			tx_cs        = 1'b0;
			tx_mask      = mask;
			tx_coord     = crd;
			tx_off       = 12'd0;
			tx_tag       = tag;
			tx_last      = 1'b1;
			to = 0;
			@(posedge clk);
			while (!tx_ready && to < 1000) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!tx_ready) begin
				$display("FAIL atg_tu_dt_hazard: timeout waiting for tx_ready tag=%h cyc=%0d", tag, cyc);
				$fatal(1);
			end
			@(negedge clk);
			tx_valid = 1'b0;
		end
	endtask

	task send_quad_isolated(
		input [7:0] op, input [15:0] slot, input [15:0] samp,
		input [3:0] mask, input [639:0] crd, input [15:0] tag, output [511:0] out_data
	);
		begin
			clear_cap;
			send_quad(op, slot, samp, mask, crd, tag);
			wait_idle;
			if (cap_wr != 1 || cap_tag[0] !== tag) begin
				$display("FAIL atg_tu_dt_hazard: isolated quad tag=%h got cnt=%0d tag0=%h",
					tag, cap_wr, cap_tag[0]);
				$fatal(1);
			end
			out_data = cap_data[0];
		end
	endtask

	integer errs_a = 0;
	integer errs_b = 0;
	integer errs_c = 0;
	integer li;

	reg [511:0] gold_mip_a, gold_mip_b, gold_3d_a, gold_3d_b;
	reg [511:0] gold_old, gold_new, gold_b_blk, gold_b_wht;

	/* (a) Alternating 2 mipmapped textures / 2 3D textures */
	task run_case_a_pair(
		input [127:0] label,
		input [15:0] slot_a, input [15:0] slot_b, input [15:0] samp,
		input [639:0] crd,
		input [511:0] exp_a, input [511:0] exp_b,
		input integer lat, input integer stall_tr, input integer cold_l1
	);
		integer q, to, local_err;
		begin
			mem_lat = lat;
			if (cold_l1)
				pulse_inv;
			clear_cap;
			local_err = 0;

			for (q = 0; q < 4; q = q + 1) begin
				if (stall_tr && q == 1) begin
					@(negedge clk);
					tr_ready = 1'b0;
				end
				send_quad(8'd0, q[0] ? slot_b : slot_a, samp, 4'h3, crd, 16'h1000 + q[15:0]);
				if (stall_tr && q == 1) begin
					repeat (25) @(posedge clk);
					@(negedge clk);
					tr_ready = 1'b1;
				end
			end

			to = 0;
			while ((cap_wr < 4 || busy || inflight_cnt != 0) && to < 4000) begin
				@(posedge clk);
				to = to + 1;
			end
			if (cap_wr != 4) begin
				$display("FAIL atg_tu_dt_hazard(a): %0s lat=%0d stall=%0d cold=%0d expected 4 returns, got %0d",
					label, lat, stall_tr, cold_l1, cap_wr);
				errs_a = errs_a + 1;
			end else begin
				for (q = 0; q < 4; q = q + 1) begin
					if (cap_data[q][255:0] !== (q[0] ? exp_b[255:0] : exp_a[255:0])) begin
						if (local_err < 2) begin
							$display("FAIL atg_tu_dt_hazard(a): %0s lat=%0d stall=%0d cold=%0d q=%0d slot=%0d cyc=%0d got=%h exp=%h",
								label, lat, stall_tr, cold_l1, q, q[0] ? slot_b : slot_a,
								cap_cyc[q], cap_data[q][127:0],
								q[0] ? exp_b[127:0] : exp_a[127:0]);
						end
						local_err = local_err + 1;
					end
				end
				if (local_err != 0)
					errs_a = errs_a + 1;
			end
		end
	endtask

	/* (b) Short sess_abort during in-flight descriptor response */
	task run_case_b_desc(input is_samp, input integer pulse_w, input integer lat);
		integer to, w, leak_spurious, leak_next;
		reg [7:0] watch_tag;
		reg [639:0] crd_use;
		reg [511:0] exp_next;
		begin
			do_reset;
			mem_lat = lat;
			tex_desc[0]  = mk_tex(BASE_OLD, 8'h20, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1);
			samp_desc[0] = mk_samp(1'b0, 1'b0, 8'd3, 8'h00, 8'hFF, 8'd1);
			bind_tbl(1'b0, TEX_TBL_VA,  16'd64);
			bind_tbl(1'b1, SAMP_TBL_VA, 16'd64);

			if (!is_samp) begin
				watch_tag = 8'h80;
				crd_use   = mk_coord_same(32'h3F00_0000, 32'h3F00_0000, 32'd0, 32'd0);
				exp_next  = gold_new;
			end else begin
				watch_tag = 8'h81;
				crd_use   = mk_coord_same(32'h4000_0000, 32'h3F00_0000, 32'd0, 32'd0);
				exp_next  = gold_b_wht;
			end

			clear_cap;
			@(negedge clk);
			tx_valid     = 1'b1;
			tx_op        = 8'd0;
			tx_slot      = 16'd0;
			tx_samp_slot = 16'd0;
			tx_vs        = 1'b0;
			tx_cs        = 1'b0;
			tx_mask      = 4'h1;
			tx_coord     = crd_use;
			tx_off       = 12'd0;
			tx_tag       = 16'hA001;
			tx_last      = 1'b1;

			to = 0;
			@(posedge clk);
			while (!(tx_valid && tx_ready) && to < 500) begin
				@(posedge clk);
				to = to + 1;
			end
			@(negedge clk);
			tx_valid = 1'b0;

			to = 0;
			while (!(req_valid && req_ready && req_tag == watch_tag) && to < 500) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!(req_valid && req_ready && req_tag == watch_tag)) begin
				$display("FAIL atg_tu_dt_hazard(b): never saw req_tag=%h", watch_tag);
				errs_b = errs_b + 1;
				disable run_case_b_desc;
			end

			@(negedge clk);
			sess_abort = 1'b1;
			for (w = 0; w < pulse_w; w = w + 1)
				@(posedge clk);
			@(negedge clk);
			sess_abort = 1'b0;

			if (!is_samp)
				tex_desc[0]  = mk_tex(BASE_NEW, 8'h20, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1);
			else
				samp_desc[0] = mk_samp(1'b0, 1'b0, 8'd3, 8'h00, 8'hFF, 8'd2);

			@(negedge clk);
			desc_inval = 1'b1;
			@(posedge clk);
			@(negedge clk);
			desc_inval = 1'b0;

			wait_idle;

			leak_spurious = 0;
			for (w = 0; w < cap_wr; w = w + 1) begin
				$display("FAIL atg_tu_dt_hazard(b): %s pulse=%0d/%0d cyc=%0d discarded req emitted tr_tag=%h data=%h",
					is_samp ? "samp_rsp" : "tex_rsp", pulse_w, lat, cap_cyc[w],
					cap_tag[w], cap_data[w][127:0]);
				leak_spurious = 1;
			end

			clear_cap;
			send_quad(8'd0, 16'd0, 16'd0, 4'h1, crd_use, 16'hB001);
			wait_idle;

			leak_next = 0;
			if (cap_wr != 1 || cap_tag[0] !== 16'hB001 || cap_data[0][127:0] !== exp_next[127:0]) begin
				$display("FAIL atg_tu_dt_hazard(b): %s pulse=%0d/%0d next-session quad cnt=%0d tag=%h got=%h exp=%h",
					is_samp ? "samp_rsp" : "tex_rsp", pulse_w, lat, cap_wr,
					cap_tag[0], cap_data[0][127:0], exp_next[127:0]);
				leak_next = 1;
			end

			if (leak_spurious || leak_next)
				errs_b = errs_b + 1;
		end
	endtask

	/* (b) Short sess_abort during in-flight L1 texel cache miss response */
	task run_case_b_texel(input integer pulse_w, input integer lat);
		integer to, w, leak_spurious, leak_next;
		reg [639:0] crd_use;
		begin
			do_reset;
			mem_lat = lat;
			tex_desc[0]  = mk_tex(BASE_OLD, 8'h20, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1);
			samp_desc[0] = mk_samp(1'b0, 1'b0, 8'd2, 8'h00, 8'hFF, 8'd0);
			bind_tbl(1'b0, TEX_TBL_VA,  16'd64);
			bind_tbl(1'b1, SAMP_TBL_VA, 16'd64);
			crd_use = mk_coord_same(32'h3F00_0000, 32'h3F00_0000, 32'd0, 32'd0);

			clear_cap;
			@(negedge clk);
			tx_valid     = 1'b1;
			tx_op        = 8'd0;
			tx_slot      = 16'd0;
			tx_samp_slot = 16'd0;
			tx_vs        = 1'b0;
			tx_cs        = 1'b0;
			tx_mask      = 4'hF;
			tx_coord     = crd_use;
			tx_off       = 12'd0;
			tx_tag       = 16'hA002;
			tx_last      = 1'b1;

			to = 0;
			@(posedge clk);
			while (!(tx_valid && tx_ready) && to < 500) begin
				@(posedge clk);
				to = to + 1;
			end
			@(negedge clk);
			tx_valid = 1'b0;

			to = 0;
			while (!(req_valid && req_ready && !req_tag[7]) && to < 500) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!(req_valid && req_ready && !req_tag[7])) begin
				$display("FAIL atg_tu_dt_hazard(b): never saw texel miss req");
				errs_b = errs_b + 1;
				disable run_case_b_texel;
			end

			@(negedge clk);
			sess_abort = 1'b1;
			for (w = 0; w < pulse_w; w = w + 1)
				@(posedge clk);
			@(negedge clk);
			sess_abort = 1'b0;

			tex_desc[0] = mk_tex(BASE_NEW, 8'h20, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1);
			@(negedge clk);
			desc_inval = 1'b1;
			@(posedge clk);
			@(negedge clk);
			desc_inval = 1'b0;

			wait_idle;

			leak_spurious = 0;
			for (w = 0; w < cap_wr; w = w + 1) begin
				$display("FAIL atg_tu_dt_hazard(b): texel_rsp pulse=%0d/%0d cyc=%0d discarded req emitted tr_tag=%h data=%h",
					pulse_w, lat, cap_cyc[w], cap_tag[w], cap_data[w][127:0]);
				leak_spurious = 1;
			end

			clear_cap;
			send_quad(8'd0, 16'd0, 16'd0, 4'h1, crd_use, 16'hB002);
			wait_idle;

			leak_next = 0;
			if (cap_wr != 1 || cap_tag[0] !== 16'hB002 || cap_data[0][127:0] !== gold_new[127:0]) begin
				$display("FAIL atg_tu_dt_hazard(b): texel_rsp pulse=%0d/%0d next-session quad cnt=%0d tag=%h got=%h exp=%h",
					pulse_w, lat, cap_wr, cap_tag[0], cap_data[0][127:0], gold_new[127:0]);
				leak_next = 1;
			end

			if (leak_spurious || leak_next)
				errs_b = errs_b + 1;
		end
	endtask

	/* (c) Invalidation coinciding with descriptor fill / valid-set cycle */
	task run_case_c_range(input is_samp, input [1:0] inv_kind, input integer min_off, input integer max_off);
		integer off, to, fails_here;
		reg [7:0] watch_tag;
		reg [639:0] crd_use;
		reg [511:0] exp_new;
		begin
			fails_here = 0;
			for (off = min_off; off <= max_off; off = off + 1) begin
				do_reset;
				mem_lat = 2;
				tex_desc[0]  = mk_tex(BASE_OLD, 8'h20, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1);
				tex_desc2[0] = mk_tex(BASE_NEW, 8'h20, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1);
				samp_desc[0] = mk_samp(1'b0, 1'b0, 8'd3, 8'h00, 8'hFF, 8'd1);
				bind_tbl(1'b0, TEX_TBL_VA,  16'd64);
				bind_tbl(1'b1, SAMP_TBL_VA, 16'd64);

				if (!is_samp) begin
					watch_tag = 8'h80;
					crd_use   = mk_coord_same(32'h3F00_0000, 32'h3F00_0000, 32'd0, 32'd0);
					exp_new   = gold_new;
				end else begin
					watch_tag = 8'h81;
					crd_use   = mk_coord_same(32'h4000_0000, 32'h3F00_0000, 32'd0, 32'd0);
					exp_new   = gold_b_wht;
				end

				@(negedge clk);
				tx_valid     = 1'b1;
				tx_op        = 8'd0;
				tx_slot      = 16'd0;
				tx_samp_slot = 16'd0;
				tx_vs        = 1'b0;
				tx_cs        = 1'b0;
				tx_mask      = 4'h1;
				tx_coord     = crd_use;
				tx_off       = 12'd0;
				tx_tag       = 16'hC000;
				tx_last      = 1'b1;

				to = 0;
				@(posedge clk);
				while (!(tx_valid && tx_ready) && to < 500) begin
					@(posedge clk);
					to = to + 1;
				end
				@(negedge clk);
				tx_valid = 1'b0;

				to = 0;
				while (!(req_valid && req_ready && req_tag == watch_tag) && to < 500) begin
					@(posedge clk);
					to = to + 1;
				end

				repeat (off) @(posedge clk);
				if (!is_samp)
					tex_desc[0]  = mk_tex(BASE_NEW, 8'h20, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1);
				else
					samp_desc[0] = mk_samp(1'b0, 1'b0, 8'd3, 8'h00, 8'hFF, 8'd2);

				@(negedge clk);
				if (inv_kind == 2'd0) begin
					desc_inval = 1'b1;
				end else if (inv_kind == 2'd1) begin
					inv = 1'b1;
				end else begin
					desc_bind_valid = 1'b1;
					desc_bind_cs    = 1'b0;
					desc_bind_kind  = is_samp;
					desc_bind_set   = 3'd0;
					desc_bind_va    = is_samp ? SAMP_TBL_VA : TEX_TBL2_VA;
					desc_bind_size  = 16'd64;
				end
				@(posedge clk);
				@(negedge clk);
				desc_inval      = 1'b0;
				inv             = 1'b0;
				desc_bind_valid = 1'b0;

				wait_idle;

				clear_cap;
				send_quad(8'd0, 16'd0, 16'd0, 4'h1, crd_use, 16'hC001);
				wait_idle;

				if (cap_wr != 1 || cap_data[0][127:0] !== exp_new[127:0]) begin
					if (fails_here < 4) begin
						$display("FAIL atg_tu_dt_hazard(c): %s inv_kind=%0d off=%0d cyc=%0d stale cache hit got=%h exp=%h",
							is_samp ? "samp" : "tex", inv_kind, off, cyc,
							cap_data[0][127:0], exp_new[127:0]);
					end
					fails_here = fails_here + 1;
				end
			end
			if (fails_here != 0)
				errs_c = errs_c + 1;
		end
	endtask

	initial begin
		for (li = 0; li < 32; li = li + 1) begin
			tex_desc[li]  = 256'd0;
			tex_desc2[li] = 256'd0;
			samp_desc[li] = 128'd0;
		end

		tex_desc[0]  = mk_tex(BASE_MIP_A, 8'h20, 16'd64, 16'd64, 16'd1, 4'd4, 2'd1);
		tex_desc[1]  = mk_tex(BASE_MIP_B, 8'h20, 16'd16, 16'd16, 16'd1, 4'd4, 2'd1);
		tex_desc[16] = mk_tex(BASE_MIP_B, 8'h20, 16'd16, 16'd16, 16'd1, 4'd4, 2'd1);

		tex_desc[2]  = mk_tex(BASE_3D_A,  8'h20, 16'd16, 16'd16, 16'd4, 4'd1, 2'd2);
		tex_desc[3]  = mk_tex(BASE_3D_B,  8'h20, 16'd32, 16'd32, 16'd4, 4'd1, 2'd2);
		tex_desc[18] = mk_tex(BASE_3D_B,  8'h20, 16'd32, 16'd32, 16'd4, 4'd1, 2'd2);

		tex_desc[4]  = mk_tex(BASE_OLD,   8'h20, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1);
		tex_desc[5]  = mk_tex(BASE_NEW,   8'h20, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1);

		samp_desc[0] = mk_samp(1'b1, 1'b1, 8'd2, 8'h00, 8'hFF, 8'd0);
		samp_desc[1] = mk_samp(1'b0, 1'b0, 8'd3, 8'h00, 8'hFF, 8'd1);
		samp_desc[2] = mk_samp(1'b0, 1'b0, 8'd3, 8'h00, 8'hFF, 8'd2);

		do_reset;
		mem_lat = 2;
		bind_tbl(1'b0, TEX_TBL_VA,  16'd64);
		bind_tbl(1'b1, SAMP_TBL_VA, 16'd64);

		send_quad_isolated(8'd0, 16'd0, 16'd0, 4'h3, mk_coord_spread(32'h3FC0_0000, 32'd0), 16'h0001, gold_mip_a);
		send_quad_isolated(8'd0, 16'd1, 16'd0, 4'h3, mk_coord_spread(32'h3FC0_0000, 32'd0), 16'h0002, gold_mip_b);
		send_quad_isolated(8'd0, 16'd2, 16'd0, 4'h3, mk_coord_spread(32'd0, 32'h3F00_0000), 16'h0003, gold_3d_a);
		send_quad_isolated(8'd0, 16'd3, 16'd0, 4'h3, mk_coord_spread(32'd0, 32'h3F00_0000), 16'h0004, gold_3d_b);
		send_quad_isolated(8'd0, 16'd4, 16'd0, 4'h1, mk_coord_same(32'h3F00_0000, 32'h3F00_0000, 32'd0, 32'd0), 16'h0005, gold_old);
		send_quad_isolated(8'd0, 16'd5, 16'd0, 4'h1, mk_coord_same(32'h3F00_0000, 32'h3F00_0000, 32'd0, 32'd0), 16'h0006, gold_new);
		send_quad_isolated(8'd0, 16'd4, 16'd1, 4'h1, mk_coord_same(32'h4000_0000, 32'h3F00_0000, 32'd0, 32'd0), 16'h0007, gold_b_blk);
		send_quad_isolated(8'd0, 16'd4, 16'd2, 4'h1, mk_coord_same(32'h4000_0000, 32'h3F00_0000, 32'd0, 32'd0), 16'h0008, gold_b_wht);

		if (gold_mip_a[127:0] === gold_mip_b[127:0] || gold_3d_a[127:0] === gold_3d_b[127:0] ||
		    gold_old[127:0] === gold_new[127:0] || gold_b_blk[127:0] === gold_b_wht[127:0]) begin
			$display("FAIL atg_tu_dt_hazard: golden colors not distinct");
			$fatal(1);
		end

		/* === Case (a): alternating mipmapped 2D and 3D textures === */
		run_case_a_pair("mip_0_1",  16'd0, 16'd1,  16'd0, mk_coord_spread(32'h3FC0_0000, 32'd0), gold_mip_a, gold_mip_b, 1,  0, 1);
		run_case_a_pair("mip_0_1",  16'd0, 16'd1,  16'd0, mk_coord_spread(32'h3FC0_0000, 32'd0), gold_mip_a, gold_mip_b, 12, 0, 1);
		run_case_a_pair("mip_0_1",  16'd0, 16'd1,  16'd0, mk_coord_spread(32'h3FC0_0000, 32'd0), gold_mip_a, gold_mip_b, 16, 1, 1);
		run_case_a_pair("mip_0_16", 16'd0, 16'd16, 16'd0, mk_coord_spread(32'h3FC0_0000, 32'd0), gold_mip_a, gold_mip_b, 12, 0, 1);

		run_case_a_pair("3d_2_3",   16'd2, 16'd3,  16'd0, mk_coord_spread(32'd0, 32'h3F00_0000), gold_3d_a, gold_3d_b, 1,  0, 1);
		run_case_a_pair("3d_2_3",   16'd2, 16'd3,  16'd0, mk_coord_spread(32'd0, 32'h3F00_0000), gold_3d_a, gold_3d_b, 12, 0, 1);
		run_case_a_pair("3d_2_3",   16'd2, 16'd3,  16'd0, mk_coord_spread(32'd0, 32'h3F00_0000), gold_3d_a, gold_3d_b, 16, 1, 1);
		run_case_a_pair("3d_2_18",  16'd2, 16'd18, 16'd0, mk_coord_spread(32'd0, 32'h3F00_0000), gold_3d_a, gold_3d_b, 12, 0, 1);

		/* === Case (b): short sess_abort pulse while waiting for descriptor or texel response === */
		run_case_b_desc(1'b0, 1,  16);
		run_case_b_desc(1'b0, 8,  16);
		run_case_b_desc(1'b0, 14, 16);
		run_case_b_desc(1'b1, 1,  16);
		run_case_b_desc(1'b1, 14, 16);
		run_case_b_texel(1,  16);
		run_case_b_texel(14, 16);

		/* === Case (c): invalidation coinciding with fill / valid-set cycle === */
		run_case_c_range(1'b0, 2'd0, 1,  5);
		run_case_c_range(1'b0, 2'd0, 12, 12);
		run_case_c_range(1'b0, 2'd0, 20, 27);
		run_case_c_range(1'b0, 2'd1, 2,  4);
		run_case_c_range(1'b0, 2'd1, 21, 27);
		run_case_c_range(1'b0, 2'd2, 2,  4);
		run_case_c_range(1'b0, 2'd2, 21, 27);
		run_case_c_range(1'b1, 2'd0, 0,  4);
		run_case_c_range(1'b1, 2'd1, 1,  4);
		run_case_c_range(1'b1, 2'd2, 1,  4);

		if (errs_a == 0 && errs_b == 0 && errs_c == 0)
			$display("PASS atg_tu_dt_hazard");
		else
			$display("FAIL atg_tu_dt_hazard: errs_a=%0d errs_b=%0d errs_c=%0d", errs_a, errs_b, errs_c);
		$finish;
	end
endmodule

`default_nettype wire
