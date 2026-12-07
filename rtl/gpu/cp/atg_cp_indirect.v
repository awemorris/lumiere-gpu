/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_indirect: Indirect draw and multiDrawIndirect argument fetcher (Phase 008).
 *
 * Fetches draw command argument structures from GPU memory without CPU intervention:
 * - VkDrawIndirectCommand (16 bytes: vertexCount, instanceCount, firstVertex, firstInstance)
 * - VkDrawIndexedIndirectCommand (20 bytes: indexCount, instanceCount, firstIndex,
 *   vertexOffset, firstInstance)
 *
 * Iterates across draw_count commands with given byte stride, automatically handling
 * 32-byte cache line alignment and boundary crossing.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_indirect (
	input wire clk,
	input wire rst_n,

	/* Indirect draw command request (from CP / ring decoder) */
	input wire cmd_valid,
	output wire cmd_ready,
	input wire [31:0] arg_buffer_addr,
	input wire [31:0] draw_count,
	input wire [31:0] stride,
	input wire is_indexed,

	/* Argument buffer DMA read (AMB client / memory reader) */
	output wire dma_req_valid,
	input wire dma_req_ready,
	output wire [25:0] dma_req_line,
	input wire dma_rsp_valid,
	input wire [255:0] dma_rsp_data,

	/* Dispatched draw call (to VF / CP controller) */
	output reg draw_valid,
	input wire draw_ready,
	output reg [31:0] vertex_count,
	output reg [31:0] instance_count,
	output reg [31:0] first_vertex,
	output reg [31:0] first_instance,
	output reg [31:0] first_index,
	output reg [31:0] vertex_offset
);

	localparam [2:0] S_IDLE      = 3'd0,
	                 S_REQ0      = 3'd1,
	                 S_RSP0      = 3'd2,
	                 S_REQ1      = 3'd3,
	                 S_RSP1      = 3'd4,
	                 S_EMIT      = 3'd5,
	                 S_WAIT_DRAW = 3'd6;

	(* max_fanout = 12, extract_enable = "no" *) reg [2:0] st;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] st_b;
	reg [31:0] cur_addr;
	reg [31:0] eff_stride;
	reg [31:0] draw_idx;
	reg indexed_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] indexed_emit_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_rsp0_rep, st_rsp1_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [12:0] st_emit_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0]  st_emit_hi_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [16:0] st_idle_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg        cmd_ready_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg        st_req1_v_r, st_req1_rep_r, st_req1_lo_r, st_req1_hi_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg        st_is_req0_r, st_req0_rep_r, st_is_rsp0_r, st_is_rsp1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  st_idle_ctl_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0]  st_rsp0_ctl_r, st_rsp1_ctl_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  st_wdraw_ctl_r;
	reg [511:0] line_buf;

	/* Next line calculation */
	wire [25:0] next_line;
	wire line_co_unused;
	am_add #(.W(26)) u_add_line (
		.a(cur_addr[30:5]),
		.b(26'd0),
		.ci(1'b1),
		.s(next_line),
		.co(line_co_unused)
	);

	/* Next address calculation */
	wire [31:0] next_addr;
	wire addr_co_unused;
	am_add #(.W(32)) u_add_addr (
		.a(cur_addr),
		.b(eff_stride),
		.ci(1'b0),
		.s(next_addr),
		.co(addr_co_unused)
	);

	/* Next draw index calculation */
	wire [31:0] next_draw_idx;
	wire idx_co_unused;
	am_add #(.W(32)) u_add_idx (
		.a(draw_idx),
		.b(32'd0),
		.ci(1'b1),
		.s(next_draw_idx),
		.co(idx_co_unused)
	);

	/* Line crossing detection */
	wire [5:0] cmd_len = indexed_r ? 6'd20 : 6'd16;
	wire [5:0] end_byte;
	wire end_co_unused;
	am_add #(.W(6)) u_add_end (
		.a({1'b0, cur_addr[4:0]}),
		.b(cmd_len),
		.ci(1'b0),
		.s(end_byte),
		.co(end_co_unused)
	);
	wire crosses = end_byte > 6'd32;

	/* Balanced 4:1 -> 4:1 -> 2:1 byte-offset word extraction with per-nibble FF selects (<= 8 cmos3, fo <= 14). */
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] off_s0_0, off_s0_1, off_s0_2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] off_s1_r [0:39];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] off_l1_r [0:319];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] off_l2_r [0:159];
	(* keep = "true", equivalent_register_removal = "no" *) reg       off_l3_r [0:79];
	reg last_draw_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg last_draw_rep_r;
	reg [31:0] total_draws_m1_r;
	wire [31:0] total_draws_m1_w;
	wire unused_tdm1_co;
	am_add #(.W(32)) u_sub_tdm1 (
		.a(draw_count),
		.b(32'hFFFF_FFFF),
		.ci(1'b0),
		.s(total_draws_m1_w),
		.co(unused_tdm1_co)
	);
	wire [31:0] w_arr [0:4];
	genvar gw, gb, g4, g2, gn;
	generate
		for (gw = 0; gw < 5; gw = gw + 1) begin : g_w
			for (gb = 0; gb < 4; gb = gb + 1) begin : g_b
				wire [7:0] l1_bytes [0:7];
				for (g4 = 0; g4 < 8; g4 = g4 + 1) begin : g_l1
					localparam integer BASE_B = gw * 4 + gb + g4 * 4;
					wire [7:0] d0 = (BASE_B + 0 < 64) ? line_buf[(BASE_B + 0)*8 +: 8] : 8'd0;
					wire [7:0] d1 = (BASE_B + 1 < 64) ? line_buf[(BASE_B + 1)*8 +: 8] : 8'd0;
					wire [7:0] d2 = (BASE_B + 2 < 64) ? line_buf[(BASE_B + 2)*8 +: 8] : 8'd0;
					wire [7:0] d3 = (BASE_B + 3 < 64) ? line_buf[(BASE_B + 3)*8 +: 8] : 8'd0;
					for (gn = 0; gn < 2; gn = gn + 1) begin : g_n1
						localparam integer L1_IDX = ((gw * 4 + gb) * 8 + g4) * 2 + gn;
						wire [1:0] s1 = off_l1_r[L1_IDX];
						assign l1_bytes[g4][gn*4 +: 4] = (s1 == 2'd0) ? d0[gn*4 +: 4] :
						                                 (s1 == 2'd1) ? d1[gn*4 +: 4] :
						                                 (s1 == 2'd2) ? d2[gn*4 +: 4] : d3[gn*4 +: 4];
					end
				end
				wire [7:0] l2_bytes [0:1];
				for (g2 = 0; g2 < 2; g2 = g2 + 1) begin : g_l2
					for (gn = 0; gn < 2; gn = gn + 1) begin : g_n2
						localparam integer L2_IDX = ((gw * 4 + gb) * 2 + g2) * 2 + gn;
						wire [1:0] s2 = off_l2_r[L2_IDX];
						assign l2_bytes[g2][gn*4 +: 4] = (s2 == 2'd0) ? l1_bytes[g2*4 + 0][gn*4 +: 4] :
						                                 (s2 == 2'd1) ? l1_bytes[g2*4 + 1][gn*4 +: 4] :
						                                 (s2 == 2'd2) ? l1_bytes[g2*4 + 2][gn*4 +: 4] : l1_bytes[g2*4 + 3][gn*4 +: 4];
					end
				end
				for (gn = 0; gn < 2; gn = gn + 1) begin : g_n3
					localparam integer L3_IDX = (gw * 4 + gb) * 2 + gn;
					assign w_arr[gw][(gb*8 + gn*4) +: 4] = off_l3_r[L3_IDX] ? l2_bytes[1][gn*4 +: 4] : l2_bytes[0][gn*4 +: 4];
				end
			end
		end
	endgenerate
	wire [31:0] w0 = w_arr[0];
	wire [31:0] w1 = w_arr[1];
	wire [31:0] w2 = w_arr[2];
	wire [31:0] w3 = w_arr[3];
	wire [31:0] w4 = w_arr[4];

	assign cmd_ready = cmd_ready_r;
	assign dma_req_valid = st_is_req0_r || st_req1_v_r;
	assign dma_req_line[12:0]  = st_req1_lo_r ? next_line[12:0]  : cur_addr[17:5];
	assign dma_req_line[25:13] = st_req1_hi_r ? next_line[25:13] : cur_addr[30:18];
	wire [15:0] stride_nz_w = (stride != 32'd0) ? stride[15:0] : (is_indexed ? 16'd20 : 16'd16);
	wire stride_zero_w = (stride == 32'd0);

`ifdef SYNTH_KINTEX7
	wire ind_rst_high;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h1)) u_ind_rst_h (.I0(rst_n), .O(ind_rst_high));
`else
	wire ind_rst_high = ~rst_n;
`endif
	integer ow;
	always @(posedge clk or posedge ind_rst_high) begin
		if (ind_rst_high) begin
			st <= S_IDLE;
			st_b <= S_IDLE;
			cur_addr <= 32'd0;
			eff_stride <= 32'd0;
			draw_idx <= 32'd0;
			indexed_r <= 1'b0;
			indexed_emit_r <= 8'd0;
			st_rsp0_rep <= 16'd0;
			st_rsp1_rep <= 16'd0;
			st_emit_rep <= 13'd0;
			st_emit_hi_rep <= 10'd0;
			st_idle_rep <= 17'h1_FFFF;
			st_idle_ctl_r <= 2'h3;
			st_rsp0_ctl_r <= 6'd0;
			st_rsp1_ctl_r <= 6'd0;
			st_wdraw_ctl_r <= 2'd0;
			cmd_ready_r <= 1'b1;
			off_s0_0 <= 5'd0;
			off_s0_1 <= 5'd0;
			off_s0_2 <= 5'd0;
			last_draw_r <= 1'b0;
			last_draw_rep_r <= 1'b0;
			st_is_rsp0_r <= 1'b0;
			st_is_rsp1_r <= 1'b0;
			st_is_req0_r <= 1'b0;
			st_req0_rep_r <= 1'b0;
			st_req1_v_r  <= 1'b0;
			st_req1_rep_r <= 1'b0;
			st_req1_lo_r <= 1'b0;
			st_req1_hi_r <= 1'b0;
			total_draws_m1_r <= 32'd0;
			for (ow = 0; ow < 40; ow = ow + 1)
				off_s1_r[ow] <= 5'd0;
			for (ow = 0; ow < 320; ow = ow + 1)
				off_l1_r[ow] <= 2'd0;
			for (ow = 0; ow < 160; ow = ow + 1)
				off_l2_r[ow] <= 2'd0;
			for (ow = 0; ow < 80; ow = ow + 1)
				off_l3_r[ow] <= 1'b0;
			line_buf <= 512'd0;
			draw_valid <= 1'b0;
			vertex_count <= 32'd0;
			instance_count <= 32'd0;
			first_vertex <= 32'd0;
			first_instance <= 32'd0;
			first_index <= 32'd0;
			vertex_offset <= 32'd0;
		end else begin
			/* Three-stage pipelined offset fanout tree (off_s0 -> off_s1 -> off_l1/l2/l3, settled by S_EMIT). */
			for (ow = 0; ow < 14; ow = ow + 1)
				off_s1_r[ow]      <= off_s0_0;
			for (ow = 0; ow < 13; ow = ow + 1) begin
				off_s1_r[14 + ow] <= off_s0_1;
				off_s1_r[27 + ow] <= off_s0_2;
			end
			for (ow = 0; ow < 320; ow = ow + 1)
				off_l1_r[ow] <= off_s1_r[ow >> 3][1:0];
			for (ow = 0; ow < 160; ow = ow + 1)
				off_l2_r[ow] <= off_s1_r[ow >> 2][3:2];
			for (ow = 0; ow < 80; ow = ow + 1)
				off_l3_r[ow] <= off_s1_r[ow >> 1][4];

			/* Capture dma_rsp_data unconditionally while in REQ/RSP; st_rsp*_rep freezes at RSP exit edge. */
			for (ow = 0; ow < 16; ow = ow + 1) begin
				if (st_rsp0_rep[ow])
					line_buf[ow*16 +: 16] <= dma_rsp_data[ow*16 +: 16];
				if (st_rsp1_rep[ow])
					line_buf[256 + ow*16 +: 16] <= dma_rsp_data[ow*16 +: 16];
			end

			if (st_emit_rep[0])  vertex_count[15:0]    <= w0[15:0];
			if (st_emit_rep[1])  vertex_count[31:16]   <= w0[31:16];
			if (st_emit_rep[2])  instance_count[15:0]  <= w1[15:0];
			if (st_emit_rep[3])  instance_count[31:16] <= w1[31:16];
			if (st_emit_rep[4])  first_vertex[15:0]    <= indexed_emit_r[0] ? 16'd0     : w2[15:0];
			if (st_emit_rep[5])  first_vertex[31:16]   <= indexed_emit_r[1] ? 16'd0     : w2[31:16];
			if (st_emit_rep[6])  first_instance[15:0]  <= indexed_emit_r[4] ? w4[15:0]  : w3[15:0];
			if (st_emit_rep[7])  first_instance[31:16] <= indexed_emit_r[5] ? w4[31:16] : w3[31:16];
			if (st_emit_rep[8])  first_index[15:0]     <= indexed_emit_r[2] ? w2[15:0]  : 16'd0;
			if (st_emit_rep[9])  first_index[31:16]    <= indexed_emit_r[3] ? w2[31:16] : 16'd0;
			if (st_emit_rep[10]) vertex_offset[15:0]   <= indexed_emit_r[6] ? w3[15:0]  : 16'd0;
			if (st_emit_rep[11]) vertex_offset[31:16]  <= indexed_emit_r[7] ? w3[31:16] : 16'd0;

			/* Load command inputs unconditionally while in S_IDLE (each gate/FF <= 16 loads). */
			if (st_idle_rep[0])          cur_addr[5:0]   <= arg_buffer_addr[5:0];
			else if (st_emit_hi_rep[0])  cur_addr[5:0]   <= next_addr[5:0];
			if (st_idle_rep[1])          cur_addr[12:6]  <= arg_buffer_addr[12:6];
			else if (st_emit_hi_rep[1])  cur_addr[12:6]  <= next_addr[12:6];
			if (st_idle_rep[2])          cur_addr[19:13] <= arg_buffer_addr[19:13];
			else if (st_emit_hi_rep[2])  cur_addr[19:13] <= next_addr[19:13];
			if (st_idle_rep[3])          cur_addr[25:20] <= arg_buffer_addr[25:20];
			else if (st_emit_hi_rep[3])  cur_addr[25:20] <= next_addr[25:20];
			if (st_idle_rep[4])          cur_addr[31:26] <= arg_buffer_addr[31:26];
			else if (st_emit_hi_rep[4])  cur_addr[31:26] <= next_addr[31:26];

			if (st_idle_rep[5])          draw_idx[6:0]   <= 7'd0;
			else if (st_emit_hi_rep[5])  draw_idx[6:0]   <= next_draw_idx[6:0];
			if (st_idle_rep[6])          draw_idx[13:7]  <= 7'd0;
			else if (st_emit_hi_rep[6])  draw_idx[13:7]  <= next_draw_idx[13:7];
			if (st_idle_rep[7])          draw_idx[20:14] <= 7'd0;
			else if (st_emit_hi_rep[7])  draw_idx[20:14] <= next_draw_idx[20:14];
			if (st_idle_rep[8])          draw_idx[26:21] <= 6'd0;
			else if (st_emit_hi_rep[8])  draw_idx[26:21] <= next_draw_idx[26:21];
			if (st_idle_rep[9])          draw_idx[31:27] <= 5'd0;
			else if (st_emit_hi_rep[9])  draw_idx[31:27] <= next_draw_idx[31:27];

			if (st_idle_rep[10]) total_draws_m1_r[15:0]   <= total_draws_m1_w[15:0];
			if (st_idle_rep[11]) total_draws_m1_r[31:16]  <= total_draws_m1_w[31:16];
			if (st_idle_rep[12]) eff_stride[15:0]         <= {stride[15:8], stride[7:5], stride_zero_w ? 1'b1 : stride[4], stride[3], stride_zero_w ? is_indexed : stride[2], stride[1:0]};
			if (st_idle_rep[13]) eff_stride[31:16]        <= stride[31:16];

			if (st_idle_rep[14]) begin
				indexed_r      <= is_indexed;
				indexed_emit_r <= {8{is_indexed}};
			end
			if (st_idle_rep[15])      off_s0_0 <= arg_buffer_addr[4:0];
			else if (st_emit_rep[12]) off_s0_0 <= next_addr[4:0];
			if (st_idle_rep[15])      off_s0_1 <= arg_buffer_addr[4:0];
			else if (st_emit_rep[12]) off_s0_1 <= next_addr[4:0];
			if (st_idle_rep[16])      off_s0_2 <= arg_buffer_addr[4:0];
			else if (st_emit_rep[12]) off_s0_2 <= next_addr[4:0];

			st_emit_hi_rep <= {10{(st == S_EMIT)}};

			/* Fanout-isolated replicated control enables (st_rsp0/1_rep set in S_REQ0/1 so RSP/IDLE stay <= 16 FO). */
			if (st_idle_ctl_r[0] && cmd_valid && (draw_count != 32'd0))
				st_idle_rep[7:0] <= 8'd0;
			else if (st_wdraw_ctl_r[0] && draw_ready && last_draw_r)
				st_idle_rep[7:0] <= 8'hFF;
			if (st_idle_ctl_r[1] && cmd_valid && (draw_count != 32'd0))
				st_idle_rep[16:8] <= 9'd0;
			else if (st_wdraw_ctl_r[1] && draw_ready && last_draw_rep_r)
				st_idle_rep[16:8] <= 9'h1FF;

			if (st_is_req0_r)
				st_rsp0_rep[7:0] <= 8'hFF;
			else if (st_rsp0_ctl_r[0] && dma_rsp_valid)
				st_rsp0_rep[7:0] <= 8'd0;
			if (st_req0_rep_r)
				st_rsp0_rep[15:8] <= 8'hFF;
			else if (st_rsp0_ctl_r[1] && dma_rsp_valid)
				st_rsp0_rep[15:8] <= 8'd0;

			if (st_req1_v_r)
				st_rsp1_rep[7:0] <= 8'hFF;
			else if (st_rsp1_ctl_r[0] && dma_rsp_valid)
				st_rsp1_rep[7:0] <= 8'd0;
			if (st_req1_rep_r)
				st_rsp1_rep[15:8] <= 8'hFF;
			else if (st_rsp1_ctl_r[1] && dma_rsp_valid)
				st_rsp1_rep[15:8] <= 8'd0;

			if ((st_rsp0_ctl_r[2] && dma_rsp_valid && !crosses) || (st_rsp1_ctl_r[2] && dma_rsp_valid))
				st_emit_rep[4:0] <= 5'h1F;
			else if (st_b == S_EMIT)
				st_emit_rep[4:0] <= 5'd0;
			if ((st_rsp0_ctl_r[3] && dma_rsp_valid && !crosses) || (st_rsp1_ctl_r[3] && dma_rsp_valid))
				st_emit_rep[9:5] <= 5'h1F;
			else if (st_b == S_EMIT)
				st_emit_rep[9:5] <= 5'd0;
			if ((st_rsp0_ctl_r[4] && dma_rsp_valid && !crosses) || (st_rsp1_ctl_r[4] && dma_rsp_valid))
				st_emit_rep[12:10] <= 3'h7;
			else if (st_b == S_EMIT)
				st_emit_rep[12:10] <= 3'd0;

			case (st)
			S_IDLE: begin
				draw_valid <= 1'b0;
				if (cmd_valid && (draw_count != 32'd0)) begin
					st <= S_REQ0;
					st_b <= S_REQ0;
					st_is_req0_r <= 1'b1;
					st_req0_rep_r <= 1'b1;
					st_idle_ctl_r <= 2'd0;
					cmd_ready_r <= 1'b0;
				end
			end

			S_REQ0: begin
				if (dma_req_ready) begin
					st <= S_RSP0;
					st_b <= S_RSP0;
					st_is_req0_r <= 1'b0;
					st_req0_rep_r <= 1'b0;
					st_is_rsp0_r <= 1'b1;
					st_rsp0_ctl_r <= 6'h3F;
				end
			end

			S_RSP0: begin
				if (dma_rsp_valid) begin
					st_is_rsp0_r <= 1'b0;
					st_rsp0_ctl_r <= 6'd0;
					if (crosses) begin
						st <= S_REQ1;
						st_b <= S_REQ1;
						st_req1_v_r  <= 1'b1;
						st_req1_rep_r <= 1'b1;
						st_req1_lo_r <= 1'b1;
						st_req1_hi_r <= 1'b1;
					end else begin
						st <= S_EMIT;
						st_b <= S_EMIT;
					end
				end
			end

			S_REQ1: begin
				if (dma_req_ready) begin
					st <= S_RSP1;
					st_b <= S_RSP1;
					st_req1_v_r  <= 1'b0;
					st_req1_rep_r <= 1'b0;
					st_req1_lo_r <= 1'b0;
					st_req1_hi_r <= 1'b0;
					st_is_rsp1_r <= 1'b1;
					st_rsp1_ctl_r <= 6'h3F;
				end
			end

			S_RSP1: begin
				if (dma_rsp_valid) begin
					st_is_rsp1_r <= 1'b0;
					st_rsp1_ctl_r <= 6'd0;
					st <= S_EMIT;
					st_b <= S_EMIT;
				end
			end

			S_EMIT: begin
				last_draw_r <= (draw_idx == total_draws_m1_r);
				last_draw_rep_r <= (draw_idx == total_draws_m1_r);
				draw_valid <= 1'b1;
				st <= S_WAIT_DRAW;
				st_b <= S_WAIT_DRAW;
				st_wdraw_ctl_r <= 2'h3;
			end

			S_WAIT_DRAW: begin
				if (draw_valid && draw_ready) begin
					draw_valid <= 1'b0;
					st_wdraw_ctl_r <= 2'd0;
					if (last_draw_r) begin
						st <= S_IDLE;
						st_b <= S_IDLE;
						st_idle_ctl_r <= 2'h3;
						cmd_ready_r <= 1'b1;
					end else begin
						st <= S_REQ0;
						st_b <= S_REQ0;
						st_is_req0_r <= 1'b1;
						st_req0_rep_r <= 1'b1;
					end
				end
			end

			default: begin
				st <= S_IDLE;
				st_b <= S_IDLE;
				st_idle_ctl_r <= 2'h3;
				cmd_ready_r <= 1'b1;
			end
			endcase
		end
	end

endmodule
`default_nettype wire
