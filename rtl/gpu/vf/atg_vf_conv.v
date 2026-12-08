/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_conv: Vertex Format Converter.
 * Convert up to 16 input attributes per vertex to internal 32-bit words
 * (fp32 or int32) and write into the SU vector registers (vl_we, vl_reg,
 * vl_lane, vl_data).
 *
 * Supports legacy formats 0..9 and extended VkFormat 1..184 via atg_fmt_info
 * and atg_fmt_cvt. Latency through converter is 7 cycles (matching atg_fmt_cvt).
 *
 * Output destination mapping:
 *   ATTR_DST[k] [5:0]  base SU vector register for attribute k
 *   ATTR_DST[k] [7:6]  number of 32-bit components to output minus 1 (0..3)
 *   ATTR_DST[k] [31:24] VkFormat (0 = legacy, >0 = extended)
 *
 * System input registers (VS inputs):
 *   Reg 60: gl_VertexIndex (lane 0..31)
 *   Reg 61: gl_InstanceIndex (lane 0..31)
 *   Delivered when GHCI_S_VS_WORDS >= 62 after the last attribute of the warp.
 */

`timescale 1ns / 1ps
`default_nettype none

(* ram_style = "registers", rom_style = "distributed" *)
module atg_vf_conv (
	input wire clk,
	input wire rst_n,

	/* State setup from GHCI MMIO */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,

	/* Input attribute stream from atg_vf_fetch */
	input wire af_valid,
	output wire af_ready,
	input wire [3:0] af_attr,
	input wire [4:0] af_lane,
	input wire [127:0] af_raw,
	input wire af_oob,
	input wire af_last,

	/* Vertex and instance indices from vb stream */
	input wire vb_valid,
	input wire vb_ready,
	input wire [31:0] vb_index,
	input wire [31:0] vb_inst,
	input wire [4:0] vb_lane,

	/* Output to SU register file */
	output reg vl_we,
	output reg [5:0] vl_reg,
	output reg [4:0] vl_lane,
	output reg [31:0] vl_data,
	output reg conv_done
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	`include "atg_srgb.vh"
	`include "atg_fmt_info.vh"
	`include "atg_rop_unorm8.vh"

	/* Active-high reset nets */
	(* keep = "true" *) wire rst = !rst_n;
	(* keep = "true" *) wire rst_p = rst;
	(* keep = "true" *) wire rst_c = rst;
	(* keep = "true" *) wire rst_sys = rst;

	/* Distributed ROM for unorm8 conversion to avoid BRAM inference */
	(* rom_style = "distributed" *) reg [31:0] rom_unorm8 [0:255];
	integer r_i;
	initial begin
		for (r_i = 0; r_i < 256; r_i = r_i + 1)
			rom_unorm8[r_i] = atg_rop_unorm8(r_i[7:0]);
	end

	/* Registered MMIO signals to guarantee <= 16 fanout on all ports and internal nets */
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [8:0] st_idx_fmt;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [8:0] st_idx_dst;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [8:0] st_idx_vk;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [8:0] st_idx_en0;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [8:0] st_idx_en1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [8:0] st_idx_vs;

	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [31:0] st_wdata_fmt;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [31:0] st_wdata_dst;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [31:0] st_wdata_vk;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [31:0] st_wdata_en0;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [31:0] st_wdata_en1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [31:0] st_wdata_vs;

	(* equivalent_register_removal = "no", max_fanout = 16 *) reg st_we_fmt;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg st_we_dst;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg st_we_vk;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg st_we_en0;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg st_we_en1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg st_we_vs;

	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			st_we_fmt <= 1'b0;
			st_we_dst <= 1'b0;
			st_we_vk  <= 1'b0;
			st_we_en0 <= 1'b0;
			st_we_en1 <= 1'b0;
			st_we_vs  <= 1'b0;
		end else begin
			st_we_fmt <= st_we;
			st_we_dst <= st_we;
			st_we_vk  <= st_we;
			st_we_en0 <= st_we;
			st_we_en1 <= st_we;
			st_we_vs  <= st_we;
		end
	end

	always @(posedge clk) begin
		st_idx_fmt   <= st_idx;
		st_idx_dst   <= st_idx;
		st_idx_vk    <= st_idx;
		st_idx_en0   <= st_idx;
		st_idx_en1   <= st_idx;
		st_idx_vs    <= st_idx;

		st_wdata_fmt <= st_wdata;
		st_wdata_dst <= st_wdata;
		st_wdata_vk  <= st_wdata;
		st_wdata_en0 <= st_wdata;
		st_wdata_en1 <= st_wdata;
		st_wdata_vs  <= st_wdata;
	end

	wire st_match_dst = (st_idx_dst[8:4] == GHCI_S_ATTR_DST[8:4]);
	wire st_match_vk  = (st_idx_vk[8:4]  == GHCI_S_ATTR_DST[8:4]);
	wire st_match_en0 = (st_idx_en0[8:4] == GHCI_S_ATTR_DST[8:4]);
	wire st_match_en1 = (st_idx_en1[8:4] == GHCI_S_ATTR_DST[8:4]);

	wire [8:0] s_off;
	wire so_bo_unused;
	am_sub #(.W(9)) u_s_off (.a(st_idx_fmt), .b(GHCI_S_ATTR), .bi(1'b0),
		.d(s_off), .bo(so_bo_unused));
	wire s_desc = st_idx_fmt >= GHCI_S_ATTR && st_idx_fmt < GHCI_S_ATTR + 9'd32 && s_off[0];

	wire s_en_val0 = ({st_wdata_en0[31:24], st_wdata_en0[7:0]} != 16'd0);
	wire s_en_val1 = ({st_wdata_en1[31:24], st_wdata_en1[7:0]} != 16'd0);

	/* STATE: ATTR[k]_DESC 0x031 + 2k, ATTR_DST[k] 0x1C0 + k.
	 * s_dst, s_vk, and s_en are updated in separate always blocks.
	 */
	(* ram_style = "registers" *) reg [3:0] s_fmt [0:15];
	(* ram_style = "registers" *) reg [7:0] s_dst [0:15];
	(* ram_style = "registers" *) reg [7:0] s_vk [0:15];
	(* ram_style = "registers" *) reg [7:0] s_en_lo;
	(* ram_style = "registers" *) reg [7:0] s_en_hi;

	integer s_init_i;
	initial begin
		s_en_lo = 8'd0;
		s_en_hi = 8'd0;
		for (s_init_i = 0; s_init_i < 16; s_init_i = s_init_i + 1) begin
			s_fmt[s_init_i] = 4'd0;
			s_dst[s_init_i] = 8'd0;
			s_vk[s_init_i] = 8'd0;
		end
	end

	always @(posedge clk) begin
		if (st_we_fmt && s_desc)
			s_fmt[s_off[4:1]] <= st_wdata_fmt[19:16];
	end

	always @(posedge clk) begin
		if (st_we_dst && st_match_dst)
			s_dst[st_idx_dst[3:0]] <= st_wdata_dst[7:0];
	end

	always @(posedge clk) begin
		if (st_we_vk && st_match_vk)
			s_vk[st_idx_vk[3:0]] <= st_wdata_vk[31:24];
	end

	always @(posedge clk) begin
		if (st_we_en0 && st_match_en0 && !st_idx_en0[3])
			s_en_lo[st_idx_en0[2:0]] <= s_en_val0;
		if (st_we_en1 && st_match_en1 &&  st_idx_en1[3])
			s_en_hi[st_idx_en1[2:0]] <= s_en_val1;
	end

	/* STATE: used_regs_vs (from GHCI_S_VS_WORDS or 0x029) */
	reg [7:0] s_used_regs_vs;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] s_vs_ge62_r;
	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			s_used_regs_vs <= 8'd0;
			s_vs_ge62_r <= 4'd0;
		end else begin
			s_vs_ge62_r <= {4{(s_used_regs_vs >= 8'd62)}};
			if (st_we_vs && (st_idx_vs == GHCI_S_VS_WORDS || st_idx_vs == 9'h029))
				s_used_regs_vs <= st_wdata_vs[7:0];
		end
	end

	/* Replicated vertex/instance input registers: equivalent_register_removal = "no" */
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg b0_wr_i0, b0_wr_i1, b0_wr_s0, b0_wr_s1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg b1_wr_i0, b1_wr_i1, b1_wr_s0, b1_wr_s1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] lane_b0_i0, lane_b0_i1, lane_b0_s0, lane_b0_s1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] lane_b1_i0, lane_b1_i1, lane_b1_s0, lane_b1_s1;

	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [15:0] vb_idx_lo_b0, vb_idx_hi_b0;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [15:0] vb_idx_lo_b1, vb_idx_hi_b1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [15:0] vb_inst_lo_b0, vb_inst_hi_b0;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [15:0] vb_inst_lo_b1, vb_inst_hi_b1;

	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			b0_wr_i0 <= 1'b0;
			b0_wr_i1 <= 1'b0;
			b0_wr_s0 <= 1'b0;
			b0_wr_s1 <= 1'b0;
			b1_wr_i0 <= 1'b0;
			b1_wr_i1 <= 1'b0;
			b1_wr_s0 <= 1'b0;
			b1_wr_s1 <= 1'b0;
		end else begin
			b0_wr_i0 <= vb_valid && vb_ready && !vb_lane[4];
			b0_wr_i1 <= vb_valid && vb_ready && !vb_lane[4];
			b0_wr_s0 <= vb_valid && vb_ready && !vb_lane[4];
			b0_wr_s1 <= vb_valid && vb_ready && !vb_lane[4];

			b1_wr_i0 <= vb_valid && vb_ready && vb_lane[4];
			b1_wr_i1 <= vb_valid && vb_ready && vb_lane[4];
			b1_wr_s0 <= vb_valid && vb_ready && vb_lane[4];
			b1_wr_s1 <= vb_valid && vb_ready && vb_lane[4];
		end
	end

	always @(posedge clk) begin
		lane_b0_i0 <= vb_lane[3:0];
		lane_b0_i1 <= vb_lane[3:0];
		lane_b0_s0 <= vb_lane[3:0];
		lane_b0_s1 <= vb_lane[3:0];

		lane_b1_i0 <= vb_lane[3:0];
		lane_b1_i1 <= vb_lane[3:0];
		lane_b1_s0 <= vb_lane[3:0];
		lane_b1_s1 <= vb_lane[3:0];

		vb_idx_lo_b0 <= vb_index[15:0];
		vb_idx_hi_b0 <= vb_index[31:16];
		vb_idx_lo_b1 <= vb_index[15:0];
		vb_idx_hi_b1 <= vb_index[31:16];

		vb_inst_lo_b0 <= vb_inst[15:0];
		vb_inst_hi_b0 <= vb_inst[31:16];
		vb_inst_lo_b1 <= vb_inst[15:0];
		vb_inst_hi_b1 <= vb_inst[31:16];
	end

	/* 2-Bank 16-entry register storage: 8 independent arrays with exactly 16 FFs per word */
	(* ram_style = "registers" *) reg [15:0] v_idx_b0_lo [0:15];
	(* ram_style = "registers" *) reg [15:0] v_idx_b0_hi [0:15];
	(* ram_style = "registers" *) reg [15:0] v_idx_b1_lo [0:15];
	(* ram_style = "registers" *) reg [15:0] v_idx_b1_hi [0:15];

	(* ram_style = "registers" *) reg [15:0] v_inst_b0_lo [0:15];
	(* ram_style = "registers" *) reg [15:0] v_inst_b0_hi [0:15];
	(* ram_style = "registers" *) reg [15:0] v_inst_b1_lo [0:15];
	(* ram_style = "registers" *) reg [15:0] v_inst_b1_hi [0:15];

	integer b_i;
	always @(posedge clk) begin
		for (b_i = 0; b_i < 16; b_i = b_i + 1) begin
			if (b0_wr_i0 && (lane_b0_i0 == b_i[3:0]))
				v_idx_b0_lo[b_i] <= vb_idx_lo_b0;
		end
	end

	always @(posedge clk) begin
		for (b_i = 0; b_i < 16; b_i = b_i + 1) begin
			if (b0_wr_i1 && (lane_b0_i1 == b_i[3:0]))
				v_idx_b0_hi[b_i] <= vb_idx_hi_b0;
		end
	end

	always @(posedge clk) begin
		for (b_i = 0; b_i < 16; b_i = b_i + 1) begin
			if (b0_wr_s0 && (lane_b0_s0 == b_i[3:0]))
				v_inst_b0_lo[b_i] <= vb_inst_lo_b0;
		end
	end

	always @(posedge clk) begin
		for (b_i = 0; b_i < 16; b_i = b_i + 1) begin
			if (b0_wr_s1 && (lane_b0_s1 == b_i[3:0]))
				v_inst_b0_hi[b_i] <= vb_inst_hi_b0;
		end
	end

	always @(posedge clk) begin
		for (b_i = 0; b_i < 16; b_i = b_i + 1) begin
			if (b1_wr_i0 && (lane_b1_i0 == b_i[3:0]))
				v_idx_b1_lo[b_i] <= vb_idx_lo_b1;
		end
	end

	always @(posedge clk) begin
		for (b_i = 0; b_i < 16; b_i = b_i + 1) begin
			if (b1_wr_i1 && (lane_b1_i1 == b_i[3:0]))
				v_idx_b1_hi[b_i] <= vb_idx_hi_b1;
		end
	end

	always @(posedge clk) begin
		for (b_i = 0; b_i < 16; b_i = b_i + 1) begin
			if (b1_wr_s0 && (lane_b1_s0 == b_i[3:0]))
				v_inst_b1_lo[b_i] <= vb_inst_lo_b1;
		end
	end

	always @(posedge clk) begin
		for (b_i = 0; b_i < 16; b_i = b_i + 1) begin
			if (b1_wr_s1 && (lane_b1_s1 == b_i[3:0]))
				v_inst_b1_hi[b_i] <= vb_inst_hi_b1;
		end
	end

	/* System input delivery FSM */
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [5:0] sys_cnt_idx;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [5:0] sys_cnt_inst;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [5:0] sys_cnt_ctrl;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [4:1] sys_cnt_ctrl_a, sys_cnt_ctrl_b;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_active;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_active_c0;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_active_c1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_active_c2;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg sys_active_c0_a, sys_active_c0_b, sys_active_c0_c, sys_active_c0_d;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg sys_active_c1_a, sys_active_c1_b, sys_active_c1_c, sys_active_c1_d;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg sys_active_b0, sys_active_b1, sys_active_b2, sys_active_b3;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_active_ctrl;

	wire sys_is_inst = sys_cnt_ctrl[0];
	wire [5:0] sys_cnt_idx_next;
	wire [5:0] sys_cnt_inst_next;
	wire [5:0] sys_cnt_ctrl_next;
	wire sc_idx_unused, sc_inst_unused, sc_ctrl_unused;
	am_add #(.W(6)) u_sys_cnt_idx  (.a(sys_cnt_idx),  .b(6'd0), .ci(1'b1), .s(sys_cnt_idx_next),  .co(sc_idx_unused));
	am_add #(.W(6)) u_sys_cnt_inst (.a(sys_cnt_inst), .b(6'd0), .ci(1'b1), .s(sys_cnt_inst_next), .co(sc_inst_unused));
	am_add #(.W(6)) u_sys_cnt_ctrl (.a(sys_cnt_ctrl), .b(6'd0), .ci(1'b1), .s(sys_cnt_ctrl_next), .co(sc_ctrl_unused));

	/* Replicated read address signals: 8-bit halves so 4:16 decode fanout <= 9 */
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] sys_lane_i0_b0_l, sys_lane_i0_b0_h;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] sys_lane_i1_b0_l, sys_lane_i1_b0_h;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] sys_lane_s0_b0_l, sys_lane_s0_b0_h;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] sys_lane_s1_b0_l, sys_lane_s1_b0_h;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] sys_lane_i0_b1_l, sys_lane_i0_b1_h;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] sys_lane_i1_b1_l, sys_lane_i1_b1_h;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] sys_lane_s0_b1_l, sys_lane_s0_b1_h;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] sys_lane_s1_b1_l, sys_lane_s1_b1_h;

	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_bank_i0_lo, sys_bank_i0_hi;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_bank_i1_lo, sys_bank_i1_hi;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_bank_s0_lo, sys_bank_s0_hi;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_bank_s1_lo, sys_bank_s1_hi;
	reg [4:0] sys_lane_out;

	always @(posedge clk) begin
		sys_lane_i0_b0_l <= sys_active_c0_a ? sys_cnt_ctrl_a : 4'd0;
		sys_lane_i0_b0_h <= sys_active_c0_a ? sys_cnt_ctrl_a : 4'd0;
		sys_lane_i1_b0_l <= sys_active_c0_b ? sys_cnt_ctrl_a : 4'd0;
		sys_lane_i1_b0_h <= sys_active_c0_b ? sys_cnt_ctrl_a : 4'd0;
		sys_lane_i0_b1_l <= sys_active_c0_c ? sys_cnt_ctrl_a : 4'd0;
		sys_lane_i0_b1_h <= sys_active_c0_c ? sys_cnt_ctrl_a : 4'd0;
		sys_lane_i1_b1_l <= sys_active_c0_d ? sys_cnt_ctrl_a : 4'd0;
		sys_lane_i1_b1_h <= sys_active_c0_d ? sys_cnt_ctrl_a : 4'd0;

		sys_lane_s0_b0_l <= sys_active_c1_a ? sys_cnt_ctrl_b : 4'd0;
		sys_lane_s0_b0_h <= sys_active_c1_a ? sys_cnt_ctrl_b : 4'd0;
		sys_lane_s1_b0_l <= sys_active_c1_b ? sys_cnt_ctrl_b : 4'd0;
		sys_lane_s1_b0_h <= sys_active_c1_b ? sys_cnt_ctrl_b : 4'd0;
		sys_lane_s0_b1_l <= sys_active_c1_c ? sys_cnt_ctrl_b : 4'd0;
		sys_lane_s0_b1_h <= sys_active_c1_c ? sys_cnt_ctrl_b : 4'd0;
		sys_lane_s1_b1_l <= sys_active_c1_d ? sys_cnt_ctrl_b : 4'd0;
		sys_lane_s1_b1_h <= sys_active_c1_d ? sys_cnt_ctrl_b : 4'd0;
	end

	always @(posedge clk) begin
		sys_bank_i0_lo <= sys_cnt_ctrl[5];
		sys_bank_i0_hi <= sys_cnt_ctrl[5];
		sys_bank_i1_lo <= sys_cnt_ctrl[5];
		sys_bank_i1_hi <= sys_cnt_ctrl[5];
		sys_bank_s0_lo <= sys_cnt_ctrl[5];
		sys_bank_s0_hi <= sys_cnt_ctrl[5];
		sys_bank_s1_lo <= sys_cnt_ctrl[5];
		sys_bank_s1_hi <= sys_cnt_ctrl[5];
	end
	reg sys_is_inst_d;
	always @(posedge clk) begin
		sys_lane_out  <= sys_cnt_ctrl[5:1];
		sys_is_inst_d <= sys_is_inst;
	end

	wire [15:0] idx_b0_lo_rd  = {v_idx_b0_lo[sys_lane_i0_b0_h][15:8],  v_idx_b0_lo[sys_lane_i0_b0_l][7:0]};
	wire [15:0] idx_b0_hi_rd  = {v_idx_b0_hi[sys_lane_i1_b0_h][15:8],  v_idx_b0_hi[sys_lane_i1_b0_l][7:0]};
	wire [15:0] inst_b0_lo_rd = {v_inst_b0_lo[sys_lane_s0_b0_h][15:8], v_inst_b0_lo[sys_lane_s0_b0_l][7:0]};
	wire [15:0] inst_b0_hi_rd = {v_inst_b0_hi[sys_lane_s1_b0_h][15:8], v_inst_b0_hi[sys_lane_s1_b0_l][7:0]};

	wire [15:0] idx_b1_lo_rd  = {v_idx_b1_lo[sys_lane_i0_b1_h][15:8],  v_idx_b1_lo[sys_lane_i0_b1_l][7:0]};
	wire [15:0] idx_b1_hi_rd  = {v_idx_b1_hi[sys_lane_i1_b1_h][15:8],  v_idx_b1_hi[sys_lane_i1_b1_l][7:0]};
	wire [15:0] inst_b1_lo_rd = {v_inst_b1_lo[sys_lane_s0_b1_h][15:8], v_inst_b1_lo[sys_lane_s0_b1_l][7:0]};
	wire [15:0] inst_b1_hi_rd = {v_inst_b1_hi[sys_lane_s1_b1_h][15:8], v_inst_b1_hi[sys_lane_s1_b1_l][7:0]};

	reg [15:0] v_idx_lo_rd, v_idx_hi_rd;
	reg [15:0] v_inst_lo_rd, v_inst_hi_rd;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_is_inst_b0;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_is_inst_b1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_is_inst_b2;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg sys_is_inst_b3;
	reg sys_is_inst_reg;
	reg [4:0] sys_lane_r;
	reg sys_active_d, sys_active_pipe, sys_active_prev;

	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			sys_active_d    <= 1'b0;
			sys_active_pipe <= 1'b0;
			sys_active_prev <= 1'b0;
		end else begin
			sys_active_d    <= sys_active;
			sys_active_pipe <= sys_active_d;
			sys_active_prev <= sys_active_pipe;
		end
	end

	always @(posedge clk) begin
		v_idx_lo_rd[7:0]   <= sys_bank_i0_lo ? idx_b1_lo_rd[7:0]   : idx_b0_lo_rd[7:0];
		v_idx_lo_rd[15:8]  <= sys_bank_i0_hi ? idx_b1_lo_rd[15:8]  : idx_b0_lo_rd[15:8];
		v_idx_hi_rd[7:0]   <= sys_bank_i1_lo ? idx_b1_hi_rd[7:0]   : idx_b0_hi_rd[7:0];
		v_idx_hi_rd[15:8]  <= sys_bank_i1_hi ? idx_b1_hi_rd[15:8]  : idx_b0_hi_rd[15:8];
		v_inst_lo_rd[7:0]  <= sys_bank_s0_lo ? inst_b1_lo_rd[7:0]  : inst_b0_lo_rd[7:0];
		v_inst_lo_rd[15:8] <= sys_bank_s0_hi ? inst_b1_lo_rd[15:8] : inst_b0_lo_rd[15:8];
		v_inst_hi_rd[7:0]  <= sys_bank_s1_lo ? inst_b1_hi_rd[7:0]  : inst_b0_hi_rd[7:0];
		v_inst_hi_rd[15:8] <= sys_bank_s1_hi ? inst_b1_hi_rd[15:8] : inst_b0_hi_rd[15:8];
		sys_is_inst_b0 <= sys_is_inst_d;
		sys_is_inst_b1 <= sys_is_inst_d;
		sys_is_inst_b2 <= sys_is_inst_d;
		sys_is_inst_b3 <= sys_is_inst_d;
		sys_is_inst_reg <= sys_is_inst_d;
		sys_lane_r <= sys_lane_out;
	end

	wire [31:0] sys_data_pipe = {
		(sys_is_inst_b3 ? v_inst_hi_rd[15:8] : v_idx_hi_rd[15:8]),
		(sys_is_inst_b2 ? v_inst_hi_rd[7:0]  : v_idx_hi_rd[7:0]),
		(sys_is_inst_b1 ? v_inst_lo_rd[15:8] : v_idx_lo_rd[15:8]),
		(sys_is_inst_b0 ? v_inst_lo_rd[7:0]  : v_idx_lo_rd[7:0])
	};
	wire [5:0] sys_reg_pipe = sys_is_inst_reg ? 6'd61 : 6'd60;

	/* Forward declarations of stage c control signals needed by Stage 0 & Stage 1 */
	/* Replicated Stage 0/1/c control FFs (32 groups, each driving <= 8 non-reset payload FFs) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] s0_v_g;
	(* keep = "true", equivalent_register_removal = "no" *) reg [33:0] s1_v_g;
	(* keep = "true", equivalent_register_removal = "no" *) reg [37:0] c_v_g;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  c_i_g0, c_i_g1, c_i_g2, c_i_g3, c_i_g4, c_i_g5, c_i_g6, c_i_g7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  c_i_g8, c_i_g9, c_i_g10, c_i_g11, c_i_g12, c_i_g13, c_i_g14, c_i_g15, c_i_g16;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  c_i_g17, c_i_g18, c_i_g19, c_i_g20, c_i_g21, c_i_g22, c_i_g23, c_i_g24;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  c_i_g25, c_i_g26, c_i_g27, c_i_g28, c_i_g29, c_i_g30, c_i_g31, c_i_g32, c_i_g33;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  c_dst_g0, c_dst_g1, c_dst_g2, c_dst_g3, c_dst_g4, c_dst_g5, c_dst_g6, c_dst_g7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  c_dst_g8, c_dst_g9, c_dst_g10, c_dst_g11, c_dst_g12, c_dst_g13, c_dst_g14, c_dst_g15, c_dst_g16;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  c_dst_g17, c_dst_g18, c_dst_g19, c_dst_g20, c_dst_g21, c_dst_g22, c_dst_g23, c_dst_g24;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  c_dst_g25, c_dst_g26, c_dst_g27, c_dst_g28, c_dst_g29, c_dst_g30, c_dst_g31, c_dst_g32, c_dst_g33;
	(* keep = "true", equivalent_register_removal = "no" *) reg [33:0] s1_en_g;
	(* keep = "true", equivalent_register_removal = "no" *) reg c_v, c_v_pipe;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] c_dst;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] c_i, c_i_cvt, c_i_end;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] c_i_rep0, c_i_rep1, c_i_rep2, c_i_rep3, c_i_rep4, c_i_rep5;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] c_i_raw0, c_i_raw1, c_i_raw2, c_i_raw3, c_i_raw4;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] c_i_raw5, c_i_raw6, c_i_raw7, c_i_raw8, c_i_raw9;

	wire c_end = c_v && (c_i_end == c_dst[7:6]);
	wire c_ready = !c_v || c_end;
	wire s1_ready = !s1_v_g[0] || c_ready;
	wire s0_ready = !s0_v_g[0] || s1_ready;
	assign af_ready = s0_ready;

	/* Independent per-group handshake enables (<= 8 FFs per group, zero gate sharing) */
	wire s0_take_v0    = af_valid && (!s0_v_g[0]  || !s1_v_g[0]  || !c_v_g[0]  || (c_i_g0  == c_dst_g0));
	wire s0_take_v1    = af_valid && (!s0_v_g[1]  || !s1_v_g[1]  || !c_v_g[1]  || (c_i_g1  == c_dst_g1));
	wire s0_take_meta  = (!s0_v_g[2]  || !s1_v_g[19] || !c_v_g[19] || (c_i_g19 == c_dst_g19));
	wire s0_take_attr0 = (!s0_v_g[2]  || !s1_v_g[2]  || !c_v_g[2]  || (c_i_g2  == c_dst_g2));
	wire s0_take_attr1 = (!s0_v_g[3]  || !s1_v_g[3]  || !c_v_g[3]  || (c_i_g3  == c_dst_g3));
	wire s0_take_attr2 = (!s0_v_g[3]  || !s1_v_g[21] || !c_v_g[21] || (c_i_g21 == c_dst_g21));
	wire s0_take_attr3 = (!s0_v_g[4]  || !s1_v_g[22] || !c_v_g[22] || (c_i_g22 == c_dst_g22));
	wire s0_take_attr4 = (!s0_v_g[5]  || !s1_v_g[26] || !c_v_g[26] || (c_i_g26 == c_dst_g26));
	wire s0_take_attr5 = (!s0_v_g[6]  || !s1_v_g[27] || !c_v_g[27] || (c_i_g27 == c_dst_g27));
	wire s0_take_attr6 = (!s0_v_g[7]  || !s1_v_g[29] || !c_v_g[29] || (c_i_g29 == c_dst_g29));
	wire s0_take_attr7 = (!s0_v_g[8]  || !s1_v_g[30] || !c_v_g[30] || (c_i_g30 == c_dst_g30));
	wire s0_take_raw0  = (!s0_v_g[4]  || !s1_v_g[4]  || !c_v_g[4]  || (c_i_g4  == c_dst_g4));
	wire s0_take_raw1  = (!s0_v_g[5]  || !s1_v_g[5]  || !c_v_g[5]  || (c_i_g5  == c_dst_g5));
	wire s0_take_raw2  = (!s0_v_g[6]  || !s1_v_g[6]  || !c_v_g[6]  || (c_i_g6  == c_dst_g6));
	wire s0_take_raw3  = (!s0_v_g[7]  || !s1_v_g[7]  || !c_v_g[7]  || (c_i_g7  == c_dst_g7));
	wire s0_take_raw4  = (!s0_v_g[8]  || !s1_v_g[8]  || !c_v_g[8]  || (c_i_g8  == c_dst_g8));
	wire s0_take_raw5  = (!s0_v_g[9]  || !s1_v_g[9]  || !c_v_g[9]  || (c_i_g9  == c_dst_g9));
	wire s0_take_raw6  = (!s0_v_g[10] || !s1_v_g[10] || !c_v_g[10] || (c_i_g10 == c_dst_g10));
	wire s0_take_raw7  = (!s0_v_g[11] || !s1_v_g[11] || !c_v_g[11] || (c_i_g11 == c_dst_g11));

	wire s1_take_v0    = s0_v_g[0]  && (!s1_v_g[0]  || !c_v_g[0]  || (c_i_g0  == c_dst_g0));
	wire s1_take_v1    = s0_v_g[1]  && (!s1_v_g[1]  || !c_v_g[1]  || (c_i_g1  == c_dst_g1));
	wire s1_take_v2    = s0_v_g[10] && (!s1_v_g[16] || !c_v_g[16] || (c_i_g16 == c_dst_g16));
	wire s1_take_v3    = s0_v_g[11] && (!s1_v_g[25] || !c_v_g[25] || (c_i_g25 == c_dst_g25));
	wire s1_take_v4    = s0_v_g[9]  && (!s1_v_g[33] || !c_v_g[33] || (c_i_g33 == c_dst_g33));
	wire s1_take_meta0 = s0_v_g[2]  && (!s1_v_g[2]  || !c_v_g[2]  || (c_i_g2  == c_dst_g2));
	wire s1_take_meta1 = s0_v_g[10] && (!s1_v_g[12] || !c_v_g[12] || (c_i_g12 == c_dst_g12));
	wire s1_take_meta2 = s0_v_g[8]  && (!s1_v_g[18] || !c_v_g[18] || (c_i_g18 == c_dst_g18));
	wire s1_take_meta3 = s0_v_g[11] && (!s1_v_g[28] || !c_v_g[28] || (c_i_g28 == c_dst_g28));
	wire s1_take_cfg   = s0_v_g[3]  && (!s1_v_g[3]  || !c_v_g[3]  || (c_i_g3  == c_dst_g3));
	wire s1_take_cfg1  = s0_v_g[3]  && (!s1_v_g[23] || !c_v_g[23] || (c_i_g23 == c_dst_g23));
	wire s1_take_cfg2  = s0_v_g[9]  && (!s1_v_g[24] || !c_v_g[24] || (c_i_g24 == c_dst_g24));
	wire s1_take_cfg3  = s0_v_g[11] && (!s1_v_g[31] || !c_v_g[31] || (c_i_g31 == c_dst_g31));
	wire s1_take_vk0   = s0_v_g[4]  && (!s1_v_g[13] || !c_v_g[13] || (c_i_g13 == c_dst_g13));
	wire s1_take_vk1   = s0_v_g[5]  && (!s1_v_g[14] || !c_v_g[14] || (c_i_g14 == c_dst_g14));
	wire s1_take_vk2   = s0_v_g[6]  && (!s1_v_g[15] || !c_v_g[15] || (c_i_g15 == c_dst_g15));
	wire s1_take_vk3   = s0_v_g[7]  && (!s1_v_g[20] || !c_v_g[20] || (c_i_g20 == c_dst_g20));
	wire s1_take_vk4   = s0_v_g[8]  && (!s1_v_g[17] || !c_v_g[17] || (c_i_g17 == c_dst_g17));
	wire s1_take_raw0  = s0_v_g[4]  && (!s1_v_g[4]  || !c_v_g[4]  || (c_i_g4  == c_dst_g4));
	wire s1_take_raw1  = s0_v_g[5]  && (!s1_v_g[5]  || !c_v_g[5]  || (c_i_g5  == c_dst_g5));
	wire s1_take_raw2  = s0_v_g[6]  && (!s1_v_g[6]  || !c_v_g[6]  || (c_i_g6  == c_dst_g6));
	wire s1_take_raw3  = s0_v_g[7]  && (!s1_v_g[7]  || !c_v_g[7]  || (c_i_g7  == c_dst_g7));
	wire s1_take_raw4  = s0_v_g[8]  && (!s1_v_g[8]  || !c_v_g[8]  || (c_i_g8  == c_dst_g8));
	wire s1_take_raw5  = s0_v_g[9]  && (!s1_v_g[9]  || !c_v_g[9]  || (c_i_g9  == c_dst_g9));
	wire s1_take_raw6  = s0_v_g[10] && (!s1_v_g[10] || !c_v_g[10] || (c_i_g10 == c_dst_g10));
	wire s1_take_raw7  = s0_v_g[11] && (!s1_v_g[11] || !c_v_g[11] || (c_i_g11 == c_dst_g11));

	wire c_take   = s1_v_g[0]  && (!c_v_g[0]  || (c_i_g0  == c_dst_g0));
	wire c_take1  = s1_v_g[1]  && (!c_v_g[1]  || (c_i_g1  == c_dst_g1));
	wire c_take2  = s1_v_g[2]  && (!c_v_g[2]  || (c_i_g2  == c_dst_g2));
	wire c_take3  = s1_v_g[3]  && (!c_v_g[3]  || (c_i_g3  == c_dst_g3));
	wire c_take4  = s1_v_g[4]  && (!c_v_g[4]  || (c_i_g4  == c_dst_g4));
	wire c_take5  = s1_v_g[5]  && (!c_v_g[5]  || (c_i_g5  == c_dst_g5));
	wire c_take6  = s1_v_g[6]  && (!c_v_g[6]  || (c_i_g6  == c_dst_g6));
	wire c_take7  = s1_v_g[7]  && (!c_v_g[7]  || (c_i_g7  == c_dst_g7));
	wire c_take8  = s1_v_g[8]  && (!c_v_g[8]  || (c_i_g8  == c_dst_g8));
	wire c_take9  = s1_v_g[9]  && (!c_v_g[9]  || (c_i_g9  == c_dst_g9));
	wire c_take10 = s1_v_g[10] && (!c_v_g[10] || (c_i_g10 == c_dst_g10));
	wire c_take11 = s1_v_g[11] && (!c_v_g[11] || (c_i_g11 == c_dst_g11));
	wire c_take12 = s1_v_g[12] && (!c_v_g[12] || (c_i_g12 == c_dst_g12));
	wire c_take13 = s1_v_g[13] && (!c_v_g[13] || (c_i_g13 == c_dst_g13));
	wire c_take14 = s1_v_g[14] && (!c_v_g[14] || (c_i_g14 == c_dst_g14));
	wire c_take15 = s1_v_g[15] && (!c_v_g[15] || (c_i_g15 == c_dst_g15));
	wire c_take16 = s1_v_g[16] && (!c_v_g[16] || (c_i_g16 == c_dst_g16));
	wire c_take17 = s1_v_g[17] && (!c_v_g[17] || (c_i_g17 == c_dst_g17));
	wire c_take18 = s1_v_g[18] && (!c_v_g[18] || (c_i_g18 == c_dst_g18));
	wire c_take19 = s1_v_g[19] && (!c_v_g[19] || (c_i_g19 == c_dst_g19));
	wire c_take20 = s1_v_g[20] && (!c_v_g[20] || (c_i_g20 == c_dst_g20));
	wire c_take21 = s1_v_g[21] && (!c_v_g[21] || (c_i_g21 == c_dst_g21));
	wire c_take22 = s1_v_g[22] && (!c_v_g[22] || (c_i_g22 == c_dst_g22));
	wire c_take23 = s1_v_g[23] && (!c_v_g[23] || (c_i_g23 == c_dst_g23));
	wire c_take24 = s1_v_g[24] && (!c_v_g[24] || (c_i_g24 == c_dst_g24));
	wire c_take25 = s1_v_g[25] && (!c_v_g[25] || (c_i_g25 == c_dst_g25));
	wire c_take26 = s1_v_g[26] && (!c_v_g[26] || (c_i_g26 == c_dst_g26));
	wire c_take27 = s1_v_g[27] && (!c_v_g[27] || (c_i_g27 == c_dst_g27));
	wire c_take28 = s1_v_g[28] && (!c_v_g[28] || (c_i_g28 == c_dst_g28));
	wire c_take29 = s1_v_g[29] && (!c_v_g[29] || (c_i_g29 == c_dst_g29));
	wire c_take30 = s1_v_g[30] && (!c_v_g[30] || (c_i_g30 == c_dst_g30));
	wire c_take31 = s1_v_g[31] && (!c_v_g[31] || (c_i_g31 == c_dst_g31));
	wire c_take32 = s1_v_g[32] && (!c_v_g[32] || (c_i_g32 == c_dst_g32));
	(* keep = "true" *) wire c_take33_a = s1_v_g[33] && (!c_v_g[33] || (c_i_g33 == c_dst_g33));
	(* keep = "true" *) wire c_take33_b = s1_v_g[33] && (!c_v_g[33] || (c_i_g33 == c_dst_g33));

	/* Stage 0: capture af_* inputs directly at module boundary */
	reg [127:0] s0_raw;
	reg [4:0] s0_lane;
	reg s0_oob;
	reg s0_last;

	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_fmt;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_dst0;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_dst1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_dst2;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_dst3;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_dst4;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_vk0;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_vk1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_en0;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_en1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_en2;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] s0_attr_en3;

	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			s0_v_g <= 12'd0;
		end else begin
			if (s0_take_v0)
				s0_v_g[5:0]  <= 6'h3F;
			else if (s1_take_v0)
				s0_v_g[5:0]  <= 6'd0;
			if (s0_take_v1)
				s0_v_g[11:6] <= 6'h3F;
			else if (s1_take_v1)
				s0_v_g[11:6] <= 6'd0;
		end
	end

	always @(posedge clk) begin
		if (s0_take_meta) begin
			s0_lane <= af_lane;
			s0_oob  <= af_oob;
			s0_last <= af_last;
		end
	end

	always @(posedge clk) begin
		if (s0_take_attr0) begin
			s0_attr_fmt  <= af_attr;
			s0_attr_dst0 <= af_attr;
		end
		if (s0_take_attr1) s0_attr_vk0  <= af_attr;
		if (s0_take_attr4) s0_attr_vk1  <= af_attr;
		if (s0_take_attr2) begin
			s0_attr_dst1 <= af_attr;
			s0_attr_dst2 <= af_attr;
		end
		if (s0_take_attr5) begin
			s0_attr_dst3 <= af_attr;
			s0_attr_dst4 <= af_attr;
		end
		if (s0_take_attr3) begin
			s0_attr_en0  <= af_attr;
			s0_attr_en1  <= af_attr;
		end
		if (s0_take_attr6) s0_attr_en2 <= af_attr;
		if (s0_take_attr7) s0_attr_en3 <= af_attr;
	end

	always @(posedge clk) if (s0_take_raw0) s0_raw[15:0]    <= af_raw[15:0];
	always @(posedge clk) if (s0_take_raw1) s0_raw[31:16]   <= af_raw[31:16];
	always @(posedge clk) if (s0_take_raw2) s0_raw[47:32]   <= af_raw[47:32];
	always @(posedge clk) if (s0_take_raw3) s0_raw[63:48]   <= af_raw[63:48];
	always @(posedge clk) if (s0_take_raw4) s0_raw[79:64]   <= af_raw[79:64];
	always @(posedge clk) if (s0_take_raw5) s0_raw[95:80]   <= af_raw[95:80];
	always @(posedge clk) if (s0_take_raw6) s0_raw[111:96]  <= af_raw[111:96];
	always @(posedge clk) if (s0_take_raw7) s0_raw[127:112] <= af_raw[127:112];

	/* Stage 1: Read state tables using registered s0_attr_* addresses */
	wire [3:0] s_dst_lo_val = s_dst[s0_attr_dst0][3:0];
	wire [3:0] s_dst_hi_val = s_dst[s0_attr_dst1][7:4];
	wire [7:0] s_dst_val = {s_dst_hi_val, s_dst_lo_val};
	wire [1:0] s_dst_g0_val = s_dst[s0_attr_dst2][7:6];
	wire [1:0] s_dst_g1_val = s_dst[s0_attr_dst3][7:6];
	wire [1:0] s_dst_g2_val = s_dst[s0_attr_dst4][7:6];

	wire [3:0] s_vk_lo_val = s_vk[s0_attr_vk0][3:0];
	wire [3:0] s_vk_hi_val = s_vk[s0_attr_vk1][7:4];
	wire [7:0] s_vk_val = {s_vk_hi_val, s_vk_lo_val};

	wire [3:0] s_fmt_val = s_fmt[s0_attr_fmt];
	wire s_en_val_in0 = s0_attr_en0[3] ? s_en_hi[s0_attr_en0[2:0]] : s_en_lo[s0_attr_en0[2:0]];
	wire s_en_val_in1 = s0_attr_en1[3] ? s_en_hi[s0_attr_en1[2:0]] : s_en_lo[s0_attr_en1[2:0]];
	wire s_en_val_in2 = s0_attr_en2[3] ? s_en_hi[s0_attr_en2[2:0]] : s_en_lo[s0_attr_en2[2:0]];
	wire s_en_val_in3 = s0_attr_en3[3] ? s_en_hi[s0_attr_en3[2:0]] : s_en_lo[s0_attr_en3[2:0]];

	reg [127:0] s1_raw;
	reg [4:0] s1_lane;
	reg s1_oob;
	reg s1_last;
	reg [7:0] s1_dst;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] s1_dst_g0, s1_dst_g1, s1_dst_g2;
	reg [3:0] s1_fmt;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [7:0] s1_vk_0;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [7:0] s1_vk_1;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [7:0] s1_vk_2;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [7:0] s1_vk_3;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [7:0] s1_vk_4;

	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			s1_v_g <= 34'd0;
		end else begin
			if (s1_take_v0)
				s1_v_g[3:0]   <= 4'hF;
			else if (c_take)
				s1_v_g[3:0]   <= 4'd0;
			if (s1_take_v4)
				s1_v_g[7:4]   <= 4'hF;
			else if (c_take7)
				s1_v_g[7:4]   <= 4'd0;
			if (s1_take_v1)
				s1_v_g[15:8]  <= 8'hFF;
			else if (c_take1)
				s1_v_g[15:8]  <= 8'd0;
			if (s1_take_v2)
				s1_v_g[23:16] <= 8'hFF;
			else if (c_take16)
				s1_v_g[23:16] <= 8'd0;
			if (s1_take_v3)
				s1_v_g[29:24] <= 6'h3F;
			else if (c_take25)
				s1_v_g[29:24] <= 6'd0;
			if (s1_take_v4)
				s1_v_g[33:30] <= 4'hF;
			else if (c_take33_a)
				s1_v_g[33:30] <= 4'd0;
		end
	end

	always @(posedge clk) begin
		if (s1_take_meta0) begin
			s1_lane <= s0_lane;
			s1_oob  <= s0_oob;
			s1_last <= s0_last;
			s1_en_g[7:0]   <= {8{s_en_val_in0}};
		end
		if (s1_take_meta1)
			s1_en_g[15:8]  <= {8{s_en_val_in1}};
		if (s1_take_meta2)
			s1_en_g[23:16] <= {8{s_en_val_in2}};
		if (s1_take_meta3)
			s1_en_g[32:24] <= {9{s_en_val_in3}};
		if (s1_take_cfg3)
			s1_en_g[33]    <= s_en_val_in3;
	end

	always @(posedge clk) begin
		if (s1_take_cfg) begin
			s1_dst  <= s_dst_val;
			s1_fmt  <= s_fmt_val;
		end
		if (s1_take_cfg1)
			s1_dst_g0 <= s_dst_g0_val;
		if (s1_take_cfg2)
			s1_dst_g1 <= s_dst_g1_val;
		if (s1_take_cfg3)
			s1_dst_g2 <= s_dst_g2_val;
	end

	always @(posedge clk) if (s1_take_vk0) s1_vk_0 <= s_vk_val;
	always @(posedge clk) if (s1_take_vk1) s1_vk_1 <= s_vk_val;
	always @(posedge clk) if (s1_take_vk2) s1_vk_2 <= s_vk_val;
	always @(posedge clk) if (s1_take_vk3) s1_vk_3 <= s_vk_val;
	always @(posedge clk) if (s1_take_vk4) s1_vk_4 <= s_vk_val;

	always @(posedge clk) if (s1_take_raw0) s1_raw[15:0]    <= s0_raw[15:0];
	always @(posedge clk) if (s1_take_raw1) s1_raw[31:16]   <= s0_raw[31:16];
	always @(posedge clk) if (s1_take_raw2) s1_raw[47:32]   <= s0_raw[47:32];
	always @(posedge clk) if (s1_take_raw3) s1_raw[63:48]   <= s0_raw[63:48];
	always @(posedge clk) if (s1_take_raw4) s1_raw[79:64]   <= s0_raw[79:64];
	always @(posedge clk) if (s1_take_raw5) s1_raw[95:80]   <= s0_raw[95:80];
	always @(posedge clk) if (s1_take_raw6) s1_raw[111:96]  <= s0_raw[111:96];
	always @(posedge clk) if (s1_take_raw7) s1_raw[127:112] <= s0_raw[127:112];

	/* Stage c: Format conversion inputs */
	reg c_last;
	reg [15:0] c_raw_0, c_raw_1, c_raw_2, c_raw_3;
	reg [15:0] c_raw_4, c_raw_5, c_raw_6, c_raw_7;
	reg [4:0] c_lane;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] c_fmt_pipe;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [3:0] c_fmt_ncomp;
	(* ram_style = "registers" *) reg [7:0] c_vk;
	reg c_oob;

	wire [7:0] vk_eff0 = (s1_vk_0 != 8'd0) ? s1_vk_0 : 8'h44;
	wire [7:0] vk_eff1 = (s1_vk_1 != 8'd0) ? s1_vk_1 : 8'h44;
	wire [7:0] vk_eff2 = (s1_vk_2 != 8'd0) ? s1_vk_2 : 8'h44;
	wire [7:0] vk_eff3 = (s1_vk_3 != 8'd0) ? s1_vk_3 : 8'h44;
	wire [7:0] vk_eff4 = (s1_vk_4 != 8'd0) ? s1_vk_4 : 8'h44;

	wire [67:0] raw_inf0 = atg_fmt_info(vk_eff0);
	wire [67:0] raw_inf1 = atg_fmt_info(vk_eff1);
	wire [67:0] raw_inf2 = atg_fmt_info(vk_eff2);
	wire [67:0] raw_inf3 = atg_fmt_info(vk_eff3);
	wire [67:0] raw_inf4 = atg_fmt_info(vk_eff4);

	reg [13:0] c_inf_0;
	reg [13:0] c_inf_1;
	reg [13:0] c_inf_2;
	reg [13:0] c_inf_3;
	reg [11:0] c_inf_4;

	wire c_en_r0    = c_take4  && s1_en_g[4];
	wire c_en_r1    = c_take5  && s1_en_g[5];
	wire c_en_r2    = c_take6  && s1_en_g[6];
	wire c_en_r3    = c_take7  && s1_en_g[7];
	wire c_en_r4    = c_take8  && s1_en_g[8];
	wire c_en_r5    = c_take9  && s1_en_g[9];
	wire c_en_r6    = c_take10 && s1_en_g[10];
	wire c_en_r7    = c_take11 && s1_en_g[11];
	wire c_en_meta0 = c_take1  && s1_en_g[1];
	wire c_en_meta1 = c_take2  && s1_en_g[2];
	wire c_en_meta2 = c_take3  && s1_en_g[3];
	wire c_en_vk_hi = c_take32 && s1_en_g[32];
	wire c_en_meta3 = c_take12 && s1_en_g[12];
	wire c_en_meta4 = c_take20 && s1_en_g[20];
	wire c_en_meta5 = c_take21 && s1_en_g[21];
	wire c_en_meta6 = c_take22 && s1_en_g[22];
	wire c_en_meta7 = c_take29 && s1_en_g[29];
	wire c_en_meta8 = c_take30 && s1_en_g[30];
	wire c_en_meta9 = c_take31 && s1_en_g[31];
	wire c_en_inf0  = c_take   && s1_en_g[0];
	wire c_en_inf1  = c_take13 && s1_en_g[13];
	wire c_en_inf2  = c_take14 && s1_en_g[14];
	wire c_en_inf3  = c_take15 && s1_en_g[15];
	wire c_en_inf4  = c_take16 && s1_en_g[16];
	wire c_en_cv0   = c_take17 && s1_en_g[17];
	wire c_en_cv1   = c_take18 && s1_en_g[18];
	wire c_en_cv2   = c_take19 && s1_en_g[19];
	wire c_en_ci0   = c_take23 && s1_en_g[23];
	wire c_en_ci1   = c_take24 && s1_en_g[24];
	wire c_en_ci2   = c_take25 && s1_en_g[25];
	wire c_en_ci3   = c_take26 && s1_en_g[26];
	wire c_en_ci4   = c_take27 && s1_en_g[27];
	wire c_en_ci5   = c_take28 && s1_en_g[28];
	wire c_en_ci6   = c_take33_b && s1_en_g[33];

	always @(posedge clk) begin
		if (c_en_r0) c_raw_0 <= s1_raw[15:0];
		if (c_en_r1) c_raw_1 <= s1_raw[31:16];
		if (c_en_r2) c_raw_2 <= s1_raw[47:32];
		if (c_en_r3) c_raw_3 <= s1_raw[63:48];
		if (c_en_r4) c_raw_4 <= s1_raw[79:64];
		if (c_en_r5) c_raw_5 <= s1_raw[95:80];
		if (c_en_r6) c_raw_6 <= s1_raw[111:96];
		if (c_en_r7) c_raw_7 <= s1_raw[127:112];

		if (c_en_meta0) begin
			c_lane <= s1_lane;
			c_oob  <= s1_oob;
			c_last <= s1_last;
		end
		if (c_en_meta7) begin
			c_fmt_pipe  <= s1_fmt;
			c_fmt_ncomp <= s1_fmt;
		end
		if (c_en_meta1) c_dst <= s1_dst;
		if (c_en_meta2) c_vk[3:0] <= s1_vk_0[3:0];
		if (c_en_vk_hi) c_vk[7:4] <= s1_vk_0[7:4];
		if (c_en_meta8) begin
			c_dst_g0 <= s1_dst_g0; c_dst_g1 <= s1_dst_g0; c_dst_g2 <= s1_dst_g0;
			c_dst_g3 <= s1_dst_g0; c_dst_g4 <= s1_dst_g0;
		end
		if (c_en_meta9) begin
			c_dst_g5 <= s1_dst_g0; c_dst_g6 <= s1_dst_g0; c_dst_g7 <= s1_dst_g0;
			c_dst_g8 <= s1_dst_g0; c_dst_g9 <= s1_dst_g0;
		end
		if (c_en_meta3) begin
			c_dst_g10 <= s1_dst_g0; c_dst_g11 <= s1_dst_g0; c_dst_g12 <= s1_dst_g0;
			c_dst_g13 <= s1_dst_g0; c_dst_g14 <= s1_dst_g0;
		end
		if (c_en_meta4) begin
			c_dst_g15 <= s1_dst_g1; c_dst_g16 <= s1_dst_g1; c_dst_g17 <= s1_dst_g1;
			c_dst_g18 <= s1_dst_g1; c_dst_g19 <= s1_dst_g1; c_dst_g20 <= s1_dst_g1;
		end
		if (c_en_meta5) begin
			c_dst_g21 <= s1_dst_g1; c_dst_g22 <= s1_dst_g1; c_dst_g23 <= s1_dst_g2;
			c_dst_g24 <= s1_dst_g2; c_dst_g25 <= s1_dst_g2; c_dst_g26 <= s1_dst_g2;
		end
		if (c_en_meta6) begin
			c_dst_g27 <= s1_dst_g2; c_dst_g28 <= s1_dst_g2; c_dst_g29 <= s1_dst_g2;
			c_dst_g30 <= s1_dst_g2; c_dst_g31 <= s1_dst_g2; c_dst_g32 <= s1_dst_g2;
			c_dst_g33 <= s1_dst_g2;
		end

		if (c_en_inf0) c_inf_0 <= raw_inf0[13:0];
		if (c_en_inf1) c_inf_1 <= raw_inf1[27:14];
		if (c_en_inf2) c_inf_2 <= raw_inf2[41:28];
		if (c_en_inf3) c_inf_3 <= raw_inf3[55:42];
		if (c_en_inf4) c_inf_4 <= raw_inf4[67:56];
	end

	wire [127:0] c_raw = {c_raw_7, c_raw_6, c_raw_5, c_raw_4,
	                      c_raw_3, c_raw_2, c_raw_1, c_raw_0};

	wire [31:0] cvt_out;
	wire [67:0] cvt_inf = {c_inf_4, c_inf_3, c_inf_2, c_inf_1, c_inf_0};

	(* ram_style = "distributed", rom_style = "distributed" *)
	atg_fmt_cvt u_cvt (
		.clk(clk),
		.rst_n(rst_n),
		.i_raw(c_raw),
		.i_inf(cvt_inf),
		.i_k(c_i_cvt),
		.i_sten(1'b0),
		.o_val(cvt_out)
	);

	reg [2:0] ncomp;
	always @(*)
		case (c_fmt_ncomp)
		4'd0, 4'd8: ncomp = 3'd1;
		4'd1, 4'd6, 4'd9: ncomp = 3'd2;
		4'd2: ncomp = 3'd3;
		4'd3, 4'd4, 4'd5, 4'd7: ncomp = 3'd4;
		default: ncomp = 3'd0;
		endcase
	wire isint_l = c_fmt_ncomp == 4'd5 || c_fmt_ncomp == 4'd8 || c_fmt_ncomp == 4'd9;

	(* rom_style = "distributed" *) wire [22:0] vk_feat = atg_fmt_feat(c_vk, 1'b0, 1'b0);
	wire vk_ok = vk_feat[21];	/* VERTEX_BUFFER */
	wire vk_int = vk_ok && (cvt_inf[11:9] == ATG_FMT_UINT || cvt_inf[11:9] == ATG_FMT_SINT);
	wire isint = c_vk != 8'd0 ? vk_int : isint_l;

	/* The register of component c_i, and the next component. */
	wire [5:0] reg_c;
	wire [1:0] c_i_next;
	wire [1:0] c_i_next_0, c_i_next_1, c_i_next_2, c_i_next_3, c_i_next_4, c_i_next_5;
	wire rc_co_unused, cn_co_unused;
	wire cn0_co_unused, cn1_co_unused, cn2_co_unused, cn3_co_unused, cn4_co_unused, cn5_co_unused;
	am_add #(.W(6)) u_reg (.a(c_dst[5:0]), .b({4'd0, c_i}), .ci(1'b0),
		.s(reg_c), .co(rc_co_unused));
	am_add #(.W(2)) u_c_i (.a(c_i), .b(2'd0), .ci(1'b1), .s(c_i_next), .co(cn_co_unused));
	am_add #(.W(2)) u_c_i_0 (.a(c_i_rep0), .b(2'd0), .ci(1'b1), .s(c_i_next_0), .co(cn0_co_unused));
	am_add #(.W(2)) u_c_i_1 (.a(c_i_rep1), .b(2'd0), .ci(1'b1), .s(c_i_next_1), .co(cn1_co_unused));
	am_add #(.W(2)) u_c_i_2 (.a(c_i_rep2), .b(2'd0), .ci(1'b1), .s(c_i_next_2), .co(cn2_co_unused));
	am_add #(.W(2)) u_c_i_3 (.a(c_i_rep3), .b(2'd0), .ci(1'b1), .s(c_i_next_3), .co(cn3_co_unused));
	am_add #(.W(2)) u_c_i_4 (.a(c_i_rep4), .b(2'd0), .ci(1'b1), .s(c_i_next_4), .co(cn4_co_unused));
	am_add #(.W(2)) u_c_i_5 (.a(c_i_rep5), .b(2'd0), .ci(1'b1), .s(c_i_next_5), .co(cn5_co_unused));

	/* Control logic for stage c with reset (<= 14 FFs per control copy) */
	always @(posedge clk or posedge rst_c) begin
		if (rst_c) begin
			c_v <= 1'b0;
			c_v_pipe <= 1'b0;
			c_v_g <= 38'd0;
			c_i <= 2'd0;
			c_i_cvt <= 2'd0;
			c_i_end <= 2'd0;
			c_i_rep0 <= 2'd0; c_i_rep1 <= 2'd0; c_i_rep2 <= 2'd0;
			c_i_rep3 <= 2'd0; c_i_rep4 <= 2'd0; c_i_rep5 <= 2'd0;
			c_i_raw0 <= 2'd0; c_i_raw1 <= 2'd0; c_i_raw2 <= 2'd0; c_i_raw3 <= 2'd0; c_i_raw4 <= 2'd0;
			c_i_raw5 <= 2'd0; c_i_raw6 <= 2'd0; c_i_raw7 <= 2'd0; c_i_raw8 <= 2'd0; c_i_raw9 <= 2'd0;
			c_i_g0 <= 2'd0; c_i_g1 <= 2'd0; c_i_g2 <= 2'd0; c_i_g3 <= 2'd0;
			c_i_g4 <= 2'd0; c_i_g5 <= 2'd0; c_i_g6 <= 2'd0; c_i_g7 <= 2'd0;
			c_i_g8 <= 2'd0; c_i_g9 <= 2'd0; c_i_g10 <= 2'd0; c_i_g11 <= 2'd0;
			c_i_g12 <= 2'd0; c_i_g13 <= 2'd0; c_i_g14 <= 2'd0; c_i_g15 <= 2'd0; c_i_g16 <= 2'd0;
			c_i_g17 <= 2'd0; c_i_g18 <= 2'd0; c_i_g19 <= 2'd0; c_i_g20 <= 2'd0; c_i_g21 <= 2'd0;
			c_i_g22 <= 2'd0; c_i_g23 <= 2'd0; c_i_g24 <= 2'd0; c_i_g25 <= 2'd0; c_i_g26 <= 2'd0;
			c_i_g27 <= 2'd0; c_i_g28 <= 2'd0; c_i_g29 <= 2'd0; c_i_g30 <= 2'd0; c_i_g31 <= 2'd0;
			c_i_g32 <= 2'd0; c_i_g33 <= 2'd0;
		end else begin
			if (c_v_g[10]) begin
				c_i <= c_i_next;
				c_i_cvt <= c_i_next;
				c_i_end <= c_i_next;
				c_i_raw0 <= c_i_next; c_i_raw1 <= c_i_next; c_i_raw2 <= c_i_next; c_i_raw3 <= c_i_next; c_i_raw4 <= c_i_next;
			end
			if (c_v_g[11]) begin
				c_i_rep0 <= c_i_next_0;
				c_i_raw5 <= c_i_next_0; c_i_raw6 <= c_i_next_0; c_i_raw7 <= c_i_next_0; c_i_raw8 <= c_i_next_0; c_i_raw9 <= c_i_next_0;
				c_i_g0 <= c_i_next_0;
			end
			if (c_v_g[34]) begin
				c_i_rep1 <= c_i_next_1;
				c_i_g1 <= c_i_next_1; c_i_g2 <= c_i_next_1; c_i_g3 <= c_i_next_1; c_i_g4 <= c_i_next_1;
				c_i_g5 <= c_i_next_1; c_i_g6 <= c_i_next_1; c_i_g7 <= c_i_next_1;
			end
			if (c_v_g[35]) begin
				c_i_rep2 <= c_i_next_2;
				c_i_g8 <= c_i_next_2; c_i_g9 <= c_i_next_2; c_i_g10 <= c_i_next_2; c_i_g11 <= c_i_next_2;
				c_i_g12 <= c_i_next_2; c_i_g13 <= c_i_next_2; c_i_g14 <= c_i_next_2;
			end
			if (c_v_g[36]) begin
				c_i_rep3 <= c_i_next_3;
				c_i_g15 <= c_i_next_3; c_i_g16 <= c_i_next_3; c_i_g17 <= c_i_next_3; c_i_g18 <= c_i_next_3;
				c_i_g19 <= c_i_next_3; c_i_g20 <= c_i_next_3; c_i_g21 <= c_i_next_3;
			end
			if (c_v_g[15]) begin
				c_i_rep4 <= c_i_next_4;
				c_i_g22 <= c_i_next_4; c_i_g23 <= c_i_next_4; c_i_g24 <= c_i_next_4; c_i_g25 <= c_i_next_4;
				c_i_g26 <= c_i_next_4; c_i_g27 <= c_i_next_4;
			end
			if (c_v_g[37]) begin
				c_i_rep5 <= c_i_next_5;
				c_i_g28 <= c_i_next_5; c_i_g29 <= c_i_next_5; c_i_g30 <= c_i_next_5; c_i_g31 <= c_i_next_5;
				c_i_g32 <= c_i_next_5; c_i_g33 <= c_i_next_5;
			end

			if (c_end) begin
				c_v <= 1'b0;
				c_v_pipe <= 1'b0;
				c_v_g[9:0] <= 10'd0;
			end
			if (c_v_g[6] && (c_i_g6 == c_dst_g6))
				c_v_g[19:10] <= 10'd0;
			if (c_v_g[7] && (c_i_g7 == c_dst_g7))
				c_v_g[37:20] <= 18'd0;

			if (c_en_cv0) begin
				c_v <= 1'b1;
				c_v_pipe <= 1'b1;
				c_v_g[9:0] <= 10'h3FF;
			end
			if (c_en_cv1)
				c_v_g[19:10] <= 10'h3FF;
			if (c_en_cv2)
				c_v_g[37:20] <= 18'h3FFFF;

			if (c_en_ci0) begin
				c_i <= 2'd0;
				c_i_cvt <= 2'd0;
				c_i_end <= 2'd0;
				c_i_raw0 <= 2'd0; c_i_raw1 <= 2'd0; c_i_raw2 <= 2'd0; c_i_raw3 <= 2'd0; c_i_raw4 <= 2'd0;
			end
			if (c_en_ci1) begin
				c_i_rep0 <= 2'd0;
				c_i_raw5 <= 2'd0; c_i_raw6 <= 2'd0; c_i_raw7 <= 2'd0; c_i_raw8 <= 2'd0; c_i_raw9 <= 2'd0;
				c_i_g0 <= 2'd0;
			end
			if (c_en_ci2) begin
				c_i_rep1 <= 2'd0;
				c_i_g1 <= 2'd0; c_i_g2 <= 2'd0; c_i_g3 <= 2'd0; c_i_g4 <= 2'd0;
				c_i_g5 <= 2'd0; c_i_g6 <= 2'd0; c_i_g7 <= 2'd0;
			end
			if (c_en_ci3) begin
				c_i_rep2 <= 2'd0;
				c_i_g8 <= 2'd0; c_i_g9 <= 2'd0; c_i_g10 <= 2'd0; c_i_g11 <= 2'd0;
				c_i_g12 <= 2'd0; c_i_g13 <= 2'd0; c_i_g14 <= 2'd0;
			end
			if (c_en_ci4) begin
				c_i_rep3 <= 2'd0;
				c_i_g15 <= 2'd0; c_i_g16 <= 2'd0; c_i_g17 <= 2'd0; c_i_g18 <= 2'd0;
				c_i_g19 <= 2'd0; c_i_g20 <= 2'd0; c_i_g21 <= 2'd0;
			end
			if (c_en_ci5) begin
				c_i_rep4 <= 2'd0;
				c_i_g22 <= 2'd0; c_i_g23 <= 2'd0; c_i_g24 <= 2'd0; c_i_g25 <= 2'd0;
				c_i_g26 <= 2'd0; c_i_g27 <= 2'd0;
			end
			if (c_en_ci6) begin
				c_i_rep5 <= 2'd0;
				c_i_g28 <= 2'd0; c_i_g29 <= 2'd0; c_i_g30 <= 2'd0; c_i_g31 <= 2'd0;
				c_i_g32 <= 2'd0; c_i_g33 <= 2'd0;
			end
		end
	end

	/* 7-stage pipeline shift registers */
	(* ram_style = "registers", shreg_extract = "no", max_fanout = 16 *) reg [6:0] p_v;
	(* ram_style = "registers", shreg_extract = "no", max_fanout = 16 *) reg [41:0] p_reg;
	(* ram_style = "registers", shreg_extract = "no" *) reg [34:0] p_lane;
	(* ram_style = "registers", shreg_extract = "no", max_fanout = 16 *) reg [6:0] p_fin;
	(* ram_style = "registers", shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [6:0] p_fin_act, p_fin_c0, p_fin_c1, p_fin_c2;

	wire in_v = c_v_pipe;
	wire [5:0] in_reg = reg_c;
	wire [4:0] in_lane = c_lane;
	wire [1:0] in_i = c_i_cvt;
	wire [3:0] in_fmt = c_fmt_pipe;
	wire [7:0] in_vk = c_vk;
	wire in_vk_ok = vk_ok;
	wire in_isint = isint;
	wire in_oob = c_oob;
	wire in_fill = (c_vk == 8'd0) && ({1'b0, c_i_cvt} >= ncomp);

	wire [31:0] in_w32;
	wire [7:0] in_w8;
	assign in_w32[3:0]   = (c_i_raw0 == 2'd0) ? c_raw[3:0]   : (c_i_raw0 == 2'd1) ? c_raw[35:32] : (c_i_raw0 == 2'd2) ? c_raw[67:64]  : c_raw[99:96];
	assign in_w32[7:4]   = (c_i_raw1 == 2'd0) ? c_raw[7:4]   : (c_i_raw1 == 2'd1) ? c_raw[39:36] : (c_i_raw1 == 2'd2) ? c_raw[71:68]  : c_raw[103:100];
	assign in_w32[11:8]  = (c_i_raw2 == 2'd0) ? c_raw[11:8]  : (c_i_raw2 == 2'd1) ? c_raw[43:40] : (c_i_raw2 == 2'd2) ? c_raw[75:72]  : c_raw[107:104];
	assign in_w32[15:12] = (c_i_raw3 == 2'd0) ? c_raw[15:12] : (c_i_raw3 == 2'd1) ? c_raw[47:44] : (c_i_raw3 == 2'd2) ? c_raw[79:76]  : c_raw[111:108];
	assign in_w32[19:16] = (c_i_raw4 == 2'd0) ? c_raw[19:16] : (c_i_raw4 == 2'd1) ? c_raw[51:48] : (c_i_raw4 == 2'd2) ? c_raw[83:80]  : c_raw[115:112];
	assign in_w32[23:20] = (c_i_raw5 == 2'd0) ? c_raw[23:20] : (c_i_raw5 == 2'd1) ? c_raw[55:52] : (c_i_raw5 == 2'd2) ? c_raw[87:84]  : c_raw[119:116];
	assign in_w32[27:24] = (c_i_raw6 == 2'd0) ? c_raw[27:24] : (c_i_raw6 == 2'd1) ? c_raw[59:56] : (c_i_raw6 == 2'd2) ? c_raw[91:88]  : c_raw[123:120];
	assign in_w32[31:28] = (c_i_raw7 == 2'd0) ? c_raw[31:28] : (c_i_raw7 == 2'd1) ? c_raw[63:60] : (c_i_raw7 == 2'd2) ? c_raw[95:92]  : c_raw[127:124];
	assign in_w8[3:0]    = (c_i_raw8 == 2'd0) ? c_raw[3:0]   : (c_i_raw8 == 2'd1) ? c_raw[11:8]  : (c_i_raw8 == 2'd2) ? c_raw[19:16]  : c_raw[27:24];
	assign in_w8[7:4]    = (c_i_raw9 == 2'd0) ? c_raw[7:4]   : (c_i_raw9 == 2'd1) ? c_raw[15:12] : (c_i_raw9 == 2'd2) ? c_raw[23:20]  : c_raw[31:28];

	wire in_fin = (c_end && c_last) || (c_take && !s1_en_g[0] && s1_last);

	/* Precomputed legacy datapath classification to eliminate logic levels at output */
	wire in_use_cvt = !in_oob && (
		(in_vk != 8'd0 && in_vk_ok) ||
		(in_vk == 8'd0 && !in_fill && (in_fmt == 4'd6 || in_fmt == 4'd7))
	);
	wire in_is_fill = in_oob || (in_vk != 8'd0 && !in_vk_ok) || in_fill;
	wire [31:0] in_fill_val = (in_i != 2'd3) ? 32'd0 : (in_isint ? 32'd1 : 32'h3F800000);

	/* Stage 0 payload registers (nibble-sliced p0_is_fill & p0_fmt for <= 16 loads) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] p0_is_fill_b;
	reg [31:0] p0_fill_val;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] p0_fmt_b0, p0_fmt_b1, p0_fmt_b2, p0_fmt_b3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] p0_fmt_b4, p0_fmt_b5, p0_fmt_b6, p0_fmt_b7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] p0_w8_lo, p0_w8_lo_b, p0_w8_hi, p0_w8_hi_b;
	reg [31:0] p0_w32;

	/* Stage 1 unorm8 ROM lookup */
	wire [31:0] p0_unorm8_lo_a = rom_unorm8[p0_w8_lo];
	wire [31:0] p0_unorm8_lo_b = rom_unorm8[p0_w8_lo_b];
	wire [31:0] p0_unorm8_hi_a = rom_unorm8[p0_w8_hi];
	wire [31:0] p0_unorm8_hi_b = rom_unorm8[p0_w8_hi_b];
	wire [31:0] p0_unorm8_lo = {p0_unorm8_lo_b[31:8], p0_unorm8_lo_a[7:0]};
	wire [31:0] p0_unorm8_hi = {p0_unorm8_hi_b[31:24], p0_unorm8_hi_a[23:0]};
	reg [15:0] p1_legacy_lo;
	reg [15:0] p1_legacy_hi;
	always @(*) begin
		if (p0_is_fill_b[0])      p1_legacy_lo[3:0] = p0_fill_val[3:0];
		else if (p0_fmt_b0 == 4'd4) p1_legacy_lo[3:0] = p0_unorm8_lo[3:0];
		else if (p0_fmt_b0 == 4'd5) p1_legacy_lo[3:0] = p0_w8_lo_b[3:0];
		else                        p1_legacy_lo[3:0] = p0_w32[3:0];

		if (p0_is_fill_b[1])      p1_legacy_lo[7:4] = p0_fill_val[7:4];
		else if (p0_fmt_b1 == 4'd4) p1_legacy_lo[7:4] = p0_unorm8_lo[7:4];
		else if (p0_fmt_b1 == 4'd5) p1_legacy_lo[7:4] = p0_w8_lo_b[7:4];
		else                        p1_legacy_lo[7:4] = p0_w32[7:4];

		if (p0_is_fill_b[2])      p1_legacy_lo[11:8] = p0_fill_val[11:8];
		else if (p0_fmt_b2 == 4'd4) p1_legacy_lo[11:8] = p0_unorm8_lo[11:8];
		else if (p0_fmt_b2 == 4'd5) p1_legacy_lo[11:8] = 4'd0;
		else                        p1_legacy_lo[11:8] = p0_w32[11:8];

		if (p0_is_fill_b[3])      p1_legacy_lo[15:12] = p0_fill_val[15:12];
		else if (p0_fmt_b3 == 4'd4) p1_legacy_lo[15:12] = p0_unorm8_lo[15:12];
		else if (p0_fmt_b3 == 4'd5) p1_legacy_lo[15:12] = 4'd0;
		else                        p1_legacy_lo[15:12] = p0_w32[15:12];

		if (p0_is_fill_b[4])      p1_legacy_hi[3:0] = p0_fill_val[19:16];
		else if (p0_fmt_b4 == 4'd4) p1_legacy_hi[3:0] = p0_unorm8_hi[19:16];
		else if (p0_fmt_b4 == 4'd5) p1_legacy_hi[3:0] = 4'd0;
		else                        p1_legacy_hi[3:0] = p0_w32[19:16];

		if (p0_is_fill_b[5])      p1_legacy_hi[7:4] = p0_fill_val[23:20];
		else if (p0_fmt_b5 == 4'd4) p1_legacy_hi[7:4] = p0_unorm8_hi[23:20];
		else if (p0_fmt_b5 == 4'd5) p1_legacy_hi[7:4] = 4'd0;
		else                        p1_legacy_hi[7:4] = p0_w32[23:20];

		if (p0_is_fill_b[6])      p1_legacy_hi[11:8] = p0_fill_val[27:24];
		else if (p0_fmt_b6 == 4'd4) p1_legacy_hi[11:8] = p0_unorm8_hi[27:24];
		else if (p0_fmt_b6 == 4'd5) p1_legacy_hi[11:8] = 4'd0;
		else                        p1_legacy_hi[11:8] = p0_w32[27:24];

		if (p0_is_fill_b[7])      p1_legacy_hi[15:12] = p0_fill_val[31:28];
		else if (p0_fmt_b7 == 4'd4) p1_legacy_hi[15:12] = p0_unorm8_hi[31:28];
		else if (p0_fmt_b7 == 4'd5) p1_legacy_hi[15:12] = 4'd0;
		else                        p1_legacy_hi[15:12] = p0_w32[31:28];
	end

	/* Pipelined legacy/fill/oob word generation */
	(* ram_style = "registers", shreg_extract = "no" *) reg [31:0] p_legacy_1;
	(* ram_style = "registers", shreg_extract = "no" *) reg [31:0] p_legacy_2;
	(* ram_style = "registers", shreg_extract = "no" *) reg [31:0] p_legacy_3;
	(* ram_style = "registers", shreg_extract = "no" *) reg [31:0] p_legacy_4;
	(* ram_style = "registers", shreg_extract = "no" *) reg [31:0] p_legacy_5;
	(* ram_style = "registers", shreg_extract = "no" *) reg [31:0] p_legacy_6;

	(* ram_style = "registers", shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [6:0] p_is_cvt_b0, p_is_cvt_b1, p_is_cvt_b2, p_is_cvt_b3;

	/* Shift register control signals with synchronous reset */
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			p_v <= 7'd0;
			p_fin <= 7'd0;
			p_fin_act <= 7'd0; p_fin_c0 <= 7'd0; p_fin_c1 <= 7'd0; p_fin_c2 <= 7'd0;
			p_is_cvt_b0 <= 7'd0; p_is_cvt_b1 <= 7'd0;
			p_is_cvt_b2 <= 7'd0; p_is_cvt_b3 <= 7'd0;
		end else begin
			p_v <= {p_v[5:0], in_v};
			p_fin <= {p_fin[5:0], in_fin};
			p_fin_act <= {p_fin_act[5:0], in_fin};
			p_fin_c0  <= {p_fin_c0[5:0],  in_fin};
			p_fin_c1  <= {p_fin_c1[5:0],  in_fin};
			p_fin_c2  <= {p_fin_c2[5:0],  in_fin};
			p_is_cvt_b0 <= {p_is_cvt_b0[5:0], in_use_cvt};
			p_is_cvt_b1 <= {p_is_cvt_b1[5:0], in_use_cvt};
			p_is_cvt_b2 <= {p_is_cvt_b2[5:0], in_use_cvt};
			p_is_cvt_b3 <= {p_is_cvt_b3[5:0], in_use_cvt};
		end
	end

	/* Shift register payload signals without reset */
	always @(posedge clk) begin
		p_reg <= {p_reg[35:0], in_reg};
		p_lane <= {p_lane[29:0], in_lane};

		p0_is_fill_b <= {8{in_is_fill}};
		p0_fill_val <= in_fill_val;
		p0_fmt_b0 <= in_fmt; p0_fmt_b1 <= in_fmt; p0_fmt_b2 <= in_fmt; p0_fmt_b3 <= in_fmt;
		p0_fmt_b4 <= in_fmt; p0_fmt_b5 <= in_fmt; p0_fmt_b6 <= in_fmt; p0_fmt_b7 <= in_fmt;
		p0_w8_lo <= in_w8;
		p0_w8_lo_b <= in_w8;
		p0_w8_hi <= in_w8;
		p0_w8_hi_b <= in_w8;
		p0_w32 <= in_w32;

		p_legacy_1 <= {p1_legacy_hi, p1_legacy_lo};
		p_legacy_2 <= p_legacy_1;
		p_legacy_3 <= p_legacy_2;
		p_legacy_4 <= p_legacy_3;
		p_legacy_5 <= p_legacy_4;
		p_legacy_6 <= p_legacy_5;
	end

	wire [5:0] out_reg = p_reg[41:36];
	wire [4:0] out_lane = p_lane[34:30];

	/* Clean byte-sliced output data mux (<= 16 loads per FF bit) */
	wire [15:0] p_word_lo = {
		p_is_cvt_b1[6] ? cvt_out[15:8] : p_legacy_6[15:8],
		p_is_cvt_b0[6] ? cvt_out[7:0]  : p_legacy_6[7:0]
	};
	wire [15:0] p_word_hi = {
		p_is_cvt_b3[6] ? cvt_out[31:24] : p_legacy_6[31:24],
		p_is_cvt_b2[6] ? cvt_out[23:16] : p_legacy_6[23:16]
	};

	(* keep = "true", equivalent_register_removal = "no" *) reg vb_seen, vb_seen_b;
	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			vb_seen   <= 1'b0;
			vb_seen_b <= 1'b0;
		end else if (vb_valid && vb_ready) begin
			vb_seen   <= 1'b1;
			vb_seen_b <= 1'b1;
		end else if (conv_done) begin
			vb_seen   <= 1'b0;
			vb_seen_b <= 1'b0;
		end
	end

	/* Replicated system input start triggers to limit fanout */
	wire sys_start      = p_fin[6] & vb_seen;
	wire sys_start_act  = p_fin_act[6] & vb_seen;
	wire sys_start_cnt0 = p_fin_c0[6] & vb_seen_b;
	wire sys_start_cnt1 = p_fin_c1[6] & vb_seen_b;
	wire sys_start_cnt2 = p_fin_c2[6] & vb_seen_b;

	/* System input & output control logic with reset */
	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			vl_we <= 1'b0;
			conv_done <= 1'b0;
			sys_active <= 1'b0;
			sys_active_c0 <= 1'b0;
			sys_active_c1 <= 1'b0;
			sys_active_c2 <= 1'b0;
			sys_active_c0_a <= 1'b0; sys_active_c0_b <= 1'b0; sys_active_c0_c <= 1'b0; sys_active_c0_d <= 1'b0;
			sys_active_c1_a <= 1'b0; sys_active_c1_b <= 1'b0; sys_active_c1_c <= 1'b0; sys_active_c1_d <= 1'b0;
			sys_active_b0 <= 1'b0; sys_active_b1 <= 1'b0; sys_active_b2 <= 1'b0; sys_active_b3 <= 1'b0;
			sys_active_ctrl <= 1'b0;
			sys_cnt_idx  <= 6'd0;
			sys_cnt_inst <= 6'd0;
			sys_cnt_ctrl <= 6'd0;
			sys_cnt_ctrl_a <= 4'd0;
			sys_cnt_ctrl_b <= 4'd0;
		end else begin
			conv_done <= 1'b0;
			if (sys_active_c0) sys_cnt_idx  <= sys_cnt_idx_next;
			else if (sys_start_cnt0) sys_cnt_idx <= 6'd0;
			if (sys_active_c1) sys_cnt_inst <= sys_cnt_inst_next;
			else if (sys_start_cnt1) sys_cnt_inst <= 6'd0;
			if (sys_active_c2) begin
				sys_cnt_ctrl   <= sys_cnt_ctrl_next;
				sys_cnt_ctrl_a <= sys_cnt_ctrl_next[4:1];
				sys_cnt_ctrl_b <= sys_cnt_ctrl_next[4:1];
			end else if (sys_start_cnt2) begin
				sys_cnt_ctrl   <= 6'd0;
				sys_cnt_ctrl_a <= 4'd0;
				sys_cnt_ctrl_b <= 4'd0;
			end
			if (sys_active) begin
				if (sys_cnt_ctrl == 6'd63) begin
					sys_active <= 1'b0;
					sys_active_c0 <= 1'b0;
					sys_active_c1 <= 1'b0;
					sys_active_c2 <= 1'b0;
					sys_active_c0_a <= 1'b0; sys_active_c0_b <= 1'b0; sys_active_c0_c <= 1'b0; sys_active_c0_d <= 1'b0;
					sys_active_c1_a <= 1'b0; sys_active_c1_b <= 1'b0; sys_active_c1_c <= 1'b0; sys_active_c1_d <= 1'b0;
				end
			end else begin
				if (p_fin[6]) begin
					if (sys_start)
						sys_active <= 1'b1;
					else
						conv_done <= 1'b1;
				end
				if (sys_start_act) begin
					sys_active_c0 <= 1'b1;
					sys_active_c1 <= 1'b1;
					sys_active_c2 <= 1'b1;
					sys_active_c0_a <= 1'b1; sys_active_c0_b <= 1'b1; sys_active_c0_c <= 1'b1; sys_active_c0_d <= 1'b1;
					sys_active_c1_a <= 1'b1; sys_active_c1_b <= 1'b1; sys_active_c1_c <= 1'b1; sys_active_c1_d <= 1'b1;
				end
			end
			sys_active_b0   <= sys_active_d;
			sys_active_b1   <= sys_active_d;
			sys_active_b2   <= sys_active_d;
			sys_active_b3   <= sys_active_d;
			sys_active_ctrl <= sys_active_d;

			if (sys_active_pipe) begin
				vl_we <= 1'b1;
			end else begin
				if (!sys_active_pipe && sys_active_prev)
					conv_done <= 1'b1;
				vl_we <= p_v[6];
			end
		end
	end

	/* Output data path registers without reset */
	always @(posedge clk) begin
		vl_reg <= sys_active_ctrl ? sys_reg_pipe : out_reg;
		vl_lane <= sys_active_ctrl ? sys_lane_r : out_lane;
		vl_data[7:0]   <= sys_active_b0 ? sys_data_pipe[7:0]   : p_word_lo[7:0];
		vl_data[15:8]  <= sys_active_b1 ? sys_data_pipe[15:8]  : p_word_lo[15:8];
		vl_data[23:16] <= sys_active_b2 ? sys_data_pipe[23:16] : p_word_hi[7:0];
		vl_data[31:24] <= sys_active_b3 ? sys_data_pipe[31:24] : p_word_hi[15:8];
	end

	wire unused_ok = &{1'b0, st_wdata[23:20], st_wdata[15:8], s_off[8:5], cvt_inf[67:12],
		cvt_inf[8:0], vk_feat[22], vk_feat[20:0], sc_idx_unused, sc_inst_unused, sc_ctrl_unused,
		cn0_co_unused, cn1_co_unused, cn2_co_unused, cn3_co_unused, cn4_co_unused, cn5_co_unused,
		p0_unorm8_lo[31:16], p0_unorm8_hi[15:0],
		s1_raw[63:16], s1_raw[127:80]};
endmodule

`default_nettype wire
