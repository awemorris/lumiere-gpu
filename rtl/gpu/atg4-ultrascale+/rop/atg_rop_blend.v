/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_blend: ROP blend: converts fp32 colour to the render-target
 * format, blends with the destination pixels (BLEND factors and ops,
 * BLEND_CONST), applies WRITE_MASK; a fixed pipeline used by atg_rop_wb.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

`ifndef CFG_ROP_MRT_COUNT
`define CFG_ROP_MRT_COUNT 8
`endif

/* verilator lint_off BLKSEQ */

module atg_rop_blend #(
	parameter LAT = 11,	/* Pipeline cycles from b_valid to b_rvalid (11 for high-freq ASIC, 3 for legacy) */
	parameter MRT_COUNT = 8,
	parameter DST_LATE = 0,	/* 1: b_dst arrives at Cycle 1 (S0B) instead of Cycle 0 (S0A) */
	parameter ENABLE_RGB565 = 1	/* 1: enable RGB565 and A1R5G5B5 unpack/pack */
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire b_valid,
	input wire [511:0] b_src,
	input wire [511:0] b_src1,
	input wire b_has_src1,
	input wire [127:0] b_dst,
	input wire [3:0] b_mask,
	input wire [2:0] b_rt,
	output reg b_rvalid,
	output reg [127:0] b_pix
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
`ifdef SYNTH_KINTEX7
	wire rst_sync = !rst_n;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire rst_sync = !rst_n;
`else
	wire rst_sync = 1'b0;
`endif

	/* Internal format codes (F_* in the 3-bit lane format). */
	localparam [2:0] F_BGRA8 = 3'd0, F_RGBA8 = 3'd1, F_565 = 3'd2, F_R8 = 3'd3, F_RG8 = 3'd4,
		F_1555 = 3'd5, F_NONE = 3'd7;
	function [2:0] fcode;
		input [7:0] vk;
		case (vk)
		8'h28: fcode = F_BGRA8;
		8'h20: fcode = F_RGBA8;
		8'h02: fcode = (ENABLE_RGB565 != 0) ? F_565 : F_NONE;
		8'h10: fcode = F_R8;
		8'h18: fcode = F_RG8;
		8'h03: fcode = (ENABLE_RGB565 != 0) ? F_1555 : F_NONE;
		default: fcode = F_NONE;
		endcase
	endfunction

	reg [1:0] fmt0;	/* RT_FORMAT */
	reg [63:0] fmts;	/* RT_FORMATS (0..7) */
	reg [26:0] bls [0:7];
	reg [31:0] kc8, kcf;	/* BLEND_CONST; the fp32 constants as bytes */
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg kc_sel_ku;
`else
	reg [7:0] kc_sel_rep;	/* ROP_CTRL[1] */
`endif
`ifdef CFG_ROP_DUAL_SOURCE
	reg dual_src_en;	/* ROP_CTRL[7] */
`else
	wire dual_src_en = 1'b0;
`endif
	reg [31:0] wms;
`ifdef CFG_ROP_ENABLE_LOGICOP
	reg lop_en [0:7];
	reg [3:0] lop_op [0:7];
`endif
	/* BLEND1-3 and BLEND_CONST_R-A: k = (st_idx - 3) mod 4 = st_idx[1:0] + 1 */
	wire [1:0] s_k = {st_idx[1] ^ st_idx[0], ~st_idx[0]};

	/* Extended ROP space for RT4-7 (0x1B0-0x1BF, CAPS[30]): s_ext[1:0] = st_idx[1:0] since 0x1B0 is multiple of 16 */
	wire [1:0] s_ext_lo = st_idx[1:0];
	wire is_blend1_3 = (st_idx == 9'h084) || (st_idx == 9'h085) || (st_idx == 9'h086);
	wire is_blend4_7 = (st_idx[8:2] == 7'b0110111); /* 0x1B8..0x1BB */
	wire is_kcf_we   = (st_idx == 9'h087) || (st_idx == 9'h088) || (st_idx == 9'h089) || (st_idx == 9'h08A);

`ifdef SYNTH_KINTEX7
	wire [31:0] st_wdata_bl, st_wdata_bl2;
	genvar g_wd;
	generate
	for (g_wd = 0; g_wd < 32; g_wd = g_wd + 1) begin : g_wdata_buf
		LUT1 #(.INIT(2'h2)) u_wdbl  (.I0(st_wdata[g_wd]), .O(st_wdata_bl[g_wd]));
		LUT1 #(.INIT(2'h2)) u_wdbl2 (.I0(st_wdata[g_wd]), .O(st_wdata_bl2[g_wd]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [31:0] st_wdata_bl, st_wdata_bl2;
	genvar g_wd;
	generate
	for (g_wd = 0; g_wd < 32; g_wd = g_wd + 1) begin : g_wdata_buf
		assign st_wdata_bl[g_wd] = st_wdata[g_wd];
		assign st_wdata_bl2[g_wd] = st_wdata[g_wd];
	end
	endgenerate
`else
	wire [31:0] st_wdata_bl  = st_wdata;
	wire [31:0] st_wdata_bl2 = st_wdata;
`endif

	/* 3-stage pipelined f2u8 for kcf (used when LAT != 3) and combinational u_kcf (for LAT == 3) */
	wire [7:0] kcf_pipe_u;
	reg kcf_v0a, kcf_v0b;
	reg [1:0] kcf_k0a, kcf_k0b;
`ifdef SYNTH_KINTEX7
	reg kcf_v0c;
	reg [1:0] kcf_k0c;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg kcf_v0c;
	reg [1:0] kcf_k0c;
`else
	reg [3:0] kcf_v0c_lo, kcf_v0c_hi;
`endif
	atg_rop_blend_f2u8_pipe u_kcf_pipe (
		.clk(clk), .rst_sync(rst_sync), .f(st_wdata_bl2),
`ifdef SYNTH_KINTEX_ULTRASCALE
		.da(8'd0), .lt_a(), .lt_b(),
`endif
		.u(kcf_pipe_u)
	);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			kcf_v0a <= 1'b0;
			kcf_v0b <= 1'b0;
`ifdef SYNTH_KINTEX7
			kcf_v0c <= 1'b0;
`elsif SYNTH_KINTEX_ULTRASCALE
			kcf_v0c <= 1'b0;
`else
			kcf_v0c_lo <= 4'd0;
			kcf_v0c_hi <= 4'd0;
`endif
		end else begin
			kcf_v0a <= st_we && is_kcf_we;
			kcf_v0b <= kcf_v0a;
`ifdef SYNTH_KINTEX7
			kcf_v0c <= kcf_v0b;
`elsif SYNTH_KINTEX_ULTRASCALE
			kcf_v0c <= kcf_v0b;
`else
			kcf_v0c_lo[0] <= kcf_v0b && (kcf_k0b == 2'd0);
			kcf_v0c_lo[1] <= kcf_v0b && (kcf_k0b == 2'd1);
			kcf_v0c_lo[2] <= kcf_v0b && (kcf_k0b == 2'd2);
			kcf_v0c_lo[3] <= kcf_v0b && (kcf_k0b == 2'd3);
			kcf_v0c_hi[0] <= kcf_v0b && (kcf_k0b == 2'd0);
			kcf_v0c_hi[1] <= kcf_v0b && (kcf_k0b == 2'd1);
			kcf_v0c_hi[2] <= kcf_v0b && (kcf_k0b == 2'd2);
			kcf_v0c_hi[3] <= kcf_v0b && (kcf_k0b == 2'd3);
`endif
		end
	end
	always @(posedge clk) begin
		kcf_k0a <= s_k;
		kcf_k0b <= kcf_k0a;
`ifdef SYNTH_KINTEX7
		kcf_k0c <= kcf_k0b;
`elsif SYNTH_KINTEX_ULTRASCALE
		kcf_k0c <= kcf_k0b;
`endif
	end

	wire [7:0] kcf_comb_n;
	generate
	if (LAT == 3) begin : g_kcf_comb
		atg_rop_f2u8 u_kcf (.f(st_wdata), .u(kcf_comb_n));
	end else begin : g_kcf_nocomb
		assign kcf_comb_n = 8'd0;
	end
	endgenerate

`ifdef SYNTH_KINTEX7
	/* Split bls[0..7], fmts[31:0], fmts[63:32], kc8[31:0] write enables so fanout <= 16 */
	wire fmts_lo_we_raw = st_we && (st_idx == GHCI_S_RT_FORMATS);
	wire fmts_hi_we_raw = st_we && (st_idx == GHCI_S_RT_FORMATS1);
	wire kc8_we_raw     = st_we && (st_idx == GHCI_S_BLEND_CONST);
	wire fmts_lo_we0, fmts_lo_we1, fmts_hi_we0, fmts_hi_we1, kc8_we0, kc8_we1;
	LUT1 #(.INIT(2'h2)) u_fmts_lo0 (.I0(fmts_lo_we_raw), .O(fmts_lo_we0));
	LUT1 #(.INIT(2'h2)) u_fmts_lo1 (.I0(fmts_lo_we_raw), .O(fmts_lo_we1));
	LUT1 #(.INIT(2'h2)) u_fmts_hi0 (.I0(fmts_hi_we_raw), .O(fmts_hi_we0));
	LUT1 #(.INIT(2'h2)) u_fmts_hi1 (.I0(fmts_hi_we_raw), .O(fmts_hi_we1));
	LUT1 #(.INIT(2'h2)) u_kc8_we0  (.I0(kc8_we_raw),     .O(kc8_we0));
	LUT1 #(.INIT(2'h2)) u_kc8_we1  (.I0(kc8_we_raw),     .O(kc8_we1));
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			fmts <= 64'd0;
			kc8 <= 32'd0;
		end else begin
			if (fmts_lo_we0) fmts[15:0]  <= st_wdata_bl[15:0];
			if (fmts_lo_we1) fmts[31:16] <= st_wdata_bl[31:16];
			if (fmts_hi_we0) fmts[47:32] <= st_wdata_bl[15:0];
			if (fmts_hi_we1) fmts[63:48] <= st_wdata_bl[31:16];
			if (kc8_we0)     kc8[15:0]   <= st_wdata_bl[15:0];
			if (kc8_we1)     kc8[31:16]  <= st_wdata_bl[31:16];
		end
	end

	genvar g_bls;
	generate
	for (g_bls = 0; g_bls < MRT_COUNT; g_bls = g_bls + 1) begin : g_bls_reg
		wire bls_we_raw = st_we && (
			(g_bls == 0) ? (st_idx == GHCI_S_BLEND) :
			(g_bls < 4)  ? (is_blend1_3 && (s_k == g_bls[1:0])) :
			               (is_blend4_7 && (s_ext_lo == g_bls[1:0]))
		);
		wire bls_we_lo, bls_we_hi;
		LUT1 #(.INIT(2'h2)) u_bwe_lo (.I0(bls_we_raw), .O(bls_we_lo));
		LUT1 #(.INIT(2'h2)) u_bwe_hi (.I0(bls_we_raw), .O(bls_we_hi));
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				bls[g_bls][13:0]  <= 14'd0;
				bls[g_bls][26:14] <= 13'd0;
			end else begin
				if (bls_we_lo)
					bls[g_bls][13:0]  <= st_wdata_bl[13:0];
				if (bls_we_hi)
					bls[g_bls][26:14] <= st_wdata_bl[26:14];
			end
		end
`ifdef CFG_ROP_ENABLE_LOGICOP
		wire lop_bcast = (st_wdata_bl2[31:8] == 24'd0);
		wire lop_we_raw = st_we && (st_idx == GHCI_S_LOGIC_OP) && ((g_bls < 4) || lop_bcast);
		wire lop_we_buf;
		LUT1 #(.INIT(2'h2)) u_lop_we (.I0(lop_we_raw), .O(lop_we_buf));
		wire lop_en_nxt = (lop_bcast || (g_bls >= 4)) ? st_wdata_bl2[0] : st_wdata_bl2[8 * (g_bls % 4)];
		wire [3:0] lop_op_nxt = (lop_bcast || (g_bls >= 4)) ? st_wdata_bl2[4:1] : st_wdata_bl2[8 * (g_bls % 4) + 1 +: 4];
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				lop_en[g_bls] <= 1'b0;
				lop_op[g_bls] <= 4'd0;
			end else if (lop_we_buf) begin
				lop_en[g_bls] <= lop_en_nxt;
				lop_op[g_bls] <= lop_op_nxt;
			end
		end
`endif
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	/* Direct state writes aligned with fmt0/fmts_fcode/wms/kc_sel_ku */
	wire fmts_lo_we = st_we && (st_idx == GHCI_S_RT_FORMATS);
	wire fmts_hi_we = st_we && (st_idx == GHCI_S_RT_FORMATS1);
	wire kc8_we     = st_we && (st_idx == GHCI_S_BLEND_CONST);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fmts <= 64'd0;
			kc8 <= 32'd0;
		end else begin
			if (fmts_lo_we) fmts[31:0]  <= st_wdata_bl;
			if (fmts_hi_we) fmts[63:32] <= st_wdata_bl;
			if (kc8_we)     kc8         <= st_wdata_bl;
		end
	end

	genvar g_bls;
	generate
	for (g_bls = 0; g_bls < MRT_COUNT; g_bls = g_bls + 1) begin : g_bls_reg
		wire bls_we = st_we && (
			(g_bls == 0) ? (st_idx == GHCI_S_BLEND) :
			(g_bls < 4)  ? (is_blend1_3 && (s_k == g_bls[1:0])) :
			               (is_blend4_7 && (s_ext_lo == g_bls[1:0]))
		);
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				bls[g_bls] <= 27'd0;
			end else if (bls_we) begin
				bls[g_bls] <= st_wdata_bl[26:0];
			end
		end
`ifdef CFG_ROP_ENABLE_LOGICOP
		wire lop_bcast = (st_wdata_bl2[31:8] == 24'd0);
		wire lop_we = st_we && (st_idx == GHCI_S_LOGIC_OP) && ((g_bls < 4) || lop_bcast);
		wire lop_en_nxt = (lop_bcast || (g_bls >= 4)) ? st_wdata_bl2[0] : st_wdata_bl2[8 * (g_bls % 4)];
		wire [3:0] lop_op_nxt = (lop_bcast || (g_bls >= 4)) ? st_wdata_bl2[4:1] : st_wdata_bl2[8 * (g_bls % 4) + 1 +: 4];
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				lop_en[g_bls] <= 1'b0;
				lop_op[g_bls] <= 4'd0;
			end else if (lop_we) begin
				lop_en[g_bls] <= lop_en_nxt;
				lop_op[g_bls] <= lop_op_nxt;
			end
		end
`endif
	end
	endgenerate
`else
	/* Pre-decoded 1-bit write enables (<= 14 sinks on ~st_we, <= 8b per leaf enable, 1-cycle stage preserved) */
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [7:0]  w_fmts_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg        w_fcode0_r, w_fcode1a_r, w_fcode1b_r, w_fcode2a_r, w_fcode2b_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [3:0]  w_kc8_r, w_kcf3_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg        w_fmt0_r, w_ropc0_r, w_ropc1_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [5:0]  w_wm_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [2:0]  w_wm1_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg        w_wm_hi_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0]  kcf3_k_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [31:0] st_wdata_r [0:7];

`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [15:0] w_bls03_r, w_bls47_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0]  w_bls03_rt_r [0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0]  w_bls47_rt_r [0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [3:0]  w_lop_reg_r, w_lop_bc_r;

	wire dec0_fmts  = st_we && (st_idx == GHCI_S_RT_FORMATS);
	wire dec0_fmts1 = st_we && (st_idx == GHCI_S_RT_FORMATS1);
	wire dec0_fmt0  = st_we && (st_idx == GHCI_S_RT_FORMAT);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			w_fmts_r    <= 8'd0;
			w_fcode0_r  <= 1'b0;
			w_fcode1a_r <= 1'b0;
			w_fcode1b_r <= 1'b0;
			w_fcode2a_r <= 1'b0;
			w_fcode2b_r <= 1'b0;
			w_fmt0_r    <= 1'b0;
		end else begin
			w_fmts_r[3:0] <= {4{dec0_fmts}};
			w_fmts_r[7:4] <= {4{dec0_fmts1}};
			w_fcode0_r    <= dec0_fmt0;
			w_fcode1a_r   <= dec0_fmts;
			w_fcode1b_r   <= dec0_fmts;
			w_fcode2a_r   <= dec0_fmts1;
			w_fcode2b_r   <= dec0_fmts1;
			w_fmt0_r      <= dec0_fmt0;
		end
	end

	wire [8:0] dec1_idx  = st_idx;
	wire dec1_kc8  = st_we && (dec1_idx == GHCI_S_BLEND_CONST);
	wire dec1_kcf3 = st_we && ((dec1_idx == 9'h087) || (dec1_idx == 9'h088) || (dec1_idx == 9'h089) || (dec1_idx == 9'h08A));
	wire dec1_ropc = st_we && (dec1_idx == GHCI_S_ROP_CTRL);
	wire dec1_wm   = st_we && (dec1_idx == GHCI_S_WRITE_MASK);
	wire dec1_wm1  = st_we && (dec1_idx == GHCI_S_WRITE_MASK1);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			w_kc8_r   <= 4'd0;
			w_kcf3_r  <= 4'd0;
			w_ropc0_r <= 1'b0;
			w_ropc1_r <= 1'b0;
			w_wm_r    <= 6'd0;
			w_wm1_r   <= 3'd0;
			w_wm_hi_r <= 1'b0;
			kcf3_k_r  <= 2'd0;
		end else begin
			w_kc8_r   <= {4{dec1_kc8}};
			w_kcf3_r  <= {4{dec1_kcf3}};
			kcf3_k_r  <= {dec1_idx[1] ^ dec1_idx[0], ~dec1_idx[0]};
			w_ropc0_r <= dec1_ropc;
			w_ropc1_r <= dec1_ropc;
			w_wm_r    <= {6{dec1_wm}};
			w_wm1_r   <= {3{dec1_wm1}};
			w_wm_hi_r <= (st_wdata[31:16] != 16'd0);
		end
	end

	wire dec_b03_hit = st_we && ((st_idx == GHCI_S_BLEND) || (st_idx == 9'h084) || (st_idx == 9'h085) || (st_idx == 9'h086));
	wire dec_b47_hit = st_we && (st_idx[8:2] == 7'b0110111);
	wire [1:0] dec_b03_rt = (st_idx == GHCI_S_BLEND) ? 2'd0 : {st_idx[1] ^ st_idx[0], ~st_idx[0]};
	wire dec_lop_reg  = st_we && (st_idx == GHCI_S_LOGIC_OP);
	integer i_sr;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			w_bls03_r    <= 16'd0;
			w_bls47_r    <= 16'd0;
			w_lop_reg_r  <= 4'd0;
			w_lop_bc_r   <= 4'd0;
			for (i_sr = 0; i_sr < 4; i_sr = i_sr + 1) begin
				w_bls03_rt_r[i_sr] <= 2'd0;
				w_bls47_rt_r[i_sr] <= 2'd0;
			end
			for (i_sr = 0; i_sr < 8; i_sr = i_sr + 1)
				st_wdata_r[i_sr] <= 32'd0;
		end else begin
			w_bls03_r    <= {16{dec_b03_hit}};
			w_bls47_r    <= {16{dec_b47_hit}};
			w_lop_reg_r  <= {4{dec_lop_reg}};
			w_lop_bc_r   <= {4{st_wdata[31:8] == 24'd0}};
			for (i_sr = 0; i_sr < 4; i_sr = i_sr + 1) begin
				w_bls03_rt_r[i_sr] <= dec_b03_rt;
				w_bls47_rt_r[i_sr] <= st_idx[1:0];
			end
			for (i_sr = 0; i_sr < 8; i_sr = i_sr + 1)
				st_wdata_r[i_sr] <= st_wdata;
		end
	end

	/* fmts: 8 slices of 8 bits, kc8: 4 slices of 8 bits */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fmts <= 64'd0;
			kc8 <= 32'd0;
		end else begin
			if (w_fmts_r[0]) fmts[7:0]   <= st_wdata_r[0][7:0];
			if (w_fmts_r[1]) fmts[15:8]  <= st_wdata_r[0][15:8];
			if (w_fmts_r[2]) fmts[23:16] <= st_wdata_r[0][23:16];
			if (w_fmts_r[3]) fmts[31:24] <= st_wdata_r[0][31:24];
			if (w_fmts_r[4]) fmts[39:32] <= st_wdata_r[1][7:0];
			if (w_fmts_r[5]) fmts[47:40] <= st_wdata_r[1][15:8];
			if (w_fmts_r[6]) fmts[55:48] <= st_wdata_r[1][23:16];
			if (w_fmts_r[7]) fmts[63:56] <= st_wdata_r[1][31:24];
			if (w_kc8_r[0])  kc8[7:0]    <= st_wdata_r[1][7:0];
			if (w_kc8_r[1])  kc8[15:8]   <= st_wdata_r[1][15:8];
			if (w_kc8_r[2])  kc8[23:16]  <= st_wdata_r[1][23:16];
			if (w_kc8_r[3])  kc8[31:24]  <= st_wdata_r[1][31:24];
		end
	end

	genvar g_bp, g_bi;
	generate
	for (g_bp = 0; g_bp < 4; g_bp = g_bp + 1) begin : g_bls_pair
		localparam integer WD_I = 2 + g_bp;
		for (g_bi = 0; g_bi < 2; g_bi = g_bi + 1) begin : g_rt
			localparam integer RT_I = 2 * g_bp + g_bi;
			localparam integer RT_LO = (RT_I < 4) ? RT_I : 0;
			localparam integer RT_HI = (RT_I >= 4) ? (RT_I - 4) : 0;
			if (RT_I < MRT_COUNT) begin : g_active
				wire we_rt = (RT_I < 4) ?
					(w_bls03_r[4 * RT_LO]     && (w_bls03_rt_r[RT_LO] == RT_I[1:0])) :
					(w_bls47_r[4 * RT_HI]     && (w_bls47_rt_r[RT_HI] == RT_I[1:0]));
				wire we_rt_1 = (RT_I < 4) ?
					(w_bls03_r[4 * RT_LO + 1] && (w_bls03_rt_r[RT_LO] == RT_I[1:0])) :
					(w_bls47_r[4 * RT_HI + 1] && (w_bls47_rt_r[RT_HI] == RT_I[1:0]));
				wire we_rt_2 = (RT_I < 4) ?
					(w_bls03_r[4 * RT_LO + 2] && (w_bls03_rt_r[RT_LO] == RT_I[1:0])) :
					(w_bls47_r[4 * RT_HI + 2] && (w_bls47_rt_r[RT_HI] == RT_I[1:0]));
				wire we_rt_3 = (RT_I < 4) ?
					(w_bls03_r[4 * RT_LO + 3] && (w_bls03_rt_r[RT_LO] == RT_I[1:0])) :
					(w_bls47_r[4 * RT_HI + 3] && (w_bls47_rt_r[RT_HI] == RT_I[1:0]));
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						bls[RT_I] <= 27'd0;
					end else begin
						if (we_rt)   bls[RT_I][6:0]   <= st_wdata_r[WD_I][6:0];
						if (we_rt_1) bls[RT_I][13:7]  <= st_wdata_r[WD_I][13:7];
						if (we_rt_2) bls[RT_I][20:14] <= st_wdata_r[WD_I][20:14];
						if (we_rt_3) bls[RT_I][26:21] <= st_wdata_r[WD_I][26:21];
					end
				end
`ifdef CFG_ROP_ENABLE_LOGICOP
				wire lop_r  = w_lop_reg_r[g_bp];
				wire lop_bc = w_lop_bc_r[g_bp];
				wire we_lop_rt = lop_r && ((RT_I < 4) || lop_bc);
				wire lop_en_nxt = (lop_bc || (RT_I >= 4)) ? st_wdata_r[WD_I][0] : st_wdata_r[WD_I][8 * (RT_I % 4)];
				wire [3:0] lop_op_nxt = (lop_bc || (RT_I >= 4)) ? st_wdata_r[WD_I][4:1] : st_wdata_r[WD_I][8 * (RT_I % 4) + 1 +: 4];
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						lop_en[RT_I] <= 1'b0;
						lop_op[RT_I] <= 4'd0;
					end else if (we_lop_rt) begin
						lop_en[RT_I] <= lop_en_nxt;
						lop_op[RT_I] <= lop_op_nxt;
					end
				end
`endif
			end
		end
	end
	endgenerate
`endif

	integer i;
	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			fmt0 <= 2'd0;
			kcf <= 32'd0;
`ifdef SYNTH_KINTEX_ULTRASCALE
			kc_sel_ku <= 1'b0;
`else
			kc_sel_rep <= 8'd0;
`endif
`ifdef CFG_ROP_DUAL_SOURCE
			dual_src_en <= 1'b0;
`endif
			wms <= 32'd0;
		end else begin
`ifdef SYNTH_KINTEX7
			if (LAT != 3 && kcf_v0c)
				kcf[8 * kcf_k0c +: 8] <= kcf_pipe_u;
`elsif SYNTH_KINTEX_ULTRASCALE
			if (LAT != 3 && kcf_v0c)
				kcf[8 * kcf_k0c +: 8] <= kcf_pipe_u;
`else
			if (LAT != 3) begin
				for (i = 0; i < 4; i = i + 1) begin
					if (kcf_v0c_lo[i]) kcf[8 * i +: 4]     <= kcf_pipe_u[3:0];
					if (kcf_v0c_hi[i]) kcf[8 * i + 4 +: 4] <= kcf_pipe_u[7:4];
				end
			end
`endif
`ifdef SYNTH_KINTEX7
			if (st_we) begin
				if (st_idx == GHCI_S_RT_FORMAT)
					fmt0 <= st_wdata_bl2[1:0];
				if (LAT == 3 && is_kcf_we)
					kcf[8 * s_k +: 8] <= kcf_comb_n;
				if (st_idx == GHCI_S_ROP_CTRL) begin
					kc_sel_ku <= st_wdata_bl2[1];
`ifdef CFG_ROP_DUAL_SOURCE
					dual_src_en <= st_wdata_bl2[7];
`endif
				end
				if (st_idx == GHCI_S_WRITE_MASK) begin
					wms[15:0] <= st_wdata_bl2[15:0];
					if (st_wdata_bl2[31:16] != 16'd0)
						wms[31:16] <= st_wdata_bl2[31:16];
				end
				if (st_idx == GHCI_S_WRITE_MASK1)
					wms[31:16] <= st_wdata_bl2[15:0];
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			if (st_we) begin
				if (st_idx == GHCI_S_RT_FORMAT)
					fmt0 <= st_wdata_bl2[1:0];
				if (LAT == 3 && is_kcf_we)
					kcf[8 * s_k +: 8] <= kcf_comb_n;
				if (st_idx == GHCI_S_ROP_CTRL) begin
					kc_sel_ku <= st_wdata_bl2[1];
`ifdef CFG_ROP_DUAL_SOURCE
					dual_src_en <= st_wdata_bl2[7];
`endif
				end
				if (st_idx == GHCI_S_WRITE_MASK) begin
					wms[15:0] <= st_wdata_bl2[15:0];
					if (st_wdata_bl2[31:16] != 16'd0)
						wms[31:16] <= st_wdata_bl2[31:16];
				end
				if (st_idx == GHCI_S_WRITE_MASK1)
					wms[31:16] <= st_wdata_bl2[15:0];
			end
`else
			if (w_fmt0_r) fmt0 <= st_wdata_r[6][1:0];
			if (w_ropc0_r) begin
				kc_sel_rep[3:0] <= {4{st_wdata_r[6][1]}};
`ifdef CFG_ROP_DUAL_SOURCE
				dual_src_en <= st_wdata_r[6][7];
`endif
			end
			if (w_ropc1_r) kc_sel_rep[7:4] <= {4{st_wdata_r[6][1]}};
			if (LAT == 3) begin
				if (w_kcf3_r[0] && (kcf3_k_r == 2'd0)) kcf[7:0]   <= kcf_comb_n;
				if (w_kcf3_r[1] && (kcf3_k_r == 2'd1)) kcf[15:8]  <= kcf_comb_n;
				if (w_kcf3_r[2] && (kcf3_k_r == 2'd2)) kcf[23:16] <= kcf_comb_n;
				if (w_kcf3_r[3] && (kcf3_k_r == 2'd3)) kcf[31:24] <= kcf_comb_n;
			end
			if (w_wm_r[0]) wms[5:0]   <= st_wdata_r[7][5:0];
			if (w_wm_r[1]) wms[11:6]  <= st_wdata_r[7][11:6];
			if (w_wm_r[2]) wms[15:12] <= st_wdata_r[7][15:12];
			if (w_wm_r[3] && w_wm_hi_r) wms[21:16] <= st_wdata_r[7][21:16];
			else if (w_wm1_r[0])        wms[21:16] <= st_wdata_r[7][5:0];
			if (w_wm_r[4] && w_wm_hi_r) wms[26:22] <= st_wdata_r[7][26:22];
			else if (w_wm1_r[1])        wms[26:22] <= st_wdata_r[7][10:6];
			if (w_wm_r[5] && w_wm_hi_r) wms[31:27] <= st_wdata_r[7][31:27];
			else if (w_wm1_r[2])        wms[31:27] <= st_wdata_r[7][15:11];
`endif
		end
`ifdef SYNTH_KINTEX7
	wire kc_sel_lo, kc_sel_hi;
	LUT1 #(.INIT(2'h2)) u_kcsel_lo (.I0(kc_sel_rep[0]), .O(kc_sel_lo));
	LUT1 #(.INIT(2'h2)) u_kcsel_hi (.I0(kc_sel_rep[1]), .O(kc_sel_hi));
	wire [31:0] kc = {kc_sel_hi ? kcf[31:16] : kc8[31:16], kc_sel_lo ? kcf[15:0] : kc8[15:0]};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [31:0] kc = kc_sel_ku ? kcf : kc8;
`else
	wire [31:0] kc;
	genvar gk_c;
	generate
	for (gk_c = 0; gk_c < 8; gk_c = gk_c + 1) begin : g_kc_slice
		assign kc[4 * gk_c +: 4] = kc_sel_rep[gk_c] ? kcf[4 * gk_c +: 4] : kc8[4 * gk_c +: 4];
	end
	endgenerate
`endif

	function [7:0] factor_nosat;
		input [4:0] f;
		input [7:0] sc, dc, kcc, sa, da, ka, s1c, s1a;
		case (f)
		5'd1: factor_nosat = 8'd255;
		5'd2: factor_nosat = sc;
		5'd3: factor_nosat = ~sc;
		5'd4: factor_nosat = dc;
		5'd5: factor_nosat = ~dc;
		5'd6: factor_nosat = sa;
		5'd7: factor_nosat = ~sa;
		5'd8: factor_nosat = da;
		5'd9: factor_nosat = ~da;
		5'd10: factor_nosat = kcc;
		5'd11: factor_nosat = ~kcc;
		5'd12: factor_nosat = ka;
		5'd13: factor_nosat = ~ka;
		5'd14: factor_nosat = 8'd255;
`ifdef CFG_ROP_DUAL_SOURCE
		5'd15: factor_nosat = s1c;
		5'd16: factor_nosat = ~s1c;
		5'd17: factor_nosat = s1a;
		5'd18: factor_nosat = ~s1a;
`else
		5'd15, 5'd16, 5'd17, 5'd18: factor_nosat = (s1c ^ s1a) & 8'd0;
`endif
		default: factor_nosat = 8'd0;
		endcase
	endfunction

`ifdef CFG_ROP_ENABLE_LOGICOP
	function [7:0] calc_logic_op;
		input [3:0] op;
		input [7:0] s;
		input [7:0] d;
		/* 4-bit ROP2 truth-table LUT: op[0]=(1,1), op[1]=(1,0), op[2]=(0,1), op[3]=(0,0) (<= 4 cmos3) */
		calc_logic_op =
			( s &  d & {8{op[0]}}) |
			( s & ~d & {8{op[1]}}) |
			(~s &  d & {8{op[2]}}) |
			(~s & ~d & {8{op[3]}});
	endfunction
`endif

	/* Pure-LUT 8-bit unsigned < comparator (zero-XOR 2->4->8 tree, <= 8 cmos3) */
	function u8_lt;
		input [7:0] a;
		input [7:0] b;
		reg [7:0] g, p;
		reg [3:0] g2, p2;
		reg [1:0] g4, p4;
		begin
			g = (~a) & b;
			p = (~a) | b;
			g2[0] = g[1] | (p[1] & g[0]);
			p2[0] = p[1] & p[0];
			g2[1] = g[3] | (p[3] & g[2]);
			p2[1] = p[3] & p[2];
			g2[2] = g[5] | (p[5] & g[4]);
			p2[2] = p[5] & p[4];
			g2[3] = g[7] | (p[7] & g[6]);
			p2[3] = p[7] & p[6];
			g4[0] = g2[1] | (p2[1] & g2[0]);
			p4[0] = p2[1] & p2[0];
			g4[1] = g2[3] | (p2[3] & g2[2]);
			p4[1] = p2[3] & p2[2];
			u8_lt = g4[1] | (p4[1] & g4[0]);
		end
	endfunction

	genvar gl, gc;
	generate
	if (LAT == 3) begin : g_lat3
		wire [2:0] sel_b_rt = (MRT_COUNT == 1) ? 3'd0 : b_rt;
		wire [7:0] fvk = fmts[8 * sel_b_rt +: 8];
		wire [2:0] fmt_n = fcode(fvk);
		wire [26:0] bl_n = bls[(MRT_COUNT == 1) ? 0 : b_rt];
		wire [3:0] wm_n = wms[4 * sel_b_rt +: 4];
`ifdef CFG_ROP_ENABLE_LOGICOP
		wire lop_en_n = lop_en[(MRT_COUNT == 1) ? 0 : b_rt];
		wire [3:0] lop_op_n = lop_op[(MRT_COUNT == 1) ? 0 : b_rt];
`else
		wire lop_en_n = 1'b0;
		wire [3:0] lop_op_n = 4'd0;
`endif
		wire [127:0] s1_n;
		for (gl = 0; gl < 16; gl = gl + 1) begin : g_f2u8
			atg_rop_f2u8 u_f2u8 (.f(b_src[128 * (gl / 4) + 32 * (gl % 4) +: 32]),
				.u(s1_n[32 * (gl / 4) + 8 * (gl % 4) +: 8]));
		end
`ifdef CFG_ROP_DUAL_SOURCE
		wire [127:0] s1_1_n;
		for (gl = 0; gl < 16; gl = gl + 1) begin : g_f2u8_1
			atg_rop_f2u8 u_f2u8_1 (.f(b_src1[128 * (gl / 4) + 32 * (gl % 4) +: 32]),
				.u(s1_1_n[32 * (gl / 4) + 8 * (gl % 4) +: 8]));
		end
`else
		wire [127:0] s1_1_n = 128'd0;
`endif
		reg [127:0] d1_n;
		reg [31:0] dp;
		integer l;
		if (ENABLE_RGB565 != 0) begin : g_d1_unp_565
			always @(*) begin
				for (l = 0; l < 4; l = l + 1) begin
					dp = b_dst[32 * l +: 32];
					case (fmt_n)
					F_BGRA8: d1_n[32 * l +: 32] = {dp[31:24], dp[7:0], dp[15:8], dp[23:16]};
					F_RGBA8: d1_n[32 * l +: 32] = dp;
					F_R8: d1_n[32 * l +: 32] = {8'd255, 16'd0, dp[7:0]};
					F_RG8: d1_n[32 * l +: 32] = {8'd255, 8'd0, dp[15:0]};
					F_1555: d1_n[32 * l +: 32] = {{8{dp[15]}}, dp[4:0], dp[4:2], dp[9:5], dp[9:7],
						dp[14:10], dp[14:12]};
					default: d1_n[32 * l +: 32] = {8'd255, dp[4:0], dp[4:2], dp[10:5], dp[10:9],
						dp[15:11], dp[15:13]};
					endcase
				end
			end
		end else begin : g_d1_unp_no565
			always @(*) begin
				for (l = 0; l < 4; l = l + 1) begin
					dp = b_dst[32 * l +: 32];
					case (fmt_n)
					F_BGRA8: d1_n[32 * l +: 32] = {dp[31:24], dp[7:0], dp[15:8], dp[23:16]};
					F_RGBA8: d1_n[32 * l +: 32] = dp;
					F_R8: d1_n[32 * l +: 32] = {8'd255, 16'd0, dp[7:0]};
					default: d1_n[32 * l +: 32] = {8'd255, 8'd0, dp[15:0]};
					endcase
				end
			end
		end

		reg v1, v1_m, v2;
		reg [3:0] m1, wm1, m1_m, wm1_m;
		reg [2:0] fmt1, fmt1_m;
		reg [26:0] bl1;
		reg [11:0] op1_vec, op1_vec_m;
		reg [3:0] bl_en1_vec, bl_en1_vec_m;
`ifdef CFG_ROP_ENABLE_LOGICOP
		reg lop_en1, lop_en1_m, lop_en2;
		reg [3:0] lop_op1, lop_op1_m, lop_op2;
`endif
		reg [31:0] kc1;
		reg [127:0] s1, o1, d1, s1_m, d1_m, o1_m, s2, d2, o2;
`ifdef CFG_ROP_DUAL_SOURCE
		reg [127:0] s1_1;
`endif
		reg [2:0] op2 [0:3][0:3];
		reg op_sub2 [0:3][0:3];
		reg op_rsub2_a [0:3][0:3];
		reg op_rsub2_b [0:3][0:3];
		reg op_dq2 [0:3][0:3];
		reg bl_en2 [0:3][0:3];
		reg [3:0] wm2_arr [0:3];
		reg [2:0] fmt2_arr [0:3];
		reg [3:0] m2_arr [0:3];
		integer il, ic;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				v1 <= 1'b0;
				v1_m <= 1'b0;
				v2 <= 1'b0;
				b_rvalid <= 1'b0;
			end else begin
				v1 <= b_valid;
				v1_m <= v1;
				v2 <= v1_m;
				b_rvalid <= v1_m;
			end
		end

		always @(posedge clk) begin
			m1 <= b_mask;
			fmt1 <= fmt_n;
			bl1 <= bl_n;
			wm1 <= wm_n;
			op1_vec <= {bl_n[22:20], bl_n[11:9], bl_n[11:9], bl_n[11:9]};
			bl_en1_vec <= {4{bl_n[0]}};
`ifdef CFG_ROP_ENABLE_LOGICOP
			lop_en1 <= lop_en_n;
			lop_op1 <= lop_op_n;
`endif
			kc1 <= kc;
			o1 <= b_dst;
			s1 <= s1_n;
`ifdef CFG_ROP_DUAL_SOURCE
			s1_1 <= s1_1_n;
`endif
			d1 <= d1_n;

			s1_m <= s1;
			d1_m <= d1;
			o1_m <= o1;
			wm1_m <= wm1;
			fmt1_m <= fmt1;
			m1_m <= m1;
			op1_vec_m <= op1_vec;
			bl_en1_vec_m <= bl_en1_vec;
`ifdef CFG_ROP_ENABLE_LOGICOP
			lop_en1_m <= lop_en1;
			lop_op1_m <= lop_op1;
`endif
			s2 <= s1_m;
			d2 <= d1_m;
			o2 <= o1_m;
			for (il = 0; il < 4; il = il + 1) begin
				wm2_arr[il] <= wm1_m;
				fmt2_arr[il] <= fmt1_m;
				m2_arr[il] <= m1_m;
				for (ic = 0; ic < 4; ic = ic + 1) begin
					op2[il][ic] <= op1_vec_m[3 * ic +: 3];
					op_sub2[il][ic] <= (op1_vec_m[3 * ic +: 3] == 3'd1) || (op1_vec_m[3 * ic +: 3] == 3'd2);
					op_rsub2_a[il][ic] <= (op1_vec_m[3 * ic +: 3] == 3'd2);
					op_rsub2_b[il][ic] <= (op1_vec_m[3 * ic +: 3] == 3'd2);
					op_dq2[il][ic] <= (op1_vec_m[3 * ic +: 3] != 3'd1) && (op1_vec_m[3 * ic +: 3] != 3'd2)
					               && (op1_vec_m[3 * ic +: 3] != 3'd3) && (op1_vec_m[3 * ic +: 3] != 3'd4);
					bl_en2[il][ic] <= bl_en1_vec_m[ic];
				end
			end
`ifdef CFG_ROP_ENABLE_LOGICOP
			lop_en2 <= lop_en1_m;
			lop_op2 <= lop_op1_m;
`endif
		end

		for (gl = 0; gl < 4; gl = gl + 1) begin : g_l2
			wire [7:0] sa_cur = s1[32 * gl + 24 +: 8];
			wire [7:0] da_cur = d1[32 * gl + 24 +: 8];
			wire [7:0] da_inv = ~da_cur;
			wire sat_cond = u8_lt(sa_cur, da_inv);
			wire [7:0] sat_a = sat_cond ? sa_cur : da_inv;
			for (gc = 0; gc < 4; gc = gc + 1) begin : g_c2
				wire [7:0] sc = s1[32 * gl + 8 * gc +: 8];
				wire [7:0] dc = d1[32 * gl + 8 * gc +: 8];
`ifdef CFG_ROP_DUAL_SOURCE
				wire [7:0] s1c = s1_1[32 * gl + 8 * gc +: 8];
				wire [7:0] s1a = s1_1[32 * gl + 24 +: 8];
`else
				wire [7:0] s1c = 8'd0;
				wire [7:0] s1a = 8'd0;
`endif
				wire [4:0] f_s = gc == 3 ? {bl1[25], bl1[15:12]} : {bl1[23], bl1[4:1]};
				wire [4:0] f_d = gc == 3 ? {bl1[26], bl1[19:16]} : {bl1[24], bl1[8:5]};
				wire [7:0] fs_base = factor_nosat(f_s, sc, dc, kc1[8 * gc +: 8], sa_cur, da_cur, kc1[31:24], s1c, s1a);
				wire [7:0] fd_base = factor_nosat(f_d, sc, dc, kc1[8 * gc +: 8], sa_cur, da_cur, kc1[31:24], s1c, s1a);
				wire is_sat_s = (gc < 3) && (f_s == 5'd14);
				wire is_sat_d = (gc < 3) && (f_d == 5'd14);
				wire [7:0] fs = is_sat_s ? sat_a : fs_base;
				wire [7:0] fd = is_sat_d ? sat_a : fd_base;
				wire [15:0] pp2, qq2;
				am_mul_us #(.AW(8), .BW(8), .LAT(2)) u_p (.clk(clk), .en(1'b1), .a(sc), .b(fs), .p(pp2));
				am_mul_us #(.AW(8), .BW(8), .LAT(2)) u_q (.clk(clk), .en(1'b1), .a(dc), .b(fd), .p(qq2));
			end
		end

		wire [127:0] pix_n;
		for (gl = 0; gl < 4; gl = gl + 1) begin : g_l3
			wire [3:0] wm2 = wm2_arr[gl];
			wire [2:0] fmt2 = fmt2_arr[gl];
			wire m2 = m2_arr[gl][gl];
			for (gc = 0; gc < 4; gc = gc + 1) begin : g_c3
				wire [2:0] op = op2[gl][gc];
				wire bl_en = bl_en2[gl][gc];
				wire [7:0] sv = s2[32 * gl + 8 * gc +: 8];
				wire [7:0] dv = d2[32 * gl + 8 * gc +: 8];
				wire [15:0] pp = g_l2[gl].g_c2[gc].pp2;
				wire [15:0] qq = g_l2[gl].g_c2[gc].qq2;
				wire op_sub = op_sub2[gl][gc];
				wire is_rsub_a = op_rsub2_a[gl][gc];
				wire is_rsub_b = op_rsub2_b[gl][gc];
				wire op_dq = op_dq2[gl][gc];
				wire [15:0] op_a = is_rsub_a ? qq : pp;
				wire [15:0] op_b = is_rsub_b ? pp : qq;
				wire [15:0] pq;
				wire pq_co;
				am_addsub #(.W(16)) u_pq (.a(op_a), .b(op_b), .sub(op_sub), .s(pq), .co(pq_co));
				wire [8:0] dq;
				wire [17:0] x_dq = {1'b0, (op_sub ? 1'b0 : pq_co), pq};
				atg_rop_div255 u_dq (.x(x_dq), .q(dq));
				reg [7:0] r8_bp;
				always @(*) begin
					if (!wm2[gc])
						r8_bp = dv;
`ifdef CFG_ROP_ENABLE_LOGICOP
					else if (lop_en2)
						r8_bp = calc_logic_op(lop_op2, sv, dv);
`endif
					else if (!bl_en)
						r8_bp = sv;
					else case (op)
					3'd3: r8_bp = u8_lt(sv, dv) ? sv : dv;
					3'd4: r8_bp = u8_lt(dv, sv) ? sv : dv;
					default: r8_bp = 8'd0;
					endcase
				end
`ifdef CFG_ROP_ENABLE_LOGICOP
				wire use_dq = wm2[gc] && bl_en && !lop_en2 && (op_sub ? pq_co : op_dq);
`else
				wire use_dq = wm2[gc] && bl_en && (op_sub ? pq_co : op_dq);
`endif
				wire [7:0] dq_sat = {8{dq[8]}} | dq[7:0];
				wire [7:0] ch_out = use_dq ? dq_sat : r8_bp;
			end
			wire [31:0] o2_lane = o2[32 * gl +: 32];
			wire [7:0] ch0 = g_c3[0].ch_out;
			wire [7:0] ch1 = g_c3[1].ch_out;
			wire [7:0] ch2 = g_c3[2].ch_out;
			wire [7:0] ch3 = g_c3[3].ch_out;
			reg [15:0] px_out_lo, px_out_hi;
			if (ENABLE_RGB565 != 0) begin : g_pack_565
				/* Distributed ROM tables for round(v * 31 / 255) and round(v * 63 / 255). */
				(* rom_style = "distributed" *) reg [4:0] rom_u5 [0:255];
				(* rom_style = "distributed" *) reg [5:0] rom_u6 [0:255];
				integer ir;
				reg [31:0] u5_init, u6_init;
				initial begin
					for (ir = 0; ir < 256; ir = ir + 1) begin
						u5_init = (ir * 31 + 128 + ((ir * 31 + 128) >> 8)) >> 8;
						u6_init = (ir * 63 + 128 + ((ir * 63 + 128) >> 8)) >> 8;
						rom_u5[ir] = u5_init[4:0];
						rom_u6[ir] = u6_init[5:0];
					end
				end
				wire [4:0] r5 = rom_u5[ch0];
				wire [5:0] g6 = rom_u6[ch1];
				wire [4:0] g5 = rom_u5[ch1];
				wire [4:0] b5 = rom_u5[ch2];
				wire a1 = ch3[7];
				always @(*) begin
					case (fmt2)
					F_BGRA8: px_out_lo = {ch1, ch2};
					F_RGBA8: px_out_lo = {ch1, ch0};
					F_R8:    px_out_lo = {o2_lane[15:8], ch0};
					F_RG8:   px_out_lo = {ch1, ch0};
					F_565:   px_out_lo = {r5, g6, b5};
					F_1555:  px_out_lo = {a1, r5, g5, b5};
					default: px_out_lo = o2_lane[15:0];
					endcase
					case (fmt2)
					F_BGRA8: px_out_hi = {ch3, ch0};
					F_RGBA8: px_out_hi = {ch3, ch2};
					default: px_out_hi = o2_lane[31:16];
					endcase
				end
			end else begin : g_pack_no565
				always @(*) begin
					case (fmt2)
					F_BGRA8: px_out_lo = {ch1, ch2};
					F_RGBA8: px_out_lo = {ch1, ch0};
					F_R8:    px_out_lo = {o2_lane[15:8], ch0};
					F_RG8:   px_out_lo = {ch1, ch0};
					default: px_out_lo = o2_lane[15:0];
					endcase
					case (fmt2)
					F_BGRA8: px_out_hi = {ch3, ch0};
					F_RGBA8: px_out_hi = {ch3, ch2};
					default: px_out_hi = o2_lane[31:16];
					endcase
				end
			end
			assign pix_n[32 * gl +: 16]      = m2 ? px_out_lo : o2_lane[15:0];
			assign pix_n[32 * gl + 16 +: 16] = m2 ? px_out_hi : o2_lane[31:16];
		end
		always @(*) b_pix = pix_n;
		wire unused_lat3 = &{1'b0, v2};
	end else begin : g_pipe11
		/* =====================================================================
		 * High-Frequency 11-Stage Pipeline (LAT = 11)
		 * ===================================================================== */
		/* Stage 0A (cycle 0 -> 1): Boundary Input Registration */
		reg v0a, v0b, v0c, v1, v1_m, v2, v_s4, v_s5, v_s6, v_s7;
`ifdef SYNTH_KINTEX7
		wire b_clk = clk;
`elsif SYNTH_KINTEX_ULTRASCALE
		wire b_clk = clk;
`else
		/* Stage 0A runs on free clk; ICG sees registered v0a so b_valid never feeds negedge clk */
		reg b_icg_en;
		always @(negedge clk or negedge rst_n) begin
			if (!rst_n)
				b_icg_en <= 1'b1;
			else
				b_icg_en <= v0a || v0b || v0c || v1 || v1_m || v2 || v_s4 || v_s5 || v_s6 || v_s7 || b_rvalid;
		end
		wire b_clk = clk & b_icg_en;
`endif
		reg [511:0] src0a;
`ifdef CFG_ROP_DUAL_SOURCE
		reg [511:0] src1_0a;
`endif
		wire [127:0] dst0b_in;
		if (DST_LATE == 0) begin : g_dst0a
			reg [127:0] dst0a;
			always @(posedge clk)
				dst0a <= b_dst;
			assign dst0b_in = dst0a;
		end else begin : g_dst_late
			assign dst0b_in = b_dst;
		end
		reg [3:0] mask0a;
`ifdef SYNTH_KINTEX_ULTRASCALE
		reg [2:0] rt0a_ku;
`else
		reg [2:0] rt0a_rep [0:6];
`endif
		/* Pre-decoded fcode(fmts) & fmt0_code updated synchronously with fmts/fmt0 */
		reg [2:0] fmts_fcode [0:7];
		reg [2:0] fmt0_fcode;
		integer ik_f;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				fmt0_fcode <= F_BGRA8;
				for (ik_f = 0; ik_f < 8; ik_f = ik_f + 1)
					fmts_fcode[ik_f] <= F_NONE;
`ifdef SYNTH_KINTEX7
			end else if (st_we) begin
				if (st_idx == GHCI_S_RT_FORMAT)
					fmt0_fcode <= (st_wdata_bl2[1:0] == 2'd0) ? F_BGRA8 : (st_wdata_bl2[1:0] == 2'd1) ? F_RGBA8 : F_565;
				if (st_idx == GHCI_S_RT_FORMATS) begin
					fmts_fcode[0] <= fcode(st_wdata_bl[7:0]);
					fmts_fcode[1] <= fcode(st_wdata_bl[15:8]);
					fmts_fcode[2] <= fcode(st_wdata_bl[23:16]);
					fmts_fcode[3] <= fcode(st_wdata_bl[31:24]);
				end
				if (st_idx == GHCI_S_RT_FORMATS1) begin
					fmts_fcode[4] <= fcode(st_wdata_bl[7:0]);
					fmts_fcode[5] <= fcode(st_wdata_bl[15:8]);
					fmts_fcode[6] <= fcode(st_wdata_bl[23:16]);
					fmts_fcode[7] <= fcode(st_wdata_bl[31:24]);
				end
`elsif SYNTH_KINTEX_ULTRASCALE
			end else if (st_we) begin
				if (st_idx == GHCI_S_RT_FORMAT)
					fmt0_fcode <= (st_wdata_bl2[1:0] == 2'd0) ? F_BGRA8 : (st_wdata_bl2[1:0] == 2'd1) ? F_RGBA8 : F_565;
				if (st_idx == GHCI_S_RT_FORMATS) begin
					fmts_fcode[0] <= fcode(st_wdata_bl[7:0]);
					fmts_fcode[1] <= fcode(st_wdata_bl[15:8]);
					fmts_fcode[2] <= fcode(st_wdata_bl[23:16]);
					fmts_fcode[3] <= fcode(st_wdata_bl[31:24]);
				end
				if (st_idx == GHCI_S_RT_FORMATS1) begin
					fmts_fcode[4] <= fcode(st_wdata_bl[7:0]);
					fmts_fcode[5] <= fcode(st_wdata_bl[15:8]);
					fmts_fcode[6] <= fcode(st_wdata_bl[23:16]);
					fmts_fcode[7] <= fcode(st_wdata_bl[31:24]);
				end
`else
			end else begin
				if (w_fcode0_r)
					fmt0_fcode <= (st_wdata_r[0][1:0] == 2'd0) ? F_BGRA8 : (st_wdata_r[0][1:0] == 2'd1) ? F_RGBA8 : F_565;
				if (w_fcode1a_r) begin
					fmts_fcode[0] <= fcode(st_wdata_r[0][7:0]);
					fmts_fcode[1] <= fcode(st_wdata_r[0][15:8]);
				end
				if (w_fcode1b_r) begin
					fmts_fcode[2] <= fcode(st_wdata_r[0][23:16]);
					fmts_fcode[3] <= fcode(st_wdata_r[0][31:24]);
				end
				if (w_fcode2a_r) begin
					fmts_fcode[4] <= fcode(st_wdata_r[1][7:0]);
					fmts_fcode[5] <= fcode(st_wdata_r[1][15:8]);
				end
				if (w_fcode2b_r) begin
					fmts_fcode[6] <= fcode(st_wdata_r[1][23:16]);
					fmts_fcode[7] <= fcode(st_wdata_r[1][31:24]);
				end
`endif
			end
		end
		integer i0a;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				v0a <= 1'b0;
			else
				v0a <= b_valid;
		end
		always @(posedge b_clk or negedge rst_n) begin
			if (!rst_n) begin
				v0b <= 1'b0;
				v0c <= 1'b0;
				v1 <= 1'b0;
				v1_m <= 1'b0;
				v2 <= 1'b0;
				v_s4 <= 1'b0;
				v_s5 <= 1'b0;
				v_s6 <= 1'b0;
				v_s7 <= 1'b0;
				b_rvalid <= 1'b0;
			end else begin
				v0b <= v0a;
				v0c <= v0b;
				v1 <= v0c;
				v1_m <= v1;
				v2 <= v1_m;
				v_s4 <= v2;
				v_s5 <= v_s4;
				v_s6 <= v_s5;
				v_s7 <= v_s6;
				b_rvalid <= v_s7;
			end
		end
		always @(posedge clk) begin
			src0a <= b_src;
`ifdef CFG_ROP_DUAL_SOURCE
			src1_0a <= b_src1;
`endif
			mask0a <= b_mask;
`ifdef SYNTH_KINTEX_ULTRASCALE
			if (MRT_COUNT > 1)
				rt0a_ku <= b_rt;
`else
			for (i0a = 0; i0a < 7; i0a = i0a + 1)
				rt0a_rep[i0a] <= b_rt;
`endif
		end

		/* Attachment state lookup in Stage 0A -> 0B (pre-decoded fcode per RT + 1-hot mux) */
`ifdef SYNTH_KINTEX_ULTRASCALE
		wire [2:0] sel_rt = (MRT_COUNT == 1) ? 3'd0 : rt0a_ku;
`else
		wire [2:0] sel_rt = (MRT_COUNT == 1) ? 3'd0 : rt0a_rep[0];
`endif
		wire [7:0] sel_rt_oh = {
			(sel_rt == 3'd7), (sel_rt == 3'd6), (sel_rt == 3'd5), (sel_rt == 3'd4),
			(sel_rt == 3'd3), (sel_rt == 3'd2), (sel_rt == 3'd1), (sel_rt == 3'd0)
		};
		wire [2:0] fmt_tab0 = fmts_fcode[0];
		wire unused_fmt0_fcode = &{1'b0, fmt0_fcode};
		wire [2:0] fmt_0a =
			(sel_rt_oh[0] ? fmt_tab0      : 3'd0) |
			(sel_rt_oh[1] ? fmts_fcode[1] : 3'd0) |
			(sel_rt_oh[2] ? fmts_fcode[2] : 3'd0) |
			(sel_rt_oh[3] ? fmts_fcode[3] : 3'd0) |
			(sel_rt_oh[4] ? fmts_fcode[4] : 3'd0) |
			(sel_rt_oh[5] ? fmts_fcode[5] : 3'd0) |
			(sel_rt_oh[6] ? fmts_fcode[6] : 3'd0) |
			(sel_rt_oh[7] ? fmts_fcode[7] : 3'd0);
		wire [8:0] bl_0a_s0, bl_0a_s1, bl_0a_s2;
`ifdef SYNTH_KINTEX_ULTRASCALE
		assign bl_0a_s0 = bls[(MRT_COUNT == 1) ? 0 : rt0a_ku][8:0];
		assign bl_0a_s1 = bls[(MRT_COUNT == 1) ? 0 : rt0a_ku][17:9];
		assign bl_0a_s2 = bls[(MRT_COUNT == 1) ? 0 : rt0a_ku][26:18];
		wire [26:0] bl_0a = {bl_0a_s2, bl_0a_s1, bl_0a_s0};
		wire [3:0] wm_0a = wms[4 * ((MRT_COUNT == 1) ? 0 : rt0a_ku) +: 4];
`ifdef CFG_ROP_ENABLE_LOGICOP
		wire lop_en_0a = lop_en[(MRT_COUNT == 1) ? 0 : rt0a_ku];
		wire [3:0] lop_op_0a = lop_op[(MRT_COUNT == 1) ? 0 : rt0a_ku];
`else
		wire lop_en_0a = 1'b0;
		wire [3:0] lop_op_0a = 4'd0;
`endif
`else
		for (gl = 0; gl < 9; gl = gl + 1) begin : g_bl0a_slice
			assign bl_0a_s0[gl] = bls[(MRT_COUNT == 1) ? 0 : rt0a_rep[1]][gl];
			assign bl_0a_s1[gl] = bls[(MRT_COUNT == 1) ? 0 : rt0a_rep[2]][9 + gl];
			assign bl_0a_s2[gl] = bls[(MRT_COUNT == 1) ? 0 : rt0a_rep[3]][18 + gl];
		end
		wire [26:0] bl_0a = {bl_0a_s2, bl_0a_s1, bl_0a_s0};
		wire [3:0] wm_0a = {
			wms[4 * ((MRT_COUNT == 1) ? 0 : rt0a_rep[6]) + 2 +: 2],
			wms[4 * ((MRT_COUNT == 1) ? 0 : rt0a_rep[4]) +: 2]
		};
`ifdef CFG_ROP_ENABLE_LOGICOP
		wire lop_en_0a = lop_en[(MRT_COUNT == 1) ? 0 : rt0a_rep[5]];
		wire [3:0] lop_op_0a = lop_op[(MRT_COUNT == 1) ? 0 : rt0a_rep[5]];
`else
		wire lop_en_0a = 1'b0;
		wire [3:0] lop_op_0a = 4'd0;
`endif
`endif

		/* Stages 0B, 0C, 1 (cycles 1 -> 2 -> 3 -> 4): 3-stage f2u8 + destination unpack */
		reg [127:0] d0c;
		wire [127:0] s1;
`ifdef SYNTH_KINTEX_ULTRASCALE
		wire [15:0] s1_lt_a, s1_lt_b;
`endif
		for (gl = 0; gl < 16; gl = gl + 1) begin : g_f2u8_p
			atg_rop_blend_f2u8_pipe u_f2u8 (
				.clk(b_clk), .rst_sync(rst_sync),
				.f(src0a[128 * (gl / 4) + 32 * (gl % 4) +: 32]),
`ifdef SYNTH_KINTEX_ULTRASCALE
				.da((gl % 4 == 3) ? d0c[32 * (gl / 4) + 24 +: 8] : 8'd0),
				.lt_a(s1_lt_a[gl]),
				.lt_b(s1_lt_b[gl]),
`endif
				.u(s1[32 * (gl / 4) + 8 * (gl % 4) +: 8])
			);
		end
`ifdef CFG_ROP_DUAL_SOURCE
		wire [127:0] s1_1;
		for (gl = 0; gl < 16; gl = gl + 1) begin : g_f2u8_1_p
			atg_rop_blend_f2u8_pipe u_f2u8_1 (
				.clk(b_clk), .rst_sync(rst_sync),
				.f(src1_0a[128 * (gl / 4) + 32 * (gl % 4) +: 32]),
`ifdef SYNTH_KINTEX_ULTRASCALE
				.da(8'd0), .lt_a(), .lt_b(),
`endif
				.u(s1_1[32 * (gl / 4) + 8 * (gl % 4) +: 8])
			);
		end
`else
		wire [127:0] s1_1 = 128'd0;
`endif

		reg [3:0] m0b, m0c, m1;
		reg [3:0] wm0b, wm0c, wm1;
`ifdef SYNTH_KINTEX_ULTRASCALE
		reg [2:0] fmt0b_ku, fmt0c, fmt1;
		reg [26:0] bl0b, bl0c_ku, bl1_ku;
		reg [11:0] op1_vec;
		reg [3:0] bl_en1_vec;
`ifdef CFG_ROP_ENABLE_LOGICOP
		reg lop_en0b, lop_en0c, lop_en1;
		reg [3:0] lop_op0b, lop_op0c, lop_op1;
`endif
		reg [31:0] kc1_ku;
		reg [127:0] dst0b, o0c, o1, d1;
`else
		reg [2:0] fmt0b_l_lo_a [0:3], fmt0b_l_lo_b [0:3];
		reg [2:0] fmt0b_l_hi_a [0:3], fmt0b_l_hi_b [0:3];
		reg [2:0] fmt0c, fmt1;
		reg [26:0] bl0b;
		reg [26:0] bl0c_lo;
		reg [26:0] bl0c_hi_a, bl0c_hi_b, bl0c_vec;
		reg [26:0] bl1_c_lo [0:3][0:3];
		reg [26:0] bl1_c_hi_a [0:3][0:3];
		reg [26:0] bl1_c_hi_b [0:3][0:3];
		reg [4:0]  f_s_sat1 [0:3][0:2], f_d_sat1 [0:3][0:2];
		reg [11:0] op1_vec;
		reg [3:0] bl_en1_vec;
`ifdef CFG_ROP_ENABLE_LOGICOP
		reg lop_en0b, lop_en0c, lop_en1;
		reg [3:0] lop_op0b, lop_op0c, lop_op1;
`endif
		reg [31:0] kc1_l [0:3];
		reg [127:0] dst0b, o0c, o1, d1;
		reg [127:0] d1_f;
		reg [31:0]  d1_da_rep;
`endif

		wire [127:0] d0c_n;
		for (gl = 0; gl < 4; gl = gl + 1) begin : g_d0c_unpack
			wire [31:0] dp0b = dst0b[32 * gl +: 32];
`ifdef SYNTH_KINTEX_ULTRASCALE
			wire [2:0] fmt0b_lo_a = fmt0b_ku;
			wire [2:0] fmt0b_lo_b = fmt0b_ku;
			wire [2:0] fmt0b_hi_a = fmt0b_ku;
			wire [2:0] fmt0b_hi_b = fmt0b_ku;
`else
			wire [2:0] fmt0b_lo_a = fmt0b_l_lo_a[gl];
			wire [2:0] fmt0b_lo_b = fmt0b_l_lo_b[gl];
			wire [2:0] fmt0b_hi_a = fmt0b_l_hi_a[gl];
			wire [2:0] fmt0b_hi_b = fmt0b_l_hi_b[gl];
`endif
			reg [7:0] d0c_l_lo_a, d0c_l_lo_b, d0c_l_hi_a, d0c_l_hi_b;
			if (ENABLE_RGB565 != 0) begin : g_unp_565
				always @(*) begin
					case (fmt0b_lo_a)
					F_BGRA8: d0c_l_lo_a = dp0b[23:16];
					F_RGBA8: d0c_l_lo_a = dp0b[7:0];
					F_R8:    d0c_l_lo_a = dp0b[7:0];
					F_RG8:   d0c_l_lo_a = dp0b[7:0];
					F_1555:  d0c_l_lo_a = {dp0b[14:10], dp0b[14:12]};
					default: d0c_l_lo_a = {dp0b[15:11], dp0b[15:13]};
					endcase
					case (fmt0b_lo_b)
					F_BGRA8: d0c_l_lo_b = dp0b[15:8];
					F_RGBA8: d0c_l_lo_b = dp0b[15:8];
					F_R8:    d0c_l_lo_b = 8'd0;
					F_RG8:   d0c_l_lo_b = dp0b[15:8];
					F_1555:  d0c_l_lo_b = {dp0b[9:5], dp0b[9:7]};
					default: d0c_l_lo_b = {dp0b[10:5], dp0b[10:9]};
					endcase
					case (fmt0b_hi_a)
					F_BGRA8: d0c_l_hi_a = dp0b[7:0];
					F_RGBA8: d0c_l_hi_a = dp0b[23:16];
					F_R8:    d0c_l_hi_a = 8'd0;
					F_RG8:   d0c_l_hi_a = 8'd0;
					F_1555:  d0c_l_hi_a = {dp0b[4:0], dp0b[4:2]};
					default: d0c_l_hi_a = {dp0b[4:0], dp0b[4:2]};
					endcase
					case (fmt0b_hi_b)
					F_BGRA8: d0c_l_hi_b = dp0b[31:24];
					F_RGBA8: d0c_l_hi_b = dp0b[31:24];
					F_R8:    d0c_l_hi_b = 8'd255;
					F_RG8:   d0c_l_hi_b = 8'd255;
					F_1555:  d0c_l_hi_b = {8{dp0b[15]}};
					default: d0c_l_hi_b = 8'd255;
					endcase
				end
			end else begin : g_unp_no565
				always @(*) begin
					d0c_l_lo_a = (fmt0b_lo_a == F_BGRA8) ? dp0b[23:16] : dp0b[7:0];
					d0c_l_lo_b = (fmt0b_lo_b == F_R8) ? 8'd0 : dp0b[15:8];
					case (fmt0b_hi_a)
					F_BGRA8: d0c_l_hi_a = dp0b[7:0];
					F_RGBA8: d0c_l_hi_a = dp0b[23:16];
					default: d0c_l_hi_a = 8'd0;
					endcase
					d0c_l_hi_b = (fmt0b_hi_b == F_BGRA8 || fmt0b_hi_b == F_RGBA8) ? dp0b[31:24] : 8'd255;
				end
			end
			assign d0c_n[32 * gl +: 32] = {d0c_l_hi_b, d0c_l_hi_a, d0c_l_lo_b, d0c_l_lo_a};
		end
		integer l0b, c0b;

		always @(posedge b_clk) begin
			/* S0B (cycle 1 -> 2) */
			m0b <= mask0a;
			wm0b <= wm_0a;
`ifdef SYNTH_KINTEX_ULTRASCALE
			fmt0b_ku <= fmt_0a;
`else
			for (l0b = 0; l0b < 4; l0b = l0b + 1) begin
				fmt0b_l_lo_a[l0b] <= fmt_0a;
				fmt0b_l_lo_b[l0b] <= fmt_0a;
				fmt0b_l_hi_a[l0b] <= fmt_0a;
				fmt0b_l_hi_b[l0b] <= fmt_0a;
			end
`endif
			bl0b <= bl_0a;
`ifdef CFG_ROP_ENABLE_LOGICOP
			lop_en0b <= lop_en_0a;
			lop_op0b <= lop_op_0a;
`endif
			dst0b <= dst0b_in;

			/* S0C (cycle 2 -> 3) */
			m0c <= m0b;
			wm0c <= wm0b;
`ifdef SYNTH_KINTEX_ULTRASCALE
			fmt0c <= fmt0b_ku;
			bl0c_ku <= bl0b;
`else
			fmt0c <= fmt0b_l_lo_a[0];
			bl0c_lo <= bl0b;
			bl0c_hi_a <= bl0b;
			bl0c_hi_b <= bl0b;
			bl0c_vec  <= bl0b;
`endif
`ifdef CFG_ROP_ENABLE_LOGICOP
			lop_en0c <= lop_en0b;
			lop_op0c <= lop_op0b;
`endif
			o0c <= dst0b;
			d0c <= d0c_n;

			/* S1 (cycle 3 -> 4) */
			m1 <= m0c;
			wm1 <= wm0c;
			fmt1 <= fmt0c;
`ifdef SYNTH_KINTEX_ULTRASCALE
			bl1_ku <= bl0c_ku;
			kc1_ku <= kc;
			op1_vec <= {bl0c_ku[22:20], bl0c_ku[11:9], bl0c_ku[11:9], bl0c_ku[11:9]};
			bl_en1_vec <= {4{bl0c_ku[0]}};
`else
			for (l0b = 0; l0b < 4; l0b = l0b + 1) begin
				for (c0b = 0; c0b < 4; c0b = c0b + 1) begin
					bl1_c_lo[l0b][c0b]   <= bl0c_lo;
					bl1_c_hi_a[l0b][c0b] <= (l0b < 2) ? bl0c_hi_a : bl0c_hi_b;
					bl1_c_hi_b[l0b][c0b] <= (l0b < 2) ? bl0c_hi_a : bl0c_hi_b;
				end
				for (c0b = 0; c0b < 3; c0b = c0b + 1) begin
					f_s_sat1[l0b][c0b] <= {bl0c_vec[23], bl0c_vec[4:1]};
					f_d_sat1[l0b][c0b] <= {bl0c_vec[24], bl0c_vec[8:5]};
				end
				kc1_l[l0b] <= kc;
			end
			op1_vec <= {bl0c_vec[22:20], bl0c_vec[11:9], bl0c_vec[11:9], bl0c_vec[11:9]};
			bl_en1_vec <= {4{bl0c_vec[0]}};
`endif
`ifdef CFG_ROP_ENABLE_LOGICOP
			lop_en1 <= lop_en0c;
			lop_op1 <= lop_op0c;
`endif
			o1 <= o0c;
			d1 <= d0c;
`ifndef SYNTH_KINTEX_ULTRASCALE
			d1_f <= d0c;
			for (l0b = 0; l0b < 4; l0b = l0b + 1)
				d1_da_rep[8 * l0b +: 8] <= d0c[32 * l0b + 24 +: 8];
`endif
		end

		/* Stages 2 & 3 (cycles 4 -> 5 -> 6): Factor selection & 2-stage DSP multiply */
		for (gl = 0; gl < 4; gl = gl + 1) begin : g_l2
			wire [7:0] sa_cur = s1[32 * gl + 24 +: 8];
`ifdef SYNTH_KINTEX_ULTRASCALE
			wire [7:0] da_cur = d1[32 * gl + 24 +: 8];
`else
			wire [7:0] da_cur = d1_da_rep[8 * gl +: 8];
`endif
			wire [7:0] sa_cur_01, sa_cur_23;
			wire [7:0] da_cur_01, da_cur_23;
`ifdef SYNTH_KINTEX7
			genvar gb;
			for (gb = 0; gb < 8; gb = gb + 1) begin : g_sada_buf
				LUT1 #(.INIT(2'h2)) u_sa01 (.I0(sa_cur[gb]), .O(sa_cur_01[gb]));
				LUT1 #(.INIT(2'h2)) u_sa23 (.I0(sa_cur[gb]), .O(sa_cur_23[gb]));
				LUT1 #(.INIT(2'h2)) u_da01 (.I0(da_cur[gb]), .O(da_cur_01[gb]));
				LUT1 #(.INIT(2'h2)) u_da23 (.I0(da_cur[gb]), .O(da_cur_23[gb]));
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			genvar gb;
			for (gb = 0; gb < 8; gb = gb + 1) begin : g_sada_buf
				assign sa_cur_01[gb] = sa_cur[gb];
				assign sa_cur_23[gb] = sa_cur[gb];
				assign da_cur_01[gb] = da_cur[gb];
				assign da_cur_23[gb] = da_cur[gb];
			end
`else
			assign sa_cur_01 = sa_cur;
			assign sa_cur_23 = sa_cur;
			assign da_cur_01 = da_cur;
			assign da_cur_23 = da_cur;
`endif
			wire [7:0] da_inv = ~da_cur;
`ifdef SYNTH_KINTEX_ULTRASCALE
			wire lt_a = s1_lt_a[4 * gl + 3];
			wire lt_b = s1_lt_b[4 * gl + 3];
			wire [7:0] sat_as = lt_a ? sa_cur : da_inv;
			wire [7:0] sat_ad = lt_b ? sa_cur : da_inv;
`ifndef SYNTHESIS
			always @(posedge b_clk) begin
				if (m1[gl] && ((lt_a ? sa_cur : da_inv) !== (u8_lt(sa_cur, da_inv) ? sa_cur : da_inv))) begin
					$display("FAIL atg_rop_blend: sat_as mismatch sa=%h da=%h lt=%b", sa_cur, da_cur, lt_a);
					$fatal(1);
				end
			end
`endif
			wire [31:0] kc1_lane = kc1_ku;
			for (gc = 0; gc < 4; gc = gc + 1) begin : g_c2
				wire [7:0] sc = s1[32 * gl + 8 * gc +: 8];
				wire [7:0] dc = d1[32 * gl + 8 * gc +: 8];
				wire [7:0] sa_f = (gc < 2) ? sa_cur_01 : sa_cur_23;
				wire [7:0] da_f = (gc < 2) ? da_cur_01 : da_cur_23;
`ifdef CFG_ROP_DUAL_SOURCE
				wire [7:0] s1c = s1_1[32 * gl + 8 * gc +: 8];
				wire [7:0] s1a = s1_1[32 * gl + 24 +: 8];
`else
				wire [7:0] s1c = 8'd0;
				wire [7:0] s1a = 8'd0;
`endif
				wire [4:0] f_s = gc == 3 ? {bl1_ku[25], bl1_ku[15:12]} : {bl1_ku[23], bl1_ku[4:1]};
				wire [4:0] f_d = gc == 3 ? {bl1_ku[26], bl1_ku[19:16]} : {bl1_ku[24], bl1_ku[8:5]};
				wire [7:0] fs_base = factor_nosat(f_s, sc, dc, kc1_lane[8 * gc +: 8], sa_f, da_f, kc1_lane[31:24], s1c, s1a);
				wire [7:0] fd_base = factor_nosat(f_d, sc, dc, kc1_lane[8 * gc +: 8], sa_f, da_f, kc1_lane[31:24], s1c, s1a);
				wire is_sat_s = (gc < 3) && (f_s == 5'd14);
				wire is_sat_d = (gc < 3) && (f_d == 5'd14);
				wire [7:0] fs = is_sat_s ? sat_as : fs_base;
				wire [7:0] fd = is_sat_d ? sat_ad : fd_base;
`else
			wire sat_cond = u8_lt(sa_cur, da_inv);
			wire [7:0] sat_a = sat_cond ? sa_cur : da_inv;
			wire [31:0] kc1_lane = kc1_l[gl];
			for (gc = 0; gc < 4; gc = gc + 1) begin : g_c2
				wire [26:0] bl1_lo   = bl1_c_lo[gl][gc];
				wire [26:0] bl1_hi_a = bl1_c_hi_a[gl][gc];
				wire [26:0] bl1_hi_b = bl1_c_hi_b[gl][gc];
				wire [7:0] sc = s1[32 * gl + 8 * gc +: 8];
				wire [7:0] dc = d1_f[32 * gl + 8 * gc +: 8];
`ifdef SYNTH_KINTEX7
				wire [7:0] sa_f = (gc < 2) ? sa_cur_01 : sa_cur_23;
`else
				wire [7:0] sa_f = (gc < 2) ? sa_cur_01 : sa_cur_23;
`endif
				wire [7:0] da_f = (gc < 2) ? da_cur_01 : da_cur_23;
`ifdef CFG_ROP_DUAL_SOURCE
				wire [7:0] s1c = s1_1[32 * gl + 8 * gc +: 8];
				wire [7:0] s1a = s1_1[32 * gl + 24 +: 8];
`else
				wire [7:0] s1c = 8'd0;
				wire [7:0] s1a = 8'd0;
`endif
				wire [4:0] f_s_lo   = gc == 3 ? {bl1_lo[25], bl1_lo[15:12]} : {bl1_lo[23], bl1_lo[4:1]};
				wire [4:0] f_d_lo   = gc == 3 ? {bl1_lo[26], bl1_lo[19:16]} : {bl1_lo[24], bl1_lo[8:5]};
				wire [4:0] f_s_hi_a = gc == 3 ? {bl1_hi_a[25], bl1_hi_a[15:12]} : {bl1_hi_a[23], bl1_hi_a[4:1]};
				wire [4:0] f_d_hi_a = gc == 3 ? {bl1_hi_a[26], bl1_hi_a[19:16]} : {bl1_hi_a[24], bl1_hi_a[8:5]};
				wire [4:0] f_s_hi_b = gc == 3 ? {bl1_hi_b[25], bl1_hi_b[15:12]} : {bl1_hi_b[23], bl1_hi_b[4:1]};
				wire [4:0] f_d_hi_b = gc == 3 ? {bl1_hi_b[26], bl1_hi_b[19:16]} : {bl1_hi_b[24], bl1_hi_b[8:5]};
				wire [7:0] fs_base_lo   = factor_nosat(f_s_lo,   sc, dc, kc1_lane[8 * gc +: 8], sa_f, da_f, kc1_lane[31:24], s1c, s1a);
				wire [7:0] fd_base_lo   = factor_nosat(f_d_lo,   sc, dc, kc1_lane[8 * gc +: 8], sa_f, da_f, kc1_lane[31:24], s1c, s1a);
				wire [7:0] fs_base_hi_a = factor_nosat(f_s_hi_a, sc, dc, kc1_lane[8 * gc +: 8], sa_f, da_f, kc1_lane[31:24], s1c, s1a);
				wire [7:0] fd_base_hi_a = factor_nosat(f_d_hi_a, sc, dc, kc1_lane[8 * gc +: 8], sa_f, da_f, kc1_lane[31:24], s1c, s1a);
				wire [7:0] fs_base_hi_b = factor_nosat(f_s_hi_b, sc, dc, kc1_lane[8 * gc +: 8], sa_f, da_f, kc1_lane[31:24], s1c, s1a);
				wire [7:0] fd_base_hi_b = factor_nosat(f_d_hi_b, sc, dc, kc1_lane[8 * gc +: 8], sa_f, da_f, kc1_lane[31:24], s1c, s1a);
				wire [7:0] fs_base = {fs_base_hi_b[7:6], fs_base_hi_a[5:4], fs_base_lo[3:0]};
				wire [7:0] fd_base = {fd_base_hi_b[7:6], fd_base_hi_a[5:4], fd_base_lo[3:0]};
				wire is_sat_s = (gc < 3) && (f_s_sat1[gl][(gc < 3) ? gc : 0] == 5'd14);
				wire is_sat_d = (gc < 3) && (f_d_sat1[gl][(gc < 3) ? gc : 0] == 5'd14);
`ifdef SYNTH_KINTEX7
				wire is_sat_s_lo, is_sat_s_hi;
				wire is_sat_d_lo, is_sat_d_hi;
				LUT1 #(.INIT(2'h2)) u_sat_s_lo (.I0(is_sat_s), .O(is_sat_s_lo));
				LUT1 #(.INIT(2'h2)) u_sat_s_hi (.I0(is_sat_s), .O(is_sat_s_hi));
				LUT1 #(.INIT(2'h2)) u_sat_d_lo (.I0(is_sat_d), .O(is_sat_d_lo));
				LUT1 #(.INIT(2'h2)) u_sat_d_hi (.I0(is_sat_d), .O(is_sat_d_hi));
				wire [7:0] fs = {is_sat_s_hi ? sat_a[7:4] : fs_base[7:4], is_sat_s_lo ? sat_a[3:0] : fs_base[3:0]};
				wire [7:0] fd = {is_sat_d_hi ? sat_a[7:4] : fd_base[7:4], is_sat_d_lo ? sat_a[3:0] : fd_base[3:0]};
`else
				wire [7:0] fs = is_sat_s ? sat_a : fs_base;
				wire [7:0] fd = is_sat_d ? sat_a : fd_base;
`endif
`endif
				wire [15:0] pp2, qq2;
`ifdef SYNTH_KINTEX_ULTRASCALE
				/* 3-stage DSP multiply (AREG/BREG, MREG, PREG) */
				am_mul_us #(.AW(8), .BW(8), .LAT(3)) u_p (.clk(b_clk), .en(1'b1), .a(sc), .b(fs), .p(pp2));
				am_mul_us #(.AW(8), .BW(8), .LAT(3)) u_q (.clk(b_clk), .en(1'b1), .a(dc), .b(fd), .p(qq2));
`else
				reg [7:0] sc_r, fs_r, dc_r, fd_r;
				always @(posedge b_clk) begin
					sc_r <= sc;
					fs_r <= fs;
					dc_r <= dc;
					fd_r <= fd;
				end
`ifdef SYNTH_ASIC
				/* Pre-compute sc*3 and dc*3 in S2 so S3 reduces 4 radix-4 PPs in ONE 4:2 CSA (<= 9 cmos3) */
				wire [7:0] sc3_a = {1'b0, sc[7:1]};
				wire [7:0] sc3_g = sc3_a & sc;
				wire [7:0] sc3_p = sc3_a ^ sc;
				wire [7:0] sc3_prop = sc3_a | sc;
				wire [8:0] sc3_c;
				assign sc3_c[0] = 1'b0;
				assign sc3_c[1] = sc3_g[0];
				assign sc3_c[2] = sc3_g[1] | (sc3_prop[1] & sc3_g[0]);
				wire sc3_g2_0 = sc3_g[1] | (sc3_prop[1] & sc3_g[0]);
				wire sc3_p2_0 = sc3_prop[1] & sc3_prop[0];
				wire sc3_g4_0 = sc3_g[3] | (sc3_prop[3] & sc3_g[2]) | (sc3_prop[3] & sc3_prop[2] & sc3_g2_0);
				wire sc3_p4_0 = sc3_prop[3] & sc3_prop[2] & sc3_p2_0;
				assign sc3_c[3] = sc3_g[2] | (sc3_prop[2] & sc3_g2_0);
				assign sc3_c[4] = sc3_g4_0;
				assign sc3_c[5] = sc3_g[4] | (sc3_prop[4] & sc3_g4_0);
				wire sc3_g2_2 = sc3_g[5] | (sc3_prop[5] & sc3_g[4]);
				wire sc3_p2_2 = sc3_prop[5] & sc3_prop[4];
				assign sc3_c[6] = sc3_g2_2 | (sc3_p2_2 & sc3_g4_0);
				wire sc3_g6 = sc3_g[6] | (sc3_prop[6] & sc3_g2_2);
				wire sc3_p6 = sc3_prop[6] & sc3_p2_2;
				assign sc3_c[7] = sc3_g6 | (sc3_p6 & sc3_g4_0);
				assign sc3_c[8] = sc3_g[7] | (sc3_prop[7] & sc3_g6) | (sc3_prop[7] & sc3_p6 & sc3_g4_0);
				wire [9:0] sc3_w = {sc3_c[8], sc3_p ^ sc3_c[7:0], sc[0]};

				wire [7:0] dc3_a = {1'b0, dc[7:1]};
				wire [7:0] dc3_g = dc3_a & dc;
				wire [7:0] dc3_p = dc3_a ^ dc;
				wire [7:0] dc3_prop = dc3_a | dc;
				wire [8:0] dc3_c;
				assign dc3_c[0] = 1'b0;
				assign dc3_c[1] = dc3_g[0];
				assign dc3_c[2] = dc3_g[1] | (dc3_prop[1] & dc3_g[0]);
				wire dc3_g2_0 = dc3_g[1] | (dc3_prop[1] & dc3_g[0]);
				wire dc3_p2_0 = dc3_prop[1] & dc3_prop[0];
				wire dc3_g4_0 = dc3_g[3] | (dc3_prop[3] & dc3_g[2]) | (dc3_prop[3] & dc3_prop[2] & dc3_g2_0);
				wire dc3_p4_0 = dc3_prop[3] & dc3_prop[2] & dc3_p2_0;
				assign dc3_c[3] = dc3_g[2] | (dc3_prop[2] & dc3_g2_0);
				assign dc3_c[4] = dc3_g4_0;
				assign dc3_c[5] = dc3_g[4] | (dc3_prop[4] & dc3_g4_0);
				wire dc3_g2_2 = dc3_g[5] | (dc3_prop[5] & dc3_g[4]);
				wire dc3_p2_2 = dc3_prop[5] & dc3_prop[4];
				assign dc3_c[6] = dc3_g2_2 | (dc3_p2_2 & dc3_g4_0);
				wire dc3_g6 = dc3_g[6] | (dc3_prop[6] & dc3_g2_2);
				wire dc3_p6 = dc3_prop[6] & dc3_p2_2;
				assign dc3_c[7] = dc3_g6 | (dc3_p6 & dc3_g4_0);
				assign dc3_c[8] = dc3_g[7] | (dc3_prop[7] & dc3_g6) | (dc3_prop[7] & dc3_p6 & dc3_g4_0);
				wire [9:0] dc3_w = {dc3_c[8], dc3_p ^ dc3_c[7:0], dc[0]};
				wire unused_sc3_p = sc3_p4_0 & dc3_p4_0;

				reg [9:0] sc3_r, dc3_r;
				always @(posedge b_clk) begin
					sc3_r <= sc3_w;
					dc3_r <= dc3_w;
				end

				/* 4 radix-4 partial products + single 4:2 compressor */
				wire [15:0] pp_p [0:3];
				wire [15:0] pp_q [0:3];
				genvar gm_i;
				for (gm_i = 0; gm_i < 4; gm_i = gm_i + 1) begin : g_m8_pp
					wire [1:0] fs2 = fs_r[2 * gm_i +: 2];
					wire [1:0] fd2 = fd_r[2 * gm_i +: 2];
					wire [9:0] mp =
						(fs2 == 2'd0) ? 10'd0 :
						(fs2 == 2'd1) ? {2'b00, sc_r} :
						(fs2 == 2'd2) ? {1'b0, sc_r, 1'b0} : sc3_r;
					wire [9:0] mq =
						(fd2 == 2'd0) ? 10'd0 :
						(fd2 == 2'd1) ? {2'b00, dc_r} :
						(fd2 == 2'd2) ? {1'b0, dc_r, 1'b0} : dc3_r;
					assign pp_p[gm_i] = {{(6 - 2 * gm_i){1'b0}}, mp, {(2 * gm_i){1'b0}}};
					assign pp_q[gm_i] = {{(6 - 2 * gm_i){1'b0}}, mq, {(2 * gm_i){1'b0}}};
				end

				wire [15:0] p_x01  = pp_p[0] ^ pp_p[1];
				wire [15:0] p_x23  = pp_p[2] ^ pp_p[3];
				wire [15:0] p_x03  = p_x01 ^ p_x23;
				wire [15:0] p_co0  = {((pp_p[0][14:0] & pp_p[1][14:0]) | (pp_p[2][14:0] & (pp_p[0][14:0] ^ pp_p[1][14:0]))), 1'b0};
				wire [15:0] p_s1   = p_x03 ^ p_co0;
				wire [15:0] p_c1   = {((p_x03[14:0] & p_co0[14:0]) | (~p_x03[14:0] & pp_p[3][14:0])), 1'b0};

				wire [15:0] q_x01  = pp_q[0] ^ pp_q[1];
				wire [15:0] q_x23  = pp_q[2] ^ pp_q[3];
				wire [15:0] q_x03  = q_x01 ^ q_x23;
				wire [15:0] q_co0  = {((pp_q[0][14:0] & pp_q[1][14:0]) | (pp_q[2][14:0] & (pp_q[0][14:0] ^ pp_q[1][14:0]))), 1'b0};
				wire [15:0] q_s1   = q_x03 ^ q_co0;
				wire [15:0] q_c1   = {((q_x03[14:0] & q_co0[14:0]) | (~q_x03[14:0] & pp_q[3][14:0])), 1'b0};

				reg [15:0] r_pm_s, r_pm_c, r_qm_s, r_qm_c;
				reg [15:0] r_pp2_reg, r_qq2_reg;
				wire [15:0] pp_sum_w, qq_sum_w;
				wire pp_co_unused, qq_co_unused;
				am_add #(.W(16)) u_p_add (.a(r_pm_s), .b(r_pm_c), .ci(1'b0), .s(pp_sum_w), .co(pp_co_unused));
				am_add #(.W(16)) u_q_add (.a(r_qm_s), .b(r_qm_c), .ci(1'b0), .s(qq_sum_w), .co(qq_co_unused));
				always @(posedge b_clk) begin
					r_pm_s <= p_s1;
					r_pm_c <= p_c1;
					r_qm_s <= q_s1;
					r_qm_c <= q_c1;
					r_pp2_reg <= pp_sum_w;
					r_qq2_reg <= qq_sum_w;
				end
				assign pp2 = r_pp2_reg;
				assign qq2 = r_qq2_reg;
				wire unused_pq_m = pp_co_unused | qq_co_unused;
`else
				am_mul_us #(.AW(8), .BW(8), .LAT(2)) u_p (.clk(b_clk), .en(1'b1), .a(sc_r), .b(fs_r), .p(pp2));
				am_mul_us #(.AW(8), .BW(8), .LAT(2)) u_q (.clk(b_clk), .en(1'b1), .a(dc_r), .b(fd_r), .p(qq2));
`endif
`endif
`ifdef SYNTH_KINTEX_ULTRASCALE
				wire unused_bl1_ch = &{1'b0, bl1_ku[22:20], bl1_ku[11:9], bl1_ku[0],
					(gc == 3 ? {bl1_ku[24:23], bl1_ku[8:1]} : {bl1_ku[26:25], bl1_ku[19:12]})};
`else
				wire unused_bl1_ch = &{1'b0, fs_base_lo[7:4], fd_base_lo[7:4],
					fs_base_hi_a[7:6], fs_base_hi_a[3:0], fs_base_hi_b[5:0],
					fd_base_hi_a[7:6], fd_base_hi_a[3:0], fd_base_hi_b[5:0],
					bl1_lo[22:20], bl1_lo[11:9], bl1_lo[0],
					bl1_hi_a[22:20], bl1_hi_a[11:9], bl1_hi_a[0],
					bl1_hi_b[22:20], bl1_hi_b[11:9], bl1_hi_b[0],
					(gc == 3 ? {bl1_lo[24:23], bl1_lo[8:1], bl1_hi_a[24:23], bl1_hi_a[8:1], bl1_hi_b[24:23], bl1_hi_b[8:1]} :
					           {bl1_lo[26:25], bl1_lo[19:12], bl1_hi_a[26:25], bl1_hi_a[19:12], bl1_hi_b[26:25], bl1_hi_b[19:12]})};
`endif
			end
		end

		/* Matching pipeline registers for S2 (v1_m) and S3 (v2) */
		reg [127:0] s1_m, d1_m, o1_m, o2;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [3:0] wm1_m [0:3];
		reg [3:0] m1_m;
		reg [2:0] fmt1_m;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [11:0] op1_vec_m [0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [3:0] bl_en1_vec_m [0:3];
`ifdef CFG_ROP_ENABLE_LOGICOP
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg lop_en1_m [0:3][0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [3:0] lop_op1_m [0:3][0:3];
`endif
		reg sv_lt_dv_m [0:3][0:3];
		reg sv_gt_dv_m [0:3][0:3];

`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg op_inv_p2 [0:3][0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg op_inv_q2 [0:3][0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg op_sub2 [0:3][0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg op_dq2 [0:3][0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg use_dq_en2 [0:3][0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [7:0] r8_bp2 [0:3][0:3];
		reg [2:0] fmt2_arr [0:3];
		reg [3:0] m2_arr;	/* lane il: bit il of m1_m */

		wire [7:0] r8_bp2_n [0:3][0:3];
		for (gl = 0; gl < 4; gl = gl + 1) begin : g_bp2_l
			for (gc = 0; gc < 4; gc = gc + 1) begin : g_bp2_c
				wire [2:0] op_c = op1_vec_m[gl][3 * gc +: 3];
				wire [7:0] sv_c = s1_m[32 * gl + 8 * gc +: 8];
				wire [7:0] dv_c = d1_m[32 * gl + 8 * gc +: 8];
				wire wm_c = wm1_m[gl][gc];
				wire bl_en_c = bl_en1_vec_m[gl][gc];
				wire lt_c = sv_lt_dv_m[gl][gc];
				wire gt_c = sv_gt_dv_m[gl][gc];
`ifdef CFG_ROP_ENABLE_LOGICOP
				wire lop_en_c = lop_en1_m[gl][gc];
				wire [3:0] lop_op_c = lop_op1_m[gl][gc];
`endif
				wire sel_bp_d = !wm_c || (
`ifdef CFG_ROP_ENABLE_LOGICOP
					!lop_en_c &&
`endif
					bl_en_c && (((op_c == 3'd3) && !lt_c) || ((op_c == 3'd4) && !gt_c)));
				wire sel_bp_s = wm_c &&
`ifdef CFG_ROP_ENABLE_LOGICOP
					!lop_en_c &&
`endif
					(!bl_en_c || ((op_c == 3'd3) && lt_c) || ((op_c == 3'd4) && gt_c));
`ifdef CFG_ROP_ENABLE_LOGICOP
				wire sel_bp_log = wm_c && lop_en_c;
				wire [7:0] logic_bp_w = calc_logic_op(lop_op_c, sv_c, dv_c);
				wire [7:0] bp_mux = (sel_bp_d ? dv_c : 8'd0) | (sel_bp_s ? sv_c : 8'd0) | (sel_bp_log ? logic_bp_w : 8'd0);
`else
				wire [7:0] bp_mux = (sel_bp_d ? dv_c : 8'd0) | (sel_bp_s ? sv_c : 8'd0);
`endif
`ifdef SYNTH_KINTEX7
				genvar gb;
				for (gb = 0; gb < 8; gb = gb + 1) begin : g_bp_buf
					
					LUT1 #(.INIT(2'h2)) u_bp (.I0(bp_mux[gb]), .O(r8_bp2_n[gl][gc][gb]));
				end
`elsif SYNTH_KINTEX_ULTRASCALE
				genvar gb;
				for (gb = 0; gb < 8; gb = gb + 1) begin : g_bp_buf
					assign r8_bp2_n[gl][gc][gb] = bp_mux[gb];
				end
`else
				assign r8_bp2_n[gl][gc] = bp_mux;
`endif
			end
		end

		integer il, ic;
		reg [2:0] op_cur;
		always @(posedge b_clk) begin
			/* S2 (cycle 4 -> 5) */
			s1_m <= s1;
			d1_m <= d1;
			o1_m <= o1;
			fmt1_m <= fmt1;
			m1_m <= m1;
			for (il = 0; il < 4; il = il + 1) begin
				wm1_m[il] <= wm1;
				op1_vec_m[il] <= op1_vec;
				bl_en1_vec_m[il] <= bl_en1_vec;
				for (ic = 0; ic < 4; ic = ic + 1) begin
`ifdef CFG_ROP_ENABLE_LOGICOP
					lop_en1_m[il][ic] <= lop_en1;
					lop_op1_m[il][ic] <= lop_op1;
`endif
					sv_lt_dv_m[il][ic] <= u8_lt(s1[32 * il + 8 * ic +: 8], d1[32 * il + 8 * ic +: 8]);
					sv_gt_dv_m[il][ic] <= u8_lt(d1[32 * il + 8 * ic +: 8], s1[32 * il + 8 * ic +: 8]);
				end
			end

			/* S3 (cycle 5 -> 6) */
			o2 <= o1_m;
			for (il = 0; il < 4; il = il + 1) begin
				fmt2_arr[il] <= fmt1_m;
				m2_arr[il] <= m1_m[il];
				for (ic = 0; ic < 4; ic = ic + 1) begin
					op_cur = op1_vec_m[il][3 * ic +: 3];
					op_inv_p2[il][ic] <= (op_cur == 3'd2);
					op_inv_q2[il][ic] <= (op_cur == 3'd1);
					op_sub2[il][ic]   <= (op_cur == 3'd1) || (op_cur == 3'd2);
					op_dq2[il][ic]    <= (op_cur != 3'd1) && (op_cur != 3'd2) && (op_cur != 3'd3) && (op_cur != 3'd4);
`ifdef CFG_ROP_ENABLE_LOGICOP
					use_dq_en2[il][ic] <= wm1_m[il][ic] && bl_en1_vec_m[il][ic] && !lop_en1_m[il][ic];
`else
					use_dq_en2[il][ic] <= wm1_m[il][ic] && bl_en1_vec_m[il][ic];
`endif
					r8_bp2[il][ic] <= r8_bp2_n[il][ic];
				end
			end
		end

		/* Stages 4, 5, 6, 7, 8 (cycles 6 -> 7 -> 8 -> 9 -> 10 -> 11) */
		reg [127:0] o_s4, o_s5, o_s6, o_s7;
`ifdef SYNTH_KINTEX_ULTRASCALE
		reg [2:0] fmt_s4_ku, fmt_s5_ku, fmt_s6_ku, fmt_s7_ku;
		reg [3:0] m_s4, m_s5, m_s6, m_s7_ku;
		always @(posedge b_clk) begin
			o_s4 <= o2;
			o_s5 <= o_s4;
			o_s6 <= o_s5;
			o_s7 <= o_s6;

			fmt_s4_ku <= fmt2_arr[0];
			fmt_s5_ku <= fmt_s4_ku;
			fmt_s6_ku <= fmt_s5_ku;
			fmt_s7_ku <= fmt_s6_ku;

			m_s4 <= m2_arr;
			m_s5 <= m_s4;
			m_s6 <= m_s5;
			m_s7_ku <= m_s6;
		end
`else
		reg [2:0] fmt_s4 [0:3], fmt_s5 [0:3], fmt_s6 [0:3];
		reg [2:0] fmt_s7_lo_a [0:3], fmt_s7_lo_b [0:3];
		reg [2:0] fmt_s7_hi_a [0:3], fmt_s7_hi_b [0:3];
		/* Lane il keeps bit il of its mask only (the one m_s7 reads). */
		reg [3:0] m_s4, m_s5, m_s6;
		reg m_s7_lo_a [0:3], m_s7_lo_b [0:3];
		reg m_s7_hi_a [0:3], m_s7_hi_b [0:3];

		always @(posedge b_clk) begin
			o_s4 <= o2;
			o_s5 <= o_s4;
			o_s6 <= o_s5;
			o_s7 <= o_s6;

			for (il = 0; il < 4; il = il + 1) begin
				fmt_s4[il] <= fmt2_arr[il];
				fmt_s5[il] <= fmt_s4[il];
				fmt_s6[il] <= fmt_s5[il];
				fmt_s7_lo_a[il] <= fmt_s6[il];
				fmt_s7_lo_b[il] <= fmt_s6[il];
				fmt_s7_hi_a[il] <= fmt_s6[il];
				fmt_s7_hi_b[il] <= fmt_s6[il];

				m_s4[il] <= m2_arr[il];
				m_s5[il] <= m_s4[il];
				m_s6[il] <= m_s5[il];
				m_s7_lo_a[il] <= m_s6[il];
				m_s7_lo_b[il] <= m_s6[il];
				m_s7_hi_a[il] <= m_s6[il];
				m_s7_hi_b[il] <= m_s6[il];
			end
		end
`endif

		wire [127:0] pix_s8;
		for (gl = 0; gl < 4; gl = gl + 1) begin : g_l3
			for (gc = 0; gc < 4; gc = gc + 1) begin : g_c3
				wire [15:0] pp = g_l2[gl].g_c2[gc].pp2;
				wire [15:0] qq = g_l2[gl].g_c2[gc].qq2;

				/* S4 (cycle 6 -> 7): Hold control in parallel with u_p/u_q PREG */
`ifdef SYNTH_KINTEX_ULTRASCALE
				reg op_inv_p_s4_hi0, op_inv_q_s4_hi0;
				reg op_sub_s4, op_nosub_s4, use_dq_sub_s4, use_dq_nosub_s4;
				reg [7:0] r8_bp_s4;
				always @(posedge b_clk) begin
					op_inv_p_s4_hi0 <= op_inv_p2[gl][gc];
					op_inv_q_s4_hi0 <= op_inv_q2[gl][gc];
					op_sub_s4 <= op_sub2[gl][gc];
					op_nosub_s4 <= !op_sub2[gl][gc];
					use_dq_sub_s4 <= use_dq_en2[gl][gc] && op_sub2[gl][gc];
					use_dq_nosub_s4 <= use_dq_en2[gl][gc] && !op_sub2[gl][gc] && op_dq2[gl][gc];
					r8_bp_s4 <= r8_bp2[gl][gc];
				end
`else
				reg op_inv_p_s4_b0l, op_inv_p_s4_b0h, op_inv_p_s4_b1, op_inv_p_s4_hi0, op_inv_p_s4_hi1, op_inv_p_s4_co;
				reg op_inv_q_s4_b0l, op_inv_q_s4_b0h, op_inv_q_s4_b1, op_inv_q_s4_hi0, op_inv_q_s4_hi1, op_inv_q_s4_co;
				reg op_sub_s4, op_nosub_s4, use_dq_sub_s4, use_dq_nosub_s4;
				reg [7:0] r8_bp_s4;
				always @(posedge b_clk) begin
					op_inv_p_s4_b0l <= op_inv_p2[gl][gc];
					op_inv_p_s4_b0h <= op_inv_p2[gl][gc];
					op_inv_p_s4_b1  <= op_inv_p2[gl][gc];
					op_inv_p_s4_hi0 <= op_inv_p2[gl][gc];
					op_inv_p_s4_hi1 <= op_inv_p2[gl][gc];
					op_inv_p_s4_co  <= op_inv_p2[gl][gc];
					op_inv_q_s4_b0l <= op_inv_q2[gl][gc];
					op_inv_q_s4_b0h <= op_inv_q2[gl][gc];
					op_inv_q_s4_b1  <= op_inv_q2[gl][gc];
					op_inv_q_s4_hi0 <= op_inv_q2[gl][gc];
					op_inv_q_s4_hi1 <= op_inv_q2[gl][gc];
					op_inv_q_s4_co  <= op_inv_q2[gl][gc];
					op_sub_s4 <= op_sub2[gl][gc];
					op_nosub_s4 <= !op_sub2[gl][gc];
					use_dq_sub_s4 <= use_dq_en2[gl][gc] && op_sub2[gl][gc];
					use_dq_nosub_s4 <= use_dq_en2[gl][gc] && !op_sub2[gl][gc] && op_dq2[gl][gc];
					r8_bp_s4 <= r8_bp2[gl][gc];
				end
`endif

`ifdef SYNTH_KINTEX_ULTRASCALE
				wire [15:0] p_s4_ku = op_inv_p_s4_hi0 ? ~pp : pp;
				wire [15:0] q_s4_ku = op_inv_q_s4_hi0 ? ~qq : qq;
				wire [15:0] pq_w;
				wire        pq_co_w;
				am_add #(.W(16)) u_pq_add (.a(p_s4_ku), .b(q_s4_ku), .ci(op_sub_s4), .s(pq_w), .co(pq_co_w));
`else
				/* S5 (cycle 7 -> 8): replicated invert + pure-LUT 4-bit CLA b0 + parallel 4+8 carry-select */
				wire [1:0] p_s4_b0l = op_inv_p_s4_b0l ? ~pp[1:0]  : pp[1:0];
				wire [1:0] p_s4_b0h = op_inv_p_s4_b0h ? ~pp[3:2]  : pp[3:2];
				wire [3:0] p_s4_co  = op_inv_p_s4_co  ? ~pp[3:0]  : pp[3:0];
				wire [3:0] p_s4_b1  = op_inv_p_s4_b1  ? ~pp[7:4]  : pp[7:4];
				wire [7:0] p_s4_hi0 = op_inv_p_s4_hi0 ? ~pp[15:8] : pp[15:8];
				wire [7:0] p_s4_hi1 = op_inv_p_s4_hi1 ? ~pp[15:8] : pp[15:8];
				wire [1:0] q_s4_b0l = op_inv_q_s4_b0l ? ~qq[1:0]  : qq[1:0];
				wire [1:0] q_s4_b0h = op_inv_q_s4_b0h ? ~qq[3:2]  : qq[3:2];
				wire [3:0] q_s4_co  = op_inv_q_s4_co  ? ~qq[3:0]  : qq[3:0];
				wire [3:0] q_s4_b1  = op_inv_q_s4_b1  ? ~qq[7:4]  : qq[7:4];
				wire [7:0] q_s4_hi0 = op_inv_q_s4_hi0 ? ~qq[15:8] : qq[15:8];
				wire [7:0] q_s4_hi1 = op_inv_q_s4_hi1 ? ~qq[15:8] : qq[15:8];
				wire [3:0] p_s4_b0  = {p_s4_b0h, p_s4_b0l};
				wire [3:0] q_s4_b0  = {q_s4_b0h, q_s4_b0l};
				wire [3:0] b0s_g = p_s4_b0 & q_s4_b0;
				wire [3:0] b0s_p = p_s4_b0 ^ q_s4_b0;
				wire [3:0] b0s_o = p_s4_b0 | q_s4_b0;
				wire [3:0] b0s_c = {
					b0s_g[2] | (b0s_o[2] & b0s_g[1]) | (b0s_o[2] & b0s_o[1] & (b0s_g[0] | (b0s_o[0] & op_sub_s4))),
					b0s_g[1] | (b0s_o[1] & b0s_g[0]) | (b0s_o[1] & b0s_o[0] & op_sub_s4),
					b0s_g[0] | (b0s_o[0] & op_sub_s4),
					op_sub_s4
				};
				wire [3:0] pq_b0_w = b0s_p ^ b0s_c;
				wire [3:0] pq_b1_0_w, pq_b1_1_w;
				wire [7:0] pq_hi0_w, pq_hi1_w;
				wire pq_b1_0_co_w, pq_b1_1_co_w, pq_hi0_co_w, pq_hi1_co_w;
				wire [3:0] b0_g = p_s4_co & q_s4_co;
				wire [3:0] b0_p = p_s4_co | q_s4_co;
				wire pq_b0_co_w = b0_g[3] | (b0_p[3] & b0_g[2]) | (b0_p[3] & b0_p[2] & b0_g[1]) | (b0_p[3] & b0_p[2] & b0_p[1] & (b0_g[0] | (b0_p[0] & op_sub_s4)));
`ifdef SYNTH_KINTEX7
				am_add #(.W(4)) u_pq_b1_0 (.a(p_s4_b1),  .b(q_s4_b1),  .ci(1'b0),      .s(pq_b1_0_w), .co(pq_b1_0_co_w));
				am_add #(.W(4)) u_pq_b1_1 (.a(p_s4_b1),  .b(q_s4_b1),  .ci(1'b1),      .s(pq_b1_1_w), .co(pq_b1_1_co_w));
				am_add #(.W(8)) u_pq_hi0  (.a(p_s4_hi0), .b(q_s4_hi0), .ci(1'b0),      .s(pq_hi0_w),  .co(pq_hi0_co_w));
				am_add #(.W(8)) u_pq_hi1  (.a(p_s4_hi1), .b(q_s4_hi1), .ci(1'b1),      .s(pq_hi1_w),  .co(pq_hi1_co_w));
				wire [7:0] pq_lo_w = {pq_b0_co_w ? pq_b1_1_w : pq_b1_0_w, pq_b0_w};
				wire pq_lo_co_w = pq_b1_0_co_w | (pq_b1_1_co_w & pq_b0_co_w);
				wire [15:0] pq_w = {pq_lo_co_w ? pq_hi1_w : pq_hi0_w, pq_lo_w};
				wire pq_hi_b1_g = pq_hi0_co_w | (pq_hi1_co_w & pq_b1_0_co_w);
				wire pq_hi_b1_p = pq_hi1_co_w & pq_b1_1_co_w;
				wire pq_co_w = pq_hi_b1_g | (pq_hi_b1_p & pq_b0_co_w);
`else
				/* Pure-LUT 4+4+4+4 CLA for b1 and hi (<= 11 cmos3 end-to-end) */
				wire [3:0] b1_g = p_s4_b1 & q_s4_b1;
				wire [3:0] b1_o = p_s4_b1 | q_s4_b1;
				wire [3:0] b1_p = p_s4_b1 ^ q_s4_b1;
				wire [3:0] b1_c0 = {
					b1_g[2] | (b1_o[2] & b1_g[1]) | (b1_o[2] & b1_o[1] & b1_g[0]),
					b1_g[1] | (b1_o[1] & b1_g[0]),
					b1_g[0],
					1'b0
				};
				wire [3:0] b1_c1 = {
					b1_g[2] | (b1_o[2] & b1_g[1]) | (b1_o[2] & b1_o[1] & (b1_g[0] | b1_o[0])),
					b1_g[1] | (b1_o[1] & (b1_g[0] | b1_o[0])),
					b1_g[0] | b1_o[0],
					1'b1
				};
				assign pq_b1_0_w = b1_p ^ b1_c0;
				assign pq_b1_1_w = b1_p ^ b1_c1;
				wire [1:0] b1_gn2 = {
					~(b1_g[3] | (b1_o[3] & b1_g[2])),
					~(b1_g[1] | (b1_o[1] & b1_g[0]))
				};
				wire [1:0] b1_on2 = {~(b1_o[3] & b1_o[2]), ~(b1_o[1] & b1_o[0])};
				wire b1_g4 = !(b1_gn2[1] & (b1_on2[1] | b1_gn2[0]));
				wire b1_p4 = !(b1_on2[1] | b1_on2[0]);
				assign pq_b1_0_co_w = b1_g4;
				assign pq_b1_1_co_w = b1_g4 | b1_p4;

				/* hi0 (ci=0) and hi1 (ci=1) split 4+4 CLA with active-low prefix carry */
				wire [7:0] h0_g = p_s4_hi0 & q_s4_hi0;
				wire [7:0] h0_o = p_s4_hi0 | q_s4_hi0;
				wire [7:0] h0_p = p_s4_hi0 ^ q_s4_hi0;
				wire [3:0] h0l_c = {
					h0_g[2] | (h0_o[2] & h0_g[1]) | (h0_o[2] & h0_o[1] & h0_g[0]),
					h0_g[1] | (h0_o[1] & h0_g[0]),
					h0_g[0], 1'b0
				};
				wire [3:0] h0h_c0 = {
					h0_g[6] | (h0_o[6] & h0_g[5]) | (h0_o[6] & h0_o[5] & h0_g[4]),
					h0_g[5] | (h0_o[5] & h0_g[4]),
					h0_g[4], 1'b0
				};
				wire [3:0] h0h_c1 = {
					h0_g[6] | (h0_o[6] & h0_g[5]) | (h0_o[6] & h0_o[5] & (h0_g[4] | h0_o[4])),
					h0_g[5] | (h0_o[5] & (h0_g[4] | h0_o[4])),
					h0_g[4] | h0_o[4], 1'b1
				};
				wire h0l_co = h0_g[3] | (h0_o[3] & h0_g[2]) | (h0_o[3] & h0_o[2] & h0_g[1]) | (h0_o[3] & h0_o[2] & h0_o[1] & h0_g[0]);
				assign pq_hi0_w = {h0_p[7:4] ^ (h0l_co ? h0h_c1 : h0h_c0), h0_p[3:0] ^ h0l_c};

				wire [7:0] h1_g = p_s4_hi1 & q_s4_hi1;
				wire [7:0] h1_o = p_s4_hi1 | q_s4_hi1;
				wire [7:0] h1_p = p_s4_hi1 ^ q_s4_hi1;
				wire [3:0] h1l_c = {
					h1_g[2] | (h1_o[2] & h1_g[1]) | (h1_o[2] & h1_o[1] & (h1_g[0] | h1_o[0])),
					h1_g[1] | (h1_o[1] & (h1_g[0] | h1_o[0])),
					h1_g[0] | h1_o[0], 1'b1
				};
				wire [3:0] h1h_c0 = {
					h1_g[6] | (h1_o[6] & h1_g[5]) | (h1_o[6] & h1_o[5] & h1_g[4]),
					h1_g[5] | (h1_o[5] & h1_g[4]),
					h1_g[4], 1'b0
				};
				wire [3:0] h1h_c1 = {
					h1_g[6] | (h1_o[6] & h1_g[5]) | (h1_o[6] & h1_o[5] & (h1_g[4] | h1_o[4])),
					h1_g[5] | (h1_o[5] & (h1_g[4] | h1_o[4])),
					h1_g[4] | h1_o[4], 1'b1
				};
				wire h1l_co = h1_g[3] | (h1_o[3] & h1_g[2]) | (h1_o[3] & h1_o[2] & h1_g[1]) | (h1_o[3] & h1_o[2] & h1_o[1] & (h1_g[0] | h1_o[0]));
				assign pq_hi1_w = {h1_p[7:4] ^ (h1l_co ? h1h_c1 : h1h_c0), h1_p[3:0] ^ h1l_c};

				/* Shallow active-low 8-bit hi generate/propagate + 1-gate combine with b1 & b0_co */
				wire [3:0] hi_gn2 = {
					~(h0_g[7] | (h0_o[7] & h0_g[6])),
					~(h0_g[5] | (h0_o[5] & h0_g[4])),
					~(h0_g[3] | (h0_o[3] & h0_g[2])),
					~(h0_g[1] | (h0_o[1] & h0_g[0]))
				};
				wire [3:0] hi_on2 = {
					~(h0_o[7] & h0_o[6]), ~(h0_o[5] & h0_o[4]),
					~(h0_o[3] & h0_o[2]), ~(h0_o[1] & h0_o[0])
				};
				wire [1:0] hi_g4 = {!(hi_gn2[3] & (hi_on2[3] | hi_gn2[2])), !(hi_gn2[1] & (hi_on2[1] | hi_gn2[0]))};
				wire [1:0] hi_p4 = {!(hi_on2[3] | hi_on2[2]), !(hi_on2[1] | hi_on2[0])};
				wire hi_gn8 = !(hi_g4[1] | (hi_p4[1] & hi_g4[0]));
				wire hi_on8 = !(hi_p4[1] & hi_p4[0]);
				assign pq_hi0_co_w = ~hi_gn8;
				assign pq_hi1_co_w = !(hi_gn8 & hi_on8);

				wire [7:0] pq_lo_w = {pq_b0_co_w ? pq_b1_1_w : pq_b1_0_w, pq_b0_w};
				wire pq_lo_co_w = pq_b1_0_co_w | (pq_b1_1_co_w & pq_b0_co_w);
				wire [15:0] pq_w = {pq_lo_co_w ? pq_hi1_w : pq_hi0_w, pq_lo_w};
				wire lo_co_n = !(b1_g4 | (b1_p4 & pq_b0_co_w));
				wire pq_co_w = !(hi_gn8 & (hi_on8 | lo_co_n));
				wire pq_hi_b1_g = pq_hi0_co_w;
				wire pq_hi_b1_p = pq_hi1_co_w;
`endif
`endif
				reg [15:0] pq_s5;
				reg x16_s5, use_dq_s5;
				reg [7:0] r8_bp_s5;
				always @(posedge b_clk) begin
					pq_s5 <= pq_w;
					x16_s5 <= op_nosub_s4 && pq_co_w;
					use_dq_s5 <= use_dq_nosub_s4 || (use_dq_sub_s4 && pq_co_w);
					r8_bp_s5 <= r8_bp_s4;
				end

				/* S6 (cycle 8 -> 9): div255 3:2 compressor (pure LUT, 0 CARRY4s) */
				wire [16:0] x_s5 = {x16_s5, pq_s5};
				wire [16:0] u_w, v_w;
				assign u_w[0] = x_s5[0] ^ x_s5[8] ^ x_s5[7];
				assign v_w[0] = 1'b0;
				assign u_w[1] = x_s5[1] ^ x_s5[9];
				assign v_w[1] = (x_s5[0] & x_s5[8]) | (x_s5[8] & x_s5[7]) | (x_s5[0] & x_s5[7]);
				assign u_w[2] = x_s5[2] ^ x_s5[10];
				assign v_w[2] = x_s5[1] & x_s5[9];
				assign u_w[3] = x_s5[3] ^ x_s5[11];
				assign v_w[3] = x_s5[2] & x_s5[10];
				assign u_w[4] = x_s5[4] ^ x_s5[12];
				assign v_w[4] = x_s5[3] & x_s5[11];
				assign u_w[5] = x_s5[5] ^ x_s5[13];
				assign v_w[5] = x_s5[4] & x_s5[12];
				assign u_w[6] = x_s5[6] ^ x_s5[14];
				assign v_w[6] = x_s5[5] & x_s5[13];
				assign u_w[7] = ~(x_s5[7] ^ x_s5[15]);
				assign v_w[7] = x_s5[6] & x_s5[14];
				assign u_w[8] = x_s5[8] ^ x_s5[16];
				assign v_w[8] = x_s5[7] | x_s5[15];
				assign u_w[9] = x_s5[9];
				assign v_w[9] = x_s5[8] & x_s5[16];
				assign u_w[16:10] = x_s5[16:10];
				assign v_w[16:10] = 7'd0;
				wire y16_w = x_s5[16] | (&x_s5[15:7]);

				reg [16:0] u_s6, v_s6;
				reg y16_s6, use_dq_s6;
				reg [7:0] r8_bp_s6;
				always @(posedge b_clk) begin
					u_s6 <= u_w;
					v_s6 <= v_w;
					y16_s6 <= y16_w;
					use_dq_s6 <= use_dq_s5;
					r8_bp_s6 <= r8_bp_s5;
				end

				/* S7 (cycle 9 -> 10): div255 17-bit add + clamp/bypass mux (Pre=0, Post=1) */
				wire [16:0] div_s_w;
				wire div_co_unused;
				am_add #(.W(17)) u_div_add (
					.a(u_s6), .b(v_s6), .ci(y16_s6), .s(div_s_w), .co(div_co_unused)
				);
				wire [7:0] ch_s7_w = use_dq_s6 ? ({8{div_s_w[16]}} | div_s_w[15:8]) : r8_bp_s6;
				reg [7:0] ch_raw_s7;
`ifdef SYNTH_KINTEX_ULTRASCALE
				always @(posedge b_clk) begin
					ch_raw_s7 <= ch_s7_w;
				end
`else
				reg [7:0] ch_rom_u5_s7;
				reg [7:0] ch_rom_u6_s7;
				always @(posedge b_clk) begin
					ch_raw_s7 <= ch_s7_w;
					ch_rom_u5_s7 <= ch_s7_w;
					ch_rom_u6_s7 <= ch_s7_w;
				end
`endif
				wire unused_div = &{1'b0, div_co_unused, div_s_w[7:0]};
			end

			/* S8 (cycle 10 -> 11): ROM lookup + format pack -> registered b_pix */
			wire [31:0] o_lane = o_s7[32 * gl +: 32];
			wire [7:0] ch0 = g_c3[0].ch_raw_s7;
			wire [7:0] ch1 = g_c3[1].ch_raw_s7;
			wire [7:0] ch2 = g_c3[2].ch_raw_s7;
			wire [7:0] ch3 = g_c3[3].ch_raw_s7;

`ifdef SYNTH_KINTEX_ULTRASCALE
			wire [2:0] fmt_lo_a = fmt_s7_ku;
			wire [2:0] fmt_lo_b = fmt_s7_ku;
			wire [2:0] fmt_hi_a = fmt_s7_ku;
			wire [2:0] fmt_hi_b = fmt_s7_ku;
`else
			wire [2:0] fmt_lo_a = fmt_s7_lo_a[gl];
			wire [2:0] fmt_lo_b = fmt_s7_lo_b[gl];
			wire [2:0] fmt_hi_a = fmt_s7_hi_a[gl];
			wire [2:0] fmt_hi_b = fmt_s7_hi_b[gl];
`endif
			reg [7:0] px_out_lo_a, px_out_lo_b, px_out_hi_a, px_out_hi_b;
			if (ENABLE_RGB565 != 0) begin : g_pack_565
				/* Distributed ROM tables for round(v * 31 / 255) and round(v * 63 / 255). */
				(* rom_style = "distributed" *) reg [4:0] rom_u5 [0:255];
				(* rom_style = "distributed" *) reg [5:0] rom_u6 [0:255];
				integer ir;
				reg [31:0] u5_init, u6_init;
				initial begin
					for (ir = 0; ir < 256; ir = ir + 1) begin
						u5_init = (ir * 31 + 128 + ((ir * 31 + 128) >> 8)) >> 8;
						u6_init = (ir * 63 + 128 + ((ir * 63 + 128) >> 8)) >> 8;
						rom_u5[ir] = u5_init[4:0];
						rom_u6[ir] = u6_init[5:0];
					end
				end
`ifdef SYNTH_KINTEX_ULTRASCALE
				wire [4:0] r5 = rom_u5[ch0];
				wire [5:0] g6 = rom_u6[ch1];
				wire [4:0] g5 = rom_u5[ch1];
				wire [4:0] b5 = rom_u5[ch2];
`else
				wire [4:0] r5 = rom_u5[g_c3[0].ch_rom_u5_s7];
				wire [5:0] g6 = rom_u6[g_c3[1].ch_rom_u6_s7];
				wire [4:0] g5 = rom_u5[g_c3[1].ch_rom_u5_s7];
				wire [4:0] b5 = rom_u5[g_c3[2].ch_rom_u5_s7];
				wire unused_rom3 = &{1'b0, g_c3[0].ch_rom_u6_s7, g_c3[2].ch_rom_u6_s7, g_c3[3].ch_rom_u5_s7, g_c3[3].ch_rom_u6_s7};
`endif
				wire a1 = ch3[7];
				always @(*) begin
					case (fmt_lo_a)
					F_BGRA8: px_out_lo_a = ch2;
					F_RGBA8: px_out_lo_a = ch0;
					F_R8:    px_out_lo_a = ch0;
					F_RG8:   px_out_lo_a = ch0;
					F_565:   px_out_lo_a = {g6[2:0], b5};
					F_1555:  px_out_lo_a = {g5[2:0], b5};
					default: px_out_lo_a = o_lane[7:0];
					endcase
					case (fmt_lo_b)
					F_BGRA8: px_out_lo_b = ch1;
					F_RGBA8: px_out_lo_b = ch1;
					F_R8:    px_out_lo_b = o_lane[15:8];
					F_RG8:   px_out_lo_b = ch1;
					F_565:   px_out_lo_b = {r5, g6[5:3]};
					F_1555:  px_out_lo_b = {a1, r5, g5[4:3]};
					default: px_out_lo_b = o_lane[15:8];
					endcase
					case (fmt_hi_a)
					F_BGRA8: px_out_hi_a = ch0;
					F_RGBA8: px_out_hi_a = ch2;
					default: px_out_hi_a = o_lane[23:16];
					endcase
					case (fmt_hi_b)
					F_BGRA8: px_out_hi_b = ch3;
					F_RGBA8: px_out_hi_b = ch3;
					default: px_out_hi_b = o_lane[31:24];
					endcase
				end
			end else begin : g_pack_no565
`ifndef SYNTH_KINTEX_ULTRASCALE
				wire unused_rom3 = &{1'b0,
					g_c3[0].ch_rom_u5_s7, g_c3[0].ch_rom_u6_s7,
					g_c3[1].ch_rom_u5_s7, g_c3[1].ch_rom_u6_s7,
					g_c3[2].ch_rom_u5_s7, g_c3[2].ch_rom_u6_s7,
					g_c3[3].ch_rom_u5_s7, g_c3[3].ch_rom_u6_s7};
`endif
				always @(*) begin
					case (fmt_lo_a)
					F_BGRA8: px_out_lo_a = ch2;
					F_RGBA8: px_out_lo_a = ch0;
					F_R8:    px_out_lo_a = ch0;
					F_RG8:   px_out_lo_a = ch0;
					default: px_out_lo_a = o_lane[7:0];
					endcase
					case (fmt_lo_b)
					F_BGRA8: px_out_lo_b = ch1;
					F_RGBA8: px_out_lo_b = ch1;
					F_RG8:   px_out_lo_b = ch1;
					default: px_out_lo_b = o_lane[15:8];
					endcase
					case (fmt_hi_a)
					F_BGRA8: px_out_hi_a = ch0;
					F_RGBA8: px_out_hi_a = ch2;
					default: px_out_hi_a = o_lane[23:16];
					endcase
					case (fmt_hi_b)
					F_BGRA8: px_out_hi_b = ch3;
					F_RGBA8: px_out_hi_b = ch3;
					default: px_out_hi_b = o_lane[31:24];
					endcase
				end
			end
`ifdef SYNTH_KINTEX_ULTRASCALE
			assign pix_s8[32 * gl +: 8]       = m_s7_ku[gl] ? px_out_lo_a : o_lane[7:0];
			assign pix_s8[32 * gl + 8 +: 8]   = m_s7_ku[gl] ? px_out_lo_b : o_lane[15:8];
			assign pix_s8[32 * gl + 16 +: 8]  = m_s7_ku[gl] ? px_out_hi_a : o_lane[23:16];
			assign pix_s8[32 * gl + 24 +: 8]  = m_s7_ku[gl] ? px_out_hi_b : o_lane[31:24];
`else
			assign pix_s8[32 * gl +: 8]       = m_s7_lo_a[gl] ? px_out_lo_a : o_lane[7:0];
			assign pix_s8[32 * gl + 8 +: 8]   = m_s7_lo_b[gl] ? px_out_lo_b : o_lane[15:8];
			assign pix_s8[32 * gl + 16 +: 8]  = m_s7_hi_a[gl] ? px_out_hi_a : o_lane[23:16];
			assign pix_s8[32 * gl + 24 +: 8]  = m_s7_hi_b[gl] ? px_out_hi_b : o_lane[31:24];
`endif
		end

		always @(posedge b_clk) begin
			b_pix <= pix_s8;
		end
	end
	endgenerate

	wire unused_ok = &{1'b0, (LAT != 0), (MRT_COUNT != 0), (ENABLE_RGB565 != 0), b_has_src1, dual_src_en, st_idx[8:2], fmt0};
endmodule

/*
 * 3-stage pipelined fp32-to-unorm8 converter (Pre-CARRY4 LUTs = 0, Post-CARRY4 LUTs <= 1)
 */

module atg_rop_blend_f2u8_pipe (
	input wire clk,
	input wire rst_sync,
	input wire [31:0] f,
`ifdef SYNTH_KINTEX_ULTRASCALE
	input wire [7:0] da,
	(* keep = "true" *) output reg lt_a,
	(* keep = "true" *) output reg lt_b,
`endif
	output reg [7:0] u
);
	/* Stage 1: p = (m << 8) - m, pure-LUT shift amount t = 14 - e[3:0], sticky bit, range/sat flags */
	wire [31:0] p_w;
	wire p_bo_unused;
	am_sub #(.W(32)) u_p (
		.a({1'b1, f[22:0], 8'd0}),
		.b({8'd0, 1'b1, f[22:0]}),
		.bi(1'b0),
		.d(p_w),
		.bo(p_bo_unused)
	);

	wire [3:0] e_lo = f[26:23];
	wire [3:0] t_w = {
		~(e_lo[3] ^ (e_lo[2] & e_lo[1] & e_lo[0])),
		~(e_lo[2] ^ (e_lo[1] & e_lo[0])),
		~(e_lo[1] ^ e_lo[0]),
		e_lo[0]
	};

	wire [3:0] m_nz;
	assign m_nz[0] = (f[5:0]   != 6'd0);
	assign m_nz[1] = (f[11:6]  != 6'd0);
	assign m_nz[2] = (f[17:12] != 6'd0);
	assign m_nz[3] = (f[22:18] != 5'd0);
	wire mant_nz = |m_nz;
	wire st_w = mant_nz || (e_lo != 4'd14);

	wire [7:0] e = f[30:23];
	wire is_nan = (e == 8'hFF) && mant_nz;
	wire in_range_w = !f[31] && (e[7:4] == 4'b0111) && (e_lo != 4'b1111) &&
		(e_lo[3] || (e_lo[2] && (e_lo[1] || e_lo[0])));
	wire sat_w = !f[31] && (e[7] || (&e[6:0])) && !is_nan;

	reg [17:0] p_s1;
	reg [3:0] t_s1;
	reg st_s1, in_range_s1, sat_s1;
	always @(posedge clk) begin
		p_s1 <= p_w[31:14];
		t_s1 <= t_w;
		st_s1 <= st_w;
		in_range_s1 <= in_range_w;
		sat_s1 <= sat_w;
	end

	/* Stage 2: 18-bit right shift by t_s1 (0..9) + RNE carry-in */
	wire [17:0] sh_w;
	am_shift #(.W(18), .SW(4)) u_sh (
		.a(p_s1), .amt(t_s1), .left(1'b0), .arith(1'b0), .y(sh_w)
	);
	reg [7:0] hi_s2;
	reg ci_s2, in_range_s2, sat_s2;
	always @(posedge clk) begin
		hi_s2 <= sh_w[17:10];
		ci_s2 <= sh_w[9] && (st_s1 || sh_w[10]);
		in_range_s2 <= in_range_s1;
		sat_s2 <= sat_s1;
	end

	/* Stage 3: 8-bit RNE rounding add + clamp mux -> registered u */
	wire [7:0] r_w;
	wire r_co_unused;
	am_add #(.W(8)) u_r (
		.a(hi_s2), .b(8'd0), .ci(ci_s2), .s(r_w), .co(r_co_unused)
	);
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [7:0] lt_s;
	wire lt_co;
	am_add #(.W(8)) u_lt (
		.a(hi_s2), .b(da), .ci(ci_s2), .s(lt_s), .co(lt_co)
	);
	wire lt_w = sat_s2 ? 1'b0 : (in_range_s2 ? !(lt_co || (&lt_s)) : 1'b1);
	always @(posedge clk) begin
		u <= sat_s2 ? 8'hFF : (in_range_s2 ? r_w : 8'h00);
		lt_a <= lt_w;
		lt_b <= lt_w;
	end
	wire unused_f2u8 = &{1'b0, rst_sync, p_bo_unused, p_w[13:0], sh_w[8:0], r_co_unused, lt_s};
`else
	always @(posedge clk) begin
		u <= sat_s2 ? 8'hFF : (in_range_s2 ? r_w : 8'h00);
	end
	wire unused_f2u8 = &{1'b0, rst_sync, p_bo_unused, p_w[13:0], sh_w[8:0], r_co_unused};
`endif
endmodule

`default_nettype wire
