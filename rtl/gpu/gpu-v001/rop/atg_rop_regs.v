/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_regs: ROP State Register Bank (design §2.3, ws002-p001).
 * Captures broadcast STATE writes for the ROP range (0x070..0x08F)
 * and exposes decoded configuration signals for blend, logic op,
 * formats, write masks, constants, etc.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rop_regs (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,

	/* Decoded state outputs */
	output reg [1:0] rt_format0,
	output reg [31:0] rt_formats,
	output wire [4*27-1:0] blend_modes,
	output reg [15:0] write_mask,
	output reg [31:0] blend_const,
	output wire [31:0] blend_const_fp32,
	output reg kc_sel,
	output reg occ_en,
	output reg logic_op_en,
	output reg [3:0] logic_op,
	output wire [3:0] logic_op_ens,
	output wire [15:0] logic_ops,
	output reg dual_src_en
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	reg [26:0] bls [0:3];
	reg lop_en [0:3];
	reg [3:0] lop_op [0:3];
	reg [31:0] kcf;	/* fp32 constants as bytes */

`ifdef SYNTH_ASIC
	/* Pipeline state write bus with replicated control/data FFs (<= 16 fanout, <= 13 cmos3) */
	(* keep = "true", dont_touch = "true" *) reg r_st_we_cfg, r_st_we_bls0, r_st_we_bls1, r_st_we_bls2, r_st_we_bls3, r_st_we_kc, r_st_we_kcf;
	(* keep = "true", dont_touch = "true" *) reg [8:0] r_st_idx_cfg, r_st_idx_bls0, r_st_idx_bls1, r_st_idx_bls2, r_st_idx_bls3, r_st_idx_kc, r_st_idx_kcf;
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_st_wdata_lo, r_st_wdata_hi, r_st_wdata_bls, r_st_wdata_kcf;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_we_cfg   <= 1'b0;
			r_st_we_bls0  <= 1'b0;
			r_st_we_bls1  <= 1'b0;
			r_st_we_bls2  <= 1'b0;
			r_st_we_bls3  <= 1'b0;
			r_st_we_kc    <= 1'b0;
			r_st_we_kcf   <= 1'b0;
			r_st_idx_cfg  <= 9'd0;
			r_st_idx_bls0 <= 9'd0;
			r_st_idx_bls1 <= 9'd0;
			r_st_idx_bls2 <= 9'd0;
			r_st_idx_bls3 <= 9'd0;
			r_st_idx_kc   <= 9'd0;
			r_st_idx_kcf  <= 9'd0;
			r_st_wdata_lo  <= 32'd0;
			r_st_wdata_hi  <= 32'd0;
			r_st_wdata_bls <= 32'd0;
			r_st_wdata_kcf <= 32'd0;
		end else begin
			r_st_we_cfg   <= st_we;
			r_st_we_bls0  <= st_we;
			r_st_we_bls1  <= st_we;
			r_st_we_bls2  <= st_we;
			r_st_we_bls3  <= st_we;
			r_st_we_kc    <= st_we;
			r_st_we_kcf   <= st_we;
			r_st_idx_cfg   <= st_idx;
			r_st_idx_bls0  <= st_idx;
			r_st_idx_bls1  <= st_idx;
			r_st_idx_bls2  <= st_idx;
			r_st_idx_bls3  <= st_idx;
			r_st_idx_kc    <= st_idx;
			r_st_idx_kcf   <= st_idx;
			r_st_wdata_lo  <= st_wdata;
			r_st_wdata_hi  <= st_wdata;
			r_st_wdata_bls <= st_wdata;
			r_st_wdata_kcf <= st_wdata;
		end
	end

	/* 3-stage pipelined f2u8 for kcf (matches atg_rop_blend_f2u8_pipe, <= 12 cmos3) */
	wire [31:0] kcf_p_w;
	wire kcf_p_bo;
	am_sub #(.W(32)) u_kcf_p (
		.a({1'b1, r_st_wdata_kcf[22:0], 8'd0}),
		.b({8'd0, 1'b1, r_st_wdata_kcf[22:0]}),
		.bi(1'b0),
		.d(kcf_p_w),
		.bo(kcf_p_bo)
	);
	wire [3:0] kcf_elo = r_st_wdata_kcf[26:23];
	wire [3:0] kcf_t_w = {
		~(kcf_elo[3] ^ (kcf_elo[2] & kcf_elo[1] & kcf_elo[0])),
		~(kcf_elo[2] ^ (kcf_elo[1] & kcf_elo[0])),
		~(kcf_elo[1] ^ kcf_elo[0]),
		kcf_elo[0]
	};
	wire [3:0] kcf_mnz;
	assign kcf_mnz[0] = (r_st_wdata_kcf[5:0]   != 6'd0);
	assign kcf_mnz[1] = (r_st_wdata_kcf[11:6]  != 6'd0);
	assign kcf_mnz[2] = (r_st_wdata_kcf[17:12] != 6'd0);
	assign kcf_mnz[3] = (r_st_wdata_kcf[22:18] != 5'd0);
	wire kcf_mant_nz = |kcf_mnz;
	wire kcf_st_w = kcf_mant_nz || (kcf_elo != 4'd14);
	wire [7:0] kcf_e = r_st_wdata_kcf[30:23];
	wire kcf_is_nan = (kcf_e == 8'hFF) && kcf_mant_nz;
	wire kcf_in_range_w = !r_st_wdata_kcf[31] && (kcf_e[7:4] == 4'b0111) && (kcf_elo != 4'b1111) &&
		(kcf_elo[3] || (kcf_elo[2] && (kcf_elo[1] || kcf_elo[0])));
	wire kcf_sat_w = !r_st_wdata_kcf[31] && (kcf_e[7] || (&kcf_e[6:0])) && !kcf_is_nan;

	reg [17:0] kcf_p_s1;
	reg [3:0]  kcf_t_s1;
	reg        kcf_st_s1, kcf_in_range_s1, kcf_sat_s1;
	wire [17:0] kcf_sh_w;
	am_shift #(.W(18), .SW(4)) u_kcf_sh (
		.a(kcf_p_s1), .amt(kcf_t_s1), .left(1'b0), .arith(1'b0), .y(kcf_sh_w)
	);
	reg [7:0] kcf_hi_s2;
	reg       kcf_ci_s2, kcf_in_range_s2, kcf_sat_s2;
	wire [7:0] kcf_r_w;
	wire kcf_r_co;
	am_add #(.W(8)) u_kcf_r (.a(kcf_hi_s2), .b(8'd0), .ci(kcf_ci_s2), .s(kcf_r_w), .co(kcf_r_co));
	(* keep = "true", dont_touch = "true" *) reg [7:0] kcf_n_s3_lo, kcf_n_s3_hi;
	(* keep = "true", dont_touch = "true" *) reg       kcf_v0a, kcf_v0b, kcf_v0c_0, kcf_v0c_1, kcf_v0c_2, kcf_v0c_3;
	(* keep = "true", dont_touch = "true" *) reg [1:0] kcf_k0a, kcf_k0b, kcf_k0c_0, kcf_k0c_1, kcf_k0c_2, kcf_k0c_3;
	wire [1:0] s_k_kcf;
	wire s_k_kcf_co;
	am_add #(.W(2)) u_s_k_kcf (.a(r_st_idx_kcf[1:0]), .b(2'd0), .ci(1'b1), .s(s_k_kcf), .co(s_k_kcf_co));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			kcf_p_s1 <= 18'd0; kcf_t_s1 <= 4'd0;
			kcf_st_s1 <= 1'b0; kcf_in_range_s1 <= 1'b0; kcf_sat_s1 <= 1'b0;
			kcf_hi_s2 <= 8'd0; kcf_ci_s2 <= 1'b0;
			kcf_in_range_s2 <= 1'b0; kcf_sat_s2 <= 1'b0;
			kcf_n_s3_lo <= 8'd0; kcf_n_s3_hi <= 8'd0;
			kcf_v0a <= 1'b0; kcf_v0b <= 1'b0;
			kcf_v0c_0 <= 1'b0; kcf_v0c_1 <= 1'b0; kcf_v0c_2 <= 1'b0; kcf_v0c_3 <= 1'b0;
			kcf_k0a <= 2'd0; kcf_k0b <= 2'd0;
			kcf_k0c_0 <= 2'd0; kcf_k0c_1 <= 2'd0; kcf_k0c_2 <= 2'd0; kcf_k0c_3 <= 2'd0;
		end else begin
			kcf_p_s1 <= kcf_p_w[31:14];
			kcf_t_s1 <= kcf_t_w;
			kcf_st_s1 <= kcf_st_w;
			kcf_in_range_s1 <= kcf_in_range_w;
			kcf_sat_s1 <= kcf_sat_w;
			kcf_hi_s2 <= kcf_sh_w[17:10];
			kcf_ci_s2 <= kcf_sh_w[9] && (kcf_st_s1 || kcf_sh_w[10]);
			kcf_in_range_s2 <= kcf_in_range_s1;
			kcf_sat_s2 <= kcf_sat_s1;
			kcf_n_s3_lo <= kcf_sat_s2 ? 8'hFF : (kcf_in_range_s2 ? kcf_r_w : 8'h00);
			kcf_n_s3_hi <= kcf_sat_s2 ? 8'hFF : (kcf_in_range_s2 ? kcf_r_w : 8'h00);
			kcf_v0a <= r_st_we_kcf && (r_st_idx_kcf >= GHCI_S_BLEND_CONST_R && r_st_idx_kcf < GHCI_S_BLEND_CONST_R + 9'd4);
			kcf_k0a <= s_k_kcf;
			kcf_v0b <= kcf_v0a;
			kcf_k0b <= kcf_k0a;
			kcf_v0c_0 <= kcf_v0b;
			kcf_v0c_1 <= kcf_v0b;
			kcf_v0c_2 <= kcf_v0b;
			kcf_v0c_3 <= kcf_v0b;
			kcf_k0c_0 <= kcf_k0b;
			kcf_k0c_1 <= kcf_k0b;
			kcf_k0c_2 <= kcf_k0b;
			kcf_k0c_3 <= kcf_k0b;
		end
	end

	(* keep = "true", dont_touch = "true" *) reg we_fmt0, we_fmt_lo, we_fmt_hi, we_wm, we_kc_lo, we_kc_hi;
	(* keep = "true", dont_touch = "true" *) reg we_bls0_lo, we_bls0_hi, we_bls1_lo, we_bls1_hi;
	(* keep = "true", dont_touch = "true" *) reg we_bls2_lo, we_bls2_hi, we_bls3_lo, we_bls3_hi;
	(* keep = "true", dont_touch = "true" *) reg we_ctrl_g, we_ctrl_01, we_ctrl_23;
	(* keep = "true", dont_touch = "true" *) reg we_lop_g, we_lop_01, we_lop_23;
	(* keep = "true", dont_touch = "true" *) reg lop_bcast_01, lop_bcast_23;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			we_fmt0 <= 1'b0; we_fmt_lo <= 1'b0; we_fmt_hi <= 1'b0;
			we_wm   <= 1'b0; we_kc_lo  <= 1'b0; we_kc_hi  <= 1'b0;
			we_bls0_lo <= 1'b0; we_bls0_hi <= 1'b0;
			we_bls1_lo <= 1'b0; we_bls1_hi <= 1'b0;
			we_bls2_lo <= 1'b0; we_bls2_hi <= 1'b0;
			we_bls3_lo <= 1'b0; we_bls3_hi <= 1'b0;
			we_ctrl_g <= 1'b0; we_ctrl_01 <= 1'b0; we_ctrl_23 <= 1'b0;
			we_lop_g  <= 1'b0; we_lop_01  <= 1'b0; we_lop_23  <= 1'b0;
			lop_bcast_01 <= 1'b0; lop_bcast_23 <= 1'b0;
		end else begin
			we_fmt0    <= r_st_we_cfg  && (r_st_idx_cfg  == GHCI_S_RT_FORMAT);
			we_fmt_lo  <= r_st_we_cfg  && (r_st_idx_cfg  == GHCI_S_RT_FORMATS);
			we_fmt_hi  <= r_st_we_cfg  && (r_st_idx_cfg  == GHCI_S_RT_FORMATS);
			we_wm      <= r_st_we_cfg  && (r_st_idx_cfg  == GHCI_S_WRITE_MASK);
			we_kc_lo   <= r_st_we_kc   && (r_st_idx_kc   == GHCI_S_BLEND_CONST);
			we_kc_hi   <= r_st_we_kc   && (r_st_idx_kc   == GHCI_S_BLEND_CONST);
			we_bls0_lo <= r_st_we_bls0 && (r_st_idx_bls0 == GHCI_S_BLEND);
			we_bls0_hi <= r_st_we_bls0 && (r_st_idx_bls0 == GHCI_S_BLEND);
			we_bls1_lo <= r_st_we_bls1 && (r_st_idx_bls1 == GHCI_S_BLEND1);
			we_bls1_hi <= r_st_we_bls1 && (r_st_idx_bls1 == GHCI_S_BLEND1);
			we_bls2_lo <= r_st_we_bls2 && (r_st_idx_bls2 == GHCI_S_BLEND1 + 9'd1);
			we_bls2_hi <= r_st_we_bls2 && (r_st_idx_bls2 == GHCI_S_BLEND1 + 9'd1);
			we_bls3_lo <= r_st_we_bls3 && (r_st_idx_bls3 == GHCI_S_BLEND1 + 9'd2);
			we_bls3_hi <= r_st_we_bls3 && (r_st_idx_bls3 == GHCI_S_BLEND1 + 9'd2);
			we_ctrl_g  <= r_st_we_cfg  && (r_st_idx_cfg  == GHCI_S_ROP_CTRL);
			we_ctrl_01 <= r_st_we_cfg  && (r_st_idx_cfg  == GHCI_S_ROP_CTRL);
			we_ctrl_23 <= r_st_we_cfg  && (r_st_idx_cfg  == GHCI_S_ROP_CTRL);
			we_lop_g   <= r_st_we_cfg  && (r_st_idx_cfg  == GHCI_S_LOGIC_OP);
			we_lop_01  <= r_st_we_cfg  && (r_st_idx_cfg  == GHCI_S_LOGIC_OP);
			we_lop_23  <= r_st_we_cfg  && (r_st_idx_cfg  == GHCI_S_LOGIC_OP);
			lop_bcast_01 <= (r_st_wdata_hi[31:8] == 24'd0);
			lop_bcast_23 <= (r_st_wdata_hi[31:8] == 24'd0);
		end
	end

	(* keep = "true", dont_touch = "true" *) reg [31:0] r_wdata_d1_lo, r_wdata_d1_hi, r_wdata_d1_bls, r_wdata_d1_kc;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_wdata_d1_lo  <= 32'd0;
			r_wdata_d1_hi  <= 32'd0;
			r_wdata_d1_bls <= 32'd0;
			r_wdata_d1_kc  <= 32'd0;
		end else begin
			r_wdata_d1_lo  <= r_st_wdata_lo;
			r_wdata_d1_hi  <= r_st_wdata_hi;
			r_wdata_d1_bls <= r_st_wdata_bls;
			r_wdata_d1_kc  <= r_st_wdata_lo;
		end
	end

	integer i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rt_format0 <= 2'd0;
			rt_formats <= 32'd0;
			for (i = 0; i < 4; i = i + 1) begin
				bls[i] <= 27'd0;
				lop_en[i] <= 1'b0;
				lop_op[i] <= 4'd0;
			end
			write_mask <= 16'd0;
			blend_const <= 32'd0;
			kcf <= 32'd0;
			kc_sel <= 1'b0;
			occ_en <= 1'b0;
			logic_op_en <= 1'b0;
			logic_op <= 4'd0;
			dual_src_en <= 1'b0;
		end else begin
			if (we_fmt0)   rt_format0 <= r_wdata_d1_lo[1:0];
			if (we_fmt_lo) rt_formats[15:0]  <= r_wdata_d1_lo[15:0];
			if (we_fmt_hi) rt_formats[31:16] <= r_wdata_d1_hi[31:16];
			if (we_wm)     write_mask <= r_wdata_d1_lo[15:0];
			if (we_bls0_lo) bls[0][13:0]  <= r_wdata_d1_bls[13:0];
			if (we_bls0_hi) bls[0][26:14] <= r_wdata_d1_bls[26:14];
			if (we_bls1_lo) bls[1][13:0]  <= r_wdata_d1_bls[13:0];
			if (we_bls1_hi) bls[1][26:14] <= r_wdata_d1_bls[26:14];
			if (we_bls2_lo) bls[2][13:0]  <= r_wdata_d1_bls[13:0];
			if (we_bls2_hi) bls[2][26:14] <= r_wdata_d1_bls[26:14];
			if (we_bls3_lo) bls[3][13:0]  <= r_wdata_d1_bls[13:0];
			if (we_bls3_hi) bls[3][26:14] <= r_wdata_d1_bls[26:14];
			if (we_kc_lo)   blend_const[15:0]  <= r_wdata_d1_kc[15:0];
			if (we_kc_hi)   blend_const[31:16] <= r_wdata_d1_kc[31:16];
			if (kcf_v0c_0 && (kcf_k0c_0 == 2'd0)) kcf[7:0]   <= kcf_n_s3_lo;
			if (kcf_v0c_1 && (kcf_k0c_1 == 2'd1)) kcf[15:8]  <= kcf_n_s3_lo;
			if (kcf_v0c_2 && (kcf_k0c_2 == 2'd2)) kcf[23:16] <= kcf_n_s3_hi;
			if (kcf_v0c_3 && (kcf_k0c_3 == 2'd3)) kcf[31:24] <= kcf_n_s3_hi;
			if (we_ctrl_g) begin
				occ_en <= r_wdata_d1_lo[0];
				kc_sel <= r_wdata_d1_lo[1];
				logic_op_en <= r_wdata_d1_lo[2];
				logic_op <= r_wdata_d1_lo[6:3];
				dual_src_en <= r_wdata_d1_lo[7];
			end else if (we_lop_g) begin
				logic_op_en <= r_wdata_d1_hi[0];
				logic_op <= r_wdata_d1_hi[4:1];
			end
			if (we_ctrl_01) begin
				lop_en[0] <= r_wdata_d1_lo[2];
				lop_op[0] <= r_wdata_d1_lo[6:3];
				lop_en[1] <= r_wdata_d1_lo[2];
				lop_op[1] <= r_wdata_d1_lo[6:3];
			end else if (we_lop_01) begin
				if (lop_bcast_01) begin
					lop_en[0] <= r_wdata_d1_hi[0];
					lop_op[0] <= r_wdata_d1_hi[4:1];
					lop_en[1] <= r_wdata_d1_hi[0];
					lop_op[1] <= r_wdata_d1_hi[4:1];
				end else begin
					lop_en[0] <= r_wdata_d1_hi[0];
					lop_op[0] <= r_wdata_d1_hi[4:1];
					lop_en[1] <= r_wdata_d1_hi[8];
					lop_op[1] <= r_wdata_d1_hi[12:9];
				end
			end
			if (we_ctrl_23) begin
				lop_en[2] <= r_wdata_d1_lo[2];
				lop_op[2] <= r_wdata_d1_lo[6:3];
				lop_en[3] <= r_wdata_d1_lo[2];
				lop_op[3] <= r_wdata_d1_lo[6:3];
			end else if (we_lop_23) begin
				if (lop_bcast_23) begin
					lop_en[2] <= r_wdata_d1_hi[0];
					lop_op[2] <= r_wdata_d1_hi[4:1];
					lop_en[3] <= r_wdata_d1_hi[0];
					lop_op[3] <= r_wdata_d1_hi[4:1];
				end else begin
					lop_en[2] <= r_wdata_d1_hi[16];
					lop_op[2] <= r_wdata_d1_hi[20:17];
					lop_en[3] <= r_wdata_d1_hi[24];
					lop_op[3] <= r_wdata_d1_hi[28:25];
				end
			end
		end
	end

	wire unused_asic_ok = &{1'b0, kcf_p_bo, kcf_p_w[13:0], kcf_sh_w[8:0], kcf_r_co, s_k_kcf_co};
`else
	reg [26:0] bls_unused;
	wire [1:0] s_k;
	wire s_k_co_unused;
	am_add #(.W(2)) u_s_k (.a(st_idx[1:0]), .b(2'd0), .ci(1'b1), .s(s_k), .co(s_k_co_unused));

	wire [7:0] kcf_n;
	atg_rop_f2u8 u_kcf (.f(st_wdata), .u(kcf_n));

	integer i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rt_format0 <= 2'd0;
			rt_formats <= 32'd0;
			for (i = 0; i < 4; i = i + 1) begin
				bls[i] <= 27'd0;
				lop_en[i] <= 1'b0;
				lop_op[i] <= 4'd0;
			end
			write_mask <= 16'd0;
			blend_const <= 32'd0;
			kcf <= 32'd0;
			kc_sel <= 1'b0;
			occ_en <= 1'b0;
			logic_op_en <= 1'b0;
			logic_op <= 4'd0;
			dual_src_en <= 1'b0;
		end else if (st_we) begin
			if (st_idx == GHCI_S_RT_FORMAT)
				rt_format0 <= st_wdata[1:0];
			if (st_idx == GHCI_S_RT_FORMATS)
				rt_formats <= st_wdata;
			if (st_idx == GHCI_S_WRITE_MASK)
				write_mask <= st_wdata[15:0];
			if (st_idx == GHCI_S_BLEND)
				bls[0] <= st_wdata[26:0];
			if (st_idx >= GHCI_S_BLEND1 && st_idx < GHCI_S_BLEND1 + 9'd3)
				bls[s_k] <= st_wdata[26:0];
			if (st_idx == GHCI_S_BLEND_CONST)
				blend_const <= st_wdata;
			if (st_idx >= GHCI_S_BLEND_CONST_R && st_idx < GHCI_S_BLEND_CONST_R + 9'd4)
				kcf[8 * s_k +: 8] <= kcf_n;
			if (st_idx == GHCI_S_ROP_CTRL) begin
				occ_en <= st_wdata[0];
				kc_sel <= st_wdata[1];
				logic_op_en <= st_wdata[2];
				logic_op <= st_wdata[6:3];
				for (i = 0; i < 4; i = i + 1) begin
					lop_en[i] <= st_wdata[2];
					lop_op[i] <= st_wdata[6:3];
				end
				dual_src_en <= st_wdata[7];
			end
			if (st_idx == GHCI_S_LOGIC_OP) begin
				logic_op_en <= st_wdata[0];
				logic_op <= st_wdata[4:1];
				if (st_wdata[31:8] == 24'd0) begin
					for (i = 0; i < 4; i = i + 1) begin
						lop_en[i] <= st_wdata[0];
						lop_op[i] <= st_wdata[4:1];
					end
				end else begin
					lop_en[0] <= st_wdata[0];
					lop_op[0] <= st_wdata[4:1];
					lop_en[1] <= st_wdata[8];
					lop_op[1] <= st_wdata[12:9];
					lop_en[2] <= st_wdata[16];
					lop_op[2] <= st_wdata[20:17];
					lop_en[3] <= st_wdata[24];
					lop_op[3] <= st_wdata[28:25];
				end
			end
		end
	end

	wire unused_ok = &{1'b0, s_k_co_unused};
`endif

	assign blend_modes = {bls[3], bls[2], bls[1], bls[0]};
	assign blend_const_fp32 = kcf;
	assign logic_op_ens = {lop_en[3], lop_en[2], lop_en[1], lop_en[0]};
	assign logic_ops = {lop_op[3], lop_op[2], lop_op[1], lop_op[0]};
endmodule

`default_nettype wire
