`ifdef SYNTH_ASIC
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_fetch: VF attribute fetch: for each vertex of a warp and each
 * enabled attribute k (ATTR[k]_BASE/DESC), computes the address
 * (per-vertex or per-instance with divisor) and reads the attribute's
 * bytes through the AMB.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf_fetch #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5	/* log2(LINE_BYTES) */
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	/* Vertices of a warp (atg_vf_asm → atg_vf_fetch) */
	input wire vb_valid,
	output wire vb_ready,
	input wire [31:0] vb_index,
	input wire [31:0] vb_inst,
	input wire [4:0] vb_lane,
	input wire vb_last,
	/* Attribute data (atg_vf_fetch → atg_vf_conv) */
	output wire af_valid,
	input wire af_ready,
	output wire [3:0] af_attr,
	output wire [4:0] af_lane,
	output wire [127:0] af_raw,
	output wire af_oob,
	output wire af_last,
	output wire busy,
	/* AMB client port (design §4.1) */
	output wire req_valid,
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
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	`include "atg_fmt_info.vh"
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam integer NBANKS = LINE_BYTES / 8;
	localparam integer NB4 = LINE_BYTES / 4;
	localparam integer NPG = LINE_BYTES / 2;
	localparam integer NP2L1 = LINE_BYTES / 16;
	localparam integer RD_W = 4 + LINE_BYTES;
	localparam integer RD_CSZ = (LINE_BYTES == 32) ? 12 : 24;

	/* Named synchronous reset net so asic-lint excludes it from data fanout checks */
	(* keep = "true" *) wire rst_sync = !rst_n;

	/*
	 * STATE (design §2.3): FIRST_INSTANCE 0x027, ATTR[k]_BASE 0x030 + 2k,
	 * ATTR[k]_DESC 0x031 + 2k, ATTR_DST[k] 0x1C0 + k, ATTR_LIMIT[k] 0x1D0 + k.
	 * Buffer st_wdata, st_we, and st_idx so every net has fanout <= 16.
	 */
	reg [31:0] s_finst;
	reg [31:0] a_base [0:15];
	reg [31:0] a_base_hi [0:15];
	reg [20:0] a_desc [0:15];	/* DESC[20:0]: stride, format, per-instance */
	reg [7:0]  a_div  [0:15];	/* DESC[31:24] */
	reg [15:0] en;
	reg [7:0]  a_vk   [0:15];	/* ATTR_DST[31:24]: the VkFormat, 0 = DESC[19:16] */
	reg [31:0] a_lim  [0:15];

	/* 1-cycle pipelined STATE broadcast registers so st_we/st_idx/st_wdata port_fo <= 15 */
	(* keep = "true", equivalent_register_removal = "no" *) reg [12:0] st_we_s1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [8:0]  st_idx_s1 [0:11];
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] st_wd_s1 [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  wd_nz_s1;

	(* keep = "true" *) wire [5:0] wd_nz_c;
	assign wd_nz_c[0] = |st_wdata[5:0];
	assign wd_nz_c[1] = |st_wdata[11:6];
	assign wd_nz_c[2] = |st_wdata[17:12];
	assign wd_nz_c[3] = |st_wdata[23:18];
	assign wd_nz_c[4] = |st_wdata[29:24];
	assign wd_nz_c[5] = |st_wdata[31:30];
	wire wdata_nz_w = |wd_nz_c;

	wire we_finst_b0 = st_we_s1[0] && (st_idx_s1[0] == GHCI_S_FIRST_INSTANCE);
	wire we_finst_b1 = st_we_s1[3] && (st_idx_s1[3] == GHCI_S_FIRST_INSTANCE);

	wire [15:0] we_base_lo, we_base_hi;
	wire [15:0] we_desc_lo, we_desc_hi, we_div_w;
	wire [15:0] we_dst;
	wire [15:0] we_lim_lo, we_lim_hi;

	genvar gb, gc;
	generate
		for (gb = 0; gb < 16; gb = gb + 1) begin : g_attr_we
			localparam integer B_BLO = gb / 6;               /* banks 0,1,2 */
			localparam integer B_BHI = 3 + (gb / 6);         /* banks 3,4,5 */
			localparam integer B_DLO = 6 + (gb / 6);         /* banks 6,7,8 */
			localparam integer B_DHI = gb / 6;               /* banks 0,1,2 */
			localparam integer B_DIV = 9 + (gb / 6);         /* banks 9,10,11 */
			localparam integer B_DST = 3 + (gb / 6);         /* banks 3,4,5 */
			localparam integer B_LLO = 9 + (gb / 6);         /* banks 9,10,11 */
			localparam integer B_LHI = 6 + (gb / 6);         /* banks 6,7,8 */

			wire s_attr_blo = (st_idx_s1[B_BLO][8:4] == 5'h03) || (st_idx_s1[B_BLO][8:4] == 5'h04);
			wire [3:0] ak_blo = {!st_idx_s1[B_BLO][4], st_idx_s1[B_BLO][3:1]};
			assign we_base_lo[gb] = st_we_s1[B_BLO] && s_attr_blo && !st_idx_s1[B_BLO][0] && (ak_blo == gb[3:0]);

			wire s_attr_bhi = (st_idx_s1[B_BHI][8:4] == 5'h03) || (st_idx_s1[B_BHI][8:4] == 5'h04);
			wire [3:0] ak_bhi = {!st_idx_s1[B_BHI][4], st_idx_s1[B_BHI][3:1]};
			assign we_base_hi[gb] = st_we_s1[B_BHI] && s_attr_bhi && !st_idx_s1[B_BHI][0] && (ak_bhi == gb[3:0]);

			wire s_attr_dlo = (st_idx_s1[B_DLO][8:4] == 5'h03) || (st_idx_s1[B_DLO][8:4] == 5'h04);
			wire [3:0] ak_dlo = {!st_idx_s1[B_DLO][4], st_idx_s1[B_DLO][3:1]};
			assign we_desc_lo[gb] = st_we_s1[B_DLO] && s_attr_dlo && st_idx_s1[B_DLO][0] && (ak_dlo == gb[3:0]);

			wire s_attr_dhi = (st_idx_s1[B_DHI][8:4] == 5'h03) || (st_idx_s1[B_DHI][8:4] == 5'h04);
			wire [3:0] ak_dhi = {!st_idx_s1[B_DHI][4], st_idx_s1[B_DHI][3:1]};
			assign we_desc_hi[gb] = st_we_s1[B_DHI] && s_attr_dhi && st_idx_s1[B_DHI][0] && (ak_dhi == gb[3:0]);

			wire s_attr_div = (st_idx_s1[B_DIV][8:4] == 5'h03) || (st_idx_s1[B_DIV][8:4] == 5'h04);
			wire [3:0] ak_div = {!st_idx_s1[B_DIV][4], st_idx_s1[B_DIV][3:1]};
			assign we_div_w[gb]   = st_we_s1[B_DIV] && s_attr_div && st_idx_s1[B_DIV][0] && (ak_div == gb[3:0]);

			assign we_dst[gb]     = st_we_s1[B_DST] && (st_idx_s1[B_DST][8:4] == GHCI_S_ATTR_DST[8:4])   && (st_idx_s1[B_DST][3:0] == gb[3:0]);
			assign we_lim_lo[gb]  = st_we_s1[B_LLO] && (st_idx_s1[B_LLO][8:4] == GHCI_S_ATTR_LIMIT[8:4]) && (st_idx_s1[B_LLO][3:0] == gb[3:0]);
			assign we_lim_hi[gb]  = st_we_s1[B_LHI] && (st_idx_s1[B_LHI][8:4] == GHCI_S_ATTR_LIMIT[8:4]) && (st_idx_s1[B_LHI][3:0] == gb[3:0]);
		end
	endgenerate

	integer i;
	always @(posedge clk) begin
		for (i = 0; i < 8; i = i + 1)
			st_wd_s1[i] <= st_wdata;
		for (i = 0; i < 12; i = i + 1)
			st_idx_s1[i] <= st_idx;
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			st_we_s1 <= 13'd0;
			wd_nz_s1 <= 2'd0;
			s_finst <= 32'd0;
			en <= 16'd0;
			for (i = 0; i < 16; i = i + 1) begin
				a_base[i] <= 32'd0;
				a_base_hi[i] <= 32'd0;
				a_desc[i] <= 21'd0;
				a_div[i]  <= 8'd0;
				a_vk[i]   <= 8'd0;
				a_lim[i]  <= 32'd0;
			end
		end else begin
			st_we_s1 <= {13{st_we}};
			wd_nz_s1 <= {2{wdata_nz_w}};
			if (we_finst_b0) s_finst[15:0]  <= st_wd_s1[0][15:0];
			if (we_finst_b1) s_finst[31:16] <= st_wd_s1[3][31:16];
			if (st_we && (st_idx[8:4] == GHCI_S_ATTR_BASE_HI[8:4]))
				a_base_hi[st_idx[3:0]] <= st_wdata;
			for (i = 0; i < 16; i = i + 1) begin : blk_cfg
				if (we_base_lo[i]) a_base[i][15:0]  <= st_wd_s1[i / 2][15:0];
				if (we_base_hi[i]) a_base[i][31:16] <= st_wd_s1[i / 2][31:16];
				if (we_desc_lo[i]) a_desc[i][15:0]  <= st_wd_s1[i / 2][15:0];
				if (we_desc_hi[i]) a_desc[i][20:16] <= st_wd_s1[i / 2][20:16];
				if (we_div_w[i])   a_div[i]         <= st_wd_s1[i / 2][31:24];
				if (we_dst[i]) begin
					en[i]   <= wd_nz_s1[i / 8];
					a_vk[i] <= st_wd_s1[i / 2][31:24];
				end
				if (we_lim_lo[i])  a_lim[i][15:0]   <= st_wd_s1[i / 2][15:0];
				if (we_lim_hi[i])  a_lim[i][31:16]  <= st_wd_s1[i / 2][31:16];
			end
		end
	end

	/* 2-LUT 16-bit lowest-bit priority encoder */
	function [3:0] prio16;
		input [15:0] m;
		reg [3:0] g_nz;
		reg [1:0] hi;
		reg [3:0] sub;
		reg [1:0] lo;
		begin
			g_nz[0] = |m[3:0];
			g_nz[1] = |m[7:4];
			g_nz[2] = |m[11:8];
			g_nz[3] = |m[15:12];
			if (g_nz[0])      hi = 2'd0;
			else if (g_nz[1]) hi = 2'd1;
			else if (g_nz[2]) hi = 2'd2;
			else              hi = 2'd3;
			case (hi)
			2'd0: sub = m[3:0];
			2'd1: sub = m[7:4];
			2'd2: sub = m[11:8];
			2'd3: sub = m[15:12];
			endcase
			if (sub[0])      lo = 2'd0;
			else if (sub[1]) lo = 2'd1;
			else if (sub[2]) lo = 2'd2;
			else             lo = 2'd3;
			prio16 = {hi, lo};
		end
	endfunction

	/* 4-to-16 one-hot decoder (constant LUT mapping, 0 arithmetic operators) */
	function [15:0] dec16;
		input [3:0] in;
		begin
			case (in)
			4'd0:  dec16 = 16'h0001;
			4'd1:  dec16 = 16'h0002;
			4'd2:  dec16 = 16'h0004;
			4'd3:  dec16 = 16'h0008;
			4'd4:  dec16 = 16'h0010;
			4'd5:  dec16 = 16'h0020;
			4'd6:  dec16 = 16'h0040;
			4'd7:  dec16 = 16'h0080;
			4'd8:  dec16 = 16'h0100;
			4'd9:  dec16 = 16'h0200;
			4'd10: dec16 = 16'h0400;
			4'd11: dec16 = 16'h0800;
			4'd12: dec16 = 16'h1000;
			4'd13: dec16 = 16'h2000;
			4'd14: dec16 = 16'h4000;
			default: dec16 = 16'h8000;
			endcase
		end
	endfunction

	/* One-hot FSM state registers (replicated FFs, fanout <= 16 without collapsible buffers) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [17:0] st_is_idle_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg        st_is_idle_rdy;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_is_attr1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [26:0] st_is_attr2_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [14:0] st_is_elem_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [19:0] st_is_div_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] st_is_div_add_r;
	reg st_is_mul1;
	reg st_is_mul2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0]  st_is_mul3_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0]  st_is_mul4_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  st_is_mul5_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_is_addr_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [39:0] st_is_oob_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [39:0] st_is_tag_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0]  st_is_plan1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_is_plan2_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [19:0] st_is_req_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0]  st_is_data_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [RD_W-1:0] st_is_rd_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  st_is_rd2_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [27:0] st_is_sh1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [19:0] st_is_sh2_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] st_is_sh3_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0]  st_is_emit_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] st_is_post_emit_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] st_is_none_r;
	wire st_is_idle    = st_is_idle_r[15];
	wire st_is_attr1   = st_is_attr1_r[0];
	wire st_is_attr2   = st_is_attr2_r[0];
	wire st_is_elem    = st_is_elem_r[0];
	wire st_is_div     = st_is_div_r[0];
	wire st_is_div_add = st_is_div_add_r[0];
	wire st_is_mul3    = st_is_mul3_r[0];
	wire st_is_mul4    = st_is_mul4_r[0];
	wire st_is_mul5    = st_is_mul5_r[0];
	wire st_is_addr    = st_is_addr_r[0];
	wire st_is_oob     = st_is_oob_r[0];
	wire st_is_tag     = st_is_tag_r[0];
	wire st_is_plan1   = st_is_plan1_r[0];
	wire st_is_plan2   = st_is_plan2_r[0];
	wire st_is_req     = st_is_req_r[0];
	wire st_is_data    = st_is_data_r[0];
	wire st_is_rd      = st_is_rd_r[0];
	wire st_is_rd2     = st_is_rd2_r[0];
	wire st_is_sh1     = st_is_sh1_r[0];
	wire st_is_sh2     = st_is_sh2_r[0];
	wire st_is_sh3     = st_is_sh3_r[0];
	wire st_is_emit    = st_is_emit_r[0];
	wire st_is_none    = st_is_none_r[0];

	/* The vertex */
	reg [31:0] v_idx, v_inst;
	reg [4:0]  v_lane;
	reg        v_last;
	reg [15:0] rem;
	reg [15:0] rem_next_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] rem_next_z_vec;
	wire rem_next_z_r = rem_next_z_vec[0];
	reg [3:0]  k_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [221:0] k_lo_vec;
	(* keep = "true", equivalent_register_removal = "no" *) reg [39:0]  k_hi_vec;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]   k_lo_src [0:3];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]   k_hi_src0, k_hi_src1, k_hi_src2;
	reg [3:0]  next_k_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [19:0] next_k_lo_vec;
	wire [1:0] next_k_lo_b [0:9];
	generate
		for (gb = 0; gb < 10; gb = gb + 1) begin : g_nklo_map
			assign next_k_lo_b[gb] = next_k_lo_vec[2*gb +: 2];
		end
	endgenerate

	wire [1:0] k_lo_b [0:110];
	wire [1:0] k_hi_b [0:19];
	generate
		for (gb = 0; gb < 111; gb = gb + 1) begin : g_klo_map
			assign k_lo_b[gb] = k_lo_vec[2*gb +: 2];
		end
		for (gb = 0; gb < 20; gb = gb + 1) begin : g_khi_map
			assign k_hi_b[gb] = k_hi_vec[2*gb +: 2];
		end
	endgenerate

	/* Stage 1 attribute mux registers (4 groups, free-running to avoid 404-load CE/R) */
	reg [31:0] grp_base [0:3];
	reg [20:0] grp_desc [0:3];
	reg [7:0]  grp_div  [0:3];
	reg [7:0]  grp_vk   [0:3];
	reg [31:0] grp_lim  [0:3];

	/* Stage 2 selected attribute registers */
	reg [31:0] cur_base;
	reg [31:0] cur_base_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] cur_stride_r [0:3];
	reg [3:0]  cur_fmt;
	reg        cur_per_inst;
	reg [7:0]  cur_div;
	reg [7:0]  cur_vk;
	reg [31:0] cur_lim;

	/* Format size registers */
	wire [67:0] vk_inf = atg_fmt_info(cur_vk);
	reg [4:0]  cur_vk_sz_r;
	reg        cur_vk_nz_r;
	reg [4:0]  cur_fmt_sz_r;
	reg [4:0]  cur_size;

	/* Per-instance element & 32-by-8 restoring divider */
	wire [31:0] num_w;
	wire [31:0] el_memo_w;
	wire [31:0] el_div_w;
	wire num_bo_unused, elm_co_unused, eld_co_unused;
	reg [31:0] num_r;
	reg [31:0] el_memo_r;
	reg        m_v;
	reg [31:0] m_num, m_q;
	reg [7:0]  m_div;
	reg        memo_hit_r;
	reg        div_bypass_r;

	am_sub #(.W(32)) u_nsub (.a(v_inst),  .b(s_finst), .bi(1'b0), .d(num_w),     .bo(num_bo_unused));
	am_add #(.W(32)) u_elm  (.a(s_finst), .b(m_q),     .ci(1'b0), .s(el_memo_w), .co(elm_co_unused));

	reg [7:0]  div_rem;
	reg [31:0] div_quo;
	reg [4:0]  div_cnt;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [5:0] div_z_r;
	wire [8:0] div_diff;
	wire       div_borrow;
	wire [4:0] div_cnt_next;
	wire       div_cnt_bo_unused;
	am_sub #(.W(9)) u_div_sub (.a({div_rem, div_quo[31]}), .b({1'b0, cur_div}), .bi(1'b0), .d(div_diff), .bo(div_borrow));
	am_sub #(.W(5)) u_div_cnt (.a(div_cnt), .b(5'd0), .bi(1'b1), .d(div_cnt_next), .bo(div_cnt_bo_unused));
	am_add #(.W(32)) u_eld    (.a(s_finst), .b(div_quo), .ci(1'b0), .s(el_div_w), .co(eld_co_unused));

	/* 6-chunk carry-free equality for m_num == num_r */
	(* keep = "true" *) wire [5:0] m_eq_c;
	assign m_eq_c[0] = (m_num[5:0]   == num_r[5:0]);
	assign m_eq_c[1] = (m_num[11:6]  == num_r[11:6]);
	assign m_eq_c[2] = (m_num[17:12] == num_r[17:12]);
	assign m_eq_c[3] = (m_num[23:18] == num_r[23:18]);
	assign m_eq_c[4] = (m_num[29:24] == num_r[29:24]);
	assign m_eq_c[5] = (m_num[31:30] == num_r[31:30]);
	wire memo_num_eq_w = &m_eq_c;

	/* 8 parallel 8x7 multipliers (LAT=3 -> g_m4 depth <= 7, fo <= 12) + pre-reg bit7/15 + ST_MUL4 6:2 CSA + ST_MUL5 25-bit add */
	reg [31:0] elem;
	wire [14:0] mul_p00, mul_p10, mul_p20, mul_p30;
	wire [14:0] mul_p01, mul_p11, mul_p21, mul_p31;
	reg [31:0] mul_s7_r, mul_s15_r;
	reg [47:0] mul_s_r;
	reg [47:7] mul_c_r;
	reg        c32_r, hi_z_r, hi_f_r;
	reg [31:0] boff;
	reg [31:0] addr;
	reg [31:0] bend32_r;
	reg        boff_hi_nz_r;
	reg        oob_r;

	am_mul #(.AW(8), .BW(7), .SIGNED(0), .LAT(3)) ml00 (.clk(clk), .en(1'b1), .a(elem[7:0]),   .b(cur_stride_r[0][6:0]),  .p(mul_p00));
	am_mul #(.AW(8), .BW(7), .SIGNED(0), .LAT(3)) ml10 (.clk(clk), .en(1'b1), .a(elem[15:8]),  .b(cur_stride_r[1][6:0]),  .p(mul_p10));
	am_mul #(.AW(8), .BW(7), .SIGNED(0), .LAT(3)) ml20 (.clk(clk), .en(1'b1), .a(elem[23:16]), .b(cur_stride_r[2][6:0]),  .p(mul_p20));
	am_mul #(.AW(8), .BW(7), .SIGNED(0), .LAT(3)) ml30 (.clk(clk), .en(1'b1), .a(elem[31:24]), .b(cur_stride_r[3][6:0]),  .p(mul_p30));
	am_mul #(.AW(8), .BW(7), .SIGNED(0), .LAT(3)) ml01 (.clk(clk), .en(1'b1), .a(elem[7:0]),   .b(cur_stride_r[0][14:8]), .p(mul_p01));
	am_mul #(.AW(8), .BW(7), .SIGNED(0), .LAT(3)) ml11 (.clk(clk), .en(1'b1), .a(elem[15:8]),  .b(cur_stride_r[1][14:8]), .p(mul_p11));
	am_mul #(.AW(8), .BW(7), .SIGNED(0), .LAT(3)) ml21 (.clk(clk), .en(1'b1), .a(elem[23:16]), .b(cur_stride_r[2][14:8]), .p(mul_p21));
	am_mul #(.AW(8), .BW(7), .SIGNED(0), .LAT(3)) ml31 (.clk(clk), .en(1'b1), .a(elem[31:24]), .b(cur_stride_r[3][14:8]), .p(mul_p31));

	wire [15:0] p00_e = {1'b0, mul_p00};
	wire [15:0] p10_e = {1'b0, mul_p10};
	wire [15:0] p20_e = {1'b0, mul_p20};
	wire [15:0] p30_e = {1'b0, mul_p30};
	wire [15:0] p01_e = {1'b0, mul_p01};
	wire [15:0] p11_e = {1'b0, mul_p11};
	wire [15:0] p21_e = {1'b0, mul_p21};
	wire [15:0] p31_e = {1'b0, mul_p31};
	wire [40:0] pa0_w = {p31_e, p20_e, p00_e[15:7]};
	wire [40:0] pa1_w = {8'd0,  p30_e, p10_e, 1'b0};
	wire [40:0] pa2_w = {8'd0,  p21_e, p01_e, 1'b0};
	wire [40:0] pa3_w = {16'd0, p11_e, 9'd0};
	wire [40:0] pa4_w = {9'd0,  mul_s7_r};
	wire [40:0] pa5_w = {1'b0,  mul_s15_r, 8'd0};
	wire [40:0] csaA_s = pa0_w ^ pa1_w ^ pa2_w;
	wire [40:0] csaA_c_raw = (pa0_w & pa1_w) | (pa0_w & pa2_w) | (pa1_w & pa2_w);
	wire [40:0] csaA_c = {csaA_c_raw[39:0], 1'b0};
	wire [40:0] csaB_s = pa3_w ^ pa4_w ^ pa5_w;
	wire [40:0] csaB_c_raw = (pa3_w & pa4_w) | (pa3_w & pa5_w) | (pa4_w & pa5_w);
	wire [40:0] csaB_c = {csaB_c_raw[39:0], 1'b0};
	wire [40:0] mul_t_w  = csaA_s ^ csaA_c;
	wire [40:0] mul_u_w  = csaB_s ^ csaB_c;
	wire [40:0] mul_co_w = (csaA_s & csaA_c) | (mul_t_w & csaB_s);
	wire [40:0] mul_ci_w = {mul_co_w[39:0], 1'b0};
	wire [40:0] mul_sp_w = mul_t_w ^ mul_u_w;
	wire [40:0] mul_cv_w = (mul_sp_w & mul_ci_w) | (~mul_sp_w & csaB_c);
	wire [40:0] mul_s42_w = mul_sp_w ^ mul_ci_w;
	wire [40:0] mul_c42_w = {mul_cv_w[39:0], 1'b0};

	wire [24:0] boff_mid_w;
	wire        c32_w;
	am_add #(.W(25)) u_boff_lo (.a(mul_s_r[31:7]),  .b(mul_c_r[31:7]),  .ci(1'b0), .s(boff_mid_w), .co(c32_w));
	/* Carry-free checks for (mul_s_r[47:32] + mul_c_r[47:32]) == 0 and == 16'hFFFF */
	wire [15:0] hi_a = mul_s_r[47:32];
	wire [15:0] hi_b = mul_c_r[47:32];
	wire [15:0] hi_xor = hi_a ^ hi_b;
	wire [15:0] hi_or  = hi_a | hi_b;
	wire [15:0] hi_z_bits = {~(hi_xor[15:1] ^ hi_or[14:0]), ~hi_xor[0]};
	wire        hi_z_w = &hi_z_bits;
	wire        hi_f_w = &hi_xor;

	wire [31:0] ad_s;
	wire [31:0] bend32_s;
	wire        lim_lt_bend;
	wire ad_co, bnd_co_unused;
	am_add #(.W(32)) ad    (.a(cur_base),          .b(boff[31:0]),          .ci(1'b0), .s(ad_s),     .co(ad_co));
	am_add #(.W(32)) u_bnd (.a({1'b0, boff[30:0]}), .b({27'd0, cur_size}),  .ci(1'b0), .s(bend32_s), .co(bnd_co_unused));
`ifdef MUT_ATTR_LIMIT_GE
	localparam LIM_BI = 1'b1;
`else
	localparam LIM_BI = 1'b0;
`endif
	/* 8-chunk parallel comparator for cur_lim[30:0] < bend32_r[30:0] (+1 if LIM_BI) */
	wire [7:0] lim_neq, lim_nlt;
	wire [31:0] lim_a32 = {1'b0, cur_lim[30:0]};
	wire [31:0] lim_b32 = {1'b0, bend32_r[30:0]};
	genvar glc;
	generate
	for (glc = 0; glc < 8; glc = glc + 1) begin : g_lim_cmp
		wire [3:0] la = lim_a32[glc*4 +: 4];
		wire [3:0] lb = lim_b32[glc*4 +: 4];
		wire [3:0] lx = ~(la ^ lb);
		assign lim_neq[glc] = &lx;
		assign lim_nlt[glc] = (!la[3] && lb[3]) ||
		                      (lx[3] && !la[2] && lb[2]) ||
		                      (lx[3] && lx[2] && !la[1] && lb[1]) ||
		                      (lx[3] && lx[2] && lx[1] && !la[0] && lb[0]);
	end
	endgenerate
	wire [3:0] lim_peq, lim_plt;
	assign lim_peq[0] = lim_neq[1] && lim_neq[0];
	assign lim_peq[1] = lim_neq[3] && lim_neq[2];
	assign lim_peq[2] = lim_neq[5] && lim_neq[4];
	assign lim_peq[3] = lim_neq[7] && lim_neq[6];
	assign lim_plt[0] = lim_nlt[1] || (lim_neq[1] && (lim_nlt[0] || (LIM_BI && lim_neq[0])));
	assign lim_plt[1] = lim_nlt[3] || (lim_neq[3] && lim_nlt[2]);
	assign lim_plt[2] = lim_nlt[5] || (lim_neq[5] && lim_nlt[4]);
	assign lim_plt[3] = lim_nlt[7] || (lim_neq[7] && lim_nlt[6]);
	wire lim_qeq_lo = lim_peq[1] && lim_peq[0];
	wire lim_qeq_hi = lim_peq[3] && lim_peq[2];
	wire lim_qlt_lo = lim_plt[1] || (lim_peq[1] && lim_plt[0]);
	wire lim_qlt_hi = lim_plt[3] || (lim_peq[3] && lim_plt[2]);
	assign lim_lt_bend = lim_qlt_hi || (lim_qeq_hi && lim_qlt_lo);
	wire unused_lim_qeq_lo = lim_qeq_lo;

	wire boff_hi_nz_w = boff[31] || !(c32_r ? hi_f_r : hi_z_r);

	/* Line addresses and xline check (replicated across s_tag banks / comparators) */
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [LA_W-1:0] l1_r0;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [LA_W-1:0] l1_r1;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [LA_W-1:0] l1_r2;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [LA_W-1:0] l1_r3;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [LA_W-1:0] l2_r0;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [LA_W-1:0] l2_r1;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [LA_W-1:0] l2_r2;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [LA_W-1:0] l2_r3;
	reg [LINE_SHIFT-1:0] off_r;
	reg xline_r;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [23:0] oob_rr;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [23:0] off_hi_s1;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [11:0] off_lo_s1;
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [71:0] off_hi_vec;
	(* keep = "true", equivalent_register_removal = "no" *) reg [33:0] off_21_vec;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] off_0_b;

	wire [2:0] off_hi_b [0:23];
	wire [1:0] off_21_b [0:16];
	wire [2:0] off_lo_s1_b [0:3];
	generate
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_offlo_map
			assign off_lo_s1_b[gb] = off_lo_s1[3*gb +: 3];
		end
		for (gb = 0; gb < 24; gb = gb + 1) begin : g_offhi_map
			assign off_hi_b[gb] = off_hi_vec[3*gb +: 3];
		end
		for (gb = 0; gb < 17; gb = gb + 1) begin : g_off21_map
			assign off_21_b[gb] = off_21_vec[2*gb +: 2];
		end
	endgenerate

	wire [LA_W-1:0] l2_w;
	wire [LINE_SHIFT:0] osum_w;
	wire l2_co_unused, osum_co_unused;
	reg addr_hi_cy;
	wire [31:0] cur_base_hi_p1;
	wire cb_p1_co_unused;
	am_add #(.W(32)) u_cb_p1 (.a(cur_base_hi), .b(32'd0), .ci(1'b1), .s(cur_base_hi_p1), .co(cb_p1_co_unused));
	wire [63:0] addr_ext = {addr_hi_cy ? cur_base_hi_p1 : cur_base_hi, addr};
	am_add #(.W(LA_W)) nl (.a(addr_ext[ADDR_W-1:LINE_SHIFT]), .b({LA_W{1'b0}}), .ci(1'b1), .s(l2_w), .co(l2_co_unused));
	am_add #(.W(LINE_SHIFT + 1)) os (.a({1'b0, addr[LINE_SHIFT-1:0]}), .b({{(LINE_SHIFT-4){1'b0}}, cur_size}),
		.ci(1'b0), .s(osum_w), .co(osum_co_unused));
	wire xline_w = osum_w[LINE_SHIFT] && (osum_w[LINE_SHIFT-1:0] != {LINE_SHIFT{1'b0}});

	/*
	 * Multi-stream line buffer (Phase 032):
	 * 4 streams (s = k_r[1:0]), 8 entries per stream (32 entries total).
	 * Data stored in 32 slices of 8-bit x 32-entry Distributed RAMs with
	 * dedicated per-slice registered addresses and outputs (Rule 4 & Rule 2).
	 */
	reg [LA_W-1:0] s_tag [0:31];
	reg [31:0]     s_val;
	reg [31:0]     s_pnd;
	reg [2:0]      s_rr [0:3];

	/* Stream-local latched tags & valid/pending masks */
	reg [LA_W-1:0] cur_stag [0:7];
	reg [7:0]      s_val_8_r;
	reg [7:0]      s_pnd_8_r;
	reg [2:0]      rr0_r;

	/* Buffered s_stream copies for cur_stag[0..7] 4:1 muxes */
	wire [1:0] s_str_stag_b [0:15];
	generate
		for (gb = 0; gb < 16; gb = gb + 1) begin : g_str_stag_buf
			assign s_str_stag_b[gb] = k_lo_b[92 + gb];
		end
	endgenerate

	/* Tag match results (latched in ST_TAG) */
	localparam integer STAG_CHUNKS = (LA_W + 2) / 3;
	localparam integer STAG_CMP_W = STAG_CHUNKS * 3;
	wire [7:0] tag_m1_8_w, tag_m2_8_w;
	generate
		for (gb = 0; gb < 8; gb = gb + 1) begin : g_stag_cmp
			wire [LA_W-1:0] ref_l1 = (gb < 4) ? l1_r0 : l1_r1;
			wire [LA_W-1:0] ref_l2 = (gb < 4) ? l2_r0 : l2_r1;
			wire [63:0] cur_stag_pad = {{(64-LA_W){1'b0}}, cur_stag[gb]};
			wire [63:0] ref_l1_pad = {{(64-LA_W){1'b0}}, ref_l1};
			wire [63:0] ref_l2_pad = {{(64-LA_W){1'b0}}, ref_l2};
			wire [STAG_CMP_W-1:0] cur_stag_ext = cur_stag_pad[STAG_CMP_W-1:0];
			wire [STAG_CMP_W-1:0] ref_l1_ext = ref_l1_pad[STAG_CMP_W-1:0];
			wire [STAG_CMP_W-1:0] ref_l2_ext = ref_l2_pad[STAG_CMP_W-1:0];
			(* keep = "true" *) wire [STAG_CHUNKS-1:0] c1_p;
			(* keep = "true" *) wire [STAG_CHUNKS-1:0] c2_p;
			genvar gp;
			for (gp = 0; gp < STAG_CHUNKS; gp = gp + 1) begin : g_p
				assign c1_p[gp] = (cur_stag_ext[3*gp +: 3] == ref_l1_ext[3*gp +: 3]);
				assign c2_p[gp] = (cur_stag_ext[3*gp +: 3] == ref_l2_ext[3*gp +: 3]);
			end
			(* keep = "true" *) wire m1_lo = &c1_p[STAG_CHUNKS/2-1:0];
			(* keep = "true" *) wire m1_hi = &c1_p[STAG_CHUNKS-1:STAG_CHUNKS/2];
			(* keep = "true" *) wire m2_lo = &c2_p[STAG_CHUNKS/2-1:0];
			(* keep = "true" *) wire m2_hi = &c2_p[STAG_CHUNKS-1:STAG_CHUNKS/2];
			assign tag_m1_8_w[gb] = m1_lo && m1_hi;
			assign tag_m2_8_w[gb] = m2_lo && m2_hi;
		end
	endgenerate

	reg [7:0] hit1_mask_r, pnd1_mask_r, hit2_mask_r, pnd2_mask_r, free_mask_r;


	function [7:0] dec8;
		input [2:0] idx;
		case (idx)
		3'd0: dec8 = 8'b00000001;
		3'd1: dec8 = 8'b00000010;
		3'd2: dec8 = 8'b00000100;
		3'd3: dec8 = 8'b00001000;
		3'd4: dec8 = 8'b00010000;
		3'd5: dec8 = 8'b00100000;
		3'd6: dec8 = 8'b01000000;
		3'd7: dec8 = 8'b10000000;
		default: dec8 = 8'b00000000;
		endcase
	endfunction

	function [2:0] prio8;
		input [7:0] m;
		casez (m)
		8'b???????1: prio8 = 3'd0;
		8'b??????10: prio8 = 3'd1;
		8'b?????100: prio8 = 3'd2;
		8'b????1000: prio8 = 3'd3;
		8'b???10000: prio8 = 3'd4;
		8'b??100000: prio8 = 3'd5;
		8'b?1000000: prio8 = 3'd6;
		8'b10000000: prio8 = 3'd7;
		default: prio8 = 3'd0;
		endcase
	endfunction

	function [2:0] prio8_hi;
		input [7:0] m;
		casez (m)
		8'b1???????: prio8_hi = 3'd7;
		8'b01??????: prio8_hi = 3'd6;
		8'b001?????: prio8_hi = 3'd5;
		8'b0001????: prio8_hi = 3'd4;
		8'b00001???: prio8_hi = 3'd3;
		8'b000001??: prio8_hi = 3'd2;
		8'b0000001?: prio8_hi = 3'd1;
		8'b00000001: prio8_hi = 3'd0;
		default: prio8_hi = 3'd0;
		endcase
	endfunction

	/*
	 * Plan stage 1 -> stage 2 registers:
	 * Note: free_mask_r = ~(s_val_8_r | s_pnd_8_r) is strictly disjoint from
	 * hp1_w and hp2_w (which are subsets of s_val_8_r | s_pnd_8_r).
	 * Therefore free_mask_r never collides with m1_idx_w or m2_idx_w!
	 * In ST_PLAN1 we precompute the lowest free slot (f1_idx_w = prio8(free_mask_r), 2 LUTs)
	 * and highest free slot (f2_idx_w = prio8_hi(free_mask_r), 2 LUTs).
	 * Free mask has >= 2 free slots iff f1_idx_r != f2_idx_r!
	 */
	(* keep = "true" *) wire [7:0] hp1_w = hit1_mask_r | pnd1_mask_r;
	(* keep = "true" *) wire [7:0] hp2_w = hit2_mask_r | pnd2_mask_r;
	wire       match1_w = |hp1_w;
	wire [2:0] m1_idx_w = prio8(hp1_w);
	wire       match2_w = |hp2_w;
	wire [2:0] m2_idx_w = prio8(hp2_w);

	wire [2:0] f1_idx_w = prio8(free_mask_r);
	wire       f1_v_w   = |free_mask_r;
	wire [2:0] f2_idx_w = prio8_hi(free_mask_r);

	reg        h1_hit_r, p1_pnd_r, h2_hit_r, p2_pnd_r;
	reg        match1_r, match2_r;
	reg [2:0]  m1_idx_r, m2_idx_r;
	reg        f1_v_r;
	reg [2:0]  f1_idx_r, f2_idx_r;

	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] rr0_vec;
	wire [2:0] rr0_b [0:3];
	generate
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_rr0_map
			assign rr0_b[gb] = rr0_vec[3*gb +: 3];
		end
	endgenerate

	wire       f2_v_r = (f1_idx_r != f2_idx_r);
	wire [2:0] rr1_w = {rr0_b[0][2] ^ (&rr0_b[0][1:0]), rr0_b[0][1] ^ rr0_b[0][0], ~rr0_b[0][0]};
	(* keep = "true" *) wire vic1_avoid = match2_r && (rr0_b[1] == m2_idx_r);
	wire [2:0] vic1_w = vic1_avoid ? rr1_w : rr0_b[1];

	(* keep = "true" *) wire [2:0] avoid2_idx = match1_r ? m1_idx_r : f1_idx_r;
	(* keep = "true" *) wire vic2_use_rr1 = (!match1_r && !f1_v_r) || (rr0_b[2] == avoid2_idx);
	wire [2:0] vic2_w = vic2_use_rr1 ? rr1_w : rr0_b[2];

	(* keep = "true" *) wire [2:0] sel1_calc = match1_r ? m1_idx_r : (f1_v_r ? f1_idx_r : vic1_w);
	(* keep = "true" *) wire [2:0] sel2_calc = match2_r ? m2_idx_r :
		((match1_r && f1_v_r)  ? f1_idx_r :
		((!match1_r && f2_v_r) ? f2_idx_r : vic2_w));

	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] sel1_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] sel2_r [0:7];
	wire [2:0] sel1 = sel1_r[0];
	wire [2:0] sel2 = sel2_r[0];
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [31:0] miss1_r;
	wire miss1 = miss1_r[0];
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [7:0]  miss2_r;
	wire miss2 = miss2_r[0];

	/* AMB Request / Response */
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [7:0] rq_pend_r;
	wire           rq_pend = rq_pend_r[0];
	reg [7:0]      rq_tag;
	reg [LA_W-1:0] rq_line;
	(* keep = "true" *) reg rq_pend_ext;
	assign req_valid = rq_pend_ext;
	assign req_write = 1'b0;
	assign req_line  = rq_line;
	assign req_be    = {LINE_BYTES{1'b0}};
	assign req_wdata = {LB{1'b0}};
	assign req_tag   = rq_tag;

	/* 1-cycle pipelined AMB response registers so rsp_error/rsp_tag/rsp_valid/rsp_write port_fo <= 16 */
	(* keep = "true", equivalent_register_removal = "no" *) reg [NB4:0]    rd_rsp_s1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]      rsp_idx_s1 [0:NB4];
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPG-1:0]  rsp_err_s1;
	reg [LB-1:0] rsp_rdata_s1;

	reg        rsp_done_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0]  rsp_done_r_b;
	reg [4:0]  rsp_done_idx_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  rsp_didx_r [0:7];

	always @(posedge clk) begin
		rsp_rdata_s1 <= rsp_rdata;
		rsp_err_s1   <= {NPG{rsp_error}};
		for (i = 0; i <= NB4; i = i + 1)
			rsp_idx_s1[i] <= rsp_tag[4:0];
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync)
			rd_rsp_s1 <= {(NB4+1){1'b0}};
		else
			rd_rsp_s1 <= {(NB4+1){rsp_valid && !rsp_write}};
	end

	/*
	 * LINE_BYTES slices of 8-bit x 32-entry Distributed RAM for s_dat[0:31].
	 * Grouped into NB4 banks of 4 slices (p2_ce_b[gb] per slice, <= 10 FFs/gate).
	 */
	wire [LB-1:0] pair_lo;
	wire [LB-1:0] pair_hi;
	wire [NPG-1:0] rsp_err_b;
	wire [LINE_BYTES-1:0] p2_ce_b;
	wire [2:0] sel1_bank_b [0:NB4-1];
	wire [2:0] sel2_bank_b [0:NB4-1];
	wire [1:0] sstr_bank_b [0:NB4-1];

	generate
		for (gb = 0; gb < NPG; gb = gb + 1) begin : g_rsperr_buf
			assign rsp_err_b[gb] = rsp_err_s1[gb];
		end
		for (gb = 0; gb < NB4; gb = gb + 1) begin : g_ram_bank_buf
			assign sel1_bank_b[gb] = sel1_r[gb & 7];
			assign sel2_bank_b[gb] = sel2_r[gb & 7];
			assign sstr_bank_b[gb] = k_lo_b[68 + (gb & 7)];
		end
		for (gb = 0; gb < LINE_BYTES; gb = gb + 1) begin : g_sdat_slice
			localparam integer BK8 = gb / 4;
			localparam integer PG  = gb / 2;
			assign p2_ce_b[gb] = st_is_rd_r[4 + gb];
			(* ram_style = "distributed" *) reg [7:0] mem1 [0:31];
			(* ram_style = "distributed" *) reg [7:0] mem2 [0:31];
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg       we1_r;
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg       we2_r;
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [4:0] waddr1_r;
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [4:0] waddr2_r;
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [7:0] wdata_r;
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [4:0] raddr1_r;
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [4:0] raddr2_r;
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [7:0] dout1_r;
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) reg [7:0] dout2_r;

			always @(posedge clk) begin
				wdata_r <= rsp_err_b[PG] ? 8'd0 : rsp_rdata_s1[8*gb +: 8];
			end

			always @(posedge clk or posedge rst_sync) begin
				if (rst_sync) begin
					we1_r    <= 1'b0;
					we2_r    <= 1'b0;
					waddr1_r <= 5'd0;
					waddr2_r <= 5'd0;
					raddr1_r <= 5'd0;
					raddr2_r <= 5'd0;
				end else begin
					we1_r    <= rd_rsp_s1[BK8];
					we2_r    <= rd_rsp_s1[BK8];
					waddr1_r <= rsp_idx_s1[BK8];
					waddr2_r <= rsp_idx_s1[BK8];
					if (p2_ce_b[gb]) begin
						raddr1_r <= {sstr_bank_b[BK8], sel1_bank_b[BK8]};
						raddr2_r <= {sstr_bank_b[BK8], sel2_bank_b[BK8]};
					end
				end
			end

			always @(posedge clk) begin
				if (we1_r)
					mem1[waddr1_r] <= wdata_r;
				if (we2_r)
					mem2[waddr2_r] <= wdata_r;
				dout1_r <= mem1[raddr1_r];
				dout2_r <= mem2[raddr2_r];
			end

			assign pair_lo[8*gb +: 8] = dout1_r;
			assign pair_hi[8*gb +: 8] = dout2_r;
		end
	endgenerate

	wire [2*LB-1:0] pair_full = {pair_hi, pair_lo};
	wire [1023:0]   pair_full_1024;
	generate
		if (LINE_BYTES == 32) begin : g_pfull_32
			assign pair_full_1024 = {{512{1'b0}}, pair_full};
		end else begin : g_pfull_64
			assign pair_full_1024 = pair_full;
		end
	endgenerate

	/* 3-stage pipelined byte aligner (1 LUT level per stage, fanout <= 16) */
	reg [191:0] sh1_r;
	reg [135:0] sh2_r;
	reg [127:0] af_raw_r;
	reg         af_valid_r;
	reg [3:0]   af_attr_r;
	reg [4:0]   af_lane_r;
	reg         af_oob_r;
	reg         af_last_r;

	assign vb_ready = st_is_idle_rdy;
	assign af_valid = af_valid_r;
	assign af_attr  = af_attr_r;
	assign af_lane  = af_lane_r;
	assign af_raw   = af_raw_r;
	assign af_oob   = af_oob_r;
	assign af_last  = af_last_r;
	assign busy     = !st_is_idle;

	/* Independent CEs and selects driven by distinct replicated FF bits (fanout <= 16) */
	wire [12:0] ce_vin_b;
	wire [1:0]  ce_num_b, ce_elm_b, ce_remn_b;
	wire [5:0]  ce_attr2_b;
	wire [3:0]  ce_cbase_b, ce_clim_b;
	wire [3:0]  ce_divq_b, sel_divq_b;
	wire [3:0]  ce_elem_b, sel_el0_b, sel_el1_b;
	wire [7:0]  sel_divadd_b;
	wire [6:0]  ce_mul4_b;
	wire [3:0]  ce_mul5_b;
	wire [3:0]  ce_addr_b, ce_bnd_b;
	wire [1:0]  ce_l1_0_b, ce_l1_1_b, ce_l1_2_b, ce_l1_3_b;
	wire [1:0]  ce_l2_0_b, ce_l2_1_b, ce_l2_2_b, ce_l2_3_b;
	wire [19:0] ce_oob_b;
	wire [4:0]  ce_tmask_b;
	wire [3:0]  ce_mnum_b, ce_mq_b;
	wire [7:0]  ce_plan1_b;
	wire [23:0] ce_sh1_b;
	wire [16:0] ce_sh2_b;
	wire [15:0] ce_afraw_b, sel_af_zero_b;
	wire [9:0]  emit_take_b;

	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] div_bypass_vec, memo_hit_vec;
	wire elem_in_elem = st_is_elem && (div_bypass_vec[0] || memo_hit_vec[0]);

	wire vb_v0 = vb_valid && !st_we_s1[12];
	wire vb_v1 = vb_valid && !st_we_s1[5];
	generate
		for (gb = 0; gb < 9; gb = gb + 1) begin : g_vin_buf_lo
			assign ce_vin_b[gb] = st_is_idle_r[gb] && vb_v0;
		end
		for (gb = 9; gb < 13; gb = gb + 1) begin : g_vin_buf_hi
			assign ce_vin_b[gb] = st_is_idle_r[gb] && vb_v1;
		end
		for (gb = 0; gb < 2; gb = gb + 1) begin : g_ce2_buf
			assign ce_num_b[gb]  = st_is_attr1_r[gb];
			assign ce_elm_b[gb]  = st_is_attr1_r[2 + gb];
			assign ce_remn_b[gb] = st_is_attr1_r[4 + gb];
			assign ce_l1_0_b[gb] = st_is_oob_r[gb];
			assign ce_l1_1_b[gb] = st_is_oob_r[2 + gb];
			assign ce_l2_0_b[gb] = st_is_oob_r[4 + gb];
			assign ce_l2_1_b[gb] = st_is_oob_r[6 + gb];
			assign ce_l1_2_b[gb] = st_is_oob_r[28 + gb];
			assign ce_l1_3_b[gb] = st_is_oob_r[30 + gb];
			assign ce_l2_2_b[gb] = st_is_oob_r[32 + gb];
			assign ce_l2_3_b[gb] = st_is_oob_r[34 + gb];
		end
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_ce4_buf
			wire el_bypass = div_bypass_vec[4 + gb] || memo_hit_vec[4 + gb];
			wire el_go     = st_is_elem_r[gb] && el_bypass;
			assign ce_cbase_b[gb]   = st_is_attr2_r[gb];
			assign ce_clim_b[gb]    = st_is_attr2_r[4 + gb];
			assign ce_attr2_b[gb]   = st_is_attr2_r[8 + gb];
			assign ce_divq_b[gb]    = (st_is_elem_r[gb] && !el_bypass) || st_is_div_r[gb];
			assign sel_divq_b[gb]   = st_is_div_r[4 + gb];
			assign ce_elem_b[gb]    = el_go || st_is_div_add_r[gb];
			assign sel_el0_b[gb]    = st_is_div_add_r[20 + gb] || (cur_per_inst && (cur_div != 8'd1));
			assign sel_el1_b[gb]    = st_is_div_add_r[24 + gb] || (cur_per_inst && (cur_div != 8'd0));
			assign sel_divadd_b[gb]     = st_is_div_add_r[4 + gb];
			assign sel_divadd_b[4 + gb] = st_is_div_add_r[16 + gb];
			assign ce_mnum_b[gb]    = st_is_div_add_r[8 + gb];
			assign ce_mq_b[gb]      = st_is_div_add_r[12 + gb];
			assign ce_mul5_b[gb]    = st_is_mul5_r[gb];
			assign ce_addr_b[gb]    = st_is_addr_r[gb];
			assign ce_bnd_b[gb]     = st_is_addr_r[4 + gb];
		end
		assign ce_attr2_b[4] = st_is_attr2_r[14];
		assign ce_attr2_b[5] = st_is_attr2_r[15];
		for (gb = 0; gb < 7; gb = gb + 1) begin : g_mul4_buf
			assign ce_mul4_b[gb] = st_is_mul4_r[gb];
		end
		for (gb = 0; gb < 5; gb = gb + 1) begin : g_tmask_buf
			assign ce_tmask_b[gb] = st_is_tag_r[16 + gb] && !oob_rr[3 + gb];
		end
		for (gb = 0; gb < 20; gb = gb + 1) begin : g_oob_buf
			assign ce_oob_b[gb] = st_is_oob_r[8 + gb];
		end
		for (gb = 0; gb < 8; gb = gb + 1) begin : g_pl1_buf
			assign ce_plan1_b[gb] = st_is_plan1_r[gb];
		end
		for (gb = 0; gb < 24; gb = gb + 1) begin : g_sh1_buf
			assign ce_sh1_b[gb] = st_is_sh1_r[gb];
		end
		for (gb = 0; gb < 17; gb = gb + 1) begin : g_sh2_buf
			assign ce_sh2_b[gb] = st_is_sh2_r[gb & 15];
		end
		for (gb = 0; gb < 16; gb = gb + 1) begin : g_af_buf
			assign ce_afraw_b[gb]    = st_is_none_r[gb >> 1] || (st_is_tag_r[gb] && oob_rr[gb]) || st_is_sh3_r[gb];
			assign sel_af_zero_b[gb] = !st_is_sh3_r[gb];
		end
		for (gb = 0; gb < 10; gb = gb + 1) begin : g_emt_buf
			assign emit_take_b[gb] = st_is_emit_r[gb] && af_ready;
		end
	endgenerate

	/*
	 * Buffered/replicated signals for s_tag[0..31], s_val[31:0], s_pnd[31:0] updates
	 * so every net (miss_idx, miss1, rq_line, s_tag CE, s_val/s_pnd R/CE) has fanout <= 16.
	 */
	wire [3:0] s1_m, s2_m;
	generate
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_sval_stream_mux
			assign s1_m[gb] = s_val[{gb[1:0], sel1_r[4 + gb]}];
			assign s2_m[gb] = s_val[{gb[1:0], sel2_r[4 + gb]}];
		end
	endgenerate
	wire e_sel1_hit = s1_m[k_lo_b[76]];
	wire e_sel2_hit = s2_m[k_lo_b[77]];

	(* keep = "true" *) wire [4:0] miss_idx = {k_lo_b[78], miss1_r[4] ? sel1_r[0] : sel2_r[0]};
	(* keep = "true" *) wire req_issue_a = st_is_req_r[0] && !rq_pend_r[0] && (miss1_r[1] || miss2_r[0]);
	(* keep = "true" *) wire req_issue_b = st_is_req_r[1] && !rq_pend_r[1] && (miss1_r[2] || miss2_r[1]);
	(* keep = "true" *) wire req_issue_c = st_is_req_r[2] && !rq_pend_r[1] && (miss1_r[3] || miss2_r[2]);
	(* keep = "true" *) wire req_issue_d = st_is_req_r[3] && !rq_pend_r[1] && (miss1_r[4] || miss2_r[3]);
	wire [LA_W-1:0] miss_line_w0 = {
		miss1_r[16] ? l1_r0[LA_W-1:20] : l2_r0[LA_W-1:20],
		miss1_r[17] ? l1_r0[19:14]     : l2_r0[19:14],
		miss1_r[18] ? l1_r0[13:7]      : l2_r0[13:7],
		miss1_r[19] ? l1_r0[6:0]       : l2_r0[6:0]
	};
	wire [LA_W-1:0] miss_line_w1 = {
		miss1_r[20] ? l1_r1[LA_W-1:20] : l2_r1[LA_W-1:20],
		miss1_r[21] ? l1_r1[19:14]     : l2_r1[19:14],
		miss1_r[22] ? l1_r1[13:7]      : l2_r1[13:7],
		miss1_r[23] ? l1_r1[6:0]       : l2_r1[6:0]
	};
	wire [LA_W-1:0] miss_line_w2 = {
		miss1_r[24] ? l1_r2[LA_W-1:20] : l2_r2[LA_W-1:20],
		miss1_r[25] ? l1_r2[19:14]     : l2_r2[19:14],
		miss1_r[26] ? l1_r2[13:7]      : l2_r2[13:7],
		miss1_r[27] ? l1_r2[6:0]       : l2_r2[6:0]
	};
	wire [LA_W-1:0] miss_line_w3 = {
		miss1_r[28] ? l1_r3[LA_W-1:20] : l2_r3[LA_W-1:20],
		miss1_r[29] ? l1_r3[19:14]     : l2_r3[19:14],
		miss1_r[30] ? l1_r3[13:7]      : l2_r3[13:7],
		miss1_r[31] ? l1_r3[6:0]       : l2_r3[6:0]
	};
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] clr_cache_warp_r;
	wire [7:0]      clr_cache_b = clr_cache_warp_r;
	(* keep = "true" *) wire [31:0] req_hit_dec;
	(* keep = "true" *) wire [31:0] rsp_hit_dec;
	wire [31:0]     we_stag_lo, we_stag_hi;

	(* keep = "true" *) wire [1:0] ce_rqline_b = {req_issue_b, req_issue_a};
	(* keep = "true" *) wire       ce_rqtag_b  = req_issue_c;
	(* keep = "true" *) wire       ce_rqpend_b = req_issue_d;

	wire [4:0] miss_idx_req [0:3];
	wire [4:0] miss_idx_wlo [0:3];
	wire [4:0] miss_idx_whi [0:3];
	assign miss_idx_req[0] = {k_lo_b[80], miss1_r[10] ? sel1_r[0] : sel2_r[0]};
	assign miss_idx_req[1] = {k_lo_b[81], miss1_r[11] ? sel1_r[1] : sel2_r[1]};
	assign miss_idx_req[2] = {k_lo_b[82], miss1_r[12] ? sel1_r[2] : sel2_r[2]};
	assign miss_idx_req[3] = {k_lo_b[83], miss1_r[5]  ? sel1_r[3] : sel2_r[3]};
	assign miss_idx_wlo[0] = {k_lo_b[84], miss1_r[13] ? sel1_r[0] : sel2_r[0]};
	assign miss_idx_wlo[1] = {k_lo_b[88], miss1_r[14] ? sel1_r[1] : sel2_r[1]};
	assign miss_idx_wlo[2] = {k_lo_b[108], miss1_r[13] ? sel1_r[2] : sel2_r[2]};
	assign miss_idx_wlo[3] = {k_lo_b[109], miss1_r[14] ? sel1_r[3] : sel2_r[3]};
	assign miss_idx_whi[0] = {k_lo_b[85], miss1_r[15] ? sel1_r[2] : sel2_r[2]};
	assign miss_idx_whi[1] = {k_lo_b[89], miss1_r[9]  ? sel1_r[3] : sel2_r[3]};
	assign miss_idx_whi[2] = {k_lo_b[110], miss1_r[15] ? sel1_r[0] : sel2_r[0]};
	assign miss_idx_whi[3] = {k_lo_b[91], miss1_r[9]  ? sel1_r[1] : sel2_r[1]};

	(* keep = "true" *) wire [3:0] req_hit_g;
	(* keep = "true" *) wire [3:0] we_lo_g, we_hi_g;
	generate
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_req_hit_grp
			assign req_hit_g[gb] = st_is_req_r[4 + gb] && !rq_pend_r[2 + gb] && (miss1_r[12 + gb] || miss2_r[4 + gb]);
			assign we_lo_g[gb]   = st_is_req_r[8 + gb] && !rq_pend_r[2 + gb] && (miss1_r[12 + gb] || miss2_r[4 + gb]);
			assign we_hi_g[gb]   = st_is_req_r[12 + gb] && !rq_pend_r[2 + gb] && (miss1_r[12 + gb] || miss2_r[4 + gb]);
		end

		for (gb = 0; gb < 32; gb = gb + 1) begin : g_stag_we
			localparam integer OCT = gb / 4;
			localparam integer QRP = gb / 8;
			wire rsp_hit_s = rsp_done_r_b[OCT];
			assign req_hit_dec[gb] = req_hit_g[QRP] && (miss_idx_req[QRP] == gb[4:0]);
			assign rsp_hit_dec[gb] = rsp_hit_s && (rsp_didx_r[OCT] == gb[4:0]);
			assign we_stag_lo[gb]  = we_lo_g[QRP] && (miss_idx_wlo[QRP] == gb[4:0]);
			assign we_stag_hi[gb]  = we_hi_g[QRP] && (miss_idx_whi[QRP] == gb[4:0]);
		end
	endgenerate

	/* 2 split OR reductions for en != 0 (fanout <= 16) */
	(* keep = "true" *) wire [2:0] en_nz_c0, en_nz_c1;
	assign en_nz_c0[0] = |en[5:0];
	assign en_nz_c0[1] = |en[11:6];
	assign en_nz_c0[2] = |en[15:12];
	assign en_nz_c1[0] = |en[7:0];
	assign en_nz_c1[1] = |en[15:8];
	assign en_nz_c1[2] = 1'b0;
	(* keep = "true" *) wire en_nz_0 = |en_nz_c0;
	(* keep = "true" *) wire en_nz_1 = |en_nz_c1;
	(* keep = "true" *) wire idle_go_0    = st_is_idle_r[13] && vb_v1 && (en_nz_0 || vb_last);
	(* keep = "true" *) wire idle_go_1    = st_is_idle_r[14] && vb_v1 && (en_nz_1 || vb_last);
	(* keep = "true" *) wire idle_attr_go = st_is_idle_r[15] && vb_v1 && en_nz_0;
	(* keep = "true" *) wire idle_none_go = st_is_idle_r[16] && vb_v1 && !en_nz_1 && vb_last;

	wire [3:0] k_init_w = prio16(en);
	wire [3:0] k_next_w = prio16(rem_next_r);

	/* 2-chunk 4-bit equality for m_div == grp_div[k_hi_b[11]] in ST_ATTR2 */
	wire [7:0] next_cur_div  = grp_div[k_hi_b[11]];
	wire       next_per_inst = grp_desc[k_hi_b[11]][20];
	(* keep = "true" *) wire m_div_eq_lo = (m_div[3:0] == next_cur_div[3:0]);
	(* keep = "true" *) wire m_div_eq_hi = (m_div[7:4] == next_cur_div[7:4]);
	wire memo_hit_next = m_v && memo_num_eq_w && m_div_eq_lo && m_div_eq_hi;
	wire div_bypass_next = !next_per_inst || (next_cur_div == 8'd0) || (next_cur_div == 8'd1);

	wire [15:0] k_dec_w = dec16(k_r);
	integer si, sei, ri;

	/* Free-running pipeline registers for Stage 1 attribute mux and stream-local tags */
	always @(posedge clk) begin
		for (si = 0; si < 4; si = si + 1) begin
			grp_base[si][7:0]   <= a_base[{si[1:0], k_lo_b[4*si + 0]}][7:0];
			grp_base[si][15:8]  <= a_base[{si[1:0], k_lo_b[4*si + 1]}][15:8];
			grp_base[si][23:16] <= a_base[{si[1:0], k_lo_b[4*si + 2]}][23:16];
			grp_base[si][31:24] <= a_base[{si[1:0], k_lo_b[4*si + 3]}][31:24];
			grp_desc[si][7:0]   <= a_desc[{si[1:0], k_lo_b[16 + 3*si + 0]}][7:0];
			grp_desc[si][15:8]  <= a_desc[{si[1:0], k_lo_b[16 + 3*si + 1]}][15:8];
			grp_desc[si][20:16] <= a_desc[{si[1:0], k_lo_b[16 + 3*si + 2]}][20:16];
			grp_div[si]         <= a_div[{si[1:0],  k_lo_b[28 + si]}];
			grp_vk[si]          <= a_vk[{si[1:0],   k_lo_b[32 + si]}];
			grp_lim[si][7:0]    <= a_lim[{si[1:0],  k_lo_b[36 + 4*si + 0]}][7:0];
			grp_lim[si][15:8]   <= a_lim[{si[1:0],  k_lo_b[36 + 4*si + 1]}][15:8];
			grp_lim[si][23:16]  <= a_lim[{si[1:0],  k_lo_b[36 + 4*si + 2]}][23:16];
			grp_lim[si][31:24]  <= a_lim[{si[1:0],  k_lo_b[36 + 4*si + 3]}][31:24];
		end
		for (ri = 0; ri < 8; ri = ri + 1) begin
			cur_stag[ri][13:0]      <= s_tag[{s_str_stag_b[2*ri + 0], ri[2:0]}][13:0];
			cur_stag[ri][LA_W-1:14] <= s_tag[{s_str_stag_b[2*ri + 1], ri[2:0]}][LA_W-1:14];
		end
	end

	/* s_tag[0:31] cache tag array (Rule 1 memory) */
	always @(posedge clk) begin
		for (sei = 0; sei < 8; sei = sei + 1) begin
			if (we_stag_lo[sei])      s_tag[sei][13:0]           <= miss_line_w0[13:0];
			if (we_stag_hi[sei])      s_tag[sei][LA_W-1:14]      <= miss_line_w0[LA_W-1:14];
			if (we_stag_lo[8 + sei])  s_tag[8 + sei][13:0]       <= miss_line_w1[13:0];
			if (we_stag_hi[8 + sei])  s_tag[8 + sei][LA_W-1:14]  <= miss_line_w1[LA_W-1:14];
			if (we_stag_lo[16 + sei]) s_tag[16 + sei][13:0]      <= miss_line_w2[13:0];
			if (we_stag_hi[16 + sei]) s_tag[16 + sei][LA_W-1:14] <= miss_line_w2[LA_W-1:14];
			if (we_stag_lo[24 + sei]) s_tag[24 + sei][13:0]      <= miss_line_w3[13:0];
			if (we_stag_hi[24 + sei]) s_tag[24 + sei][LA_W-1:14] <= miss_line_w3[LA_W-1:14];
		end
	end

	/* s_val[31:0], s_pnd[31:0] updates with fanout <= 16 (4-entry groups per clr_cache_b bit) */
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			s_val <= 32'd0;
			s_pnd <= 32'd0;
		end else begin
			for (sei = 0; sei < 32; sei = sei + 1) begin : blk_svp
				if (clr_cache_b[sei / 8])
					s_val[sei] <= 1'b0;
				else if (req_hit_dec[sei])
					s_val[sei] <= 1'b0;
				else if (rsp_hit_dec[sei])
					s_val[sei] <= 1'b1;

				if (clr_cache_b[4 + (sei / 8)])
					s_pnd[sei] <= 1'b0;
				else if (req_hit_dec[sei])
					s_pnd[sei] <= 1'b1;
				else if (rsp_hit_dec[sei])
					s_pnd[sei] <= 1'b0;
			end
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			st_is_idle_r    <= 18'h3FFFF;
			st_is_idle_rdy  <= 1'b1;
			st_is_attr1_r   <= 16'd0;
			st_is_attr2_r   <= 27'd0;
			st_is_elem_r    <= 15'd0;
			st_is_div_r     <= 20'd0;
			st_is_div_add_r <= 32'd0;
			st_is_mul1      <= 1'b0;
			st_is_mul2      <= 1'b0;
			st_is_mul3_r    <= 6'd0;
			st_is_mul4_r    <= 8'd0;
			st_is_mul5_r    <= 4'd0;
			st_is_addr_r    <= 16'd0;
			st_is_oob_r     <= 40'd0;
			st_is_tag_r     <= 40'd0;
			st_is_plan1_r   <= 8'd0;
			st_is_plan2_r   <= 16'd0;
			st_is_req_r     <= 20'd0;
			st_is_data_r    <= 8'd0;
			st_is_rd_r      <= {RD_W{1'b0}};
			st_is_rd2_r     <= 4'd0;
			st_is_sh1_r     <= 28'd0;
			st_is_sh2_r     <= 20'd0;
			st_is_sh3_r     <= 24'd0;
			st_is_emit_r    <= 10'd0;
			st_is_post_emit_r <= 32'd0;
			st_is_none_r    <= 12'd0;
			clr_cache_warp_r <= 8'd0;
			v_idx <= 32'd0;
			v_inst <= 32'd0;
			v_lane <= 5'd0;
			v_last <= 1'b0;
			rem <= 16'd0;
			rem_next_r <= 16'd0;
			rem_next_z_vec <= 6'd0;
			k_r          <= 4'd0;
			k_lo_vec     <= 222'd0;
			k_hi_vec     <= 40'd0;
			k_hi_src0    <= 2'd0;
			k_hi_src1    <= 2'd0;
			k_hi_src2    <= 2'd0;
			for (si = 0; si < 4; si = si + 1) begin
				k_lo_src[si]     <= 2'd0;
				cur_stride_r[si] <= 16'd0;
				s_rr[si]         <= 3'd0;
			end
			next_k_r      <= 4'd0;
			next_k_lo_vec <= 20'd0;
			cur_base <= 32'd0;
			cur_base_hi <= 32'd0;
			cur_fmt <= 4'd0;
			cur_per_inst <= 1'b0;
			cur_div <= 8'd0;
			cur_vk <= 8'd0;
			cur_lim <= 32'd0;
			cur_vk_sz_r <= 5'd4;
			cur_vk_nz_r <= 1'b0;
			cur_fmt_sz_r <= 5'd4;
			cur_size <= 5'd4;
			num_r <= 32'd0;
			el_memo_r <= 32'd0;
			m_v <= 1'b0;
			m_num <= 32'd0;
			m_q <= 32'd0;
			m_div <= 8'd0;
			memo_hit_vec <= 8'd0;
			div_bypass_vec <= 8'd0;
			div_rem <= 8'd0;
			div_quo <= 32'd0;
			div_cnt <= 5'd0;
			div_z_r <= 6'd0;
			elem <= 32'd0;
			mul_s7_r <= 32'd0;
			mul_s15_r <= 32'd0;
			mul_s_r <= 48'd0;
			mul_c_r <= 41'd0;
			c32_r <= 1'b0;
			hi_z_r <= 1'b0;
			hi_f_r <= 1'b0;
			boff <= 32'd0;
			addr <= 32'd0;
			bend32_r <= 32'd0;
			boff_hi_nz_r <= 1'b0;
			oob_r <= 1'b0;
			oob_rr <= 24'd0;
			l1_r0 <= {LA_W{1'b0}};
			l1_r1 <= {LA_W{1'b0}};
			l1_r2 <= {LA_W{1'b0}};
			l1_r3 <= {LA_W{1'b0}};
			l2_r0 <= {LA_W{1'b0}};
			l2_r1 <= {LA_W{1'b0}};
			l2_r2 <= {LA_W{1'b0}};
			l2_r3 <= {LA_W{1'b0}};
			off_r <= {LINE_SHIFT{1'b0}};
			off_hi_s1 <= 24'd0;
			off_lo_s1 <= 12'd0;
			off_hi_vec <= 72'd0;
			off_21_vec <= 34'd0;
			off_0_b <= 16'd0;
			xline_r <= 1'b0;
			s_val_8_r <= 8'd0;
			s_pnd_8_r <= 8'd0;
			rr0_vec <= 12'd0;
			hit1_mask_r <= 8'd0;
			pnd1_mask_r <= 8'd0;
			hit2_mask_r <= 8'd0;
			pnd2_mask_r <= 8'd0;
			free_mask_r <= 8'd0;
			h1_hit_r <= 1'b0;
			p1_pnd_r <= 1'b0;
			h2_hit_r <= 1'b0;
			p2_pnd_r <= 1'b0;
			match1_r <= 1'b0;
			match2_r <= 1'b0;
			m1_idx_r <= 3'd0;
			m2_idx_r <= 3'd0;
			f1_v_r <= 1'b0;
			f1_idx_r <= 3'd0;
			f2_idx_r <= 3'd0;
			for (si = 0; si < 8; si = si + 1) begin
				sel1_r[si] <= 3'd0;
				sel2_r[si] <= 3'd0;
			end
			miss1_r <= 32'd0;
			miss2_r <= 8'd0;
			rq_pend_r <= 8'd0;
			rq_pend_ext <= 1'b0;
			rq_tag <= 8'd0;
			rq_line <= {LA_W{1'b0}};
			rsp_done_r <= 1'b0;
			rsp_done_r_b <= 8'd0;
			rsp_done_idx_r <= 5'd0;
			for (si = 0; si < 8; si = si + 1)
				rsp_didx_r[si] <= 5'd0;
			sh1_r <= 192'd0;
			sh2_r <= 136'd0;
			af_raw_r <= 128'd0;
			af_valid_r <= 1'b0;
			af_attr_r <= 4'd0;
			af_lane_r <= 5'd0;
			af_oob_r <= 1'b0;
			af_last_r <= 1'b0;
		end else begin
			/* Delayed s_val / s_pnd update aligned with Distributed RAM write */
			rsp_done_r     <= rd_rsp_s1[NB4];
			rsp_done_r_b   <= {8{rd_rsp_s1[NB4]}};
			rsp_done_idx_r <= rsp_idx_s1[NB4];
			for (ri = 0; ri < 8; ri = ri + 1)
				rsp_didx_r[ri] <= rsp_idx_s1[ri];

			clr_cache_warp_r <= {8{(st_is_post_emit_r[22] && rem_next_z_vec[1] && v_last)}};

			/* Wide datapath updates with buffered CEs (<= 16 loads per buffer) */
			if (ce_vin_b[0])   v_idx[15:0]   <= vb_index[15:0];
			if (ce_vin_b[1])   v_idx[31:16]  <= vb_index[31:16];
			if (ce_vin_b[2])   v_inst[15:0]  <= vb_inst[15:0];
			if (ce_vin_b[3])   v_inst[31:16] <= vb_inst[31:16];
			if (ce_vin_b[4]) begin
				v_lane   <= vb_lane;
				v_last   <= vb_last;
				k_r      <= k_init_w;
				rem[5:0] <= en[5:0];
			end
			if (ce_vin_b[5]) begin
				rem[15:6]     <= en[15:6];
				k_hi_src0     <= k_init_w[3:2];
				k_lo_vec[3:0] <= {2{k_init_w[1:0]}};
			end
			if (ce_vin_b[6]) begin
				for (ri = 0; ri < 4; ri = ri + 1)
					k_lo_src[ri] <= k_init_w[1:0];
				k_lo_vec[11:4] <= {4{k_init_w[1:0]}};
			end
			for (ri = 0; ri < 4; ri = ri + 1) begin : blk_klo_in
				if (ce_vin_b[7 + ri])
					k_lo_vec[12 + 16*ri +: 16] <= {8{k_init_w[1:0]}};
			end
			if (ce_vin_b[11]) begin
				k_lo_vec[89:76] <= {7{k_init_w[1:0]}};
				k_hi_src1       <= k_init_w[3:2];
			end
			if (ce_vin_b[12]) begin
				k_lo_vec[103:90] <= {7{k_init_w[1:0]}};
				k_hi_src2        <= k_init_w[3:2];
			end
			if (st_is_attr1_r[6])  k_hi_vec[31:16]  <= {8{k_hi_src1}};
			if (st_is_attr1_r[8])  k_hi_vec[39:32]  <= {4{k_hi_src2}};
			if (st_is_attr1_r[7])  k_lo_vec[107:104]<= {2{k_lo_src[0]}};
			if (st_is_attr1_r[9])  k_lo_vec[123:108]<= {8{k_lo_src[1]}};
			if (st_is_attr1_r[10]) k_lo_vec[139:124]<= {8{k_lo_src[2]}};
			if (st_is_attr1_r[11]) k_lo_vec[155:140]<= {8{k_lo_src[2]}};
			if (st_is_attr1_r[12]) k_lo_vec[171:156]<= {8{k_lo_src[3]}};
			if (st_is_attr1_r[13]) k_lo_vec[181:172]<= {5{k_lo_src[3]}};

			if (ce_num_b[0])   num_r[15:0]     <= num_w[15:0];
			if (ce_num_b[1])   num_r[31:16]    <= num_w[31:16];
			if (ce_elm_b[0])   el_memo_r[15:0] <= el_memo_w[15:0];
			if (ce_elm_b[1])   el_memo_r[31:16] <= el_memo_w[31:16];
			if (ce_remn_b[0]) begin
				rem_next_r[7:0] <= rem[7:0] & ~k_dec_w[7:0];
				k_hi_vec[7:0]   <= {4{k_hi_src0}};
			end
			if (ce_remn_b[1]) begin
				rem_next_r[15:8] <= rem[15:8] & ~k_dec_w[15:8];
				k_hi_vec[15:8]   <= {4{k_hi_src0}};
			end

			/* Stage 2 attribute 4:1 mux (<= 8 FFs per ce_attr2_b / k_hi_b) */
			if (ce_cbase_b[0]) begin
				cur_base[7:0] <= grp_base[k_hi_b[0]][7:0];
				cur_base_hi <= a_base_hi[k_r];
			end
			if (ce_cbase_b[1]) cur_base[15:8]  <= grp_base[k_hi_b[1]][15:8];
			if (ce_cbase_b[2]) cur_base[23:16] <= grp_base[k_hi_b[2]][23:16];
			if (ce_cbase_b[3]) cur_base[31:24] <= grp_base[k_hi_b[3]][31:24];
			if (ce_clim_b[0])  cur_lim[7:0]    <= grp_lim[k_hi_b[4]][7:0];
			if (ce_clim_b[1])  cur_lim[15:8]   <= grp_lim[k_hi_b[5]][15:8];
			if (ce_clim_b[2])  cur_lim[23:16]  <= grp_lim[k_hi_b[6]][23:16];
			if (ce_clim_b[3])  cur_lim[31:24]  <= grp_lim[k_hi_b[7]][31:24];
			if (ce_attr2_b[0]) cur_stride_r[0][7:0]  <= grp_desc[k_hi_b[8]][7:0];
			if (ce_attr2_b[1]) cur_stride_r[0][15:8] <= grp_desc[k_hi_b[9]][15:8];
			if (ce_attr2_b[4]) cur_stride_r[1][7:0]  <= grp_desc[k_hi_b[13]][7:0];
			if (ce_attr2_b[5]) cur_stride_r[1][15:8] <= grp_desc[k_hi_b[14]][15:8];
			if (ce_attr2_b[2]) begin
				cur_fmt      <= grp_desc[k_hi_b[10]][19:16];
				cur_per_inst <= next_per_inst;
				cur_div      <= next_cur_div;
			end
			if (ce_attr2_b[3]) begin
				cur_vk         <= grp_vk[k_hi_b[12]];
				rem_next_z_vec <= {6{(rem_next_r == 16'd0)}};
				next_k_r         <= k_next_w;
			end
			if (st_is_attr2_r[21]) next_k_lo_vec[9:0]   <= {5{k_next_w[1:0]}};
			if (st_is_attr2_r[22]) next_k_lo_vec[19:10] <= {5{k_next_w[1:0]}};
			if (st_is_attr2_r[23]) cur_stride_r[2][7:0]   <= grp_desc[k_hi_b[16]][7:0];
			if (st_is_attr2_r[24]) cur_stride_r[2][15:8]  <= grp_desc[k_hi_b[17]][15:8];
			if (st_is_attr2_r[25]) cur_stride_r[3][7:0]   <= grp_desc[k_hi_b[18]][7:0];
			if (st_is_attr2_r[26]) cur_stride_r[3][15:8]  <= grp_desc[k_hi_b[19]][15:8];
			if (st_is_attr2_r[17]) memo_hit_vec    <= {8{memo_hit_next}};
			if (st_is_attr2_r[18]) div_bypass_vec  <= {8{div_bypass_next}};
			if (st_is_attr2_r[19]) k_lo_vec[195:182] <= {7{k_lo_b[34]}};
			if (st_is_attr2_r[20]) k_lo_vec[209:196] <= {7{k_lo_b[35]}};

			/* Element mux (8 nibble groups, fanout <= 16) */
			for (ri = 0; ri < 4; ri = ri + 1) begin
				if (sel_divadd_b[2*ri]) begin
					elem[8*ri +: 4] <= el_div_w[8*ri +: 4];
				end else if (ce_elem_b[ri]) begin
					case ({sel_el1_b[ri], sel_el0_b[ri]})
					2'b00: elem[8*ri +: 4] <= v_idx[8*ri +: 4];
					2'b01: elem[8*ri +: 4] <= s_finst[8*ri +: 4];
					2'b10: elem[8*ri +: 4] <= v_inst[8*ri +: 4];
					2'b11: elem[8*ri +: 4] <= el_memo_r[8*ri +: 4];
					endcase
				end
				if (sel_divadd_b[2*ri + 1]) begin
					elem[8*ri+4 +: 4] <= el_div_w[8*ri+4 +: 4];
				end else if (ce_elem_b[ri]) begin
					case ({sel_el1_b[ri], sel_el0_b[ri]})
					2'b00: elem[8*ri+4 +: 4] <= v_idx[8*ri+4 +: 4];
					2'b01: elem[8*ri+4 +: 4] <= s_finst[8*ri+4 +: 4];
					2'b10: elem[8*ri+4 +: 4] <= v_inst[8*ri+4 +: 4];
					2'b11: elem[8*ri+4 +: 4] <= el_memo_r[8*ri+4 +: 4];
					endcase
				end
			end

			if (st_is_elem_r[13]) k_lo_vec[221:210]      <= {6{k_lo_b[33]}};

			/* 32-by-8 divider updates (byte-sliced, <= 8 FFs/CE) */
			if (ce_divq_b[0]) div_quo[7:0]   <= sel_divq_b[0] ? {div_quo[6:0],  !div_borrow} : num_r[7:0];
			if (ce_divq_b[1]) div_quo[15:8]  <= sel_divq_b[1] ? div_quo[14:7]                 : num_r[15:8];
			if (ce_divq_b[2]) div_quo[23:16] <= sel_divq_b[2] ? div_quo[22:15]                : num_r[23:16];
			if (ce_divq_b[3]) div_quo[31:24] <= sel_divq_b[3] ? div_quo[30:23]                : num_r[31:24];
			if (st_is_div_r[8])
				div_rem <= div_borrow ? {div_rem[6:0], div_quo[31]} : div_diff[7:0];
			else if (st_is_elem_r[4])
				div_rem <= 8'd0;
			if (st_is_div_r[16])
				div_cnt <= div_cnt_next;
			else if (st_is_elem_r[14])
				div_cnt <= 5'd31;
			if (st_is_div_r[17])
				div_z_r <= {6{(div_cnt == 5'd1)}};
			else if (st_is_elem_r[14])
				div_z_r <= 6'd0;

			if (ce_mnum_b[0]) m_num[7:0]   <= num_r[7:0];
			if (ce_mnum_b[1]) m_num[15:8]  <= num_r[15:8];
			if (ce_mnum_b[2]) m_num[23:16] <= num_r[23:16];
			if (ce_mnum_b[3]) m_num[31:24] <= num_r[31:24];
			if (ce_mq_b[0])   m_q[7:0]     <= div_quo[7:0];
			if (ce_mq_b[1])   m_q[15:8]    <= div_quo[15:8];
			if (ce_mq_b[2])   m_q[23:16]   <= div_quo[23:16];
			if (ce_mq_b[3])   m_q[31:24]   <= div_quo[31:24];
			if (st_is_div_add_r[28]) begin
				m_v   <= 1'b1;
				m_div <= cur_div;
			end

			if (ce_mul4_b[0]) begin
				mul_s_r[6:0]  <= mul_p00[6:0];
				mul_s_r[14:7] <= mul_s42_w[7:0];
			end
			if (ce_mul4_b[1]) mul_s_r[30:15] <= mul_s42_w[23:8];
			if (ce_mul4_b[2]) mul_s_r[46:31] <= mul_s42_w[39:24];
			if (ce_mul4_b[3]) begin
				mul_s_r[47]    <= mul_s42_w[40];
				mul_c_r[20:7]  <= mul_c42_w[13:0];
			end
			if (ce_mul4_b[4]) mul_c_r[35:21] <= mul_c42_w[28:14];
			if (ce_mul4_b[5]) mul_c_r[47:36] <= mul_c42_w[40:29];

			if (ce_mul5_b[0]) boff[15:0]  <= {boff_mid_w[8:0], mul_s_r[6:0]};
			if (ce_mul5_b[1]) boff[31:16] <= boff_mid_w[24:9];
			if (ce_mul5_b[2]) begin
				c32_r  <= c32_w;
				hi_z_r <= hi_z_w;
				hi_f_r <= hi_f_w;
			end

			if (ce_addr_b[0]) addr[7:0]      <= ad_s[7:0];
			if (ce_addr_b[1]) addr[15:8]     <= ad_s[15:8];
			if (ce_addr_b[2]) addr[23:16]    <= ad_s[23:16];
			if (ce_addr_b[3]) begin
				addr[31:24] <= ad_s[31:24];
				addr_hi_cy  <= ad_co;
			end
			if (ce_bnd_b[0])  bend32_r[7:0]  <= bend32_s[7:0];
			if (ce_bnd_b[1])  bend32_r[15:8] <= bend32_s[15:8];
			if (ce_bnd_b[2])  bend32_r[23:16]<= bend32_s[23:16];
			if (ce_bnd_b[3])  bend32_r[31:24]<= bend32_s[31:24];
			if (st_is_addr_r[8]) boff_hi_nz_r <= boff_hi_nz_w;

			if (ce_l1_0_b[0]) l1_r0[13:0]      <= addr_ext[LINE_SHIFT+13:LINE_SHIFT];
			if (ce_l1_0_b[1]) l1_r0[LA_W-1:14] <= addr_ext[ADDR_W-1:LINE_SHIFT+14];
			if (ce_l1_1_b[0]) l1_r1[13:0]      <= addr_ext[LINE_SHIFT+13:LINE_SHIFT];
			if (ce_l1_1_b[1]) l1_r1[LA_W-1:14] <= addr_ext[ADDR_W-1:LINE_SHIFT+14];
			if (ce_l1_2_b[0]) l1_r2[13:0]      <= addr_ext[LINE_SHIFT+13:LINE_SHIFT];
			if (ce_l1_2_b[1]) l1_r2[LA_W-1:14] <= addr_ext[ADDR_W-1:LINE_SHIFT+14];
			if (ce_l1_3_b[0]) l1_r3[13:0]      <= addr_ext[LINE_SHIFT+13:LINE_SHIFT];
			if (ce_l1_3_b[1]) l1_r3[LA_W-1:14] <= addr_ext[ADDR_W-1:LINE_SHIFT+14];
			if (ce_l2_0_b[0]) l2_r0[13:0]      <= l2_w[13:0];
			if (ce_l2_0_b[1]) l2_r0[LA_W-1:14] <= l2_w[LA_W-1:14];
			if (ce_l2_1_b[0]) l2_r1[13:0]      <= l2_w[13:0];
			if (ce_l2_1_b[1]) l2_r1[LA_W-1:14] <= l2_w[LA_W-1:14];
			if (ce_l2_2_b[0]) l2_r2[13:0]      <= l2_w[13:0];
			if (ce_l2_2_b[1]) l2_r2[LA_W-1:14] <= l2_w[LA_W-1:14];
			if (ce_l2_3_b[0]) l2_r3[13:0]      <= l2_w[13:0];
			if (ce_l2_3_b[1]) l2_r3[LA_W-1:14] <= l2_w[LA_W-1:14];

			/* 3-stage byte aligner updates (each CE/select drives <= 8 FFs) */
			for (ri = 0; ri < 24; ri = ri + 1) begin
				if (ce_sh1_b[ri]) begin
					case (off_hi_b[ri])
					3'd0: sh1_r[8*ri +: 8] <= pair_full_1024[0   + 8*ri +: 8];
					3'd1: sh1_r[8*ri +: 8] <= pair_full_1024[64  + 8*ri +: 8];
					3'd2: sh1_r[8*ri +: 8] <= pair_full_1024[128 + 8*ri +: 8];
					3'd3: sh1_r[8*ri +: 8] <= pair_full_1024[192 + 8*ri +: 8];
					3'd4: sh1_r[8*ri +: 8] <= pair_full_1024[256 + 8*ri +: 8];
					3'd5: sh1_r[8*ri +: 8] <= pair_full_1024[320 + 8*ri +: 8];
					3'd6: sh1_r[8*ri +: 8] <= pair_full_1024[384 + 8*ri +: 8];
					3'd7: sh1_r[8*ri +: 8] <= pair_full_1024[448 + 8*ri +: 8];
					endcase
				end
			end
			for (ri = 0; ri < 16; ri = ri + 1) begin : blk_sh2_lo
				if (ce_sh2_b[ri]) begin
					case (off_21_b[ri])
					2'd0: sh2_r[8*ri +: 8] <= sh1_r[((ri & 1) * 8) + 0  + 16*(ri / 2) +: 8];
					2'd1: sh2_r[8*ri +: 8] <= sh1_r[((ri & 1) * 8) + 16 + 16*(ri / 2) +: 8];
					2'd2: sh2_r[8*ri +: 8] <= sh1_r[((ri & 1) * 8) + 32 + 16*(ri / 2) +: 8];
					2'd3: sh2_r[8*ri +: 8] <= sh1_r[((ri & 1) * 8) + 48 + 16*(ri / 2) +: 8];
					endcase
				end
			end
			if (ce_sh2_b[16]) begin
				case (off_21_b[16])
				2'd0: sh2_r[135:128] <= sh1_r[135:128];
				2'd1: sh2_r[135:128] <= sh1_r[151:144];
				2'd2: sh2_r[135:128] <= sh1_r[167:160];
				2'd3: sh2_r[135:128] <= sh1_r[183:176];
				endcase
			end
			for (ri = 0; ri < 16; ri = ri + 1) begin
				if (ce_afraw_b[ri]) begin
					af_raw_r[8*ri +: 8] <= sel_af_zero_b[ri] ? 8'd0 :
						(off_0_b[ri] ? sh2_r[8 + 8*ri +: 8] : sh2_r[0 + 8*ri +: 8]);
				end
			end

			/* One-hot FSM transitions (all fanouts <= 16) */
			if (st_we || idle_go_0)
				st_is_idle_rdy <= 1'b0;
			else if (st_we_s1[12] && st_is_idle_r[17])
				st_is_idle_rdy <= 1'b1;
			if (idle_go_0)
				st_is_idle_r[7:0] <= 8'd0;
			if (idle_go_1)
				st_is_idle_r[17:8] <= 10'd0;
			if (idle_attr_go)
				st_is_attr1_r <= 16'hFFFF;
			if (idle_none_go)
				st_is_none_r <= 12'hFFF;

			if (st_is_none_r[8]) begin
				st_is_none_r   <= 12'd0;
				rem_next_z_vec <= 6'h3F;
			end
			if (st_is_none_r[9]) st_is_emit_r <= 10'h3FF;
			if (st_is_none_r[11]) begin
				af_valid_r <= 1'b1;
				af_attr_r  <= 4'd0;
				af_lane_r  <= v_lane;
				af_oob_r   <= 1'b0;
				af_last_r  <= 1'b1;
			end

			if (st_is_attr1_r[14]) begin
				st_is_attr1_r[7:0] <= 8'd0;
				st_is_attr2_r[7:0] <= 8'hFF;
			end
			if (st_is_attr1_r[15]) begin
				st_is_attr1_r[15:8] <= 8'd0;
				st_is_attr2_r[15:8] <= 8'hFF;
			end
			if (st_is_attr1_r[13])
				st_is_attr2_r[26:16] <= 11'h7FF;

			if (st_is_attr2_r[12])
				st_is_attr2_r[10:0] <= 11'd0;
			if (st_is_attr2_r[13])
				st_is_attr2_r[22:11] <= 12'd0;
			if (st_is_attr2_r[14])
				st_is_attr2_r[26:23] <= 4'd0;
			if (st_is_attr2_r[16])
				st_is_elem_r <= 15'h7FFF;

			if (st_is_elem_r[5]) begin
				cur_vk_sz_r  <= (vk_inf[0] && !vk_inf[14]) ? vk_inf[5:1] : 5'd4;
				cur_vk_nz_r  <= (cur_vk != 8'd0);
				case (cur_fmt)
				4'd1, 4'd7, 4'd9: cur_fmt_sz_r <= 5'd8;
				4'd2:             cur_fmt_sz_r <= 5'd12;
				4'd3:             cur_fmt_sz_r <= 5'd16;
				default:          cur_fmt_sz_r <= 5'd4;
				endcase
			end
			if (st_is_elem_r[7])
				st_is_elem_r <= 15'd0;
			if (st_is_elem_r[8]) begin
				if (div_bypass_vec[1] || memo_hit_vec[1])
					st_is_mul1 <= 1'b1;
				else
					st_is_div_r[9:0] <= 10'h3FF;
			end
			if (st_is_elem_r[6] && !(div_bypass_vec[2] || memo_hit_vec[2]))
				st_is_div_r[19:10] <= 10'h3FF;

			if (st_is_div_r[9]  && div_z_r[0]) st_is_div_r[9:0]       <= 10'd0;
			if (st_is_div_r[10] && div_z_r[1]) st_is_div_r[19:10]     <= 10'd0;
			if (st_is_div_r[11] && div_z_r[2]) st_is_div_add_r[7:0]   <= 8'hFF;
			if (st_is_div_r[12] && div_z_r[3]) st_is_div_add_r[15:8]  <= 8'hFF;
			if (st_is_div_r[18] && div_z_r[4]) st_is_div_add_r[23:16] <= 8'hFF;
			if (st_is_div_r[19] && div_z_r[5]) st_is_div_add_r[31:24] <= 8'hFF;

			if (st_is_div_add_r[1])  st_is_div_add_r[7:0]   <= 8'd0;
			if (st_is_div_add_r[2])  st_is_div_add_r[15:8]  <= 8'd0;
			if (st_is_div_add_r[30]) st_is_div_add_r[23:16] <= 8'd0;
			if (st_is_div_add_r[31]) st_is_div_add_r[31:24] <= 8'd0;
			if (st_is_div_add_r[29]) st_is_mul1             <= 1'b1;

			if (st_is_mul1) begin
				cur_size   <= cur_vk_nz_r ? cur_vk_sz_r : cur_fmt_sz_r;
				st_is_mul1 <= 1'b0;
				st_is_mul2 <= 1'b1;
			end

			if (st_is_mul2) begin
				st_is_mul2   <= 1'b0;
				st_is_mul3_r <= 6'h3F;
			end

			if (st_is_mul3_r[0]) begin
				st_is_mul3_r <= 6'd0;
				st_is_mul4_r <= 8'hFF;
			end
			if (st_is_mul3_r[1]) mul_s7_r[11:0]  <= {cur_stride_r[1][7] ? elem[11:8] : 4'd0, cur_stride_r[0][7] ? elem[7:0] : 8'd0};
			if (st_is_mul3_r[2]) mul_s7_r[23:12] <= {cur_stride_r[2][7] ? elem[23:16] : 8'd0, cur_stride_r[1][7] ? elem[15:12] : 4'd0};
			if (st_is_mul3_r[3]) begin
				mul_s7_r[31:24] <= cur_stride_r[3][7]  ? elem[31:24] : 8'd0;
				mul_s15_r[3:0]  <= cur_stride_r[0][15] ? elem[3:0]   : 4'd0;
			end
			if (st_is_mul3_r[4]) mul_s15_r[15:4] <= {cur_stride_r[1][15] ? elem[15:8] : 8'd0, cur_stride_r[0][15] ? elem[7:4] : 4'd0};
			if (st_is_mul3_r[5]) mul_s15_r[31:16]<= {cur_stride_r[3][15] ? elem[31:24] : 8'd0, cur_stride_r[2][15] ? elem[23:16] : 8'd0};

			if (ce_mul4_b[6]) begin
				st_is_mul4_r <= 8'd0;
				st_is_mul5_r <= 4'hF;
			end

			if (ce_mul5_b[2]) begin
				st_is_mul5_r       <= 4'd0;
				st_is_addr_r[7:0]  <= 8'hFF;
			end
			if (ce_mul5_b[3])
				st_is_addr_r[15:8] <= 8'hFF;

			if (st_is_addr_r[9])  st_is_addr_r[7:0]   <= 8'd0;
			if (st_is_addr_r[10]) st_is_addr_r[15:8]  <= 8'd0;
			if (st_is_addr_r[11]) st_is_oob_r[9:0]    <= 10'h3FF;
			if (st_is_addr_r[12]) st_is_oob_r[19:10]  <= 10'h3FF;
			if (st_is_addr_r[13]) st_is_oob_r[29:20]  <= 10'h3FF;
			if (st_is_addr_r[14]) st_is_oob_r[39:30]  <= 10'h3FF;

			if (ce_oob_b[0]) begin : blk_oob0
				reg oob_w;
				oob_w = cur_lim[31] && (boff_hi_nz_r || bend32_r[31] || lim_lt_bend);
				oob_r       <= oob_w;
				oob_rr[7:0] <= {8{oob_w}};
				xline_r     <= xline_w;
			end
			if (ce_oob_b[1]) begin
				s_val_8_r[1:0] <= s_val[{k_lo_b[92], 3'b000} +: 2];
				s_val_8_r[3:2] <= s_val[{k_lo_b[93], 3'b010} +: 2];
				s_val_8_r[5:4] <= s_val[{k_lo_b[86], 3'b100} +: 2];
				s_val_8_r[7:6] <= s_val[{k_lo_b[94], 3'b110} +: 2];
				rr0_vec[5:0]   <= {2{s_rr[k_lo_b[79]]}};
			end
			if (ce_oob_b[15]) begin
				s_pnd_8_r[1:0] <= s_pnd[{k_lo_b[90], 3'b000} +: 2];
				s_pnd_8_r[3:2] <= s_pnd[{k_lo_b[95], 3'b010} +: 2];
				s_pnd_8_r[5:4] <= s_pnd[{k_lo_b[87], 3'b100} +: 2];
				s_pnd_8_r[7:6] <= s_pnd[{k_lo_b[96], 3'b110} +: 2];
				rr0_vec[11:6]  <= {2{s_rr[k_lo_b[79]]}};
			end
			if (ce_oob_b[14]) begin
				oob_rr[15:8] <= {8{(cur_lim[31] && (boff_hi_nz_r || bend32_r[31] || lim_lt_bend))}};
				off_r        <= addr[LINE_SHIFT-1:0];
			end
			if (ce_oob_b[19])
				oob_rr[23:16] <= {8{(cur_lim[31] && (boff_hi_nz_r || bend32_r[31] || lim_lt_bend))}};
			for (ri = 0; ri < 8; ri = ri + 1) begin : blk_off_hi_s1
				reg [2:0] oh_v;
				oh_v = (LINE_SHIFT == 5) ? {1'b0, addr[4:3]} : addr[5:3];
				if (ce_oob_b[2 + (ri / 4)])
					off_hi_s1[3*ri +: 3] <= oh_v;
			end
			if (ce_oob_b[11])
				off_lo_s1 <= {4{addr[2:0]}};
			if (ce_oob_b[16]) st_is_tag_r[13:0]  <= 14'h3FFF;
			if (ce_oob_b[18]) st_is_tag_r[27:14] <= 14'h3FFF;
			if (ce_oob_b[17]) st_is_tag_r[39:28] <= 12'hFFF;
			if (ce_oob_b[12])    st_is_oob_r[9:0]   <= 10'd0;
			if (ce_oob_b[13])    st_is_oob_r[19:10] <= 10'd0;
			if (st_is_oob_r[36]) st_is_oob_r[29:20] <= 10'd0;
			if (st_is_oob_r[37]) st_is_oob_r[39:30] <= 10'd0;

			if (ce_tmask_b[0]) hit1_mask_r <= s_val_8_r & tag_m1_8_w;
			if (ce_tmask_b[1]) pnd1_mask_r <= s_pnd_8_r & tag_m1_8_w;
			if (ce_tmask_b[2]) hit2_mask_r <= s_val_8_r & tag_m2_8_w;
			if (ce_tmask_b[3]) pnd2_mask_r <= s_pnd_8_r & tag_m2_8_w;
			if (ce_tmask_b[4]) free_mask_r <= ~(s_val_8_r | s_pnd_8_r);
			for (ri = 0; ri < 24; ri = ri + 1) begin : blk_off_hi_s2
				if (st_is_tag_r[27 + (ri / 5)])
					off_hi_vec[3*ri +: 3] <= off_hi_s1[3*(ri / 3) +: 3];
			end
			for (ri = 0; ri < 17; ri = ri + 1) begin : blk_off_21_s2
				if (st_is_tag_r[32 + (ri / 6)])
					off_21_vec[2*ri +: 2] <= off_lo_s1_b[ri / 6][2:1];
			end
			if (st_is_tag_r[35]) off_0_b[7:0]  <= {8{off_lo_s1_b[2][0]}};
			if (st_is_tag_r[37]) off_0_b[15:8] <= {8{off_lo_s1_b[3][0]}};
			if (st_is_tag_r[21] && !oob_rr[8])
				st_is_plan1_r <= 8'hFF;
			if (st_is_tag_r[22] && oob_rr[0])
				st_is_emit_r <= 10'h3FF;
			if (st_is_tag_r[24] && oob_rr[2]) begin
				af_valid_r <= 1'b1;
				af_attr_r  <= k_r;
				af_lane_r  <= v_lane;
				af_oob_r   <= 1'b1;
				af_last_r  <= v_last && rem_next_z_vec[2];
			end
			if (st_is_tag_r[25]) st_is_tag_r[13:0]  <= 14'd0;
			if (st_is_tag_r[26]) st_is_tag_r[27:14] <= 14'd0;
			if (st_is_tag_r[36]) st_is_tag_r[39:28] <= 12'd0;

			if (ce_plan1_b[0]) begin
				h1_hit_r <= |hit1_mask_r;
				p1_pnd_r <= |pnd1_mask_r;
				h2_hit_r <= |hit2_mask_r;
				p2_pnd_r <= |pnd2_mask_r;
				match1_r <= match1_w;
				m1_idx_r <= m1_idx_w;
				match2_r <= match2_w;
				m2_idx_r <= m2_idx_w;
			end
			if (ce_plan1_b[4])
				st_is_plan1_r <= 8'd0;
			if (ce_plan1_b[1]) begin
				f1_v_r   <= f1_v_w;
				f1_idx_r <= f1_idx_w;
				f2_idx_r <= f2_idx_w;
			end
			if (ce_plan1_b[2]) st_is_plan2_r[7:0]  <= 8'hFF;
			if (ce_plan1_b[3]) st_is_plan2_r[15:8] <= 8'hFF;

			if (st_is_plan2_r[6]) st_is_plan2_r[7:0]  <= 8'd0;
			if (st_is_plan2_r[7]) st_is_plan2_r[15:8] <= 8'd0;

			if (st_is_plan2_r[1]) begin
				for (ri = 0; ri < 4; ri = ri + 1)
					sel1_r[ri] <= sel1_calc;
			end
			if (st_is_plan2_r[10]) begin
				for (ri = 4; ri < 8; ri = ri + 1)
					sel1_r[ri] <= sel1_calc;
			end
			if (st_is_plan2_r[2]) begin
				for (ri = 0; ri < 4; ri = ri + 1)
					sel2_r[ri] <= sel2_calc;
			end
			if (st_is_plan2_r[0]) begin
				for (ri = 4; ri < 8; ri = ri + 1)
					sel2_r[ri] <= sel2_calc;
			end
			if (st_is_plan2_r[4])
				miss2_r <= {8{xline_r && !h2_hit_r && !p2_pnd_r}};
			if (st_is_plan2_r[5])
				miss1_r[15:0] <= {16{!h1_hit_r && !p1_pnd_r}};
			if (st_is_plan2_r[11])
				miss1_r[31:16] <= {16{!h1_hit_r && !p1_pnd_r}};
			if (st_is_plan2_r[3]) begin
				if (h1_hit_r && (!xline_r || h2_hit_r)) begin
					for (ri = 0; ri < RD_W; ri = ri + 1)
						if ((ri / RD_CSZ) == 0) st_is_rd_r[ri] <= 1'b1;
				end else if (!(!h1_hit_r && !p1_pnd_r) && !(xline_r && !h2_hit_r && !p2_pnd_r)) begin
					st_is_data_r <= 8'hFF;
				end else begin
					st_is_req_r[9:0] <= 10'h3FF;
				end
			end
			if (st_is_plan2_r[14] && !((h1_hit_r && (!xline_r || h2_hit_r)) || (!(!h1_hit_r && !p1_pnd_r) && !(xline_r && !h2_hit_r && !p2_pnd_r))))
				st_is_req_r[19:10] <= 10'h3FF;
			if (st_is_plan2_r[12] && (h1_hit_r && (!xline_r || h2_hit_r))) begin
				for (ri = 0; ri < RD_W; ri = ri + 1)
					if ((ri / RD_CSZ) == 1) st_is_rd_r[ri] <= 1'b1;
			end
			if (st_is_plan2_r[13] && (h1_hit_r && (!xline_r || h2_hit_r))) begin
				for (ri = 0; ri < RD_W; ri = ri + 1)
					if ((ri / RD_CSZ) == 2) st_is_rd_r[ri] <= 1'b1;
			end

			if (ce_rqline_b[0]) rq_line[13:0]      <= miss_line_w2[13:0];
			if (ce_rqline_b[1]) rq_line[LA_W-1:14] <= miss_line_w2[LA_W-1:14];
			if (ce_rqtag_b)     rq_tag             <= {3'd0, miss_idx};

			if (st_is_req_r[0] && rq_pend_r[0] && req_ready)
				rq_pend_r[3:0] <= 4'd0;
			else if (st_is_req_r[0] && !rq_pend_r[0] && (miss1_r[0] || miss2_r[0]))
				rq_pend_r[3:0] <= 4'hF;

			if (st_is_req_r[1] && rq_pend_r[1] && req_ready) begin
				rq_pend_r[7:4] <= 4'd0;
				rq_pend_ext    <= 1'b0;
			end else if (st_is_req_r[1] && !rq_pend_r[1] && (miss1_r[10] || miss2_r[1])) begin
				rq_pend_r[7:4] <= 4'hF;
				rq_pend_ext    <= 1'b1;
			end

			if (st_is_req_r[3] && !rq_pend_r[6] && !(miss1_r[2] || miss2_r[2]))
				st_is_req_r[9:0] <= 10'd0;
			if (st_is_req_r[4] && !rq_pend_r[7] && !(miss1_r[3] || miss2_r[3])) begin
				st_is_req_r[19:10] <= 10'd0;
				st_is_data_r       <= 8'hFF;
			end

			if (ce_rqpend_b && (miss1_r[5] ? (sel1_r[0] == rr0_b[3]) : (sel2_r[0] == rr0_b[3]))) begin
				s_rr[k_lo_b[79]] <= rr1_w;
				rr0_vec          <= {4{rr1_w}};
			end

			if (st_is_req_r[5] && rq_pend_r[6] && req_ready && miss1_r[6])
				miss1_r[7:0] <= 8'd0;
			if (st_is_req_r[6] && rq_pend_r[6] && req_ready && miss1_r[7])
				miss1_r[15:8] <= 8'd0;
			if (st_is_req_r[7] && rq_pend_r[7] && req_ready && miss1_r[8])
				miss1_r[23:16] <= 8'd0;
			if (st_is_req_r[8] && rq_pend_r[7] && req_ready && miss1_r[9])
				miss1_r[31:24] <= 8'd0;
			if (st_is_req_r[9] && rq_pend_r[6] && req_ready && !miss1_r[6])
				miss2_r <= 8'd0;

			if (st_is_data_r[0] && e_sel1_hit && (!xline_r || e_sel2_hit))
				st_is_data_r <= 8'd0;
			for (ri = 0; ri < RD_W; ri = ri + 1) begin : blk_data_to_rd
				if (st_is_data_r[1 + (ri / ((LINE_BYTES == 32) ? 6 : 10))] && e_sel1_hit && (!xline_r || e_sel2_hit))
					st_is_rd_r[ri] <= 1'b1;
			end

			for (ri = 0; ri < RD_W; ri = ri + 1) begin : blk_rd_clr
				if (st_is_rd_r[ri / RD_CSZ])
					st_is_rd_r[ri] <= 1'b0;
			end
			if (st_is_rd_r[3])
				st_is_rd2_r <= 4'hF;

			if (st_is_rd2_r[0]) begin
				st_is_rd2_r       <= 4'd0;
				st_is_sh1_r[9:0]  <= 10'h3FF;
			end
			if (st_is_rd2_r[1]) st_is_sh1_r[19:10] <= 10'h3FF;
			if (st_is_rd2_r[2]) st_is_sh1_r[27:20] <= 8'hFF;

			if (st_is_sh1_r[24]) st_is_sh1_r[13:0]  <= 14'd0;
			if (st_is_sh1_r[25]) st_is_sh1_r[27:14] <= 14'd0;
			if (st_is_sh1_r[26]) st_is_sh2_r[9:0]   <= 10'h3FF;
			if (st_is_sh1_r[27]) st_is_sh2_r[19:10] <= 10'h3FF;

			if (st_is_sh2_r[16]) st_is_sh2_r[9:0]   <= 10'd0;
			if (st_is_sh2_r[17]) st_is_sh2_r[19:10] <= 10'd0;
			if (st_is_sh2_r[18]) st_is_sh3_r[11:0]  <= 12'hFFF;
			if (st_is_sh2_r[19]) st_is_sh3_r[23:12] <= 12'hFFF;

			if (st_is_sh3_r[16]) st_is_sh3_r[11:0]  <= 12'd0;
			if (st_is_sh3_r[17]) st_is_sh3_r[23:12] <= 12'd0;
			if (st_is_sh3_r[18]) st_is_emit_r <= 10'h3FF;
			if (st_is_sh3_r[20]) begin
				af_valid_r <= 1'b1;
				af_attr_r  <= k_r;
				af_lane_r  <= v_lane;
				af_oob_r   <= 1'b0;
				af_last_r  <= v_last && rem_next_z_vec[1];
			end

			if (emit_take_b[0]) begin
				af_valid_r        <= 1'b0;
				st_is_emit_r[4:0] <= 5'd0;
			end
			if (emit_take_b[1])
				st_is_emit_r[9:5] <= 5'd0;
			for (ri = 0; ri < 8; ri = ri + 1) begin : blk_pem_set
				if (emit_take_b[2 + ri])
					st_is_post_emit_r[4*ri +: 4] <= 4'hF;
			end

			if (st_is_post_emit_r[0]) st_is_post_emit_r[7:0]   <= 8'd0;
			if (st_is_post_emit_r[1]) st_is_post_emit_r[15:8]  <= 8'd0;
			if (st_is_post_emit_r[2]) st_is_post_emit_r[23:16] <= 8'd0;
			if (st_is_post_emit_r[3]) st_is_post_emit_r[31:24] <= 8'd0;
			if (st_is_post_emit_r[4]) rem[3:0]   <= rem_next_r[3:0];
			if (st_is_post_emit_r[5]) rem[7:4]   <= rem_next_r[7:4];
			if (st_is_post_emit_r[6]) rem[11:8]  <= rem_next_r[11:8];
			if (st_is_post_emit_r[7]) rem[15:12] <= rem_next_r[15:12];
			if (st_is_post_emit_r[8]) begin
				k_r           <= next_k_r;
				k_lo_vec[3:0] <= {2{next_k_lo_b[0]}};
			end
			for (ri = 0; ri < 12; ri = ri + 1) begin : blk_klo_em12
				if (st_is_post_emit_r[9 + ri])
					k_lo_vec[4 + 6*ri +: 6] <= {3{next_k_lo_b[1 + (ri >> 1)]}};
			end
			if (st_is_post_emit_r[27]) k_lo_vec[81:76]   <= {3{next_k_lo_b[7]}};
			if (st_is_post_emit_r[28]) k_lo_vec[87:82]   <= {3{next_k_lo_b[7]}};
			if (st_is_post_emit_r[29]) k_lo_vec[93:88]   <= {3{next_k_lo_b[8]}};
			if (st_is_post_emit_r[30]) k_lo_vec[99:94]   <= {3{next_k_lo_b[8]}};
			if (st_is_post_emit_r[31]) k_lo_vec[103:100] <= {2{next_k_lo_b[9]}};
			if (st_is_post_emit_r[21]) begin
				for (ri = 0; ri < 4; ri = ri + 1)
					k_lo_src[ri] <= next_k_lo_b[0];
				k_hi_src0 <= next_k_r[3:2];
				if (rem_next_z_vec[0] && !st_we)
					st_is_idle_rdy <= 1'b1;
			end
			if (st_is_post_emit_r[22]) begin
				k_hi_src1 <= next_k_r[3:2];
				k_hi_src2 <= next_k_r[3:2];
			end
			if (st_is_post_emit_r[23] && !rem_next_z_vec[2]) st_is_attr1_r[7:0]  <= 8'hFF;
			if (st_is_post_emit_r[24] && !rem_next_z_vec[3]) st_is_attr1_r[15:8] <= 8'hFF;
			if (st_is_post_emit_r[25] && rem_next_z_vec[4])  st_is_idle_r[7:0]   <= 8'hFF;
			if (st_is_post_emit_r[26] && rem_next_z_vec[5])  st_is_idle_r[17:8]  <= 10'h3FF;
		end
	end

	wire [LB-129:0] pfull_unused = pair_full[2*LB-1 : LB+128];
	wire unused_ok = &{1'b0, rsp_tag[7:5], vk_inf[67:15], vk_inf[13:6],
		pfull_unused, pair_full_1024[1023:640], sh1_r[191:184], div_diff[8], unused_lim_qeq_lo,
		num_bo_unused, elm_co_unused, eld_co_unused, div_cnt_bo_unused,
		bnd_co_unused, l2_co_unused, osum_co_unused,
		mul_co_w[40], mul_cv_w[40], csaA_c_raw[40], csaB_c_raw[40],
		clr_cache_warp_r, miss_line_w0, miss_line_w1, miss_line_w3, en_nz_c1[2]};
endmodule

`default_nettype wire
`else
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_fetch: VF attribute fetch: for each vertex of a warp and each
 * enabled attribute k (ATTR[k]_BASE/DESC), computes the address
 * (per-vertex or per-instance with divisor) and reads the attribute's
 * bytes through the AMB.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf_fetch #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5	/* log2(LINE_BYTES) */
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	/* Vertices of a warp (atg_vf_asm → atg_vf_fetch) */
	input wire vb_valid,
	output wire vb_ready,
	input wire [31:0] vb_index,
	input wire [31:0] vb_inst,
	input wire [4:0] vb_lane,
	input wire vb_last,
	/* Attribute data (atg_vf_fetch → atg_vf_conv) */
	output wire af_valid,
	input wire af_ready,
	output wire [3:0] af_attr,
	output wire [4:0] af_lane,
	output wire [127:0] af_raw,
	output wire af_oob,
	output wire af_last,
	output wire busy,
	/* AMB client port (design §4.1) */
	output wire req_valid,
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
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	`include "atg_fmt_info.vh"
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam integer NBANKS = LINE_BYTES / 8;
	localparam integer NPG = LINE_BYTES / 2;
	localparam integer NP2L1 = LINE_BYTES / 16;

	/* Named synchronous reset net so asic-lint excludes it from data fanout checks */
	(* keep = "true" *) wire rst_sync = !rst_n;

	/*
	 * STATE (design §2.3): FIRST_INSTANCE 0x027, ATTR[k]_BASE 0x030 + 2k,
	 * ATTR[k]_DESC 0x031 + 2k, ATTR_DST[k] 0x1C0 + k, ATTR_LIMIT[k] 0x1D0 + k.
	 * Buffer st_wdata, st_we, and st_idx so every net has fanout <= 16.
	 */
	reg [31:0] s_finst;
	reg [31:0] a_base [0:15];
	reg [31:0] a_base_hi [0:15];
	reg [20:0] a_desc [0:15];	/* DESC[20:0]: stride, format, per-instance */
	reg [7:0]  a_div  [0:15];	/* DESC[31:24] */
	reg [15:0] en;
	reg [7:0]  a_vk   [0:15];	/* ATTR_DST[31:24]: the VkFormat, 0 = DESC[19:16] */
	reg [31:0] a_lim  [0:15];

	wire [31:0] st_wd_base;
	wire [31:0] st_wd_desc;
	wire [7:0]  st_wd_vk;
	wire [31:0] st_wd_lim;
	wire [3:0]  st_we_b;
	wire [8:0]  st_idx_b [0:3];

	genvar gb, gc;
	generate
		for (gb = 0; gb < 32; gb = gb + 1) begin : g_wd_buf32
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_wb  (.O(st_wd_base[gb]), .I0(st_wdata[gb]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_wd  (.O(st_wd_desc[gb]), .I0(st_wdata[gb]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_wl  (.O(st_wd_lim[gb]),  .I0(st_wdata[gb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign st_wd_base[gb] = st_wdata[gb];
			assign st_wd_desc[gb] = st_wdata[gb];
			assign st_wd_lim[gb] = st_wdata[gb];
`else
			assign st_wd_base[gb] = st_wdata[gb];
			assign st_wd_desc[gb] = st_wdata[gb];
			assign st_wd_lim[gb]  = st_wdata[gb];
`endif
		end
		for (gb = 0; gb < 8; gb = gb + 1) begin : g_wd_buf8
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_wvk (.O(st_wd_vk[gb]),   .I0(st_wdata[24 + gb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign st_wd_vk[gb] = st_wdata[24 + gb];
`else
			assign st_wd_vk[gb]   = st_wdata[24 + gb];
`endif
		end
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_st_ctrl_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_swe (.O(st_we_b[gb]), .I0(st_we));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign st_we_b[gb] = st_we;
`else
			assign st_we_b[gb] = st_we;
`endif
			for (gc = 0; gc < 9; gc = gc + 1) begin : g_idx
`ifdef SYNTH_KINTEX7
				(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
				LUT1 #(.INIT(2'b10)) u_si (.O(st_idx_b[gb][gc]), .I0(st_idx[gc]));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign st_idx_b[gb][gc] = st_idx[gc];
`else
				assign st_idx_b[gb][gc] = st_idx[gc];
`endif
			end
		end
	endgenerate

	(* keep = "true" *) wire [5:0] wd_nz_c;
	assign wd_nz_c[0] = |st_wdata[5:0];
	assign wd_nz_c[1] = |st_wdata[11:6];
	assign wd_nz_c[2] = |st_wdata[17:12];
	assign wd_nz_c[3] = |st_wdata[23:18];
	assign wd_nz_c[4] = |st_wdata[29:24];
	assign wd_nz_c[5] = |st_wdata[31:30];
	wire wdata_nz = |wd_nz_c;

	wire we_finst = st_we && (st_idx == GHCI_S_FIRST_INSTANCE);
	wire [1:0] we_finst_b;

	wire [15:0] we_base_lo, we_base_hi;
	wire [15:0] we_desc_lo, we_desc_hi;
	wire [15:0] we_dst;
	wire [15:0] we_lim_lo, we_lim_hi;

`ifdef SYNTH_KINTEX7
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
	LUT1 #(.INIT(2'b10)) u_wf0 (.O(we_finst_b[0]), .I0(we_finst));
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
	LUT1 #(.INIT(2'b10)) u_wf1 (.O(we_finst_b[1]), .I0(we_finst));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign we_finst_b[0] = we_finst;
	assign we_finst_b[1] = we_finst;
`else
	assign we_finst_b[0] = we_finst;
	assign we_finst_b[1] = we_finst;
`endif

	generate
		for (gb = 0; gb < 16; gb = gb + 1) begin : g_attr_we
			localparam integer B = gb / 4;
			wire s_attr_g = (st_idx_b[B][8:4] == 5'h03) || (st_idx_b[B][8:4] == 5'h04);
			wire [3:0] attr_k_g = {!st_idx_b[B][4], st_idx_b[B][3:1]};
			wire wb = st_we_b[B] && s_attr_g && !st_idx_b[B][0] && (attr_k_g == gb[3:0]);
			wire wd = st_we_b[B] && s_attr_g &&  st_idx_b[B][0] && (attr_k_g == gb[3:0]);
			wire ws = st_we_b[B] && (st_idx_b[B][8:4] == GHCI_S_ATTR_DST[8:4])   && (st_idx_b[B][3:0] == gb[3:0]);
			wire wl = st_we_b[B] && (st_idx_b[B][8:4] == GHCI_S_ATTR_LIMIT[8:4]) && (st_idx_b[B][3:0] == gb[3:0]);
			assign we_dst[gb] = ws;
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_wbl (.O(we_base_lo[gb]), .I0(wb));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_wbh (.O(we_base_hi[gb]), .I0(wb));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_wdl (.O(we_desc_lo[gb]), .I0(wd));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_wdh (.O(we_desc_hi[gb]), .I0(wd));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_wll (.O(we_lim_lo[gb]),  .I0(wl));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_wlh (.O(we_lim_hi[gb]),  .I0(wl));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign we_base_lo[gb] = wb;
			assign we_base_hi[gb] = wb;
			assign we_desc_lo[gb] = wd;
			assign we_desc_hi[gb] = wd;
			assign we_lim_lo[gb] = wl;
			assign we_lim_hi[gb] = wl;
`else
			assign we_base_lo[gb] = wb;
			assign we_base_hi[gb] = wb;
			assign we_desc_lo[gb] = wd;
			assign we_desc_hi[gb] = wd;
			assign we_lim_lo[gb]  = wl;
			assign we_lim_hi[gb]  = wl;
`endif
		end
	endgenerate

	integer i;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			s_finst <= 32'd0;
			en <= 16'd0;
			for (i = 0; i < 16; i = i + 1) begin
				a_base[i] <= 32'd0;
				a_base_hi[i] <= 32'd0;
				a_desc[i] <= 21'd0;
				a_div[i]  <= 8'd0;
				a_vk[i]   <= 8'd0;
				a_lim[i]  <= 32'd0;
			end
		end else begin
			if (we_finst_b[0]) s_finst[15:0]  <= st_wdata[15:0];
			if (we_finst_b[1]) s_finst[31:16] <= st_wdata[31:16];
			if (st_we && (st_idx[8:4] == GHCI_S_ATTR_BASE_HI[8:4]))
				a_base_hi[st_idx[3:0]] <= st_wdata;
			for (i = 0; i < 16; i = i + 1) begin
				if (we_base_lo[i]) a_base[i][15:0]  <= st_wd_base[15:0];
				if (we_base_hi[i]) a_base[i][31:16] <= st_wd_base[31:16];
				if (we_desc_lo[i]) a_desc[i][15:0]  <= st_wd_desc[15:0];
				if (we_desc_hi[i]) begin
					a_desc[i][20:16] <= st_wd_desc[20:16];
					a_div[i]         <= st_wd_desc[31:24];
				end
				if (we_dst[i]) begin
					en[i]   <= wdata_nz;
					a_vk[i] <= st_wd_vk;
				end
				if (we_lim_lo[i])  a_lim[i][15:0]   <= st_wd_lim[15:0];
				if (we_lim_hi[i])  a_lim[i][31:16]  <= st_wd_lim[31:16];
			end
		end
	end

	/* 2-LUT 16-bit lowest-bit priority encoder */
	function [3:0] prio16;
		input [15:0] m;
		reg [3:0] g_nz;
		reg [1:0] hi;
		reg [3:0] sub;
		reg [1:0] lo;
		begin
			g_nz[0] = |m[3:0];
			g_nz[1] = |m[7:4];
			g_nz[2] = |m[11:8];
			g_nz[3] = |m[15:12];
			if (g_nz[0])      hi = 2'd0;
			else if (g_nz[1]) hi = 2'd1;
			else if (g_nz[2]) hi = 2'd2;
			else              hi = 2'd3;
			case (hi)
			2'd0: sub = m[3:0];
			2'd1: sub = m[7:4];
			2'd2: sub = m[11:8];
			2'd3: sub = m[15:12];
			endcase
			if (sub[0])      lo = 2'd0;
			else if (sub[1]) lo = 2'd1;
			else if (sub[2]) lo = 2'd2;
			else             lo = 2'd3;
			prio16 = {hi, lo};
		end
	endfunction

	/* 4-to-16 one-hot decoder (constant LUT mapping, 0 arithmetic operators) */
	function [15:0] dec16;
		input [3:0] in;
		begin
			case (in)
			4'd0:  dec16 = 16'h0001;
			4'd1:  dec16 = 16'h0002;
			4'd2:  dec16 = 16'h0004;
			4'd3:  dec16 = 16'h0008;
			4'd4:  dec16 = 16'h0010;
			4'd5:  dec16 = 16'h0020;
			4'd6:  dec16 = 16'h0040;
			4'd7:  dec16 = 16'h0080;
			4'd8:  dec16 = 16'h0100;
			4'd9:  dec16 = 16'h0200;
			4'd10: dec16 = 16'h0400;
			4'd11: dec16 = 16'h0800;
			4'd12: dec16 = 16'h1000;
			4'd13: dec16 = 16'h2000;
			4'd14: dec16 = 16'h4000;
			default: dec16 = 16'h8000;
			endcase
		end
	endfunction

	/* One-hot FSM state registers */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg st_is_idle;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg st_is_idle_rdy;
	reg st_is_attr1;
	reg st_is_attr2;
	reg st_is_elem;
	reg st_is_div;
	reg st_is_div_add;
	reg st_is_mul1;
	reg st_is_mul2;
	reg st_is_mul3;
	reg st_is_mul4;
	reg st_is_addr;
	reg st_is_oob;
	reg st_is_tag;
	reg st_is_plan1;
	reg st_is_plan2;
	reg st_is_req;
	reg st_is_data;
	reg st_is_rd;
	reg st_is_sh1;
	(* KEEP = "TRUE", equivalent_register_removal = "no" *) reg st_is_sh1_b;
	reg st_is_sh2;
	reg st_is_sh3;
	reg st_is_emit;
	reg st_is_none;

	/* The vertex */
	reg [31:0] v_idx, v_inst;
	reg [4:0]  v_lane;
	reg        v_last;
	reg [15:0] rem;
	reg [15:0] rem_next_r;
	reg        rem_next_z_r;
	reg [3:0]  k_r;
	(* KEEP = "TRUE", equivalent_register_removal = "no" *) reg [1:0]  k_r_b;
	(* KEEP = "TRUE", equivalent_register_removal = "no" *) reg [31:0] k_r_stag_vec;
	reg [3:0]  next_k_r;

	/*
	 * 2-level LUT1 buffer tree for k_r[3:0]:
	 * Level 1: 8 LUT1s per bit of k_r[1:0] (driven by k_r/k_r_b FFs), 1 LUT1 per bit of k_r[3:2]
	 * Level 2: 36 LUT1s per bit of k_r[1:0] (k_lo_b[0..35], each fanout <= 16),
	 *          7 LUT1s per bit of k_r[3:2]  (k_hi_b[0..6],  each fanout <= 16).
	 */
	wire [1:0] k_lo_l1 [0:7];
	wire [1:0] k_hi_l1;
	wire [1:0] k_lo_b  [0:35];
	wire [1:0] k_hi_b  [0:6];

	generate
		for (gb = 0; gb < 8; gb = gb + 1) begin : g_klo_l1
			wire kl0_s0 = (gb < 4) ? k_r[0] : k_r_b[0];
			wire kl0_s1 = (gb < 4) ? k_r[1] : k_r_b[1];
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_kl1_0 (.O(k_lo_l1[gb][0]), .I0(kl0_s0));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_kl1_1 (.O(k_lo_l1[gb][1]), .I0(kl0_s1));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign k_lo_l1[gb][0] = kl0_s0;
			assign k_lo_l1[gb][1] = kl0_s1;
`else
			assign k_lo_l1[gb] = {kl0_s1, kl0_s0};
`endif
		end
`ifdef SYNTH_KINTEX7
		(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
		LUT1 #(.INIT(2'b10)) u_kh1_0 (.O(k_hi_l1[0]), .I0(k_r[2]));
		(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
		LUT1 #(.INIT(2'b10)) u_kh1_1 (.O(k_hi_l1[1]), .I0(k_r[3]));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign k_hi_l1[0] = k_r[2];
		assign k_hi_l1[1] = k_r[3];
`else
		assign k_hi_l1 = k_r[3:2];
`endif
		for (gb = 0; gb < 36; gb = gb + 1) begin : g_klo_l2
			localparam integer L1G = gb / 8;
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_kl2_0 (.O(k_lo_b[gb][0]), .I0(k_lo_l1[L1G][0]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_kl2_1 (.O(k_lo_b[gb][1]), .I0(k_lo_l1[L1G][1]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign k_lo_b[gb][0] = k_lo_l1[L1G][0];
			assign k_lo_b[gb][1] = k_lo_l1[L1G][1];
`else
			assign k_lo_b[gb] = k_lo_l1[L1G];
`endif
		end
		for (gb = 0; gb < 7; gb = gb + 1) begin : g_khi_l2
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_kh2_0 (.O(k_hi_b[gb][0]), .I0(k_hi_l1[0]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_kh2_1 (.O(k_hi_b[gb][1]), .I0(k_hi_l1[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign k_hi_b[gb][0] = k_hi_l1[0];
			assign k_hi_b[gb][1] = k_hi_l1[1];
`else
			assign k_hi_b[gb] = k_hi_l1;
`endif
		end
	endgenerate

	/* Stage 1 attribute mux registers (4 groups, free-running to avoid 404-load CE/R) */
	reg [31:0] grp_base [0:3];
	reg [20:0] grp_desc [0:3];
	reg [7:0]  grp_div  [0:3];
	reg [7:0]  grp_vk   [0:3];
	reg [31:0] grp_lim  [0:3];

	/* Stage 2 selected attribute registers */
	reg [31:0] cur_base;
	reg [31:0] cur_base_hi;
	reg [15:0] cur_stride;
	reg [3:0]  cur_fmt;
	reg        cur_per_inst;
	reg [7:0]  cur_div;
	reg [7:0]  cur_vk;
	reg [31:0] cur_lim;

	/* Format size registers */
	wire [67:0] vk_inf = atg_fmt_info(cur_vk);
	reg [4:0]  cur_vk_sz_r;
	reg        cur_vk_nz_r;
	reg [4:0]  cur_fmt_sz_r;
	reg [4:0]  cur_size;

	/* Per-instance element & 32-by-8 restoring divider */
	wire [31:0] num_w;
	wire [31:0] el_memo_w;
	wire [31:0] el_div_w;
	wire num_bo_unused, elm_co_unused, eld_co_unused;
	reg [31:0] num_r;
	reg [31:0] el_memo_r;
	reg        m_v;
	reg [31:0] m_num, m_q;
	reg [7:0]  m_div;
	reg        memo_hit_r;
	reg        div_bypass_r;

	am_sub #(.W(32)) u_nsub (.a(v_inst),  .b(s_finst), .bi(1'b0), .d(num_w),     .bo(num_bo_unused));
	am_add #(.W(32)) u_elm  (.a(s_finst), .b(m_q),     .ci(1'b0), .s(el_memo_w), .co(elm_co_unused));

	reg [7:0]  div_rem;
	reg [31:0] div_quo;
	reg [4:0]  div_cnt;
	wire [8:0] div_diff;
	wire       div_borrow;
	wire [4:0] div_cnt_next;
	wire       div_cnt_bo_unused;
	am_sub #(.W(9)) u_div_sub (.a({div_rem, div_quo[31]}), .b({1'b0, cur_div}), .bi(1'b0), .d(div_diff), .bo(div_borrow));
	am_sub #(.W(5)) u_div_cnt (.a(div_cnt), .b(5'd0), .bi(1'b1), .d(div_cnt_next), .bo(div_cnt_bo_unused));
	am_add #(.W(32)) u_eld    (.a(s_finst), .b(div_quo), .ci(1'b0), .s(el_div_w), .co(eld_co_unused));

	/* 6-chunk carry-free equality for m_num == num_r */
	(* keep = "true" *) wire [5:0] m_eq_c;
	assign m_eq_c[0] = (m_num[5:0]   == num_r[5:0]);
	assign m_eq_c[1] = (m_num[11:6]  == num_r[11:6]);
	assign m_eq_c[2] = (m_num[17:12] == num_r[17:12]);
	assign m_eq_c[3] = (m_num[23:18] == num_r[23:18]);
	assign m_eq_c[4] = (m_num[29:24] == num_r[29:24]);
	assign m_eq_c[5] = (m_num[31:30] == num_r[31:30]);
	wire memo_num_eq_w = &m_eq_c;

	/* Multiplier (LAT=3) and Address / Bound */
	(* max_fanout = 16 *) reg [31:0] elem;
	wire [47:0] el_x;
	reg [47:0] boff;
	reg [31:0] addr;
	reg [31:0] bend32_r;
	reg        boff_hi_nz_r;
	reg        oob_r;

	am_mul #(.AW(32), .BW(16), .SIGNED(0), .LAT(3)) ml (
		.clk(clk), .en(1'b1), .a(elem), .b(cur_stride), .p(el_x)
	);

	wire [31:0] ad_s;
	wire [31:0] bend32_s;
	wire        lim_lt_bend;
	wire ad_co, bnd_co_unused;
	am_add #(.W(32)) ad    (.a(cur_base),          .b(boff[31:0]),          .ci(1'b0), .s(ad_s),     .co(ad_co));
	am_add #(.W(32)) u_bnd (.a({1'b0, boff[30:0]}), .b({27'd0, cur_size}),  .ci(1'b0), .s(bend32_s), .co(bnd_co_unused));
`ifdef MUT_ATTR_LIMIT_GE
	localparam LIM_BI = 1'b1;
`else
	localparam LIM_BI = 1'b0;
`endif
	/* 8-chunk parallel comparator for cur_lim[30:0] < bend32_r[30:0] (+1 if LIM_BI) */
	wire [7:0] lim_neq, lim_nlt;
	wire [31:0] lim_a32 = {1'b0, cur_lim[30:0]};
	wire [31:0] lim_b32 = {1'b0, bend32_r[30:0]};
	genvar glc;
	generate
	for (glc = 0; glc < 8; glc = glc + 1) begin : g_lim_cmp
		wire [3:0] la = lim_a32[glc*4 +: 4];
		wire [3:0] lb = lim_b32[glc*4 +: 4];
		wire [3:0] lx = ~(la ^ lb);
		assign lim_neq[glc] = &lx;
		assign lim_nlt[glc] = (!la[3] && lb[3]) ||
		                      (lx[3] && !la[2] && lb[2]) ||
		                      (lx[3] && lx[2] && !la[1] && lb[1]) ||
		                      (lx[3] && lx[2] && lx[1] && !la[0] && lb[0]);
	end
	endgenerate
	wire [3:0] lim_peq, lim_plt;
	assign lim_peq[0] = lim_neq[1] && lim_neq[0];
	assign lim_peq[1] = lim_neq[3] && lim_neq[2];
	assign lim_peq[2] = lim_neq[5] && lim_neq[4];
	assign lim_peq[3] = lim_neq[7] && lim_neq[6];
	assign lim_plt[0] = lim_nlt[1] || (lim_neq[1] && (lim_nlt[0] || (LIM_BI && lim_neq[0])));
	assign lim_plt[1] = lim_nlt[3] || (lim_neq[3] && lim_nlt[2]);
	assign lim_plt[2] = lim_nlt[5] || (lim_neq[5] && lim_nlt[4]);
	assign lim_plt[3] = lim_nlt[7] || (lim_neq[7] && lim_nlt[6]);
	wire lim_qeq_lo = lim_peq[1] && lim_peq[0];
	wire lim_qeq_hi = lim_peq[3] && lim_peq[2];
	wire lim_qlt_lo = lim_plt[1] || (lim_peq[1] && lim_plt[0]);
	wire lim_qlt_hi = lim_plt[3] || (lim_peq[3] && lim_plt[2]);
	assign lim_lt_bend = lim_qlt_hi || (lim_qeq_hi && lim_qlt_lo);
	wire unused_lim_qeq_lo = lim_qeq_lo;

	(* keep = "true" *) wire [2:0] boff_hi_c;
	assign boff_hi_c[0] = |boff[36:31];
	assign boff_hi_c[1] = |boff[42:37];
	assign boff_hi_c[2] = |boff[47:43];
	wire boff_hi_nz_w = |boff_hi_c;

	/* Line addresses and xline check */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [LA_W-1:0] l1_r0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [LA_W-1:0] l1_r1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [LA_W-1:0] l2_r0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [LA_W-1:0] l2_r1;
	reg [LINE_SHIFT-1:0] off_r;
	reg xline_r;

	/* Upper bits of off_r for Stage 1 of byte aligner */
	wire [2:0] off_hi;
	generate
		if (LINE_SHIFT == 5) begin : g_off_hi_5
			assign off_hi = {1'b0, off_r[4:3]};
		end else begin : g_off_hi_6
			assign off_hi = off_r[5:3];
		end
	endgenerate

	/* LUT1 buffers for off_r into sh1_r, sh2_r, af_raw_r (fanout <= 16) */
	wire [2:0] off_hi_b [0:23];
	wire [1:0] off_21_b [0:8];
	wire       off_0_b  [0:7];
	generate
		for (gb = 0; gb < 24; gb = gb + 1) begin : g_offhi_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_oh0 (.O(off_hi_b[gb][0]), .I0(off_hi[0]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_oh1 (.O(off_hi_b[gb][1]), .I0(off_hi[1]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_oh2 (.O(off_hi_b[gb][2]), .I0(off_hi[2]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign off_hi_b[gb][0] = off_hi[0];
			assign off_hi_b[gb][1] = off_hi[1];
			assign off_hi_b[gb][2] = off_hi[2];
`else
			assign off_hi_b[gb] = off_hi;
`endif
		end
		for (gb = 0; gb < 9; gb = gb + 1) begin : g_off21_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_o21_0 (.O(off_21_b[gb][0]), .I0(off_r[1]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_o21_1 (.O(off_21_b[gb][1]), .I0(off_r[2]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign off_21_b[gb][0] = off_r[1];
			assign off_21_b[gb][1] = off_r[2];
`else
			assign off_21_b[gb] = off_r[2:1];
`endif
		end
		for (gb = 0; gb < 8; gb = gb + 1) begin : g_off0_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_o0 (.O(off_0_b[gb]), .I0(off_r[0]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign off_0_b[gb] = off_r[0];
`else
			assign off_0_b[gb] = off_r[0];
`endif
		end
	endgenerate

	wire [LA_W-1:0] l2_w;
	wire [LINE_SHIFT:0] osum_w;
	wire l2_co_unused, osum_co_unused;
	reg addr_hi_cy;
	wire [31:0] cur_base_hi_p1;
	wire cb_p1_co_unused;
	am_add #(.W(32)) u_cb_p1 (.a(cur_base_hi), .b(32'd0), .ci(1'b1), .s(cur_base_hi_p1), .co(cb_p1_co_unused));
	wire [63:0] addr_ext = {addr_hi_cy ? cur_base_hi_p1 : cur_base_hi, addr};
	am_add #(.W(LA_W)) nl (.a(addr_ext[ADDR_W-1:LINE_SHIFT]), .b({LA_W{1'b0}}), .ci(1'b1), .s(l2_w), .co(l2_co_unused));
	am_add #(.W(LINE_SHIFT + 1)) os (.a({1'b0, addr[LINE_SHIFT-1:0]}), .b({{(LINE_SHIFT-4){1'b0}}, cur_size}),
		.ci(1'b0), .s(osum_w), .co(osum_co_unused));
	wire xline_w = osum_w[LINE_SHIFT] && (osum_w[LINE_SHIFT-1:0] != {LINE_SHIFT{1'b0}});

	/*
	 * Multi-stream line buffer (Phase 032):
	 * 4 streams (s = k_r[1:0]), 8 entries per stream (32 entries total).
	 * Data stored in 32 slices of 8-bit x 32-entry Distributed RAMs with
	 * dedicated per-slice registered addresses and outputs (Rule 4 & Rule 2).
	 */
	reg [LA_W-1:0] s_tag [0:31];
	reg [31:0]     s_val;
	reg [31:0]     s_pnd;
	reg [2:0]      s_rr [0:3];

	/* Stream-local latched tags & valid/pending masks */
	reg [LA_W-1:0] cur_stag [0:7];
	reg [7:0]      s_val_8_r;
	reg [7:0]      s_pnd_8_r;
	reg [2:0]      rr0_r;

	/* Buffered s_stream copies for cur_stag[0..7] 4:1 muxes (14 bits per buffer <= 16) */
	wire [1:0] s_stream = k_r[1:0];
	wire [1:0] s_str_stag_b [0:15];
	generate
		for (gb = 0; gb < 16; gb = gb + 1) begin : g_str_stag_buf
			assign s_str_stag_b[gb] = k_r_stag_vec[gb*2 +: 2];
		end
	endgenerate

	/* Tag match results (latched in ST_TAG) */
	localparam integer STAG_CHUNKS = (LA_W + 2) / 3;
	localparam integer STAG_CMP_W = STAG_CHUNKS * 3;
	wire [7:0] tag_m1_8_w, tag_m2_8_w;
	generate
		for (gb = 0; gb < 8; gb = gb + 1) begin : g_stag_cmp
			wire [LA_W-1:0] ref_l1 = (gb < 4) ? l1_r0 : l1_r1;
			wire [LA_W-1:0] ref_l2 = (gb < 4) ? l2_r0 : l2_r1;
			wire [63:0] cur_stag_pad = {{(64-LA_W){1'b0}}, cur_stag[gb]};
			wire [63:0] ref_l1_pad = {{(64-LA_W){1'b0}}, ref_l1};
			wire [63:0] ref_l2_pad = {{(64-LA_W){1'b0}}, ref_l2};
			wire [STAG_CMP_W-1:0] cur_stag_ext = cur_stag_pad[STAG_CMP_W-1:0];
			wire [STAG_CMP_W-1:0] ref_l1_ext = ref_l1_pad[STAG_CMP_W-1:0];
			wire [STAG_CMP_W-1:0] ref_l2_ext = ref_l2_pad[STAG_CMP_W-1:0];
			(* keep = "true" *) wire [STAG_CHUNKS-1:0] c1_p;
			(* keep = "true" *) wire [STAG_CHUNKS-1:0] c2_p;
			genvar gp;
			for (gp = 0; gp < STAG_CHUNKS; gp = gp + 1) begin : g_p
				assign c1_p[gp] = (cur_stag_ext[3*gp +: 3] == ref_l1_ext[3*gp +: 3]);
				assign c2_p[gp] = (cur_stag_ext[3*gp +: 3] == ref_l2_ext[3*gp +: 3]);
			end
			(* keep = "true" *) wire m1_lo = &c1_p[STAG_CHUNKS/2-1:0];
			(* keep = "true" *) wire m1_hi = &c1_p[STAG_CHUNKS-1:STAG_CHUNKS/2];
			(* keep = "true" *) wire m2_lo = &c2_p[STAG_CHUNKS/2-1:0];
			(* keep = "true" *) wire m2_hi = &c2_p[STAG_CHUNKS-1:STAG_CHUNKS/2];
			assign tag_m1_8_w[gb] = m1_lo && m1_hi;
			assign tag_m2_8_w[gb] = m2_lo && m2_hi;
		end
	endgenerate

	reg [7:0] hit1_mask_r, pnd1_mask_r, hit2_mask_r, pnd2_mask_r, free_mask_r;


	function [7:0] dec8;
		input [2:0] idx;
		case (idx)
		3'd0: dec8 = 8'b00000001;
		3'd1: dec8 = 8'b00000010;
		3'd2: dec8 = 8'b00000100;
		3'd3: dec8 = 8'b00001000;
		3'd4: dec8 = 8'b00010000;
		3'd5: dec8 = 8'b00100000;
		3'd6: dec8 = 8'b01000000;
		3'd7: dec8 = 8'b10000000;
		default: dec8 = 8'b00000000;
		endcase
	endfunction

	function [2:0] prio8;
		input [7:0] m;
		casez (m)
		8'b???????1: prio8 = 3'd0;
		8'b??????10: prio8 = 3'd1;
		8'b?????100: prio8 = 3'd2;
		8'b????1000: prio8 = 3'd3;
		8'b???10000: prio8 = 3'd4;
		8'b??100000: prio8 = 3'd5;
		8'b?1000000: prio8 = 3'd6;
		8'b10000000: prio8 = 3'd7;
		default: prio8 = 3'd0;
		endcase
	endfunction

	function [2:0] prio8_hi;
		input [7:0] m;
		casez (m)
		8'b1???????: prio8_hi = 3'd7;
		8'b01??????: prio8_hi = 3'd6;
		8'b001?????: prio8_hi = 3'd5;
		8'b0001????: prio8_hi = 3'd4;
		8'b00001???: prio8_hi = 3'd3;
		8'b000001??: prio8_hi = 3'd2;
		8'b0000001?: prio8_hi = 3'd1;
		8'b00000001: prio8_hi = 3'd0;
		default: prio8_hi = 3'd0;
		endcase
	endfunction

	/*
	 * Plan stage 1 -> stage 2 registers:
	 * Note: free_mask_r = ~(s_val_8_r | s_pnd_8_r) is strictly disjoint from
	 * hp1_w and hp2_w (which are subsets of s_val_8_r | s_pnd_8_r).
	 * Therefore free_mask_r never collides with m1_idx_w or m2_idx_w!
	 * In ST_PLAN1 we precompute the lowest free slot (f1_idx_w = prio8(free_mask_r), 2 LUTs)
	 * and highest free slot (f2_idx_w = prio8_hi(free_mask_r), 2 LUTs).
	 * Free mask has >= 2 free slots iff f1_idx_r != f2_idx_r!
	 */
	(* keep = "true" *) wire [7:0] hp1_w = hit1_mask_r | pnd1_mask_r;
	(* keep = "true" *) wire [7:0] hp2_w = hit2_mask_r | pnd2_mask_r;
	wire       match1_w = |hp1_w;
	wire [2:0] m1_idx_w = prio8(hp1_w);
	wire       match2_w = |hp2_w;
	wire [2:0] m2_idx_w = prio8(hp2_w);

	wire [2:0] f1_idx_w = prio8(free_mask_r);
	wire       f1_v_w   = |free_mask_r;
	wire [2:0] f2_idx_w = prio8_hi(free_mask_r);

	reg        h1_hit_r, p1_pnd_r, h2_hit_r, p2_pnd_r;
	reg        match1_r, match2_r;
	reg [2:0]  m1_idx_r, m2_idx_r;
	reg        f1_v_r;
	reg [2:0]  f1_idx_r, f2_idx_r;

	wire [2:0] rr0_b;
`ifdef SYNTH_KINTEX7
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
	LUT1 #(.INIT(2'b10)) u_rr0_0 (.O(rr0_b[0]), .I0(rr0_r[0]));
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
	LUT1 #(.INIT(2'b10)) u_rr0_1 (.O(rr0_b[1]), .I0(rr0_r[1]));
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
	LUT1 #(.INIT(2'b10)) u_rr0_2 (.O(rr0_b[2]), .I0(rr0_r[2]));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign rr0_b[0] = rr0_r[0];
	assign rr0_b[1] = rr0_r[1];
	assign rr0_b[2] = rr0_r[2];
`else
	assign rr0_b = rr0_r;
`endif

	wire       f2_v_r = (f1_idx_r != f2_idx_r);
	wire [2:0] rr1_w;
	wire       rr1_co_unused;
	am_add #(.W(3)) u_inc_rr0 (
		.a(rr0_b),
		.b(3'd1),
		.ci(1'b0),
		.s(rr1_w),
		.co(rr1_co_unused)
	);
	(* keep = "true" *) wire vic1_avoid = match2_r && (rr0_b == m2_idx_r);
	wire [2:0] vic1_w = vic1_avoid ? rr1_w : rr0_b;

	(* keep = "true" *) wire [2:0] avoid2_idx = match1_r ? m1_idx_r : f1_idx_r;
	(* keep = "true" *) wire vic2_use_rr1 = (!match1_r && !f1_v_r) || (rr0_b == avoid2_idx);
	wire [2:0] vic2_w = vic2_use_rr1 ? rr1_w : rr0_b;

	(* keep = "true" *) wire [2:0] sel1_calc = match1_r ? m1_idx_r : (f1_v_r ? f1_idx_r : vic1_w);
	(* keep = "true" *) wire [2:0] sel2_calc = match2_r ? m2_idx_r :
		((match1_r && f1_v_r)  ? f1_idx_r :
		((!match1_r && f2_v_r) ? f2_idx_r : vic2_w));

	reg [2:0] sel1, sel2;
	reg       miss1, miss2;

	/* AMB Request / Response */
	reg            rq_pend;
	reg [7:0]      rq_tag;
	reg [LA_W-1:0] rq_line;
	(* keep = "true" *) reg rq_pend_ext;
	assign req_valid = rq_pend_ext;
	assign req_write = 1'b0;
	assign req_line  = rq_line;
	assign req_be    = {LINE_BYTES{1'b0}};
	assign req_wdata = {LB{1'b0}};
	assign req_tag   = rq_tag;

	wire rd_rsp = rsp_valid && !rsp_write;
	wire [4:0] rsp_idx = rsp_tag[4:0];
	reg        rsp_done_r;
	reg [4:0]  rsp_done_idx_r;
	wire [NPG-1:0] rsp_err_b;
	(* keep = "true" *) wire [NP2L1-1:0] rsp_err_l1;
`ifdef SYNTH_KINTEX7
	generate
		for (gb = 0; gb < NP2L1; gb = gb + 1) begin : g_rsperr_l1
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_rel1 (.O(rsp_err_l1[gb]), .I0(rsp_error));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	generate
		for (gb = 0; gb < NP2L1; gb = gb + 1) begin : g_rsperr_l1
			assign rsp_err_l1[gb] = rsp_error;
		end
	endgenerate
`else
	assign rsp_err_l1 = {NP2L1{rsp_error}};
`endif

	generate
		for (gb = 0; gb < NPG; gb = gb + 1) begin : g_rsperr_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_reb (.O(rsp_err_b[gb]), .I0(rsp_err_l1[gb / 8]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign rsp_err_b[gb] = rsp_err_l1[gb / 8];
`else
			assign rsp_err_b[gb] = rsp_err_l1[gb / 8];
`endif
		end
	endgenerate

	/*
	 * LINE_BYTES slices of 8-bit x 32-entry Distributed RAM for s_dat[0:31].
	 * Grouped into NBANKS banks of 8 slices. Each 8-bit slice has its own registered
	 * write/read addresses (separate waddr1_r/we1_r for mem1 and waddr2_r/we2_r
	 * for mem2 so RAM pin fanout is <= 12) and registered data outputs (Rule 4).
	 */
	wire [LB-1:0] pair_lo;
	wire [LB-1:0] pair_hi;
	(* keep = "true" *) wire [NBANKS-1:0] rd_rsp_bank_b;
	wire [4:0]   rsp_idx_bank_b [0:NBANKS-1];
	(* keep = "true" *) wire [NP2L1-1:0]  p2_l1;
	(* keep = "true" *) wire [NPG-1:0]    p2_ce_b;
	wire [2:0]   sel1_bank_b [0:NBANKS-1];
	wire [2:0]   sel2_bank_b [0:NBANKS-1];
	wire [1:0]   sstr_bank_b [0:NBANKS-1];

	generate
`ifdef SYNTH_KINTEX7
		for (gb = 0; gb < NP2L1; gb = gb + 1) begin : g_p2l1_buf
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_p2l1 (.O(p2_l1[gb]), .I0(st_is_plan2));
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		for (gb = 0; gb < NP2L1; gb = gb + 1) begin : g_p2l1_buf
			assign p2_l1[gb] = st_is_plan2;
		end
`else
		assign p2_l1 = {NP2L1{st_is_plan2}};
`endif
		for (gb = 0; gb < NBANKS; gb = gb + 1) begin : g_ram_bank_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_rdr (.O(rd_rsp_bank_b[gb]), .I0(rd_rsp));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_s1_0 (.O(sel1_bank_b[gb][0]), .I0(sel1_calc[0]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_s1_1 (.O(sel1_bank_b[gb][1]), .I0(sel1_calc[1]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_s1_2 (.O(sel1_bank_b[gb][2]), .I0(sel1_calc[2]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_s2_0 (.O(sel2_bank_b[gb][0]), .I0(sel2_calc[0]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_s2_1 (.O(sel2_bank_b[gb][1]), .I0(sel2_calc[1]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_s2_2 (.O(sel2_bank_b[gb][2]), .I0(sel2_calc[2]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_ss_0 (.O(sstr_bank_b[gb][0]), .I0(k_lo_l1[gb][0]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_ss_1 (.O(sstr_bank_b[gb][1]), .I0(k_lo_l1[gb][1]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign rd_rsp_bank_b[gb] = rd_rsp;
			assign sel1_bank_b[gb][0] = sel1_calc[0];
			assign sel1_bank_b[gb][1] = sel1_calc[1];
			assign sel1_bank_b[gb][2] = sel1_calc[2];
			assign sel2_bank_b[gb][0] = sel2_calc[0];
			assign sel2_bank_b[gb][1] = sel2_calc[1];
			assign sel2_bank_b[gb][2] = sel2_calc[2];
			assign sstr_bank_b[gb][0] = k_lo_l1[gb][0];
			assign sstr_bank_b[gb][1] = k_lo_l1[gb][1];
`else
			assign rd_rsp_bank_b[gb] = rd_rsp;
			assign sel1_bank_b[gb]   = sel1_calc;
			assign sel2_bank_b[gb]   = sel2_calc;
			assign sstr_bank_b[gb]   = k_lo_l1[gb];
`endif
			for (gc = 0; gc < 5; gc = gc + 1) begin : g_ri
`ifdef SYNTH_KINTEX7
				(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
				LUT1 #(.INIT(2'b10)) u_ri (.O(rsp_idx_bank_b[gb][gc]), .I0(rsp_idx[gc]));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign rsp_idx_bank_b[gb][gc] = rsp_idx[gc];
`else
				assign rsp_idx_bank_b[gb][gc] = rsp_idx[gc];
`endif
			end
		end
		for (gb = 0; gb < NPG; gb = gb + 1) begin : g_p2_ce_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_p2c (.O(p2_ce_b[gb]), .I0(p2_l1[gb / 8]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign p2_ce_b[gb] = p2_l1[gb / 8];
`else
			assign p2_ce_b[gb] = p2_l1[gb / 8];
`endif
		end
		for (gb = 0; gb < LINE_BYTES; gb = gb + 1) begin : g_sdat_slice
			localparam integer BK = gb / 8;
			localparam integer PG = gb / 2;
			(* ram_style = "distributed" *) reg [7:0] mem1 [0:31];
			(* ram_style = "distributed" *) reg [7:0] mem2 [0:31];
`ifndef SYNTH_KINTEX_ULTRASCALE
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
			reg       we1_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
			reg       we2_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
			reg [4:0] waddr1_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
			reg [4:0] waddr2_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
			reg [7:0] wdata_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
			reg [4:0] raddr1_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
			reg [4:0] raddr2_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
			reg [7:0] dout1_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
			reg [7:0] dout2_r;

			always @(posedge clk) begin
				wdata_r <= rsp_err_b[PG] ? 8'd0 : rsp_rdata[8*gb +: 8];
			end

			always @(posedge clk or posedge rst_sync) begin
				if (rst_sync) begin
					we1_r    <= 1'b0;
					we2_r    <= 1'b0;
					waddr1_r <= 5'd0;
					waddr2_r <= 5'd0;
					raddr1_r <= 5'd0;
					raddr2_r <= 5'd0;
				end else begin
					we1_r    <= rd_rsp_bank_b[BK];
					we2_r    <= rd_rsp_bank_b[BK];
					waddr1_r <= rsp_idx_bank_b[BK];
					waddr2_r <= rsp_idx_bank_b[BK];
					if (p2_ce_b[PG]) begin
						raddr1_r <= {sstr_bank_b[BK], sel1_bank_b[BK]};
						raddr2_r <= {sstr_bank_b[BK], sel2_bank_b[BK]};
					end
				end
			end

			always @(posedge clk) begin
				if (we1_r)
					mem1[waddr1_r] <= wdata_r;
				if (we2_r)
					mem2[waddr2_r] <= wdata_r;
				dout1_r <= mem1[raddr1_r];
				dout2_r <= mem2[raddr2_r];
			end

			assign pair_lo[8*gb +: 8] = dout1_r;
			assign pair_hi[8*gb +: 8] = dout2_r;
		end
	endgenerate

	wire [2*LB-1:0] pair_full = {pair_hi, pair_lo};
	wire [1023:0]   pair_full_1024;
	generate
		if (LINE_BYTES == 32) begin : g_pfull_32
			assign pair_full_1024 = {{512{1'b0}}, pair_full};
		end else begin : g_pfull_64
			assign pair_full_1024 = pair_full;
		end
	endgenerate

	/* 3-stage pipelined byte aligner (1 LUT level per stage, fanout <= 16) */
	reg [191:0] sh1_r;
	reg [135:0] sh2_r;
	reg [127:0] af_raw_r;
	reg         af_valid_r;
	reg [3:0]   af_attr_r;
	reg [4:0]   af_lane_r;
	reg         af_oob_r;
	reg         af_last_r;

	assign vb_ready = st_is_idle_rdy;
	assign af_valid = af_valid_r;
	assign af_attr  = af_attr_r;
	assign af_lane  = af_lane_r;
	assign af_raw   = af_raw_r;
	assign af_oob   = af_oob_r;
	assign af_last  = af_last_r;
	assign busy     = !st_is_idle;

	/* Buffered CEs for wide registers */
	wire ce_v_in = st_is_idle && vb_valid;
	wire [6:0] ce_vin_b;
	wire [1:0] ce_num_b, ce_elm_b, ce_remn_b;
	wire [2:0] ce_attr2_b;
	wire [1:0] ce_cbase_b, ce_clim_b;
	wire [1:0] ce_divq_b, sel_divq_b;
	wire [3:0] ce_elem_b, sel_el0_b, sel_el1_b, sel_divadd_b;
	wire [2:0] ce_boff_b;
	wire [1:0] ce_addr_b, ce_bnd_b;
	wire [1:0] ce_l1_0_b, ce_l1_1_b, ce_l2_0_b, ce_l2_1_b, ce_oob_b;
	wire [2:0] ce_tmask_b;
	wire [1:0] ce_mnum_b, ce_mq_b;
	wire [1:0] ce_plan1_b;
	wire [23:0] ce_sh1_b;
	wire [8:0]  ce_sh2_b;
	wire [7:0]  ce_afraw_b, sel_af_zero_b;
	wire [3:0]  emit_take_b;

	wire elem_in_elem = st_is_elem && (div_bypass_r || memo_hit_r);
	wire ce_elem_all = elem_in_elem || st_is_div_add;
	wire sel_el_0 = st_is_div_add || (cur_per_inst && (cur_div != 8'd1));
	wire sel_el_1 = st_is_div_add || (cur_per_inst && (cur_div != 8'd0));
	wire ce_divq_all = (st_is_elem && !elem_in_elem) || st_is_div;
	(* keep = "true" *) wire ce_afraw_all = st_is_none || (st_is_tag && oob_r) || st_is_sh3;
	wire sel_af_zero = !st_is_sh3;
	(* keep = "true" *) wire emit_take = st_is_emit && af_ready;
	(* keep = "true" *) wire ce_tag_masks = st_is_tag && !oob_r;

	generate
		for (gb = 0; gb < 2; gb = gb + 1) begin : g_ce2_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cnum (.O(ce_num_b[gb]),   .I0(st_is_attr1));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_celm (.O(ce_elm_b[gb]),   .I0(st_is_attr1));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_crem (.O(ce_remn_b[gb]),  .I0(st_is_attr1));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_ccbs (.O(ce_cbase_b[gb]), .I0(st_is_attr2));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cclm (.O(ce_clim_b[gb]),  .I0(st_is_attr2));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cdvq (.O(ce_divq_b[gb]),  .I0(ce_divq_all));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_sdvq (.O(sel_divq_b[gb]), .I0(st_is_div));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cadr (.O(ce_addr_b[gb]),  .I0(st_is_addr));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cbnd (.O(ce_bnd_b[gb]),   .I0(st_is_addr));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cl10 (.O(ce_l1_0_b[gb]),  .I0(st_is_oob));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cl11 (.O(ce_l1_1_b[gb]),  .I0(st_is_oob));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cl20 (.O(ce_l2_0_b[gb]),  .I0(st_is_oob));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cl21 (.O(ce_l2_1_b[gb]),  .I0(st_is_oob));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_coob (.O(ce_oob_b[gb]),   .I0(st_is_oob));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cmnm (.O(ce_mnum_b[gb]),  .I0(st_is_div_add));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cmq  (.O(ce_mq_b[gb]),    .I0(st_is_div_add));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cpl1 (.O(ce_plan1_b[gb]), .I0(st_is_plan1));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ce_num_b[gb] = st_is_attr1;
			assign ce_elm_b[gb] = st_is_attr1;
			assign ce_remn_b[gb] = st_is_attr1;
			assign ce_cbase_b[gb] = st_is_attr2;
			assign ce_clim_b[gb] = st_is_attr2;
			assign ce_divq_b[gb] = ce_divq_all;
			assign sel_divq_b[gb] = st_is_div;
			assign ce_addr_b[gb] = st_is_addr;
			assign ce_bnd_b[gb] = st_is_addr;
			assign ce_l1_0_b[gb] = st_is_oob;
			assign ce_l1_1_b[gb] = st_is_oob;
			assign ce_l2_0_b[gb] = st_is_oob;
			assign ce_l2_1_b[gb] = st_is_oob;
			assign ce_oob_b[gb] = st_is_oob;
			assign ce_mnum_b[gb] = st_is_div_add;
			assign ce_mq_b[gb] = st_is_div_add;
			assign ce_plan1_b[gb] = st_is_plan1;
`else
			assign ce_num_b[gb]   = st_is_attr1;
			assign ce_elm_b[gb]   = st_is_attr1;
			assign ce_remn_b[gb]  = st_is_attr1;
			assign ce_cbase_b[gb] = st_is_attr2;
			assign ce_clim_b[gb]  = st_is_attr2;
			assign ce_divq_b[gb]  = ce_divq_all;
			assign sel_divq_b[gb] = st_is_div;
			assign ce_addr_b[gb]  = st_is_addr;
			assign ce_bnd_b[gb]   = st_is_addr;
			assign ce_l1_0_b[gb]  = st_is_oob;
			assign ce_l1_1_b[gb]  = st_is_oob;
			assign ce_l2_0_b[gb]  = st_is_oob;
			assign ce_l2_1_b[gb]  = st_is_oob;
			assign ce_oob_b[gb]   = st_is_oob;
			assign ce_mnum_b[gb]  = st_is_div_add;
			assign ce_mq_b[gb]    = st_is_div_add;
			assign ce_plan1_b[gb] = st_is_plan1;
`endif
		end
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_elem_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cel  (.O(ce_elem_b[gb]),    .I0(ce_elem_all));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_se0  (.O(sel_el0_b[gb]),    .I0(sel_el_0));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_se1  (.O(sel_el1_b[gb]),    .I0(sel_el_1));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_sda  (.O(sel_divadd_b[gb]), .I0(st_is_div_add));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ce_elem_b[gb] = ce_elem_all;
			assign sel_el0_b[gb] = sel_el_0;
			assign sel_el1_b[gb] = sel_el_1;
			assign sel_divadd_b[gb] = st_is_div_add;
`else
			assign ce_elem_b[gb]    = ce_elem_all;
			assign sel_el0_b[gb]    = sel_el_0;
			assign sel_el1_b[gb]    = sel_el_1;
			assign sel_divadd_b[gb] = st_is_div_add;
`endif
		end
		for (gb = 0; gb < 7; gb = gb + 1) begin : g_vin_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cvin (.O(ce_vin_b[gb]), .I0(ce_v_in));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ce_vin_b[gb] = ce_v_in;
`else
			assign ce_vin_b[gb] = ce_v_in;
`endif
		end
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_emt_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_emt (.O(emit_take_b[gb]), .I0(emit_take));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign emit_take_b[gb] = emit_take;
`else
			assign emit_take_b[gb] = emit_take;
`endif
		end
		for (gb = 0; gb < 3; gb = gb + 1) begin : g_ce3_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_ctm (.O(ce_tmask_b[gb]),  .I0(ce_tag_masks));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_ca2 (.O(ce_attr2_b[gb]),  .I0(st_is_attr2));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cbo (.O(ce_boff_b[gb]),   .I0(st_is_mul4));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ce_tmask_b[gb] = ce_tag_masks;
			assign ce_attr2_b[gb] = st_is_attr2;
			assign ce_boff_b[gb] = st_is_mul4;
`else
			assign ce_tmask_b[gb]  = ce_tag_masks;
			assign ce_attr2_b[gb]  = st_is_attr2;
			assign ce_boff_b[gb]   = st_is_mul4;
`endif
		end
		for (gb = 0; gb < 24; gb = gb + 1) begin : g_sh1_buf
			wire sh1_src = (gb < 12) ? st_is_sh1 : st_is_sh1_b;
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_csh1 (.O(ce_sh1_b[gb]), .I0(sh1_src));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ce_sh1_b[gb] = sh1_src;
`else
			assign ce_sh1_b[gb]   = sh1_src;
`endif
		end
		for (gb = 0; gb < 9; gb = gb + 1) begin : g_sh2_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_csh2 (.O(ce_sh2_b[gb]), .I0(st_is_sh2));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ce_sh2_b[gb] = st_is_sh2;
`else
			assign ce_sh2_b[gb]   = st_is_sh2;
`endif
		end
		for (gb = 0; gb < 8; gb = gb + 1) begin : g_af_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_cafr (.O(ce_afraw_b[gb]),    .I0(ce_afraw_all));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_safz (.O(sel_af_zero_b[gb]), .I0(sel_af_zero));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ce_afraw_b[gb] = ce_afraw_all;
			assign sel_af_zero_b[gb] = sel_af_zero;
`else
			assign ce_afraw_b[gb]    = ce_afraw_all;
			assign sel_af_zero_b[gb] = sel_af_zero;
`endif
		end
	endgenerate

	/*
	 * Buffered signals for s_tag[0..31], s_val[31:0], s_pnd[31:0] updates
	 * so every net (miss_idx, miss1, rq_line, s_tag CE, s_val/s_pnd R/CE) has fanout <= 16.
	 * Use k_lo_b[32..35] for stream indices so k_r[1:0] is never unbuffered.
	 */
	wire [4:0] e_sel1 = {k_lo_b[32], sel1};
	wire [4:0] e_sel2 = {k_lo_b[33], sel2};
	(* keep = "true" *) wire [4:0] miss_idx = {k_lo_b[34], miss1 ? sel1 : sel2};
	(* keep = "true" *) wire req_issue = st_is_req && !rq_pend && (miss1 || miss2);
	wire [1:0] miss1_line_b;
`ifdef SYNTH_KINTEX7
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_ml1_0 (.O(miss1_line_b[0]), .I0(miss1));
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_ml1_1 (.O(miss1_line_b[1]), .I0(miss1));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign miss1_line_b[0] = miss1;
	assign miss1_line_b[1] = miss1;
`else
	assign miss1_line_b = {2{miss1}};
`endif
	(* keep = "true" *) wire [LA_W-1:0] miss_line_w = {
		miss1_line_b[1] ? l1_r0[LA_W-1:14] : l2_r0[LA_W-1:14],
		miss1_line_b[0] ? l1_r0[13:0]      : l2_r0[13:0]
	};
	wire [LA_W-1:0] miss_line_b0, miss_line_b1;
	(* keep = "true" *) wire [3:0]      req_issue_b;
	wire [4:0]      miss_idx_b [0:3];
	wire [3:0]      rsp_done_b;
	wire [4:0]      rsp_didx_b [0:3];
	(* keep = "true" *) reg clr_cache_warp_r;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync)
			clr_cache_warp_r <= 1'b0;
		else
			clr_cache_warp_r <= emit_take && rem_next_z_r && v_last;
	end
	(* keep = "true" *) wire clr_cache_raw = clr_cache_warp_r;
	wire [3:0]      clr_cache_b;
	(* keep = "true" *) wire [31:0] req_hit_dec;
	(* keep = "true" *) wire [31:0] rsp_hit_dec;
	wire [31:0]     we_stag_lo, we_stag_hi;

	(* keep = "true" *) wire [1:0] ce_rqline_b;
	(* keep = "true" *) wire       ce_rqtag_b;
	(* keep = "true" *) wire       ce_rqpend_b;
`ifdef SYNTH_KINTEX7
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_crql0 (.O(ce_rqline_b[0]), .I0(req_issue));
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_crql1 (.O(ce_rqline_b[1]), .I0(req_issue));
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_crqt  (.O(ce_rqtag_b),     .I0(req_issue));
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_crqp  (.O(ce_rqpend_b),    .I0(req_issue));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign ce_rqline_b[0] = req_issue;
	assign ce_rqline_b[1] = req_issue;
	assign ce_rqtag_b = req_issue;
	assign ce_rqpend_b = req_issue;
`else
	assign ce_rqline_b = {2{req_issue}};
	assign ce_rqtag_b  = req_issue;
	assign ce_rqpend_b = req_issue;
`endif

	generate
		for (gb = 0; gb < LA_W; gb = gb + 1) begin : g_mline_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_mlb0 (.O(miss_line_b0[gb]), .I0(miss_line_w[gb]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_mlb1 (.O(miss_line_b1[gb]), .I0(miss_line_w[gb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign miss_line_b0[gb] = miss_line_w[gb];
			assign miss_line_b1[gb] = miss_line_w[gb];
`else
			assign miss_line_b0[gb] = miss_line_w[gb];
			assign miss_line_b1[gb] = miss_line_w[gb];
`endif
		end
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_midx_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_rqi (.O(req_issue_b[gb]), .I0(req_issue));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_rsd (.O(rsp_done_b[gb]),  .I0(rsp_done_r));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_clc (.O(clr_cache_b[gb]), .I0(clr_cache_raw));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign req_issue_b[gb] = req_issue;
			assign rsp_done_b[gb] = rsp_done_r;
			assign clr_cache_b[gb] = clr_cache_raw;
`else
			assign req_issue_b[gb] = req_issue;
			assign rsp_done_b[gb]  = rsp_done_r;
			assign clr_cache_b[gb] = clr_cache_raw;
`endif
			for (gc = 0; gc < 5; gc = gc + 1) begin : g_mi
`ifdef SYNTH_KINTEX7
				(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_mib (.O(miss_idx_b[gb][gc]), .I0(miss_idx[gc]));
				(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_rdb (.O(rsp_didx_b[gb][gc]), .I0(rsp_done_idx_r[gc]));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign miss_idx_b[gb][gc] = miss_idx[gc];
				assign rsp_didx_b[gb][gc] = rsp_done_idx_r[gc];
`else
				assign miss_idx_b[gb][gc] = miss_idx[gc];
				assign rsp_didx_b[gb][gc] = rsp_done_idx_r[gc];
`endif
			end
		end
		for (gb = 0; gb < 32; gb = gb + 1) begin : g_stag_we
			localparam integer QTR = gb / 8;
			assign req_hit_dec[gb] = req_issue_b[QTR] && (miss_idx_b[QTR] == gb[4:0]);
			assign rsp_hit_dec[gb] = rsp_done_b[QTR]  && (rsp_didx_b[QTR] == gb[4:0]);
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_wsl (.O(we_stag_lo[gb]), .I0(req_hit_dec[gb]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_wsh (.O(we_stag_hi[gb]), .I0(req_hit_dec[gb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign we_stag_lo[gb] = req_hit_dec[gb];
			assign we_stag_hi[gb] = req_hit_dec[gb];
`else
			assign we_stag_lo[gb] = req_hit_dec[gb];
			assign we_stag_hi[gb] = req_hit_dec[gb];
`endif
		end
	endgenerate

	/* 2-level OR reduction for en != 0 */
	(* keep = "true" *) wire [2:0] en_nz_c;
	assign en_nz_c[0] = |en[5:0];
	assign en_nz_c[1] = |en[11:6];
	assign en_nz_c[2] = |en[15:12];
	wire en_nz_w = |en_nz_c;

	wire [3:0] k_init_w = prio16(en);
	wire [3:0] k_next_w = prio16(rem_next_r);

	/* 2-chunk 4-bit equality for m_div == grp_div[k_hi_b[5]] in ST_ATTR2 */
	wire [7:0] next_cur_div = grp_div[k_hi_b[5]];
	wire       next_per_inst = grp_desc[k_hi_b[5]][20];
	(* keep = "true" *) wire m_div_eq_lo = (m_div[3:0] == next_cur_div[3:0]);
	(* keep = "true" *) wire m_div_eq_hi = (m_div[7:4] == next_cur_div[7:4]);
	wire memo_hit_next = m_v && memo_num_eq_w && m_div_eq_lo && m_div_eq_hi;
	wire div_bypass_next = !next_per_inst || (next_cur_div == 8'd0) || (next_cur_div == 8'd1);

	integer si, sei, ri;

	/* Free-running pipeline registers for Stage 1 attribute mux and stream-local tags */
	always @(posedge clk) begin
		for (si = 0; si < 4; si = si + 1) begin
			grp_base[si][15:0]  <= a_base[{si[1:0], k_lo_b[2*si + 0]}][15:0];
			grp_base[si][31:16] <= a_base[{si[1:0], k_lo_b[2*si + 1]}][31:16];
			grp_desc[si][15:0]  <= a_desc[{si[1:0], k_lo_b[8 + si]}][15:0];
			grp_desc[si][20:16] <= a_desc[{si[1:0], k_lo_b[12 + si]}][20:16];
			grp_div[si]         <= a_div[{si[1:0],  k_lo_b[16 + si]}];
			grp_vk[si]          <= a_vk[{si[1:0],   k_lo_b[20 + si]}];
			grp_lim[si][15:0]   <= a_lim[{si[1:0],  k_lo_b[24 + si]}][15:0];
			grp_lim[si][31:16]  <= a_lim[{si[1:0],  k_lo_b[28 + si]}][31:16];
		end
		for (ri = 0; ri < 8; ri = ri + 1) begin
			cur_stag[ri][13:0]      <= s_tag[{s_str_stag_b[2*ri + 0], ri[2:0]}][13:0];
			cur_stag[ri][LA_W-1:14] <= s_tag[{s_str_stag_b[2*ri + 1], ri[2:0]}][LA_W-1:14];
		end
	end

	/* s_tag[0:31] cache tag array (Rule 1 memory) */
	always @(posedge clk) begin
		for (sei = 0; sei < 16; sei = sei + 1) begin
			if (we_stag_lo[sei]) s_tag[sei][13:0]      <= miss_line_b0[13:0];
			if (we_stag_hi[sei]) s_tag[sei][LA_W-1:14] <= miss_line_b0[LA_W-1:14];
			if (we_stag_lo[16 + sei]) s_tag[16 + sei][13:0]      <= miss_line_b1[13:0];
			if (we_stag_hi[16 + sei]) s_tag[16 + sei][LA_W-1:14] <= miss_line_b1[LA_W-1:14];
		end
	end

	/* s_val[31:0], s_pnd[31:0] updates with fanout <= 16 */
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			s_val <= 32'd0;
			s_pnd <= 32'd0;
		end else begin
			for (sei = 0; sei < 16; sei = sei + 1) begin
				if (clr_cache_b[0])
					s_val[sei] <= 1'b0;
				else if (req_hit_dec[sei])
					s_val[sei] <= 1'b0;
				else if (rsp_hit_dec[sei])
					s_val[sei] <= 1'b1;

				if (clr_cache_b[1])
					s_val[16 + sei] <= 1'b0;
				else if (req_hit_dec[16 + sei])
					s_val[16 + sei] <= 1'b0;
				else if (rsp_hit_dec[16 + sei])
					s_val[16 + sei] <= 1'b1;

				if (clr_cache_b[2])
					s_pnd[sei] <= 1'b0;
				else if (req_hit_dec[sei])
					s_pnd[sei] <= 1'b1;
				else if (rsp_hit_dec[sei])
					s_pnd[sei] <= 1'b0;

				if (clr_cache_b[3])
					s_pnd[16 + sei] <= 1'b0;
				else if (req_hit_dec[16 + sei])
					s_pnd[16 + sei] <= 1'b1;
				else if (rsp_hit_dec[16 + sei])
					s_pnd[16 + sei] <= 1'b0;
			end
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			st_is_idle     <= 1'b1;
			st_is_idle_rdy <= 1'b1;
			st_is_attr1    <= 1'b0;
			st_is_attr2    <= 1'b0;
			st_is_elem     <= 1'b0;
			st_is_div      <= 1'b0;
			st_is_div_add  <= 1'b0;
			st_is_mul1     <= 1'b0;
			st_is_mul2     <= 1'b0;
			st_is_mul3     <= 1'b0;
			st_is_mul4     <= 1'b0;
			st_is_addr     <= 1'b0;
			st_is_oob      <= 1'b0;
			st_is_tag      <= 1'b0;
			st_is_plan1    <= 1'b0;
			st_is_plan2    <= 1'b0;
			st_is_req      <= 1'b0;
			st_is_data     <= 1'b0;
			st_is_rd       <= 1'b0;
			st_is_sh1      <= 1'b0;
			st_is_sh1_b    <= 1'b0;
			st_is_sh2      <= 1'b0;
			st_is_sh3      <= 1'b0;
			st_is_emit     <= 1'b0;
			st_is_none     <= 1'b0;
			v_idx <= 32'd0;
			v_inst <= 32'd0;
			v_lane <= 5'd0;
			v_last <= 1'b0;
			rem <= 16'd0;
			rem_next_r <= 16'd0;
			rem_next_z_r <= 1'b0;
			k_r          <= 4'd0;
			k_r_b        <= 2'd0;
			k_r_stag_vec <= 32'd0;
			next_k_r  <= 4'd0;
			for (si = 0; si < 4; si = si + 1)
				s_rr[si] <= 3'd0;
			cur_base <= 32'd0;
			cur_base_hi <= 32'd0;
			cur_stride <= 16'd0;
			cur_fmt <= 4'd0;
			cur_per_inst <= 1'b0;
			cur_div <= 8'd0;
			cur_vk <= 8'd0;
			cur_lim <= 32'd0;
			cur_vk_sz_r <= 5'd4;
			cur_vk_nz_r <= 1'b0;
			cur_fmt_sz_r <= 5'd4;
			cur_size <= 5'd4;
			num_r <= 32'd0;
			el_memo_r <= 32'd0;
			m_v <= 1'b0;
			m_num <= 32'd0;
			m_q <= 32'd0;
			m_div <= 8'd0;
			memo_hit_r <= 1'b0;
			div_bypass_r <= 1'b0;
			div_rem <= 8'd0;
			div_quo <= 32'd0;
			div_cnt <= 5'd0;
			elem <= 32'd0;
			boff <= 48'd0;
			addr <= 32'd0;
			addr_hi_cy <= 1'b0;
			bend32_r <= 32'd0;
			boff_hi_nz_r <= 1'b0;
			oob_r <= 1'b0;
			l1_r0 <= {LA_W{1'b0}};
			l1_r1 <= {LA_W{1'b0}};
			l2_r0 <= {LA_W{1'b0}};
			l2_r1 <= {LA_W{1'b0}};
			off_r <= {LINE_SHIFT{1'b0}};
			xline_r <= 1'b0;
			s_val_8_r <= 8'd0;
			s_pnd_8_r <= 8'd0;
			rr0_r <= 3'd0;
			hit1_mask_r <= 8'd0;
			pnd1_mask_r <= 8'd0;
			hit2_mask_r <= 8'd0;
			pnd2_mask_r <= 8'd0;
			free_mask_r <= 8'd0;
			h1_hit_r <= 1'b0;
			p1_pnd_r <= 1'b0;
			h2_hit_r <= 1'b0;
			p2_pnd_r <= 1'b0;
			match1_r <= 1'b0;
			match2_r <= 1'b0;
			m1_idx_r <= 3'd0;
			m2_idx_r <= 3'd0;
			f1_v_r <= 1'b0;
			f1_idx_r <= 3'd0;
			f2_idx_r <= 3'd0;
			sel1 <= 3'd0;
			sel2 <= 3'd0;
			miss1 <= 1'b0;
			miss2 <= 1'b0;
			rq_pend <= 1'b0;
			rq_pend_ext <= 1'b0;
			rq_tag <= 8'd0;
			rq_line <= {LA_W{1'b0}};
			rsp_done_r <= 1'b0;
			rsp_done_idx_r <= 5'd0;
			sh1_r <= 192'd0;
			sh2_r <= 136'd0;
			af_raw_r <= 128'd0;
			af_valid_r <= 1'b0;
			af_attr_r <= 4'd0;
			af_lane_r <= 5'd0;
			af_oob_r <= 1'b0;
			af_last_r <= 1'b0;
		end else begin
			/* Delayed s_val / s_pnd update aligned with Distributed RAM write */
			rsp_done_r     <= rd_rsp;
			rsp_done_idx_r <= rsp_idx;

			/* Wide datapath updates with buffered CEs (<= 16 loads per buffer) */
			if (ce_vin_b[0])   v_idx[15:0]   <= vb_index[15:0];
			if (ce_vin_b[1])   v_idx[31:16]  <= vb_index[31:16];
			if (ce_vin_b[2])   v_inst[15:0]  <= vb_inst[15:0];
			if (ce_vin_b[3])   v_inst[31:16] <= vb_inst[31:16];
			if (ce_vin_b[4]) begin
				v_lane <= vb_lane;
				v_last <= vb_last;
				rem    <= en;
			end
			if (ce_vin_b[5]) begin
				k_r                  <= k_init_w;
				k_r_b                <= k_init_w[1:0];
				k_r_stag_vec[15:0]   <= {8{k_init_w[1:0]}};
			end
			if (ce_vin_b[6]) begin
				k_r_stag_vec[31:16]  <= {8{k_init_w[1:0]}};
			end

			if (ce_num_b[0])   num_r[15:0]     <= num_w[15:0];
			if (ce_num_b[1])   num_r[31:16]    <= num_w[31:16];
			if (ce_elm_b[0])   el_memo_r[15:0] <= el_memo_w[15:0];
			if (ce_elm_b[1])   el_memo_r[31:16] <= el_memo_w[31:16];
			if (ce_remn_b[0])  rem_next_r      <= rem & ~dec16(k_r);

			/* Stage 2 attribute 4:1 mux (1 LUT6 per bit, k_hi_b fanout <= 16) */
			if (ce_cbase_b[0]) begin
				cur_base[15:0]  <= grp_base[k_hi_b[0]][15:0];
				cur_base_hi <= a_base_hi[k_r];
			end
			if (ce_cbase_b[1]) cur_base[31:16] <= grp_base[k_hi_b[1]][31:16];
			if (ce_clim_b[0])  cur_lim[15:0]   <= grp_lim[k_hi_b[2]][15:0];
			if (ce_clim_b[1])  cur_lim[31:16]  <= grp_lim[k_hi_b[3]][31:16];
			if (ce_attr2_b[0]) cur_stride      <= grp_desc[k_hi_b[4]][15:0];
			if (ce_attr2_b[1]) begin
				cur_fmt      <= grp_desc[k_hi_b[5]][19:16];
				cur_per_inst <= next_per_inst;
				cur_div      <= next_cur_div;
			end
			if (ce_attr2_b[2]) begin
				cur_vk       <= grp_vk[k_hi_b[6]];
				rem_next_z_r <= (rem_next_r == 16'd0);
				next_k_r     <= k_next_w;
				memo_hit_r   <= memo_hit_next;
				div_bypass_r <= div_bypass_next;
			end

			/* Element mux (4 groups of 8 bits, fanout <= 16) */
			for (ri = 0; ri < 4; ri = ri + 1) begin
				if (sel_divadd_b[ri]) begin
					elem[8*ri +: 8] <= el_div_w[8*ri +: 8];
				end else if (ce_elem_b[ri]) begin
					case ({sel_el1_b[ri], sel_el0_b[ri]})
					2'b00: elem[8*ri +: 8] <= v_idx[8*ri +: 8];
					2'b01: elem[8*ri +: 8] <= s_finst[8*ri +: 8];
					2'b10: elem[8*ri +: 8] <= v_inst[8*ri +: 8];
					2'b11: elem[8*ri +: 8] <= el_memo_r[8*ri +: 8];
					endcase
				end
			end

			/* 32-by-8 divider updates */
			if (ce_divq_b[0]) div_quo[15:0]  <= sel_divq_b[0] ? {div_quo[14:0], !div_borrow} : num_r[15:0];
			if (ce_divq_b[1]) div_quo[31:16] <= sel_divq_b[1] ? div_quo[30:15]               : num_r[31:16];
			if (st_is_div) begin
				div_rem <= div_borrow ? {div_rem[6:0], div_quo[31]} : div_diff[7:0];
				div_cnt <= div_cnt_next;
			end else if (st_is_elem) begin
				div_rem <= 8'd0;
				div_cnt <= 5'd31;
			end

			if (ce_mnum_b[0]) m_num[15:0]  <= num_r[15:0];
			if (ce_mnum_b[1]) m_num[31:16] <= num_r[31:16];
			if (ce_mq_b[0])   m_q[15:0]    <= div_quo[15:0];
			if (ce_mq_b[1])   m_q[31:16]   <= div_quo[31:16];
			if (st_is_div_add) begin
				m_v   <= 1'b1;
				m_div <= cur_div;
			end

			if (ce_boff_b[0]) boff[15:0]  <= el_x[15:0];
			if (ce_boff_b[1]) boff[31:16] <= el_x[31:16];
			if (ce_boff_b[2]) boff[47:32] <= el_x[47:32];

			if (ce_addr_b[0]) addr[15:0]     <= ad_s[15:0];
			if (ce_addr_b[1]) begin
				addr[31:16]    <= ad_s[31:16];
				addr_hi_cy     <= ad_co;
			end
			if (ce_bnd_b[0])  bend32_r[15:0] <= bend32_s[15:0];
			if (ce_bnd_b[1])  bend32_r[31:16] <= bend32_s[31:16];
			if (st_is_addr)   boff_hi_nz_r   <= boff_hi_nz_w;

			if (ce_l1_0_b[0]) l1_r0[13:0]      <= addr_ext[LINE_SHIFT+13:LINE_SHIFT];
			if (ce_l1_0_b[1]) l1_r0[LA_W-1:14] <= addr_ext[ADDR_W-1:LINE_SHIFT+14];
			if (ce_l1_1_b[0]) l1_r1[13:0]      <= addr_ext[LINE_SHIFT+13:LINE_SHIFT];
			if (ce_l1_1_b[1]) l1_r1[LA_W-1:14] <= addr_ext[ADDR_W-1:LINE_SHIFT+14];
			if (ce_l2_0_b[0]) l2_r0[13:0]      <= l2_w[13:0];
			if (ce_l2_0_b[1]) l2_r0[LA_W-1:14] <= l2_w[LA_W-1:14];
			if (ce_l2_1_b[0]) l2_r1[13:0]      <= l2_w[13:0];
			if (ce_l2_1_b[1]) l2_r1[LA_W-1:14] <= l2_w[LA_W-1:14];

			/* 3-stage byte aligner updates */
			for (ri = 0; ri < 24; ri = ri + 1) begin
				if (ce_sh1_b[ri]) begin
					case (off_hi_b[ri])
					3'd0: sh1_r[8*ri +: 8] <= pair_full_1024[0   + 8*ri +: 8];
					3'd1: sh1_r[8*ri +: 8] <= pair_full_1024[64  + 8*ri +: 8];
					3'd2: sh1_r[8*ri +: 8] <= pair_full_1024[128 + 8*ri +: 8];
					3'd3: sh1_r[8*ri +: 8] <= pair_full_1024[192 + 8*ri +: 8];
					3'd4: sh1_r[8*ri +: 8] <= pair_full_1024[256 + 8*ri +: 8];
					3'd5: sh1_r[8*ri +: 8] <= pair_full_1024[320 + 8*ri +: 8];
					3'd6: sh1_r[8*ri +: 8] <= pair_full_1024[384 + 8*ri +: 8];
					3'd7: sh1_r[8*ri +: 8] <= pair_full_1024[448 + 8*ri +: 8];
					endcase
				end
			end
			for (ri = 0; ri < 8; ri = ri + 1) begin
				if (ce_sh2_b[ri]) begin
					case (off_21_b[ri])
					2'd0: sh2_r[16*ri +: 16] <= sh1_r[0  + 16*ri +: 16];
					2'd1: sh2_r[16*ri +: 16] <= sh1_r[16 + 16*ri +: 16];
					2'd2: sh2_r[16*ri +: 16] <= sh1_r[32 + 16*ri +: 16];
					2'd3: sh2_r[16*ri +: 16] <= sh1_r[48 + 16*ri +: 16];
					endcase
				end
			end
			if (ce_sh2_b[8]) begin
				case (off_21_b[8])
				2'd0: sh2_r[135:128] <= sh1_r[135:128];
				2'd1: sh2_r[135:128] <= sh1_r[151:144];
				2'd2: sh2_r[135:128] <= sh1_r[167:160];
				2'd3: sh2_r[135:128] <= sh1_r[183:176];
				endcase
			end
			for (ri = 0; ri < 8; ri = ri + 1) begin
				if (ce_afraw_b[ri]) begin
					af_raw_r[16*ri +: 16] <= sel_af_zero_b[ri] ? 16'd0 :
						(off_0_b[ri] ? sh2_r[8 + 16*ri +: 16] : sh2_r[0 + 16*ri +: 16]);
				end
			end

			/* One-hot FSM transitions */
			if (st_is_idle && vb_valid) begin
				if (en_nz_w) begin
					st_is_idle     <= 1'b0;
					st_is_idle_rdy <= 1'b0;
					st_is_attr1    <= 1'b1;
				end else if (vb_last) begin
					st_is_idle     <= 1'b0;
					st_is_idle_rdy <= 1'b0;
					st_is_none     <= 1'b1;
				end
			end

			if (st_is_none) begin
				st_is_none   <= 1'b0;
				st_is_emit   <= 1'b1;
				rem_next_z_r <= 1'b1;
				af_valid_r   <= 1'b1;
				af_attr_r    <= 4'd0;
				af_lane_r    <= v_lane;
				af_oob_r     <= 1'b0;
				af_last_r    <= 1'b1;
			end

			if (st_is_attr1) begin
				st_is_attr1 <= 1'b0;
				st_is_attr2 <= 1'b1;
			end

			if (st_is_attr2) begin
				st_is_attr2 <= 1'b0;
				st_is_elem  <= 1'b1;
			end

			if (st_is_elem) begin
				cur_vk_sz_r  <= (vk_inf[0] && !vk_inf[14]) ? vk_inf[5:1] : 5'd4;
				cur_vk_nz_r  <= (cur_vk != 8'd0);
				case (cur_fmt)
				4'd1, 4'd7, 4'd9: cur_fmt_sz_r <= 5'd8;
				4'd2:             cur_fmt_sz_r <= 5'd12;
				4'd3:             cur_fmt_sz_r <= 5'd16;
				default:          cur_fmt_sz_r <= 5'd4;
				endcase
				st_is_elem <= 1'b0;
				if (elem_in_elem)
					st_is_mul1 <= 1'b1;
				else
					st_is_div  <= 1'b1;
			end

			if (st_is_div) begin
				if (div_cnt == 5'd0) begin
					st_is_div     <= 1'b0;
					st_is_div_add <= 1'b1;
				end
			end

			if (st_is_div_add) begin
				st_is_div_add <= 1'b0;
				st_is_mul1    <= 1'b1;
			end

			if (st_is_mul1) begin
				cur_size   <= cur_vk_nz_r ? cur_vk_sz_r : cur_fmt_sz_r;
				st_is_mul1 <= 1'b0;
				st_is_mul2 <= 1'b1;
			end

			if (st_is_mul2) begin
				st_is_mul2 <= 1'b0;
				st_is_mul3 <= 1'b1;
			end

			if (st_is_mul3) begin
				st_is_mul3 <= 1'b0;
				st_is_mul4 <= 1'b1;
			end

			if (st_is_mul4) begin
				st_is_mul4 <= 1'b0;
				st_is_addr <= 1'b1;
			end

			if (st_is_addr) begin
				st_is_addr <= 1'b0;
				st_is_oob  <= 1'b1;
			end

			if (ce_oob_b[0]) begin
				oob_r     <= cur_lim[31] && (boff_hi_nz_r || bend32_r[31] || lim_lt_bend);
				off_r     <= addr[LINE_SHIFT-1:0];
				xline_r   <= xline_w;
				rr0_r     <= s_rr[k_lo_b[35]];
				st_is_oob <= 1'b0;
				st_is_tag <= 1'b1;
			end
			if (ce_oob_b[1]) begin
				s_val_8_r <= s_val[{k_lo_b[35], 3'b000} +: 8];
				s_pnd_8_r <= s_pnd[{k_lo_b[35], 3'b000} +: 8];
			end

			if (ce_tmask_b[0]) begin
				hit1_mask_r <= s_val_8_r & tag_m1_8_w;
				pnd1_mask_r <= s_pnd_8_r & tag_m1_8_w;
			end
			if (ce_tmask_b[1]) begin
				hit2_mask_r <= s_val_8_r & tag_m2_8_w;
				pnd2_mask_r <= s_pnd_8_r & tag_m2_8_w;
			end
			if (ce_tmask_b[2]) begin
				free_mask_r <= ~(s_val_8_r | s_pnd_8_r);
				st_is_plan1 <= 1'b1;
			end
			if (st_is_tag) begin
				st_is_tag <= 1'b0;
				if (oob_r) begin
					st_is_emit <= 1'b1;
					af_valid_r <= 1'b1;
					af_attr_r  <= k_r;
					af_lane_r  <= v_lane;
					af_oob_r   <= 1'b1;
					af_last_r  <= v_last && rem_next_z_r;
				end
			end

			if (ce_plan1_b[0]) begin
				h1_hit_r    <= |hit1_mask_r;
				p1_pnd_r    <= |pnd1_mask_r;
				h2_hit_r    <= |hit2_mask_r;
				p2_pnd_r    <= |pnd2_mask_r;
				match1_r    <= match1_w;
				m1_idx_r    <= m1_idx_w;
				match2_r    <= match2_w;
				m2_idx_r    <= m2_idx_w;
				st_is_plan1 <= 1'b0;
				st_is_plan2 <= 1'b1;
			end
			if (ce_plan1_b[1]) begin
				f1_v_r   <= f1_v_w;
				f1_idx_r <= f1_idx_w;
				f2_idx_r <= f2_idx_w;
			end

			if (st_is_plan2) begin
				sel1  <= sel1_calc;
				sel2  <= sel2_calc;
				miss1 <= !h1_hit_r && !p1_pnd_r;
				miss2 <= xline_r && !h2_hit_r && !p2_pnd_r;
				st_is_plan2 <= 1'b0;
				if (h1_hit_r && (!xline_r || h2_hit_r))
					st_is_rd   <= 1'b1;
				else if (!(!h1_hit_r && !p1_pnd_r) && !(xline_r && !h2_hit_r && !p2_pnd_r))
					st_is_data <= 1'b1;
				else
					st_is_req  <= 1'b1;
			end

			if (ce_rqline_b[0]) rq_line[13:0]      <= miss_line_b0[13:0];
			if (ce_rqline_b[1]) rq_line[LA_W-1:14] <= miss_line_b0[LA_W-1:14];
			if (ce_rqtag_b)     rq_tag             <= {3'd0, miss_idx};

			if (st_is_req) begin
				if (rq_pend) begin
					if (req_ready) begin
						rq_pend <= 1'b0;
						rq_pend_ext <= 1'b0;
						if (miss1)
							miss1 <= 1'b0;
						else
							miss2 <= 1'b0;
					end
				end else if (ce_rqpend_b) begin
					rq_pend <= 1'b1;
					rq_pend_ext <= 1'b1;
					if (miss1 ? (sel1 == rr0_r) : (sel2 == rr0_r)) begin
						s_rr[k_lo_b[34]] <= rr1_w;
						rr0_r            <= rr1_w;
					end
				end else begin
					st_is_req  <= 1'b0;
					st_is_data <= 1'b1;
				end
			end

			if (st_is_data) begin
				if (s_val[e_sel1] && (!xline_r || s_val[e_sel2])) begin
					st_is_data <= 1'b0;
					st_is_rd   <= 1'b1;
				end
			end

			if (st_is_rd) begin
				st_is_rd    <= 1'b0;
				st_is_sh1   <= 1'b1;
				st_is_sh1_b <= 1'b1;
			end

			if (st_is_sh1) begin
				st_is_sh1   <= 1'b0;
				st_is_sh1_b <= 1'b0;
				st_is_sh2   <= 1'b1;
			end

			if (st_is_sh2) begin
				st_is_sh2 <= 1'b0;
				st_is_sh3 <= 1'b1;
			end

			if (st_is_sh3) begin
				st_is_sh3  <= 1'b0;
				st_is_emit <= 1'b1;
				af_valid_r <= 1'b1;
				af_attr_r  <= k_r;
				af_lane_r  <= v_lane;
				af_oob_r   <= 1'b0;
				af_last_r  <= v_last && rem_next_z_r;
			end

			if (emit_take_b[0]) begin
				rem <= rem_next_r;
			end
			if (emit_take_b[1]) begin
				af_valid_r <= 1'b0;
				st_is_emit <= 1'b0;
				k_r        <= next_k_r;
				k_r_b      <= next_k_r[1:0];
				if (!rem_next_z_r) begin
					st_is_attr1 <= 1'b1;
				end else begin
					st_is_idle     <= 1'b1;
					st_is_idle_rdy <= 1'b1;
				end
			end
			if (emit_take_b[2]) begin
				k_r_stag_vec[15:0] <= {8{next_k_r[1:0]}};
			end
			if (emit_take_b[3]) begin
				k_r_stag_vec[31:16] <= {8{next_k_r[1:0]}};
			end
		end
	end

	wire [LB-129:0] pfull_unused = pair_full[2*LB-1 : LB+128];
	wire unused_ok = &{1'b0, rsp_tag[7:5], vk_inf[67:15], vk_inf[13:6],
		pfull_unused, pair_full_1024[1023:640], sh1_r[191:184], div_diff[8], unused_lim_qeq_lo,
		num_bo_unused, elm_co_unused, eld_co_unused, div_cnt_bo_unused,
		bnd_co_unused, l2_co_unused, osum_co_unused,
		ce_remn_b[1], rr1_co_unused};
endmodule

`default_nettype wire
`endif
