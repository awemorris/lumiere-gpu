/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_index: VF index stage: walks FIRST..FIRST+COUNT (non-indexed) or
 * reads the index buffer (u16/u32), detects primitive restart, and repeats
 * for INSTANCE_COUNT instances.
 *
 * On kick the walk starts from the STATE words of the VF range (the CP does
 * not change them under a draw; a kick while busy is ignored).
 * Non-indexed: iv_index = FIRST + n, no memory access.  Indexed: the lines
 * of INDEX_BASE + (FIRST + n) * size are read in order (one line request
 * ahead, two line buffers, the tag names the buffer) and each line's
 * indices go out one per cycle; INDEX_BASE is aligned to the index size,
 * so an index never crosses a line.  With PRIM_RESTART[0], 0xFFFF (u16) or
 * 0xFFFFFFFF (u32) goes out as iv_restart.  The whole walk repeats for each
 * instance (iv_inst = FIRST_INSTANCE + i; the lines are read again).
 * iv_last marks the last item of the last instance.  COUNT 0 or
 * INSTANCE_COUNT 0 sends nothing.  rsp_error stops the walk without iv_last
 * (the MC faulted; the CP resets the VF); busy stays up until the requests
 * in flight are answered.  See spec/gpu/vf/atg_vf_index.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf_index #(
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
	input wire kick,
	input wire sess_abort,
	output wire busy,
	/* Index stream (atg_vf_index -> atg_vf_asm) */
	output wire iv_valid,
	input wire iv_ready,
	output wire [31:0] iv_index,
	output wire [31:0] iv_inst,
	output wire iv_restart,
	output wire iv_last,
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
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam NHALVES = LB / 16;

	(* keep = "true" *) wire rst_sync = !rst_n;

	/* Carry-free 32-bit constant comparisons (<= 2 LUT6 levels, 0 CARRY4s) */
	function [5:0] cmp32_const_chunks;
		input [31:0] x;
		input [31:0] c;
		begin
			cmp32_const_chunks[0] = (x[5:0]   == c[5:0]);
			cmp32_const_chunks[1] = (x[11:6]  == c[11:6]);
			cmp32_const_chunks[2] = (x[17:12] == c[17:12]);
			cmp32_const_chunks[3] = (x[23:18] == c[23:18]);
			cmp32_const_chunks[4] = (x[29:24] == c[29:24]);
			cmp32_const_chunks[5] = (x[31:30] == c[31:30]);
		end
	endfunction

	/* STATE indices of the VF range (design §2.3). */
	reg [31:0] s_ibase, s_first, s_count, s_icount, s_finst;
	reg [31:0] s_ibase_hi;
	reg [1:0] s_ifmt;
	reg s_restart;
	reg s_count_nz, s_count_is1, s_icount_nz, s_icount_is1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] s_count_nz_r, s_icount_nz_r;

	/* Pipelined MMIO writes for static draw parameters (<= 16 loads per port & FF) */
	wire we_ifmt   = st_we && (st_idx == GHCI_S_INDEX_FORMAT);
	wire we_count  = st_we && (st_idx == GHCI_S_COUNT);
	wire we_icount = st_we && (st_idx == GHCI_S_INSTANCE_COUNT);

	(* keep = "true" *) wire [5:0] wdata_z_c = cmp32_const_chunks(st_wdata, 32'd0);
	(* keep = "true" *) wire [5:0] wdata_1_c = cmp32_const_chunks(st_wdata, 32'd1);
	wire wdata_is0 = &wdata_z_c;
	wire wdata_is1 = &wdata_1_c;

	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_wd_r0_lo, st_wd_r0_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_wd_r1_lo, st_wd_r1_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_wd_r2_lo, st_wd_r2_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_wd_r3_lo, st_wd_r3_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_wd_r4_lo, st_wd_r4_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg we_ibase_r0, we_ibase_r1, we_ibase_r2, we_ibase_r3;
	(* keep = "true", equivalent_register_removal = "no" *) reg we_ibhi_r0, we_ibhi_r1, we_ibhi_r2, we_ibhi_r3;
	(* keep = "true", equivalent_register_removal = "no" *) reg we_first_r0, we_first_r1, we_first_r2, we_first_r3;
	(* keep = "true", equivalent_register_removal = "no" *) reg we_first_d2_r0, we_first_d2_r1, we_first_d2_r2, we_first_d2_r3;
	(* keep = "true", equivalent_register_removal = "no" *) reg we_count_r0, we_count_r1, we_count_r2, we_count_r3, we_count_r4;
	(* keep = "true", equivalent_register_removal = "no" *) reg we_icount_r0, we_icount_r1, we_icount_r2, we_icount_r3, we_icount_r4;
	(* keep = "true", equivalent_register_removal = "no" *) reg we_finst_r0, we_finst_r1, we_finst_r2, we_finst_r3;
	(* keep = "true", equivalent_register_removal = "no" *) reg we_rst_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg st_wd0_r, st_wdata_is1_r, st_wdata_loz_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg we_ifmt_r0, we_ifmt_r1, we_ifmt_r2, we_ifmt_r3, we_ifmt_r4, we_ifmt_r5;
	(* keep = "true", equivalent_register_removal = "no" *) reg we_ifmt_sh0, we_ifmt_sh1, we_ifmt_sh2, we_ifmt_sh3;
	(* keep = "true", equivalent_register_removal = "no" *) reg s_ind_r0, s_ind_r1;
	(* keep = "true", equivalent_register_removal = "no" *) reg s_ifmt_u32_sel0, s_ifmt_u32_sel1, s_ifmt_u32_sel2, s_ifmt_u32_sel3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] s_ifmt_u32_r, s_ifmt_u16_r;
	reg [31:0] first_sh_r;

	always @(posedge clk) begin
		st_wd_r0_lo <= st_wdata[15:0];  st_wd_r0_hi <= st_wdata[31:16];
		st_wd_r1_lo <= st_wdata[15:0];  st_wd_r1_hi <= st_wdata[31:16];
		st_wd_r2_lo <= st_wdata[15:0];  st_wd_r2_hi <= st_wdata[31:16];
		st_wd_r3_lo <= st_wdata[15:0];  st_wd_r3_hi <= st_wdata[31:16];
		st_wd_r4_lo <= st_wdata[15:0];  st_wd_r4_hi <= st_wdata[31:16];
		st_wd0_r       <= st_wdata[0];
		st_wdata_is1_r <= wdata_is1;
		st_wdata_loz_r <= (st_wdata[15:0] == 16'd0);
	end

	(* keep = "true" *) wire we_ibase_w  = st_we && (st_idx == GHCI_S_INDEX_BASE);
	(* keep = "true" *) wire we_ibhi_w   = st_we && (st_idx == GHCI_S_INDEX_BASE_HI);
	(* keep = "true" *) wire we_first_w  = st_we && (st_idx == GHCI_S_FIRST);
	(* keep = "true" *) wire we_count_w  = st_we && (st_idx == GHCI_S_COUNT);
	(* keep = "true" *) wire we_icount_w = st_we && (st_idx == GHCI_S_INSTANCE_COUNT);
	(* keep = "true" *) wire we_finst_w  = st_we && (st_idx == GHCI_S_FIRST_INSTANCE);
	(* keep = "true" *) wire we_rst_w    = st_we && (st_idx == GHCI_S_PRIM_RESTART);

	reg s_count_lo_z;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			we_ibase_r0 <= 1'b0; we_ibase_r1 <= 1'b0; we_ibase_r2 <= 1'b0; we_ibase_r3 <= 1'b0;
			we_ibhi_r0 <= 1'b0; we_ibhi_r1 <= 1'b0; we_ibhi_r2 <= 1'b0; we_ibhi_r3 <= 1'b0;
			we_first_r0 <= 1'b0; we_first_r1 <= 1'b0; we_first_r2 <= 1'b0; we_first_r3 <= 1'b0;
			we_first_d2_r0 <= 1'b0; we_first_d2_r1 <= 1'b0; we_first_d2_r2 <= 1'b0; we_first_d2_r3 <= 1'b0;
			we_count_r0 <= 1'b0; we_count_r1 <= 1'b0; we_count_r2 <= 1'b0; we_count_r3 <= 1'b0; we_count_r4 <= 1'b0;
			we_icount_r0 <= 1'b0; we_icount_r1 <= 1'b0; we_icount_r2 <= 1'b0; we_icount_r3 <= 1'b0; we_icount_r4 <= 1'b0;
			we_finst_r0 <= 1'b0; we_finst_r1 <= 1'b0; we_finst_r2 <= 1'b0; we_finst_r3 <= 1'b0;
			we_rst_r <= 1'b0;
			we_ifmt_r0 <= 1'b0; we_ifmt_r1 <= 1'b0; we_ifmt_r2 <= 1'b0;
			we_ifmt_r3 <= 1'b0; we_ifmt_r4 <= 1'b0; we_ifmt_r5 <= 1'b0;
			we_ifmt_sh0 <= 1'b0; we_ifmt_sh1 <= 1'b0; we_ifmt_sh2 <= 1'b0; we_ifmt_sh3 <= 1'b0;
			s_ibase <= 32'd0;
			s_ibase_hi <= 32'd0;
			s_ifmt <= 2'd0;
			s_ifmt_u32_sel0 <= 1'b0; s_ifmt_u32_sel1 <= 1'b0; s_ifmt_u32_sel2 <= 1'b0; s_ifmt_u32_sel3 <= 1'b0;
			s_ind_r0 <= 1'b0; s_ind_r1 <= 1'b0;
			s_ifmt_u32_r <= 24'd0;
			s_ifmt_u16_r <= 24'hFFFFFF;
			s_first <= 32'd0;
			first_sh_r <= 32'd0;
			s_count <= 32'd0;
			s_count_lo_z <= 1'b0;
			s_restart <= 1'b0;
			s_icount <= 32'd0;
			s_finst <= 32'd0;
			s_count_nz <= 1'b0;
			s_count_nz_r <= 4'd0;
			s_count_is1 <= 1'b0;
			s_icount_nz <= 1'b0;
			s_icount_nz_r <= 4'd0;
			s_icount_is1 <= 1'b0;
		end else begin
			we_ibase_r0  <= we_ibase_w;
			we_ibase_r1  <= we_ibase_w;
			we_ibase_r2  <= we_ibase_w;
			we_ibase_r3  <= we_ibase_w;
			we_ibhi_r0   <= we_ibhi_w;
			we_ibhi_r1   <= we_ibhi_w;
			we_ibhi_r2   <= we_ibhi_w;
			we_ibhi_r3   <= we_ibhi_w;
			we_first_r0  <= we_first_w;
			we_first_r1  <= we_first_w;
			we_first_r2  <= we_first_w;
			we_first_r3  <= we_first_w;
			we_first_d2_r0 <= we_first_r0;
			we_first_d2_r1 <= we_first_r1;
			we_first_d2_r2 <= we_first_r2;
			we_first_d2_r3 <= we_first_r3;
			we_count_r0  <= we_count_w;
			we_count_r1  <= we_count_w;
			we_count_r2  <= we_count_w;
			we_count_r3  <= we_count_w;
			we_count_r4  <= we_count_w;
			we_icount_r0 <= we_icount_w;
			we_icount_r1 <= we_icount_w;
			we_icount_r2 <= we_icount_w;
			we_icount_r3 <= we_icount_w;
			we_icount_r4 <= we_icount_w;
			we_finst_r0  <= we_finst_w;
			we_finst_r1  <= we_finst_w;
			we_finst_r2  <= we_finst_w;
			we_finst_r3  <= we_finst_w;
			we_rst_r     <= we_rst_w;
			we_ifmt_r0   <= we_ifmt;
			we_ifmt_r1   <= we_ifmt;
			we_ifmt_r2   <= we_ifmt;
			we_ifmt_r3   <= we_ifmt;
			we_ifmt_r4   <= we_ifmt;
			we_ifmt_r5   <= we_ifmt;
			we_ifmt_sh0  <= we_ifmt;
			we_ifmt_sh1  <= we_ifmt;
			we_ifmt_sh2  <= we_ifmt;
			we_ifmt_sh3  <= we_ifmt;

			if (we_ifmt) begin
				s_ifmt          <= st_wdata[1:0];
				s_ifmt_u32_sel0 <= st_wdata[1];
				s_ifmt_u32_sel1 <= st_wdata[1];
				s_ifmt_u32_sel2 <= st_wdata[1];
				s_ifmt_u32_sel3 <= st_wdata[1];
				s_ind_r0        <= (st_wdata[1:0] != 2'd0);
				s_ind_r1        <= (st_wdata[1:0] != 2'd0);
			end
			if (we_ifmt_r0) s_ifmt_u32_r[7:0]   <= {8{s_ifmt_u32_sel0}};
			if (we_ifmt_r3) s_ifmt_u16_r[7:0]   <= {8{!s_ifmt_u32_sel0}};
			if (we_ifmt_r1) s_ifmt_u32_r[15:8]  <= {8{s_ifmt_u32_sel1}};
			if (we_ifmt_r4) s_ifmt_u16_r[15:8]  <= {8{!s_ifmt_u32_sel1}};
			if (we_ifmt_r2) s_ifmt_u32_r[23:16] <= {8{s_ifmt_u32_sel2}};
			if (we_ifmt_r5) s_ifmt_u16_r[23:16] <= {8{!s_ifmt_u32_sel2}};
			if (we_count) begin
				s_count_nz   <= !wdata_is0;
				s_count_nz_r <= {4{!wdata_is0}};
			end
			if (we_icount) begin
				s_icount_nz   <= !wdata_is0;
				s_icount_nz_r <= {4{!wdata_is0}};
			end

			if (we_ibase_r0)  s_ibase[7:0]    <= st_wd_r0_lo[7:0];
			if (we_ibase_r1)  s_ibase[15:8]   <= st_wd_r0_lo[15:8];
			if (we_ibase_r2)  s_ibase[23:16]  <= st_wd_r0_hi[7:0];
			if (we_ibase_r3)  s_ibase[31:24]  <= st_wd_r0_hi[15:8];
			if (we_ibhi_r0)   s_ibase_hi[7:0]   <= st_wd_r0_lo[7:0];
			if (we_ibhi_r1)   s_ibase_hi[15:8]  <= st_wd_r0_lo[15:8];
			if (we_ibhi_r2)   s_ibase_hi[23:16] <= st_wd_r0_hi[7:0];
			if (we_ibhi_r3)   s_ibase_hi[31:24] <= st_wd_r0_hi[15:8];
			if (we_first_r0)  s_first[7:0]    <= st_wd_r1_lo[7:0];
			if (we_first_r1)  s_first[15:8]   <= st_wd_r1_lo[15:8];
			if (we_first_r2)  s_first[23:16]  <= st_wd_r1_hi[7:0];
			if (we_first_r3)  s_first[31:24]  <= st_wd_r1_hi[15:8];
			if (we_first_d2_r0 || we_ifmt_sh0) first_sh_r[7:0]   <= first_sh[7:0];
			if (we_first_d2_r1 || we_ifmt_sh1) first_sh_r[15:8]  <= first_sh[15:8];
			if (we_first_d2_r2 || we_ifmt_sh2) first_sh_r[23:16] <= first_sh[23:16];
			if (we_first_d2_r3 || we_ifmt_sh3) first_sh_r[31:24] <= first_sh[31:24];
			if (we_count_r0)  s_count[7:0]    <= st_wd_r2_lo[7:0];
			if (we_count_r1)  s_count[15:8]   <= st_wd_r2_lo[15:8];
			if (we_count_r2)  s_count[23:16]  <= st_wd_r2_hi[7:0];
			if (we_count_r3)  s_count[31:24]  <= st_wd_r2_hi[15:8];
			if (we_count_r4) begin
				s_count_is1  <= st_wdata_is1_r;
				s_count_lo_z <= st_wdata_loz_r;
			end
			if (we_rst_r)     s_restart       <= st_wd0_r;
			if (we_icount_r0) s_icount[7:0]   <= st_wd_r3_lo[7:0];
			if (we_icount_r1) s_icount[15:8]  <= st_wd_r3_lo[15:8];
			if (we_icount_r2) s_icount[23:16] <= st_wd_r3_hi[7:0];
			if (we_icount_r3) s_icount[31:24] <= st_wd_r3_hi[15:8];
			if (we_icount_r4) s_icount_is1    <= st_wdata_is1_r;
			if (we_finst_r0)  s_finst[7:0]    <= st_wd_r4_lo[7:0];
			if (we_finst_r1)  s_finst[15:8]   <= st_wd_r4_lo[15:8];
			if (we_finst_r2)  s_finst[23:16]  <= st_wd_r4_hi[7:0];
			if (we_finst_r3)  s_finst[31:24]  <= st_wd_r4_hi[15:8];
		end
	end

	/* INDEX_FORMAT: 0 none, 1 u16, 2 (and the reserved 3) u32. */
	wire k_ind = s_ifmt != 2'd0;
	wire [23:0] k_u32_b = s_ifmt_u32_r;
	wire [23:0] k_u16_b = s_ifmt_u16_r;
	genvar gb;

	wire [31:0] first_sh;
	assign first_sh[1:0] = k_u16_b[0] ? {s_first[0], 1'b0} : 2'b00;
	generate
		for (gb = 1; gb < 16; gb = gb + 1) begin : g_fsh
			assign first_sh[2*gb +: 2] = ({2{k_u32_b[gb]}} & s_first[2*gb - 2 +: 2]) |
			                             ({2{k_u16_b[gb]}} & s_first[2*gb - 1 +: 2]);
		end
	endgenerate
	wire [31:0] k_a0;
	wire [31:0] k_cm1;
	wire        k_a0_co, cm1_bo_unused;
	assign k_a0[0] = s_ibase[0];
	am_add #(.W(31)) u_a0 (.a(s_ibase[31:1]), .b(first_sh_r[31:1]), .ci(1'b0), .s(k_a0[31:1]), .co(k_a0_co));
	/* Fast 32b nibble-prefix decrementer for k_cm1 = s_count - 1 using pre-registered s_count_lo_z (<= 9 cmos3) */
	wire [7:0] cm1_nib_z;
	wire [7:0] cm1_bin;
	genvar gcm;
	generate
		for (gcm = 0; gcm < 8; gcm = gcm + 1) begin : g_cm1_z
			assign cm1_nib_z[gcm] = ~(|s_count[gcm*4 +: 4]);
		end
		assign cm1_bin[0] = 1'b1;
		assign cm1_bin[1] = cm1_nib_z[0];
		assign cm1_bin[2] = cm1_nib_z[0] && cm1_nib_z[1];
		assign cm1_bin[3] = &cm1_nib_z[2:0];
		assign cm1_bin[4] = s_count_lo_z;
		assign cm1_bin[5] = s_count_lo_z && cm1_nib_z[4];
		assign cm1_bin[6] = s_count_lo_z && cm1_nib_z[4] && cm1_nib_z[5];
		assign cm1_bin[7] = s_count_lo_z && (&cm1_nib_z[6:4]);
		for (gcm = 0; gcm < 8; gcm = gcm + 1) begin : g_cm1_sub
			wire [3:0] sc = s_count[gcm*4 +: 4];
			wire bc = cm1_bin[gcm];
			assign k_cm1[gcm*4 + 0] = sc[0] ^ bc;
			assign k_cm1[gcm*4 + 1] = sc[1] ^ (bc && !sc[0]);
			assign k_cm1[gcm*4 + 2] = sc[2] ^ (bc && !sc[1] && !sc[0]);
			assign k_cm1[gcm*4 + 3] = sc[3] ^ (bc && !sc[2] && !sc[1] && !sc[0]);
		end
	endgenerate
	assign cm1_bo_unused = 1'b0;

	/* Explicit one-hot state flags (replicated FFs so enable/mux fanouts stay <= 16) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_is_idle_r;
	(* keep = "true", dont_touch = "true" *) reg [1:0]  ab_g;
	(* keep = "true", dont_touch = "true" *) reg [17:0] ab_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_is_init1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] st_is_init2_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_is_init3_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] st_is_init4_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] st_is_walk_r;
	reg st_is_drain;
	wire st_is_idle  = st_is_idle_r[0];
	wire st_is_init1 = st_is_init1_r[0];
	wire st_is_init2 = st_is_init2_r[0];
	wire st_is_init3 = st_is_init3_r[0];
	wire st_is_init4 = st_is_init4_r[0];
	wire st_is_walk  = st_is_walk_r[0];

	reg ind, u32;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] ind_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] ind_iv_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] u32_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] u32_cm1_b;

	reg [31:0] k_a0_r;
	reg k_a0_co_r;
	reg [31:0] k_cm1_r;
	reg [31:0] a0;
	reg [LA_W-1:0] l0, lend, lend_m1;
	reg l0_eq_lend;

	wire [31:0] k_alast;
	wire al_co;
	am_add #(.W(32)) al (.a(k_a0_r), .b(k_cm1_r), .ci(1'b0), .s(k_alast), .co(al_co));

	wire [LA_W-1:0] lend_m1_w;
	wire lm1_bo_unused;
	am_sub #(.W(LA_W)) u_lend_m1 (.a(lend), .b({{(LA_W-1){1'b0}}, 1'b1}), .bi(1'b0),
		.d(lend_m1_w), .bo(lm1_bo_unused));

	/* Request side: the line sequence l0..lend, once per instance. */
	reg rq_pend, rq_more, rq_slot;
	reg [LA_W-1:0] rq_l;
	reg [31:0] rq_ileft;
	reg rq_ileft_is1;
	reg rq_wrap_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] rq_wrap_b;
	reg [1:0] nalloc;
	reg [1:0] inflight;

	/* Carry-free LA_W-bit equality checks: l0 == lend and rq_l == lend_m1 */
	localparam integer L_CHUNKS = (LA_W + 2) / 3;
	localparam integer L_CMP_W = L_CHUNKS * 3;
	wire [63:0] l0_pad      = {{(64-LA_W){1'b0}}, l0};
	wire [63:0] lend_pad    = {{(64-LA_W){1'b0}}, lend};
	wire [63:0] rql_pad     = {{(64-LA_W){1'b0}}, rq_l};
	wire [63:0] lend_m1_pad = {{(64-LA_W){1'b0}}, lend_m1};
	wire [L_CMP_W-1:0] l0_ext      = l0_pad[L_CMP_W-1:0];
	wire [L_CMP_W-1:0] lend_ext    = lend_pad[L_CMP_W-1:0];
	wire [L_CMP_W-1:0] rql_ext     = rql_pad[L_CMP_W-1:0];
	wire [L_CMP_W-1:0] lend_m1_ext = lend_m1_pad[L_CMP_W-1:0];
	(* keep = "true" *) wire [L_CHUNKS-1:0] l0_eq_c;
	(* keep = "true" *) wire [L_CHUNKS-1:0] rql_eq_c;
	genvar ge;
	generate
		for (ge = 0; ge < L_CHUNKS; ge = ge + 1) begin : g_eq_chunks
			assign l0_eq_c[ge]  = (l0_ext[3*ge +: 3]   == lend_ext[3*ge +: 3]);
			assign rql_eq_c[ge] = (rql_ext[3*ge +: 3] == lend_m1_ext[3*ge +: 3]);
		end
	endgenerate
	(* keep = "true" *) wire l0_eq_lo  = &l0_eq_c[L_CHUNKS/2-1:0];
	(* keep = "true" *) wire l0_eq_hi  = &l0_eq_c[L_CHUNKS-1:L_CHUNKS/2];
	(* keep = "true" *) wire rql_eq_lo = &rql_eq_c[L_CHUNKS/2-1:0];
	(* keep = "true" *) wire rql_eq_hi = &rql_eq_c[L_CHUNKS-1:L_CHUNKS/2];
	wire l0_eq_lend_w  = l0_eq_lo && l0_eq_hi;
	wire rql_eq_lm1_w  = rql_eq_lo && rql_eq_hi;

	wire [LA_W-1:0] rql_next;
	wire [31:0] rqileft_next;
	wire rql_hi_co_unused, rqi_bo_unused;
	reg rql_lo_all1;
	wire rql_g0  = &rq_l[3:0];
	wire rql_g1  = &rq_l[7:4];
	wire rql_g2  = &rq_l[11:8];
	wire rql_c4  = rql_g0;
	wire rql_c8  = rql_g0 && rql_g1;
	wire rql_c12 = rql_g0 && rql_g1 && rql_g2;
	assign rql_next[0]  = ~rq_l[0];
	assign rql_next[1]  = rq_l[1]  ^ rq_l[0];
	assign rql_next[2]  = rq_l[2]  ^ (&rq_l[1:0]);
	assign rql_next[3]  = rq_l[3]  ^ (&rq_l[2:0]);
	assign rql_next[4]  = rq_l[4]  ^ rql_c4;
	assign rql_next[5]  = rq_l[5]  ^ (rql_c4 && rq_l[4]);
	assign rql_next[6]  = rq_l[6]  ^ (rql_c4 && (&rq_l[5:4]));
	assign rql_next[7]  = rq_l[7]  ^ (rql_c4 && (&rq_l[6:4]));
	assign rql_next[8]  = rq_l[8]  ^ rql_c8;
	assign rql_next[9]  = rq_l[9]  ^ (rql_c8 && rq_l[8]);
	assign rql_next[10] = rq_l[10] ^ (rql_c8 && (&rq_l[9:8]));
	assign rql_next[11] = rq_l[11] ^ (rql_c8 && (&rq_l[10:8]));
	assign rql_next[12] = rq_l[12] ^ rql_c12;
	wire [5:0] sel_rql_b;
	wire [63:0] ka0_ext;
	wire rql_lo_all1_nxt = sel_rql_b[0] ? (&ka0_ext[LINE_SHIFT+12:LINE_SHIFT]) :
	                       (rq_wrap_b[0] ? (&l0[12:0]) : (&rq_l[12:1] && !rq_l[0]));
	/* Fast 4-bit nibble-prefix incrementer for rq_l[LA_W-1:13] (<= 6 cmos3) */
	localparam integer RQL_HI_W = LA_W - 13;
	localparam integer RQL_PAD_W = ((RQL_HI_W + 3) / 4) * 4;
	localparam integer RQL_NIBS = RQL_PAD_W / 4;
	wire [RQL_PAD_W-1:0] rql_hi_pad = {{(RQL_PAD_W-RQL_HI_W){1'b0}}, rq_l[LA_W-1:13]};
	wire [RQL_NIBS-1:0]  rql_hi_nib_all1;
	wire [RQL_NIBS-1:0]  rql_hi_cin;
	wire [RQL_PAD_W-1:0] rql_hi_next_pad;
	genvar grh;
	generate
		for (grh = 0; grh < RQL_NIBS; grh = grh + 1) begin : g_rql_hi_all1
			assign rql_hi_nib_all1[grh] = &rql_hi_pad[grh*4 +: 4];
		end
		assign rql_hi_cin[0] = rql_lo_all1;
		for (grh = 1; grh < RQL_NIBS; grh = grh + 1) begin : g_rql_hi_cin
			assign rql_hi_cin[grh] = rql_lo_all1 && (&rql_hi_nib_all1[grh-1:0]);
		end
		for (grh = 0; grh < RQL_NIBS; grh = grh + 1) begin : g_rql_hi_sum
			wire [3:0] rhn = rql_hi_pad[grh*4 +: 4];
			wire rhc = rql_hi_cin[grh];
			assign rql_hi_next_pad[grh*4 + 0] = rhn[0] ^ rhc;
			assign rql_hi_next_pad[grh*4 + 1] = rhn[1] ^ (rhc && rhn[0]);
			assign rql_hi_next_pad[grh*4 + 2] = rhn[2] ^ (rhc && rhn[1] && rhn[0]);
			assign rql_hi_next_pad[grh*4 + 3] = rhn[3] ^ (rhc && rhn[2] && rhn[1] && rhn[0]);
		end
	endgenerate
	assign rql_next[LA_W-1:13] = rql_hi_next_pad[RQL_HI_W-1:0];
	assign rql_hi_co_unused = 1'b0;
	/* Fast 32b nibble-prefix decrementer for rqileft_next = rq_ileft - 1 (<= 10 cmos3) */
	wire [7:0] rqi_nib_z;
	wire [7:0] rqi_lo3_z;
	wire [3:0] rqi_b8_z;
	wire [7:0] rqi_bin;
	genvar grq;
	generate
		for (grq = 0; grq < 8; grq = grq + 1) begin : g_rqi_z
			assign rqi_nib_z[grq] = ~(|rq_ileft[grq*4 +: 4]);
			assign rqi_lo3_z[grq] = ~(|rq_ileft[grq*4 +: 3]);
		end
		for (grq = 0; grq < 4; grq = grq + 1) begin : g_rqi_b8
			assign rqi_b8_z[grq] = rqi_nib_z[2*grq+1] && rqi_nib_z[2*grq];
		end
		assign rqi_bin[0] = 1'b1;
		assign rqi_bin[1] = rqi_nib_z[0];
		assign rqi_bin[2] = rqi_b8_z[0];
		assign rqi_bin[3] = rqi_b8_z[0] && rqi_nib_z[2];
		assign rqi_bin[4] = rqi_b8_z[0] && rqi_b8_z[1];
		assign rqi_bin[5] = (rqi_b8_z[0] && rqi_b8_z[1]) && rqi_nib_z[4];
		assign rqi_bin[6] = (rqi_b8_z[0] && rqi_b8_z[1]) && rqi_b8_z[2];
		assign rqi_bin[7] = (rqi_b8_z[0] && rqi_b8_z[1]) && (rqi_b8_z[2] && rqi_nib_z[6]);
		for (grq = 0; grq < 8; grq = grq + 1) begin : g_rqi_sub
			wire [3:0] rqi_n = rq_ileft[grq*4 +: 4];
			wire rqi_b = rqi_bin[grq];
			assign rqileft_next[grq*4 + 0] = rqi_n[0] ^ rqi_b;
			assign rqileft_next[grq*4 + 1] = rqi_n[1] ^ (rqi_b && !rqi_n[0]);
			assign rqileft_next[grq*4 + 2] = rqi_n[2] ^ (rqi_b && !rqi_n[1] && !rqi_n[0]);
			assign rqileft_next[grq*4 + 3] = rqi_n[3] ^ (rqi_b && rqi_lo3_z[grq]);
		end
	endgenerate
	assign rqi_bo_unused = 1'b0;

	(* keep = "true" *) wire [5:0] rqi_is2_c = cmp32_const_chunks(rq_ileft, 32'd2);
	wire rqi_is2 = &rqi_is2_c;

	/* Line buffers, filled by tag (with 16 buffered write-enables each). */
	reg [LB-1:0] buf0, buf1;
	reg [NHALVES-1:0] buf0_all1, buf1_all1;
	reg [1:0] bv;

	/* Registered response input stage (1-cycle pipeline so rsp_* port_fo/gate_fo <= 16) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rsp_v_r, rsp_tag0_r;
	reg rsp_err_r;
	reg [LB-1:0] rsp_d_r;
	reg [NHALVES-1:0] rsp_all1_r;
	wire rd_rsp_in = rsp_valid && !rsp_write;
	wire rd_rsp = rsp_v_r[0];
	wire rd_rsp_ok = rsp_v_r[0] && !rsp_err_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] bv_free0_r, bv_free1_r;
	wire we_buf0_a = rsp_v_r[0] && !rsp_tag0_r[0];
	wire we_buf1_a = rsp_v_r[1] &&  rsp_tag0_r[1];
	wire [NHALVES-1:0] we_buf0_b, we_buf1_b;
	generate
		for (gb = 0; gb < NHALVES; gb = gb + 1) begin : g_buf_we
			assign we_buf0_b[gb] = rsp_v_r[gb % 16] && !rsp_tag0_r[gb % 16];
			assign we_buf1_b[gb] = rsp_v_r[gb % 16] &&  rsp_tag0_r[gb % 16];
		end
	endgenerate

	wire [NHALVES-1:0] rdata_h_all1;
	generate
		for (gb = 0; gb < NHALVES; gb = gb + 1) begin : g_rh_all1
			(* keep = "true" *) wire [3:0] h_c;
			assign h_c[0] = &rsp_rdata[16*gb + 0  +: 4];
			assign h_c[1] = &rsp_rdata[16*gb + 4  +: 4];
			assign h_c[2] = &rsp_rdata[16*gb + 8  +: 4];
			assign h_c[3] = &rsp_rdata[16*gb + 12 +: 4];
			assign rdata_h_all1[gb] = &h_c;
		end
	endgenerate

	/* Emit side. */
	reg e_slot;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] e_slot_b;
	reg [31:0] e_a;
	(* keep = "true", equivalent_register_removal = "no" *) reg [LINE_SHIFT-3:0] e_a_widx0, e_a_widx1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] e_a_w_rep [0:31];
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] e_a4_rep, e_a5_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] e_a1_rep;
	reg [31:0] e_v;
	reg [31:0] e_n;
	reg e_n_is1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] e_n_is1_b;
	reg e_line_cross;
	reg [31:0] e_inst, e_ileft;
	reg e_ileft_is1;

	/* Registered output stage for iv_* */
	reg iv_valid_r, iv_restart_r, iv_last_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] iv_valid_b;
	reg [31:0] iv_index_r, iv_inst_r;

	/* Word selection from buf0 / buf1 (each 2b e_a_w_rep drives 1 bit = 8 loads per FF) */
	wire [31:0] w32;
	generate
		for (gb = 0; gb < 32; gb = gb + 1) begin : g_w32_mux
			localparam integer SGRP = gb / 4;
			wire [1:0] wsel = e_a_w_rep[gb];
			if (LINE_BYTES == 64) begin : g_w32_64
				(* keep = "true" *) wire m0_00 = buf0[{2'b00, wsel, gb[4:0]}];
				(* keep = "true" *) wire m0_01 = buf0[{2'b01, wsel, gb[4:0]}];
				(* keep = "true" *) wire m0_10 = buf0[{2'b10, wsel, gb[4:0]}];
				(* keep = "true" *) wire m0_11 = buf0[{2'b11, wsel, gb[4:0]}];
				(* keep = "true" *) wire m1_00 = buf1[{2'b00, wsel, gb[4:0]}];
				(* keep = "true" *) wire m1_01 = buf1[{2'b01, wsel, gb[4:0]}];
				(* keep = "true" *) wire m1_10 = buf1[{2'b10, wsel, gb[4:0]}];
				(* keep = "true" *) wire m1_11 = buf1[{2'b11, wsel, gb[4:0]}];
				(* keep = "true" *) wire m0_w = e_a5_rep[SGRP] ? (e_a4_rep[SGRP] ? m0_11 : m0_10) : (e_a4_rep[SGRP] ? m0_01 : m0_00);
				(* keep = "true" *) wire m1_w = e_a5_rep[SGRP] ? (e_a4_rep[SGRP] ? m1_11 : m1_10) : (e_a4_rep[SGRP] ? m1_01 : m1_00);
				assign w32[gb] = e_slot_b[SGRP] ? m1_w : m0_w;
			end else begin : g_w32_32
				(* keep = "true" *) wire m0_lo = buf0[{1'b0, wsel, gb[4:0]}];
				(* keep = "true" *) wire m0_hi = buf0[{1'b1, wsel, gb[4:0]}];
				(* keep = "true" *) wire m1_lo = buf1[{1'b0, wsel, gb[4:0]}];
				(* keep = "true" *) wire m1_hi = buf1[{1'b1, wsel, gb[4:0]}];
				(* keep = "true" *) wire w_bit = e_slot_b[SGRP] ?
					(e_a4_rep[SGRP] ? m1_hi : m1_lo) :
					(e_a4_rep[SGRP] ? m0_hi : m0_lo);
				assign w32[gb] = w_bit;
			end
		end
	endgenerate

	wire h0_all1 = e_slot ? buf1_all1[{e_a_widx0, 1'b0}] : buf0_all1[{e_a_widx0, 1'b0}];
	wire h1_all1 = e_slot ? buf1_all1[{e_a_widx1, 1'b1}] : buf0_all1[{e_a_widx1, 1'b1}];
	wire raw_is_restart = ind && s_restart && (u32 ? (h0_all1 && h1_all1) : (e_a[1] ? h1_all1 : h0_all1));

	wire e_have_walk = st_is_walk_r[15] && !ab_r[13] && (!ind || (e_slot ? bv[1] : bv[0]));
	wire out_free = !iv_valid_r || iv_ready;
	wire take = e_have_walk && out_free;

	assign iv_valid   = iv_valid_r;
	assign iv_index   = iv_index_r;
	assign iv_inst    = iv_inst_r;
	assign iv_restart = iv_restart_r;
	assign iv_last    = iv_last_r;
	assign busy       = !st_is_idle || iv_valid_r;

	wire inst_end = e_n_is1;
	(* keep = "true" *) wire e_have_inst = st_is_walk_r[14] && inst_end && (!ind || (e_slot ? bv[1] : bv[0]));
	wire [31:0] e_anext;
	wire [31:0] ev_next;
	wire [31:0] einst_next;
	wire [31:0] en_next;
	wire [31:0] eileft_next;
	wire ad_co_unused, ev_co_unused, ei_co_unused, en_bo_unused, eil_bo_unused;

	wire ea_c2 = u32_cm1_b[0] ? 1'b1 : e_a[1];
	wire ea_c3 = e_a[2] && ea_c2;
	wire ea_c4 = e_a[3] && ea_c3;
	wire ea_ci_hi = u32_cm1_b[0] ? (&e_a[4:2]) : (&e_a[4:1]);
	assign e_anext[0] = e_a[0];
	assign e_anext[1] = u32_cm1_b[0] ? e_a[1] : ~e_a[1];
	assign e_anext[2] = e_a[2] ^ ea_c2;
	assign e_anext[3] = e_a[3] ^ ea_c3;
	assign e_anext[4] = e_a[4] ^ ea_c4;
	am_add #(.W(27)) ad (.a(e_a[31:5]), .b(27'd0), .ci(ea_ci_hi), .s(e_anext[31:5]), .co(ad_co_unused));
	wire [7:0] ev_n0, ev_n1, ev_n2, ev_n3;
	wire ev_c0, ev_c1, ev_c2, ev_c3;
	am_add #(.W(8)) u_ev_inc0 (.a(e_v[7:0]),   .b(8'd0), .ci(1'b1), .s(ev_n0), .co(ev_c0));
	am_add #(.W(8)) u_ev_inc1 (.a(e_v[15:8]),  .b(8'd0), .ci(1'b1), .s(ev_n1), .co(ev_c1));
	am_add #(.W(8)) u_ev_inc2 (.a(e_v[23:16]), .b(8'd0), .ci(1'b1), .s(ev_n2), .co(ev_c2));
	am_add #(.W(8)) u_ev_inc3 (.a(e_v[31:24]), .b(8'd0), .ci(1'b1), .s(ev_n3), .co(ev_c3));
	wire ev_all_0 = &e_v[7:0];
	wire ev_all_1 = &e_v[15:0];
	wire ev_all_2 = &e_v[23:0];
	assign ev_next = {
		ev_all_2 ? ev_n3 : e_v[31:24],
		ev_all_1 ? ev_n2 : e_v[23:16],
		ev_all_0 ? ev_n1 : e_v[15:8],
		ev_n0
	};
	assign ev_co_unused = ev_c0 & ev_c1 & ev_c2 & ev_c3;

	wire [7:0] ei_n0, ei_n1, ei_n2, ei_n3;
	wire ei_c0, ei_c1, ei_c2, ei_c3;
	am_add #(.W(8)) u_einst_inc0 (.a(e_inst[7:0]),   .b(8'd0), .ci(1'b1), .s(ei_n0), .co(ei_c0));
	am_add #(.W(8)) u_einst_inc1 (.a(e_inst[15:8]),  .b(8'd0), .ci(1'b1), .s(ei_n1), .co(ei_c1));
	am_add #(.W(8)) u_einst_inc2 (.a(e_inst[23:16]), .b(8'd0), .ci(1'b1), .s(ei_n2), .co(ei_c2));
	am_add #(.W(8)) u_einst_inc3 (.a(e_inst[31:24]), .b(8'd0), .ci(1'b1), .s(ei_n3), .co(ei_c3));
	wire ei_all_0 = &e_inst[7:0];
	wire ei_all_1 = &e_inst[15:0];
	wire ei_all_2 = &e_inst[23:0];
	assign einst_next = {
		ei_all_2 ? ei_n3 : e_inst[31:24],
		ei_all_1 ? ei_n2 : e_inst[23:16],
		ei_all_0 ? ei_n1 : e_inst[15:8],
		ei_n0
	};
	assign ei_co_unused = ei_c0 & ei_c1 & ei_c2 & ei_c3;
	/* Fast 32b nibble-prefix decrementers for en_next = e_n - 1 and eileft_next = e_ileft - 1 (<= 9 cmos3) */
	wire [7:0] en_nib_z, en_lo3_z, eil_nib_z, eil_lo3_z;
	wire [3:0] en_b8_z, eil_b8_z;
	wire [7:0] en_bin, eil_bin;
	genvar ged;
	generate
		for (ged = 0; ged < 8; ged = ged + 1) begin : g_ed_z
			assign en_nib_z[ged]  = ~(|e_n[ged*4 +: 4]);
			assign en_lo3_z[ged]  = ~(|e_n[ged*4 +: 3]);
			assign eil_nib_z[ged] = ~(|e_ileft[ged*4 +: 4]);
			assign eil_lo3_z[ged] = ~(|e_ileft[ged*4 +: 3]);
		end
		for (ged = 0; ged < 4; ged = ged + 1) begin : g_ed_b8
			assign en_b8_z[ged]  = en_nib_z[2*ged+1]  && en_nib_z[2*ged];
			assign eil_b8_z[ged] = eil_nib_z[2*ged+1] && eil_nib_z[2*ged];
		end
		assign en_bin[0] = 1'b1;
		assign en_bin[1] = en_nib_z[0];
		assign en_bin[2] = en_b8_z[0];
		assign en_bin[3] = en_b8_z[0] && en_nib_z[2];
		assign en_bin[4] = en_b8_z[0] && en_b8_z[1];
		assign en_bin[5] = (en_b8_z[0] && en_b8_z[1]) && en_nib_z[4];
		assign en_bin[6] = (en_b8_z[0] && en_b8_z[1]) && en_b8_z[2];
		assign en_bin[7] = (en_b8_z[0] && en_b8_z[1]) && (en_b8_z[2] && en_nib_z[6]);
		assign eil_bin[0] = 1'b1;
		assign eil_bin[1] = eil_nib_z[0];
		assign eil_bin[2] = eil_b8_z[0];
		assign eil_bin[3] = eil_b8_z[0] && eil_nib_z[2];
		assign eil_bin[4] = eil_b8_z[0] && eil_b8_z[1];
		assign eil_bin[5] = (eil_b8_z[0] && eil_b8_z[1]) && eil_nib_z[4];
		assign eil_bin[6] = (eil_b8_z[0] && eil_b8_z[1]) && eil_b8_z[2];
		assign eil_bin[7] = (eil_b8_z[0] && eil_b8_z[1]) && (eil_b8_z[2] && eil_nib_z[6]);
		for (ged = 0; ged < 8; ged = ged + 1) begin : g_ed_sub
			wire [3:0] enn  = e_n[ged*4 +: 4];
			wire [3:0] eiln = e_ileft[ged*4 +: 4];
			wire enb  = en_bin[ged];
			wire eilb = eil_bin[ged];
			assign en_next[ged*4 + 0]     = enn[0]  ^ enb;
			assign en_next[ged*4 + 1]     = enn[1]  ^ (enb  && !enn[0]);
			assign en_next[ged*4 + 2]     = enn[2]  ^ (enb  && !enn[1]  && !enn[0]);
			assign en_next[ged*4 + 3]     = enn[3]  ^ (enb  && en_lo3_z[ged]);
			assign eileft_next[ged*4 + 0] = eiln[0] ^ eilb;
			assign eileft_next[ged*4 + 1] = eiln[1] ^ (eilb && !eiln[0]);
			assign eileft_next[ged*4 + 2] = eiln[2] ^ (eilb && !eiln[1] && !eiln[0]);
			assign eileft_next[ged*4 + 3] = eiln[3] ^ (eilb && eil_lo3_z[ged]);
		end
	endgenerate
	assign en_bo_unused  = 1'b0;
	assign eil_bo_unused = 1'b0;

	(* keep = "true" *) wire [5:0] en_is2_c = cmp32_const_chunks(e_n, 32'd2);
	(* keep = "true" *) wire [5:0] eil_is2_c = cmp32_const_chunks(e_ileft, 32'd2);
	wire en_is2 = &en_is2_c;
	wire eil_is2 = &eil_is2_c;

	/* Line boundary crossing pre-registered in e_line_cross */
	wire pop = st_is_walk_r[1] && !ab_r[12] && ind_b[4] && (e_slot_b[0] ? bv[1] : bv[0]) && (!iv_valid_b[0] || iv_ready) && (e_n_is1_b[0] || e_line_cross);
	wire rq_cand = !rq_pend && st_is_walk_r[2] && !ab_r[12] && ind_b[5] && rq_more;
	wire rq_new = rq_cand && (!nalloc[1] || pop);

	assign req_valid = rq_pend;
	assign req_write = 1'b0;
	assign req_line = rq_l;
	assign req_be = {LINE_BYTES{1'b0}};
	assign req_wdata = {LB{1'b0}};
	assign req_tag = {7'd0, rq_slot};
	wire rq_take = rq_pend && req_ready;

	wire [1:0] inflight_next;
	assign inflight_next[1] = (inflight[1] && (rq_take || !rd_rsp)) ||
		(inflight[0] && rq_take && !rd_rsp);
	assign inflight_next[0] = (inflight[1] && !rq_take && rd_rsp) ||
		(inflight[0] && (rq_take == rd_rsp)) ||
		(!inflight[1] && !inflight[0] && rq_take && !rd_rsp);

	wire rq_pend_next     = !rq_take && (rq_pend || rq_new);
	wire rq_wrap_next     = st_is_init3_r[12] ? l0_eq_lend_w : (rq_take ? (rq_wrap_b[0] ? l0_eq_lend : rql_eq_lm1_w) : rq_wrap_b[0]);
	wire rq_ileft_is1_nxt = st_is_init2_r[0]  ? s_icount_is1 : ((rq_take && rq_wrap_b[1]) ? rqi_is2 : rq_ileft_is1);

	/* Independent replicated clock-enables and mux selects (no collapsible buffers, fanout <= 16) */
	wire [3:0] ce_a0_b, ce_l0_b, ce_lend_b;
	wire [2:0] ce_lm1_b;
	wire [3:0] ce_ea_b, ce_ev_b, ce_en_b, ce_einst_b, ce_eil_b;
	wire [1:0] ce_rql_b, ce_rqi_b;
	wire [3:0] ce_ivi_b, ce_ivinst_b;
	wire [6:0] ce_ea_rep_b;
	wire [3:0] sel_ea_rep_b, sel_rqi_b;
	(* keep = "true" *) wire [7:0] sel_ea_b, sel_ev_b, sel_en_b;
	wire [7:0] sel_ei_b, sel_eil_b;

	assign ce_a0_b[0]   = st_is_init2_r[1];
	assign ce_a0_b[1]   = st_is_init2_r[2];
	assign ce_a0_b[2]   = st_is_init2_r[3];
	assign ce_a0_b[3]   = st_is_init2_r[4];
	assign ce_l0_b[0]   = st_is_init2_r[5];
	assign ce_l0_b[1]   = st_is_init2_r[6];
	assign ce_l0_b[2]   = st_is_init2_r[7];
	assign ce_l0_b[3]   = st_is_init2_r[8];
	assign ce_lend_b[0] = st_is_init2_r[9];
	assign ce_lend_b[1] = st_is_init2_r[10];
	assign ce_lend_b[2] = st_is_init2_r[11];
	assign ce_lend_b[3] = st_is_init2_r[12];
	assign ce_lm1_b[0]  = st_is_init3_r[1];
	assign ce_lm1_b[1]  = st_is_init3_r[2];
	assign ce_lm1_b[2]  = st_is_init3_r[3];

	wire e_have_walk_0  = st_is_walk_r[3]  && !ab_r[13] && (!ind_b[0] || (e_slot_b[0] ? bv[1] : bv[0])) && (!iv_valid_b[0] || iv_ready);
	wire e_have_walk_1  = st_is_walk_r[4]  && !ab_r[13] && (!ind_b[1] || (e_slot_b[1] ? bv[1] : bv[0])) && (!iv_valid_b[1] || iv_ready);
	wire e_have_walk_2  = st_is_walk_r[5]  && !ab_r[13] && (!ind_b[2] || (e_slot_b[2] ? bv[1] : bv[0])) && (!iv_valid_b[2] || iv_ready);
	wire e_have_walk_3  = st_is_walk_r[6]  && !ab_r[13] && (!ind_b[3] || (e_slot_b[3] ? bv[1] : bv[0])) && (!iv_valid_b[3] || iv_ready);
	wire e_have_walk_4  = st_is_walk_r[7]  && !ab_r[13] && (!ind_b[4] || (e_slot_b[4] ? bv[1] : bv[0])) && (!iv_valid_b[4] || iv_ready);
	wire e_have_walk_5  = st_is_walk_r[8]  && !ab_r[14] && (!ind_b[5] || (e_slot_b[5] ? bv[1] : bv[0])) && (!iv_valid_b[5] || iv_ready);
	wire e_have_walk_6  = st_is_walk_r[9]  && !ab_r[14] && (!ind_b[6] || (e_slot_b[6] ? bv[1] : bv[0])) && (!iv_valid_b[6] || iv_ready);
	wire e_have_walk_7  = st_is_walk_r[10] && !ab_r[14] && (!ind_b[7] || (e_slot_b[7] ? bv[1] : bv[0])) && (!iv_valid_b[7] || iv_ready);
	wire e_have_walk_8  = st_is_walk_r[11] && !ab_r[14] && (!ind_b[0] || (e_slot_b[1] ? bv[1] : bv[0])) && (!iv_valid_b[2] || iv_ready);
	wire e_have_walk_9  = st_is_walk_r[12] && !ab_r[15] && (!ind_b[1] || (e_slot_b[2] ? bv[1] : bv[0])) && (!iv_valid_b[3] || iv_ready);
	wire e_have_walk_10 = st_is_walk_r[13] && !ab_r[15] && (!ind_b[2] || (e_slot_b[3] ? bv[1] : bv[0])) && (!iv_valid_b[4] || iv_ready);
	wire e_have_walk_11 = st_is_walk_r[16] && !ab_r[15] && (!ind_b[3] || (e_slot_b[4] ? bv[1] : bv[0])) && (!iv_valid_b[5] || iv_ready);
	wire e_have_walk_12 = st_is_walk_r[17] && !ab_r[15] && (!ind_b[4] || (e_slot_b[5] ? bv[1] : bv[0])) && (!iv_valid_b[6] || iv_ready);
	wire e_have_walk_13 = st_is_walk_r[18] && !ab_r[16] && (!ind_b[5] || (e_slot_b[6] ? bv[1] : bv[0])) && (!iv_valid_b[7] || iv_ready);
	wire e_have_inst_0 = st_is_walk_r[6]  && !ab_r[16] && e_n_is1_b[1] && (!ind_b[7] || (e_slot_b[4] ? bv[1] : bv[0])) && (!iv_valid_b[4] || iv_ready);
	wire e_have_inst_1 = st_is_walk_r[7]  && !ab_r[16] && e_n_is1_b[2] && (!ind_b[7] || (e_slot_b[5] ? bv[1] : bv[0])) && (!iv_valid_b[5] || iv_ready);
	wire e_have_inst_2 = st_is_walk_r[11] && !ab_r[17] && e_n_is1_b[3] && (!ind_b[6] || (e_slot_b[6] ? bv[1] : bv[0])) && (!iv_valid_b[6] || iv_ready);
	wire e_have_inst_3 = st_is_walk_r[12] && !ab_r[17] && e_n_is1_b[1] && (!ind_b[5] || (e_slot_b[7] ? bv[1] : bv[0])) && (!iv_valid_b[7] || iv_ready);

	assign ce_ea_b[0]     = st_is_init4_r[1]  || e_have_walk_8;
	assign ce_ea_b[1]     = st_is_init4_r[2]  || e_have_walk_9;
	assign ce_ea_b[2]     = st_is_init4_r[18] || e_have_walk_10;
	assign ce_ea_b[3]     = st_is_init4_r[19] || e_have_walk_11;
	assign ce_ea_rep_b[0] = st_is_init4_r[3]  || e_have_walk_12;
	assign ce_ea_rep_b[1] = st_is_init4_r[4]  || e_have_walk_13;
	assign ce_ea_rep_b[2] = st_is_init4_r[5]  || e_have_walk_4;
	assign ce_ea_rep_b[3] = st_is_init4_r[6]  || e_have_walk_5;
	assign ce_ea_rep_b[4] = st_is_init4_r[7]  || e_have_walk_6;
	assign ce_ea_rep_b[5] = st_is_init4_r[8]  || e_have_walk_7;
	assign ce_ea_rep_b[6] = st_is_init4_r[28] || e_have_walk_6;
	assign ce_ev_b[0]     = st_is_init4_r[9]  || e_have_walk_8;
	assign ce_ev_b[1]     = st_is_init4_r[10] || e_have_walk_9;
	assign ce_ev_b[2]     = st_is_init4_r[20] || e_have_walk_10;
	assign ce_ev_b[3]     = st_is_init4_r[21] || e_have_walk_11;
	assign ce_en_b[0]     = st_is_init4_r[11] || e_have_walk_12;
	assign ce_en_b[1]     = st_is_init4_r[12] || e_have_walk_13;
	assign ce_en_b[2]     = st_is_init4_r[22] || e_have_walk_0;
	assign ce_en_b[3]     = st_is_init4_r[23] || e_have_walk_1;

	assign ce_einst_b[0]  = st_is_init4_r[13] || e_have_inst_0;
	assign ce_einst_b[1]  = st_is_init4_r[14] || e_have_inst_1;
	assign ce_einst_b[2]  = st_is_init4_r[18] || e_have_inst_2;
	assign ce_einst_b[3]  = st_is_init4_r[19] || e_have_inst_3;
	assign ce_eil_b[0]    = st_is_init4_r[15] || e_have_inst_0;
	assign ce_eil_b[1]    = st_is_init4_r[16] || e_have_inst_1;
	assign ce_eil_b[2]    = st_is_init4_r[20] || e_have_inst_2;
	assign ce_eil_b[3]    = st_is_init4_r[21] || e_have_inst_3;

	assign ce_rql_b[0]    = st_is_init2_r[13] || rq_take;
	assign ce_rql_b[1]    = st_is_init2_r[14] || rq_take;
	assign ce_rqi_b[0]    = st_is_init2_r[15] || (rq_take && rq_wrap_b[0]);
	assign ce_rqi_b[1]    = st_is_init2_r[16] || (rq_take && rq_wrap_b[1]);

	assign ce_ivi_b[0]    = e_have_walk_0;
	assign ce_ivi_b[1]    = e_have_walk_1;
	assign ce_ivi_b[2]    = e_have_walk_2;
	assign ce_ivi_b[3]    = e_have_walk_3;
	assign ce_ivinst_b[0] = e_have_walk_4;
	assign ce_ivinst_b[1] = e_have_walk_5;
	assign ce_ivinst_b[2] = e_have_walk_6;
	assign ce_ivinst_b[3] = e_have_walk_7;

	assign sel_ea_b[0] = st_is_init4_r[17] || e_n_is1_b[1];
	assign sel_ea_b[1] = st_is_init4_r[18] || e_n_is1_b[2];
	assign sel_ea_b[2] = st_is_init4_r[19] || e_n_is1_b[3];
	assign sel_ea_b[3] = st_is_init4_r[20] || e_n_is1_b[1];
	assign sel_ea_b[4] = st_is_init4_r[24] || e_n_is1_b[2];
	assign sel_ea_b[5] = st_is_init4_r[25] || e_n_is1_b[3];
	assign sel_ea_b[6] = st_is_init4_r[26] || e_n_is1_b[1];
	assign sel_ea_b[7] = st_is_init4_r[27] || e_n_is1_b[2];
	assign sel_ea_rep_b[0] = st_is_init4_r[21] || e_n_is1_b[2];
	assign sel_ea_rep_b[1] = st_is_init4_r[22] || e_n_is1_b[3];
	assign sel_ea_rep_b[2] = st_is_init4_r[23] || e_n_is1_b[1];
	assign sel_ea_rep_b[3] = st_is_init4_r[1]  || e_n_is1_b[2];
	assign sel_ev_b[0] = st_is_init4_r[2]  || e_n_is1_b[3];
	assign sel_ev_b[1] = st_is_init4_r[3]  || e_n_is1_b[1];
	assign sel_ev_b[2] = st_is_init4_r[4]  || e_n_is1_b[2];
	assign sel_ev_b[3] = st_is_init4_r[5]  || e_n_is1_b[3];
	assign sel_ev_b[4] = st_is_init4_r[10] || e_n_is1_b[1];
	assign sel_ev_b[5] = st_is_init4_r[11] || e_n_is1_b[2];
	assign sel_ev_b[6] = st_is_init4_r[12] || e_n_is1_b[3];
	assign sel_ev_b[7] = st_is_init4_r[13] || e_n_is1_b[1];
	assign sel_en_b[0] = st_is_init4_r[6]  || e_n_is1_b[1];
	assign sel_en_b[1] = st_is_init4_r[7]  || e_n_is1_b[2];
	assign sel_en_b[2] = st_is_init4_r[8]  || e_n_is1_b[3];
	assign sel_en_b[3] = st_is_init4_r[9]  || e_n_is1_b[1];
	assign sel_en_b[4] = st_is_init4_r[14] || e_n_is1_b[2];
	assign sel_en_b[5] = st_is_init4_r[15] || e_n_is1_b[3];
	assign sel_en_b[6] = st_is_init4_r[16] || e_n_is1_b[1];
	assign sel_en_b[7] = st_is_init4_r[29] || e_n_is1_b[2];
	assign sel_ei_b[0]     = st_is_init4_r[10];
	assign sel_ei_b[1]     = st_is_init4_r[11];
	assign sel_ei_b[2]     = st_is_init4_r[12];
	assign sel_ei_b[3]     = st_is_init4_r[13];
	assign sel_ei_b[4]     = st_is_init4_r[28];
	assign sel_ei_b[5]     = st_is_init4_r[29];
	assign sel_ei_b[6]     = st_is_init4_r[30];
	assign sel_ei_b[7]     = st_is_init4_r[31];
	assign sel_eil_b[0]    = st_is_init4_r[14];
	assign sel_eil_b[1]    = st_is_init4_r[15];
	assign sel_eil_b[2]    = st_is_init4_r[16];
	assign sel_eil_b[3]    = st_is_init4_r[17];
	assign sel_eil_b[4]    = st_is_init4_r[18];
	assign sel_eil_b[5]    = st_is_init4_r[19];
	assign sel_eil_b[6]    = st_is_init4_r[20];
	assign sel_eil_b[7]    = st_is_init4_r[21];
	assign sel_rql_b[0]    = st_is_init2_r[17];
	assign sel_rql_b[1]    = st_is_init2_r[18];
	assign sel_rql_b[2]    = st_is_init2_r[19];
	assign sel_rql_b[3]    = st_is_init2_r[20];
	assign sel_rql_b[4]    = st_is_init2_r[21];
	assign sel_rql_b[5]    = st_is_init2_r[22];
	assign sel_rqi_b[0]    = st_is_init2_r[17];
	assign sel_rqi_b[1]    = st_is_init2_r[18];
	assign sel_rqi_b[2]    = st_is_init2_r[19];
	assign sel_rqi_b[3]    = st_is_init2_r[20];

	wire [31:0] next_ea_val = {
		sel_ea_b[7] ? a0[31:28] : e_anext[31:28],
		sel_ea_b[6] ? a0[27:24] : e_anext[27:24],
		sel_ea_b[5] ? a0[23:20] : e_anext[23:20],
		sel_ea_b[4] ? a0[19:16] : e_anext[19:16],
		sel_ea_b[3] ? a0[15:12] : e_anext[15:12],
		sel_ea_b[2] ? a0[11:8]  : e_anext[11:8],
		sel_ea_b[1] ? a0[7:4]   : e_anext[7:4],
		sel_ea_b[0] ? a0[3:0]   : e_anext[3:0]
	};
	wire [31:0] next_ev_val = {
		sel_ev_b[7] ? s_first[31:28] : ev_next[31:28],
		sel_ev_b[6] ? s_first[27:24] : ev_next[27:24],
		sel_ev_b[5] ? s_first[23:20] : ev_next[23:20],
		sel_ev_b[4] ? s_first[19:16] : ev_next[19:16],
		sel_ev_b[3] ? s_first[15:12] : ev_next[15:12],
		sel_ev_b[2] ? s_first[11:8]  : ev_next[11:8],
		sel_ev_b[1] ? s_first[7:4]   : ev_next[7:4],
		sel_ev_b[0] ? s_first[3:0]   : ev_next[3:0]
	};
	wire [31:0] next_en_val = {
		sel_en_b[7] ? s_count[31:28] : en_next[31:28],
		sel_en_b[6] ? s_count[27:24] : en_next[27:24],
		sel_en_b[5] ? s_count[23:20] : en_next[23:20],
		sel_en_b[4] ? s_count[19:16] : en_next[19:16],
		sel_en_b[3] ? s_count[15:12] : en_next[15:12],
		sel_en_b[2] ? s_count[11:8]  : en_next[11:8],
		sel_en_b[1] ? s_count[7:4]   : en_next[7:4],
		sel_en_b[0] ? s_count[3:0]   : en_next[3:0]
	};
	wire [31:0] next_ei_val = {
		sel_ei_b[7] ? s_finst[31:28] : einst_next[31:28],
		sel_ei_b[6] ? s_finst[27:24] : einst_next[27:24],
		sel_ei_b[5] ? s_finst[23:20] : einst_next[23:20],
		sel_ei_b[4] ? s_finst[19:16] : einst_next[19:16],
		sel_ei_b[3] ? s_finst[15:12] : einst_next[15:12],
		sel_ei_b[2] ? s_finst[11:8]  : einst_next[11:8],
		sel_ei_b[1] ? s_finst[7:4]   : einst_next[7:4],
		sel_ei_b[0] ? s_finst[3:0]   : einst_next[3:0]
	};
	wire [31:0] next_eil_val = {
		sel_eil_b[7] ? s_icount[31:28] : eileft_next[31:28],
		sel_eil_b[6] ? s_icount[27:24] : eileft_next[27:24],
		sel_eil_b[5] ? s_icount[23:20] : eileft_next[23:20],
		sel_eil_b[4] ? s_icount[19:16] : eileft_next[19:16],
		sel_eil_b[3] ? s_icount[15:12] : eileft_next[15:12],
		sel_eil_b[2] ? s_icount[11:8]  : eileft_next[11:8],
		sel_eil_b[1] ? s_icount[7:4]   : eileft_next[7:4],
		sel_eil_b[0] ? s_icount[3:0]   : eileft_next[3:0]
	};
	wire [31:0] s_ibase_hi_p1;
	wire s_ib_p1_co_unused;
	am_add #(.W(32)) u_ib_p1 (.a(s_ibase_hi), .b(32'd0), .ci(1'b1), .s(s_ibase_hi_p1), .co(s_ib_p1_co_unused));
	assign ka0_ext = {k_a0_co_r ? s_ibase_hi_p1 : s_ibase_hi, k_a0_r};
	wire [63:0] kalast_ext = {(k_a0_co_r || al_co) ? s_ibase_hi_p1 : s_ibase_hi, k_alast};
	wire [LA_W-1:0] next_rql_val;
	generate
		if (LA_W > 24) begin : g_rql_hi
			assign next_rql_val = {
				sel_rql_b[5] ? ka0_ext[ADDR_W-1:LINE_SHIFT+24]      : (rq_wrap_b[5] ? l0[LA_W-1:24] : rql_next[LA_W-1:24]),
				sel_rql_b[4] ? ka0_ext[LINE_SHIFT+23:LINE_SHIFT+19] : (rq_wrap_b[4] ? l0[23:19]    : rql_next[23:19]),
				sel_rql_b[3] ? ka0_ext[LINE_SHIFT+18:LINE_SHIFT+14] : (rq_wrap_b[3] ? l0[18:14]    : rql_next[18:14]),
				sel_rql_b[2] ? ka0_ext[LINE_SHIFT+13:LINE_SHIFT+10] : (rq_wrap_b[2] ? l0[13:10]    : rql_next[13:10]),
				sel_rql_b[1] ? ka0_ext[LINE_SHIFT+9:LINE_SHIFT+5]   : (rq_wrap_b[1] ? l0[9:5]      : rql_next[9:5]),
				sel_rql_b[0] ? ka0_ext[LINE_SHIFT+4:LINE_SHIFT]     : (rq_wrap_b[0] ? l0[4:0]      : rql_next[4:0])
			};
		end else begin : g_rql_24
			assign next_rql_val = {
				sel_rql_b[4] ? ka0_ext[LINE_SHIFT+23:LINE_SHIFT+19] : (rq_wrap_b[4] ? l0[23:19]    : rql_next[23:19]),
				sel_rql_b[3] ? ka0_ext[LINE_SHIFT+18:LINE_SHIFT+14] : (rq_wrap_b[3] ? l0[18:14]    : rql_next[18:14]),
				sel_rql_b[2] ? ka0_ext[LINE_SHIFT+13:LINE_SHIFT+10] : (rq_wrap_b[2] ? l0[13:10]    : rql_next[13:10]),
				sel_rql_b[1] ? ka0_ext[LINE_SHIFT+9:LINE_SHIFT+5]   : (rq_wrap_b[1] ? l0[9:5]      : rql_next[9:5]),
				sel_rql_b[0] ? ka0_ext[LINE_SHIFT+4:LINE_SHIFT]     : (rq_wrap_b[0] ? l0[4:0]      : rql_next[4:0])
			};
		end
	endgenerate
	wire [31:0] next_rqi_val = {
		sel_rqi_b[3] ? s_icount[31:24] : rqileft_next[31:24],
		sel_rqi_b[2] ? s_icount[23:16] : rqileft_next[23:16],
		sel_rqi_b[1] ? s_icount[15:8]  : rqileft_next[15:8],
		sel_rqi_b[0] ? s_icount[7:0]   : rqileft_next[7:0]
	};

	wire [31:0] next_iv_index;
	generate
		for (gb = 0; gb < 16; gb = gb + 1) begin : g_iv_idx_mux
			localparam integer RGRP = gb / 8;
			localparam integer IGRP = gb / 4;
			assign next_iv_index[gb] = ind_iv_b[IGRP] ?
				(u32_b[RGRP] ? w32[gb] : (e_a1_rep[RGRP] ? w32[gb + 16] : w32[gb])) :
				e_v[gb];
			assign next_iv_index[gb + 16] = ind_iv_b[IGRP + 4] ?
				(u32_b[RGRP + 2] ? w32[gb + 16] : 1'b0) :
				e_v[gb + 16];
		end
	endgenerate

	integer bi, wi;
	always @(posedge clk) begin
		rsp_err_r  <= rsp_error;
		rsp_d_r    <= rsp_rdata;
		rsp_all1_r <= rdata_h_all1;
		for (bi = 0; bi < NHALVES; bi = bi + 1) begin
			if (we_buf0_b[bi])
				buf0[16*bi +: 16] <= rsp_d_r[16*bi +: 16];
			if (we_buf1_b[bi])
				buf1[16*bi +: 16] <= rsp_d_r[16*bi +: 16];
		end
		if (we_buf0_a)
			buf0_all1 <= rsp_all1_r;
		if (we_buf1_a)
			buf1_all1 <= rsp_all1_r;
	end

	/* Flattened next-state logic for bv, bv_free*_r, and nalloc to avoid chained priority trees */
	wire drain_done = st_is_drain && !rq_pend && (rd_rsp ? (inflight == 2'd1) : (inflight == 2'd0));
	wire [1:0] nalloc_next;
	assign nalloc_next[1] = !drain_done && (
		(nalloc[1] && (rq_cand || !pop)) ||
		(nalloc[0] && rq_cand && !pop)
	);
	assign nalloc_next[0] = !drain_done && (
		(nalloc[1] && !rq_cand && pop) ||
		(nalloc[0] && (rq_cand == pop)) ||
		(!nalloc[1] && !nalloc[0] && rq_cand && !pop)
	);
	wire rq_more_next = ab_r[12] ? 1'b0 :
		st_is_init4_r[1] ? ind :
		(st_is_drain && drain_done) ? 1'b0 :
		(rq_take && rq_wrap_r && rq_ileft_is1) ? 1'b0 : rq_more;
	wire bv0_next = drain_done ? 1'b0 : (pop && !e_slot) ? 1'b0 : (rd_rsp_ok && !rsp_tag0_r[0]) ? 1'b1 : bv[0];
	wire bv1_next = drain_done ? 1'b0 : (pop &&  e_slot) ? 1'b0 : (rd_rsp_ok &&  rsp_tag0_r[1]) ? 1'b1 : bv[1];
	wire bv0_free_next = drain_done ? 1'b1 : (pop && !e_slot) ? 1'b1 : (rd_rsp_ok && !rsp_tag0_r[0]) ? 1'b0 : bv_free0_r[0];
	wire bv1_free_next = drain_done ? 1'b1 : (pop &&  e_slot) ? 1'b1 : (rd_rsp_ok &&  rsp_tag0_r[1]) ? 1'b0 : bv_free1_r[0];

	wire [1:0] next_ea_w_val_0 = sel_ea_rep_b[0] ? a0[3:2] : e_anext[3:2];
	wire [1:0] next_ea_w_val_1 = sel_ea_rep_b[1] ? a0[3:2] : e_anext[3:2];
	wire [1:0] next_ea_w_val_2 = sel_ea_rep_b[2] ? a0[3:2] : e_anext[3:2];
	wire [1:0] next_ea_w_val_3 = sel_ea_rep_b[3] ? a0[3:2] : e_anext[3:2];

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			ab_g       <= 2'd0;
			ab_r       <= 18'd0;
			rsp_v_r    <= 16'd0;
			rsp_tag0_r <= 16'd0;
			st_is_idle_r  <= 4'hF;
			st_is_init1_r <= 16'd0;
			st_is_init2_r <= 24'd0;
			st_is_init3_r <= 16'd0;
			st_is_init4_r <= 32'd0;
			st_is_walk_r  <= 24'd0;
			st_is_drain   <= 1'b0;
			ind <= 1'b0;
			ind_b <= 8'd0;
			ind_iv_b <= 8'd0;
			u32 <= 1'b0;
			u32_b <= 8'd0;
			u32_cm1_b <= 2'd0;
			k_a0_r <= 32'd0;
			k_a0_co_r <= 1'b0;
			k_cm1_r <= 32'd0;
			a0 <= 32'd0;
			l0 <= {LA_W{1'b0}};
			lend <= {LA_W{1'b0}};
			lend_m1 <= {LA_W{1'b0}};
			l0_eq_lend <= 1'b0;
			rq_pend <= 1'b0;
			rq_more <= 1'b0;
			rq_slot <= 1'b0;
			rq_l <= {LA_W{1'b0}};
			rql_lo_all1 <= 1'b0;
			rq_ileft <= 32'd0;
			rq_ileft_is1 <= 1'b0;
			rq_wrap_r <= 1'b0;
			rq_wrap_b <= 6'd0;
			nalloc <= 2'd0;
			inflight <= 2'd0;
			bv <= 2'b00;
			bv_free0_r <= 16'hFFFF;
			bv_free1_r <= 16'hFFFF;
			e_slot <= 1'b0;
			e_slot_b <= 8'd0;
			e_a <= 32'd0;
			e_a_widx0 <= {(LINE_SHIFT-2){1'b0}};
			e_a_widx1 <= {(LINE_SHIFT-2){1'b0}};
			for (wi = 0; wi < 32; wi = wi + 1)
				e_a_w_rep[wi] <= 2'd0;
			e_a4_rep <= 8'd0;
			e_a5_rep <= 8'd0;
			e_a1_rep <= 4'd0;
			e_v <= 32'd0;
			e_n <= 32'd0;
			e_n_is1 <= 1'b0;
			e_n_is1_b <= 4'd0;
			e_line_cross <= 1'b0;
			e_inst <= 32'd0;
			e_ileft <= 32'd0;
			e_ileft_is1 <= 1'b0;
			iv_valid_r <= 1'b0;
			iv_valid_b <= 8'd0;
			iv_index_r <= 32'd0;
			iv_inst_r <= 32'd0;
			iv_restart_r <= 1'b0;
			iv_last_r <= 1'b0;
		end else begin
			rsp_v_r    <= {16{rd_rsp_in}};
			rsp_tag0_r <= {16{rsp_tag[0]}};
			bv <= {bv1_next, bv0_next};
			bv_free0_r <= {16{bv0_free_next}};
			bv_free1_r <= {16{bv1_free_next}};
			inflight <= inflight_next;

			/* Unconditional stage-init precomputations (0 CE fanout, <= 12 cmos3) */
			k_a0_r         <= k_a0;
			k_a0_co_r      <= k_a0_co;
			k_cm1_r[3:0]   <= k_u32_b[16] ? {k_cm1[1:0], 2'b00}  : {k_cm1[2:0], 1'b0};
			k_cm1_r[7:4]   <= k_u32_b[17] ? k_cm1[5:2]           : k_cm1[6:3];
			k_cm1_r[11:8]  <= k_u32_b[18] ? k_cm1[9:6]           : k_cm1[10:7];
			k_cm1_r[15:12] <= k_u32_b[19] ? k_cm1[13:10]         : k_cm1[14:11];
			k_cm1_r[19:16] <= k_u32_b[20] ? k_cm1[17:14]         : k_cm1[18:15];
			k_cm1_r[23:20] <= k_u32_b[21] ? k_cm1[21:18]         : k_cm1[22:19];
			k_cm1_r[27:24] <= k_u32_b[22] ? k_cm1[25:22]         : k_cm1[26:23];
			k_cm1_r[31:28] <= k_u32_b[23] ? k_cm1[29:26]         : k_cm1[30:27];

			if (ce_a0_b[0])   a0[7:0]          <= k_a0_r[7:0];
			if (ce_a0_b[1])   a0[15:8]         <= k_a0_r[15:8];
			if (ce_a0_b[2])   a0[23:16]        <= k_a0_r[23:16];
			if (ce_a0_b[3])   a0[31:24]        <= k_a0_r[31:24];
			if (ce_l0_b[0])   l0[6:0]          <= ka0_ext[LINE_SHIFT+6:LINE_SHIFT];
			if (ce_l0_b[1])   l0[13:7]         <= ka0_ext[LINE_SHIFT+13:LINE_SHIFT+7];
			if (ce_l0_b[2])   l0[20:14]        <= ka0_ext[LINE_SHIFT+20:LINE_SHIFT+14];
			if (ce_l0_b[3])   l0[LA_W-1:21]    <= ka0_ext[ADDR_W-1:LINE_SHIFT+21];
			if (ce_lend_b[0]) lend[6:0]        <= kalast_ext[LINE_SHIFT+6:LINE_SHIFT];
			if (ce_lend_b[1]) lend[13:7]       <= kalast_ext[LINE_SHIFT+13:LINE_SHIFT+7];
			if (ce_lend_b[2]) lend[20:14]      <= kalast_ext[LINE_SHIFT+20:LINE_SHIFT+14];
			if (ce_lend_b[3]) lend[LA_W-1:21]  <= kalast_ext[ADDR_W-1:LINE_SHIFT+21];
			if (ce_lm1_b[0])  lend_m1[9:0]     <= lend_m1_w[9:0];
			if (ce_lm1_b[1])  lend_m1[19:10]   <= lend_m1_w[19:10];
			if (ce_lm1_b[2])  lend_m1[LA_W-1:20] <= lend_m1_w[LA_W-1:20];

			if (ce_rql_b[0]) begin
				rq_l[13:0]   <= next_rql_val[13:0];
				rql_lo_all1  <= rql_lo_all1_nxt;
			end
			if (ce_rql_b[1]) rq_l[LA_W-1:14]   <= next_rql_val[LA_W-1:14];
			if (ce_rqi_b[0]) rq_ileft[15:0]    <= next_rqi_val[15:0];
			if (ce_rqi_b[1]) rq_ileft[31:16]   <= next_rqi_val[31:16];

			rq_pend      <= rq_pend_next;
			rq_wrap_r    <= rq_wrap_next;
			rq_wrap_b    <= {6{rq_wrap_next}};
			rq_ileft_is1 <= rq_ileft_is1_nxt;
			rq_more      <= rq_more_next;
			if (!rq_take && rq_new)
				rq_slot <= !rq_slot;
			nalloc <= nalloc_next;
			if (pop)
				e_slot <= e_slot; /* bv/bv_free*_r handled above by bv*_next */

			if (ce_ea_b[0])     e_a[7:0]   <= next_ea_val[7:0];
			if (ce_ea_b[1])     e_a[15:8]  <= next_ea_val[15:8];
			if (ce_ea_b[2])     e_a[23:16] <= next_ea_val[23:16];
			if (ce_ea_b[3])     e_a[31:24] <= next_ea_val[31:24];
			if (ce_ea_rep_b[0]) begin
				for (wi = 0; wi < 8; wi = wi + 1)
					e_a_w_rep[wi] <= next_ea_w_val_0;
			end
			if (ce_ea_rep_b[1]) begin
				for (wi = 8; wi < 16; wi = wi + 1)
					e_a_w_rep[wi] <= next_ea_w_val_1;
			end
			if (ce_ea_rep_b[2]) begin
				for (wi = 16; wi < 24; wi = wi + 1)
					e_a_w_rep[wi] <= next_ea_w_val_2;
			end
			if (ce_ea_rep_b[3]) begin
				for (wi = 24; wi < 32; wi = wi + 1)
					e_a_w_rep[wi] <= next_ea_w_val_3;
			end
			if (ce_ea_rep_b[4]) begin
				e_a4_rep  <= {8{next_ea_val[4]}};
				e_a_widx0 <= next_ea_val[LINE_SHIFT-1:2];
			end
			if (ce_ea_rep_b[6]) begin
				e_a5_rep  <= {8{next_ea_val[5]}};
				e_a_widx1 <= next_ea_val[LINE_SHIFT-1:2];
			end
			if (ce_ea_rep_b[5]) begin
				e_a1_rep <= {4{next_ea_val[1]}};
				e_line_cross <= u32_cm1_b[1] ? (&next_ea_val[LINE_SHIFT-1:2]) : (&next_ea_val[LINE_SHIFT-1:1]);
			end
			if (ce_ev_b[0])    e_v[7:0]        <= next_ev_val[7:0];
			if (ce_ev_b[1])    e_v[15:8]       <= next_ev_val[15:8];
			if (ce_ev_b[2])    e_v[23:16]      <= next_ev_val[23:16];
			if (ce_ev_b[3])    e_v[31:24]      <= next_ev_val[31:24];
			if (ce_en_b[0])    e_n[7:0]        <= next_en_val[7:0];
			if (ce_en_b[1])    e_n[15:8]       <= next_en_val[15:8];
			if (ce_en_b[2])    e_n[23:16]      <= next_en_val[23:16];
			if (ce_en_b[3])    e_n[31:24]      <= next_en_val[31:24];
			if (ce_einst_b[0]) e_inst[7:0]     <= next_ei_val[7:0];
			if (ce_einst_b[1]) e_inst[15:8]    <= next_ei_val[15:8];
			if (ce_einst_b[2]) e_inst[23:16]   <= next_ei_val[23:16];
			if (ce_einst_b[3]) e_inst[31:24]   <= next_ei_val[31:24];
			if (ce_eil_b[0])   e_ileft[7:0]    <= next_eil_val[7:0];
			if (ce_eil_b[1])   e_ileft[15:8]   <= next_eil_val[15:8];
			if (ce_eil_b[2])   e_ileft[23:16]  <= next_eil_val[23:16];
			if (ce_eil_b[3])   e_ileft[31:24]  <= next_eil_val[31:24];

			if (ce_ivi_b[0])    iv_index_r[7:0]   <= next_iv_index[7:0];
			if (ce_ivi_b[1])    iv_index_r[15:8]  <= next_iv_index[15:8];
			if (ce_ivi_b[2])    iv_index_r[23:16] <= next_iv_index[23:16];
			if (ce_ivi_b[3])    iv_index_r[31:24] <= next_iv_index[31:24];
			if (ce_ivinst_b[0]) iv_inst_r[7:0]    <= e_inst[7:0];
			if (ce_ivinst_b[1]) iv_inst_r[15:8]   <= e_inst[15:8];
			if (ce_ivinst_b[2]) iv_inst_r[23:16]  <= e_inst[23:16];
			if (ce_ivinst_b[3]) iv_inst_r[31:24]  <= e_inst[31:24];
			if (take) begin
				iv_valid_r   <= 1'b1;
				iv_valid_b   <= 8'hFF;
				iv_restart_r <= raw_is_restart;
				iv_last_r    <= e_n_is1 && e_ileft_is1;
			end else if (iv_valid_r && iv_ready) begin
				iv_valid_r <= 1'b0;
				iv_valid_b <= 8'd0;
			end

			/* Shift 1-cycle init states cleanly with <= 8 FFs per group */
			for (wi = 0; wi < 4; wi = wi + 1) begin : blk_st1
				reg k_go;
				k_go = st_is_idle_r[wi] && kick && s_count_nz_r[wi] && s_icount_nz_r[wi];
				st_is_init1_r[4*wi +: 4] <= {4{k_go}};
			end
			for (wi = 0; wi < 24; wi = wi + 1)
				st_is_init2_r[wi] <= st_is_init1_r[wi & 15];
			for (wi = 0; wi < 16; wi = wi + 1)
				st_is_init3_r[wi] <= st_is_init2_r[wi];
			for (wi = 0; wi < 32; wi = wi + 1)
				st_is_init4_r[wi] <= st_is_init3_r[wi & 15];

			if (st_is_idle_r[0] && kick && s_count_nz_r[0] && s_icount_nz_r[0]) begin
				st_is_idle_r <= 4'd0;
				ind          <= s_ind_r0;
				u32          <= s_ifmt_u32_sel3;
				u32_cm1_b    <= {2{s_ifmt_u32_sel3}};
			end
			if (st_is_idle_r[1] && kick && s_count_nz_r[1] && s_icount_nz_r[1])
				ind_b        <= {8{s_ind_r0}};
			if (st_is_idle_r[3] && kick && s_count_nz_r[3] && s_icount_nz_r[3])
				ind_iv_b     <= {8{s_ind_r1}};
			if (st_is_idle_r[2] && kick && s_count_nz_r[2] && s_icount_nz_r[2])
				u32_b        <= {8{s_ifmt_u32_sel3}};

			if (st_is_init3_r[0])
				l0_eq_lend <= l0_eq_lend_w;

			if (st_is_walk_r[19]) begin
				if (rd_rsp && rsp_err_r) begin
					st_is_walk_r[7:0] <= 8'd0;
					st_is_drain       <= 1'b1;
				end else if (take && inst_end && e_ileft_is1) begin
					st_is_walk_r[7:0] <= 8'd0;
					st_is_idle_r      <= 4'hF;
				end
			end
			if (st_is_walk_r[20]) begin
				if ((rd_rsp && rsp_err_r) || (take && inst_end && e_ileft_is1))
					st_is_walk_r[15:8] <= 8'd0;
			end
			if (st_is_walk_r[21]) begin
				if ((rd_rsp && rsp_err_r) || (take && inst_end && e_ileft_is1))
					st_is_walk_r[23:16] <= 8'd0;
			end
			if (st_is_walk_r[22]) begin
				if (rd_rsp && rsp_err_r) begin
					iv_valid_r <= 1'b0;
					iv_valid_b <= 8'd0;
				end
			end
			if (st_is_walk_r[23]) begin
				if (!(rd_rsp && rsp_err_r) && take && pop) begin
					e_slot   <= !e_slot;
					e_slot_b <= {8{!e_slot}};
				end
			end

			if (st_is_drain && drain_done) begin
				st_is_drain  <= 1'b0;
				st_is_idle_r <= 4'hF;
			end

			/* Flat e_n_is1 / e_ileft_is1 updates (<= 10 cmos3) */
			if (st_is_init4_r[24]) begin
				st_is_walk_r[7:0] <= 8'hFF;
				rq_slot      <= 1'b1;
				e_slot       <= 1'b0;
				e_n_is1      <= s_count_is1;
				e_ileft_is1  <= s_icount_is1;
			end else if (e_have_walk_0) begin
				e_n_is1      <= e_n_is1_b[0] ? s_count_is1 : en_is2;
				if (e_n_is1_b[0])
					e_ileft_is1 <= eil_is2;
			end
			if (st_is_init4_r[25])
				st_is_walk_r[15:8] <= 8'hFF;
			if (st_is_init4_r[26])
				st_is_walk_r[23:16] <= 8'hFF;
			if (st_is_init4_r[27]) begin
				e_slot_b  <= 8'd0;
				e_n_is1_b <= {4{s_count_is1}};
			end else if (e_have_walk_4) begin
				e_n_is1_b <= {4{e_n_is1_b[0] ? s_count_is1 : en_is2}};
			end

			ab_g <= {2{sess_abort}};
			ab_r[8:0]  <= {9{ab_g[0]}};
			ab_r[17:9] <= {9{ab_g[1]}};
			if (ab_r[0])  st_is_init1_r[7:0]   <= 8'd0;
			if (ab_r[1])  st_is_init1_r[15:8]  <= 8'd0;
			if (ab_r[2])  st_is_init2_r[11:0]  <= 12'd0;
			if (ab_r[3])  st_is_init2_r[23:12] <= 12'd0;
			if (ab_r[4])  st_is_init3_r[7:0]   <= 8'd0;
			if (ab_r[5])  st_is_init3_r[15:8]  <= 8'd0;
			if (ab_r[6])  st_is_init4_r[10:0]  <= 11'd0;
			if (ab_r[7])  st_is_init4_r[21:11] <= 11'd0;
			if (ab_r[8])  st_is_init4_r[31:22] <= 10'd0;
			if (ab_r[9])  st_is_walk_r[11:0]   <= 12'd0;
			if (ab_r[10]) st_is_walk_r[23:12]  <= 12'd0;
			if (ab_r[11]) begin
				iv_valid_r <= 1'b0;
				iv_valid_b <= 8'd0;
			end
			if (ab_r[12]) begin
				if (st_is_walk_r[19]) begin
					st_is_drain  <= 1'b1;
					st_is_idle_r <= 4'd0;
				end else if (!st_is_drain) begin
					st_is_idle_r <= 4'hF;
				end
			end
		end
	end

	wire unused_ok = &{1'b0, rsp_tag[7:1], k_alast[LINE_SHIFT-1:0], e_a[0], e_a[31:5],
		cm1_bo_unused, lm1_bo_unused,
		rql_hi_co_unused, rqi_bo_unused, ad_co_unused, ev_co_unused,
		ei_co_unused, en_bo_unused, eil_bo_unused};
endmodule

`default_nettype wire
