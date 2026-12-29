/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_ffront: the front of atg_tu_ffilt's pipeline: a step (one
 * component of a lane's texel, issued by atg_tu_ffilt in cycle 0) to its
 * value and weight in cycle PV = 13.  P0 the texel's bits from the lane's
 * slots (as atg_tu_ffilt.md section 4); P1 the step's fields; P2-P5
 * atg_tu_etc (a block's texel, 4 cycles); P2-P7 the weight wu wv wa wb
 * (am_mul) and its fp32 n x 2^-32 rounded to nearest even (n > 0 for a
 * term); P6 the converter's inputs (a block's texel: RGBA8 as R8G8B8A8
 * UNORM or SRGB, EAC R11 and RG11 as two 11-bit UNORM components, the
 * signed ones as the magnitudes' 10-bit UNORM with the sign set, -0.0
 * for -1024); P6-P13 atg_fmt_cvt.  No stall; o_busy while a step is in
 * it.  The quad's constants (i_ifmt, i_blk, i_inf, i_sten) are those of
 * every pass of a quad.
 * See spec/gpu/tu/atg_tu_ffilt.md.
 */

`timescale 1ns / 1ps
`default_nettype none

(* rom_style = "distributed" *)
module atg_tu_ffront #(
	parameter ENABLE_BC = 1,
	parameter ENABLE_BC6H = 0,
	parameter ENABLE_BC7 = 0,
	parameter ENABLE_ETC2 = 1,
	parameter ENABLE_ASTC = 0,
	parameter ENABLE_ASTC_HDR = 0,
	parameter ENABLE_SAMPLER_YCBCR = 0
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* The step (cycle 0) */
	input wire i_vld,
	input wire [1:0] i_op,
	input wire [1:0] i_cs,
	input wire [3:0] i_aid,
	input wire [15:0] i_t_slw,	/* replicated texel (for slw mux, 8x 2b) */
	input wire [15:0] i_t_aux0,	/* replicated texel bit 0 (for raw_i/es/et) */
	input wire [1:0] i_t_aux,	/* texel (for tb_i) */
	input wire [127:0] i_sl,	/* the lane's slots */
	input wire [3:0] i_bd,	/* their border bits */
	input wire [7:0] i_lo,	/* their address bits 1:0 */
	input wire [1:0] i_ft,
	input wire [31:0] i_wl,
	input wire i_bil,
	input wire i_p17,
	input wire i_p18,
	/* The quad's constants */
	input wire [15:0] i_wg,	/* gather of a word of the texel (replicated per byte) */
	input wire [31:0] i_gwi,	/* that word (replicated per word) */
	input wire [15:0] i_b8,	/* 8-byte texels (replicated) */
	input wire [15:0] i_b16,	/* 16-byte texels (replicated) */
	input wire [7:0] i_vkf,	/* GhciFormat ID */
	input wire [3:0] i_ifmt,
	input wire i_blk,
	input wire [67:0] i_inf,
	input wire i_sten,
	/* The step in cycle PV */
	output wire o_vld_pre,
	output wire [3:0] o_wrv_pre,
	output wire o_vld,
	output wire [11:0] o_meta_pre,	/* {op, cs, aid, tb, es, ers, egs} in cycle PV-1 */
	output wire [11:0] o_meta,	/* {op, cs, aid, tb, es, ers, egs} */
	output wire [31:0] o_up,
	output wire [31:0] o_wf,
	output wire o_busy,
	output wire [15:0] o_busy_v,
	output wire [7:0] o_busy_v2
);
	`include "atg_fmt_info.vh"
	`include "atg_fmt_v003.vh"
	`include "atg_srgb.vh"
	integer i, m;
	wire u_e0_nc, u_e1_nc, u_neg_nc, u_ner_nc, u_rl_nc, u_ru_nc, u_rv_nc, u_rw_nc, u_wq_nc;
	(* dont_touch = "true" *)
	wire rst_inv = !rst_n;
	(* keep = "true", dont_touch = "true" *)
	wire [3:0] rst_n_sub = ~{4{rst_inv}};

	/* ---- P0: the texel's bits and border bit, its position in a block ---- */
	wire [31:0] slw = {
		i_sl[{i_t_slw[15:14], 5'd28} +: 4],
		i_sl[{i_t_slw[13:12], 5'd24} +: 4],
		i_sl[{i_t_slw[11:10], 5'd20} +: 4],
		i_sl[{i_t_slw[9:8],   5'd16} +: 4],
		i_sl[{i_t_slw[7:6],   5'd12} +: 4],
		i_sl[{i_t_slw[5:4],   5'd8}  +: 4],
		i_sl[{i_t_slw[3:2],   5'd4}  +: 4],
		i_sl[{i_t_slw[1:0],   5'd0}  +: 4]
	};
	wire [127:0] raw_i;
	genvar gi_r, gib_r;
	generate
	for (gi_r = 0; gi_r < 16; gi_r = gi_r + 1) begin : g_ri
		for (gib_r = 0; gib_r < 8; gib_r = gib_r + 1) begin : g_rib
			wire en_wg = i_wg[gi_r] && (gi_r[3:2] == i_gwi[gi_r*2 +: 2]);
			if (gi_r < 8) begin : g_lo
				wire is_b8  = (gib_r < 4) ? i_b8[gi_r] : i_b8[gi_r + 8];
				wire en_b8  = !i_wg[gi_r] && is_b8;
				wire en_b16 = !i_wg[gi_r] && !is_b8 && i_b16[gi_r];
				wire en_slw = (gi_r < 4) && !i_wg[gi_r] && !is_b8 && !i_b16[gi_r];
				wire b8_bit = i_t_aux0[gi_r] ? i_sl[64 + gi_r*8 + gib_r] : i_sl[gi_r*8 + gib_r];
				assign raw_i[gi_r*8 + gib_r] = ((en_wg || en_slw) && slw[gi_r[1:0]*8 + gib_r]) ||
				                               (en_b8 && b8_bit) || (en_b16 && i_sl[gi_r*8 + gib_r]);
			end else begin : g_hi
				wire en_b16 = !i_wg[gi_r] && !i_b8[gi_r] && i_b16[gi_r];
				assign raw_i[gi_r*8 + gib_r] = (en_wg && slw[gi_r[1:0]*8 + gib_r]) ||
				                               (en_b16 && i_sl[gi_r*8 + gib_r]);
			end
		end
	end
	endgenerate
	wire tb_i = i_wg[0] || !(i_b8[0] || i_b16[0]) ? i_bd[i_t_aux] : i_b8[0] && i_t_aux[0] ? i_bd[2] : i_bd[0];
	wire [1:0] es_i = i_b16[0] || !i_t_aux0[8] ? i_lo[1:0] : i_lo[5:4];
	wire [1:0] et_i = i_b16[0] || !i_t_aux0[9] ? i_lo[3:2] : i_lo[7:6];
	wire [3:0] astc_sx_i = {i_lo[5:4], i_lo[1:0]};
	wire [3:0] astc_sy_i = {i_lo[7:6], i_lo[3:2]};
	wire       ycc_odd_i = i_lo[{i_t_aux, 1'b0}];
	wire unused_t_aux0_hi = &{1'b0, i_t_aux0[15:10]};

	/* ---- P1 ---- */
	(* extract_reset = "no", max_fanout = 16 *) reg [1:0] op1, cs1;
	(* extract_reset = "no", max_fanout = 16 *) reg [3:0] aid1;
	(* extract_reset = "no", max_fanout = 16 *) reg tb1;
	(* extract_reset = "no", max_fanout = 16 *) reg [127:0] raw1;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [127:0] raw1_fe;
	(* extract_reset = "no", max_fanout = 16 *) reg [1:0] es1, et1;
	(* extract_reset = "no" *) reg [3:0] astc_sx1, astc_sy1;
	(* extract_reset = "no" *) reg       ycc_odd1;
	(* extract_reset = "no" *) reg [7:0] vkf1;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [2:0] ft1_0;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [3:0] ft1_0_3x;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [3:0] ft1_1;
	(* extract_reset = "no", max_fanout = 16 *) reg [31:0] wl1;	/* the lane's {fw, fl, fv, fu} */
	wire [9:0] i_wl_u3x, i_wl_a3x;
	wire u_wl_u3x_nc, u_wl_a3x_nc;
	am_add #(.W(10)) u_wl_u3x (.a({2'd0, i_wl[7:0]}),   .b({1'd0, i_wl[7:0], 1'd0}),   .ci(1'b0), .s(i_wl_u3x), .co(u_wl_u3x_nc));
	am_add #(.W(10)) u_wl_a3x (.a({2'd0, i_wl[31:24]}), .b({1'd0, i_wl[31:24], 1'd0}), .ci(1'b0), .s(i_wl_a3x), .co(u_wl_a3x_nc));
	(* extract_reset = "no", max_fanout = 16 *) reg [9:0] wl1_u3x, wl1_a3x;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [2:0] bil1_u;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [3:0] bil1_u_3x;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [3:0] bil1_v;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [2:0] p17_1;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [3:0] p17_1_3x;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [3:0] p18_1;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg esgn1;
	always @(posedge clk) begin
		op1 <= i_op;
		aid1 <= i_aid;
		cs1 <= i_cs;
		tb1 <= tb_i;
		raw1 <= raw_i;
		raw1_fe <= raw_i;
		es1 <= es_i;
		et1 <= et_i;
		astc_sx1 <= astc_sx_i;
		astc_sy1 <= astc_sy_i;
		ycc_odd1 <= ycc_odd_i;
		vkf1 <= i_vkf;
		ft1_0 <= {3{i_ft[0]}};
		ft1_0_3x <= {4{i_ft[0]}};
		ft1_1 <= {4{i_ft[1]}};
		wl1 <= i_wl;
		wl1_u3x <= i_wl_u3x;
		wl1_a3x <= i_wl_a3x;
		bil1_u <= {3{i_bil}};
		bil1_u_3x <= {4{i_bil}};
		bil1_v <= {4{i_bil}};
		p17_1 <= {3{i_p17}};
		p17_1_3x <= {4{i_p17}};
		p18_1 <= {4{i_p18}};
		esgn1 <= (ENABLE_ETC2 != 0) && (i_vkf == 8'h97 || i_vkf == 8'h99);
	end

	/* ---- The step's fields along the pipeline: {op, cs, aid, tb, raw}
	 * from P1 to PE (block decoder output: PE=5 without ASTC, PE=10 with 9-stage ASIC ASTC),
	 * {op, cs, aid, tb, es, ers, egs} from PC (atg_fmt_cvt's input) to PV (its output) ---- */
	localparam ETC_LAT = 4, ASTC_LAT = 9, CVT_LAT = 7;
	localparam PE = (ENABLE_ASTC != 0) ? (1 + ASTC_LAT) : (1 + ETC_LAT);
	localparam PC = PE + 1, PV = PC + CVT_LAT;

	/* ---- P1 -> PE: block decoders (ETC2/EAC, BC1..7, ASTC) aligned to PE ---- */
	wire [1:0]  e_kind;
	wire [31:0] e_tx;
	wire [31:0] bc_rgba_pe;
	wire [63:0] bc_fp16_pe;
	wire [1:0]  astc_kind_pe;
	wire [31:0] astc_rgba_pe;
	wire [63:0] astc_fp16_pe;

	generate
	if (ENABLE_ETC2 != 0) begin : g_etc
		wire [1:0]  etc_kind_raw;
		wire [31:0] etc_tx_raw;
		atg_tu_etc etc (
			.clk(clk), .rst_n(rst_n_sub[0]), .i_fmt(i_ifmt), .i_block(raw1), .i_s(es1), .i_t(et1),
			.o_kind(etc_kind_raw), .o_texel(etc_tx_raw)
		);
		if (PE > (1 + ETC_LAT)) begin : g_etc_delay
			localparam integer ED = PE - (1 + ETC_LAT);
			(* extract_reset = "no", shreg_extract = "no" *) reg [1:0]  etc_kd [1:ED];
			(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] etc_td [1:ED];
			integer me;
			always @(posedge clk) begin
				etc_kd[1] <= etc_kind_raw;
				etc_td[1] <= etc_tx_raw;
				for (me = 2; me <= ED; me = me + 1) begin
					etc_kd[me] <= etc_kd[me - 1];
					etc_td[me] <= etc_td[me - 1];
				end
			end
			assign e_kind = etc_kd[ED];
			assign e_tx   = etc_td[ED];
		end else begin : g_etc_direct
			assign e_kind = etc_kind_raw;
			assign e_tx   = etc_tx_raw;
		end
	end else begin : g_no_etc
		assign e_kind = 2'd0;
		assign e_tx   = 32'd0;
	end

	if (ENABLE_BC != 0) begin : g_bc
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [127:0] raw1_bc;
		always @(posedge clk) raw1_bc <= raw_i;
		reg [3:0] bc_fmt_sel;
		always @(*) begin
			case (vkf1)
			8'h80, 8'h81, 8'h82, 8'h83: bc_fmt_sel = 4'd1; /* BC1 */
			8'h84, 8'h85:               bc_fmt_sel = 4'd2; /* BC2 */
			8'h86, 8'h87:               bc_fmt_sel = 4'd3; /* BC3 */
			8'h88, 8'h89:               bc_fmt_sel = 4'd4; /* BC4 */
			8'h8A, 8'h8B:               bc_fmt_sel = 4'd5; /* BC5 */
			8'h8C, 8'h8D:               bc_fmt_sel = 4'd6; /* BC6H */
			8'h8E, 8'h8F:               bc_fmt_sel = 4'd7; /* BC7 */
			default:                    bc_fmt_sel = 4'd0;
			endcase
		end
		wire bc_in_rdy_u, bc_out_vld_u;
		wire [31:0] bc_rgba_p2;
		wire [63:0] bc_fp16_p2;
		atg_tu_decp #(.ENABLE_BC(ENABLE_BC), .ENABLE_BC6H(ENABLE_BC6H), .ENABLE_BC7(ENABLE_BC7)) u_decp (
			.clk(clk), .rst_n(rst_n_sub[1]),
			.in_valid(1'b1), .in_ready(bc_in_rdy_u),
			.is_bc(1'b1), .fmt(bc_fmt_sel),
			.in_block(raw1_bc), .sub_texel({et1, es1}),
			.out_valid(bc_out_vld_u), .out_ready(1'b1),
			.out_rgba(bc_rgba_p2), .out_fp16(bc_fp16_p2)
		);
		/* Align 1-cycle atg_tu_decp (P2) to PE */
		(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] bc_rgba_p [3:PE];
		(* extract_reset = "no", shreg_extract = "no" *) reg [63:0] bc_fp16_p [3:PE];
		integer mb;
		always @(posedge clk) begin
			bc_rgba_p[3] <= bc_rgba_p2;
			bc_fp16_p[3] <= bc_fp16_p2;
			for (mb = 4; mb <= PE; mb = mb + 1) begin
				bc_rgba_p[mb] <= bc_rgba_p[mb - 1];
				bc_fp16_p[mb] <= bc_fp16_p[mb - 1];
			end
		end
		assign bc_rgba_pe = bc_rgba_p[PE];
		assign bc_fp16_pe = bc_fp16_p[PE];
		wire unused_bc_ctl = &{1'b0, bc_in_rdy_u, bc_out_vld_u};
	end else begin : g_no_bc
		assign bc_rgba_pe = 32'd0;
		assign bc_fp16_pe = 64'd0;
	end

	if (ENABLE_ASTC != 0) begin : g_astc
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [127:0] raw1_astc;
		always @(posedge clk) raw1_astc <= raw_i;
		atg_tu_astc #(
			.ENABLE_ASTC(ENABLE_ASTC),
			.ENABLE_ASTC_HDR(ENABLE_ASTC_HDR)
		) u_astc (
			.clk(clk), .rst_n(rst_n_sub[2]),
			.i_fmt(vkf1), .i_block(raw1_astc),
			.i_sx(astc_sx1), .i_sy(astc_sy1),
			.o_kind(astc_kind_pe), .o_rgba(astc_rgba_pe), .o_fp16(astc_fp16_pe)
		);
	end else begin : g_no_astc
		assign astc_kind_pe = 2'd0;
		assign astc_rgba_pe = 32'd0;
		assign astc_fp16_pe = 64'd0;
	end
	endgenerate

	wire [8:0] ru, rv, rw, rl;
	wire [9:0] ru_3x, ra_3x;
	wire [4:0] ru3_lo, ru3_hi0, ru3_hi1, ra3_lo, ra3_hi0, ra3_hi1;
	wire ru3_c5, ru3_c10_0, ru3_c10_1, ra3_c5, ra3_c10_0, ra3_c10_1;

	am_sub #(.W(9)) u_ru (.a(9'd256), .b({1'b0, wl1[7:0]}), .bi(1'b0), .d(ru), .bo(u_ru_nc));
	am_sub #(.W(9)) u_rv (.a(9'd256), .b({1'b0, wl1[15:8]}), .bi(1'b0), .d(rv), .bo(u_rv_nc));
	am_sub #(.W(9)) u_rl (.a(9'd256), .b({1'b0, wl1[23:16]}), .bi(1'b0), .d(rl), .bo(u_rl_nc));
	am_sub #(.W(9)) u_rw (.a(9'd256), .b({1'b0, wl1[31:24]}), .bi(1'b0), .d(rw), .bo(u_rw_nc));

	am_add #(.W(5)) u_ru3_lo  (.a(~wl1_u3x[4:0]), .b(5'd0),  .ci(1'b1), .s(ru3_lo),  .co(ru3_c5));
	am_add #(.W(5)) u_ru3_hi0 (.a(~wl1_u3x[9:5]), .b(5'd24), .ci(1'b0), .s(ru3_hi0), .co(ru3_c10_0));
	am_add #(.W(5)) u_ru3_hi1 (.a(~wl1_u3x[9:5]), .b(5'd24), .ci(1'b1), .s(ru3_hi1), .co(ru3_c10_1));
	assign ru_3x = {ru3_c5 ? ru3_hi1 : ru3_hi0, ru3_lo};

	am_add #(.W(5)) u_ra3_lo  (.a(~wl1_a3x[4:0]), .b(5'd0),  .ci(1'b1), .s(ra3_lo),  .co(ra3_c5));
	am_add #(.W(5)) u_ra3_hi0 (.a(~wl1_a3x[9:5]), .b(5'd24), .ci(1'b0), .s(ra3_hi0), .co(ra3_c10_0));
	am_add #(.W(5)) u_ra3_hi1 (.a(~wl1_a3x[9:5]), .b(5'd24), .ci(1'b1), .s(ra3_hi1), .co(ra3_c10_1));
	assign ra_3x = {ra3_c5 ? ra3_hi1 : ra3_hi0, ra3_lo};

	wire [8:0] wv_nxt = !bil1_v[0] ? 9'd256 : ft1_1[0] ? {1'b0, wl1[15:8]} : rv;
	wire [8:0] wb_nxt = p18_1[0]   ? {1'b0, wl1[23:16]} : rl;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [8:0] wu2_a, wu2_b, wu2_c, wv2_a, wv2_b, wv2_a_hi, wv2_b_hi, wa2_a, wa2_b, wa2_c, wb2_a, wb2_b, wb2_a_hi, wb2_b_hi;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [9:0] wu2_3x_a, wu2_3x_b, wa2_3x_a, wa2_3x_b;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [3:0] wv2_oh_lo [0:3], wv2_oh_hi [0:3], wb2_oh_lo [0:3], wb2_oh_hi [0:3];
	integer goh_i;
	always @(posedge clk) begin
		/* (the texel of an issued term is present) */
		wu2_a <= !bil1_u[0] ? 9'd256 : ft1_0[0] ? {1'b0, wl1[7:0]}  : ru;
		wu2_b <= !bil1_u[1] ? 9'd256 : ft1_0[1] ? {1'b0, wl1[7:0]}  : ru;
		wu2_c <= !bil1_u[2] ? 9'd256 : ft1_0[2] ? {1'b0, wl1[7:0]}  : ru;
		wu2_3x_a <= {
			!bil1_u_3x[1] ? 5'd24 : ft1_0_3x[1] ? wl1_u3x[9:5] : ru_3x[9:5],
			!bil1_u_3x[0] ? 5'd0  : ft1_0_3x[0] ? wl1_u3x[4:0] : ru_3x[4:0]
		};
		wu2_3x_b <= {
			!bil1_u_3x[3] ? 5'd24 : ft1_0_3x[3] ? wl1_u3x[9:5] : ru_3x[9:5],
			!bil1_u_3x[2] ? 5'd0  : ft1_0_3x[2] ? wl1_u3x[4:0] : ru_3x[4:0]
		};
		wv2_a <= wv_nxt;
		wv2_b <= !bil1_v[1] ? 9'd256 : ft1_1[1] ? {1'b0, wl1[15:8]} : rv;
		wv2_a_hi <= !bil1_v[2] ? 9'd256 : ft1_1[2] ? {1'b0, wl1[15:8]} : rv;
		wv2_b_hi <= !bil1_v[3] ? 9'd256 : ft1_1[3] ? {1'b0, wl1[15:8]} : rv;
		wa2_a <= p17_1[0]   ? {1'b0, wl1[31:24]} : rw;
		wa2_b <= p17_1[1]   ? {1'b0, wl1[31:24]} : rw;
		wa2_c <= p17_1[2]   ? {1'b0, wl1[31:24]} : rw;
		wa2_3x_a <= {
			p17_1_3x[1] ? wl1_a3x[9:5] : ra_3x[9:5],
			p17_1_3x[0] ? wl1_a3x[4:0] : ra_3x[4:0]
		};
		wa2_3x_b <= {
			p17_1_3x[3] ? wl1_a3x[9:5] : ra_3x[9:5],
			p17_1_3x[2] ? wl1_a3x[4:0] : ra_3x[4:0]
		};
		wb2_a <= wb_nxt;
		wb2_b <= p18_1[1]   ? {1'b0, wl1[23:16]} : rl;
		wb2_a_hi <= p18_1[2] ? {1'b0, wl1[23:16]} : rl;
		wb2_b_hi <= p18_1[3] ? {1'b0, wl1[23:16]} : rl;
		for (goh_i = 0; goh_i < 4; goh_i = goh_i + 1) begin
			wv2_oh_lo[goh_i] <= {
				 wv_nxt[goh_i*2 + 1] &&  wv_nxt[goh_i*2],
				 wv_nxt[goh_i*2 + 1] && !wv_nxt[goh_i*2],
				!wv_nxt[goh_i*2 + 1] &&  wv_nxt[goh_i*2],
				!wv_nxt[goh_i*2 + 1] && !wv_nxt[goh_i*2]
			};
			wv2_oh_hi[goh_i] <= {
				 wv_nxt[goh_i*2 + 1] &&  wv_nxt[goh_i*2],
				 wv_nxt[goh_i*2 + 1] && !wv_nxt[goh_i*2],
				!wv_nxt[goh_i*2 + 1] &&  wv_nxt[goh_i*2],
				!wv_nxt[goh_i*2 + 1] && !wv_nxt[goh_i*2]
			};
			wb2_oh_lo[goh_i] <= {
				 wb_nxt[goh_i*2 + 1] &&  wb_nxt[goh_i*2],
				 wb_nxt[goh_i*2 + 1] && !wb_nxt[goh_i*2],
				!wb_nxt[goh_i*2 + 1] &&  wb_nxt[goh_i*2],
				!wb_nxt[goh_i*2 + 1] && !wb_nxt[goh_i*2]
			};
			wb2_oh_hi[goh_i] <= {
				 wb_nxt[goh_i*2 + 1] &&  wb_nxt[goh_i*2],
				 wb_nxt[goh_i*2 + 1] && !wb_nxt[goh_i*2],
				!wb_nxt[goh_i*2 + 1] &&  wb_nxt[goh_i*2],
				!wb_nxt[goh_i*2 + 1] && !wb_nxt[goh_i*2]
			};
		end
	end

	/* ---- Pipeline fields from P1 to PE ---- */
	wire [136:0] fe1 = {op1, cs1, aid1, tb1, raw1_fe};
	(* extract_reset = "no", shreg_extract = "no", max_fanout = 16 *) reg [136:0] fe [2:PE];
	(* extract_reset = "no", shreg_extract = "no" *) reg blk1;
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *)
	reg [PE-1:2] blk_p, blk_p_b, blk_p_c;
	(* extract_reset = "no", shreg_extract = "no" *) reg [PE-1:2] esgn_p;
	(* extract_reset = "no", shreg_extract = "no" *) reg [PE:2]   ycc_odd_p;
	(* extract_reset = "no", shreg_extract = "no" *) reg [7:0]    vkf_p [2:PE-1];
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *)
	reg [32:0] blk_pe_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *)
	reg [5:0] esgn_pe_r;
	/* Pre-decoded at PE-1 -> PE (FO <= 8 per byte/slice, depth <= 8 at PE -> PC) */
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] is_bc_pe_r, is_astc_pe_r, is_ycc_pe_r, is_etc_pe_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [7:0]  bc_fp16_pe_r, astc_hdr_pe_r;
	/* BC1_RGB has no alpha: a punch-through texel of it keeps A = 1. */
	reg         bc1_rgb_pe_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0]  ycc_d0_pe_r, ycc_d1_pe_r;
	(* extract_reset = "no" *) reg [67:0] bc_inf_pe_q, astc_inf_pe_q;

	wire [67:0] e_inf_s2 = atg_fmt_i(5'd4, 3'd2, ATG_FMT_UNORM, 3'b000,
		atg_fmt_c(7'd0, 6'd10), atg_fmt_c(7'd16, 6'd10), atg_fmt_c(7'd0, 6'd0),
		atg_fmt_c(7'd0, 6'd0));
	wire [67:0] e_inf_u2 = atg_fmt_i(5'd4, 3'd2, ATG_FMT_UNORM, 3'b000,
		atg_fmt_c(7'd0, 6'd11), atg_fmt_c(7'd16, 6'd11), atg_fmt_c(7'd0, 6'd0),
		atg_fmt_c(7'd0, 6'd0));
	wire [67:0] e_inf_43   = atg_fmt_info(8'h24);
	wire [67:0] e_inf_37   = atg_fmt_info(8'h20);
	wire [67:0] e_inf_fp16 = atg_fmt_info(8'h44);

	wire [7:0] vkf_pre = vkf_p[PE - 1];
	wire is_bc_pre   = (ENABLE_BC != 0) && (vkf_pre >= 8'h80) && (vkf_pre <= 8'h8F);
	wire is_astc_pre = (ENABLE_ASTC != 0) && ((vkf_pre >= 8'hA0 && vkf_pre <= 8'hBB) || (ENABLE_ASTC_HDR != 0 && vkf_pre >= 8'hC0 && vkf_pre <= 8'hCD));
	wire is_ycc_pre  = (ENABLE_SAMPLER_YCBCR != 0) && (vkf_pre >= 8'hD0) && (vkf_pre <= 8'hD5);
	wire is_etc_pre  = blk_p[PE - 1] && !is_ycc_pre && !is_astc_pre && !is_bc_pre;
	wire bc_fp16_pre = (vkf_pre == 8'h8C || vkf_pre == 8'h8D);
	wire astc_hdr_pre  = (ENABLE_ASTC_HDR != 0) && (vkf_pre >= 8'hC0 && vkf_pre <= 8'hCD);
	wire astc_srgb_pre = !astc_hdr_pre && (vkf_pre >= 8'hA0 && vkf_pre <= 8'hBB) && vkf_pre[0];

	reg [67:0] bc_inf_pre_w;
	always @(*) begin
		case (vkf_pre)
		8'h81, 8'h83, 8'h85, 8'h87, 8'h8F: bc_inf_pre_w = e_inf_43;
		8'h88:                             bc_inf_pre_w = atg_fmt_info(8'h10);
		8'h89:                             bc_inf_pre_w = atg_fmt_info(8'h11);
		8'h8A:                             bc_inf_pre_w = atg_fmt_info(8'h18);
		8'h8B:                             bc_inf_pre_w = atg_fmt_info(8'h19);
		8'h8C, 8'h8D:                      bc_inf_pre_w = e_inf_fp16;
		default:                           bc_inf_pre_w = e_inf_37;
		endcase
	end
	wire [67:0] astc_inf_pre_w = astc_hdr_pre ? e_inf_fp16 : astc_srgb_pre ? e_inf_43 : e_inf_37;

	always @(posedge clk) begin
		fe[2] <= fe1;
		ycc_odd_p[2] <= ycc_odd1;
		vkf_p[2] <= vkf1;
		for (m = 3; m <= PE; m = m + 1) begin
			fe[m] <= fe[m - 1];
			ycc_odd_p[m] <= ycc_odd_p[m - 1];
		end
		for (m = 3; m < PE; m = m + 1)
			vkf_p[m] <= vkf_p[m - 1];
		blk1 <= i_blk || ((ENABLE_SAMPLER_YCBCR != 0) && (i_vkf >= 8'hD0) && (i_vkf <= 8'hD5));
		blk_p[2]   <= blk1;
		blk_p_b[2] <= blk1;
		blk_p_c[2] <= blk1;
		esgn_p[2]  <= esgn1;
		for (m = 3; m < PE; m = m + 1) begin
			blk_p[m]   <= blk_p[m - 1];
			blk_p_b[m] <= blk_p_b[m - 1];
			blk_p_c[m] <= blk_p_c[m - 1];
			esgn_p[m]  <= esgn_p[m - 1];
		end
		blk_pe_r[10:0]  <= {11{blk_p[PE - 1]}};
		blk_pe_r[21:11] <= {11{blk_p_b[PE - 1]}};
		blk_pe_r[32:22] <= {11{blk_p_c[PE - 1]}};
		esgn_pe_r       <= {6{esgn_p[PE - 1]}};
		is_bc_pe_r      <= {16{is_bc_pre}};
		is_astc_pe_r    <= {16{is_astc_pre}};
		is_ycc_pe_r     <= {16{is_ycc_pre}};
		is_etc_pe_r     <= {16{is_etc_pre}};
		bc_fp16_pe_r    <= {8{bc_fp16_pre}};
		bc1_rgb_pe_r    <= (ENABLE_BC != 0) && (vkf_pre[7:1] == 7'h40);
		astc_hdr_pe_r   <= {8{astc_hdr_pre}};
		ycc_d0_pe_r     <= {3{vkf_pre == 8'hD0}};
		ycc_d1_pe_r     <= {3{vkf_pre == 8'hD1}};
		bc_inf_pe_q     <= bc_inf_pre_w;
		astc_inf_pe_q   <= astc_inf_pre_w;
	end
	wire [1:0] ope = fe[PE][136:135], cse = fe[PE][134:133];
	wire [3:0] aide = fe[PE][132:129];
	wire tbe = fe[PE][128];
	wire [127:0] rawe = fe[PE][127:0];

	/* ---- PE → PC: the converter's inputs ---- */
	wire [10:0] er = e_tx[10:0], eg = e_tx[26:16];
	wire [10:0] ner, neg_g;

	am_sub #(.W(11)) u_ner (.a(11'd0), .b(er), .bi(1'b0), .d(ner), .bo(u_ner_nc));
	am_sub #(.W(11)) u_neg (.a(11'd0), .b(eg), .bi(1'b0), .d(neg_g), .bo(u_neg_nc));

	wire esgn_raw_0;
	(* keep = "true" *) wire es_er_lo = esgn_raw_0 && er[10];
	wire esgn_raw_1;
	(* keep = "true" *) wire es_er_hi = esgn_raw_1 && er[10];
	wire esgn_raw_2;
	(* keep = "true" *) wire es_eg_lo = esgn_raw_2 && eg[10];
	wire esgn_raw_3;
	(* keep = "true" *) wire es_eg_hi = esgn_raw_3 && eg[10];
	wire esgn        = esgn_pe_r[5];	/* signed EAC */
	assign esgn_raw_0 = esgn_pe_r[0];
	assign esgn_raw_1 = esgn_pe_r[1];
	assign esgn_raw_2 = esgn_pe_r[2];
	assign esgn_raw_3 = esgn_pe_r[3];
	wire esgn_inf    = esgn_pe_r[4];
	(* keep = "true" *) wire [1:0] ek_s = e_kind;
	wire [67:0] etc_inf =
		ek_s[1] ? (esgn_inf ? e_inf_s2 : e_inf_u2) : ek_s[0] ? e_inf_43 : e_inf_37;
	wire [31:0] etc_raw32 = {
		esgn_raw_3 ? 5'd0 : e_tx[31:27], es_eg_hi ? neg_g[10:6] : e_tx[26:22], es_eg_lo ? neg_g[5:0] : e_tx[21:16],
		esgn_raw_1 ? 5'd0 : e_tx[15:11], es_er_hi ? ner[10:6]   : e_tx[10:6],  es_er_lo ? ner[5:0]   : e_tx[5:0]
	};

	/* Y'CbCr unpack to {A=0xFF, B=Cb, G=Y', R=Cr} for atg_fmt_cvt -> atg_tu_ycbcr */
	wire [7:0] ycc_y_w  = ycc_d0_pe_r[0] ? (ycc_odd_p[PE] ? rawe[23:16] : rawe[7:0]) :
	                      ycc_d1_pe_r[0] ? (ycc_odd_p[PE] ? rawe[31:24] : rawe[15:8]) : rawe[7:0];
	wire [7:0] ycc_cb_w = ycc_d0_pe_r[1] ? rawe[15:8] : ycc_d1_pe_r[1] ? rawe[7:0] : 8'h80;
	wire [7:0] ycc_cr_w = ycc_d0_pe_r[2] ? rawe[31:24] : ycc_d1_pe_r[2] ? rawe[23:16] : 8'h80;
	wire [31:0] ycc_raw32 = {8'hFF, ycc_cb_w, ycc_y_w, ycc_cr_w};

	/* Byte-sliced FO<=8 muxes for crawc (128b) and slice-replicated muxes for cinfc (68b) */
	wire [63:0] bc_raw64, astc_raw64;
	wire [127:0] non_etc_raw;
	wire [67:0] e_inf;
	genvar gb;
	generate
	for (gb = 0; gb < 8; gb = gb + 1) begin : g_pe_raw64
		if (gb < 4) begin : g_lo4
			assign bc_raw64[gb*8 +: 8]   = bc_fp16_pe_r[gb]  ? bc_fp16_pe[gb*8 +: 8]   :
			                               bc_rgba_pe[gb*8 +: 8] | {8{(gb == 3) && bc1_rgb_pe_r}};
			assign astc_raw64[gb*8 +: 8] = astc_hdr_pe_r[gb] ? astc_fp16_pe[gb*8 +: 8] : astc_rgba_pe[gb*8 +: 8];
			assign non_etc_raw[gb*8 +: 8] =
				is_ycc_pe_r[gb]  ? ycc_raw32[gb*8 +: 8]  :
				is_astc_pe_r[gb] ? astc_raw64[gb*8 +: 8] :
				is_bc_pe_r[gb]   ? bc_raw64[gb*8 +: 8]   : rawe[gb*8 +: 8];
		end else begin : g_hi4
			assign bc_raw64[gb*8 +: 8]   = bc_fp16_pe_r[gb]  ? bc_fp16_pe[gb*8 +: 8]   : 8'd0;
			assign astc_raw64[gb*8 +: 8] = astc_hdr_pe_r[gb] ? astc_fp16_pe[gb*8 +: 8] : 8'd0;
			assign non_etc_raw[gb*8 +: 8] =
				!blk_pe_r[gb]    ? rawe[gb*8 +: 8]       :
				is_ycc_pe_r[gb]  ? 8'd0                  :
				is_astc_pe_r[gb] ? astc_raw64[gb*8 +: 8] :
				is_bc_pe_r[gb]   ? bc_raw64[gb*8 +: 8]   : 8'd0;
		end
	end
	for (gb = 8; gb < 16; gb = gb + 1) begin : g_pe_raw_hi
		assign non_etc_raw[gb*8 +: 8] = blk_pe_r[gb] ? 8'd0 : rawe[gb*8 +: 8];
	end
	for (gb = 0; gb < 8; gb = gb + 1) begin : g_pe_inf
		localparam integer LO = gb * 8;
		localparam integer HI = (gb == 7) ? 67 : (gb * 8 + 7);
		assign e_inf[HI:LO] =
			is_ycc_pe_r[8 + gb]  ? e_inf_37[HI:LO]      :
			is_astc_pe_r[8 + gb] ? astc_inf_pe_q[HI:LO] :
			is_bc_pe_r[8 + gb]   ? bc_inf_pe_q[HI:LO]   : etc_inf[HI:LO];
	end
	endgenerate

	(* extract_reset = "no", max_fanout = 16 *) reg [127:0] crawc;
	(* extract_reset = "no", max_fanout = 16 *) reg [67:0] cinfc;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
	reg cinfc_0_a, cinfc_0_b, cinfc_0_c, cinfc_0_d, cinfc_0_e;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
	reg cinfc_14_a, cinfc_14_b, cinfc_14_c, cinfc_14_d, cinfc_14_e;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
	reg [2:0] cinfc_pos [0:5][0:3];
	(* extract_reset = "no", max_fanout = 16 *) reg [1:0] ckc;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
	reg [7:0] ckc_wp_r;
	(* extract_reset = "no", max_fanout = 16 *) reg cstenc;
	(* extract_reset = "no", max_fanout = 16 *) reg [11:0] mc;	/* {op, cs, aid, tb, es, ers, egs} */
	integer icp;
	always @(posedge clk) begin
		for (i = 0; i < 4; i = i + 1)
			crawc[i*8 +: 8] <= is_etc_pe_r[i] ? etc_raw32[i*8 +: 8] : non_etc_raw[i*8 +: 8];
		for (i = 4; i < 16; i = i + 1)
			crawc[i*8 +: 8] <= non_etc_raw[i*8 +: 8];
		for (i = 0; i < 4; i = i + 1)
			cinfc[i*16 +: 16] <= blk_pe_r[16 + i] ? e_inf[i*16 +: 16] : i_inf[i*16 +: 16];
		cinfc[67:64] <= blk_pe_r[20] ? e_inf[67:64] : i_inf[67:64];
		cinfc_0_a    <= blk_pe_r[21] ? e_inf[0]     : i_inf[0];
		cinfc_0_b    <= blk_pe_r[22] ? e_inf[0]     : i_inf[0];
		cinfc_0_c    <= blk_pe_r[23] ? e_inf[0]     : i_inf[0];
		cinfc_0_d    <= blk_pe_r[27] ? e_inf[0]     : i_inf[0];
		cinfc_0_e    <= blk_pe_r[29] ? e_inf[0]     : i_inf[0];
		cinfc_14_a   <= blk_pe_r[24] ? e_inf[14]    : i_inf[14];
		cinfc_14_b   <= blk_pe_r[25] ? e_inf[14]    : i_inf[14];
		cinfc_14_c   <= blk_pe_r[26] ? e_inf[14]    : i_inf[14];
		cinfc_14_d   <= blk_pe_r[28] ? e_inf[14]    : i_inf[14];
		cinfc_14_e   <= blk_pe_r[30] ? e_inf[14]    : i_inf[14];
		for (icp = 0; icp < 6; icp = icp + 1) begin
			cinfc_pos[icp][0] <= blk_pe_r[21 + icp] ? e_inf[22:20] : i_inf[22:20];
			cinfc_pos[icp][1] <= blk_pe_r[21 + icp] ? e_inf[35:33] : i_inf[35:33];
			cinfc_pos[icp][2] <= blk_pe_r[27 + icp] ? e_inf[48:46] : i_inf[48:46];
			cinfc_pos[icp][3] <= blk_pe_r[27 + icp] ? e_inf[61:59] : i_inf[61:59];
		end
		ckc <= cse;
		ckc_wp_r <= {4{cse}};
		cstenc <= i_sten && !blk_pe_r[23];
		mc <= {ope, cse, aide, tbe, esgn, er[10], eg[10]};
	end

	/* ---- PC → PV: the component (inlined atg_fmt_cvt with 3-LUT st4 sticky bit) ---- */
	wire [31:0] upv;

	generate
	if (1) begin : cvt
		wire [127:0] i_raw = crawc;
		wire [67:0]  cvt_inf = cinfc;
		wire [1:0]   i_k   = ckc;
		wire         i_sten_c = cstenc;
		(* extract_reset = "no" *) reg  [31:0]  o_val;
		assign upv = o_val;

		wire u_neg_c_nc, u_wm1_nc, u_e5b_nc, u_hexp_nc, u_hden_nc, u_e5x_nc, u_q_nc, u_e127_nc,
			u_e126_nc;
		integer ci_idx;

		localparam [2:0] K_CST = 3'd0, K_DIR = 3'd1, K_UN = 3'd2, K_SN = 3'd3, K_HF = 3'd4,
			K_E5 = 3'd5;

		/* ---- U1 ---- */
		(* keep = "true" *) wire [1:0] k_cval = i_k;
		(* keep = "true" *) wire [1:0] k_wp = i_k;

		wire [2:0] ty = cvt_inf[11:9];
		wire isint = ty == ATG_FMT_UINT || ty == ATG_FMT_SINT;
		reg cst_u1;
		reg [31:0] cval_u1;
		reg [6:0] pos;
		reg [5:0] w_u1;
		reg [3:0] pos_lo_rep [0:3];
		integer kp_i;
		always @(*) begin
			cst_u1 = 1'b1;
			if (!cinfc_0_c || cinfc_14_c)
				cst_u1 = 1'b1;
			else if (i_sten_c)
				cst_u1 = 1'b1;
			else if ({1'b0, k_cval} >= cvt_inf[8:6])
				cst_u1 = 1'b1;
			else
				cst_u1 = 1'b0;

			if (!cinfc_0_a || cinfc_14_a)
				cval_u1[31:24] = (k_cval == 2'd3) ? 8'h3F : 8'd0;
			else if (i_sten_c)
				cval_u1[31:24] = (k_cval == 2'd3) ? (cvt_inf[13] ? 8'd0 : 8'h3F) : 8'd0;
			else if ({1'b0, k_cval} >= cvt_inf[8:6])
				cval_u1[31:24] = (k_cval == 2'd3) ? (isint ? 8'd0 : 8'h3F) : 8'd0;
			else
				cval_u1[31:24] = 8'd0;

			if (!cinfc_0_d || cinfc_14_d)
				cval_u1[23:16] = (k_cval == 2'd3) ? 8'h80 : 8'd0;
			else if (i_sten_c)
				cval_u1[23:16] = (k_cval == 2'd3) ? (cvt_inf[13] ? 8'd0 : 8'h80) : 8'd0;
			else if ({1'b0, k_cval} >= cvt_inf[8:6])
				cval_u1[23:16] = (k_cval == 2'd3) ? (isint ? 8'd0 : 8'h80) : 8'd0;
			else
				cval_u1[23:16] = 8'd0;

			cval_u1[15:8] = 8'd0;

			if (!cinfc_0_b || cinfc_14_b)
				cval_u1[7:4] = 4'd0;
			else if (i_sten_c)
				cval_u1[7:4] = (k_cval == 2'd3) ? 4'd0 :
					(k_cval == 2'd0 && cvt_inf[13]) ? ((cvt_inf[5:1] == 5'd8) ? i_raw[39:36] : i_raw[31:28]) : 4'd0;
			else
				cval_u1[7:4] = 4'd0;

			if (!cinfc_0_e || cinfc_14_e)
				cval_u1[3:0] = 4'd0;
			else if (i_sten_c)
				cval_u1[3:0] = (k_cval == 2'd3) ? (cvt_inf[13] ? 4'd1 : 4'd0) :
					(k_cval == 2'd0 && cvt_inf[13]) ? ((cvt_inf[5:1] == 5'd8) ? i_raw[35:32] : i_raw[27:24]) : 4'd0;
			else if ({1'b0, k_cval} >= cvt_inf[8:6])
				cval_u1[3:0] = (k_cval == 2'd3) ? (isint ? 4'd1 : 4'd0) : 4'd0;
			else
				cval_u1[3:0] = 4'd0;
			case (k_wp)
			2'd0: {w_u1, pos} = cvt_inf[28:16];
			2'd1: {w_u1, pos} = cvt_inf[41:29];
			2'd2: {w_u1, pos} = cvt_inf[54:42];
			default: {w_u1, pos} = cvt_inf[67:55];
			endcase
			for (kp_i = 0; kp_i < 4; kp_i = kp_i + 1) begin
				case (ckc_wp_r[kp_i*2 +: 2])
				2'd0:    pos_lo_rep[kp_i] = cvt_inf[19:16];
				2'd1:    pos_lo_rep[kp_i] = cvt_inf[32:29];
				2'd2:    pos_lo_rep[kp_i] = cvt_inf[45:42];
				default: pos_lo_rep[kp_i] = cvt_inf[58:55];
				endcase
			end
		end

		wire [2:0] cpos_0a = cinfc_pos[0][ckc_wp_r[1:0]];
		wire [2:0] cpos_0b = cinfc_pos[1][ckc_wp_r[1:0]];
		wire [2:0] cpos_1a = cinfc_pos[2][ckc_wp_r[3:2]];
		wire [2:0] cpos_1b = cinfc_pos[3][ckc_wp_r[3:2]];
		wire [2:0] cpos_2a = cinfc_pos[4][ckc_wp_r[5:4]];
		wire [2:0] cpos_2b = cinfc_pos[5][ckc_wp_r[5:4]];

		reg [7:0] raw_w0_lo, raw_w0_hi;
		reg [7:0] raw_w1_lo, raw_w1_hi;
		reg [7:0] raw_w2_lo, raw_w2_hi;

		always @(*) begin
			case (cpos_0a)
			3'd0: raw_w0_lo = i_raw[7:0];
			3'd1: raw_w0_lo = i_raw[23:16];
			3'd2: raw_w0_lo = i_raw[39:32];
			3'd3: raw_w0_lo = i_raw[55:48];
			3'd4: raw_w0_lo = i_raw[71:64];
			3'd5: raw_w0_lo = i_raw[87:80];
			3'd6: raw_w0_lo = i_raw[103:96];
			default: raw_w0_lo = i_raw[119:112];
			endcase

			case (cpos_0b)
			3'd0: raw_w0_hi = i_raw[15:8];
			3'd1: raw_w0_hi = i_raw[31:24];
			3'd2: raw_w0_hi = i_raw[47:40];
			3'd3: raw_w0_hi = i_raw[63:56];
			3'd4: raw_w0_hi = i_raw[79:72];
			3'd5: raw_w0_hi = i_raw[95:88];
			3'd6: raw_w0_hi = i_raw[111:104];
			default: raw_w0_hi = i_raw[127:120];
			endcase

			case (cpos_1a)
			3'd0: raw_w1_lo = i_raw[23:16];
			3'd1: raw_w1_lo = i_raw[39:32];
			3'd2: raw_w1_lo = i_raw[55:48];
			3'd3: raw_w1_lo = i_raw[71:64];
			3'd4: raw_w1_lo = i_raw[87:80];
			3'd5: raw_w1_lo = i_raw[103:96];
			3'd6: raw_w1_lo = i_raw[119:112];
			default: raw_w1_lo = 8'd0;
			endcase

			case (cpos_1b)
			3'd0: raw_w1_hi = i_raw[31:24];
			3'd1: raw_w1_hi = i_raw[47:40];
			3'd2: raw_w1_hi = i_raw[63:56];
			3'd3: raw_w1_hi = i_raw[79:72];
			3'd4: raw_w1_hi = i_raw[95:88];
			3'd5: raw_w1_hi = i_raw[111:104];
			3'd6: raw_w1_hi = i_raw[127:120];
			default: raw_w1_hi = 8'd0;
			endcase

			case (cpos_2a)
			3'd0: raw_w2_lo = i_raw[39:32];
			3'd1: raw_w2_lo = i_raw[55:48];
			3'd2: raw_w2_lo = i_raw[71:64];
			3'd3: raw_w2_lo = i_raw[87:80];
			3'd4: raw_w2_lo = i_raw[103:96];
			3'd5: raw_w2_lo = i_raw[119:112];
			default: raw_w2_lo = 8'd0;
			endcase

			case (cpos_2b)
			3'd0: raw_w2_hi = i_raw[47:40];
			3'd1: raw_w2_hi = i_raw[63:56];
			3'd2: raw_w2_hi = i_raw[79:72];
			3'd3: raw_w2_hi = i_raw[95:88];
			3'd4: raw_w2_hi = i_raw[111:104];
			3'd5: raw_w2_hi = i_raw[127:120];
			default: raw_w2_hi = 8'd0;
			endcase
		end

		wire [15:0] raw_w0 = {raw_w0_hi, raw_w0_lo};
		wire [15:0] raw_w1 = {raw_w1_hi, raw_w1_lo};
		wire [15:0] raw_w2 = {raw_w2_hi, raw_w2_lo};
		wire [47:0] raw_win = {raw_w2, raw_w1, raw_w0};

		(* extract_reset = "no", keep = "true", equivalent_register_removal = "no" *) reg cst0_0_lo, cst0_0_hi, cst0_1_lo, cst0_1_hi, cst0_2_lo, cst0_2_hi, cst0_3_lo, cst0_3_hi, cst0_k;
		(* extract_reset = "no" *) reg [31:0] cval0;
		(* extract_reset = "no", ram_style = "registers" *) reg [31:0] raw0_s0, raw0_s1, raw0_s2, raw0_s3;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [4:0] pos0_r [0:3][0:7];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [5:0] w0_0, w0_1, w0_2, w0_3, w0_4, w0_4_hi, w0_5, w0_5_hi, w0_6, w0_7, w0_8, w0_srgb_a, w0_srgb_b;
		(* extract_reset = "no", keep = "true", equivalent_register_removal = "no" *) reg [2:0] ty0_0, ty0_1, ty0_2, ty0_3, ty0_k;
		(* extract_reset = "no", keep = "true", equivalent_register_removal = "no" *) reg [2:0] ty0_sn0, ty0_sn1, ty0_sn2, ty0_uw, ty0_snmin;
		(* extract_reset = "no", keep = "true", equivalent_register_removal = "no" *) reg [1:0] k0_0, k0_1, k0_2, k0_3;
		(* extract_reset = "no" *) reg [4:0] e5e0;
		integer kp_s, kp_b;
		always @(posedge clk) begin
			cst0_0_lo <= cst_u1; cst0_0_hi <= cst_u1;
			cst0_1_lo <= cst_u1; cst0_1_hi <= cst_u1;
			cst0_2_lo <= cst_u1; cst0_2_hi <= cst_u1;
			cst0_3_lo <= cst_u1; cst0_3_hi <= cst_u1;
			cst0_k    <= cst_u1;
			cval0 <= cval_u1;
			raw0_s0 <= raw_win[31:0];
			raw0_s1 <= raw_win[39:8];
			raw0_s2 <= raw_win[47:16];
			raw0_s3 <= {8'd0, raw_win[47:24]};
			for (kp_s = 0; kp_s < 4; kp_s = kp_s + 1)
				for (kp_b = 0; kp_b < 8; kp_b = kp_b + 1)
					pos0_r[kp_s][kp_b] <= {pos_lo_rep[kp_s][0], pos_lo_rep[kp_s]};
			w0_0 <= w_u1;
			w0_1 <= w_u1;
			w0_2 <= w_u1;
			w0_3 <= w_u1;
			w0_4 <= w_u1;
			w0_4_hi <= w_u1;
			w0_5 <= w_u1;
			w0_5_hi <= w_u1;
			w0_6 <= w_u1;
			w0_7 <= w_u1;
			w0_8 <= w_u1;
			w0_srgb_a <= w_u1;
			w0_srgb_b <= w_u1;
			ty0_0 <= ty;
			ty0_1 <= ty;
			ty0_2 <= ty;
			ty0_3 <= ty;
			ty0_k <= ty;
			ty0_sn0 <= ty;
			ty0_sn1 <= ty;
			ty0_sn2 <= ty;
			ty0_uw <= ty;
			ty0_snmin <= ty;
			k0_0 <= i_k;
			k0_1 <= i_k;
			k0_2 <= i_k;
			k0_3 <= i_k;
			e5e0 <= i_raw[31:27];
		end

		/* ---- U1b: the field (per-bit pos0_r FF replication, bit0 split via [4]/[0] -> FO <= 8) ---- */
		function sel16_p;
			input [15:0] v;
			input [4:0]  p;
			reg [7:0] l1;
			reg [3:0] l2;
			reg [1:0] l3;
			integer k;
			begin
				for (k = 0; k < 4; k = k + 1) begin
					l1[k]     = p[0] ? v[2*k + 1] : v[2*k];
					l1[4 + k] = p[4] ? v[2*k + 9] : v[2*k + 8];
				end
				for (k = 0; k < 4; k = k + 1)
					l2[k] = p[1] ? l1[2*k + 1] : l1[2*k];
				l3[0] = p[2] ? l2[1] : l2[0];
				l3[1] = p[2] ? l2[3] : l2[2];
				sel16_p = p[3] ? l3[1] : l3[0];
			end
		endfunction
		wire [7:0] fsel_0, fsel_1, fsel_2, fsel_3;
		genvar gfs;
		for (gfs = 0; gfs < 8; gfs = gfs + 1) begin : g_fsel
			assign fsel_0[gfs] = sel16_p(raw0_s0[gfs +: 16], pos0_r[0][gfs]);
			assign fsel_1[gfs] = sel16_p(raw0_s1[gfs +: 16], pos0_r[1][gfs]);
			assign fsel_2[gfs] = sel16_p(raw0_s2[gfs +: 16], pos0_r[2][gfs]);
			assign fsel_3[gfs] = sel16_p(raw0_s3[gfs +: 16], pos0_r[3][gfs]);
		end

		reg [7:0] msk_u1_0, msk_u1_0_sa, msk_u1_0_sb, msk_u1_1, msk_u1_2, msk_u1_3;
		always @(*) begin
			for (ci_idx = 0; ci_idx < 8; ci_idx = ci_idx + 1) begin
				msk_u1_0[ci_idx]    = ci_idx[5:0] < w0_0;
				msk_u1_0_sa[ci_idx] = ci_idx[5:0] < w0_srgb_a;
				msk_u1_0_sb[ci_idx] = ci_idx[5:0] < w0_srgb_b;
			end
			for (ci_idx = 8; ci_idx < 16; ci_idx = ci_idx + 1)
				msk_u1_1[ci_idx - 8] = ci_idx[5:0] < w0_1;
			for (ci_idx = 16; ci_idx < 24; ci_idx = ci_idx + 1)
				msk_u1_2[ci_idx - 16] = ci_idx[5:0] < w0_2;
			for (ci_idx = 24; ci_idx < 32; ci_idx = ci_idx + 1)
				msk_u1_3[ci_idx - 24] = ci_idx[5:0] < w0_3;
		end

		wire [15:0] fsel_lo = {fsel_1, fsel_0};
		wire [15:0] fsel_hi = {fsel_3, fsel_2};
		wire [15:0] msk_u1_lo = {msk_u1_1, msk_u1_0};
		wire [15:0] msk_u1_hi = {msk_u1_3, msk_u1_2};
		wire [15:0] fsel_lo_m = fsel_lo & msk_u1_lo;
		wire [15:0] fsel_hi_m = fsel_hi & msk_u1_hi;
		wire [32:0] fsel_fx = {fsel_hi_m, fsel_lo_m, 1'b0};
		reg [7:0] fx_half_a_w, fx_half_b_w;
		reg [15:0] msk2_lo_w, msk2_hi_w;
		always @(*) begin
			for (ci_idx = 0; ci_idx < 2; ci_idx = ci_idx + 1) begin
				fx_half_a_w[ci_idx*2 + 0] = fsel_fx[{1'b0, ci_idx[1:0], 1'b0, w0_4[1:0]}];
				fx_half_a_w[ci_idx*2 + 1] = fsel_fx[{1'b0, ci_idx[1:0], 1'b1, w0_4[1:0]}];
				fx_half_b_w[ci_idx*2 + 0] = fsel_fx[{1'b0, ci_idx[1:0], 1'b0, w0_5[1:0]}];
				fx_half_b_w[ci_idx*2 + 1] = fsel_fx[{1'b0, ci_idx[1:0], 1'b1, w0_5[1:0]}];
			end
			for (ci_idx = 2; ci_idx < 4; ci_idx = ci_idx + 1) begin
				fx_half_a_w[ci_idx*2 + 0] = fsel_fx[{1'b0, ci_idx[1:0], 1'b0, w0_4_hi[1:0]}];
				fx_half_a_w[ci_idx*2 + 1] = fsel_fx[{1'b0, ci_idx[1:0], 1'b1, w0_4_hi[1:0]}];
				fx_half_b_w[ci_idx*2 + 0] = fsel_fx[{1'b0, ci_idx[1:0], 1'b0, w0_5_hi[1:0]}];
				fx_half_b_w[ci_idx*2 + 1] = fsel_fx[{1'b0, ci_idx[1:0], 1'b1, w0_5_hi[1:0]}];
			end
			for (ci_idx = 0; ci_idx < 12; ci_idx = ci_idx + 1)
				msk2_lo_w[ci_idx] = ci_idx[5:0] < w0_6;
			for (ci_idx = 12; ci_idx < 16; ci_idx = ci_idx + 1)
				msk2_lo_w[ci_idx] = ci_idx[5:0] < w0_7;
			for (ci_idx = 16; ci_idx < 24; ci_idx = ci_idx + 1)
				msk2_hi_w[ci_idx - 16] = ci_idx[5:0] < w0_7;
			for (ci_idx = 24; ci_idx < 32; ci_idx = ci_idx + 1)
				msk2_hi_w[ci_idx - 16] = ci_idx[5:0] < w0_8;
		end

		(* extract_reset = "no", keep = "true", equivalent_register_removal = "no" *) reg cst1_0_lo, cst1_0_hi, cst1_1_lo, cst1_1_hi, cst1_2_lo, cst1_2_hi, cst1_3_lo, cst1_3_hi, cst1_k;
		(* extract_reset = "no" *) reg [31:0] cval1;
		(* extract_reset = "no", ram_style = "registers" *) reg [15:0] fld1_lo;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [15:0] fld1_lo_uc;
		(* extract_reset = "no", ram_style = "registers" *) reg [15:0] fld1_hi;
		(* extract_reset = "no", ram_style = "registers", keep = "true", equivalent_register_removal = "no" *) reg [7:0] fld1_srgb_0, fld1_srgb_1, fld1_srgb_2, fld1_srgb_3, fld1_srgb_4, fld1_srgb_5, fld1_srgb_6, fld1_srgb_7;
		(* extract_reset = "no" *) reg [7:0] fx_half_a_r, fx_half_b_r;
		(* extract_reset = "no" *) reg fx_bit32_r;
		(* extract_reset = "no" *) reg [15:0] msk2_lo_r, msk2_hi_r;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [5:0] w1_ctrl_w8a, w1_ctrl_wm, w1_ctrl_he, w1_ctrl_x_lo, w1_ctrl_x_hi, w1_ctrl_k;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [7:0] w8_1_cp;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [7:0] w1_fx_b2;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [2:0] w1_fx_hi [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [2:0] ty1_0, ty1_1, ty1_2, ty1_3, ty1_k, ty1_k_he, ty1_k_x_lo, ty1_k_x_hi, ty1_k_hs;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [2:0] ty1_sn0, ty1_sn2, ty1_uw, ty1_snmin;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [2:0] ty1_sn1 [0:7];
		(* extract_reset = "no", keep = "true", equivalent_register_removal = "no" *) reg [1:0] k1_0, k1_1, k1_2, k1_3;
		(* extract_reset = "no" *) reg [4:0] e5e1;
		always @(posedge clk) begin
			cst1_0_lo <= cst0_0_lo; cst1_0_hi <= cst0_0_hi;
			cst1_1_lo <= cst0_1_lo; cst1_1_hi <= cst0_1_hi;
			cst1_2_lo <= cst0_2_lo; cst1_2_hi <= cst0_2_hi;
			cst1_3_lo <= cst0_3_lo; cst1_3_hi <= cst0_3_hi;
			cst1_k    <= cst0_k;
			cval1 <= cval0;
			fld1_lo <= fsel_lo_m;
			fld1_lo_uc <= fsel_lo_m;
			fld1_hi <= fsel_hi_m;
			fld1_srgb_0 <= fsel_0 & msk_u1_0_sa;
			fld1_srgb_1 <= fsel_0 & msk_u1_0_sa;
			fld1_srgb_2 <= fsel_0 & msk_u1_0_sa;
			fld1_srgb_3 <= fsel_0 & msk_u1_0_sa;
			fld1_srgb_4 <= fsel_0 & msk_u1_0_sb;
			fld1_srgb_5 <= fsel_0 & msk_u1_0_sb;
			fld1_srgb_6 <= fsel_0 & msk_u1_0_sb;
			fld1_srgb_7 <= fsel_0 & msk_u1_0_sb;
			fx_half_a_r <= fx_half_a_w;
			fx_half_b_r <= fx_half_b_w;
			fx_bit32_r  <= fsel_hi_m[15];
			msk2_lo_r   <= msk2_lo_w;
			msk2_hi_r   <= msk2_hi_w;
			w1_ctrl_w8a  <= w0_1;
			w8_1_cp      <= {8{w0_1 == 6'd8}};
			w1_ctrl_wm   <= w0_1;
			w1_ctrl_he   <= w0_1;
			w1_ctrl_x_lo <= w0_1;
			w1_ctrl_x_hi <= w0_1;
			w1_ctrl_k    <= w0_1;
			for (kp_b = 0; kp_b < 2; kp_b = kp_b + 1) begin
				w1_fx_b2[kp_b]     <= w0_4[2];
				w1_fx_b2[2 + kp_b] <= w0_4_hi[2];
				w1_fx_b2[4 + kp_b] <= w0_5[2];
				w1_fx_b2[6 + kp_b] <= w0_5_hi[2];
			end
			w1_fx_hi[0] <= w0_4[5:3];
			w1_fx_hi[1] <= w0_4_hi[5:3];
			w1_fx_hi[2] <= w0_5[5:3];
			w1_fx_hi[3] <= w0_5_hi[5:3];
			ty1_0 <= ty0_0;
			ty1_1 <= ty0_1;
			ty1_2 <= ty0_2;
			ty1_3 <= ty0_3;
			ty1_k      <= ty0_k;
			ty1_k_he   <= ty0_k;
			ty1_k_x_lo <= ty0_k;
			ty1_k_x_hi <= ty0_k;
			ty1_k_hs   <= ty0_k;
			ty1_sn0 <= ty0_sn0;
			for (kp_b = 0; kp_b < 8; kp_b = kp_b + 1)
				ty1_sn1[kp_b] <= ty0_sn1;
			ty1_sn2 <= ty0_sn2;
			ty1_uw <= ty0_uw;
			ty1_snmin <= ty0_snmin;
			k1_0 <= k0_0;
			k1_1 <= k0_1;
			k1_2 <= k0_2;
			k1_3 <= k0_3;
			e5e1 <= e5e0;
		end

		/* ---- U2 ---- */
		wire [31:0] fld1 = {fld1_hi, fld1_lo};
		wire w8_a    = w1_ctrl_w8a == 6'd8;
		wire neg_0   = w8_a ? fld1_lo_uc[7] : fld1_lo_uc[15];
		wire neg_reg = w8_a ? fld1_lo_uc[7] : fld1_lo_uc[15];
		wire [15:0] n16;

		am_sub #(.W(16)) u_neg (.a(16'd0), .b(fld1_lo_uc), .bi(1'b0), .d(n16), .bo(u_neg_c_nc));

		(* keep = "true" *) wire sn_neg_lo = (ty1_sn0 == ATG_FMT_SNORM) && neg_0;
		(* keep = "true" *) wire sn_neg_hi = (ty1_sn0 == ATG_FMT_SNORM) && neg_0;

		wire [3:0] uc_0_lo = sn_neg_lo ? n16[3:0] : fld1_lo_uc[3:0];
		wire [3:0] uc_0_hi = sn_neg_hi ? n16[7:4] : fld1_lo_uc[7:4];
		wire [7:0] uc_0 = {uc_0_hi, uc_0_lo};

		wire sn_2 = ty1_sn2 == ATG_FMT_SNORM;
		wire sn_uw = ty1_uw == ATG_FMT_SNORM;
		wire sn_min = ty1_snmin == ATG_FMT_SNORM;
		wire [5:0] wm1;

		am_sub #(.W(6)) u_wm1 (.a(w1_ctrl_wm), .b(6'd1), .bi(1'b0), .d(wm1), .bo(u_wm1_nc));

		wire [7:0] uc_2 = sn_2 ? 8'd0 : fld1_hi[7:0];
		wire [23:0] uc_rep [0:7];
		genvar guc;
		for (guc = 0; guc < 8; guc = guc + 1) begin : g_uc_r
			wire w8_b_g   = w8_1_cp[guc];
			wire neg_1_g  = w8_b_g ? fld1_lo_uc[7] : fld1_lo_uc[15];
			wire sn_neg_g = (ty1_sn1[guc] == ATG_FMT_SNORM) && neg_1_g;
			wire [7:0] uc1_g = sn_neg_g ? (w8_b_g ? 8'd0 : n16[15:8]) : fld1_lo_uc[15:8];
			assign uc_rep[guc] = {uc_2, uc1_g, uc_0};
		end

		wire [5:0] uw = sn_uw ? wm1 : ty1_uw == ATG_FMT_SRGB ? 6'd8 : w1_ctrl_wm;
		wire snmin = sn_min && (w8_a ? (fld1_lo[7:0] == 8'h80) : (fld1_lo == 16'h8000));
		wire [4:0] he = ty1_k_he == ATG_FMT_SFLOAT ? fld1[14:10] : w1_ctrl_he == 6'd11 ? fld1[10:6] : fld1[9:5];
		wire [9:0] x = {
			ty1_k_x_hi == ATG_FMT_SFLOAT ? fld1[9:5] : ty1_k_x_hi == ATG_FMT_UFLOAT ?
				(w1_ctrl_x_hi == 6'd11 ? fld1[5:1] : fld1[4:0]) : {1'b0, fld1[8:5]},
			ty1_k_x_lo == ATG_FMT_SFLOAT ? fld1[4:0] : ty1_k_x_lo == ATG_FMT_UFLOAT ?
				(w1_ctrl_x_lo == 6'd11 ? {fld1[0], 4'd0} : 5'd0) : fld1[4:0]
		};
		wire hs = ty1_k_hs == ATG_FMT_SFLOAT && fld1[15];
		wire [3:0] fx_grp_a = {
			w1_fx_b2[3] ? fx_half_a_r[7] : fx_half_a_r[6],
			w1_fx_b2[2] ? fx_half_a_r[5] : fx_half_a_r[4],
			w1_fx_b2[1] ? fx_half_a_r[3] : fx_half_a_r[2],
			w1_fx_b2[0] ? fx_half_a_r[1] : fx_half_a_r[0]
		};
		wire [3:0] fx_grp_b = {
			w1_fx_b2[7] ? fx_half_b_r[7] : fx_half_b_r[6],
			w1_fx_b2[6] ? fx_half_b_r[5] : fx_half_b_r[4],
			w1_fx_b2[5] ? fx_half_b_r[3] : fx_half_b_r[2],
			w1_fx_b2[4] ? fx_half_b_r[1] : fx_half_b_r[0]
		};
		wire fx_sgn_0 = (w1_fx_hi[0] == 3'd4) ? fx_bit32_r : fx_grp_a[w1_fx_hi[0][1:0]];
		wire fx_sgn_1 = (w1_fx_hi[1] == 3'd4) ? fx_bit32_r : fx_grp_a[w1_fx_hi[1][1:0]];
		wire fx_sgn_2 = (w1_fx_hi[2] == 3'd4) ? fx_bit32_r : fx_grp_b[w1_fx_hi[2][1:0]];
		wire fx_sgn_3 = (w1_fx_hi[3] == 3'd4) ? fx_bit32_r : fx_grp_b[w1_fx_hi[3][1:0]];
		wire [15:0] sint_lo = {
			fld1_lo[15:8] | (fx_sgn_1 ? ~msk2_lo_r[15:8] : 8'd0),
			fld1_lo[7:0]  | (fx_sgn_0 ? ~msk2_lo_r[7:0]  : 8'd0)
		};
		wire [15:0] sint_hi = {
			fld1_hi[15:8] | (fx_sgn_3 ? ~msk2_hi_r[15:8] : 8'd0),
			fld1_hi[7:0]  | (fx_sgn_2 ? ~msk2_hi_r[7:0]  : 8'd0)
		};

		(* rom_style = "distributed" *) wire [31:0] srgb_0 = atg_srgb_dec(fld1_srgb_0);
		(* rom_style = "distributed" *) wire [31:0] srgb_1 = atg_srgb_dec(fld1_srgb_1);
		(* rom_style = "distributed" *) wire [31:0] srgb_2 = atg_srgb_dec(fld1_srgb_2);
		(* rom_style = "distributed" *) wire [31:0] srgb_3 = atg_srgb_dec(fld1_srgb_3);
		(* rom_style = "distributed" *) wire [31:0] srgb_4 = atg_srgb_dec(fld1_srgb_4);
		(* rom_style = "distributed" *) wire [31:0] srgb_5 = atg_srgb_dec(fld1_srgb_5);
		(* rom_style = "distributed" *) wire [31:0] srgb_6 = atg_srgb_dec(fld1_srgb_6);
		(* rom_style = "distributed" *) wire [31:0] srgb_7 = atg_srgb_dec(fld1_srgb_7);

		wire [31:0] srgb_val = {srgb_7[31:28], srgb_6[27:24], srgb_5[23:20], srgb_4[19:16],
			srgb_3[15:12], srgb_2[11:8], srgb_1[7:4], srgb_0[3:0]};

		reg [2:0] kind_u2;
		reg [7:0] dir_u2_0, dir_u2_1, dir_u2_2, dir_u2_3;
		always @(*) begin
			kind_u2 = K_DIR;
			if (cst1_k) begin
				kind_u2 = K_CST;
			end else
				case (ty1_k)
				ATG_FMT_UNORM: kind_u2 = K_UN;
				ATG_FMT_SNORM: kind_u2 = K_SN;
				ATG_FMT_UINT: ;
				ATG_FMT_SINT: ;
				ATG_FMT_SFLOAT: kind_u2 = w1_ctrl_k == 6'd32 ? K_DIR : K_HF;
				ATG_FMT_SRGB:
					if (k1_3 == 2'd3)
						kind_u2 = K_UN;
				ATG_FMT_UFLOAT: kind_u2 = K_HF;
				default: kind_u2 = K_E5;
				endcase

			if (cst1_0_lo)
				dir_u2_0[3:0] = cval1[3:0];
			else
				case (ty1_0)
				ATG_FMT_UINT: dir_u2_0[3:0] = fld1_lo[3:0];
				ATG_FMT_SINT: dir_u2_0[3:0] = sint_lo[3:0];
				ATG_FMT_SRGB: dir_u2_0[3:0] = (k1_0 != 2'd3) ? srgb_val[3:0] : fld1_lo[3:0];
				default: dir_u2_0[3:0] = fld1_lo[3:0];
				endcase
			if (cst1_0_hi)
				dir_u2_0[7:4] = cval1[7:4];
			else
				case (ty1_0)
				ATG_FMT_UINT: dir_u2_0[7:4] = fld1_lo[7:4];
				ATG_FMT_SINT: dir_u2_0[7:4] = sint_lo[7:4];
				ATG_FMT_SRGB: dir_u2_0[7:4] = (k1_0 != 2'd3) ? srgb_val[7:4] : fld1_lo[7:4];
				default: dir_u2_0[7:4] = fld1_lo[7:4];
				endcase

			if (cst1_1_lo)
				dir_u2_1[3:0] = cval1[11:8];
			else
				case (ty1_1)
				ATG_FMT_UINT: dir_u2_1[3:0] = fld1_lo[11:8];
				ATG_FMT_SINT: dir_u2_1[3:0] = sint_lo[11:8];
				ATG_FMT_SRGB: dir_u2_1[3:0] = (k1_1 != 2'd3) ? srgb_val[11:8] : fld1_lo[11:8];
				default: dir_u2_1[3:0] = fld1_lo[11:8];
				endcase
			if (cst1_1_hi)
				dir_u2_1[7:4] = cval1[15:12];
			else
				case (ty1_1)
				ATG_FMT_UINT: dir_u2_1[7:4] = fld1_lo[15:12];
				ATG_FMT_SINT: dir_u2_1[7:4] = sint_lo[15:12];
				ATG_FMT_SRGB: dir_u2_1[7:4] = (k1_1 != 2'd3) ? srgb_val[15:12] : fld1_lo[15:12];
				default: dir_u2_1[7:4] = fld1_lo[15:12];
				endcase

			if (cst1_2_lo)
				dir_u2_2[3:0] = cval1[19:16];
			else
				case (ty1_2)
				ATG_FMT_UINT: dir_u2_2[3:0] = fld1_hi[3:0];
				ATG_FMT_SINT: dir_u2_2[3:0] = sint_hi[3:0];
				ATG_FMT_SRGB: dir_u2_2[3:0] = (k1_2 != 2'd3) ? srgb_val[19:16] : fld1_hi[3:0];
				default: dir_u2_2[3:0] = fld1_hi[3:0];
				endcase
			if (cst1_2_hi)
				dir_u2_2[7:4] = cval1[23:20];
			else
				case (ty1_2)
				ATG_FMT_UINT: dir_u2_2[7:4] = fld1_hi[7:4];
				ATG_FMT_SINT: dir_u2_2[7:4] = sint_hi[7:4];
				ATG_FMT_SRGB: dir_u2_2[7:4] = (k1_2 != 2'd3) ? srgb_val[23:20] : fld1_hi[7:4];
				default: dir_u2_2[7:4] = fld1_hi[7:4];
				endcase

			if (cst1_3_lo)
				dir_u2_3[3:0] = cval1[27:24];
			else
				case (ty1_3)
				ATG_FMT_UINT: dir_u2_3[3:0] = fld1_hi[11:8];
				ATG_FMT_SINT: dir_u2_3[3:0] = sint_hi[11:8];
				ATG_FMT_SRGB: dir_u2_3[3:0] = (k1_3 != 2'd3) ? srgb_val[27:24] : fld1_hi[11:8];
				default: dir_u2_3[3:0] = fld1_hi[11:8];
				endcase
			if (cst1_3_hi)
				dir_u2_3[7:4] = cval1[31:28];
			else
				case (ty1_3)
				ATG_FMT_UINT: dir_u2_3[7:4] = fld1_hi[15:12];
				ATG_FMT_SINT: dir_u2_3[7:4] = sint_hi[15:12];
				ATG_FMT_SRGB: dir_u2_3[7:4] = (k1_3 != 2'd3) ? srgb_val[31:28] : fld1_hi[15:12];
				default: dir_u2_3[7:4] = fld1_hi[15:12];
				endcase
		end
		wire [7:0] e5b;

		am_add #(.W(8)) u_e5b (.a(8'd112), .b({3'd0, e5e1}), .ci(1'b0), .s(e5b), .co(u_e5b_nc));

		reg [3:0] uw_code_u2;
		always @(*)
			case (uw)
			6'd1: uw_code_u2 = 4'd1;
			6'd2: uw_code_u2 = 4'd2;
			6'd4: uw_code_u2 = 4'd3;
			6'd5: uw_code_u2 = 4'd4;
			6'd6: uw_code_u2 = 4'd5;
			6'd7: uw_code_u2 = 4'd6;
			6'd8: uw_code_u2 = 4'd7;
			6'd10: uw_code_u2 = 4'd8;
			6'd11: uw_code_u2 = 4'd9;
			6'd15: uw_code_u2 = 4'd10;
			6'd16: uw_code_u2 = 4'd11;
			default: uw_code_u2 = 4'd0;
			endcase

		(* extract_reset = "no", max_fanout = 16 *) reg [2:0] kind2;
		(* extract_reset = "no", keep = "true" *) reg [7:0] dir2_0, dir2_1, dir2_2, dir2_3;
		(* extract_reset = "no", keep = "true", equivalent_register_removal = "no" *) reg [23:0] uc2_0, uc2_1, uc2_2, uc2_3, uc2_4, uc2_5, uc2_6, uc2_7;
		(* extract_reset = "no", keep = "true", equivalent_register_removal = "no" *) reg [3:0] uw_code2_0, uw_code2_1, uw_code2_2, uw_code2_3, uw_code2_4, uw_code2_5, uw_code2_6, uw_code2_7, uw_code2_8, uw_code2_9, uw_code2_10, uw_code2_11, uw_code2_12, uw_code2_13, uw_code2_14, uw_code2_15;
		(* extract_reset = "no" *) reg neg2, snmin2, hs2;
		(* extract_reset = "no" *) reg [4:0] he2;
		(* extract_reset = "no" *) reg [9:0] x2;
		(* extract_reset = "no" *) reg [7:0] e5b2;
		always @(posedge clk) begin
			kind2 <= kind_u2;
			dir2_0 <= dir_u2_0;
			dir2_1 <= dir_u2_1;
			dir2_2 <= dir_u2_2;
			dir2_3 <= dir_u2_3;
			uc2_0 <= uc_rep[0];
			uc2_1 <= uc_rep[1];
			uc2_2 <= uc_rep[2];
			uc2_3 <= uc_rep[3];
			uc2_4 <= uc_rep[4];
			uc2_5 <= uc_rep[5];
			uc2_6 <= uc_rep[6];
			uc2_7 <= uc_rep[7];
			uw_code2_0 <= uw_code_u2;
			uw_code2_1 <= uw_code_u2;
			uw_code2_2 <= uw_code_u2;
			uw_code2_3 <= uw_code_u2;
			uw_code2_4 <= uw_code_u2;
			uw_code2_5 <= uw_code_u2;
			uw_code2_6 <= uw_code_u2;
			uw_code2_7 <= uw_code_u2;
			uw_code2_8 <= uw_code_u2;
			uw_code2_9 <= uw_code_u2;
			uw_code2_10 <= uw_code_u2;
			uw_code2_11 <= uw_code_u2;
			uw_code2_12 <= uw_code_u2;
			uw_code2_13 <= uw_code_u2;
			uw_code2_14 <= uw_code_u2;
			uw_code2_15 <= uw_code_u2;
			neg2 <= neg_reg;
			snmin2 <= snmin;
			he2 <= he;
			x2 <= x;
			hs2 <= hs;
			e5b2 <= e5b;
		end

		/* ---- U3 ---- */
		function [79:0] calc_r;
			input [3:0] code;
			input [23:0] u;
			case (code)
			4'd1: calc_r = {80{u[0]}};
			4'd2: calc_r = {40{u[1:0]}};
			4'd3: calc_r = {20{u[3:0]}};
			4'd4: calc_r = {16{u[4:0]}};
			4'd5: calc_r = {u[5:0], {12{u[5:0]}}, u[5:4]};
			4'd6: calc_r = {u[6:0], {10{u[6:0]}}, u[6:4]};
			4'd7: calc_r = {10{u[7:0]}};
			4'd8: calc_r = {8{u[9:0]}};
			4'd9: calc_r = {u[10:0], {6{u[10:0]}}, u[10:8]};
			4'd10: calc_r = {u[14:0], {4{u[14:0]}}, u[14:10]};
			4'd11: calc_r = {5{u[15:0]}};
			default: calc_r = {u, u, u, u[23:16]};
			endcase
		endfunction

		wire [79:0] r_full_0  = calc_r(uw_code2_0,  uc2_0);
		wire [79:0] r_full_1  = calc_r(uw_code2_1,  uc2_0);
		wire [79:0] r_full_2  = calc_r(uw_code2_2,  uc2_1);
		wire [79:0] r_full_3  = calc_r(uw_code2_3,  uc2_1);
		wire [79:0] r_full_4  = calc_r(uw_code2_4,  uc2_2);
		wire [79:0] r_full_5  = calc_r(uw_code2_5,  uc2_2);
		wire [79:0] r_full_6  = calc_r(uw_code2_6,  uc2_3);
		wire [79:0] r_full_7  = calc_r(uw_code2_7,  uc2_3);
		wire [79:0] r_full_8  = calc_r(uw_code2_8,  uc2_4);
		wire [79:0] r_full_9  = calc_r(uw_code2_9,  uc2_4);
		wire [79:0] r_full_10 = calc_r(uw_code2_10, uc2_5);
		wire [79:0] r_full_11 = calc_r(uw_code2_11, uc2_5);
		wire [79:0] r_full_12 = calc_r(uw_code2_12, uc2_6);
		wire [79:0] r_full_13 = calc_r(uw_code2_13, uc2_6);
		wire [79:0] r_full_14 = calc_r(uw_code2_14, uc2_7);
		wire [79:0] r_full_15 = calc_r(uw_code2_15, uc2_7);

		wire [79:0] r_u3 = {
			r_full_15[79:75], r_full_14[74:70], r_full_13[69:65], r_full_12[64:60],
			r_full_11[59:55], r_full_10[54:50], r_full_9[49:45], r_full_8[44:40],
			r_full_7[39:35], r_full_6[34:30], r_full_5[29:25], r_full_4[24:20],
			r_full_3[19:15], r_full_2[14:10], r_full_1[9:5], r_full_0[4:0]
		};

		reg [3:0] hlz_u3;
		reg hfound;
		always @(*) begin
			hlz_u3 = 4'd0;
			hfound = 1'b0;
			for (ci_idx = 0; ci_idx < 10; ci_idx = ci_idx + 1)
				if (!hfound && x2[9 - ci_idx]) begin
					hlz_u3 = ci_idx[3:0];
					hfound = 1'b1;
				end
		end

		(* extract_reset = "no", max_fanout = 16 *) reg [2:0] kind3;
		(* extract_reset = "no", keep = "true" *) reg [7:0] dir3_0, dir3_1, dir3_2, dir3_3;
		(* extract_reset = "no", max_fanout = 16 *) reg [79:0] rr3;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [79:56] rr3_b, rr3_c;
		(* extract_reset = "no" *) reg neg3, snmin3, hs3;
		(* extract_reset = "no" *) reg [4:0] he3;
		(* extract_reset = "no" *) reg [9:0] x3;
		(* extract_reset = "no" *) reg [3:0] hlz3;
		(* extract_reset = "no" *) reg [7:0] e5b3;
		always @(posedge clk) begin
			kind3 <= kind2;
			dir3_0 <= dir2_0;
			dir3_1 <= dir2_1;
			dir3_2 <= dir2_2;
			dir3_3 <= dir2_3;
			rr3 <= r_u3;
			rr3_b <= r_u3[79:56];
			rr3_c <= r_u3[79:56];
			neg3 <= neg2;
			snmin3 <= snmin2;
			hs3 <= hs2;
			he3 <= he2;
			x3 <= x2;
			hlz3 <= hlz_u3;
			e5b3 <= e5b2;
		end

		/* ---- U3b: UNORM's leading zeros (balanced 2-level binary tree <= 9 cmos3) ---- */
		function [3:0] enc6_top;
			input [5:0] bits;
			begin
				enc6_top[3] = |bits;
				enc6_top[2] = !bits[5] && !bits[4] && !bits[3] && !bits[2];
				enc6_top[1] = !bits[5] && !bits[4] && (bits[3] || bits[2]);
				enc6_top[0] = !bits[5] && (bits[4] || (!bits[3] && bits[2]) || (!bits[3] && !bits[1]));
			end
		endfunction
		function [4:0] off6;
			input [2:0] v;
			begin
				case (v)
				3'd0: off6 = 5'd6;
				3'd1: off6 = 5'd7;
				3'd2: off6 = 5'd8;
				3'd3: off6 = 5'd9;
				3'd4: off6 = 5'd10;
				default: off6 = 5'd11;
				endcase
			end
		endfunction
		function [4:0] off12;
			input [2:0] v;
			begin
				case (v)
				3'd0: off12 = 5'd12;
				3'd1: off12 = 5'd13;
				3'd2: off12 = 5'd14;
				3'd3: off12 = 5'd15;
				3'd4: off12 = 5'd16;
				default: off12 = 5'd17;
				endcase
			end
		endfunction
		function [4:0] off18;
			input [2:0] v;
			begin
				case (v)
				3'd0: off18 = 5'd18;
				3'd1: off18 = 5'd19;
				3'd2: off18 = 5'd20;
				3'd3: off18 = 5'd21;
				3'd4: off18 = 5'd22;
				default: off18 = 5'd23;
				endcase
			end
		endfunction
		wire [3:0] eg3_a = enc6_top(rr3[79:74]);
		wire [3:0] eg2_a = enc6_top(rr3[73:68]);
		wire [3:0] eg1_a = enc6_top(rr3[67:62]);
		wire [3:0] eg0_a = enc6_top(rr3[61:56]);
		wire pair_u_nz_a = eg3_a[3] || eg2_a[3];
		wire pair_l_nz_a = eg1_a[3] || eg0_a[3];
		wire found_u3  = pair_u_nz_a || pair_l_nz_a;
		wire [4:0] pair_u_v_a = eg3_a[3] ? {2'd0, eg3_a[2:0]} : off6(eg2_a[2:0]);
		wire [4:0] pair_l_v_a = eg1_a[3] ? off12(eg1_a[2:0])    : off18(eg0_a[2:0]);
		wire [4:0] lz_u3_a = pair_u_nz_a ? pair_u_v_a : pair_l_nz_a ? pair_l_v_a : 5'd0;

		wire [3:0] eg3_b = enc6_top(rr3_b[79:74]);
		wire [3:0] eg2_b = enc6_top(rr3_b[73:68]);
		wire [3:0] eg1_b = enc6_top(rr3_b[67:62]);
		wire [3:0] eg0_b = enc6_top(rr3_b[61:56]);
		wire pair_u_nz_b = eg3_b[3] || eg2_b[3];
		wire pair_l_nz_b = eg1_b[3] || eg0_b[3];
		wire [4:0] pair_u_v_b = eg3_b[3] ? {2'd0, eg3_b[2:0]} : off6(eg2_b[2:0]);
		wire [4:0] pair_l_v_b = eg1_b[3] ? off12(eg1_b[2:0])    : off18(eg0_b[2:0]);
		wire [4:0] lz_u3_b = pair_u_nz_b ? pair_u_v_b : pair_l_nz_b ? pair_l_v_b : 5'd0;

		wire [3:0] eg3_c = enc6_top(rr3_c[79:74]);
		wire [3:0] eg2_c = enc6_top(rr3_c[73:68]);
		wire [3:0] eg1_c = enc6_top(rr3_c[67:62]);
		wire [3:0] eg0_c = enc6_top(rr3_c[61:56]);
		wire pair_u_nz_c = eg3_c[3] || eg2_c[3];
		wire pair_l_nz_c = eg1_c[3] || eg0_c[3];
		wire [4:0] pair_u_v_c = eg3_c[3] ? {2'd0, eg3_c[2:0]} : off6(eg2_c[2:0]);
		wire [4:0] pair_l_v_c = eg1_c[3] ? off12(eg1_c[2:0])    : off18(eg0_c[2:0]);
		wire [4:0] lz_u3_c = pair_u_nz_c ? pair_u_v_c : pair_l_nz_c ? pair_l_v_c : 5'd0;
		wire [4:0] lz_u3_d = pair_u_nz_c ? pair_u_v_c : pair_l_nz_c ? pair_l_v_c : 5'd0;

		(* extract_reset = "no", max_fanout = 16 *) reg [2:0] kind3b;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [2:0] kind3b_dir [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [2:0] kind3b_dir_3h;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [2:0] kind3b_hv [0:1];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [2:0] kind3b_hv_0, kind3b_hv_1;
		(* extract_reset = "no", keep = "true" *) reg [7:0] dir3b_0, dir3b_1, dir3b_2, dir3b_3;
		(* extract_reset = "no", max_fanout = 16 *) reg [47:0] r3_hi;
		(* extract_reset = "no" *) reg r_low_or;
		(* extract_reset = "no", max_fanout = 16 *) reg [4:0] lz3;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [2:0] lz3_un_hi_oh [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [3:0] lz3_un_lo [0:23];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [4:0] lz3_un_st [0:3];
		(* extract_reset = "no", max_fanout = 16 *) reg found3, neg3b, snmin3b, hs3b;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [4:0] he3b_0, he3b_1, he3b_2, he3b_3, he3b_exp;
		(* extract_reset = "no", max_fanout = 16 *) reg [9:0] x3b;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [3:0] hlz3b_hf_lo, hlz3b_hf_hi;
		(* extract_reset = "no", max_fanout = 16 *) reg [3:0] hlz3b_exp;
		(* extract_reset = "no", max_fanout = 16 *) reg [7:0] e5b3b;
		wire [2:0] lz_hi_oh_a = {lz_u3_a[4], (lz_u3_a[4:3] == 2'd1), (lz_u3_a[4:3] == 2'd0)};
		wire [2:0] lz_hi_oh_b = {lz_u3_b[4], (lz_u3_b[4:3] == 2'd1), (lz_u3_b[4:3] == 2'd0)};
		always @(posedge clk) begin
			kind3b <= kind3;
			for (ci_idx = 0; ci_idx < 4; ci_idx = ci_idx + 1)
				kind3b_dir[ci_idx] <= kind3;
			kind3b_dir_3h <= kind3;
			kind3b_hv[0] <= kind3;
			kind3b_hv[1] <= kind3;
			kind3b_hv_0 <= kind3;
			kind3b_hv_1 <= kind3;
			dir3b_0 <= dir3_0;
			dir3b_1 <= dir3_1;
			dir3b_2 <= dir3_2;
			dir3b_3 <= dir3_3;
			r3_hi <= rr3[79:32];
			r_low_or <= |rr3[31:8];
			lz3 <= lz_u3_a;
			lz3_un_hi_oh[0] <= lz_hi_oh_a;
			lz3_un_hi_oh[1] <= lz_hi_oh_a;
			lz3_un_hi_oh[2] <= lz_hi_oh_b;
			lz3_un_hi_oh[3] <= lz_hi_oh_b;
			for (ci_idx = 0; ci_idx < 4; ci_idx = ci_idx + 1)
				lz3_un_st[ci_idx] <= lz_u3_c;
			for (ci_idx = 0; ci_idx < 6; ci_idx = ci_idx + 1) begin
				lz3_un_lo[ci_idx]      <= {lz_u3_a[0], lz_u3_a[2:0]};
				lz3_un_lo[6 + ci_idx]  <= {lz_u3_b[0], lz_u3_b[2:0]};
				lz3_un_lo[12 + ci_idx] <= {lz_u3_c[0], lz_u3_c[2:0]};
				lz3_un_lo[18 + ci_idx] <= {lz_u3_d[0], lz_u3_d[2:0]};
			end
			found3 <= found_u3;
			neg3b <= neg3;
			snmin3b <= snmin3;
			hs3b <= hs3;
			he3b_0 <= he3;
			he3b_1 <= he3;
			he3b_2 <= he3;
			he3b_3 <= he3;
			he3b_exp <= he3;
			x3b <= x3;
			hlz3b_hf_lo <= hlz3;
			hlz3b_hf_hi <= hlz3;
			hlz3b_exp <= hlz3;
			e5b3b <= e5b3;
		end

		/* ---- U4 ---- */
		/* 2-stage sliced left shift of r3_hi[47:0] by lz3_un (0..23) -> um_hi[46:23] */
		wire [23:0] um_hi_w;
		genvar gun, gub;
		for (gun = 0; gun < 4; gun = gun + 1) begin : g_un_sl
			localparam integer UBASE = 23 + gun * 6;
			wire [12:0] uc_win;
			for (gub = 0; gub < 13; gub = gub + 1) begin : g_uc
				localparam integer UBIT = UBASE - 7 + gub;
				wire [2:0] oh = lz3_un_hi_oh[gun];
				wire b0 = r3_hi[UBIT];
				wire b1 = (UBIT >= 8)  ? r3_hi[UBIT - 8]  : 1'b0;
				wire b2 = (UBIT >= 16) ? r3_hi[UBIT - 16] : 1'b0;
				assign uc_win[gub] = (oh[0] && b0) || (oh[1] && b1) || (oh[2] && b2);
			end
			for (gub = 0; gub < 6; gub = gub + 1) begin : g_uf
				localparam integer UIDX = gun * 6 + gub;
				wire [1:0] u_l1_lo = {
					lz3_un_lo[UIDX][0] ? uc_win[gub + 4] : uc_win[gub + 5],
					lz3_un_lo[UIDX][0] ? uc_win[gub + 6] : uc_win[gub + 7]
				};
				wire [1:0] u_l1_hi = {
					lz3_un_lo[UIDX][3] ? uc_win[gub + 0] : uc_win[gub + 1],
					lz3_un_lo[UIDX][3] ? uc_win[gub + 2] : uc_win[gub + 3]
				};
				wire [1:0] u_l2 = {
					lz3_un_lo[UIDX][1] ? u_l1_hi[1] : u_l1_hi[0],
					lz3_un_lo[UIDX][1] ? u_l1_lo[1] : u_l1_lo[0]
				};
				assign um_hi_w[UIDX] = lz3_un_lo[UIDX][2] ? u_l2[1] : u_l2[0];
			end
		end

		/* Direct 3-LUT sticky bit calculation for |um_hi[22:0] | r_low_or */
		(* keep = "true" *) wire [22:0] u_st_b;
		genvar gsb;
		for (gsb = 0; gsb < 23; gsb = gsb + 1) begin : g_st_u4
			localparam [4:0] MAX_LZ_U4 = 5'd22 - gsb[4:0];
			assign u_st_b[gsb] = r3_hi[gsb] && (lz3_un_st[gsb / 6] <= MAX_LZ_U4);
		end
		(* keep = "true" *) wire [3:0] u_st_grp = {
			|u_st_b[22:18], |u_st_b[17:12], |u_st_b[11:6], |{u_st_b[5:0], r_low_or}
		};
		wire st4_w = |u_st_grp;

		wire [9:0] fsh;
		wire [7:0] hexp, hden, e5x;

		/* Inline 2-stage 4:1 left shifter on x3b[9:0] by hlz3b_hf (<= 6 cmos3, FO <= 10) */
		wire [12:0] x3b_pad = {x3b, 3'd0};
		wire [9:0] fsh_l1;
		wire [17:0] fsh_l1_pad = {fsh_l1, 8'd0};
		genvar ghf;
		for (ghf = 0; ghf < 10; ghf = ghf + 1) begin : g_hf_sh
			wire [1:0] hf_lo = (ghf < 5) ? hlz3b_hf_lo[1:0] : hlz3b_hf_hi[1:0];
			wire [3:0] h1_v = {
				x3b_pad[ghf],
				x3b_pad[ghf + 1],
				x3b_pad[ghf + 2],
				x3b_pad[ghf + 3]
			};
			assign fsh_l1[ghf] = h1_v[hf_lo];
		end
		for (ghf = 0; ghf < 10; ghf = ghf + 1) begin : g_hf_sh2
			wire [1:0] hf_hi = (ghf < 5) ? hlz3b_hf_lo[3:2] : hlz3b_hf_hi[3:2];
			assign fsh[ghf] = (hf_hi == 2'd0) ? fsh_l1_pad[ghf + 8] :
			                  (hf_hi == 2'd1) ? fsh_l1_pad[ghf + 4] :
			                                    fsh_l1_pad[ghf];
		end
		am_add #(.W(8)) u_hexp (.a({3'd0, he3b_exp}), .b(8'd112), .ci(1'b0), .s(hexp), .co(u_hexp_nc));
		am_sub #(.W(8)) u_hden (.a(8'd112), .b({4'd0, hlz3b_exp}), .bi(1'b0), .d(hden), .bo(u_hden_nc));
		am_sub #(.W(8)) u_e5x (.a(e5b3b), .b({4'd0, hlz3b_exp}), .bi(1'b0), .d(e5x), .bo(u_e5x_nc));

		wire [9:0] f = {fsh[8:0], 1'b0};
		wire [31:0] hval_e5  = x3b[8:0] == 9'd0 ? 32'd0 : {1'b0, e5x, f[9:1], 14'd0};
		wire [31:0] hval_inf = x3b != 10'd0 ? 32'h7FC00000 : {hs3b, 31'h7F800000};
		wire [31:0] hval_den = x3b == 10'd0 ? {hs3b, 31'd0} : {hs3b, hden, f, 13'd0};
		wire [31:0] hval_nrm = {hs3b, hexp, x3b, 13'd0};
		wire [7:0] hval_2 = (kind3b_hv[0] == K_E5) ? hval_e5[23:16] :
		                    (he3b_2 == 5'd31)      ? hval_inf[23:16] :
		                    (he3b_2 == 5'd0)       ? hval_den[23:16] : hval_nrm[23:16];
		wire [7:0] hval_3 = (kind3b_hv[1] == K_E5) ? hval_e5[31:24] :
		                    (he3b_3 == 5'd31)      ? hval_inf[31:24] :
		                    (he3b_3 == 5'd0)       ? hval_den[31:24] : hval_nrm[31:24];
		wire [15:0] hval_lo = {
			(kind3b_hv_1 == K_E5) ? hval_e5[15:8] : (he3b_1 == 5'd31) ? hval_inf[15:8] : (he3b_1 == 5'd0) ? hval_den[15:8] : hval_nrm[15:8],
			(kind3b_hv_0 == K_E5) ? hval_e5[7:0]  : (he3b_0 == 5'd31) ? hval_inf[7:0]  : (he3b_0 == 5'd0) ? hval_den[7:0]  : hval_nrm[7:0]
		};

		(* keep = "true" *) wire is_hfe5_0    = (kind3b_dir[0] == K_HF || kind3b_dir[0] == K_E5);
		(* keep = "true" *) wire is_hfe5_1    = (kind3b_dir[1] == K_HF || kind3b_dir[1] == K_E5);
		(* keep = "true" *) wire is_hfe5_2    = (kind3b_dir[2] == K_HF || kind3b_dir[2] == K_E5);
		(* keep = "true" *) wire is_hfe5_3_lo = (kind3b_dir[3] == K_HF || kind3b_dir[3] == K_E5);
		(* keep = "true" *) wire is_hfe5_3_hi = (kind3b_dir_3h == K_HF || kind3b_dir_3h == K_E5);

		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [2:0] kind4_b0, kind4_b1, kind4_b2, kind4_b3, kind4_sn;
		(* extract_reset = "no", keep = "true" *) reg [7:0] dir4_0, dir4_1, dir4_2, dir4_3;
		(* extract_reset = "no" *) reg [23:0] um4;
		(* extract_reset = "no" *) reg st4;
		(* extract_reset = "no", max_fanout = 16 *) reg [4:0] lz4;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [3:0] found4_b;
		(* extract_reset = "no", max_fanout = 16 *) reg neg4;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [3:0] snmin4_b;
		always @(posedge clk) begin
			kind4_b0 <= kind3b;
			kind4_b1 <= kind3b;
			kind4_b2 <= kind3b;
			kind4_b3 <= kind3b;
			kind4_sn <= kind3b;
			dir4_0 <= is_hfe5_0 ? hval_lo[7:0]  : dir3b_0;
			dir4_1 <= is_hfe5_1 ? hval_lo[15:8] : dir3b_1;
			dir4_2 <= is_hfe5_2 ? hval_2        : dir3b_2;
			dir4_3 <= {
				is_hfe5_3_hi ? hval_3[7:4] : dir3b_3[7:4],
				is_hfe5_3_lo ? hval_3[3:0] : dir3b_3[3:0]
			};
			um4 <= um_hi_w;
			st4 <= st4_w;
			lz4 <= lz3;
			found4_b <= {4{found3}};
			neg4 <= neg3b;
			snmin4_b <= {4{snmin3b}};
		end

		/* ---- U5: UNORM's rounding (never a tie), SNORM ---- */
		wire [22:0] q22;
		wire [7:0] e127, e126;
		wire ci = um4[0] && (st4 || um4[1]);
		wire q23 = (&um4[23:1]) && ci;

		am_add #(.W(23)) u_q (.a(um4[23:1]), .b(23'd0), .ci(ci), .s(q22), .co(u_q_nc));
		am_sub #(.W(8)) u_e127 (.a(8'd127), .b({3'd0, lz4}), .bi(1'b0), .d(e127), .bo(u_e127_nc));
		am_sub #(.W(8)) u_e126 (.a(8'd126), .b({3'd0, lz4}), .bi(1'b0), .d(e126), .bo(u_e126_nc));

		wire [7:0] exp = q23 ? e127 : e126;
		wire is_norm_b0 = (kind4_b0 == K_UN) || (kind4_b0 == K_SN);
		wire is_norm_b1 = (kind4_b1 == K_UN) || (kind4_b1 == K_SN);
		wire is_norm_b2 = (kind4_b2 == K_UN) || (kind4_b2 == K_SN);
		wire is_norm_b3 = (kind4_b3 == K_UN) || (kind4_b3 == K_SN);
		wire is_snmin_b0 = (kind4_b0 == K_SN) && snmin4_b[0];
		wire is_snmin_b1 = (kind4_b1 == K_SN) && snmin4_b[1];
		wire is_snmin_b2 = (kind4_b2 == K_SN) && snmin4_b[2];
		wire is_snmin_b3 = (kind4_b3 == K_SN) && snmin4_b[3];

		always @(posedge clk) begin
			o_val[7:0]   <= is_norm_b0 ? ((found4_b[0] && !is_snmin_b0) ? q22[7:0]   : 8'd0) : dir4_0;
			o_val[15:8]  <= is_norm_b1 ? ((found4_b[1] && !is_snmin_b1) ? q22[15:8]  : 8'd0) : dir4_1;
			o_val[22:16] <= is_norm_b2 ? ((found4_b[2] && !is_snmin_b2) ? q22[22:16] : 7'd0) : dir4_2[6:0];
			o_val[23]    <= is_norm_b2 ? (is_snmin_b2 ? 1'b1 : (found4_b[2] ? exp[0] : 1'b0)) : dir4_2[7];
			o_val[30:24] <= is_norm_b3 ? (is_snmin_b3 ? 7'h3F : (found4_b[3] ? exp[7:1] : 7'd0)) : dir4_3[6:0];
			o_val[31]    <= is_norm_b3 ? ((kind4_sn == K_SN) ? (is_snmin_b3 || (found4_b[3] && neg4)) : 1'b0) : dir4_3[7];
		end
		wire unused_cvt_ok = &{1'b0, cvt_inf[15], cvt_inf[12], cvt_inf[5:1], fsh[9],
			u_neg_c_nc, u_wm1_nc, u_e5b_nc, u_hexp_nc, u_hden_nc, u_e5x_nc, u_q_nc, u_e127_nc,
			u_e126_nc};
	end
	endgenerate

	(* extract_reset = "no", shreg_extract = "no" *) reg [11:0] mv [PC+1:PV];
	always @(posedge clk) begin
		mv[PC+1] <= mc;
		for (m = PC + 2; m <= PV; m = m + 1)
			mv[m] <= mv[m - 1];
	end

	/* The weight: wu wv and wa wb (P2->P4, 2 cycles), n = wu wv wa wb (P4->P7, 3 cycles).
	 * Radix-4 2-bit grouping using precomputed wu2_3x / wa2_3x reduces 8 rows to ONLY 4 rows,
	 * so P2->P3 uses ONE single 4:2 compressor and folds w[8]==1 directly into s_r[15:8] (<= 11 cmos3). */
	wire [15:0] uv_pp [0:3], ab_pp [0:3];
	genvar gw_i;
	generate
	for (gw_i = 0; gw_i < 4; gw_i = gw_i + 1) begin : g_w_pp
		wire [8:0] au   = (gw_i < 2) ? wu2_a    : wu2_b;
		wire [9:0] au3x = (gw_i < 2) ? wu2_3x_a : wu2_3x_b;
		wire [8:0] aa   = (gw_i < 2) ? wa2_a    : wa2_b;
		wire [9:0] aa3x = (gw_i < 2) ? wa2_3x_a : wa2_3x_b;
		wire [3:0] ov_lo = wv2_oh_lo[gw_i];
		wire [3:0] ov_hi = wv2_oh_hi[gw_i];
		wire [3:0] ob_lo = wb2_oh_lo[gw_i];
		wire [3:0] ob_hi = wb2_oh_hi[gw_i];
		wire [4:0] mv_lo = (ov_lo[1] ? au[4:0] : 5'd0) | (ov_lo[2] ? {au[3:0], 1'b0} : 5'd0) | (ov_lo[3] ? au3x[4:0] : 5'd0);
		wire [4:0] mv_hi = (ov_hi[1] ? {1'b0, au[8:5]} : 5'd0) | (ov_hi[2] ? au[8:4] : 5'd0) | (ov_hi[3] ? au3x[9:5] : 5'd0);
		wire [4:0] mb_lo = (ob_lo[1] ? aa[4:0] : 5'd0) | (ob_lo[2] ? {aa[3:0], 1'b0} : 5'd0) | (ob_lo[3] ? aa3x[4:0] : 5'd0);
		wire [4:0] mb_hi = (ob_hi[1] ? {1'b0, aa[8:5]} : 5'd0) | (ob_hi[2] ? aa[8:4] : 5'd0) | (ob_hi[3] ? aa3x[9:5] : 5'd0);
		assign uv_pp[gw_i] = { {(6 - gw_i*2){1'b0}}, mv_hi, mv_lo, {(gw_i*2){1'b0}} };
		assign ab_pp[gw_i] = { {(6 - gw_i*2){1'b0}}, mb_hi, mb_lo, {(gw_i*2){1'b0}} };
	end
	endgenerate

	wire [15:0] uv_sa = uv_pp[0] ^ uv_pp[1], uv_sb = uv_pp[2] ^ uv_pp[3], uv_sm = uv_sa ^ uv_sb;
	wire [15:0] uv_ca = (uv_pp[0] & uv_pp[1]) | (uv_sa & uv_pp[2]);
	wire [15:0] uv_ci = {uv_ca[14:0], 1'b0};
	wire [15:0] uv_cb = (uv_sm & uv_ci) | (~uv_sm & uv_pp[3]);
	wire [15:0] uv_sum_w = uv_sm ^ uv_ci;

	wire [15:0] ab_sa = ab_pp[0] ^ ab_pp[1], ab_sb = ab_pp[2] ^ ab_pp[3], ab_sm = ab_sa ^ ab_sb;
	wire [15:0] ab_ca = (ab_pp[0] & ab_pp[1]) | (ab_sa & ab_pp[2]);
	wire [15:0] ab_ci = {ab_ca[14:0], 1'b0};
	wire [15:0] ab_cb = (ab_sm & ab_ci) | (~ab_sm & ab_pp[3]);
	wire [15:0] ab_sum_w = ab_sm ^ ab_ci;

	(* extract_reset = "no" *) reg [15:0] uv3_s_r, uv3_c_r, ab3_s_r, ab3_c_r;
	(* extract_reset = "no" *) reg wv3_bit16_r, wb3_bit16_r;
	always @(posedge clk) begin
		uv3_s_r[7:0]  <= uv_sum_w[7:0];
		uv3_s_r[15:8] <= wv2_a[8] ? wu2_c[7:0] : uv_sum_w[15:8];
		uv3_c_r       <= {uv_cb[14:0], 1'b0};
		ab3_s_r[7:0]  <= ab_sum_w[7:0];
		ab3_s_r[15:8] <= wb2_a[8] ? wa2_c[7:0] : ab_sum_w[15:8];
		ab3_c_r       <= {ab_cb[14:0], 1'b0};
		wv3_bit16_r   <= wv2_a[8] && wu2_c[8];
		wb3_bit16_r   <= wb2_a[8] && wa2_c[8];
	end
	wire [15:0] uv3_sum3 = uv3_s_r;
	wire [15:0] uv3_cry3 = uv3_c_r;
	wire [15:0] ab3_sum3 = ab3_s_r;
	wire [15:0] ab3_cry3 = ab3_c_r;

	wire [3:0] wuv4_k0, wuv4_k1_0, wuv4_k1_1, wuv4_k2_0, wuv4_k2_1, wuv4_k3_0, wuv4_k3_1;
	wire [3:0] wab4_k0, wab4_k1_0, wab4_k1_1, wab4_k2_0, wab4_k2_1, wab4_k3_0, wab4_k3_1;
	wire wuv4_c4, wuv4_c8_0, wuv4_c8_1, wuv4_c12_0, wuv4_c12_1, wuv4_c16_0, wuv4_c16_1;
	wire wab4_c4, wab4_c8_0, wab4_c8_1, wab4_c12_0, wab4_c12_1, wab4_c16_0, wab4_c16_1;
	am_add #(.W(4)) u_wuv_k0  (.a(uv3_sum3[3:0]),   .b(uv3_cry3[3:0]),   .ci(1'b0), .s(wuv4_k0),   .co(wuv4_c4));
	am_add #(.W(4)) u_wuv_k10 (.a(uv3_sum3[7:4]),   .b(uv3_cry3[7:4]),   .ci(1'b0), .s(wuv4_k1_0), .co(wuv4_c8_0));
	am_add #(.W(4)) u_wuv_k11 (.a(uv3_sum3[7:4]),   .b(uv3_cry3[7:4]),   .ci(1'b1), .s(wuv4_k1_1), .co(wuv4_c8_1));
	am_add #(.W(4)) u_wuv_k20 (.a(uv3_sum3[11:8]),  .b(uv3_cry3[11:8]),  .ci(1'b0), .s(wuv4_k2_0), .co(wuv4_c12_0));
	am_add #(.W(4)) u_wuv_k21 (.a(uv3_sum3[11:8]),  .b(uv3_cry3[11:8]),  .ci(1'b1), .s(wuv4_k2_1), .co(wuv4_c12_1));
	am_add #(.W(4)) u_wuv_k30 (.a(uv3_sum3[15:12]), .b(uv3_cry3[15:12]), .ci(1'b0), .s(wuv4_k3_0), .co(wuv4_c16_0));
	am_add #(.W(4)) u_wuv_k31 (.a(uv3_sum3[15:12]), .b(uv3_cry3[15:12]), .ci(1'b1), .s(wuv4_k3_1), .co(wuv4_c16_1));

	am_add #(.W(4)) u_wab_k0  (.a(ab3_sum3[3:0]),   .b(ab3_cry3[3:0]),   .ci(1'b0), .s(wab4_k0),   .co(wab4_c4));
	am_add #(.W(4)) u_wab_k10 (.a(ab3_sum3[7:4]),   .b(ab3_cry3[7:4]),   .ci(1'b0), .s(wab4_k1_0), .co(wab4_c8_0));
	am_add #(.W(4)) u_wab_k11 (.a(ab3_sum3[7:4]),   .b(ab3_cry3[7:4]),   .ci(1'b1), .s(wab4_k1_1), .co(wab4_c8_1));
	am_add #(.W(4)) u_wab_k20 (.a(ab3_sum3[11:8]),  .b(ab3_cry3[11:8]),  .ci(1'b0), .s(wab4_k2_0), .co(wab4_c12_0));
	am_add #(.W(4)) u_wab_k21 (.a(ab3_sum3[11:8]),  .b(ab3_cry3[11:8]),  .ci(1'b1), .s(wab4_k2_1), .co(wab4_c12_1));
	am_add #(.W(4)) u_wab_k30 (.a(ab3_sum3[15:12]), .b(ab3_cry3[15:12]), .ci(1'b0), .s(wab4_k3_0), .co(wab4_c16_0));
	am_add #(.W(4)) u_wab_k31 (.a(ab3_sum3[15:12]), .b(ab3_cry3[15:12]), .ci(1'b1), .s(wab4_k3_1), .co(wab4_c16_1));

	/* 2-mux carry-select: c8 selects pre-selected k3_c12_0/1 (at most 2 muxes after 4b adders) */
	wire wuv4_c8 = wuv4_c4 ? wuv4_c8_1 : wuv4_c8_0;
	wire [3:0] wuv4_k3_c12_0 = wuv4_c12_0 ? wuv4_k3_1 : wuv4_k3_0;
	wire [3:0] wuv4_k3_c12_1 = wuv4_c12_1 ? wuv4_k3_1 : wuv4_k3_0;
	wire [15:0] wuv4_16 = {
		wuv4_c8 ? wuv4_k3_c12_1 : wuv4_k3_c12_0,
		wuv4_c8 ? wuv4_k2_1     : wuv4_k2_0,
		wuv4_c4 ? wuv4_k1_1     : wuv4_k1_0,
		wuv4_k0
	};

	wire wab4_c8 = wab4_c4 ? wab4_c8_1 : wab4_c8_0;
	wire [3:0] wab4_k3_c12_0 = wab4_c12_0 ? wab4_k3_1 : wab4_k3_0;
	wire [3:0] wab4_k3_c12_1 = wab4_c12_1 ? wab4_k3_1 : wab4_k3_0;
	wire [15:0] wab4_16 = {
		wab4_c8 ? wab4_k3_c12_1 : wab4_k3_c12_0,
		wab4_c8 ? wab4_k2_1     : wab4_k2_0,
		wab4_c4 ? wab4_k1_1     : wab4_k1_0,
		wab4_k0
	};

	wire [17:0] wuv4_w = {1'b0, wv3_bit16_r, wuv4_16};
	wire [17:0] wab4_w = {1'b0, wb3_bit16_r, wab4_16};
	wire wuv4_nc = &{1'b0, wuv4_c16_0, wuv4_c16_1, u_wl_u3x_nc, u_wl_a3x_nc, ru3_c10_0, ru3_c10_1, ra3_c10_0, ra3_c10_1};
	wire wab4_nc = &{1'b0, wab4_c16_0, wab4_c16_1};

	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
	reg [17:0] wuv4_r [0:2], wab4_lo [0:1], wab4_mid [0:1], wab4_hi [0:1];
	always @(posedge clk) begin
		wuv4_r[0] <= wuv4_w; wuv4_r[1] <= wuv4_w; wuv4_r[2] <= wuv4_w;
		wab4_lo[0]  <= wab4_w; wab4_lo[1]  <= wab4_w;
		wab4_mid[0] <= wab4_w; wab4_mid[1] <= wab4_w;
		wab4_hi[0]  <= wab4_w; wab4_hi[1]  <= wab4_w;
	end

	/* P4->P5->P6->P7 (n6_q): 18x18 unsigned product truncated to [32:0] (exact 33 bits) */
	wire [32:0] n_pp [0:17];
	generate
	for (gw_i = 0; gw_i < 18; gw_i = gw_i + 1) begin : g_npp
		wire [17:0] ra = (gw_i < 6) ? wuv4_r[0] : (gw_i < 12) ? wuv4_r[1] : wuv4_r[2];
		wire wb_lo  = (gw_i < 9) ? wab4_lo[0][gw_i]  : wab4_lo[1][gw_i];
		wire wb_mid = (gw_i < 9) ? wab4_mid[0][gw_i] : wab4_mid[1][gw_i];
		wire wb_hi  = (gw_i < 9) ? wab4_hi[0][gw_i]  : wab4_hi[1][gw_i];
		wire [35:0] sh_n = {{(18 - gw_i){1'b0}}, ra, {gw_i{1'b0}}};
		assign n_pp[gw_i] = {
			wb_hi  ? sh_n[32:22] : 11'd0,
			wb_mid ? sh_n[21:11] : 11'd0,
			wb_lo  ? sh_n[10:0]  : 11'd0
		};
	end
	endgenerate
	/* P4->P5: 18 rows -> 6x (3:2) -> 3x (4:2) = 6 rows (<= 11 cmos3) */
	wire [32:0] ns1a_s [0:5], ns1a_c [0:5];
	generate
	for (gw_i = 0; gw_i < 6; gw_i = gw_i + 1) begin : g_ns1_32
		wire [32:0] a = n_pp[gw_i*3 + 0], b = n_pp[gw_i*3 + 1], c = n_pp[gw_i*3 + 2];
		wire [32:0] cw = (a & b) | (a & c) | (b & c);
		assign ns1a_s[gw_i] = a ^ b ^ c;
		assign ns1a_c[gw_i] = {cw[31:0], 1'b0};
	end
	endgenerate
	wire [32:0] ns1_in [0:11];
	assign ns1_in[0]  = ns1a_s[0]; assign ns1_in[1]  = ns1a_c[0];
	assign ns1_in[2]  = ns1a_s[1]; assign ns1_in[3]  = ns1a_c[1];
	assign ns1_in[4]  = ns1a_s[2]; assign ns1_in[5]  = ns1a_c[2];
	assign ns1_in[6]  = ns1a_s[3]; assign ns1_in[7]  = ns1a_c[3];
	assign ns1_in[8]  = ns1a_s[4]; assign ns1_in[9]  = ns1a_c[4];
	assign ns1_in[10] = ns1a_s[5]; assign ns1_in[11] = ns1a_c[5];
	wire [32:0] ns1_s [0:2], ns1_c [0:2];
	generate
	for (gw_i = 0; gw_i < 3; gw_i = gw_i + 1) begin : g_ns1_42
		wire [32:0] p0 = ns1_in[gw_i*4 + 0], p1 = ns1_in[gw_i*4 + 1], p2 = ns1_in[gw_i*4 + 2], p3 = ns1_in[gw_i*4 + 3];
		wire [32:0] x01 = p0 ^ p1, x23 = p2 ^ p3, sm = x01 ^ x23;
		wire [32:0] co0 = (p0 & p1) | (x01 & p2);
		wire [32:0] ci0 = {co0[31:0], 1'b0};
		wire [32:0] co1 = (sm & ci0) | (~sm & p3);
		assign ns1_s[gw_i] = sm ^ ci0;
		assign ns1_c[gw_i] = {co1[31:0], 1'b0};
	end
	endgenerate
	(* extract_reset = "no" *) reg [32:0] n5_r [0:5];
	always @(posedge clk) begin
		n5_r[0] <= ns1_s[0]; n5_r[1] <= ns1_c[0];
		n5_r[2] <= ns1_s[1]; n5_r[3] <= ns1_c[1];
		n5_r[4] <= ns1_s[2]; n5_r[5] <= ns1_c[2];
	end
	/* P5->P6: 6 rows -> 4 rows (4:2) -> 2 rows (4:2) */
	wire [32:0] n5_x01 = n5_r[0] ^ n5_r[1], n5_x23 = n5_r[2] ^ n5_r[3], n5_sm0 = n5_x01 ^ n5_x23;
	wire [32:0] n5_co0 = (n5_r[0] & n5_r[1]) | (n5_x01 & n5_r[2]), n5_ci0 = {n5_co0[31:0], 1'b0};
	wire [32:0] n5_co1 = (n5_sm0 & n5_ci0) | (~n5_sm0 & n5_r[3]);
	wire [32:0] q4_0 = n5_sm0 ^ n5_ci0, q4_1 = {n5_co1[31:0], 1'b0};
	wire [32:0] q4_2 = n5_r[4], q4_3 = n5_r[5];
	wire [32:0] q4_x01 = q4_0 ^ q4_1, q4_x23 = q4_2 ^ q4_3, q4_sm = q4_x01 ^ q4_x23;
	wire [32:0] q4_co0 = (q4_0 & q4_1) | (q4_x01 & q4_2), q4_ci0 = {q4_co0[31:0], 1'b0};
	wire [32:0] q4_co1 = (q4_sm & q4_ci0) | (~q4_sm & q4_3);
	(* extract_reset = "no" *) reg [32:0] n6_s_r, n6_c_r;
	always @(posedge clk) begin
		n6_s_r <= q4_sm ^ q4_ci0;
		n6_c_r <= {q4_co1[31:0], 1'b0};
	end
	wire [32:0] n6_sum;
	wire u_nadd_nc;
	am_add #(.W(33)) u_nadd (.a(n6_s_r), .b(n6_c_r), .ci(1'b0), .s(n6_sum), .co(u_nadd_nc));

	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [32:0] n6_q_a, n6_q_b, n6_q_c, n6_q_d, n6_q_e;
	always @(posedge clk) begin
		n6_q_a <= n6_sum;
		n6_q_b <= n6_sum;
		n6_q_c <= n6_sum;
		n6_q_d <= n6_sum;
		n6_q_e <= n6_sum;
	end

	function [3:0] w_enc6;
		input [5:0] bits;
		begin
			w_enc6[3] = |bits;
			w_enc6[2] = !bits[5] && !bits[4] && !bits[3] && !bits[2];
			w_enc6[1] = !bits[5] && !bits[4] && (bits[3] || bits[2]);
			w_enc6[0] = !bits[5] && (bits[4] || (!bits[3] && bits[2]) || (!bits[3] && !bits[1]));
		end
	endfunction
	function [5:0] w_add6;
		input [2:0] v;
		input [5:0] base;
		begin
			case (base)
			6'd6: begin
				case (v)
				3'd0: w_add6 = 6'd6; 3'd1: w_add6 = 6'd7; 3'd2: w_add6 = 6'd8;
				3'd3: w_add6 = 6'd9; 3'd4: w_add6 = 6'd10; default: w_add6 = 6'd11;
				endcase
			end
			6'd12: begin
				case (v)
				3'd0: w_add6 = 6'd12; 3'd1: w_add6 = 6'd13; 3'd2: w_add6 = 6'd14;
				3'd3: w_add6 = 6'd15; 3'd4: w_add6 = 6'd16; default: w_add6 = 6'd17;
				endcase
			end
			6'd18: begin
				case (v)
				3'd0: w_add6 = 6'd18; 3'd1: w_add6 = 6'd19; 3'd2: w_add6 = 6'd20;
				3'd3: w_add6 = 6'd21; 3'd4: w_add6 = 6'd22; default: w_add6 = 6'd23;
				endcase
			end
			6'd24: begin
				case (v)
				3'd0: w_add6 = 6'd24; 3'd1: w_add6 = 6'd25; 3'd2: w_add6 = 6'd26;
				3'd3: w_add6 = 6'd27; 3'd4: w_add6 = 6'd28; default: w_add6 = 6'd29;
				endcase
			end
			default: begin
				case (v)
				3'd0: w_add6 = 6'd30; 3'd1: w_add6 = 6'd31; default: w_add6 = 6'd32;
				endcase
			end
			endcase
		end
	endfunction
	function [5:0] calc_lz_w6;
		input [32:0] nv;
		reg [3:0] g5, g4, g3, g2, g1, g0;
		reg nz54, nz32;
		reg [5:0] p54, p32, p10, p5432;
		begin
			g5 = w_enc6(nv[32:27]); g4 = w_enc6(nv[26:21]); g3 = w_enc6(nv[20:15]);
			g2 = w_enc6(nv[14:9]);  g1 = w_enc6(nv[8:3]);   g0 = w_enc6({nv[2:0], 3'b000});
			nz54 = g5[3] || g4[3];
			nz32 = g3[3] || g2[3];
			p54 = g5[3] ? {3'd0, g5[2:0]}      : w_add6(g4[2:0], 6'd6);
			p32 = g3[3] ? w_add6(g3[2:0], 6'd12) : w_add6(g2[2:0], 6'd18);
			p10 = g1[3] ? w_add6(g1[2:0], 6'd24) : g0[3] ? w_add6(g0[2:0], 6'd30) : 6'd0;
			p5432 = nz54 ? p54 : p32;
			calc_lz_w6 = (nz54 || nz32) ? p5432 : p10;
		end
	endfunction
	wire [5:0] lz_w6_a = calc_lz_w6(n6_q_a);
	wire [5:0] lz_w6_b = calc_lz_w6(n6_q_b);
	wire [5:0] lz_w6_c = calc_lz_w6(n6_q_c);
	wire [5:0] lz_w6_d = calc_lz_w6(n6_q_d);
	wire [5:0] lz_w6_e = calc_lz_w6(n6_q_e);

	(* extract_reset = "no", max_fanout = 16 *) reg [32:0] n7;
	(* extract_reset = "no", max_fanout = 16 *) reg [5:0] lz7;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
	reg [1:0] lz7_hi [0:19];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
	reg [3:0] lz7_lo [0:24];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
	reg [2:0] lz7_lo_hi [0:24];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
	reg [5:0] lz7_st [0:2];
	always @(posedge clk) begin
		n7 <= n6_q_a;
		lz7 <= lz_w6_a;
		for (i = 0; i < 20; i = i + 1)
			lz7_hi[i] <= (i < 10) ? lz_w6_a[5:4] : lz_w6_b[5:4];
		for (i = 0; i < 25; i = i + 1) begin
			lz7_lo[i]    <= (i < 13) ? lz_w6_b[3:0] : lz_w6_c[3:0];
			lz7_lo_hi[i] <= (i < 13) ? lz_w6_d[2:0] : lz_w6_e[2:0];
		end
		for (i = 0; i < 3; i = i + 1)
			lz7_st[i] <= lz_w6_a;
	end

	/* 2-stage sliced left shift of {n7, 24'd0} (bits [56:32]) & direct sticky bit for [31:0] */
	wire [56:0] n7_ext = {n7, 24'd0};
	wire [88:0] n7_pad = {n7_ext, 32'd0};
	wire [24:0] y7_hi;
	genvar gy, gyb;
	generate
	for (gy = 0; gy < 5; gy = gy + 1) begin : g_w2f_sl
		localparam integer YBASE = 32 + gy * 5;
		wire [19:0] yc_win;
		for (gyb = 0; gyb < 20; gyb = gyb + 1) begin : g_yc
			localparam integer YBIT = YBASE - 15 + gyb;
			wire [1:0] yhi = lz7_hi[gy*4 + (gyb / 5)];
			assign yc_win[gyb] =
				(yhi == 2'd0) ? n7_pad[YBIT + 32] :
				(yhi == 2'd1) ? n7_pad[YBIT + 16] :
				                n7_pad[YBIT];
		end
		for (gyb = 0; gyb < 5; gyb = gyb + 1) begin : g_yf
			localparam integer YIDX = gy * 5 + gyb;
			wire [7:0] yf_lo = {
				yc_win[gyb + 8],  yc_win[gyb + 9],  yc_win[gyb + 10], yc_win[gyb + 11],
				yc_win[gyb + 12], yc_win[gyb + 13], yc_win[gyb + 14], yc_win[gyb + 15]
			};
			wire [7:0] yf_hi = {
				yc_win[gyb + 0], yc_win[gyb + 1], yc_win[gyb + 2], yc_win[gyb + 3],
				yc_win[gyb + 4], yc_win[gyb + 5], yc_win[gyb + 6], yc_win[gyb + 7]
			};
			assign y7_hi[YIDX] = lz7_lo[YIDX][3] ? yf_hi[lz7_lo_hi[YIDX]] : yf_lo[lz7_lo[YIDX][2:0]];
		end
	end
	endgenerate
	wire [31:0] y7_st_b;
	generate
	for (gyb = 0; gyb < 32; gyb = gyb + 1) begin : g_y7_st
		localparam [5:0] MAX_LZ_W = 6'd31 - gyb[5:0];
		if (gyb >= 24) begin : g_st_hi
			assign y7_st_b[gyb] = n7[gyb - 24] && (lz7_st[0] <= MAX_LZ_W);
		end else begin : g_st_lo
			assign y7_st_b[gyb] = 1'b0;
		end
	end
	endgenerate
	wire yst7_w = |y7_st_b[31:24];
	wire [7:0] e0_7, e1_7;

	am_sub #(.W(8)) u_e0 (.a(8'd127), .b({2'd0, lz7}), .bi(1'b0), .d(e0_7), .bo(u_e0_nc));
	am_sub #(.W(8)) u_e1 (.a(8'd128), .b({2'd0, lz7}), .bi(1'b0), .d(e1_7), .bo(u_e1_nc));

	(* extract_reset = "no", max_fanout = 16 *) reg [24:0] y8;	/* bits 56:32 */
	(* extract_reset = "no" *) reg yst8;
	(* extract_reset = "no", max_fanout = 16 *) reg [7:0] e0_8, e1_8;
	always @(posedge clk) begin
		y8 <= y7_hi;
		yst8 <= yst7_w;
		e0_8 <= e0_7;
		e1_8 <= e1_7;
	end

	wire [24:0] q8;

	am_add #(.W(25)) u_wq (.a({1'b0, y8[24:1]}), .b(25'd0), .ci(y8[0] && (yst8 || y8[1])),
		.s(q8), .co(u_wq_nc));

	(* extract_reset = "no" *) reg [23:0] q9;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [5:0] q9_24_r;
	(* extract_reset = "no" *) reg [7:0] e0_9, e1_9;
	(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] wf [11:PV];
	always @(posedge clk) begin
		q9 <= q8[23:0];
		q9_24_r <= {6{q8[24]}};
		e0_9 <= e0_8;
		e1_9 <= e1_8;
		wf[11] <= {
			1'b0,
			q9_24_r[5] ? e1_9[7:4]  : e0_9[7:4],
			q9_24_r[4] ? e1_9[3:0]  : e0_9[3:0],
			q9_24_r[3] ? q9[23:18]  : q9[22:17],
			q9_24_r[2] ? q9[17:12]  : q9[16:11],
			q9_24_r[1] ? q9[11:6]   : q9[10:5],
			q9_24_r[0] ? q9[5:1]    : q9[4:0]
		};
		for (m = 12; m <= PV; m = m + 1)
			wf[m] <= wf[m - 1];
	end


	/* The valid bits (registered sess_abort fanout tree: FT == 0, FO <= 12). */
	(* keep = "true", dont_touch = "true" *) reg [4:0] sab_q;
	reg [PV:1] vp;
	(* keep = "true" *) reg busy_q;
	(* keep = "true", dont_touch = "true" *)
	reg [23:0] busy_v_r;
	(* keep = "true", dont_touch = "true" *)
	reg wrv_pre_p0_q, wrv_pre_n0_q, wrv_pre_p1_q, wrv_pre_n1_q;
	assign o_vld_pre = vp[PV-1];
	assign o_wrv_pre = {wrv_pre_n1_q, wrv_pre_p1_q, wrv_pre_n0_q, wrv_pre_p0_q};
	assign o_vld = vp[PV];
	assign o_meta_pre = mv[PV-1];
	assign o_meta = mv[PV];
	assign o_up = upv;
	assign o_wf = wf[PV];
	assign o_busy = busy_q;
	assign o_busy_v = {
		~busy_v_r[15], busy_v_r[14], ~busy_v_r[13], busy_v_r[12],
		~busy_v_r[11], busy_v_r[10], ~busy_v_r[9],  busy_v_r[8],
		~busy_v_r[7],  busy_v_r[6],  ~busy_v_r[5],  busy_v_r[4],
		~busy_v_r[3],  busy_v_r[2],  ~busy_v_r[1],  busy_v_r[0]
	};
	assign o_busy_v2 = {
		~busy_v_r[23], busy_v_r[22], ~busy_v_r[21], busy_v_r[20],
		~busy_v_r[19], busy_v_r[18], ~busy_v_r[17], busy_v_r[16]
	};

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			sab_q <= 5'd0;
			vp <= {PV{1'b0}};
			busy_q <= 1'b0;
			busy_v_r <= 24'hAAAAAA;
			wrv_pre_p0_q <= 1'b0;
			wrv_pre_n0_q <= 1'b1;
			wrv_pre_p1_q <= 1'b0;
			wrv_pre_n1_q <= 1'b1;
		end else begin
			sab_q <= {5{sess_abort}};
			vp[8:1]  <= sab_q[0] ? 8'd0 : {vp[7:1], i_vld};
			vp[PV:9] <= sab_q[1] ? {(PV-8){1'b0}} : vp[PV-1:8];
			busy_q         <= sab_q[2] ? 1'b0   : (i_vld || (|vp[PV-1:1]));
			busy_v_r[11:0] <= sab_q[2] ? 12'hAAA : {6{!(i_vld || (|vp[PV-1:1])), i_vld || (|vp[PV-1:1])}};
			busy_v_r[23:12]<= sab_q[3] ? 12'hAAA : {6{!(i_vld || (|vp[PV-1:1])), i_vld || (|vp[PV-1:1])}};
			wrv_pre_p0_q   <= sab_q[4] ? 1'b0 : (vp[PV-2] && (mv[PV-2][11:10] != 2'd0));
			wrv_pre_n0_q   <= sab_q[4] ? 1'b1 : !(vp[PV-2] && (mv[PV-2][11:10] != 2'd0));
			wrv_pre_p1_q   <= sab_q[4] ? 1'b0 : (vp[PV-2] && (mv[PV-2][11] ^ mv[PV-2][10]));
			wrv_pre_n1_q   <= sab_q[4] ? 1'b1 : !(vp[PV-2] && (mv[PV-2][11] ^ mv[PV-2][10]));
		end
	end

	wire unused_ok = &{1'b0, u_e0_nc, u_e1_nc, u_neg_nc, u_ner_nc, u_rl_nc, u_ru_nc, u_rv_nc, u_rw_nc, u_wq_nc, u_nadd_nc, wuv4_nc, wab4_nc, y7_st_b[23:0], lz7_st[1], lz7_st[2], blk_pe_r[20:0], is_etc_pe_r[15:4], unused_t_aux0_hi, ek_s, astc_kind_pe, rst_n_sub[3], raw1[127:0], es1, et1, astc_sx1, astc_sy1};
endmodule

`default_nettype wire
