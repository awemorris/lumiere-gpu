/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_fword: a lane's four words in atg_tu_filter (P18, combinational):
 * the conversions i_rn, then RGB565's texf alpha 1.0, a depth texel
 * without compare (D, 0, 0, 1.0; D32F the word itself), gather (texels 2,
 * 3, 1, 0: the compare's 1.0 or 0.0, the swizzle's constant, a depth
 * component, the byte's conversion), else the component swizzle; the
 * queries (texsz: the tc_value word; texqlod: the two signed values); 0
 * outside the mask.
 * See spec/gpu/tu/atg_tu_filter.md section 4.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_fword #(
	parameter ONE_TAP = 0	/* one texel per lane (no gather) */
) (
	input wire clk,
	input wire [127:0] i_rn,	/* the four conversions (P19) */
	input wire [127:0] i_lt18,	/* the lane's texels (P18) */
	input wire [31:0] i_vw18,	/* the lane's tc_value word (P18) */
	input wire [3:0] i_ok18,	/* the compares (P18) */
	input wire [49:0] i_ctl18,
	input wire [3:0] i_c13_dup,
	input wire i_mk18,
	output wire [127:0] o_res
);
	/* The component that swizzle code 3-6 (R, G, B, A) takes, by its bits 1:0. */
	function [1:0] zsrc;
		input [1:0] s;
		case (s)
		2'd3: zsrc = 2'd0;
		2'd0: zsrc = 2'd1;
		2'd1: zsrc = 2'd2;
		default: zsrc = 2'd3;
		endcase
	endfunction

	/* The texel of word g of a gather: 2, 3, 1, 0. */
	function [1:0] gtx;
		input [1:0] g;
		gtx = g == 2'd0 ? 2'd2 : g == 2'd1 ? 2'd3 : g == 2'd2 ? 2'd1 : 2'd0;
	endfunction

	/* P17 -> P18 pre-stage (from dl[18]): swizzle + gather decode, registered to P18_mid */
	wire d_nocomp18    = i_ctl18[8] && !i_ctl18[9];
	wire d32_sel18     = i_ctl18[1];
	wire rgb565_texf18 = i_ctl18[19] && i_ctl18[3];

	wire [3:0] base_use_rn;
	assign base_use_rn[0] = !(d_nocomp18 && d32_sel18);
	assign base_use_rn[1] = !d_nocomp18;
	assign base_use_rn[2] = !d_nocomp18;
	assign base_use_rn[3] = !(d_nocomp18 || rgb565_texf18);

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg        fin_zero_b_r19 [0:3][0:2];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [3:0]  s_mode_0_r19;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [1:0]  q_mode_u_r19, s_mode_u_r19, mk_u_r19;
	(* extract_reset = "no" *) reg [31:0] vw_r19;

	wire fin_zero_common = !i_mk18 || (i_ctl18[2] && i_ctl18[16]);
	wire fin_zero_other  = !i_mk18 || i_ctl18[2];
	integer kc19, kb19;
	always @(posedge clk) begin
		for (kc19 = 0; kc19 < 4; kc19 = kc19 + 1) begin
			for (kb19 = 0; kb19 < 3; kb19 = kb19 + 1)
				fin_zero_b_r19[kc19][kb19] <= (kc19 == 0) ? fin_zero_common : fin_zero_other;
		end
		s_mode_0_r19 <= {4{(i_ctl18[2] && !i_ctl18[16])}};
		q_mode_u_r19 <= {2{i_ctl18[2] &&  i_ctl18[16]}};
		s_mode_u_r19 <= {2{i_ctl18[2] && !i_ctl18[16]}};
		mk_u_r19     <= {2{i_mk18}};
		vw_r19 <= i_vw18;
	end

	/* Gather control/texel pipeline registers (omitted when ONE_TAP != 0) */
	wire [2:0]  gsw_u_w [0:3];
	wire [1:0]  gsrc_u_w [0:3];
	wire [2:0]  gsw_b_w [0:3][0:1];
	wire [1:0]  gsrc_b_w [0:3][0:1];
	wire        c13_b_w [0:3][0:7];
	wire        c9_b_w [0:3][0:2];
	wire [1:0]  c13_u_w, c9_u_w;
	wire        c8_w, c1_w;
	wire [3:0]  ok_w;
	wire [31:0] gw_m_w [0:3];
	generate
	if (ONE_TAP == 0) begin : g_gather_regs
		integer kc19_g, kb19_g;
		wire [2:0] gsw_m18 = (i_ctl18[15:14] == 2'd0) ? i_ctl18[38:36] :
		                     (i_ctl18[15:14] == 2'd1) ? i_ctl18[41:39] :
		                     (i_ctl18[15:14] == 2'd2) ? i_ctl18[44:42] : i_ctl18[47:45];
		wire [1:0] gsrc_m18 = (gsw_m18 >= 3'd3 && gsw_m18 <= 3'd6) ? zsrc(gsw_m18[1:0]) : i_ctl18[15:14];
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* extract_reset = "no" *)
`endif
		reg [2:0]  gsw_b_r19 [0:3][0:1];
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* extract_reset = "no" *)
`endif
		reg [1:0]  gsrc_b_r19 [0:3][0:1];
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* extract_reset = "no" *)
`endif
		reg [2:0]  gsw_u_r19 [0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* extract_reset = "no" *)
`endif
		reg [1:0]  gsrc_u_r19 [0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* extract_reset = "no" *)
`endif
		reg        c13_b_r19 [0:3][0:7];
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* extract_reset = "no" *)
`endif
		reg        c9_b_r19 [0:3][0:2];
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* extract_reset = "no" *)
`endif
		reg [1:0]  c13_u_r19, c9_u_r19;
		(* extract_reset = "no" *) reg c8_r19, c1_r19;
		(* extract_reset = "no" *) reg [3:0] ok_r19;
		(* extract_reset = "no" *) reg [31:0] gw_m_r19 [0:3];

		always @(posedge clk) begin
			for (kc19_g = 0; kc19_g < 4; kc19_g = kc19_g + 1) begin
				gsw_u_r19[kc19_g]  <= gsw_m18;
				gsrc_u_r19[kc19_g] <= gsrc_m18;
				gw_m_r19[kc19_g]   <= i_lt18[gtx(kc19_g[1:0])*32 +: 32];
				for (kb19_g = 0; kb19_g < 2; kb19_g = kb19_g + 1) begin
					gsw_b_r19[kc19_g][kb19_g]  <= gsw_m18;
					gsrc_b_r19[kc19_g][kb19_g] <= gsrc_m18;
				end
				for (kb19_g = 0; kb19_g < 8; kb19_g = kb19_g + 1)
					c13_b_r19[kc19_g][kb19_g] <= i_c13_dup[kc19_g];
				for (kb19_g = 0; kb19_g < 3; kb19_g = kb19_g + 1)
					c9_b_r19[kc19_g][kb19_g] <= i_ctl18[9];
			end
			c13_u_r19 <= {2{i_ctl18[13]}};
			c9_u_r19  <= {2{i_ctl18[9]}};
			c8_r19    <= i_ctl18[8];
			c1_r19    <= i_ctl18[1];
			ok_r19    <= i_ok18;
		end

		assign c13_u_w = c13_u_r19;
		assign c9_u_w  = c9_u_r19;
		assign c8_w    = c8_r19;
		assign c1_w    = c1_r19;
		assign ok_w    = ok_r19;
		genvar ggc, ggb;
		for (ggc = 0; ggc < 4; ggc = ggc + 1) begin : g_go
			assign gsw_u_w[ggc]  = gsw_u_r19[ggc];
			assign gsrc_u_w[ggc] = gsrc_u_r19[ggc];
			assign gw_m_w[ggc]   = gw_m_r19[ggc];
			for (ggb = 0; ggb < 2; ggb = ggb + 1) begin : g_g2
				assign gsw_b_w[ggc][ggb]  = gsw_b_r19[ggc][ggb];
				assign gsrc_b_w[ggc][ggb] = gsrc_b_r19[ggc][ggb];
			end
			for (ggb = 0; ggb < 8; ggb = ggb + 1) begin : g_g8
				assign c13_b_w[ggc][ggb] = c13_b_r19[ggc][ggb];
			end
			for (ggb = 0; ggb < 3; ggb = ggb + 1) begin : g_g3
				assign c9_b_w[ggc][ggb] = c9_b_r19[ggc][ggb];
			end
		end
	end else begin : g_no_gather_regs
		assign c13_u_w = 2'd0;
		assign c9_u_w  = 2'd0;
		assign c8_w    = 1'b0;
		assign c1_w    = 1'b0;
		assign ok_w    = 4'd0;
		genvar ggc, ggb;
		for (ggc = 0; ggc < 4; ggc = ggc + 1) begin : g_go
			assign gsw_u_w[ggc]  = 3'd0;
			assign gsrc_u_w[ggc] = 2'd0;
			assign gw_m_w[ggc]   = 32'd0;
			for (ggb = 0; ggb < 2; ggb = ggb + 1) begin : g_g2
				assign gsw_b_w[ggc][ggb]  = 3'd0;
				assign gsrc_b_w[ggc][ggb] = 2'd0;
			end
			for (ggb = 0; ggb < 8; ggb = ggb + 1) begin : g_g8
				assign c13_b_w[ggc][ggb] = 1'b0;
			end
			for (ggb = 0; ggb < 3; ggb = ggb + 1) begin : g_g3
				assign c9_b_w[ggc][ggb] = 1'b0;
			end
		end
	end
	endgenerate

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [2:0] sc_u_r19 [0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [2:0] sc_b_r19 [0:3][0:7];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [3:0] base_use_rn_r19 [0:3];
	(* extract_reset = "no" *) reg [31:0] swz_lt18_r19;
	always @(posedge clk) begin
		swz_lt18_r19 <= i_lt18[31:0];
	end

`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg        use_rn_b_q [0:3][0:3];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0]  sel_rn_b_q [0:3][0:3];
	(* extract_reset = "no" *) reg [7:0]  alt_val_b_q [0:3][0:3];
	(* extract_reset = "no" *) reg        msb_ovr_q   [0:1];
	(* extract_reset = "no" *) reg        msb_val_q   [0:1];

	genvar gc, gb;
	generate
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_ch
		localparam [1:0] CH = gc;
		wire [2:0] sc = i_ctl18[36 + 3*gc +: 3];
		integer kn_i;

		always @(posedge clk) begin
			sc_u_r19[gc]        <= sc;
			for (kn_i = 0; kn_i < 8; kn_i = kn_i + 1)
				sc_b_r19[gc][kn_i] <= sc;
			base_use_rn_r19[gc] <= base_use_rn;
		end

		/* P18_mid -> P19 (<= 11 cmos3, fanout <= 16 via per-channel/byte FF replication) */
		wire [1:0] swz_src_u = (sc_u_r19[gc] >= 3'd3 && sc_u_r19[gc] <= 3'd6) ? zsrc(sc_u_r19[gc][1:0]) : CH;
		wire swz_use_rn_w = (sc_u_r19[gc] != 3'd1) && (sc_u_r19[gc] != 3'd2) && base_use_rn_r19[gc][swz_src_u];
		wire mid_use_rn;
		wire [1:0] mid_sel;
		if (ONE_TAP == 0) begin : g_mid_gather
			wire c13_use_rn = !c9_u_w[gc >> 1] && (gsw_u_w[gc] != 3'd1) && (gsw_u_w[gc] != 3'd2) && (!c8_w || (gsrc_u_w[gc] == 2'd0 && !c1_w));
			assign mid_use_rn = c13_u_w[gc >> 1] ? c13_use_rn : swz_use_rn_w;
			assign mid_sel    = c13_u_w[gc >> 1] ? CH : swz_src_u;
		end else begin : g_mid_one
			assign mid_use_rn = swz_use_rn_w;
			assign mid_sel    = swz_src_u;
		end
		wire fin_use_rn = mk_u_r19[gc >> 1] && (q_mode_u_r19[gc >> 1] ? (gc < 2) : (!s_mode_u_r19[gc >> 1] && mid_use_rn));
		wire [1:0] fin_sel = q_mode_u_r19[gc >> 1] ? CH : mid_sel;

		for (gb = 0; gb < 4; gb = gb + 1) begin : g_byte
			localparam integer GB3 = (gb < 2) ? 0 : (gb == 2) ? 1 : 2;
			wire       fz_b   = fin_zero_b_r19[gc][GB3];
			wire [7:0] fin_alt_b;
			genvar gn;
			for (gn = 0; gn < 2; gn = gn + 1) begin : g_nib
				localparam integer NI = gb * 2 + gn;
				wire [2:0] sc_n = sc_b_r19[gc][NI];
				wire [1:0] swz_src_n = (sc_n >= 3'd3 && sc_n <= 3'd6) ? zsrc(sc_n[1:0]) : CH;
				wire [3:0] one_n = (gb == 3) ? ((gn == 0) ? 4'hF : 4'h3) : (gb == 2) ? ((gn == 0) ? 4'h0 : 4'h8) : 4'h0;
				wire [3:0] swz_alt_n = (sc_n == 3'd1) ? 4'd0 :
				                       (sc_n == 3'd2) ? one_n :
				                       (swz_src_n == 2'd0) ? swz_lt18_r19[gb*8 + gn*4 +: 4] :
				                       (swz_src_n == 2'd3) ? one_n : 4'd0;
				wire [3:0] mid_alt_n;
				if (ONE_TAP == 0) begin : g_nib_gather
					wire [2:0] gsw_b  = gsw_b_w[gc][gb >> 1];
					wire [1:0] gsrc_b = gsrc_b_w[gc][gb >> 1];
					wire       c9_b   = c9_b_w[gc][GB3];
					wire       c13_b  = c13_b_w[gc][NI];
					wire [3:0] c13_alt_n = (gb < 2) ? (
						c9_b ? 4'd0 :
						(gsw_b == 3'd1) ? 4'd0 :
						(gsw_b == 3'd2) ? 4'd0 :
						(gsrc_b == 2'd0) ? gw_m_w[gc][gb*8 + gn*4 +: 4] : 4'd0
					) : (
						c9_b ? (ok_w[gtx(CH)] ? one_n : 4'd0) :
						(gsw_b == 3'd1) ? 4'd0 :
						(gsw_b == 3'd2) ? one_n :
						(gsrc_b == 2'd0) ? gw_m_w[gc][gb*8 + gn*4 +: 4] :
						(gsrc_b == 2'd3) ? one_n : 4'd0
					);
					assign mid_alt_n = c13_b ? c13_alt_n : swz_alt_n;
				end else begin : g_nib_one
					assign mid_alt_n = swz_alt_n;
				end
				assign fin_alt_b[gn*4 +: 4] = fz_b ? 4'd0 :
				                              ((gc == 0 && s_mode_0_r19[gb]) ? vw_r19[gb*8 + gn*4 +: 4] : mid_alt_n);
			end

			always @(posedge clk) begin
				use_rn_b_q[gc][gb]  <= fin_use_rn;
				sel_rn_b_q[gc][gb]  <= fin_sel;
				alt_val_b_q[gc][gb] <= fin_alt_b;
			end

			wire [7:0] rn_b_w = (sel_rn_b_q[gc][gb] == 2'd0) ? i_rn[gb*8 +: 8]      :
			                    (sel_rn_b_q[gc][gb] == 2'd1) ? i_rn[32 + gb*8 +: 8] :
			                    (sel_rn_b_q[gc][gb] == 2'd2) ? i_rn[64 + gb*8 +: 8] : i_rn[96 + gb*8 +: 8];

			if (gb < 3) begin : g_b02
				assign o_res[gc*32 + gb*8 +: 8] = use_rn_b_q[gc][gb] ? rn_b_w : alt_val_b_q[gc][gb];
			end else begin : g_b3
				assign o_res[gc*32 + 24 +: 7] = use_rn_b_q[gc][3] ? rn_b_w[6:0] : alt_val_b_q[gc][3][6:0];
				if (gc < 2) begin : g_msb31
					assign o_res[gc*32 + 31] = msb_ovr_q[gc] ? msb_val_q[gc] :
					                           (use_rn_b_q[gc][3] ? rn_b_w[7] : alt_val_b_q[gc][3][7]);
				end else begin : g_nomsb31
					assign o_res[gc*32 + 31] = use_rn_b_q[gc][3] ? rn_b_w[7] : alt_val_b_q[gc][3][7];
				end
			end
		end

		if (gc < 2) begin : g_q_msb
			always @(posedge clk) begin
				msb_ovr_q[gc] <= mk_u_r19[gc] && q_mode_u_r19[gc];
				msb_val_q[gc] <= (gc == 0) ? vw_r19[15] : vw_r19[31];
			end
		end
	end
	endgenerate

	wire unused_ok = &{1'b0, i_ctl18[49:48], i_ctl18[35:20], i_ctl18[18:17], i_ctl18[15:10],
		i_ctl18[7:4], i_ctl18[0], i_lt18[127:32], i_ok18, i_c13_dup,
		c13_u_w, c9_u_w, c8_w, c1_w, ok_w, gsw_u_w[0], gsrc_u_w[0], gw_m_w[0],
		gsw_b_w[0][0], gsrc_b_w[0][0], c13_b_w[0][0], c9_b_w[0][0]};
endmodule

`default_nettype wire
