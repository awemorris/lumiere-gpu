/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_wb: ROP write-back: a small write-combining buffer of
 * render-target lines; reads the destination line when its old pixels are
 * needed, sends the pixels through a blend path, writes lines back; drains
 * when idle.
 *
 * High-frequency 5nm ASIC implementation:
 * - Zero CARRY4s in streaming hit detection, slot offsets, and counters.
 * - 1-LUT6 shift-and-compare per bit for streaming tag hit (t0_eq, t1_eq).
 * - 4-LUT-level streaming b_dst gather via 64-bit chunk pre-select (q64_0, q64_1).
 * - 3-stage pipelined byte-enable decode & pixel merge (pre_wr* -> commit_* -> edat).
 * - All fanouts <= 16 via replicated flip-flops and LUT1 buffer trees.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

`ifndef CFG_ROP_MRT_COUNT
`define CFG_ROP_MRT_COUNT 8
`endif

(* keep_hierarchy = "yes" *)
module atg_rop_wb #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter MRT_COUNT = 8,
	parameter ENABLE_MSAA = 1,
	parameter ENABLE_FBLEND = 1,
	parameter ENABLE_PACK = 1
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	/* From atg_rop_ds */
	input wire d_valid,
	output wire d_ready,
	output wire d_skid_ready,
	output wire [41:0] d_skid_ready_vec,
	input wire [31:0] d_xy,
	input wire [15:0] d_smask,	/* bit 4 l + s: sample s of lane l */
	input wire [511:0] d_color,
	input wire [511:0] d_src1,
	input wire [2:0] d_rt,	/* the beat's attachment (Phase 003: MRT 8) */
	input wire d_nocol,	/* a beat without colour */
	/* atg_rop_blend */
	output wire b_valid,
	output wire [511:0] b_src,
	output wire [127:0] b_dst,
	output wire [3:0] b_mask,
	output wire [2:0] b_rt,
	input wire b_rvalid,
	input wire [127:0] b_pix,
	output wire busy,
	/* AMB client port (design §4.1) */
	(* equivalent_register_removal = "no", max_fanout = 16 *) output reg req_valid,
	input wire req_ready,
	output reg req_write,
	output reg [ADDR_W-LINE_SHIFT-1:0] req_line,
	output reg [LINE_BYTES-1:0] req_be,
	output reg [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
`ifdef SYNTH_KINTEX7
	wire rst_sync;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rs (.I0(rst_n), .O(rst_sync));
	wire [15:0] rst_sync_t;
	genvar grs;
	generate
	for (grs = 0; grs < 16; grs = grs + 1) begin : g_rs_t
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rst (.I0(rst_sync), .O(rst_sync_t[grs]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) wire rst_sync = !rst_n;
	wire [15:0] rst_sync_t = {16{rst_sync}};
`endif

	/* Registered input skid buffer to keep module boundary flop-to-flop (Rule 3) */
	wire di_valid, di_nocol;
	wire [31:0] di_xy;
	wire [15:0] di_smask;
	wire [511:0] di_color;
	wire [2:0] di_rt;
	wire di_ready;
	localparam integer D_SKID_W = 32 + 16 + 512 + 3 + 1;
`ifdef SYNTH_KINTEX7
	atg_rop_skid_rep #(.W(D_SKID_W), .R_W(16)) u_d_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(d_valid),
		.in_ready(d_ready),
		.in_data({d_xy, d_smask, d_color, d_rt, d_nocol}),
		.out_valid(di_valid),
		.out_ready_vec({di_ready_rep[148:143], di_ready_rep[57:48]}),
		.out_data({di_xy, di_smask, di_color, di_rt, di_nocol})
	);
`elsif SYNTH_KINTEX_ULTRASCALE
	atg_rop_skid_rep #(.W(D_SKID_W), .R_W(16)) u_d_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(d_valid),
		.in_ready(d_ready),
		.in_data({d_xy, d_smask, d_color, d_rt, d_nocol}),
		.out_valid(di_valid),
		.out_ready_vec({di_ready_rep[148:143], di_ready_rep[57:48]}),
		.out_data({di_xy, di_smask, di_color, di_rt, di_nocol})
	);
`else
	localparam integer D_SKID_W_A = D_SKID_W + 35;
	wire [31:0] di_xy_h;
	wire [2:0]  di_rt_h;
	atg_rop_skid_rep #(.W(D_SKID_W_A), .R_W(16)) u_d_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(d_valid),
		.in_ready(d_ready),
		.in_data({d_xy, d_smask, d_color, d_rt, d_nocol, d_xy, d_rt}),
		.out_valid(di_valid),
		.out_ready_vec(di_ready_rep[158:143]),
		.out_data({di_xy, di_smask, di_color, di_rt, di_nocol, di_xy_h, di_rt_h})
	);
`endif

	/* Stage S1: Decouples u_d_skid / u_d1_skid from CAM hazard, streaming gather, and blend dst */
	wire s1_d_ready_w;
	reg s1_v, s1_nocol, s1_sm_zero;
	reg [31:0] s1_xy;
	reg [15:0] s1_smask;
	reg [511:0] s1_color;
	reg [2:0] s1_rt;
	localparam integer N_DREP = 10;
	localparam integer N_DRDY = 164;
	localparam integer N_IA   = 17;
	(* keep = "true", dont_touch = "true" *) reg [N_DREP-1:0] s1_v_drep, s1_nocol_drep, s1_sm_zero_drep;
	(* keep = "true", dont_touch = "true" *) reg [N_DREP-1:0] is_idle_drep, pipe_v0_drep, pipe_hi_empty_drep;
	(* keep = "true", dont_touch = "true" *) reg [N_DREP-1:0] line_stream_ok_drep, s1_sh0_drep, s1_sh1_drep;
	(* keep = "true", dont_touch = "true" *) reg [N_IA-1:0]   is_idle_drep_a;
	(* keep = "true", dont_touch = "true" *) reg [N_DREP-1:0] s1_sh_drep;
	(* keep = "true", dont_touch = "true" *) reg [3:0]        s1_v_eid;
	(* keep = "true", dont_touch = "true" *) reg [31:0]       s1_xy_t, s1_xy_h;
	(* keep = "true", dont_touch = "true" *) reg [2:0]        s1_rt_t, s1_rt_h;
	(* keep = "true", dont_touch = "true" *) reg [2:0] rt_blend, s1_rt_blend, rt_wpix_b, rt_wpix_s;
	(* keep = "true", dont_touch = "true" *) reg is_idle_rt;
	(* keep = "true", dont_touch = "true" *) reg di_valid_b, di_skid_b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			di_valid_b <= 1'b0;
			di_skid_b  <= 1'b0;
		end else if (di_skid_b) begin
			if (di_ready_rep[159]) begin
				di_valid_b <= 1'b1;
				di_skid_b  <= 1'b0;
			end
		end else if (di_ready_rep[159] || !di_valid_b) begin
			di_valid_b <= d_valid;
		end else if (d_valid && d_ready) begin
			di_skid_b <= 1'b1;
		end
	end
	wire haz_clear_w;
	wire [11:0] haz_clear_rep;
	wire [11:0] haz_cam_full_rep, haz_hv_clear_rep, haz_v16_rep, haz_vrel_or0_rep, haz_vrel_or1_rep;
	wire [11:0] haz_arel_or0_rep, haz_arel_or1_rep, haz_vhit_a_rep;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire [N_DREP-1:0] sgs_nf_vec, no_bypass_vec, sgs_nf_vec_b, no_bypass_vec_b;
	(* keep = "true", dont_touch = "true" *) wire [N_DREP-1:0] haz_vhit_a_b, haz_vrel_or0_b, haz_arel_or0_b, haz_v16_b;
	(* keep = "true", dont_touch = "true" *) wire [N_DRDY-1:0] di_ready_rep;
	genvar gdr;
	generate
	for (gdr = 0; gdr < N_DREP; gdr = gdr + 1) begin : g_di_rdy_pre
		localparam integer H_IDX = (gdr < 5) ? gdr : (gdr + 2);
		(* keep = "true" *) wire sgs_nf_w = is_idle_drep[gdr] && line_stream_ok_drep[gdr] && s1_sh0_drep[gdr] && s1_sh1_drep[gdr] && !haz_cam_full_rep[H_IDX];
		(* keep = "true" *) wire no_bypass_w = s1_v_drep[gdr] && !(is_idle_drep[gdr] && (s1_nocol_drep[gdr] || s1_sm_zero_drep[gdr] || (!pipe_v0_drep[gdr] && pipe_hi_empty_drep[gdr])));
		assign sgs_nf_vec[gdr] = sgs_nf_w;
		assign no_bypass_vec[gdr] = no_bypass_w;
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_snfb (.O(sgs_nf_vec_b[gdr]),     .I0(sgs_nf_vec[gdr]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nbpb (.O(no_bypass_vec_b[gdr]),  .I0(no_bypass_vec[gdr]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_hvab (.O(haz_vhit_a_b[gdr]),     .I0(haz_vhit_a_rep[H_IDX]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_hvrb (.O(haz_vrel_or0_b[gdr]),   .I0(haz_vrel_or0_rep[H_IDX]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_harb (.O(haz_arel_or0_b[gdr]),   .I0(haz_arel_or0_rep[H_IDX]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_hv16b (.O(haz_v16_b[gdr]),       .I0(haz_v16_rep[H_IDX]));
	end
	for (gdr = 0; gdr < N_DRDY; gdr = gdr + 1) begin : g_di_ready_rep
		localparam integer D_IDX = gdr % N_DREP;
		localparam integer H_IDX = (D_IDX < 5) ? D_IDX : (D_IDX + 2);
		(* keep = "true", dont_touch = "true" *) LUT6 #(.INIT(64'hDDD5DD55DDDDDD5D)) u_drdy (
			.I0((gdr < 150) ? no_bypass_vec[D_IDX]    : no_bypass_vec_b[D_IDX]),
			.I1((gdr < 150) ? sgs_nf_vec[D_IDX]       : sgs_nf_vec_b[D_IDX]),
			.I2((gdr < 150) ? haz_vhit_a_rep[H_IDX]   : haz_vhit_a_b[D_IDX]),
			.I3((gdr < 150) ? haz_vrel_or0_rep[H_IDX] : haz_vrel_or0_b[D_IDX]),
			.I4((gdr < 150) ? haz_arel_or0_rep[H_IDX] : haz_arel_or0_b[D_IDX]),
			.I5((gdr < 150) ? haz_v16_rep[H_IDX]      : haz_v16_b[D_IDX]),
			.O(di_ready_rep[gdr])
		);
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) wire [N_DREP-1:0] sgs_nf_vec, no_bypass_vec, sgs_nf_vec_b, no_bypass_vec_b;
	(* keep = "true", dont_touch = "true" *) wire [N_DREP-1:0] haz_vhit_a_b, haz_vrel_or0_b, haz_arel_or0_b, haz_v16_b;
	(* keep = "true", dont_touch = "true" *) wire [N_DRDY-1:0] di_ready_rep;
	genvar gdr;
	generate
	for (gdr = 0; gdr < N_DREP; gdr = gdr + 1) begin : g_di_rdy_pre
		localparam integer H_IDX = (gdr < 5) ? gdr : (gdr + 2);
		(* keep = "true" *) wire sgs_nf_w = is_idle_drep[gdr] && line_stream_ok_drep[gdr] && s1_sh0_drep[gdr] && s1_sh1_drep[gdr] && !haz_cam_full_rep[H_IDX];
		(* keep = "true" *) wire no_bypass_w = s1_v_drep[gdr] && !(is_idle_drep[gdr] && (s1_nocol_drep[gdr] || s1_sm_zero_drep[gdr] || (!pipe_v0_drep[gdr] && pipe_hi_empty_drep[gdr])));
		assign sgs_nf_vec[gdr] = sgs_nf_w;
		assign no_bypass_vec[gdr] = no_bypass_w;
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_snfb (.O(sgs_nf_vec_b[gdr]),     .I0(sgs_nf_vec[gdr]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nbpb (.O(no_bypass_vec_b[gdr]),  .I0(no_bypass_vec[gdr]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_hvab (.O(haz_vhit_a_b[gdr]),     .I0(haz_vhit_a_rep[H_IDX]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_hvrb (.O(haz_vrel_or0_b[gdr]),   .I0(haz_vrel_or0_rep[H_IDX]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_harb (.O(haz_arel_or0_b[gdr]),   .I0(haz_arel_or0_rep[H_IDX]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_hv16b (.O(haz_v16_b[gdr]),       .I0(haz_v16_rep[H_IDX]));
	end
	for (gdr = 0; gdr < N_DRDY; gdr = gdr + 1) begin : g_di_ready_rep
		localparam integer D_IDX = gdr % N_DREP;
		localparam integer H_IDX = (D_IDX < 5) ? D_IDX : (D_IDX + 2);
		(* keep = "true", dont_touch = "true" *) LUT6 #(.INIT(64'hDDD5DD55DDDDDD5D)) u_drdy (
			.I0((gdr < 150) ? no_bypass_vec[D_IDX]    : no_bypass_vec_b[D_IDX]),
			.I1((gdr < 150) ? sgs_nf_vec[D_IDX]       : sgs_nf_vec_b[D_IDX]),
			.I2((gdr < 150) ? haz_vhit_a_rep[H_IDX]   : haz_vhit_a_b[D_IDX]),
			.I3((gdr < 150) ? haz_vrel_or0_rep[H_IDX] : haz_vrel_or0_b[D_IDX]),
			.I4((gdr < 150) ? haz_arel_or0_rep[H_IDX] : haz_arel_or0_b[D_IDX]),
			.I5((gdr < 150) ? haz_v16_rep[H_IDX]      : haz_v16_b[D_IDX]),
			.O(di_ready_rep[gdr])
		);
	end
	endgenerate
`else
	wire [N_DRDY-1:0] di_ready_rep;
	genvar gdr;
	generate
	for (gdr = 0; gdr < N_DRDY; gdr = gdr + 1) begin : g_di_ready_rep
		localparam integer A_IDX = gdr / N_DREP;
		localparam integer B_IDX = gdr % N_DREP;
		localparam integer H_IDX = (B_IDX < 5) ? B_IDX : (B_IDX + 2);
		wire idle_drop_k = is_idle_drep_a[A_IDX] && (s1_nocol_drep[B_IDX] || s1_sm_zero_drep[B_IDX] ||
			(!pipe_v0_drep[B_IDX] && pipe_hi_empty_drep[B_IDX]));
		wire idle_str_k  = is_idle_drep_a[A_IDX] && line_stream_ok_drep[B_IDX] && s1_sh_drep[B_IDX];
		wire idle_str_hz_n = !(idle_str_k && haz_clear_rep[H_IDX]);
		wire s1_rdy_n = !(!s1_v_drep[B_IDX] || idle_drop_k);
		assign di_ready_rep[gdr] = !(idle_str_hz_n && s1_rdy_n);
	end
	endgenerate
`endif
	wire di_ready_fast_w = !s1_v || idle_or_drop;
	assign di_ready = di_ready_fast_w || stream_hit_free;
`ifdef SYNTH_KINTEX7
	wire unused_haz_clr_rep = &{1'b0, haz_clear_rep};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire unused_haz_clr_rep = &{1'b0, haz_clear_rep};
`else
	wire unused_haz_clr_rep = &{1'b0, haz_clear_rep[6:5], is_idle_drep, s1_sh0_drep, s1_sh1_drep, di_ready_rep[142], di_ready_rep[163:162]};
`endif

	wire [48:0] s1_ce_leaf;
`ifdef SYNTH_KINTEX7
	assign s1_ce_leaf = {3'd0, di_ready_rep[45:0]};
`elsif SYNTH_KINTEX_ULTRASCALE
	assign s1_ce_leaf = {3'd0, di_ready_rep[45:0]};
`else
	assign s1_ce_leaf = di_ready_rep[48:0];
`endif

	integer i_s1c, i_dr;
`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			s1_v <= 1'b0;
			s1_v_drep <= {N_DREP{1'b0}};
		end else begin
			if (di_ready_rep[46]) begin
				s1_v <= di_valid;
				s1_v_drep <= {N_DREP{di_valid}};
			end
		end
	end
	always @(posedge clk) begin
		for (i_s1c = 0; i_s1c < 16; i_s1c = i_s1c + 1) begin
			if (s1_ce_leaf[i_s1c])
				s1_color[8 * i_s1c +: 8] <= di_color[8 * i_s1c +: 8];
		end
		for (i_s1c = 16; i_s1c < 40; i_s1c = i_s1c + 1) begin
			if (s1_ce_leaf[i_s1c])
				s1_color[128 + 16 * (i_s1c - 16) +: 16] <= di_color[128 + 16 * (i_s1c - 16) +: 16];
		end
		if (s1_ce_leaf[40]) s1_xy[15:0]  <= di_xy[15:0];
		if (s1_ce_leaf[41]) s1_xy[31:16] <= di_xy[31:16];
		if (s1_ce_leaf[42]) s1_smask     <= di_smask;
		if (s1_ce_leaf[43]) begin
			s1_rt      <= di_rt;
			s1_rt_blend <= di_rt;
			s1_nocol   <= di_nocol;
			s1_sm_zero <= (di_smask == 16'd0);
		end
		if (s1_ce_leaf[44])
			s1_nocol_drep <= {N_DREP{di_nocol}};
		if (s1_ce_leaf[45])
			s1_sm_zero_drep <= {N_DREP{(di_smask == 16'd0)}};
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			s1_v <= 1'b0;
			s1_v_drep <= {N_DREP{1'b0}};
		end else begin
			if (di_ready_rep[46]) begin
				s1_v <= di_valid;
				s1_v_drep <= {N_DREP{di_valid}};
			end
		end
	end
	always @(posedge clk) begin
		for (i_s1c = 0; i_s1c < 16; i_s1c = i_s1c + 1) begin
			if (s1_ce_leaf[i_s1c])
				s1_color[8 * i_s1c +: 8] <= di_color[8 * i_s1c +: 8];
		end
		for (i_s1c = 16; i_s1c < 40; i_s1c = i_s1c + 1) begin
			if (s1_ce_leaf[i_s1c])
				s1_color[128 + 16 * (i_s1c - 16) +: 16] <= di_color[128 + 16 * (i_s1c - 16) +: 16];
		end
		if (s1_ce_leaf[40]) s1_xy[15:0]  <= di_xy[15:0];
		if (s1_ce_leaf[41]) s1_xy[31:16] <= di_xy[31:16];
		if (s1_ce_leaf[42]) s1_smask     <= di_smask;
		if (s1_ce_leaf[43]) begin
			s1_rt      <= di_rt;
			s1_rt_blend <= di_rt;
			s1_nocol   <= di_nocol;
			s1_sm_zero <= (di_smask == 16'd0);
		end
		if (s1_ce_leaf[44])
			s1_nocol_drep <= {N_DREP{di_nocol}};
		if (s1_ce_leaf[45])
			s1_sm_zero_drep <= {N_DREP{(di_smask == 16'd0)}};
	end
`else
	wire di_smz_w = (di_smask == 16'd0);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s1_v <= 1'b0;
			s1_v_drep <= {N_DREP{1'b0}};
			s1_v_eid  <= 4'd0;
		end else begin
			if (s1_ce_leaf[42]) begin
				s1_v <= di_valid;
				s1_v_eid <= {4{di_valid_b}};
			end
			for (i_dr = 0; i_dr < N_DREP; i_dr = i_dr + 1) begin
				if (di_ready_rep[96 + i_dr])
					s1_v_drep[i_dr] <= di_valid;
			end
		end
	end
	always @(posedge clk) begin
		for (i_s1c = 0; i_s1c < 36; i_s1c = i_s1c + 1) begin
			if (s1_ce_leaf[i_s1c])
				s1_color[14 * i_s1c +: 14] <= di_color[14 * i_s1c +: 14];
		end
		if (s1_ce_leaf[36]) s1_color[511:504] <= di_color[511:504];
		if (s1_ce_leaf[37]) s1_xy[10:0]  <= di_xy[10:0];
		if (s1_ce_leaf[38]) s1_xy[21:11] <= di_xy[21:11];
		if (s1_ce_leaf[39]) s1_xy[31:22] <= di_xy[31:22];
		if (di_ready_rep[140]) begin
			s1_xy_str[0] <= di_xy[LINE_SHIFT-1:1];
			s1_xy_str[1] <= di_xy[LINE_SHIFT-1:1];
		end
		if (di_ready_rep[141]) begin
			s1_xy_str[2] <= di_xy[LINE_SHIFT-1:1];
			s1_xy_str[3] <= di_xy[LINE_SHIFT-1:1];
		end
		if (di_ready_rep[160]) begin
			s1_xy_str[4] <= di_xy_h[LINE_SHIFT-1:1];
			s1_xy_str[5] <= di_xy_h[LINE_SHIFT-1:1];
		end
		if (di_ready_rep[161]) begin
			s1_xy_str[6] <= di_xy_h[LINE_SHIFT-1:1];
			s1_xy_str[7] <= di_xy_h[LINE_SHIFT-1:1];
		end
		if (s1_ce_leaf[40]) s1_smask[7:0]  <= di_smask[7:0];
		if (s1_ce_leaf[41]) s1_smask[15:8] <= di_smask[15:8];
		if (s1_ce_leaf[42]) begin
			s1_rt       <= di_rt;
			s1_rt_blend <= di_rt;
			s1_nocol    <= di_nocol;
			s1_sm_zero  <= di_smz_w;
		end
		if (s1_ce_leaf[43]) s1_xy_t[11:0]  <= di_xy_h[11:0];
		if (s1_ce_leaf[44]) s1_xy_t[22:12] <= di_xy_h[22:12];
		if (s1_ce_leaf[45]) begin
			s1_xy_t[31:23] <= di_xy_h[31:23];
			s1_rt_t        <= di_rt_h;
		end
		if (s1_ce_leaf[46]) s1_xy_h[11:0]  <= di_xy_h[11:0];
		if (s1_ce_leaf[47]) s1_xy_h[22:12] <= di_xy_h[22:12];
		if (s1_ce_leaf[48]) begin
			s1_xy_h[31:23] <= di_xy_h[31:23];
			s1_rt_h        <= di_rt_h;
		end
		for (i_dr = 0; i_dr < N_DREP; i_dr = i_dr + 1) begin
			if (di_ready_rep[96 + i_dr]) begin
				s1_nocol_drep[i_dr]   <= di_nocol;
				s1_sm_zero_drep[i_dr] <= di_smz_w;
			end
		end
	end
`endif

	/* The two cache line entries */
	reg ev [0:1];
	reg erd [0:1];
	reg [LA_W-1:0] etag [0:1];
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [LINE_BYTES*8-1:0] edat [0:1];
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [LINE_BYTES-1:0] edirty [0:1];
	wire [LINE_BYTES*8-1:0] edat0 = edat[0], edat1 = edat[1];
	wire [LINE_BYTES-1:0] edirty0 = edirty[0], edirty1 = edirty[1];

	localparam [4:0]
		S_IDLE        = 5'd0,
		S_ROW_WAIT1   = 5'd1,
		S_ROW_WAIT2   = 5'd2,
		S_ROW_WAIT3   = 5'd3,
		S_ROW_WAIT4   = 5'd4,
		S_ROW_WAIT5   = 5'd5,
		S_ROW_PREP    = 5'd6,
		S_ROW         = 5'd7,
		S_LOOK        = 5'd8,
		S_EVW         = 5'd9,
		S_FILL        = 5'd10,
		S_BLEND_PREP1 = 5'd11,
		S_BLEND_PREP2 = 5'd12,
		S_BLEND       = 5'd13,
		S_BWAIT       = 5'd14,
		S_BCOMMIT     = 5'd15,
		S_FLUSH       = 5'd16,
		S_FLW         = 5'd17,
		S_LOOK_PREP   = 5'd18,
		S_FLUSH_PREP  = 5'd19,
		S_ROW_WAIT6   = 5'd20,
		S_ROW_PREP2   = 5'd21;

	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [4:0] st;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg r, r_fsm, r_fill, r_tag, r_req_ln, r_dty_lo, r_dty_hi;
	(* keep = "true", dont_touch = "true" *) reg r_wpix_r;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_req_ln_rep;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_crb_r;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [1:0] j, j_wpix;	/* line of the row (several lines) */
	(* max_fanout = 16 *) reg [1:0] g;	/* pass (one line per row: the sample) */
	reg wait_rsp;
	reg [4:0] idle;

	wire [1:0] j1 = {j[1] ^ j[0], ~j[0]};
	wire [1:0] g1 = {g[1] ^ g[0], ~g[0]};
	wire [4:0] idle1;
	wire idle1_co_unused;
	wire j1_co_unused = 1'b0;
	wire g1_co_unused = 1'b0;
	am_add #(.W(5)) u_inc_idle (.a(idle), .b(5'd1), .ci(1'b0), .s(idle1), .co(idle1_co_unused));

	reg [31:0] xy;
	reg [15:0] mask;
	reg [511:0] color;
	reg [2:0] rt;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [31:0] addr;
	reg [LINE_SHIFT-1:0] off [0:1];
	reg [LINE_SHIFT-1:0] off_p1 [0:1];
	reg f_go;
	reg fsm_b_valid;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg bwait_d1;
	reg r_look_hit;
	reg r_edirty_nz;
	reg [3:0] r_pmask;
	reg r_pmask_z;

	/* Interface wires to/from atg_rop_wpix */
	wire [31:0] p_addr, p_addr1;
	wire [31:0] p_row_base0, p_row_base1, p_stride, p_xoff_j, p_base_hi;
	wire p_row_base0_cy;
	reg [31:0] wb_base_hi;
	reg wb_rb0_cy, wb_rb1_cy, cur_rb_cy, wb_addr_cy;
	wire [1:0] p_nl, p_np, p_path;
	wire p_multi, p_drop, p_read, p_lw, f_done;
	wire [3:0] p_mask, p_ent;
	wire [511:0] p_res;
	wire [4*LINE_SHIFT-1:0] p_soff;
	wire [4:0] p_ps;
	wire [31:0] p_xoff;
	wire [2:0] p_xsh;
	wire f_take;

	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [31:0] wb_row_base0, wb_row_base1, cur_row_base_r;
	wire [31:0] wb_row_base1_comb;
	wire wb_rb1_co;
	/* Both inputs are registered FFs -> 1 Pre-CARRY4 LUT, 0 Post-CARRY4 LUTs */
	am_add #(.W(32)) u_wb_rb1 (.a(wb_row_base0), .b(p_stride), .ci(1'b0), .s(wb_row_base1_comb), .co(wb_rb1_co));
	wire [31:0] wb_addr_comb;
	wire wb_addr_co;
	/* Both inputs are registered FFs -> 1 Pre-CARRY4 LUT, 0 Post-CARRY4 LUTs */
	am_add #(.W(32)) u_wb_addr (.a(cur_row_base_r), .b(p_xoff_j), .ci(1'b0), .s(wb_addr_comb), .co(wb_addr_co));

	wire [31:0] p_ps_32 = {27'd0, p_ps};
	wire [LINE_SHIFT-1:0] ext_ps = p_ps_32[LINE_SHIFT-1:0];
	wire [LINE_SHIFT-1:0] off_p1_comb;
	wire off_p1_co_unused;
	am_add #(.W(LINE_SHIFT)) u_off_p1 (
		.a(addr[LINE_SHIFT-1:0]),
		.b(ext_ps),
		.ci(1'b0),
		.s(off_p1_comb),
		.co(off_p1_co_unused)
	);

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) reg is_idle_reg;
`else
	reg is_idle_reg;
`endif

	/* Line Tracking and Cached Row Base */
	reg line_match_valid;
	reg stream_cfg_ok;
	reg [2:0] line_rt;
	reg [15:0] line_y;
	reg [LA_W-1:0] cached_tag_x0;
	reg [LA_W-1:0] cached_tag_x1;
	reg [31:0] cached_row_base0;
	reg [31:0] cached_row_base1;
	reg [2:0] cached_xsh;
	(* keep = "true", dont_touch = "true" *) reg [1:0] cached_xsh_rep [0:15];
	reg cached_drop;
	reg cached_multi;
	reg [1:0] cached_np;
	reg [1:0] cached_path;
	reg cached_read;
	reg [1:0] cached_ps;
	reg [3:0] cached_lm;

	wire [LA_W-1:0] tag_x0_comb, tag_x1_comb;
	wire tag_x0_co, tag_x1_co;
	/* Both inputs are registered FFs, and outputs go directly to unconditional FFs tag_x0_r/tag_x1_r
	 * -> 1 Pre-CARRY4 LUT, 0 Post-CARRY4 LUTs! */
	wire [31:0] wb_base_hi_p1;
	wire wbbhi_p1_co_unused;
	am_add #(.W(32)) u_wbbhi_p1 (.a(wb_base_hi), .b(32'd0), .ci(1'b1), .s(wb_base_hi_p1), .co(wbbhi_p1_co_unused));
	wire [63:0] wb_rb0_ext = {wb_rb0_cy ? wb_base_hi_p1 : wb_base_hi, wb_row_base0};
	wire [63:0] wb_rb1_ext = {(wb_rb0_cy || wb_rb1_cy) ? wb_base_hi_p1 : wb_base_hi, wb_row_base1};
	wire [63:0] addr_ext = {wb_addr_cy ? wb_base_hi_p1 : wb_base_hi, addr};
	am_sub #(.W(LA_W)) u_tag_x0 (.a(etag[0]), .b(wb_rb0_ext[ADDR_W-1:LINE_SHIFT]), .bi(1'b0), .d(tag_x0_comb), .bo(tag_x0_co));
	am_sub #(.W(LA_W)) u_tag_x1 (.a(etag[1]), .b(wb_rb1_ext[ADDR_W-1:LINE_SHIFT]), .bi(1'b0), .d(tag_x1_comb), .bo(tag_x1_co));
	reg [LA_W-1:0] tag_x0_r, tag_x1_r;
	reg rb0_aligned_r, rb1_aligned_r;
	always @(posedge clk) begin
`ifdef SYNTH_KINTEX7
		tag_x0_r <= tag_x0_comb;
		tag_x1_r <= tag_x1_comb;
		rb0_aligned_r <= (wb_row_base0[LINE_SHIFT-1:0] == {LINE_SHIFT{1'b0}});
		rb1_aligned_r <= (wb_row_base1[LINE_SHIFT-1:0] == {LINE_SHIFT{1'b0}});
`elsif SYNTH_KINTEX_ULTRASCALE
		tag_x0_r <= tag_x0_comb;
		tag_x1_r <= tag_x1_comb;
		rb0_aligned_r <= (wb_row_base0[LINE_SHIFT-1:0] == {LINE_SHIFT{1'b0}});
		rb1_aligned_r <= (wb_row_base1[LINE_SHIFT-1:0] == {LINE_SHIFT{1'b0}});
`else
		tag_x0_r <= tag_x0_comb;
		tag_x1_r <= tag_x1_comb;
		rb0_aligned_r <= (wb_row_base0[LINE_SHIFT-1:0] == {LINE_SHIFT{1'b0}});
		rb1_aligned_r <= (wb_row_base1[LINE_SHIFT-1:0] == {LINE_SHIFT{1'b0}});
`endif
	end

	/* Fast line-offset calculation for streaming (1 LUT level, 0 CARRY4s) */
	wire [LINE_SHIFT-1:1] d_xy_loff;
`ifdef SYNTH_KINTEX7
	genvar g_xl;
	generate
	for (g_xl = 1; g_xl < LINE_SHIFT; g_xl = g_xl + 1) begin : g_dxy_loff
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_xl (.I0(s1_xy[g_xl]), .O(d_xy_loff[g_xl]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar g_xl;
	generate
	for (g_xl = 1; g_xl < LINE_SHIFT; g_xl = g_xl + 1) begin : g_dxy_loff
		assign d_xy_loff[g_xl] = s1_xy[g_xl];
	end
	endgenerate
`else
	assign d_xy_loff = s1_xy_str[4];
`endif
	wire [LINE_SHIFT-1:0] d_xy_lo_b = {d_xy_loff, s1_xy[0]};
	wire [1:0] xsh_loff = cached_xsh_rep[0];
	(* keep = "true" *) wire [LINE_SHIFT-1:0] str_line_off =
		(xsh_loff == 2'd2) ? {d_xy_lo_b[LINE_SHIFT-3:0], 2'b00} :
		(xsh_loff == 2'd1) ? {d_xy_lo_b[LINE_SHIFT-2:0], 1'b0} :
		d_xy_lo_b[LINE_SHIFT-1:0];

	wire [LINE_SHIFT-1:0] str_x_p1 = {d_xy_loff[LINE_SHIFT-1:1], 1'b1};
	(* keep = "true" *) wire [LINE_SHIFT-1:0] str_line_off_p1 =
		(xsh_loff == 2'd2) ? {str_x_p1[LINE_SHIFT-3:0], 2'b00} :
		(xsh_loff == 2'd1) ? {str_x_p1[LINE_SHIFT-2:0], 1'b0} :
		str_x_p1;

	wire [511:0] p_bsrc;
	wire [127:0] p_bdst;
	reg [511:0] r_bsrc;
	reg [127:0] r_bdst;
	reg [3:0] r_bmask;
	reg [4*LINE_SHIFT-1:0] r_bsoff;
	reg [3:0] r_bent;
	reg [1:0] r_bps;
	reg [3:0] r_blm;

`ifdef SYNTH_KINTEX7
	wire [10:0] idle_grp;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ig0  (.I0(is_idle_reg), .O(idle_grp[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ig1  (.I0(is_idle_reg), .O(idle_grp[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ig2  (.I0(is_idle_reg), .O(idle_grp[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ig3  (.I0(is_idle_reg), .O(idle_grp[3]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ig4  (.I0(is_idle_reg), .O(idle_grp[4]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ig5  (.I0(is_idle_reg), .O(idle_grp[5]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ig6  (.I0(is_idle_reg), .O(idle_grp[6]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ig7  (.I0(is_idle_reg), .O(idle_grp[7]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ig8  (.I0(is_idle_reg), .O(idle_grp[8]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ig9  (.I0(is_idle_reg), .O(idle_grp[9]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ig10 (.I0(is_idle_reg), .O(idle_grp[10]));
	wire [1:0] j_wpix_buf;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_jwp0 (.I0(j_wpix[0]), .O(j_wpix_buf[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_jwp1 (.I0(j_wpix[1]), .O(j_wpix_buf[1]));

	wire [31:0] idle_bsrc;
	genvar g_ib;
	generate
	for (g_ib = 0; g_ib < 32; g_ib = g_ib + 1) begin : g_ib_buf
		localparam G_IDX = g_ib / 16;
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ib (.I0(idle_grp[G_IDX]), .O(idle_bsrc[g_ib]));
	end
	endgenerate

	genvar g_bs;
	generate
	for (g_bs = 0; g_bs < 32; g_bs = g_bs + 1) begin : g_bs_mux
		assign b_src[16 * g_bs +: 16] = idle_bsrc[g_bs] ? s1_color[16 * g_bs +: 16] : r_bsrc[16 * g_bs +: 16];
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [10:0] idle_grp;
	assign idle_grp[0] = is_idle_reg;
	assign idle_grp[1] = is_idle_reg;
	assign idle_grp[2] = is_idle_reg;
	assign idle_grp[3] = is_idle_reg;
	assign idle_grp[4] = is_idle_reg;
	assign idle_grp[5] = is_idle_reg;
	assign idle_grp[6] = is_idle_reg;
	assign idle_grp[7] = is_idle_reg;
	assign idle_grp[8] = is_idle_reg;
	assign idle_grp[9] = is_idle_reg;
	assign idle_grp[10] = is_idle_reg;
	wire [1:0] j_wpix_buf;
	assign j_wpix_buf[0] = j_wpix[0];
	assign j_wpix_buf[1] = j_wpix[1];

	wire [31:0] idle_bsrc;
	genvar g_ib;
	generate
	for (g_ib = 0; g_ib < 32; g_ib = g_ib + 1) begin : g_ib_buf
		localparam G_IDX = g_ib / 16;
		assign idle_bsrc[g_ib] = idle_grp[G_IDX];
	end
	endgenerate

	genvar g_bs;
	generate
	for (g_bs = 0; g_bs < 32; g_bs = g_bs + 1) begin : g_bs_mux
		assign b_src[16 * g_bs +: 16] = idle_bsrc[g_bs] ? s1_color[16 * g_bs +: 16] : r_bsrc[16 * g_bs +: 16];
	end
	endgenerate
`else
	(* keep = "true", dont_touch = "true" *) reg [15:0] idle_grp_r;
	(* keep = "true", dont_touch = "true" *) reg [63:0] idle_bsrc_r;
	(* keep = "true", dont_touch = "true" *) reg [15:0] idle_eid_r;
	genvar g_bs;
	generate
	for (g_bs = 0; g_bs < 64; g_bs = g_bs + 1) begin : g_bs_mux
		assign b_src[8 * g_bs +: 8] = idle_bsrc_r[g_bs] ? s1_color[8 * g_bs +: 8] : r_bsrc[8 * g_bs +: 8];
	end
	endgenerate
`endif

	/* Split streaming b_dst gather across Cycle 0 (q64_0/1 -> r_q64_0/1) and Cycle 1 (r_q64_0/1 -> b_dst),
	 * matching atg_rop_blend #(.DST_LATE(1)) with zero added latency.
	 */
	localparam integer CHUNK_IDX_W = LINE_SHIFT - 3;
	(* keep = "true", dont_touch = "true" *) wire [CHUNK_IDX_W-1:0] str_c_rep [0:7];
	(* keep = "true" *) wire [63:0] q64_0, q64_1;
	reg [63:0] r_q64_0, r_q64_1;
	reg [2:1] r_str_x21;
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) reg [LINE_SHIFT-1:1] s1_xy_str [0:7];
	(* keep = "true", dont_touch = "true" *) reg [1:0] cached_xsh_rep_q [0:31];
	(* keep = "true", dont_touch = "true" *) reg [1:0] cached_xsh_slo2 [0:3];
	(* keep = "true", dont_touch = "true" *) reg [1:0] cached_xsh_slo3 [0:3];
	(* keep = "true", dont_touch = "true" *) reg [2:1] r_str_x21_p0 [0:7];
	(* keep = "true", dont_touch = "true" *) reg [2:1] r_str_x21_p12 [0:7];
	(* keep = "true", dont_touch = "true" *) reg [2:1] r_str_x21_hi [0:3];
	(* keep = "true", dont_touch = "true" *) reg [15:0] pipe_v0_bdst_a;
	(* keep = "true" *) wire [CHUNK_IDX_W-1:0] str_c_q [0:31];
`endif
`endif
	(* keep = "true", dont_touch = "true" *) reg [7:0] pipe_v0_bdst;
	genvar gc, gbit;
	generate
`ifdef SYNTH_KINTEX7
	for (gc = 0; gc < 8; gc = gc + 1) begin : g_str_c
		wire [1:0] xsh_c = cached_xsh_rep[gc];
		assign str_c_rep[gc] =
			xsh_c[1] ? s1_xy[1 +: CHUNK_IDX_W] :
			xsh_c[0] ? s1_xy[2 +: CHUNK_IDX_W] :
			           s1_xy[3 +: CHUNK_IDX_W];
	end
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_q64
		for (gbit = 0; gbit < 16; gbit = gbit + 1) begin : g_qb
			assign q64_0[16 * gc + gbit] = edat0[{str_c_rep[gc],     gc[1:0], gbit[3:0]}];
			assign q64_1[16 * gc + gbit] = edat1[{str_c_rep[4 + gc], gc[1:0], gbit[3:0]}];
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	for (gc = 0; gc < 8; gc = gc + 1) begin : g_str_c
		wire [1:0] xsh_c = cached_xsh_rep[gc];
		assign str_c_rep[gc] =
			xsh_c[1] ? s1_xy[1 +: CHUNK_IDX_W] :
			xsh_c[0] ? s1_xy[2 +: CHUNK_IDX_W] :
			           s1_xy[3 +: CHUNK_IDX_W];
	end
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_q64
		for (gbit = 0; gbit < 16; gbit = gbit + 1) begin : g_qb
			assign q64_0[16 * gc + gbit] = edat0[{str_c_rep[gc],     gc[1:0], gbit[3:0]}];
			assign q64_1[16 * gc + gbit] = edat1[{str_c_rep[4 + gc], gc[1:0], gbit[3:0]}];
		end
	end
`else
	assign str_c_rep[0] = str_c_q[0];
	assign str_c_rep[1] = str_c_q[4];
	assign str_c_rep[2] = str_c_q[8];
	assign str_c_rep[3] = str_c_q[12];
	assign str_c_rep[4] = str_c_q[16];
	assign str_c_rep[5] = str_c_q[20];
	assign str_c_rep[6] = str_c_q[24];
	assign str_c_rep[7] = str_c_q[28];
	for (gc = 0; gc < 32; gc = gc + 1) begin : g_str_c_a
		wire [1:0] xsh_c = cached_xsh_rep_q[gc];
		wire [LINE_SHIFT-1:1] xy_s = s1_xy_str[gc / 4];
		assign str_c_q[gc] =
			xsh_c[1] ? xy_s[1 +: CHUNK_IDX_W] :
			xsh_c[0] ? xy_s[2 +: CHUNK_IDX_W] :
			           xy_s[3 +: CHUNK_IDX_W];
	end
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_q64
		for (gbit = 0; gbit < 16; gbit = gbit + 1) begin : g_qb
			assign q64_0[16 * gc + gbit] = edat0[{str_c_q[4 * gc + (gbit / 4)],      gc[1:0], gbit[3:0]}];
			assign q64_1[16 * gc + gbit] = edat1[{str_c_q[16 + 4 * gc + (gbit / 4)], gc[1:0], gbit[3:0]}];
		end
	end
`endif
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_bdst_slot
		wire [63:0] q64 = (gc >= 2) ? r_q64_1 : r_q64_0;
		wire [1:0] xsh_slo  = cached_xsh_rep[8 + gc];
		wire [1:0] xsh_shi  = cached_xsh_rep[12 + gc];
`ifdef SYNTH_KINTEX7
		wire str_lo = pipe_v0_bdst[2 * gc + 0];
		wire str_hi = pipe_v0_bdst[2 * gc + 1];
		wire [1:0] x21_lo;
		wire x1_hi;
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_x21_l0 (.I0(r_str_x21[1]), .O(x21_lo[0]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_x21_l1 (.I0(r_str_x21[2]), .O(x21_lo[1]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_x1_hi  (.I0(r_str_x21[1]), .O(x1_hi));

		wire [1:0] xsh_slo_a, xsh_slo_b;
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_xsh_la0 (.I0(xsh_slo[0]), .O(xsh_slo_a[0]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_xsh_la1 (.I0(xsh_slo[1]), .O(xsh_slo_a[1]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_xsh_lb0 (.I0(xsh_slo[0]), .O(xsh_slo_b[0]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_xsh_lb1 (.I0(xsh_slo[1]), .O(xsh_slo_b[1]));

		for (gbit = 0; gbit < 8; gbit = gbit + 1) begin : g_b0_7
			(* keep = "true" *) wire s_p0 = q64[{x21_lo, gc[0], gbit[2:0]}];
			(* keep = "true" *) wire s_p12 = gc[0] ?
				(xsh_slo_a[1] ? q64[32 + gbit] : (x21_lo[0] ? q64[48 + gbit] : q64[16 + gbit])) :
				(xsh_slo_a[1] ? q64[gbit]      : (x21_lo[0] ? q64[32 + gbit] : q64[gbit]));
			assign b_dst[32 * gc + gbit] = str_lo ?
				((xsh_slo_a == 2'd0) ? s_p0 : s_p12) :
				r_bdst[32 * gc + gbit];
		end
		for (gbit = 8; gbit < 16; gbit = gbit + 1) begin : g_b8_15
			(* keep = "true" *) wire s_p12 = gc[0] ?
				(xsh_slo_b[1] ? q64[32 + gbit] : (xsh_slo_b[0] ? (x1_hi ? q64[48 + gbit] : q64[16 + gbit]) : 1'b0)) :
				(xsh_slo_b[1] ? q64[gbit]      : (xsh_slo_b[0] ? (x1_hi ? q64[32 + gbit] : q64[gbit])      : 1'b0));
			assign b_dst[32 * gc + gbit] = str_lo ? s_p12 : r_bdst[32 * gc + gbit];
		end
		for (gbit = 16; gbit < 32; gbit = gbit + 1) begin : g_b16_31
			assign b_dst[32 * gc + gbit] = str_hi ?
				(xsh_shi[1] ? q64[(gc[0] ? 32 : 0) + gbit] : 1'b0) :
				r_bdst[32 * gc + gbit];
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		wire str_lo = pipe_v0_bdst[2 * gc + 0];
		wire str_hi = pipe_v0_bdst[2 * gc + 1];
		wire [1:0] x21_lo;
		wire x1_hi;
		assign x21_lo[0] = r_str_x21[1];
		assign x21_lo[1] = r_str_x21[2];
		assign x1_hi = r_str_x21[1];

		wire [1:0] xsh_slo_a, xsh_slo_b;
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_xsh_la0 (.I0(xsh_slo[0]), .O(xsh_slo_a[0]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_xsh_la1 (.I0(xsh_slo[1]), .O(xsh_slo_a[1]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_xsh_lb0 (.I0(xsh_slo[0]), .O(xsh_slo_b[0]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_xsh_lb1 (.I0(xsh_slo[1]), .O(xsh_slo_b[1]));

		for (gbit = 0; gbit < 8; gbit = gbit + 1) begin : g_b0_7
			(* keep = "true" *) wire s_p0 = q64[{x21_lo, gc[0], gbit[2:0]}];
			(* keep = "true" *) wire s_p12 = gc[0] ?
				(xsh_slo_a[1] ? q64[32 + gbit] : (x21_lo[0] ? q64[48 + gbit] : q64[16 + gbit])) :
				(xsh_slo_a[1] ? q64[gbit]      : (x21_lo[0] ? q64[32 + gbit] : q64[gbit]));
			assign b_dst[32 * gc + gbit] = str_lo ?
				((xsh_slo_a == 2'd0) ? s_p0 : s_p12) :
				r_bdst[32 * gc + gbit];
		end
		for (gbit = 8; gbit < 16; gbit = gbit + 1) begin : g_b8_15
			(* keep = "true" *) wire s_p12 = gc[0] ?
				(xsh_slo_b[1] ? q64[32 + gbit] : (xsh_slo_b[0] ? (x1_hi ? q64[48 + gbit] : q64[16 + gbit]) : 1'b0)) :
				(xsh_slo_b[1] ? q64[gbit]      : (xsh_slo_b[0] ? (x1_hi ? q64[32 + gbit] : q64[gbit])      : 1'b0));
			assign b_dst[32 * gc + gbit] = str_lo ? s_p12 : r_bdst[32 * gc + gbit];
		end
		for (gbit = 16; gbit < 32; gbit = gbit + 1) begin : g_b16_31
			assign b_dst[32 * gc + gbit] = str_hi ?
				(xsh_shi[1] ? q64[(gc[0] ? 32 : 0) + gbit] : 1'b0) :
				r_bdst[32 * gc + gbit];
		end
`else
		wire str_lo0 = pipe_v0_bdst_a[4 * gc + 0];
		wire str_lo1 = pipe_v0_bdst_a[4 * gc + 1];
		wire [1:0] xsh_slo2 = cached_xsh_slo2[gc];
		wire [1:0] xsh_slo3 = cached_xsh_slo3[gc];
		wire str_hi0 = pipe_v0_bdst_a[4 * gc + 2];
		wire str_hi1 = pipe_v0_bdst_a[4 * gc + 3];
		wire x1_hi  = r_str_x21_hi[gc][1];

		for (gbit = 0; gbit < 8; gbit = gbit + 1) begin : g_b0_7
			wire [1:0] x21_p0_b  = r_str_x21_p0[2 * gc + (gbit / 4)];
			wire       x21_p12_b = r_str_x21_p12[2 * gc + (gbit / 4)][1];
			wire [1:0] xsh_b07   = (gbit < 4) ? xsh_slo : xsh_slo3;
			wire s_p0 = q64[{x21_p0_b, gc[0], gbit[2:0]}];
			wire s_p12 = gc[0] ?
				(xsh_b07[1] ? q64[32 + gbit] : (x21_p12_b ? q64[48 + gbit] : q64[16 + gbit])) :
				(xsh_b07[1] ? q64[gbit]      : (x21_p12_b ? q64[32 + gbit] : q64[gbit]));
			assign b_dst[32 * gc + gbit] = str_lo0 ?
				((xsh_b07 == 2'd0) ? s_p0 : s_p12) :
				r_bdst[32 * gc + gbit];
		end
		for (gbit = 8; gbit < 16; gbit = gbit + 1) begin : g_b8_15
			wire s_p12 = gc[0] ?
				(xsh_slo2[1] ? q64[32 + gbit] : (xsh_slo2[0] ? (x1_hi ? q64[48 + gbit] : q64[16 + gbit]) : 1'b0)) :
				(xsh_slo2[1] ? q64[gbit]      : (xsh_slo2[0] ? (x1_hi ? q64[32 + gbit] : q64[gbit])      : 1'b0));
			assign b_dst[32 * gc + gbit] = str_lo1 ? s_p12 : r_bdst[32 * gc + gbit];
		end
		for (gbit = 16; gbit < 24; gbit = gbit + 1) begin : g_b16_23
			assign b_dst[32 * gc + gbit] = str_hi0 ?
				(xsh_shi[1] ? q64[(gc[0] ? 32 : 0) + gbit] : 1'b0) :
				r_bdst[32 * gc + gbit];
		end
		for (gbit = 24; gbit < 32; gbit = gbit + 1) begin : g_b24_31
			assign b_dst[32 * gc + gbit] = str_hi1 ?
				(xsh_shi[1] ? q64[(gc[0] ? 32 : 0) + gbit] : 1'b0) :
				r_bdst[32 * gc + gbit];
		end
`endif
	end
	endgenerate

	/* wpix is driven exclusively by registered FSM state (0 combinational paths from d_* inputs) */
	atg_rop_wpix #(
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.MRT_COUNT(MRT_COUNT),
		.ENABLE_MSAA(ENABLE_MSAA),
		.ENABLE_FBLEND(ENABLE_FBLEND),
		.ENABLE_PACK(ENABLE_PACK)
	) wpix (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.i_xy(xy), .i_rt(rt), .i_rt_b(rt_wpix_b), .i_rt_s(rt_wpix_s), .i_smask(mask), .i_color(color), .i_src1(d_src1),
`ifdef SYNTH_KINTEX7
		.i_r(r), .i_j(j_wpix_buf), .i_g(g),
`elsif SYNTH_KINTEX_ULTRASCALE
		.i_r(r), .i_j(j_wpix_buf), .i_g(g),
`else
		.i_r(r_wpix_r), .i_j(j_wpix), .i_g(g),
`endif
		.i_line0(edat0), .i_line1(edat1),
		.i_off0(off[0]), .i_off1(off[1]),
		.i_off0_p1(off_p1[0]), .i_off1_p1(off_p1[1]),
		.i_reg_off0(off[0]), .i_reg_off1(off[1]),
		.i_reg_rt(rt), .i_reg_color(color), .i_reg_mask(mask),
`ifdef SYNTH_KINTEX7
		.b_pix(b_pix), .f_go(f_go), .f_done(f_done), .f_take(f_take), .i_idle(idle_grp[2]),
`elsif SYNTH_KINTEX_ULTRASCALE
		.b_pix(b_pix), .f_go(f_go), .f_done(f_done), .f_take(f_take), .i_idle(idle_grp[2]),
`else
		.b_pix(b_pix), .f_go(f_go), .f_done(f_done), .f_take(f_take), .i_idle(idle_grp_r[15]),
`endif
		.o_addr(p_addr), .o_addr1(p_addr1), .o_nl(p_nl), .o_np(p_np), .o_multi(p_multi), .o_drop(p_drop),
		.o_read(p_read), .o_path(p_path), .o_lw(p_lw), .o_mask(p_mask), .o_bsrc(p_bsrc),
		.o_bdst(p_bdst), .o_res(p_res), .o_ent(p_ent), .o_soff(p_soff), .o_ps(p_ps),
		.o_row_base0(p_row_base0), .o_row_base1(p_row_base1),
		.o_xoff(p_xoff), .o_xsh(p_xsh),
		.o_stride(p_stride), .o_xoff_j(p_xoff_j), .o_base_hi(p_base_hi), .o_row_base0_cy(p_row_base0_cy)
	);

	/* Pure-LUT Cache Hit Detection and Streaming Qualification (pre-registered into s1_sh0/1/2) */
	localparam integer TAG_CMP_BITS = 18 - LINE_SHIFT; /* 13 bits for LINE_SHIFT=5, 12 bits for LINE_SHIFT=6 */
	localparam integer T_HI = TAG_CMP_BITS - 1;
	wire [1:0] xsh_t0 = cached_xsh_rep[1];
	wire [1:0] xsh_t1 = cached_xsh_rep[2];
`ifdef SYNTH_KINTEX7
	wire [31:0] sh_xy_cand;
	assign sh_xy_cand[15:0]  = idle_grp[8] ? di_xy[15:0]  : s1_xy[15:0];
	assign sh_xy_cand[31:16] = idle_grp[9] ? di_xy[31:16] : s1_xy[31:16];
	wire [2:0] sh_rt_cand = idle_grp[9] ? di_rt : s1_rt;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [31:0] sh_xy_cand;
	assign sh_xy_cand[15:0]  = idle_grp[8] ? di_xy[15:0]  : s1_xy[15:0];
	assign sh_xy_cand[31:16] = idle_grp[9] ? di_xy[31:16] : s1_xy[31:16];
	wire [2:0] sh_rt_cand = idle_grp[9] ? di_rt : s1_rt;
`else
	wire [31:0] sh_xy_cand;
	assign sh_xy_cand[7:0]   = idle_grp_r[0] ? di_xy[7:0]   : s1_xy[7:0];
	assign sh_xy_cand[15:8]  = idle_grp_r[1] ? di_xy[15:8]  : s1_xy[15:8];
	assign sh_xy_cand[23:16] = idle_grp_r[2] ? di_xy[23:16] : s1_xy[23:16];
	assign sh_xy_cand[31:24] = idle_grp_r[3] ? di_xy[31:24] : s1_xy[31:24];
	wire [2:0] sh_rt_cand    = idle_grp_r[4] ? di_rt        : s1_rt;
`endif
	(* keep = "true" *) wire [7:0] t01_eq;
	assign t01_eq[0] = ((!xsh_t0[1]) || ((sh_xy_cand[LINE_SHIFT - 2] == cached_tag_x0[0]) && (sh_xy_cand[LINE_SHIFT - 2] == cached_tag_x1[0]))) &&
	                   (sh_xy_cand[31] == line_y[15]);
	assign t01_eq[1] = ((xsh_t1 == 2'd0) || ((sh_xy_cand[LINE_SHIFT - 1] == cached_tag_x0[1]) && (sh_xy_cand[LINE_SHIFT - 1] == cached_tag_x1[1])));
	genvar gt;
	generate
	for (gt = 0; gt < 5; gt = gt + 1) begin : g_tag_eq
		localparam integer X_LO = LINE_SHIFT + 2 * gt;
		localparam integer T_LO = 2 + 2 * gt;
		assign t01_eq[2 + gt] =
			(sh_xy_cand[X_LO +: 2] == cached_tag_x0[T_LO +: 2]) &&
			(sh_xy_cand[X_LO +: 2] == cached_tag_x1[T_LO +: 2]);
	end
	if (LINE_SHIFT == 5) begin : g_teq7_ls5
		assign t01_eq[7] = (sh_xy_cand[15] == cached_tag_x0[12]) && (sh_xy_cand[15] == cached_tag_x1[12]) &&
		                   !sh_xy_cand[0];
	end else begin : g_teq7_ls6
		assign t01_eq[7] = (cached_tag_x0[12] == cached_tag_x1[12]) &&
		                   !sh_xy_cand[0];
	end
	endgenerate

	(* keep = "true" *) wire [4:0] y_eq3;
	assign y_eq3[0] = (sh_xy_cand[18:16] == line_y[2:0]);
	assign y_eq3[1] = (sh_xy_cand[21:19] == line_y[5:3]);
	assign y_eq3[2] = (sh_xy_cand[24:22] == line_y[8:6]);
	assign y_eq3[3] = (sh_xy_cand[27:25] == line_y[11:9]);
	assign y_eq3[4] = (sh_xy_cand[30:28] == line_y[14:12]);

	(* keep = "true" *) wire hit_rt = (sh_rt_cand == line_rt);
	(* keep = "true" *) wire dval_col = s1_v && !s1_nocol;
	reg s1_sh0, s1_sh1, s1_sh;
	wire s1_sh0_nxt = &t01_eq[5:0];
	wire s1_sh1_nxt = (&{t01_eq[7:6], y_eq3[4:0]}) && hit_rt;
	wire s1_sh_nxt  = s1_sh0_nxt && s1_sh1_nxt;

	/* Pipeline shift register (11 stages for atg_rop_blend LAT=11 + 1 commit stage) */
	reg [10:0] pipe_v;
	reg pipe_nz_1_r;
	reg [3:0] pipe_id [0:10];
	reg [4*LINE_SHIFT-1:0] pipe_soff [0:9];
	reg [3:0] pipe_mask [0:9];
	reg [3:0] pipe_ent [0:9];
	reg [1:0] pipe_ps [0:9];
	reg [3:0] pipe_lm [0:9];
	localparam integer N_CREP = LINE_BYTES + 4;
	reg commit_v;
	(* keep = "true", dont_touch = "true" *) reg [N_CREP-1:0] commit_v_rep;
	reg commit_is_stream;
	reg [3:0] commit_id;

	(* keep = "true" *) wire pipe_nz_0 = (pipe_v[5:0] != 6'd0);
	reg r_pipe_nz_0;
	reg r_pipe_hi_empty;
	reg r_idle_is16;
	(* keep = "true" *) wire pipe_nz_1 = pipe_nz_1_r;
	wire pipe_busy = pipe_nz_0 || pipe_nz_1;

	(* keep = "true" *) wire pipe_all_empty = !pipe_v[0] && r_pipe_hi_empty;

	/* Flat idle_or_drop without multi-bit pipe_v reduction */
`ifdef SYNTH_KINTEX7
	(* keep = "true" *) wire idle_or_drop =
		idle_grp[10] && (s1_nocol || s1_sm_zero || pipe_all_empty);
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true" *) wire idle_or_drop =
		idle_grp[10] && (s1_nocol || s1_sm_zero || pipe_all_empty);
`else
	(* keep = "true" *) wire idle_or_drop =
		idle_grp_r[9] && (s1_nocol || s1_sm_zero || pipe_all_empty);
`endif

	/* Hazard Tracker and Pixel Lock CAM */
	wire alloc_ready;
	wire [3:0] alloc_id;
	wire [2:0] haz_grp_hit;
	reg release_valid;
	reg [3:0] release_id;
	reg [15:0] release_oh;

	/* Flat pre-qualification of stream path decoupled from haz_grp_hit */
	wire haz_vhit_any, haz_cam_full;
	wire [3:0] haz_vhit_id;
`ifdef SYNTH_KINTEX7
	wire unused_wb_haz_wires = &{1'b0, haz_vhit_any, haz_cam_full, haz_vhit_id,
		haz_v16_rep[6:5], haz_hv_clear_rep[11:7], haz_hv_clear_rep[4:0], haz_vrel_or1_rep, haz_arel_or1_rep};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire unused_wb_haz_wires = &{1'b0, haz_vhit_any, haz_cam_full, haz_vhit_id,
		haz_v16_rep[6:5], haz_hv_clear_rep[11:7], haz_hv_clear_rep[4:0], haz_vrel_or1_rep, haz_arel_or1_rep};
`else
	wire unused_wb_haz_wires = &{1'b0, haz_vhit_any, haz_cam_full, haz_vhit_id,
		haz_cam_full_rep, haz_v16_rep, haz_hv_clear_rep, haz_vrel_or0_rep, haz_vrel_or1_rep,
		haz_arel_or0_rep, haz_arel_or1_rep, haz_vhit_a_rep};
`endif
	reg r_line_stream_ok;
`ifdef SYNTH_KINTEX7
	(* keep = "true" *) wire stream_gate_sh = idle_grp[3] && r_line_stream_ok && s1_sh0 && s1_sh1;
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true" *) wire stream_gate_sh = idle_grp[3] && r_line_stream_ok && s1_sh0 && s1_sh1;
`else
	(* keep = "true" *) wire stream_gate_sh = idle_grp_r[5] && r_line_stream_ok && s1_sh;
`endif
	(* keep = "true" *) wire sh_grp2_cand   = dval_col && !s1_sm_zero;
`ifdef SYNTH_KINTEX7
	wire shf_nf_ok = stream_gate_sh && !haz_cam_full_rep[6];
	wire s_vm_n = !((haz_vrel_or0_rep[6] | haz_vrel_or1_rep[6]) & shf_nf_ok);
	wire s_va_n = !((haz_arel_or0_rep[6] | haz_arel_or1_rep[6]) & (haz_vhit_a_rep[6] & shf_nf_ok));
	wire s_hv_n = !(haz_hv_clear_rep[6] & shf_nf_ok);
	wire stream_hit_free = !(s_vm_n & s_va_n) || !s_hv_n;
	(* keep = "true" *) wire stream_cand_haz = stream_gate_sh && sh_grp2_cand;
	wire stream_cand_ok = idle_grp[5] && r_line_stream_ok && s1_sh0 && s1_sh1 && dval_col && !s1_sm_zero && !haz_cam_full_rep[5];
	wire d_vm_n = !((haz_vrel_or0_rep[5] | haz_vrel_or1_rep[5]) & stream_cand_ok);
	wire d_va_n = !((haz_arel_or0_rep[5] | haz_arel_or1_rep[5]) & (haz_vhit_a_rep[5] & stream_cand_ok));
	wire d_hv_n = !(haz_hv_clear_rep[5] & stream_cand_ok);
	wire do_stream = !(d_vm_n & d_va_n) || !d_hv_n;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire shf_nf_ok = stream_gate_sh && !haz_cam_full_rep[6];
	wire s_vm_n = !((haz_vrel_or0_rep[6] | haz_vrel_or1_rep[6]) & shf_nf_ok);
	wire s_va_n = !((haz_arel_or0_rep[6] | haz_arel_or1_rep[6]) & (haz_vhit_a_rep[6] & shf_nf_ok));
	wire s_hv_n = !(haz_hv_clear_rep[6] & shf_nf_ok);
	wire stream_hit_free = !(s_vm_n & s_va_n) || !s_hv_n;
	(* keep = "true" *) wire stream_cand_haz = stream_gate_sh && sh_grp2_cand;
	wire stream_cand_ok = idle_grp[5] && r_line_stream_ok && s1_sh0 && s1_sh1 && dval_col && !s1_sm_zero && !haz_cam_full_rep[5];
	wire d_vm_n = !((haz_vrel_or0_rep[5] | haz_vrel_or1_rep[5]) & stream_cand_ok);
	wire d_va_n = !((haz_arel_or0_rep[5] | haz_arel_or1_rep[5]) & (haz_vhit_a_rep[5] & stream_cand_ok));
	wire d_hv_n = !(haz_hv_clear_rep[5] & stream_cand_ok);
	wire do_stream = !(d_vm_n & d_va_n) || !d_hv_n;
`else
	wire stream_hit_free = stream_gate_sh && haz_clear_rep[6];
	(* keep = "true" *) wire stream_cand_haz = stream_gate_sh && sh_grp2_cand;
	wire do_stream = idle_grp_r[6] && r_line_stream_ok && s1_sh && dval_col && !s1_sm_zero && haz_clear_rep[5];
	wire do_stream_b = idle_grp_r[13] && r_line_stream_ok && s1_sh && dval_col && !s1_sm_zero && haz_clear_rep[5];
	wire do_stream_c = idle_grp_r[15] && r_line_stream_ok && s1_sh && dval_col && !s1_sm_zero && haz_clear_rep[5];
`endif
	wire stream_ok = stream_hit_free;
	wire stream_hit_w = stream_hit_free;
	wire unused_haz_clr_w = haz_clear_w;

	wire next_release_valid = commit_v && commit_is_stream;
	wire [3:0] next_release_id = commit_id;
	wire [15:0] next_release_oh = next_release_valid ? {
		(commit_id == 4'd15), (commit_id == 4'd14), (commit_id == 4'd13), (commit_id == 4'd12),
		(commit_id == 4'd11), (commit_id == 4'd10), (commit_id == 4'd9),  (commit_id == 4'd8),
		(commit_id == 4'd7),  (commit_id == 4'd6),  (commit_id == 4'd5),  (commit_id == 4'd4),
		(commit_id == 4'd3),  (commit_id == 4'd2),  (commit_id == 4'd1),  (commit_id == 4'd0)
	} : 16'd0;

`ifdef SYNTH_KINTEX7
	wire di_rdy_haz_w = di_ready_rep[47];
	wire [42:0] pre_load_vec_w = {14'd0, di_ready_rep[128:100]};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire di_rdy_haz_w = di_ready_rep[47];
	wire [42:0] pre_load_vec_w = {14'd0, di_ready_rep[128:100]};
`else
	wire di_rdy_haz_w = di_ready_rep[52];
	wire [42:0] pre_load_vec_w = di_ready_rep[95:53];
`endif
	reg [32:0] r_skid_tag;
`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync)
			r_skid_tag <= 33'd0;
		else if (d_valid && d_ready && !di_rdy_haz_w && di_valid)
			r_skid_tag <= {d_rt, d_xy[31:17], d_xy[15:1]};
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync)
			r_skid_tag <= 33'd0;
		else if (d_valid && d_ready && !di_rdy_haz_w && di_valid)
			r_skid_tag <= {d_rt, d_xy[31:17], d_xy[15:1]};
	end
`else
	wire skid_cap_base = d_valid && d_ready && di_valid_b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_skid_tag <= 33'd0;
		else begin
			if (skid_cap_base && !di_ready_rep[49]) r_skid_tag[10:0]  <= d_xy[11:1];
			if (skid_cap_base && !di_ready_rep[50]) r_skid_tag[21:11] <= {d_xy[23:17], d_xy[15:12]};
			if (skid_cap_base && !di_ready_rep[51]) r_skid_tag[32:22] <= {d_rt, d_xy[31:24]};
		end
	end
`endif
`ifdef SYNTH_KINTEX7
	wire di_haz_load_w = !d_ready ? di_rdy_haz_w : (d_valid && (di_rdy_haz_w || !di_valid));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire di_haz_load_w = !d_ready ? di_rdy_haz_w : (d_valid && (di_rdy_haz_w || !di_valid));
`else
	wire di_haz_load_w = !d_ready ? di_rdy_haz_w : (d_valid && (di_rdy_haz_w || !di_valid_b));
`endif
	wire [32:0] di_haz_tag_w = !d_ready ? r_skid_tag : {d_rt, d_xy[31:17], d_xy[15:1]};

	atg_rop_hazard_pipe #(
		.NUM_ENTRIES(16),
		.TAG_W(33)
	) u_hazard (
		.clk(clk),
		.rst_n(rst_n),
		.pre_load(di_rdy_haz_w),
		.pre_load_vec(pre_load_vec_w),
`ifdef SYNTH_KINTEX7
		.pre_tag({di_rt, di_xy[31:17], di_xy[15:1]}),
		.pre_tag_b({di_rt, di_xy[31:17], di_xy[15:1]}),
`elsif SYNTH_KINTEX_ULTRASCALE
		.pre_tag({di_rt, di_xy[31:17], di_xy[15:1]}),
		.pre_tag_b({di_rt, di_xy[31:17], di_xy[15:1]}),
`else
		.pre_tag({di_rt, di_xy[31:17], di_xy[15:1]}),
		.pre_tag_b({di_rt_h, di_xy_h[31:17], di_xy_h[15:1]}),
`endif
		.di_load_vec({2{di_haz_load_w}}),
		.di_pre_tag(di_haz_tag_w),
		.alloc_valid(stream_cand_haz),
		.alloc_ready(alloc_ready),
`ifdef SYNTH_KINTEX7
		.alloc_tag({s1_rt, s1_xy[31:17], s1_xy[15:1]}),
		.alloc_tag_self({s1_rt, s1_xy[31:17], s1_xy[15:1]}),
`elsif SYNTH_KINTEX_ULTRASCALE
		.alloc_tag({s1_rt, s1_xy[31:17], s1_xy[15:1]}),
		.alloc_tag_self({s1_rt, s1_xy[31:17], s1_xy[15:1]}),
`else
		.alloc_tag({s1_rt_t, s1_xy_t[31:17], s1_xy_t[15:1]}),
		.alloc_tag_self({s1_rt_h, s1_xy_h[31:17], s1_xy_h[15:1]}),
`endif
		.alloc_id(alloc_id),
		.o_grp_hit(haz_grp_hit),
		.release_valid(release_valid),
		.release_id(release_id),
		.release_oh(release_oh),
		.next_release_valid(next_release_valid),
		.next_release_id(next_release_id),
		.next_release_oh(next_release_oh),
		.o_vhit_any(haz_vhit_any),
		.o_vhit_id(haz_vhit_id),
		.o_haz_clear(haz_clear_w),
		.o_haz_clear_rep(haz_clear_rep),
		.o_cam_full(haz_cam_full),
		.o_cam_full_rep(haz_cam_full_rep),
		.o_hv_clear_rep(haz_hv_clear_rep),
		.o_v16_rep(haz_v16_rep),
		.o_vrel_or0_rep(haz_vrel_or0_rep),
		.o_vrel_or1_rep(haz_vrel_or1_rep),
		.o_arel_or0_rep(haz_arel_or0_rep),
		.o_arel_or1_rep(haz_arel_or1_rep),
		.o_vhit_a_rep(haz_vhit_a_rep)
	);

	wire [3:0] s0_mask = {s1_smask[12], s1_smask[8], s1_smask[4], s1_smask[0]};
`ifdef SYNTH_KINTEX7
	(* keep = "true" *) wire b_valid_w =
		(stream_gate_sh && sh_grp2_cand && !haz_grp_hit[0] && !haz_grp_hit[1]) || fsm_b_valid;
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true" *) wire b_valid_w =
		(stream_gate_sh && sh_grp2_cand && !haz_grp_hit[0] && !haz_grp_hit[1]) || fsm_b_valid;
`else
	(* keep = "true" *) wire b_valid_w = idle_grp_r[7] ? do_stream : fsm_b_valid;
`endif
	assign b_valid = b_valid_w;
`ifdef SYNTH_KINTEX7
	assign b_mask = idle_grp[3] ? s0_mask : r_bmask;
	wire [2:0] eff_rt = idle_grp[4] ? s1_rt : rt;
`elsif SYNTH_KINTEX_ULTRASCALE
	assign b_mask = idle_grp[3] ? s0_mask : r_bmask;
	wire [2:0] eff_rt = idle_grp[4] ? s1_rt : rt;
`else
	assign b_mask = idle_grp_r[8] ? s0_mask : r_bmask;
	wire [2:0] eff_rt = is_idle_rt ? s1_rt_blend : rt_blend;
`endif
`ifdef SYNTH_KINTEX7
	wire [2:0] eff_rt_blend;
	genvar g_rtb;
	generate
	for (g_rtb = 0; g_rtb < 3; g_rtb = g_rtb + 1) begin : g_rt_blend
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rt_b (.I0(eff_rt[g_rtb]), .O(eff_rt_blend[g_rtb]));
	end
	endgenerate
	assign b_rt = eff_rt_blend;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [2:0] eff_rt_blend;
	genvar g_rtb;
	generate
	for (g_rtb = 0; g_rtb < 3; g_rtb = g_rtb + 1) begin : g_rt_blend
		assign eff_rt_blend[g_rtb] = eff_rt[g_rtb];
	end
	endgenerate
	assign b_rt = eff_rt_blend;
`else
	assign b_rt = eff_rt;
`endif

	wire p_ready = (r_bl_path == 2'd2 && bwait_d1) || (r_bl_path == 2'd0 && b_rvalid) || f_done;

	/* Pure-LUT LA_W-bit tag equality and dirty check for FSM (0 CARRY4s, <= 3 LUT levels) */
	localparam integer N_HEQ = (LA_W + 2) / 3;
	localparam integer H_CMP_W = N_HEQ * 3;
`ifdef SYNTH_KINTEX7
	wire [63:0] et_pad = {{(64-LA_W){1'b0}}, etag[r_tag]};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [63:0] et_pad = {{(64-LA_W){1'b0}}, etag[r_tag]};
`else
	(* keep = "true", dont_touch = "true" *) reg [2:0] r_tag_cmp;
	wire [LA_W-1:0] etag_mux_w;
	assign etag_mux_w[8:0]       = r_tag_cmp[0] ? etag[1][8:0]       : etag[0][8:0];
	assign etag_mux_w[17:9]      = r_tag_cmp[1] ? etag[1][17:9]      : etag[0][17:9];
	assign etag_mux_w[LA_W-1:18] = r_tag_cmp[2] ? etag[1][LA_W-1:18] : etag[0][LA_W-1:18];
	wire [63:0] et_pad = {{(64-LA_W){1'b0}}, etag_mux_w};
`endif
	wire [63:0] ad_pad = {{(64-LA_W){1'b0}}, addr_ext[LINE_SHIFT +: LA_W]};
	wire [H_CMP_W-1:0] et_cmp = et_pad[H_CMP_W-1:0];
	wire [H_CMP_W-1:0] ad_cmp = ad_pad[H_CMP_W-1:0];
	(* keep = "true" *) wire [N_HEQ-1:0] hit_eq3;
	genvar gh;
	generate
	for (gh = 0; gh < N_HEQ; gh = gh + 1) begin : g_hit_eq3
		assign hit_eq3[gh] = (et_cmp[3*gh +: 3] == ad_cmp[3*gh +: 3]);
	end
	endgenerate
	(* keep = "true" *) wire hit_g0 = &hit_eq3[N_HEQ/2-1:0];
	(* keep = "true" *) wire hit_g1 = &hit_eq3[N_HEQ-1:N_HEQ/2];
	wire hit = ev[r_tag] && hit_g0 && hit_g1 && (erd[r_tag] || !r_row_read);

	localparam integer N_DGRP = (LINE_BYTES + 5) / 6;
	localparam integer D_HALF = LINE_BYTES / 2;
`ifdef SYNTH_KINTEX7
	wire [LINE_BYTES-1:0] cur_edirty = {
		r_dty_hi ? edirty1[LINE_BYTES-1:D_HALF] : edirty0[LINE_BYTES-1:D_HALF],
		r_dty_lo ? edirty1[D_HALF-1:0]          : edirty0[D_HALF-1:0]
	};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [LINE_BYTES-1:0] cur_edirty = {
		r_dty_hi ? edirty1[LINE_BYTES-1:D_HALF] : edirty0[LINE_BYTES-1:D_HALF],
		r_dty_lo ? edirty1[D_HALF-1:0]          : edirty0[D_HALF-1:0]
	};
`else
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_dty_cd_r;
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_dty_be_r;
	wire [LINE_BYTES-1:0] cur_edirty;
	generate
	for (gh = 0; gh < 8; gh = gh + 1) begin : g_ced_sl
		localparam integer CSZ = LINE_BYTES / 8;
		assign cur_edirty[CSZ * gh +: CSZ] = r_dty_cd_r[gh] ? edirty1[CSZ * gh +: CSZ] : edirty0[CSZ * gh +: CSZ];
	end
	endgenerate
`endif
	(* keep = "true" *) wire [N_DGRP-1:0] dirty_or6;
	generate
	for (gh = 0; gh < N_DGRP; gh = gh + 1) begin : g_dirty_or
		localparam integer D_LO = 6 * gh;
		localparam integer D_W = (D_LO + 6 <= LINE_BYTES) ? 6 : (LINE_BYTES - D_LO);
		assign dirty_or6[gh] = |cur_edirty[D_LO +: D_W];
	end
	endgenerate
	wire edirty_nz = |dirty_or6;

	localparam integer N_PRED = LINE_BYTES / 2;
`ifdef SYNTH_KINTEX7
	wire [1:0] p_read_mid;
	wire [2*N_PRED-1:0] p_read_edat;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_prdm0 (.I0(r_row_read), .O(p_read_mid[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_prdm1 (.I0(r_row_read), .O(p_read_mid[1]));
	genvar g_pred;
	generate
	for (g_pred = 0; g_pred < 2 * N_PRED; g_pred = g_pred + 1) begin : g_pred_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_prd (
			.I0(p_read_mid[g_pred / N_PRED]), .O(p_read_edat[g_pred])
		);
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [1:0] p_read_mid;
	wire [2*N_PRED-1:0] p_read_edat;
	assign p_read_mid[0] = r_row_read;
	assign p_read_mid[1] = r_row_read;
	genvar g_pred;
	generate
	for (g_pred = 0; g_pred < 2 * N_PRED; g_pred = g_pred + 1) begin : g_pred_buf
		assign p_read_edat[g_pred] = p_read_mid[g_pred / N_PRED];
	end
	endgenerate
`else
	(* keep = "true", dont_touch = "true" *) reg [N_PRED-1:0] r_row_read_ed0, r_row_read_ed1;
`endif

	/* Flat di_ready: parallel pre-qualified stream check + hazard clear (<= 11 cmos3 into skid) */
	assign s1_d_ready_w = idle_or_drop || stream_hit_free;
`ifdef SYNTH_KINTEX7
	assign d_skid_ready = di_ready_rep[129];
	assign d_skid_ready_vec = di_ready_rep[99:58];
	assign busy = (st != S_IDLE) || ev[0] || ev[1] || pipe_busy || di_valid || s1_v;
`elsif SYNTH_KINTEX_ULTRASCALE
	assign d_skid_ready = di_ready_rep[129];
	assign d_skid_ready_vec = di_ready_rep[99:58];
	assign busy = (st != S_IDLE) || ev[0] || ev[1] || pipe_busy || di_valid || s1_v;
`else
	assign d_skid_ready = di_ready_rep[139];
	assign d_skid_ready_vec = {di_ready_rep[138:107], 9'd0, di_ready_rep[106]};
	wire s1_or_di_v = di_valid_b || s1_v;
	assign busy = !idle_grp_r[12] || ev[0] || ev[1] || pipe_busy || s1_or_di_v;
`endif
	assign req_tag = 8'd0;

	/* ---------------------------------------------------------------------
	 * 3-Stage Commit Pipeline (Stage A: pre_wr* -> Stage B: commit_* -> Stage C: edat)
	 * Shared between streaming (pipe_v[9] -> pipe_v[10] -> commit_v)
	 * and FSM (S_BWAIT !bwait_d1 -> S_BWAIT p_ready -> S_BCOMMIT).
	 * --------------------------------------------------------------------- */
`ifdef SYNTH_KINTEX7
	wire [1:0] pre_in_ps = pipe_v[9] ? pipe_ps[9] : r_bps;
	wire pre_is_u8 = pipe_v[9] || (r_bl_path == 2'd0);
	wire [1:0] pre_u8_sel_in = !pre_is_u8 ? 2'd0 : (pre_in_ps[0] ? 2'd1 : (pre_in_ps[1] ? 2'd2 : 2'd3));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [1:0] pre_in_ps = pipe_v[9] ? pipe_ps[9] : r_bps;
	wire pre_is_u8 = pipe_v[9] || (r_bl_path == 2'd0);
	wire [1:0] pre_u8_sel_in = !pre_is_u8 ? 2'd0 : (pre_in_ps[0] ? 2'd1 : (pre_in_ps[1] ? 2'd2 : 2'd3));
`else
	(* keep = "true", dont_touch = "true" *) reg [11:0] pv9_u8_r;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_bps_u8 [0:1];
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_bl_path_u8 [0:1];
	(* keep = "true", dont_touch = "true" *) reg [11:0] pipe_ps9_u8 [0:1];
	(* keep = "true", dont_touch = "true" *) reg [1:0]  pipe_ps_u8 [0:1];
`endif
	wire [1:0] pre_u8_sel_in_b [0:3];
`ifdef SYNTH_KINTEX7
	genvar g_u8b;
	generate
	for (g_u8b = 0; g_u8b < 4; g_u8b = g_u8b + 1) begin : g_u8_sel_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_u8s0 (.I0(pre_u8_sel_in[0]), .O(pre_u8_sel_in_b[g_u8b][0]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_u8s1 (.I0(pre_u8_sel_in[1]), .O(pre_u8_sel_in_b[g_u8b][1]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar g_u8b;
	generate
	for (g_u8b = 0; g_u8b < 4; g_u8b = g_u8b + 1) begin : g_u8_sel_buf
		assign pre_u8_sel_in_b[g_u8b][0] = pre_u8_sel_in[0];
		assign pre_u8_sel_in_b[g_u8b][1] = pre_u8_sel_in[1];
	end
	endgenerate
`else
	wire [1:0] pre_u8_sel_in_a [0:11];
	genvar g_u8b;
	generate
	for (g_u8b = 0; g_u8b < 12; g_u8b = g_u8b + 1) begin : g_u8_sel_buf
		wire [1:0] p_ps_u8 = pv9_u8_r[g_u8b] ? {pipe_ps9_u8[1][g_u8b], pipe_ps9_u8[0][g_u8b]} : {r_bps_u8[1][g_u8b], r_bps_u8[0][g_u8b]};
		wire p_is_u8 = pv9_u8_r[g_u8b] || ({r_bl_path_u8[1][g_u8b], r_bl_path_u8[0][g_u8b]} == 2'd0);
		assign pre_u8_sel_in_a[g_u8b] = !p_is_u8 ? 2'd0 : (p_ps_u8[0] ? 2'd1 : (p_ps_u8[1] ? 2'd2 : 2'd3));
	end
	endgenerate
	assign pre_u8_sel_in_b[0] = pre_u8_sel_in_a[0];
	assign pre_u8_sel_in_b[1] = pre_u8_sel_in_a[3];
	assign pre_u8_sel_in_b[2] = pre_u8_sel_in_a[6];
	assign pre_u8_sel_in_b[3] = pre_u8_sel_in_a[9];
	wire [1:0] pre_u8_sel_in = pre_u8_sel_in_b[0];
`endif

	/* Replicate pre_in_* into 8 groups of 4 bytes via explicit LUTs so fanouts <= 16 */
	localparam integer N_BGRP = (LINE_BYTES + 3) / 4;
	(* keep = "true", dont_touch = "true" *) wire [3:0] pre_mask_g [0:N_BGRP-1];
	(* keep = "true", dont_touch = "true" *) wire [4*LINE_SHIFT-1:0] pre_soff_g [0:N_BGRP-1];
	(* keep = "true", dont_touch = "true" *) wire [3:0] pre_ent_g [0:N_BGRP-1];
	(* keep = "true", dont_touch = "true" *) wire [3:0] pre_lm_g [0:N_BGRP-1];

	wire [8:0] pipe_v_msk_b, pipe_v_id_b;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) reg [N_BGRP-1:0] pv9_a_rep, pv9_b_rep, pv9_c_rep;
	(* keep = "true", dont_touch = "true" *) wire [3:0] pre_lm_g_b [0:N_BGRP-1];
	wire pv8_a, pv8_b, pv8_c, rst_pv_a, rst_pv_b, rst_pv_c;
	genvar g_pvm;
	generate
	for (g_pvm = 0; g_pvm < 9; g_pvm = g_pvm + 1) begin : g_pv_msk
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pvmb (.O(pipe_v_msk_b[g_pvm]), .I0(pipe_v[g_pvm]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pvib (.O(pipe_v_id_b[g_pvm]),  .I0(pipe_v[g_pvm]));
	end
	endgenerate
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pv8a (.O(pv8_a), .I0(pipe_v[8]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pv8b (.O(pv8_b), .I0(pipe_v[8]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pv8c (.O(pv8_c), .I0(pipe_v[8]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rpva (.O(rst_pv_a), .I0(rst_n));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rpvb (.O(rst_pv_b), .I0(rst_n));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rpvc (.O(rst_pv_c), .I0(rst_n));
	always @(posedge clk or posedge rst_pv_a) begin
		if (rst_pv_a) pv9_a_rep <= {N_BGRP{1'b0}};
		else          pv9_a_rep <= {N_BGRP{pv8_a}};
	end
	always @(posedge clk or posedge rst_pv_b) begin
		if (rst_pv_b) pv9_b_rep <= {N_BGRP{1'b0}};
		else          pv9_b_rep <= {N_BGRP{pv8_b}};
	end
	always @(posedge clk or posedge rst_pv_c) begin
		if (rst_pv_c) pv9_c_rep <= {N_BGRP{1'b0}};
		else          pv9_c_rep <= {N_BGRP{pv8_c}};
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	assign pipe_v_msk_b = pipe_v[8:0];
	assign pipe_v_id_b = pipe_v[8:0];
	wire [1:0] pv9_mid;
	assign pv9_mid[0] = pipe_v[9];
	assign pv9_mid[1] = pipe_v[9];
`else
	assign pipe_v_msk_b = pipe_v[8:0];
	assign pipe_v_id_b = pipe_v[8:0];
	localparam integer Q_DIV  = (N_BGRP + 3) / 4;
	(* keep = "true", dont_touch = "true" *) reg [5*N_BGRP-1:0] pv9_pre_r;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_bmask_q  [0:3];
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_bent_q   [0:3];
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_blm_q    [0:3];
	(* keep = "true", dont_touch = "true" *) reg [4*LINE_SHIFT-1:0] r_bsoff_q [0:3];
	(* keep = "true", dont_touch = "true" *) reg [3:0] pmask9_q   [0:3];
	(* keep = "true", dont_touch = "true" *) reg [3:0] pent9_q    [0:3];
	(* keep = "true", dont_touch = "true" *) reg [3:0] plm9_q     [0:3];
	(* keep = "true", dont_touch = "true" *) reg [4*LINE_SHIFT-1:0] psoff9_q [0:3];
	(* keep = "true", dont_touch = "true" *) wire [3:0] pre_lm_g_b [0:N_BGRP-1];
`endif

	genvar gbg, gb, gbi;
	generate
	for (gbg = 0; gbg < N_BGRP; gbg = gbg + 1) begin : g_pre_grp
		(* keep = "true", dont_touch = "true" *) wire [3:0] lm_g;
`ifdef SYNTH_KINTEX7
		wire pv9_a = pv9_a_rep[gbg];
		wire pv9_b = pv9_b_rep[gbg];
		wire pv9_c = pv9_c_rep[gbg];
		for (gbi = 0; gbi < 4; gbi = gbi + 1) begin : g_pm_lut
			(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'hCA)) u_mk (
				.I0(r_bmask[gbi]), .I1(pipe_mask[9][gbi]), .I2(pv9_a), .O(pre_mask_g[gbg][gbi])
			);
			(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'hCA)) u_en (
				.I0(r_bent[gbi]), .I1(pipe_ent[9][gbi]), .I2(pv9_a), .O(pre_ent_g[gbg][gbi])
			);
		end
		for (gbi = 0; gbi < 4 * LINE_SHIFT; gbi = gbi + 1) begin : g_so_lut
			(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'hCA)) u_so (
				.I0(r_bsoff[gbi]), .I1(pipe_soff[9][gbi]), .I2((gbi < 8) ? pv9_a : pv9_b), .O(pre_soff_g[gbg][gbi])
			);
		end
		for (gbi = 0; gbi < 4; gbi = gbi + 1) begin : g_lm_lut
			(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'hCA)) u_lm (
				.I0(r_blm[gbi]), .I1(pipe_lm[9][gbi]), .I2(pv9_c), .O(lm_g[gbi])
			);
			(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'hCA)) u_lm_b (
				.I0(r_blm[gbi]), .I1(pipe_lm[9][gbi]), .I2(pv9_c), .O(pre_lm_g_b[gbg][gbi])
			);
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		wire pv9_a, pv9_b;
		assign pv9_a = pv9_mid[gbg / 4];
		assign pv9_b = pv9_mid[gbg / 4];
		for (gbi = 0; gbi < 4; gbi = gbi + 1) begin : g_pm_lut
			(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'hCA)) u_mk (
				.I0(r_bmask[gbi]), .I1(pipe_mask[9][gbi]), .I2(pv9_a), .O(pre_mask_g[gbg][gbi])
			);
			(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'hCA)) u_en (
				.I0(r_bent[gbi]), .I1(pipe_ent[9][gbi]), .I2(pv9_a), .O(pre_ent_g[gbg][gbi])
			);
		end
		for (gbi = 0; gbi < 4 * LINE_SHIFT; gbi = gbi + 1) begin : g_so_lut
			(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'hCA)) u_so (
				.I0(r_bsoff[gbi]), .I1(pipe_soff[9][gbi]), .I2((gbi < 8) ? pv9_a : pv9_b), .O(pre_soff_g[gbg][gbi])
			);
		end
		for (gbi = 0; gbi < 4; gbi = gbi + 1) begin : g_lm_lut
			(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'hCA)) u_lm (
				.I0(r_blm[gbi]), .I1(pipe_lm[9][gbi]), .I2(pv9_b), .O(lm_g[gbi])
			);
		end
`else
		localparam integer Q_B = gbg / Q_DIV;
		assign pre_mask_g[gbg] = pv9_pre_r[5*gbg + 0] ? pmask9_q[Q_B] : r_bmask_q[Q_B];
		assign pre_ent_g[gbg]  = pv9_pre_r[5*gbg + 0] ? pent9_q[Q_B]  : r_bent_q[Q_B];
		assign pre_soff_g[gbg][7:0]   = pv9_pre_r[5*gbg + 1] ? psoff9_q[Q_B][7:0]   : r_bsoff_q[Q_B][7:0];
		assign pre_soff_g[gbg][15:8]  = pv9_pre_r[5*gbg + 2] ? psoff9_q[Q_B][15:8]  : r_bsoff_q[Q_B][15:8];
		assign pre_soff_g[gbg][4*LINE_SHIFT-1:16] = pv9_pre_r[5*gbg + 3] ? psoff9_q[Q_B][4*LINE_SHIFT-1:16] : r_bsoff_q[Q_B][4*LINE_SHIFT-1:16];
		assign lm_g            = pv9_pre_r[5*gbg + 4] ? plm9_q[Q_B]   : r_blm_q[Q_B];
		assign pre_lm_g_b[gbg] = pv9_pre_r[5*gbg + 4] ? plm9_q[Q_B]   : r_blm_q[Q_B];
`endif
		assign pre_lm_g[gbg] = lm_g;
	end
	endgenerate

`ifdef SYNTH_KINTEX7
	wire [3:0] pre_lm_byte [0:LINE_BYTES-1];
	generate
	for (gb = 0; gb < LINE_BYTES; gb = gb + 1) begin : g_plm_b
		localparam integer G_B = gb / 4;
		assign pre_lm_byte[gb] = ((gb % 4) < 2) ? pre_lm_g[G_B] : pre_lm_g_b[G_B];
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [3:0] pre_lm_byte [0:LINE_BYTES-1];
	generate
	for (gb = 0; gb < LINE_BYTES; gb = gb + 1) begin : g_plm_b
		localparam integer G_B = gb / 4;
		for (gbi = 0; gbi < 4; gbi = gbi + 1) begin : g_plmb
			assign pre_lm_byte[gb][gbi] = pre_lm_g[G_B][gbi];
		end
	end
	endgenerate
`endif

	wire [LINE_BYTES-1:0] pre_wr0_en_w, pre_wr1_en_w;
	wire [2*LINE_BYTES-1:0] pre_wr0_sel_w, pre_wr1_sel_w;
	generate
	for (gb = 0; gb < LINE_BYTES; gb = gb + 1) begin : g_pre_dec
		localparam integer G_B = gb / 4;
		localparam [LINE_SHIFT-1:0] B_OFF = gb;
		wire [3:0] mk_g = pre_mask_g[G_B];
		wire [4*LINE_SHIFT-1:0] so_g = pre_soff_g[G_B];
		wire [3:0] en_g = pre_ent_g[G_B];
`ifdef SYNTH_KINTEX7
		wire [3:0] lm_v = pre_lm_byte[gb];
`elsif SYNTH_KINTEX_ULTRASCALE
		wire [3:0] lm_v = pre_lm_byte[gb];
`else
		wire [3:0] lm_v = ((gb % 4) < 2) ? pre_lm_g[G_B] : pre_lm_g_b[G_B];
`endif

		wire [LINE_SHIFT-1:0] so0 = so_g[0 +: LINE_SHIFT];
		wire [LINE_SHIFT-1:0] so1 = so_g[LINE_SHIFT +: LINE_SHIFT];
		wire [LINE_SHIFT-1:0] so2 = so_g[2*LINE_SHIFT +: LINE_SHIFT];
		wire [LINE_SHIFT-1:0] so3 = so_g[3*LINE_SHIFT +: LINE_SHIFT];

		(* keep = "true" *) wire m0_a = (so0[LINE_SHIFT-1:4] == B_OFF[LINE_SHIFT-1:4]) &&
			(B_OFF[2] ? (lm_v[2] ||  so0[2]) : (lm_v[2] || !so0[2])) &&
			(B_OFF[3] ? (lm_v[3] ||  so0[3]) : (lm_v[3] || !so0[3]));
		(* keep = "true" *) wire m0_b = mk_g[0] &&
			(B_OFF[0] ? (lm_v[0] ||  so0[0]) : (lm_v[0] || !so0[0])) &&
			(B_OFF[1] ? (lm_v[1] ||  so0[1]) : (lm_v[1] || !so0[1]));
		(* keep = "true" *) wire m1_a = (so1[LINE_SHIFT-1:4] == B_OFF[LINE_SHIFT-1:4]) &&
			(B_OFF[2] ? (lm_v[2] ||  so1[2]) : (lm_v[2] || !so1[2])) &&
			(B_OFF[3] ? (lm_v[3] ||  so1[3]) : (lm_v[3] || !so1[3]));
		(* keep = "true" *) wire m1_b = mk_g[1] &&
			(B_OFF[0] ? (lm_v[0] ||  so1[0]) : (lm_v[0] || !so1[0])) &&
			(B_OFF[1] ? (lm_v[1] ||  so1[1]) : (lm_v[1] || !so1[1]));
		(* keep = "true" *) wire m2_a = (so2[LINE_SHIFT-1:4] == B_OFF[LINE_SHIFT-1:4]) &&
			(B_OFF[2] ? (lm_v[2] ||  so2[2]) : (lm_v[2] || !so2[2])) &&
			(B_OFF[3] ? (lm_v[3] ||  so2[3]) : (lm_v[3] || !so2[3]));
		(* keep = "true" *) wire m2_b = mk_g[2] &&
			(B_OFF[0] ? (lm_v[0] ||  so2[0]) : (lm_v[0] || !so2[0])) &&
			(B_OFF[1] ? (lm_v[1] ||  so2[1]) : (lm_v[1] || !so2[1]));
		(* keep = "true" *) wire m3_a = (so3[LINE_SHIFT-1:4] == B_OFF[LINE_SHIFT-1:4]) &&
			(B_OFF[2] ? (lm_v[2] ||  so3[2]) : (lm_v[2] || !so3[2])) &&
			(B_OFF[3] ? (lm_v[3] ||  so3[3]) : (lm_v[3] || !so3[3]));
		(* keep = "true" *) wire m3_b = mk_g[3] &&
			(B_OFF[0] ? (lm_v[0] ||  so3[0]) : (lm_v[0] || !so3[0])) &&
			(B_OFF[1] ? (lm_v[1] ||  so3[1]) : (lm_v[1] || !so3[1]));

		wire m0 = m0_a && m0_b;
		wire m1 = m1_a && m1_b;
		wire m2 = m2_a && m2_b;
		wire m3 = m3_a && m3_b;

		(* keep = "true" *) wire w0_0 = m0 && !en_g[0];
		(* keep = "true" *) wire w0_1 = m1 && !en_g[1];
		(* keep = "true" *) wire w0_2 = m2 && !en_g[2];
		(* keep = "true" *) wire w0_3 = m3 && !en_g[3];

		(* keep = "true" *) wire w1_0 = m0 && en_g[0];
		(* keep = "true" *) wire w1_1 = m1 && en_g[1];
		(* keep = "true" *) wire w1_2 = m2 && en_g[2];
		(* keep = "true" *) wire w1_3 = m3 && en_g[3];

		assign pre_wr0_en_w[gb] = w0_0 | w0_1 | w0_2 | w0_3;
		assign pre_wr1_en_w[gb] = w1_0 | w1_1 | w1_2 | w1_3;

		assign pre_wr0_sel_w[2*gb + 1] = w0_3 || w0_2;
		assign pre_wr0_sel_w[2*gb + 0] = w0_3 || (!w0_2 && w0_1);
		assign pre_wr1_sel_w[2*gb + 1] = w1_3 || w1_2;
		assign pre_wr1_sel_w[2*gb + 0] = w1_3 || (!w1_2 && w1_1);
	end
	endgenerate

	reg [LINE_BYTES-1:0] pre_wr0_en, pre_wr1_en;
	reg [2*LINE_BYTES-1:0] pre_wr0_sel, pre_wr1_sel;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) reg [1:0] pre_u8_sel_rep [0:31];
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) reg [1:0] pre_u8_sel_rep [0:31];
`else
	(* keep = "true", dont_touch = "true" *) reg [1:0] pre_u8_sel_rep [0:127];
`endif

	/* Stage B: 2-LUT-level slot byte mux and per-byte cache line mux (fanout <= 16) */
	wire use_stream_res = pipe_v[10] && b_rvalid;
	(* keep = "true" *) wire [127:0] m_raw [0:3];
	generate
	for (gb = 0; gb < 4; gb = gb + 1) begin : g_rep_gen
		genvar gq;
`ifdef SYNTH_KINTEX7
		wire [7:0] bp0_lo, bp0_hi;
		for (gq = 0; gq < 8; gq = gq + 1) begin : g_bp0_buf
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bp0l (.I0(b_pix[32 * gb + gq]), .O(bp0_lo[gq]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bp0h (.I0(b_pix[32 * gb + gq]), .O(bp0_hi[gq]));
		end
`endif
		for (gq = 0; gq < 16; gq = gq + 1) begin : g_m_slice
`ifdef SYNTH_KINTEX7
			wire [1:0] u8_sel = pre_u8_sel_rep[8 * gb + (gq / 2)];
			wire [7:0] bp0_q = (gq < 8) ? bp0_lo : bp0_hi;
			assign m_raw[gb][8 * gq +: 8] =
				(u8_sel == 2'd3) ? (((gq % 4) == 0) ? bp0_q : b_pix[32 * gb + 8 * (gq % 4) +: 8]) :
				(u8_sel == 2'd2) ? (((gq % 2) == 0) ? bp0_q : b_pix[32 * gb + 8 * (gq % 2) +: 8]) :
				(u8_sel == 2'd1) ? bp0_q :
				                   p_res[128 * gb + 8 * gq +: 8];
`elsif SYNTH_KINTEX_ULTRASCALE
			wire [1:0] u8_sel = pre_u8_sel_rep[8 * gb + (gq / 2)];
			assign m_raw[gb][8 * gq +: 8] =
				(u8_sel == 2'd3) ? b_pix[32 * gb + 8 * (gq % 4) +: 8] :
				(u8_sel == 2'd2) ? b_pix[32 * gb + 8 * (gq % 2) +: 8] :
				(u8_sel == 2'd1) ? b_pix[32 * gb +: 8] :
				                   p_res[128 * gb + 8 * gq +: 8];
`else
			wire [1:0] u8_sel_lo = pre_u8_sel_rep[32 * gb + 2 * gq + 0];
			wire [1:0] u8_sel_hi = pre_u8_sel_rep[32 * gb + 2 * gq + 1];
			wire [3:0] bp_lo =
				((gq % 4) == 0) ? b_pix[32 * gb + 0  +: 4] :
				((gq % 4) == 1) ? (u8_sel_lo[1] ? b_pix[32 * gb + 8  +: 4] : b_pix[32 * gb + 0 +: 4]) :
				((gq % 4) == 2) ? ((u8_sel_lo == 2'd3) ? b_pix[32 * gb + 16 +: 4] : b_pix[32 * gb + 0 +: 4]) :
				                  ((u8_sel_lo == 2'd3) ? b_pix[32 * gb + 24 +: 4] : (u8_sel_lo[1] ? b_pix[32 * gb + 8 +: 4] : b_pix[32 * gb + 0 +: 4]));
			wire [3:0] bp_hi =
				((gq % 4) == 0) ? b_pix[32 * gb + 4  +: 4] :
				((gq % 4) == 1) ? (u8_sel_hi[1] ? b_pix[32 * gb + 12 +: 4] : b_pix[32 * gb + 4 +: 4]) :
				((gq % 4) == 2) ? ((u8_sel_hi == 2'd3) ? b_pix[32 * gb + 20 +: 4] : b_pix[32 * gb + 4 +: 4]) :
				                  ((u8_sel_hi == 2'd3) ? b_pix[32 * gb + 28 +: 4] : (u8_sel_hi[1] ? b_pix[32 * gb + 12 +: 4] : b_pix[32 * gb + 4 +: 4]));
			assign m_raw[gb][8 * gq + 0 +: 4] = (u8_sel_lo != 2'd0) ? bp_lo : p_res[128 * gb + 8 * gq + 0 +: 4];
			assign m_raw[gb][8 * gq + 4 +: 4] = (u8_sel_hi != 2'd0) ? bp_hi : p_res[128 * gb + 8 * gq + 4 +: 4];
`endif
		end
	end
	endgenerate

	wire [LINE_BYTES*8-1:0] wdata0_pre_comb, wdata1_pre_comb;
	generate
	for (gb = 0; gb < LINE_BYTES; gb = gb + 1) begin : g_wdata_pre
		wire [1:0] s0 = pre_wr0_sel[2 * gb +: 2];
		wire [1:0] s1 = pre_wr1_sel[2 * gb +: 2];
		assign wdata0_pre_comb[8 * gb +: 8] = m_raw[s0][8 * (gb % 16) +: 8];
		assign wdata1_pre_comb[8 * gb +: 8] = m_raw[s1][8 * (gb % 16) +: 8];
	end
	endgenerate

	reg [LINE_BYTES-1:0] commit_wr0_en, commit_wr1_en;
	reg [LINE_BYTES*8-1:0] commit_wdata0, commit_wdata1;
	(* max_fanout = 16 *) reg [1:0] g_fsm;
	wire [1:0] p_multi_b;
	wire [1:0] p_xsh_b [0:3];
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pmb0 (.I0(p_multi), .O(p_multi_b[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pmb1 (.I0(p_multi), .O(p_multi_b[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_px00 (.I0(p_xsh[0]), .O(p_xsh_b[0][0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_px01 (.I0(p_xsh[1]), .O(p_xsh_b[0][1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_px10 (.I0(p_xsh[0]), .O(p_xsh_b[1][0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_px11 (.I0(p_xsh[1]), .O(p_xsh_b[1][1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_px20 (.I0(p_xsh[0]), .O(p_xsh_b[2][0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_px21 (.I0(p_xsh[1]), .O(p_xsh_b[2][1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_px30 (.I0(p_xsh[0]), .O(p_xsh_b[3][0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_px31 (.I0(p_xsh[1]), .O(p_xsh_b[3][1]));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign p_multi_b[0] = p_multi;
	assign p_multi_b[1] = p_multi;
	assign p_xsh_b[0][0] = p_xsh[0];
	assign p_xsh_b[0][1] = p_xsh[1];
	assign p_xsh_b[1][0] = p_xsh[0];
	assign p_xsh_b[1][1] = p_xsh[1];
	assign p_xsh_b[2][0] = p_xsh[0];
	assign p_xsh_b[2][1] = p_xsh[1];
	assign p_xsh_b[3][0] = p_xsh[0];
	assign p_xsh_b[3][1] = p_xsh[1];
`else
	assign p_multi_b = {2{p_multi}};
	assign p_xsh_b[0] = p_xsh[1:0];
	assign p_xsh_b[1] = p_xsh[1:0];
	assign p_xsh_b[2] = p_xsh[1:0];
	assign p_xsh_b[3] = p_xsh[1:0];
`endif

	task next_row;
		begin
			if (p_multi_b[0] && j != p_nl) begin
				j <= j1;
				j_wpix <= j1;
			end else if (!r) begin
				r <= 1'b1;
				j <= 2'd0;
				j_wpix <= 2'd0;
			end else if (p_multi_b[0]) begin
				r <= 1'b0;
				j <= 2'd0;
				j_wpix <= 2'd0;
				g <= 2'd0;
				g_fsm <= 2'd0;
			end else begin
				g <= 2'd0;
				g_fsm <= 2'd0;
			end
		end
	endtask

	task line_in;
		begin
			if (p_multi_b[0]) begin
				g <= 2'd0;
				g_fsm <= 2'd0;
			end else begin
				r <= 1'b1;
				g <= 2'd0;
				g_fsm <= 2'd0;
			end
		end
	endtask

	task pass_done;
		begin
			if (!p_multi_b[1] && g_fsm != p_np) begin
				g <= g1;
				g_fsm <= g1;
			end else if (!p_multi_b[1]) begin
				r <= 1'b0;
				j <= 2'd0;
				g <= 2'd0;
				g_fsm <= 2'd0;
			end else begin
				next_row;
			end
		end
	endtask

	integer l, b_idx, ps_i;
`ifdef SYNTH_KINTEX7
	wire latch_pre_en = pipe_v[9] || (st == S_BWAIT && !bwait_d1);
	wire latch_commit_en = (pipe_v[10] && b_rvalid) || (st == S_BWAIT && p_ready);
`elsif SYNTH_KINTEX_ULTRASCALE
	wire latch_pre_en = pipe_v[9] || (st == S_BWAIT && !bwait_d1);
	wire latch_commit_en = (pipe_v[10] && b_rvalid) || (st == S_BWAIT && p_ready);
`else
	wire latch_pre_en = pipe_v[9] || (r_st_bwait && !bwait_d1);
	wire latch_commit_en = (pipe_v[10] && b_rvalid) || (r_st_bwait && p_ready);
`endif

	/* Buffered enables for high-fanout data registers */
	wire fill_done_w = r_st_fill && (!r_row_read_fill || (!req_valid && wait_rsp && rsp_valid));
	wire fill_we0_w = fill_done_w && !r_fill;
	wire fill_we1_w = fill_done_w && r_fill;
	wire req_wr_go_w = (r_st_look && !r_look_hit && r_edirty_nz) || (r_st_flush && r_edirty_nz);
	wire req_rd_go_w = (r_st_look && !r_look_hit && !r_edirty_nz && r_row_read) ||
	                   (r_st_evw && !req_valid && !wait_rsp && r_row_read);
	wire req_go_w = req_wr_go_w || req_rd_go_w;
`ifdef SYNTH_KINTEX7
	wire req_go_wr_b;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rgwrb (.I0(req_go_w), .O(req_go_wr_b));
`endif
`ifdef SYNTH_KINTEX7
	wire en_s_blend_go = (st == S_BLEND) && !r_pmask_z;
	/* Rule 1 fix: color/xy/mask are only read when st != S_IDLE, so latch whenever is_idle_reg && s1_v (1 LUT) */
	wire en_s_idle_miss = idle_grp[10] && s1_v;
	wire en_s_row_w = (st == S_ROW);
	wire en_cur_rb_w = (st == S_ROW_WAIT6) || (st == S_ROW_PREP2);
	wire en_bprep2_w = (st == S_BLEND_PREP2) && !r_bl_multi && (g_fsm == 2'd0);
	wire ed_clr_evw_flw = ((st == S_EVW) || (st == S_FLW)) && !req_valid && !wait_rsp;
	wire ed0_clr_w = rst_sync || fill_we0_w || (ed_clr_evw_flw && !r);
	wire ed1_clr_w = rst_sync || fill_we1_w || (ed_clr_evw_flw && r);
`elsif SYNTH_KINTEX_ULTRASCALE
	wire en_s_blend_go = (st == S_BLEND) && !r_pmask_z;
	/* Rule 1 fix: color/xy/mask are only read when st != S_IDLE, so latch whenever is_idle_reg && s1_v (1 LUT) */
	wire en_s_idle_miss = idle_grp[10] && s1_v;
	wire en_s_row_w = (st == S_ROW);
	wire en_cur_rb_w = (st == S_ROW_WAIT6) || (st == S_ROW_PREP2);
	wire en_bprep2_w = (st == S_BLEND_PREP2) && !r_bl_multi && (g_fsm == 2'd0);
	wire ed_clr_evw_flw = ((st == S_EVW) || (st == S_FLW)) && !req_valid && !wait_rsp;
	wire ed0_clr_w = rst_sync || fill_we0_w || (ed_clr_evw_flw && !r);
	wire ed1_clr_w = rst_sync || fill_we1_w || (ed_clr_evw_flw && r);
`else
	wire en_s_blend_go = r_st_blend && !r_pmask_z;
	wire en_s_idle_miss = idle_grp_r[10] && s1_v;
	wire en_s_row_w = r_st_row;
	wire en_cur_rb_w = r_st_rw6 || r_st_rp2;
	wire en_bprep2_w = r_st_bp2 && !r_bl_multi && (g_fsm == 2'd0);
	wire ed_clr_evw_flw = (r_st_evw || r_st_flw) && !req_valid && !wait_rsp;
	wire ed0_clr_w = fill_we0_w || (ed_clr_evw_flw && !r);
	wire ed1_clr_w = fill_we1_w || (ed_clr_evw_flw && r);
`endif

	localparam integer N_BE16  = LINE_BYTES / 16;
	localparam integer N_SEL16 = LINE_BYTES / 8;
	localparam integer N_LCE   = 2 * N_PRED + 2 * N_BE16 + 1;
	localparam integer N_LPE   = 2 * N_BE16 + 2 * N_SEL16 + 4;
	localparam integer N_RGO   = N_BE16 + 2;
	localparam integer N_RWR   = N_BE16 + 2;

	wire [1:0] en_s_row_buf, en_crb_buf, etag0_we_buf, etag1_we_buf;
	wire [1:0] crb_w5_buf, crb_r_buf;
	wire en_crb_buf_2, crb_w5_buf_2, crb_r_buf_2;
	wire [5:0] en_bp2_leaf;
	wire [N_BE16-1:0] ed0_clr_buf, ed1_clr_buf;

`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) reg [N_PRED-1:0] r_wdata_ce_r;
	wire [1:0] fill_we0_mid, fill_we1_mid;
	wire [N_PRED-1:0] fill_we0_leaf, fill_we1_leaf;
	(* keep = "true", dont_touch = "true" *) wire fw0_m0 = r_st_fill && (!r_row_read_fill || (!req_valid && wait_rsp && rsp_valid)) && !r_fill;
	(* keep = "true", dont_touch = "true" *) wire fw0_m1 = r_st_fill && (!r_row_read_fill || (!req_valid && wait_rsp && rsp_valid)) && !r_fill;
	(* keep = "true", dont_touch = "true" *) wire fw1_m0 = r_st_fill && (!r_row_read_fill || (!req_valid && wait_rsp && rsp_valid)) && r_fill;
	(* keep = "true", dont_touch = "true" *) wire fw1_m1 = r_st_fill && (!r_row_read_fill || (!req_valid && wait_rsp && rsp_valid)) && r_fill;
	assign fill_we0_mid = {fw0_m1, fw0_m0};
	assign fill_we1_mid = {fw1_m1, fw1_m0};

	wire [2:0] lce_mid;
	wire [N_LCE-1:0] lce_leaf;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_lcem0 (.I0(latch_commit_en), .O(lce_mid[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_lcem1 (.I0(latch_commit_en), .O(lce_mid[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_lcem2 (.I0(latch_commit_en), .O(lce_mid[2]));

	wire [1:0] lpe_mid;
	wire [N_LPE-1:0] lpe_leaf;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_lpem0 (.I0(latch_pre_en), .O(lpe_mid[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_lpem1 (.I0(latch_pre_en), .O(lpe_mid[1]));

	wire [1:0] r_wdata_mid;
	wire [N_RGO-1:0] req_go_leaf;
	wire [N_PRED-1:0] r_wdata_leaf;
	wire [N_RWR-1:0] req_wr_leaf;
	wire [N_BE16-1:0] req_rd_leaf;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rwm0 (.I0(r), .O(r_wdata_mid[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rwm1 (.I0(r), .O(r_wdata_mid[1]));

	wire [2:0] ebl_mid, eid_mid;
	wire [41:0] ebl_leaf;
	wire [35:0] eid_leaf;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_eblm0 (.I0(en_s_blend_go), .O(ebl_mid[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_eblm1 (.I0(en_s_blend_go), .O(ebl_mid[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_eblm2 (.I0(en_s_blend_go), .O(ebl_mid[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_eidm0 (.I0(en_s_idle_miss), .O(eid_mid[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_eidm1 (.I0(en_s_idle_miss), .O(eid_mid[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_eidm2 (.I0(en_s_idle_miss), .O(eid_mid[2]));

	wire is_w5_raw = (st == S_ROW_WAIT6);
	wire [8:0] str_ce_leaf;
	wire do_stream_drep, do_stream_bdst, do_stream_pv;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dstrd (.I0(do_stream), .O(do_stream_drep));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dstrb (.I0(do_stream), .O(do_stream_bdst));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dstrp (.I0(do_stream), .O(do_stream_pv));
	for (gb = 0; gb < 9; gb = gb + 1) begin : g_str_ce
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_strce (.I0(do_stream), .O(str_ce_leaf[gb]));
	end
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_crb2   (.I0(en_cur_rb_w), .O(en_crb_buf_2));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_crbw52 (.I0(is_w5_raw),   .O(crb_w5_buf_2));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_crbr2  (.I0(r),           .O(crb_r_buf_2));
	generate
	for (gb = 0; gb < 2; gb = gb + 1) begin : g_row_ce_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_srow  (.I0(en_s_row_w),  .O(en_s_row_buf[gb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_crb   (.I0(en_cur_rb_w), .O(en_crb_buf[gb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_crbw5 (.I0(is_w5_raw),   .O(crb_w5_buf[gb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_crbr  (.I0(r),           .O(crb_r_buf[gb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_et0   (.I0(fill_we0_w),  .O(etag0_we_buf[gb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_et1   (.I0(fill_we1_w),  .O(etag1_we_buf[gb]));
	end
	for (gb = 0; gb < 6; gb = gb + 1) begin : g_bp2_ce_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bp2 (.I0(en_bprep2_w), .O(en_bp2_leaf[gb]));
	end
	for (gb = 0; gb < N_BE16; gb = gb + 1) begin : g_edclr_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_edc0 (.I0(ed0_clr_w), .O(ed0_clr_buf[gb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_edc1 (.I0(ed1_clr_w), .O(ed1_clr_buf[gb]));
	end
	for (gb = 0; gb < N_PRED; gb = gb + 1) begin : g_fill_we_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fw0l (.I0(fill_we0_mid[gb / (N_PRED / 2)]), .O(fill_we0_leaf[gb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fw1l (.I0(fill_we1_mid[gb / (N_PRED / 2)]), .O(fill_we1_leaf[gb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rwl  (.I0(r_wdata_mid[gb / (N_PRED / 2)]),  .O(r_wdata_leaf[gb]));
	end
	for (gb = 0; gb < N_LCE; gb = gb + 1) begin : g_lce_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_lcel (.I0(lce_mid[(gb * 3) / N_LCE]), .O(lce_leaf[gb]));
	end
	for (gb = 0; gb < N_LPE; gb = gb + 1) begin : g_lpe_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_lpel (.I0(lpe_mid[gb / (N_LPE / 2)]), .O(lpe_leaf[gb]));
	end
	for (gb = 0; gb < N_RGO; gb = gb + 1) begin : g_req_go_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rgl (.I0(req_go_w), .O(req_go_leaf[gb]));
	end
	for (gb = 0; gb < N_RWR; gb = gb + 1) begin : g_req_wr_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rwl (.I0(req_wr_go_w), .O(req_wr_leaf[gb]));
	end
	for (gb = 0; gb < N_BE16; gb = gb + 1) begin : g_req_rd_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rrl (.I0(req_rd_go_w), .O(req_rd_leaf[gb]));
	end
	for (gb = 0; gb < 42; gb = gb + 1) begin : g_ebl_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ebll (.I0(ebl_mid[gb / 14]), .O(ebl_leaf[gb]));
	end
	for (gb = 0; gb < 36; gb = gb + 1) begin : g_eid_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_eidl (.I0(eid_mid[gb / 12]), .O(eid_leaf[gb]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true" *) reg [N_PRED-1:0] r_wdata_ce_r;
	wire [1:0] fill_we0_mid, fill_we1_mid;
	wire [N_PRED-1:0] fill_we0_leaf, fill_we1_leaf;
	assign fill_we0_mid[0] = fill_we0_w;
	assign fill_we0_mid[1] = fill_we0_w;
	assign fill_we1_mid[0] = fill_we1_w;
	assign fill_we1_mid[1] = fill_we1_w;

	wire [2:0] lce_mid;
	wire [N_LCE-1:0] lce_leaf;
	assign lce_mid[0] = latch_commit_en;
	assign lce_mid[1] = latch_commit_en;
	assign lce_mid[2] = latch_commit_en;

	wire [1:0] lpe_mid;
	wire [N_LPE-1:0] lpe_leaf;
	assign lpe_mid[0] = latch_pre_en;
	assign lpe_mid[1] = latch_pre_en;

	wire [1:0] req_go_mid, r_wdata_mid;
	wire [N_RGO-1:0] req_go_leaf;
	wire [N_PRED-1:0] r_wdata_leaf;
	wire [N_RWR-1:0] req_wr_leaf;
	wire [N_BE16-1:0] req_rd_leaf;
	assign req_go_mid[0] = req_go_w;
	assign req_go_mid[1] = req_go_w;
	assign r_wdata_mid[0] = r;
	assign r_wdata_mid[1] = r;

	wire [2:0] ebl_mid, eid_mid;
	wire [41:0] ebl_leaf;
	wire [35:0] eid_leaf;
	assign ebl_mid[0] = en_s_blend_go;
	assign ebl_mid[1] = en_s_blend_go;
	assign ebl_mid[2] = en_s_blend_go;
	assign eid_mid[0] = en_s_idle_miss;
	assign eid_mid[1] = en_s_idle_miss;
	assign eid_mid[2] = en_s_idle_miss;

	wire is_w5_raw = (st == S_ROW_WAIT6);
	wire [8:0] str_ce_leaf;
	wire do_stream_drep, do_stream_bdst, do_stream_pv;
	assign do_stream_drep = do_stream;
	assign do_stream_bdst = do_stream;
	assign do_stream_pv = do_stream;
	for (gb = 0; gb < 9; gb = gb + 1) begin : g_str_ce
		assign str_ce_leaf[gb] = do_stream;
	end
	assign en_crb_buf_2 = en_cur_rb_w;
	assign crb_w5_buf_2 = is_w5_raw;
	assign crb_r_buf_2  = r;
	generate
	for (gb = 0; gb < 2; gb = gb + 1) begin : g_row_ce_buf
		assign en_s_row_buf[gb] = en_s_row_w;
		assign en_crb_buf[gb] = en_cur_rb_w;
		assign crb_w5_buf[gb] = is_w5_raw;
		assign crb_r_buf[gb] = r;
		assign etag0_we_buf[gb] = fill_we0_w;
		assign etag1_we_buf[gb] = fill_we1_w;
	end
	for (gb = 0; gb < 6; gb = gb + 1) begin : g_bp2_ce_buf
		assign en_bp2_leaf[gb] = en_bprep2_w;
	end
	for (gb = 0; gb < N_BE16; gb = gb + 1) begin : g_edclr_buf
		assign ed0_clr_buf[gb] = ed0_clr_w;
		assign ed1_clr_buf[gb] = ed1_clr_w;
	end
	for (gb = 0; gb < N_PRED; gb = gb + 1) begin : g_fill_we_leaf
		assign fill_we0_leaf[gb] = fill_we0_mid[gb / (N_PRED / 2)];
		assign fill_we1_leaf[gb] = fill_we1_mid[gb / (N_PRED / 2)];
		assign r_wdata_leaf[gb] = r_wdata_mid[gb / (N_PRED / 2)];
	end
	for (gb = 0; gb < N_LCE; gb = gb + 1) begin : g_lce_leaf
		assign lce_leaf[gb] = lce_mid[(gb * 3) / N_LCE];
	end
	for (gb = 0; gb < N_LPE; gb = gb + 1) begin : g_lpe_leaf
		assign lpe_leaf[gb] = lpe_mid[gb / (N_LPE / 2)];
	end
	for (gb = 0; gb < N_RGO; gb = gb + 1) begin : g_req_go_leaf
		assign req_go_leaf[gb] = req_go_mid[gb / (N_RGO / 2)];
	end
	for (gb = 0; gb < N_RWR; gb = gb + 1) begin : g_req_wr_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rwl (.I0(req_wr_go_w), .O(req_wr_leaf[gb]));
	end
	for (gb = 0; gb < N_BE16; gb = gb + 1) begin : g_req_rd_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rrl (.I0(req_rd_go_w), .O(req_rd_leaf[gb]));
	end
	for (gb = 0; gb < 42; gb = gb + 1) begin : g_ebl_leaf
		assign ebl_leaf[gb] = ebl_mid[gb / 14];
	end
	for (gb = 0; gb < 36; gb = gb + 1) begin : g_eid_leaf
		assign eid_leaf[gb] = eid_mid[gb / 12];
	end
	endgenerate
`else
	localparam integer N_BE8   = LINE_BYTES / 8;
	localparam integer N_SEL8  = LINE_BYTES / 4;
	localparam integer N_NIB   = LINE_BYTES * 2;
	localparam integer N_FW    = (N_NIB + 7) / 8 + 1;
	localparam integer N_LPE_A = 2 * N_BE8 + 2 * N_SEL8 + 22;
	localparam integer N_CW_A  = 2 * N_NIB + 2 * N_BE8;
	localparam integer N_LPE_P = (N_LPE_A + 9) / 10;
	localparam integer N_CW_P  = (N_CW_A + 9) / 10;
	(* keep = "true", dont_touch = "true" *) reg [N_NIB-1:0] r_wdata_ce_r;
	(* keep = "true", dont_touch = "true" *) reg [N_FW-1:0] r_st_fill_fw;
	(* keep = "true", dont_touch = "true" *) reg [3:0] wait_rsp_fw, req_valid_fw;
	(* keep = "true", dont_touch = "true" *) reg [N_FW-1:0] r_row_read_fw;
	(* keep = "true", dont_touch = "true" *) reg [N_NIB-1:0] r_fill_fw0, r_fill_fw1;
	(* keep = "true", dont_touch = "true" *) reg [2*N_BE16-1:0] r_fill_edclr, r_edclr_r;
	(* keep = "true", dont_touch = "true" *) reg [N_NIB-1:0] r_wdata_r;
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_st_blend_ebl;
	(* keep = "true", dont_touch = "true" *) reg [9:0] r_pmask_z_ebl;
	(* keep = "true", dont_touch = "true" *) reg r_st_bp2_pz;
	(* keep = "true", dont_touch = "true" *) reg [N_LPE_P-1:0] pv9_lpe;
	(* keep = "true", dont_touch = "true" *) reg [9:0] r_st_bwait_lpe, bwait_d1_lpe;
	(* keep = "true", dont_touch = "true" *) reg [N_CW_P-1:0] pv10_cw;
	(* keep = "true", dont_touch = "true" *) reg [9:0] bwait_cw;
	(* keep = "true", dont_touch = "true" *) reg [2*N_BE16-1:0] commit_v_rep_a;
	(* keep = "true", dont_touch = "true" *) reg [LINE_BYTES-1:0] commit_wr0_raw, commit_wr1_raw;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_st_rw6_crb, r_st_rp2_crb, r_st_row_addr;
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_st_rw6_sel, r_crb_r_a;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_st_bp2_bp, r_bl_multi_bp;
	(* keep = "true", dont_touch = "true" *) reg [1:0] g_fsm_bp [0:3];
	(* keep = "true", dont_touch = "true" *) reg [1:0] cached_xsh_p1 [0:7];
	(* keep = "true", dont_touch = "true" *) reg [2:0] r_st_bp1_c, r_st_bp2_c, r_st_bwait_c;
	(* keep = "true", dont_touch = "true" *) reg [6:0] r_st_blend_xsh;
	(* keep = "true", dont_touch = "true" *) reg [6:0] r_st_look_rw, r_look_hit_rw, r_edirty_nz_rw, r_st_flush_rw, r_row_read_rw;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_st_fill_et, r_row_read_et, r_fill_et;

	wire [N_FW-1:0] fill_done_fw;
	wire [N_NIB-1:0] fill_we0_leaf, fill_we1_leaf;
	wire [N_NIB-1:0] r_wdata_leaf = r_wdata_r;
	wire [N_BE16-1:0] ed0_clr_leaf, ed1_clr_leaf;
	wire [70:0] ebl_leaf;
	wire [48:0] eid_leaf;
	wire [N_LPE_A-1:0] lpe_leaf;
	wire [N_CW_A-1:0] cw_leaf;
	wire [6:0] req_go_a, req_wr_a;
	wire [N_RGO-1:0] req_go_leaf = {N_RGO{1'b0}};
	wire [N_RWR-1:0] req_wr_leaf = {N_RWR{1'b0}};
	wire [LINE_BYTES-1:0] cw0_en_w, cw1_en_w;
	wire [7:0] en_bp2_leaf_a;

	assign en_s_row_buf = {2{en_s_row_w}};
	assign en_crb_buf_2 = en_cur_rb_w;
	assign crb_w5_buf_2 = r_st_rw6;
	assign crb_r_buf_2  = r;
	assign en_crb_buf = {2{en_cur_rb_w}};
	assign crb_w5_buf = {2{r_st_rw6}};
	assign crb_r_buf  = r_crb_r;
	assign etag0_we_buf[0] = r_st_fill_et[0] && (!r_row_read_et[0] || (!req_valid_fw[0] && wait_rsp_fw[0] && rsp_valid)) && !r_fill_et[0];
	assign etag0_we_buf[1] = r_st_fill_et[1] && (!r_row_read_et[1] || (!req_valid_fw[1] && wait_rsp_fw[1] && rsp_valid)) && !r_fill_et[1];
	assign etag1_we_buf[0] = r_st_fill_et[2] && (!r_row_read_et[2] || (!req_valid_fw[2] && wait_rsp_fw[2] && rsp_valid)) &&  r_fill_et[2];
	assign etag1_we_buf[1] = r_st_fill_et[3] && (!r_row_read_et[3] || (!req_valid_fw[3] && wait_rsp_fw[3] && rsp_valid)) &&  r_fill_et[3];
	assign en_bp2_leaf = 6'd0;
	assign ed0_clr_buf = ed0_clr_leaf;
	assign ed1_clr_buf = ed1_clr_leaf;

	for (gb = 0; gb < 7; gb = gb + 1) begin : g_req_a
		wire wr_g = (r_st_look_rw[gb] && !r_look_hit_rw[gb] && r_edirty_nz_rw[gb]) || (r_st_flush_rw[gb] && r_edirty_nz_rw[gb]);
		wire rd_g = (r_st_look_rw[gb] && !r_look_hit_rw[gb] && !r_edirty_nz_rw[gb] && r_row_read_rw[gb]) ||
		            (r_st_evw && !req_valid_fw[gb % 4] && !wait_rsp_fw[gb % 4] && r_row_read_rw[gb]);
		assign req_wr_a[gb] = wr_g;
		assign req_go_a[gb] = wr_g || rd_g;
	end
	for (gb = 0; gb < 8; gb = gb + 1) begin : g_bp2l_a
		assign en_bp2_leaf_a[gb] = r_st_bp2_bp[gb / 2] && !r_bl_multi_bp[gb / 2] && (g_fsm_bp[gb / 2] == 2'd0);
	end
	for (gb = 0; gb < N_FW; gb = gb + 1) begin : g_fdfw
		assign fill_done_fw[gb] = r_st_fill_fw[gb] && (!r_row_read_fw[gb] || (!req_valid_fw[gb % 4] && wait_rsp_fw[gb % 4] && rsp_valid));
	end
	for (gb = 0; gb < N_NIB; gb = gb + 1) begin : g_fwl
		assign fill_we0_leaf[gb] = fill_done_fw[gb / 8] && !r_fill_fw0[gb];
		assign fill_we1_leaf[gb] = fill_done_fw[gb / 8] &&  r_fill_fw1[gb];
	end
	for (gb = 0; gb < N_BE16; gb = gb + 1) begin : g_edclrl
		assign ed0_clr_leaf[gb] = (fill_done_fw[N_FW - 1] && !r_fill_edclr[gb])          || (ed_clr_evw_flw && !r_edclr_r[gb]);
		assign ed1_clr_leaf[gb] = (fill_done_fw[N_FW - 1] &&  r_fill_edclr[N_BE16 + gb]) || (ed_clr_evw_flw &&  r_edclr_r[N_BE16 + gb]);
	end
	for (gb = 0; gb < 71; gb = gb + 1) begin : g_ebll_a
		assign ebl_leaf[gb] = r_st_blend_ebl[gb / 10] && !r_pmask_z_ebl[gb % 10];
	end
	for (gb = 0; gb < 49; gb = gb + 1) begin : g_eidl_a
		assign eid_leaf[gb] = idle_eid_r[gb % 16] && s1_v_eid[gb / 16];
	end
	for (gb = 0; gb < N_LPE_A; gb = gb + 1) begin : g_lpel_a
		assign lpe_leaf[gb] = pv9_lpe[gb / 10] || (r_st_bwait_lpe[gb % 10] && !bwait_d1_lpe[gb % 10]);
	end
	for (gb = 0; gb < N_CW_A; gb = gb + 1) begin : g_cwl_a
		assign cw_leaf[gb] = pv10_cw[gb / 10] || bwait_cw[gb % 10];
	end
	for (gb = 0; gb < LINE_BYTES; gb = gb + 1) begin : g_cwen_a
		assign cw0_en_w[gb] = commit_v_rep_a[gb / 16]          && commit_wr0_raw[gb];
		assign cw1_en_w[gb] = commit_v_rep_a[N_BE16 + gb / 16] && commit_wr1_raw[gb];
	end
	wire [8:0] str_ce_leaf = 9'd0;
	wire do_stream_drep = do_stream;
	wire do_stream_bdst = do_stream;
	wire do_stream_pv   = do_stream;
	wire [2:0] lce_mid = 3'd0;
	wire [N_LCE-1:0] lce_leaf = {N_LCE{latch_commit_en}};
`endif

	/* Pre-shifted tag_x0/x1 for S_BLEND_PREP2 latch (so compare time needs 0 xsh muxes on bits T_HI:2) */
`ifdef SYNTH_KINTEX7
	wire tag_hi_bad = (p_xsh_b[2] == 2'd0) ? (|tag_x0_r[T_HI:T_HI-1] | |tag_x1_r[T_HI:T_HI-1]) :
	                  (p_xsh_b[2] == 2'd1) ? (tag_x0_r[T_HI] | tag_x1_r[T_HI]) : 1'b0;
	wire [T_HI:0] tag_x0_sh =
		(p_xsh_b[2] == 2'd2) ? tag_x0_r[T_HI:0] :
		(p_xsh_b[2] == 2'd1) ? {tag_x0_r[T_HI-1:0], 1'b0} :
		                       {tag_x0_r[T_HI-2:0], 2'b00};
	wire [T_HI:0] tag_x1_sh =
		(p_xsh_b[3] == 2'd2) ? tag_x1_r[T_HI:0] :
		(p_xsh_b[3] == 2'd1) ? {tag_x1_r[T_HI-1:0], 1'b0} :
		                       {tag_x1_r[T_HI-2:0], 2'b00};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire tag_hi_bad = (p_xsh_b[2] == 2'd0) ? (|tag_x0_r[T_HI:T_HI-1] | |tag_x1_r[T_HI:T_HI-1]) :
	                  (p_xsh_b[2] == 2'd1) ? (tag_x0_r[T_HI] | tag_x1_r[T_HI]) : 1'b0;
	wire [T_HI:0] tag_x0_sh =
		(p_xsh_b[2] == 2'd2) ? tag_x0_r[T_HI:0] :
		(p_xsh_b[2] == 2'd1) ? {tag_x0_r[T_HI-1:0], 1'b0} :
		                       {tag_x0_r[T_HI-2:0], 2'b00};
	wire [T_HI:0] tag_x1_sh =
		(p_xsh_b[3] == 2'd2) ? tag_x1_r[T_HI:0] :
		(p_xsh_b[3] == 2'd1) ? {tag_x1_r[T_HI-1:0], 1'b0} :
		                       {tag_x1_r[T_HI-2:0], 2'b00};
`else
	wire tag_hi_bad = (cached_xsh_p1[4] == 2'd0) ? (|tag_x0_r[T_HI:T_HI-1] | |tag_x1_r[T_HI:T_HI-1]) :
	                  (cached_xsh_p1[4] == 2'd1) ? (tag_x0_r[T_HI] | tag_x1_r[T_HI]) : 1'b0;
	wire [T_HI:0] tag_x0_sh = {
		(cached_xsh_p1[4] == 2'd2) ? tag_x0_r[T_HI:6] :
		(cached_xsh_p1[4] == 2'd1) ? tag_x0_r[T_HI-1:5] :
		                             tag_x0_r[T_HI-2:4],
		(cached_xsh_p1[5] == 2'd2) ? tag_x0_r[5:0] :
		(cached_xsh_p1[5] == 2'd1) ? {tag_x0_r[4:0], 1'b0} :
		                             {tag_x0_r[3:0], 2'b00}
	};
	wire [T_HI:0] tag_x1_sh = {
		(cached_xsh_p1[6] == 2'd2) ? tag_x1_r[T_HI:6] :
		(cached_xsh_p1[6] == 2'd1) ? tag_x1_r[T_HI-1:5] :
		                             tag_x1_r[T_HI-2:4],
		(cached_xsh_p1[7] == 2'd2) ? tag_x1_r[5:0] :
		(cached_xsh_p1[7] == 2'd1) ? {tag_x1_r[4:0], 1'b0} :
		                             {tag_x1_r[3:0], 2'b00}
	};
`endif
	wire [12:0] tag_x0_prep = (LINE_SHIFT == 5) ?
		{tag_hi_bad ? 1'b1 : tag_x0_sh[T_HI], tag_x0_sh[11:0]} :
		{tag_hi_bad ? 1'b1 : 1'b0,            tag_x0_sh[11:0]};
	wire [12:0] tag_x1_prep = (LINE_SHIFT == 5) ?
		{tag_hi_bad ? 1'b0 : tag_x1_sh[T_HI], tag_x1_sh[11:0]} :
		{1'b0,                                tag_x1_sh[11:0]};

	/* Free-running / unreset datapath registers (<= 16 FFs per CE leaf, 0 rst_sync fanout) */
	always @(posedge clk) begin
		wb_row_base0 <= p_row_base0;
		wb_row_base1 <= wb_row_base1_comb;
		wb_base_hi   <= p_base_hi;
		wb_rb0_cy    <= p_row_base0_cy;
		wb_rb1_cy    <= wb_rb1_co;

`ifdef SYNTH_KINTEX7
		if (en_crb_buf[0]) cur_row_base_r[15:0]  <= crb_w5_buf[0] ? p_row_base0[15:0]  : (crb_r_buf[0] ? wb_row_base1[15:0]  : wb_row_base0[15:0]);
		if (en_crb_buf[1]) cur_row_base_r[23:16] <= crb_w5_buf[1] ? p_row_base0[23:16] : (crb_r_buf[1] ? wb_row_base1[23:16] : wb_row_base0[23:16]);
		if (en_crb_buf_2) begin
			cur_row_base_r[31:24] <= crb_w5_buf_2 ? p_row_base0[31:24] : (crb_r_buf_2 ? wb_row_base1[31:24] : wb_row_base0[31:24]);
			cur_rb_cy <= crb_w5_buf_2 ? p_row_base0_cy : (crb_r_buf_2 ? (wb_rb0_cy || wb_rb1_cy) : wb_rb0_cy);
		end

		if (en_s_row_buf[0]) addr[15:0]  <= wb_addr_comb[15:0];
		if (en_s_row_buf[1]) begin
			addr[31:16] <= wb_addr_comb[31:16];
			wb_addr_cy  <= cur_rb_cy || wb_addr_co;
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		if (en_crb_buf[0]) cur_row_base_r[15:0]  <= crb_w5_buf[0] ? p_row_base0[15:0]  : (crb_r_buf[0] ? wb_row_base1[15:0]  : wb_row_base0[15:0]);
		if (en_crb_buf[1]) cur_row_base_r[23:16] <= crb_w5_buf[1] ? p_row_base0[23:16] : (crb_r_buf[1] ? wb_row_base1[23:16] : wb_row_base0[23:16]);
		if (en_crb_buf_2) begin
			cur_row_base_r[31:24] <= crb_w5_buf_2 ? p_row_base0[31:24] : (crb_r_buf_2 ? wb_row_base1[31:24] : wb_row_base0[31:24]);
			cur_rb_cy <= crb_w5_buf_2 ? p_row_base0_cy : (crb_r_buf_2 ? (wb_rb0_cy || wb_rb1_cy) : wb_rb0_cy);
		end

		if (en_s_row_buf[0]) addr[15:0]  <= wb_addr_comb[15:0];
		if (en_s_row_buf[1]) begin
			addr[31:16] <= wb_addr_comb[31:16];
			wb_addr_cy  <= cur_rb_cy || wb_addr_co;
		end
`else
		for (l = 0; l < 8; l = l + 1) begin
			if (r_st_rw6_crb[l / 2] || r_st_rp2_crb[l / 2])
				cur_row_base_r[4 * l +: 4] <= r_st_rw6_sel[l] ? p_row_base0[4 * l +: 4] :
					(r_crb_r_a[l] ? wb_row_base1[4 * l +: 4] : wb_row_base0[4 * l +: 4]);
		end
		if (r_st_rw6_crb[3] || r_st_rp2_crb[3])
			cur_rb_cy <= r_st_rw6_sel[7] ? p_row_base0_cy : (r_crb_r_a[7] ? (wb_rb0_cy || wb_rb1_cy) : wb_rb0_cy);
		for (l = 0; l < 4; l = l + 1) begin
			if (r_st_row_addr[l])
				addr[8 * l +: 8] <= wb_addr_comb[8 * l +: 8];
		end
		if (r_st_row_addr[3])
			wb_addr_cy <= cur_rb_cy || wb_addr_co;
`endif

		if (etag0_we_buf[0]) etag[0][15:0]      <= addr_ext[LINE_SHIFT +: 16];
		if (etag0_we_buf[1]) etag[0][LA_W-1:16] <= addr_ext[ADDR_W-1 : LINE_SHIFT+16];
		if (etag1_we_buf[0]) etag[1][15:0]      <= addr_ext[LINE_SHIFT +: 16];
		if (etag1_we_buf[1]) etag[1][LA_W-1:16] <= addr_ext[ADDR_W-1 : LINE_SHIFT+16];

`ifdef SYNTH_KINTEX7
		for (l = 0; l < N_BE16; l = l + 1) begin
			edirty[0][16 * l +: 16] <= ed0_clr_buf[l] ? 16'd0 :
				(edirty[0][16 * l +: 16] | commit_wr0_en[16 * l +: 16]);
			edirty[1][16 * l +: 16] <= ed1_clr_buf[l] ? 16'd0 :
				(edirty[1][16 * l +: 16] | commit_wr1_en[16 * l +: 16]);
		end

		/* Buffered S_IDLE miss latches for color, xy, mask (Rule 1 fix: 3 LUTs to CE) */
		for (l = 0; l < 32; l = l + 1) begin
			if (eid_leaf[l])
				color[16 * l +: 16] <= s1_color[16 * l +: 16];
		end
		if (eid_leaf[32])
			xy[15:0] <= {s1_xy[15:LINE_SHIFT], d_xy_loff, s1_xy[0]};
		if (eid_leaf[33])
			xy[31:16] <= s1_xy[31:16];
		if (eid_leaf[34])
			mask <= s1_smask;
		if (eid_leaf[35]) begin
			rt <= s1_rt;
			rt_blend <= s1_rt_blend;
			rt_wpix_b <= s1_rt_blend;
			rt_wpix_s <= s1_rt_blend;
		end

		for (l = 0; l < 4; l = l + 1) begin
			if (str_ce_leaf[l])
				r_q64_0[16 * l +: 16] <= q64_0[16 * l +: 16];
			if (str_ce_leaf[4 + l])
				r_q64_1[16 * l +: 16] <= q64_1[16 * l +: 16];
		end
		if (str_ce_leaf[8])
			r_str_x21 <= s1_xy[2:1];

		/* Buffered S_BLEND latches for r_bsrc, r_bdst, r_bmask, r_bsoff, r_bent, r_bps */
		for (l = 0; l < 32; l = l + 1) begin
			if (ebl_leaf[l])
				r_bsrc[16 * l +: 16] <= p_bsrc[16 * l +: 16];
		end
		for (l = 0; l < 8; l = l + 1) begin
			if (ebl_leaf[32 + l])
				r_bdst[16 * l +: 16] <= p_bdst[16 * l +: 16];
		end
		if (ebl_leaf[40])
			r_bsoff <= p_soff;
		if (ebl_leaf[41]) begin
			r_bmask <= r_pmask;
			r_bent <= p_ent;
			r_bps <= p_ps[1:0];
			r_blm <= {p_ps[4], |p_ps[4:3], |p_ps[4:2], |p_ps[4:1]};
		end

		/* Stage A -> B: latch decoded byte write enables & slot selects */
		for (l = 0; l < N_BE16; l = l + 1) begin
			if (lpe_leaf[l])
				pre_wr0_en[16 * l +: 16] <= pre_wr0_en_w[16 * l +: 16];
			if (lpe_leaf[N_BE16 + l])
				pre_wr1_en[16 * l +: 16] <= pre_wr1_en_w[16 * l +: 16];
		end
		for (l = 0; l < N_SEL16; l = l + 1) begin
			if (lpe_leaf[2 * N_BE16 + l])
				pre_wr0_sel[16 * l +: 16] <= pre_wr0_sel_w[16 * l +: 16];
			if (lpe_leaf[2 * N_BE16 + N_SEL16 + l])
				pre_wr1_sel[16 * l +: 16] <= pre_wr1_sel_w[16 * l +: 16];
		end
		for (ps_i = 0; ps_i < 32; ps_i = ps_i + 1) begin
			if (lpe_leaf[2 * N_BE16 + 2 * N_SEL16 + (ps_i / 8)])
				pre_u8_sel_rep[ps_i] <= pre_u8_sel_in_b[ps_i / 8];
		end

		/* Stage B -> C: latch muxed new pixel bytes for commit */
		for (l = 0; l < N_PRED; l = l + 1) begin
			if (lce_leaf[l])
				commit_wdata0[16 * l +: 16] <= wdata0_pre_comb[16 * l +: 16];
			if (lce_leaf[N_PRED + l])
				commit_wdata1[16 * l +: 16] <= wdata1_pre_comb[16 * l +: 16];
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		for (l = 0; l < N_BE16; l = l + 1) begin
			edirty[0][16 * l +: 16] <= ed0_clr_buf[l] ? 16'd0 :
				(edirty[0][16 * l +: 16] | commit_wr0_en[16 * l +: 16]);
			edirty[1][16 * l +: 16] <= ed1_clr_buf[l] ? 16'd0 :
				(edirty[1][16 * l +: 16] | commit_wr1_en[16 * l +: 16]);
		end

		/* Buffered S_IDLE miss latches for color, xy, mask (Rule 1 fix: 3 LUTs to CE) */
		for (l = 0; l < 32; l = l + 1) begin
			if (eid_leaf[l])
				color[16 * l +: 16] <= s1_color[16 * l +: 16];
		end
		if (eid_leaf[32])
			xy[15:0] <= {s1_xy[15:LINE_SHIFT], d_xy_loff, s1_xy[0]};
		if (eid_leaf[33])
			xy[31:16] <= s1_xy[31:16];
		if (eid_leaf[34])
			mask <= s1_smask;
		if (eid_leaf[35]) begin
			rt <= s1_rt;
			rt_blend <= s1_rt_blend;
			rt_wpix_b <= s1_rt_blend;
			rt_wpix_s <= s1_rt_blend;
		end

		for (l = 0; l < 4; l = l + 1) begin
			if (str_ce_leaf[l])
				r_q64_0[16 * l +: 16] <= q64_0[16 * l +: 16];
			if (str_ce_leaf[4 + l])
				r_q64_1[16 * l +: 16] <= q64_1[16 * l +: 16];
		end
		if (str_ce_leaf[8])
			r_str_x21 <= s1_xy[2:1];

		/* Buffered S_BLEND latches for r_bsrc, r_bdst, r_bmask, r_bsoff, r_bent, r_bps */
		for (l = 0; l < 32; l = l + 1) begin
			if (ebl_leaf[l])
				r_bsrc[16 * l +: 16] <= p_bsrc[16 * l +: 16];
		end
		for (l = 0; l < 8; l = l + 1) begin
			if (ebl_leaf[32 + l])
				r_bdst[16 * l +: 16] <= p_bdst[16 * l +: 16];
		end
		if (ebl_leaf[40])
			r_bsoff <= p_soff;
		if (ebl_leaf[41]) begin
			r_bmask <= r_pmask;
			r_bent <= p_ent;
			r_bps <= p_ps[1:0];
			r_blm <= {p_ps[4], |p_ps[4:3], |p_ps[4:2], |p_ps[4:1]};
		end

		/* Stage A -> B: latch decoded byte write enables & slot selects */
		for (l = 0; l < N_BE16; l = l + 1) begin
			if (lpe_leaf[l])
				pre_wr0_en[16 * l +: 16] <= pre_wr0_en_w[16 * l +: 16];
			if (lpe_leaf[N_BE16 + l])
				pre_wr1_en[16 * l +: 16] <= pre_wr1_en_w[16 * l +: 16];
		end
		for (l = 0; l < N_SEL16; l = l + 1) begin
			if (lpe_leaf[2 * N_BE16 + l])
				pre_wr0_sel[16 * l +: 16] <= pre_wr0_sel_w[16 * l +: 16];
			if (lpe_leaf[2 * N_BE16 + N_SEL16 + l])
				pre_wr1_sel[16 * l +: 16] <= pre_wr1_sel_w[16 * l +: 16];
		end
		for (ps_i = 0; ps_i < 32; ps_i = ps_i + 1) begin
			if (lpe_leaf[2 * N_BE16 + 2 * N_SEL16 + (ps_i / 8)])
				pre_u8_sel_rep[ps_i] <= pre_u8_sel_in_b[ps_i / 8];
		end

		/* Stage B -> C: latch muxed new pixel bytes for commit */
		for (l = 0; l < N_PRED; l = l + 1) begin
			if (lce_leaf[l])
				commit_wdata0[16 * l +: 16] <= wdata0_pre_comb[16 * l +: 16];
			if (lce_leaf[N_PRED + l])
				commit_wdata1[16 * l +: 16] <= wdata1_pre_comb[16 * l +: 16];
		end
`else
		for (l = 0; l < 42; l = l + 1) begin
			if (eid_leaf[l])
				color[12 * l +: 12] <= s1_color[12 * l +: 12];
		end
		if (eid_leaf[42])
			color[511:504] <= s1_color[511:504];
		if (eid_leaf[43]) xy[10:0]  <= s1_xy[10:0];
		if (eid_leaf[44]) xy[21:11] <= s1_xy[21:11];
		if (eid_leaf[45]) xy[31:22] <= s1_xy[31:22];
		if (eid_leaf[46]) mask[7:0]  <= s1_smask[7:0];
		if (eid_leaf[47]) mask[15:8] <= s1_smask[15:8];
		if (eid_leaf[48]) begin
			rt <= s1_rt;
			rt_blend <= s1_rt_blend;
			rt_wpix_b <= s1_rt_blend;
			rt_wpix_s <= s1_rt_blend;
		end

		r_q64_0 <= q64_0;
		r_q64_1 <= q64_1;
		r_str_x21 <= s1_xy_str[5][2:1];
		for (l = 0; l < 8; l = l + 1) begin
			r_str_x21_p0[l]  <= s1_xy_str[5][2:1];
			r_str_x21_p12[l] <= s1_xy_str[2][2:1];
		end
		for (l = 0; l < 4; l = l + 1) begin
			r_str_x21_hi[l] <= s1_xy_str[3][2:1];
		end

		for (l = 0; l < 42; l = l + 1) begin
			if (ebl_leaf[l])
				r_bsrc[12 * l +: 12] <= p_bsrc[12 * l +: 12];
		end
		if (ebl_leaf[42])
			r_bsrc[511:504] <= p_bsrc[511:504];
		for (l = 0; l < 10; l = l + 1) begin
			if (ebl_leaf[43 + l])
				r_bdst[12 * l +: 12] <= p_bdst[12 * l +: 12];
		end
		if (ebl_leaf[53])
			r_bdst[127:120] <= p_bdst[127:120];
		if (ebl_leaf[54])
			r_bsoff[11:0] <= p_soff[11:0];
		if (ebl_leaf[55])
			r_bsoff[4*LINE_SHIFT-1:12] <= p_soff[4*LINE_SHIFT-1:12];
		if (ebl_leaf[56]) begin
			r_bmask <= r_pmask;
			r_bent <= p_ent;
			r_bps <= p_ps[1:0];
			r_blm <= {p_ps[4], |p_ps[4:3], |p_ps[4:2], |p_ps[4:1]};
		end
		for (l = 0; l < 4; l = l + 1) begin
			if (ebl_leaf[57 + l]) begin
				r_bmask_q[l] <= r_pmask;
				r_bent_q[l]  <= p_ent;
				r_blm_q[l]   <= {p_ps[4], |p_ps[4:3], |p_ps[4:2], |p_ps[4:1]};
			end
			if (ebl_leaf[61 + 2 * l + 0])
				r_bsoff_q[l][11:0] <= p_soff[11:0];
			if (ebl_leaf[61 + 2 * l + 1])
				r_bsoff_q[l][4*LINE_SHIFT-1:12] <= p_soff[4*LINE_SHIFT-1:12];
		end
		if (ebl_leaf[69]) begin
			r_bps_u8[0][5:0] <= {6{p_ps[0]}};
			r_bps_u8[1][5:0] <= {6{p_ps[1]}};
		end
		if (ebl_leaf[70]) begin
			r_bps_u8[0][11:6] <= {6{p_ps[0]}};
			r_bps_u8[1][11:6] <= {6{p_ps[1]}};
		end

		for (l = 0; l < N_BE8; l = l + 1) begin
			if (lpe_leaf[l])
				pre_wr0_en[8 * l +: 8] <= pre_wr0_en_w[8 * l +: 8];
			if (lpe_leaf[N_BE8 + l])
				pre_wr1_en[8 * l +: 8] <= pre_wr1_en_w[8 * l +: 8];
		end
		for (l = 0; l < N_SEL8; l = l + 1) begin
			if (lpe_leaf[2 * N_BE8 + l])
				pre_wr0_sel[8 * l +: 8] <= pre_wr0_sel_w[8 * l +: 8];
			if (lpe_leaf[2 * N_BE8 + N_SEL8 + l])
				pre_wr1_sel[8 * l +: 8] <= pre_wr1_sel_w[8 * l +: 8];
		end
		for (ps_i = 0; ps_i < 128; ps_i = ps_i + 1) begin
			if (lpe_leaf[2 * N_BE8 + 2 * N_SEL8 + (ps_i / 6)])
				pre_u8_sel_rep[ps_i] <= pre_u8_sel_in_a[ps_i / 11];
		end

		for (l = 0; l < N_NIB; l = l + 1) begin
			if (cw_leaf[l])
				commit_wdata0[4 * l +: 4] <= wdata0_pre_comb[4 * l +: 4];
			if (cw_leaf[N_NIB + l])
				commit_wdata1[4 * l +: 4] <= wdata1_pre_comb[4 * l +: 4];
		end
		for (l = 0; l < N_BE8; l = l + 1) begin
			if (cw_leaf[2 * N_NIB + l])
				commit_wr0_raw[8 * l +: 8] <= pre_wr0_en[8 * l +: 8];
			if (cw_leaf[2 * N_NIB + N_BE8 + l])
				commit_wr1_raw[8 * l +: 8] <= pre_wr1_en[8 * l +: 8];
		end

		for (l = 0; l < 4; l = l + 1) begin
			pmask9_q[l]   <= pipe_mask[8];
			pent9_q[l]    <= pipe_ent[8];
			plm9_q[l]     <= pipe_lm[8];
			psoff9_q[l]   <= pipe_soff[8];
		end
		pipe_ps_u8[0] <= pipe_ps[7];
		pipe_ps_u8[1] <= pipe_ps[7];
		for (l = 0; l < 6; l = l + 1) begin
			pipe_ps9_u8[0][l]     <= pipe_ps_u8[0][0];
			pipe_ps9_u8[1][l]     <= pipe_ps_u8[0][1];
			pipe_ps9_u8[0][6 + l] <= pipe_ps_u8[1][0];
			pipe_ps9_u8[1][6 + l] <= pipe_ps_u8[1][1];
		end
		if (r_st_bp1_c[0] || r_st_bp2_c[0] || r_st_bwait_c[0]) begin
			r_bl_path_u8[0][5:0] <= {6{p_path[0]}};
			r_bl_path_u8[1][5:0] <= {6{p_path[1]}};
		end
		if (r_st_bp1_c[1] || r_st_bp2_c[1] || r_st_bwait_c[1]) begin
			r_bl_path_u8[0][11:6] <= {6{p_path[0]}};
			r_bl_path_u8[1][11:6] <= {6{p_path[1]}};
		end
`endif

		/* Buffered S_BLEND_PREP2 line metadata latches (<= 16 FFs per leaf) */
`ifdef SYNTH_KINTEX7
		if (en_bp2_leaf[0]) begin
			line_rt <= rt;
			cached_drop <= p_drop;
			cached_ps <= p_ps[1:0];
			cached_lm <= {p_ps[4], |p_ps[4:3], |p_ps[4:2], |p_ps[4:1]};
			cached_xsh <= p_xsh;
		end
		if (en_bp2_leaf[1]) begin
			line_y <= xy[31:16];
		end
		if (en_bp2_leaf[2]) begin
			cached_tag_x0 <= {tag_x0_r[LA_W-1:13], tag_x0_prep};
		end
		if (en_bp2_leaf[3]) begin
			cached_tag_x1 <= {tag_x1_r[LA_W-1:13], tag_x1_prep};
		end
		if (en_bp2_leaf[4]) begin
			for (ps_i = 0; ps_i < 8; ps_i = ps_i + 1)
				cached_xsh_rep[ps_i] <= p_xsh_b[0];
		end
		if (en_bp2_leaf[5]) begin
			for (ps_i = 8; ps_i < 16; ps_i = ps_i + 1)
				cached_xsh_rep[ps_i] <= p_xsh_b[1];
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		if (en_bp2_leaf[0]) begin
			line_rt <= rt;
			cached_drop <= p_drop;
			cached_ps <= p_ps[1:0];
			cached_lm <= {p_ps[4], |p_ps[4:3], |p_ps[4:2], |p_ps[4:1]};
			cached_xsh <= p_xsh;
		end
		if (en_bp2_leaf[1]) begin
			line_y <= xy[31:16];
		end
		if (en_bp2_leaf[2]) begin
			cached_tag_x0 <= {tag_x0_r[LA_W-1:13], tag_x0_prep};
		end
		if (en_bp2_leaf[3]) begin
			cached_tag_x1 <= {tag_x1_r[LA_W-1:13], tag_x1_prep};
		end
		if (en_bp2_leaf[4]) begin
			for (ps_i = 0; ps_i < 8; ps_i = ps_i + 1)
				cached_xsh_rep[ps_i] <= p_xsh_b[0];
		end
		if (en_bp2_leaf[5]) begin
			for (ps_i = 8; ps_i < 16; ps_i = ps_i + 1)
				cached_xsh_rep[ps_i] <= p_xsh_b[1];
		end
`else
		if (en_bp2_leaf_a[0]) begin
			line_rt <= rt;
			cached_drop <= p_drop;
			cached_ps <= p_ps[1:0];
			cached_lm <= {p_ps[4], |p_ps[4:3], |p_ps[4:2], |p_ps[4:1]};
			cached_xsh <= p_xsh;
		end
		if (en_bp2_leaf_a[1]) line_y[7:0]  <= xy[23:16];
		if (en_bp2_leaf_a[2]) line_y[15:8] <= xy[31:24];
		if (en_bp2_leaf_a[3]) cached_tag_x0 <= {tag_x0_r[LA_W-1:13], tag_x0_prep};
		if (en_bp2_leaf_a[4]) cached_tag_x1 <= {tag_x1_r[LA_W-1:13], tag_x1_prep};
		if (en_bp2_leaf_a[5]) begin
			for (ps_i = 0; ps_i < 8; ps_i = ps_i + 1)
				cached_xsh_rep[ps_i] <= cached_xsh_p1[ps_i / 4];
		end
		if (en_bp2_leaf_a[6]) begin
			for (ps_i = 0; ps_i < 8; ps_i = ps_i + 1)
				cached_xsh_rep[8 + ps_i] <= cached_xsh_p1[2 + (ps_i / 4)];
		end
		if (en_bp2_leaf_a[7]) begin
			for (ps_i = 0; ps_i < 4; ps_i = ps_i + 1) begin
				cached_xsh_slo2[ps_i] <= cached_xsh_p1[3];
				cached_xsh_slo3[ps_i] <= cached_xsh_p1[4];
			end
		end
		if (r_st_bp1_c[2]) begin
			for (ps_i = 0; ps_i < 8; ps_i = ps_i + 1)
				cached_xsh_p1[ps_i] <= p_xsh[1:0];
		end
		for (l = 0; l < 6; l = l + 1) begin
			if (r_st_blend_xsh[1 + l]) begin
				for (ps_i = 0; ps_i < 6; ps_i = ps_i + 1) begin
					if ((6 * l + ps_i) < 32)
						cached_xsh_rep_q[6 * l + ps_i] <= cached_xsh_p1[(6 * l + ps_i) / 8];
				end
			end
		end
`endif
	end

`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			edirty[0] <= {LINE_BYTES{1'b0}};
			edirty[1] <= {LINE_BYTES{1'b0}};
		end else begin
			for (l = 0; l < N_BE16; l = l + 1) begin
				if (ed0_clr_buf[l])
					edirty[0][16 * l +: 16] <= 16'd0;
				else
					edirty[0][16 * l +: 16] <= edirty[0][16 * l +: 16] | cw0_en_w[16 * l +: 16];

				if (ed1_clr_buf[l])
					edirty[1][16 * l +: 16] <= 16'd0;
				else
					edirty[1][16 * l +: 16] <= edirty[1][16 * l +: 16] | cw1_en_w[16 * l +: 16];
			end
		end
	end
`endif

	/* Pre-registered wpix control & FSM conditions + flattened 1-hot FSM next-state */
	reg r_st_row, r_st_blend, r_st_bcommit;
	reg r_st_rw1, r_st_rw2, r_st_rw3, r_st_rw4, r_st_rw5, r_st_rw6, r_st_rp, r_st_rp2;
	reg r_st_lp, r_st_look, r_st_evw, r_st_fill, r_st_bp1, r_st_bp2, r_st_bwait, r_st_flush_prep, r_st_flush, r_st_flw;
	assign f_take = r_st_bwait && (r_bl_path == 2'd1) && f_done;
	reg r_scfg_tag_ok, r_scfg_ev_ok, r_bl_np_z;
	reg r_j_eq_pnl, r_g_eq_pnp, r_ev_any;
	reg r_row_drop, r_row_lw, r_row_multi, r_row_read;
	(* keep = "true", dont_touch = "true" *) reg r_row_read_fill;
	reg r_bl_multi;
	reg [1:0] r_bl_path;
`ifdef SYNTH_KINTEX7
	(* keep = "true" *) wire idle_flush_go = idle_grp[6] && !di_valid && !s1_v && !r_pipe_nz_0 && !pipe_nz_1 && r_idle_is16 && r_ev_any;
	(* keep = "true" *) wire st0_miss_cand = idle_grp[5] && s1_v && !s1_nocol && pipe_all_empty && !s1_sm_zero;
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true" *) wire idle_flush_go = idle_grp[6] && !di_valid && !s1_v && !r_pipe_nz_0 && !pipe_nz_1 && r_idle_is16 && r_ev_any;
	(* keep = "true" *) wire st0_miss_cand = idle_grp[5] && s1_v && !s1_nocol && pipe_all_empty && !s1_sm_zero;
`else
	(* keep = "true" *) wire idle_flush_go = idle_grp_r[10] && !s1_or_di_v && !r_pipe_nz_0 && !pipe_nz_1 && r_idle_is16 && r_ev_any;
	(* keep = "true" *) wire st0_miss_cand = idle_grp_r[11] && s1_v && !s1_nocol && pipe_all_empty && !s1_sm_zero;
`endif

	wire row_go_prep = !r_row_drop && !r_row_lw && ((r_row_multi && !r_j_eq_pnl) || !r_fsm);
	wire row_go_idle = r_row_drop || (!r_row_lw && r_fsm && r_row_multi && r_j_eq_pnl);
	wire row_to_lp   = !r_row_drop && r_row_lw;
	wire row_to_bp1  = !r_row_drop && !r_row_lw && r_fsm && !r_row_multi;
	wire bl_next_pass = !r_bl_multi && !r_g_eq_pnp;
	wire bl_done_idle = (!r_bl_multi && r_g_eq_pnp) || (r_bl_multi && r_j_eq_pnl && r_fsm);
	wire bl_next_row  = r_bl_multi && (!r_j_eq_pnl || !r_fsm);
	wire bl_to_bp1    = bl_next_pass || (!bl_done_idle && !bl_next_row);

	wire evw_done   = !req_valid && !wait_rsp;
	wire fill_done  = !r_row_read || (!req_valid && wait_rsp && rsp_valid);
	wire lf_to_bp1  = r_row_multi || r_fsm;
	wire lf_st_wait = (r_st_look && r_look_hit) || (r_st_fill && fill_done);

	/* Direct 1-hot next-state signals (no 5-bit binary encode -> 4:1 mux -> 5-bit decode chain!) */
`ifdef SYNTH_KINTEX7
	(* keep = "true" *) wire st0_miss;
	(* keep = "true", dont_touch = "true" *) LUT6 #(.INIT(64'h222222A222A222A2)) u_st0_miss (
		.I0(st0_miss_cand), .I1(shf_nf_ok),
		.I2(haz_v16_rep[6]), .I3(haz_vrel_or0_rep[6]),
		.I4(haz_vhit_a_rep[6]), .I5(haz_arel_or0_rep[6]),
		.O(st0_miss)
	);
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true" *) wire st0_miss;
	(* keep = "true", dont_touch = "true" *) LUT6 #(.INIT(64'h222222A222A222A2)) u_st0_miss (
		.I0(st0_miss_cand), .I1(shf_nf_ok),
		.I2(haz_v16_rep[6]), .I3(haz_vrel_or0_rep[6]),
		.I4(haz_vhit_a_rep[6]), .I5(haz_arel_or0_rep[6]),
		.O(st0_miss)
	);
`else
	(* keep = "true" *) wire st0_miss = st0_miss_cand && !stream_hit_free;
`endif
	wire blend_fin_go = (r_st_blend && r_pmask_z) || r_st_bcommit;
`ifdef SYNTH_KINTEX7
	wire nxt_idle = idle_grp[6] ? (!idle_flush_go && !st0_miss) : (
		(r_st_row     && row_go_idle) ||
		(blend_fin_go && bl_done_idle) ||
		(r_st_flush   && !r_edirty_nz && r_fsm));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire nxt_idle = idle_grp[6] ? (!idle_flush_go && !st0_miss) : (
		(r_st_row     && row_go_idle) ||
		(blend_fin_go && bl_done_idle) ||
		(r_st_flush   && !r_edirty_nz && r_fsm));
`else
	(* keep = "true", dont_touch = "true" *) reg [8:0] r_st_row_ni;
	wire [8:0] nxt_idle_m;
	wire nxt_idle_other = (blend_fin_go && bl_done_idle) || (r_st_flush && !r_edirty_nz && r_fsm);
	generate
	for (gh = 0; gh < 9; gh = gh + 1) begin : g_ni
		assign nxt_idle_m[gh] = idle_grp_r[14] ? (!idle_flush_go && !st0_miss) :
			((r_st_row_ni[gh] && row_go_idle) || nxt_idle_other);
	end
	endgenerate
	wire nxt_idle = nxt_idle_m[0];
	wire nxt_fill_fw = (r_st_look_rw[6] && !r_look_hit_rw[6] && !r_edirty_nz_rw[6]) ||
	                   (r_st_evw && evw_done) || (r_st_fill_fw[N_FW-1] && !fill_done_fw[N_FW-1]);
`endif
	wire nxt_rw1        = st0_miss;
	wire nxt_rw2        = r_st_rw1;
	wire nxt_rw3        = r_st_rw2;
	wire nxt_rw4        = r_st_rw3;
	wire nxt_rw5        = r_st_rw4;
	wire nxt_rw6        = r_st_rw5;
	wire nxt_row        = r_st_rw6 || r_st_rp2;
	wire nxt_rp         = (r_st_row && row_go_prep) || (blend_fin_go && !bl_to_bp1 && bl_next_row) || (lf_st_wait && !lf_to_bp1);
	wire nxt_rp2        = r_st_rp;
	wire nxt_lp         = r_st_row && row_to_lp;
	wire nxt_look       = r_st_lp;
	wire nxt_evw        = (r_st_look && !r_look_hit && r_edirty_nz) || (r_st_evw && !evw_done);
	wire nxt_fill       = (r_st_look && !r_look_hit && !r_edirty_nz) || (r_st_evw && evw_done) || (r_st_fill && !fill_done);
	wire nxt_bp1        = (r_st_row && row_to_bp1) || (blend_fin_go && bl_to_bp1) || (lf_st_wait && lf_to_bp1);
	wire nxt_bp2        = r_st_bp1;
	wire nxt_blend      = r_st_bp2;
`ifdef SYNTH_KINTEX7
	wire nxt_bwait      = (r_st_blend && !r_pmask_z) || (r_st_bwait && !p_ready);
	wire nxt_bcommit    = r_st_bwait && p_ready;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire nxt_bwait      = (r_st_blend && !r_pmask_z) || (r_st_bwait && !p_ready);
	wire nxt_bcommit    = r_st_bwait && p_ready;
`else
	(* keep = "true", dont_touch = "true" *) reg r_st_bwait_fsm, bwait_d1_fsm;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_bl_path_fsm;
	(* keep = "true", dont_touch = "true" *) reg r_st_bwait_lce, bwait_d1_lce;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_bl_path_lce;
	wire p_ready_fsm = (r_bl_path_fsm == 2'd2 && bwait_d1_fsm) || (r_bl_path_fsm == 2'd0 && b_rvalid) || f_done;
	wire p_ready_lce = (r_bl_path_lce == 2'd2 && bwait_d1_lce) || (r_bl_path_lce == 2'd0 && b_rvalid) || f_done;
	wire nxt_bwait      = (r_st_blend && !r_pmask_z) || (r_st_bwait_fsm && !p_ready_fsm);
	wire nxt_bwait_cw   = (r_st_blend && !r_pmask_z) || (r_st_bwait     && !p_ready);
	wire nxt_bcommit    = r_st_bwait_fsm && p_ready_fsm;
`endif
`ifdef SYNTH_KINTEX7
	wire nxt_flush_prep = (idle_grp[6] && idle_flush_go) || (r_st_flush && !r_edirty_nz && !r_fsm) || (r_st_flw && evw_done);
`elsif SYNTH_KINTEX_ULTRASCALE
	wire nxt_flush_prep = (idle_grp[6] && idle_flush_go) || (r_st_flush && !r_edirty_nz && !r_fsm) || (r_st_flw && evw_done);
`else
	wire nxt_flush_prep = (idle_grp_r[12] && idle_flush_go) || (r_st_flush && !r_edirty_nz && !r_fsm) || (r_st_flw && evw_done);
`endif
	wire nxt_flush      = r_st_flush_prep;
	wire nxt_flw        = (r_st_flush && r_edirty_nz) || (r_st_flw && !evw_done);

`ifdef SYNTH_KINTEX7
	(* keep = "true" *) wire st0_other_a = (nxt_rw3 | nxt_rw5) | (nxt_row | nxt_evw) | (nxt_bp1 | nxt_blend);
	(* keep = "true" *) wire st0_other_b = (nxt_bcommit | nxt_flw) | (nxt_flush_prep | nxt_rp2);
	wire st0_bit_w;
	(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'hFE)) u_st_n0 (
		.I0(nxt_rw1), .I1(st0_other_a), .I2(st0_other_b), .O(st0_bit_w)
	);
	wire [4:0] st_next_full = {
		(nxt_flush | nxt_flw) | (nxt_lp | nxt_flush_prep) | (nxt_rw6 | nxt_rp2),
		((nxt_look | nxt_evw) | (nxt_fill | nxt_bp1)) | ((nxt_bp2 | nxt_blend) | (nxt_bwait | nxt_bcommit)),
		((nxt_rw4 | nxt_rw5) | (nxt_rp | nxt_row)) | ((nxt_bp2 | nxt_blend) | (nxt_bwait | nxt_bcommit)) | (nxt_rw6 | nxt_rp2),
		((nxt_rw2 | nxt_rw3) | (nxt_rp | nxt_row)) | ((nxt_fill | nxt_bp1) | (nxt_bwait | nxt_bcommit)) | (nxt_lp | nxt_flush_prep),
		st0_bit_w
	};
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true" *) wire st0_other_a = (nxt_rw3 | nxt_rw5) | (nxt_row | nxt_evw) | (nxt_bp1 | nxt_blend);
	(* keep = "true" *) wire st0_other_b = (nxt_bcommit | nxt_flw) | (nxt_flush_prep | nxt_rp2);
	wire st0_bit_w;
	(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'hFE)) u_st_n0 (
		.I0(nxt_rw1), .I1(st0_other_a), .I2(st0_other_b), .O(st0_bit_w)
	);
	wire [4:0] st_next_full = {
		(nxt_flush | nxt_flw) | (nxt_lp | nxt_flush_prep) | (nxt_rw6 | nxt_rp2),
		((nxt_look | nxt_evw) | (nxt_fill | nxt_bp1)) | ((nxt_bp2 | nxt_blend) | (nxt_bwait | nxt_bcommit)),
		((nxt_rw4 | nxt_rw5) | (nxt_rp | nxt_row)) | ((nxt_bp2 | nxt_blend) | (nxt_bwait | nxt_bcommit)) | (nxt_rw6 | nxt_rp2),
		((nxt_rw2 | nxt_rw3) | (nxt_rp | nxt_row)) | ((nxt_fill | nxt_bp1) | (nxt_bwait | nxt_bcommit)) | (nxt_lp | nxt_flush_prep),
		st0_bit_w
	};
`else
	wire nxt_bw_or_bc = (r_st_blend && !r_pmask_z) || r_st_bwait;
	wire st_nf0_rest = ((nxt_rw3 | nxt_rw5 | nxt_row) | (nxt_evw | nxt_bp1 | nxt_blend | nxt_bcommit)) | (nxt_flw | nxt_flush_prep | nxt_rp2);
	wire [4:0] st_next_full = {
		(nxt_flush | nxt_flw) | (nxt_lp | nxt_flush_prep) | (nxt_rw6 | nxt_rp2),
		((nxt_look | nxt_evw) | (nxt_fill | nxt_bp1)) | ((nxt_bp2 | nxt_blend) | nxt_bw_or_bc),
		((nxt_rw4 | nxt_rw5) | (nxt_rp | nxt_row)) | ((nxt_bp2 | nxt_blend) | nxt_bw_or_bc) | (nxt_rw6 | nxt_rp2),
		((nxt_rw2 | nxt_rw3) | (nxt_rp | nxt_row)) | ((nxt_fill | nxt_bp1) | nxt_bw_or_bc) | (nxt_lp | nxt_flush_prep),
		st_nf0_rest | nxt_rw1
	};
`endif
`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			st <= 5'd0;
			is_idle_reg <= 1'b1;
			is_idle_drep <= {N_DREP{1'b1}};
			is_idle_rt   <= 1'b1;
			r_st_row     <= 1'b0;
			r_st_blend   <= 1'b0;
			r_st_bcommit <= 1'b0;
			r_st_rw1 <= 1'b0; r_st_rw2 <= 1'b0; r_st_rw3 <= 1'b0; r_st_rw4 <= 1'b0;
			r_st_rw5 <= 1'b0; r_st_rw6 <= 1'b0; r_st_rp  <= 1'b0; r_st_rp2 <= 1'b0; r_st_lp  <= 1'b0;
			r_st_look <= 1'b0; r_st_evw <= 1'b0; r_st_fill <= 1'b0; r_st_bp1 <= 1'b0;
			r_st_bp2 <= 1'b0; r_st_bwait <= 1'b0; r_st_flush_prep <= 1'b0; r_st_flush <= 1'b0; r_st_flw <= 1'b0;
			r_j_eq_pnl <= 1'b0;
			r_g_eq_pnp <= 1'b0;
			r_ev_any <= 1'b0;
			r_row_drop <= 1'b0;
			r_row_lw <= 1'b0;
			r_row_multi <= 1'b0;
			r_row_read <= 1'b0;
			r_row_read_fill <= 1'b0;
			r_bl_multi <= 1'b0;
			r_bl_path <= 2'd0;
			r_bl_np_z <= 1'b0;
		end else begin
			st <= st_next_full;
			is_idle_reg <= nxt_idle;
			is_idle_drep <= {N_DREP{nxt_idle}};
			is_idle_rt   <= nxt_idle;
			r_st_row     <= nxt_row;
			r_st_blend   <= nxt_blend;
			r_st_bcommit <= nxt_bcommit;
			r_st_rw1     <= nxt_rw1;
			r_st_rw2     <= nxt_rw2;
			r_st_rw3     <= nxt_rw3;
			r_st_rw4     <= nxt_rw4;
			r_st_rw5     <= nxt_rw5;
			r_st_rw6     <= nxt_rw6;
			r_st_rp      <= nxt_rp;
			r_st_rp2     <= nxt_rp2;
			r_st_lp      <= nxt_lp;
			r_st_look    <= nxt_look;
			r_st_evw     <= nxt_evw;
			r_st_fill    <= nxt_fill;
			r_st_bp1     <= nxt_bp1;
			r_st_bp2     <= nxt_bp2;
			r_st_bwait   <= nxt_bwait;
			r_st_flush_prep <= nxt_flush_prep;
			r_st_flush   <= nxt_flush;
			r_st_flw     <= nxt_flw;
			r_ev_any     <= ev[0] || ev[1];
			if (r_st_rw6 || r_st_rp2) begin
				r_j_eq_pnl  <= (j == p_nl);
				r_row_drop  <= p_drop;
				r_row_lw    <= p_lw;
				r_row_multi <= p_multi;
				r_row_read  <= p_read;
				r_row_read_fill <= p_read;
			end
			if (r_st_bp1 || r_st_bp2 || r_st_bwait) begin
				r_j_eq_pnl <= (j == p_nl);
				r_g_eq_pnp <= (g_fsm == p_np);
				r_bl_multi <= p_multi;
				r_bl_path  <= p_path;
				r_bl_np_z  <= (p_np == 2'd0);
			end
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			st <= 5'd0;
			is_idle_reg <= 1'b1;
			is_idle_drep <= {N_DREP{1'b1}};
			is_idle_rt   <= 1'b1;
			r_st_row     <= 1'b0;
			r_st_blend   <= 1'b0;
			r_st_bcommit <= 1'b0;
			r_st_rw1 <= 1'b0; r_st_rw2 <= 1'b0; r_st_rw3 <= 1'b0; r_st_rw4 <= 1'b0;
			r_st_rw5 <= 1'b0; r_st_rw6 <= 1'b0; r_st_rp  <= 1'b0; r_st_rp2 <= 1'b0; r_st_lp  <= 1'b0;
			r_st_look <= 1'b0; r_st_evw <= 1'b0; r_st_fill <= 1'b0; r_st_bp1 <= 1'b0;
			r_st_bp2 <= 1'b0; r_st_bwait <= 1'b0; r_st_flush_prep <= 1'b0; r_st_flush <= 1'b0; r_st_flw <= 1'b0;
			r_j_eq_pnl <= 1'b0;
			r_g_eq_pnp <= 1'b0;
			r_ev_any <= 1'b0;
			r_row_drop <= 1'b0;
			r_row_lw <= 1'b0;
			r_row_multi <= 1'b0;
			r_row_read <= 1'b0;
			r_row_read_fill <= 1'b0;
			r_bl_multi <= 1'b0;
			r_bl_path <= 2'd0;
			r_bl_np_z <= 1'b0;
		end else begin
			st <= st_next_full;
			is_idle_reg <= nxt_idle;
			is_idle_drep <= {N_DREP{nxt_idle}};
			is_idle_rt   <= nxt_idle;
			r_st_row     <= nxt_row;
			r_st_blend   <= nxt_blend;
			r_st_bcommit <= nxt_bcommit;
			r_st_rw1     <= nxt_rw1;
			r_st_rw2     <= nxt_rw2;
			r_st_rw3     <= nxt_rw3;
			r_st_rw4     <= nxt_rw4;
			r_st_rw5     <= nxt_rw5;
			r_st_rw6     <= nxt_rw6;
			r_st_rp      <= nxt_rp;
			r_st_rp2     <= nxt_rp2;
			r_st_lp      <= nxt_lp;
			r_st_look    <= nxt_look;
			r_st_evw     <= nxt_evw;
			r_st_fill    <= nxt_fill;
			r_st_bp1     <= nxt_bp1;
			r_st_bp2     <= nxt_bp2;
			r_st_bwait   <= nxt_bwait;
			r_st_flush_prep <= nxt_flush_prep;
			r_st_flush   <= nxt_flush;
			r_st_flw     <= nxt_flw;
			r_ev_any     <= ev[0] || ev[1];
			if (r_st_rw6 || r_st_rp2) begin
				r_j_eq_pnl  <= (j == p_nl);
				r_row_drop  <= p_drop;
				r_row_lw    <= p_lw;
				r_row_multi <= p_multi;
				r_row_read  <= p_read;
				r_row_read_fill <= p_read;
			end
			if (r_st_bp1 || r_st_bp2 || r_st_bwait) begin
				r_j_eq_pnl <= (j == p_nl);
				r_g_eq_pnp <= (g_fsm == p_np);
				r_bl_multi <= p_multi;
				r_bl_path  <= p_path;
				r_bl_np_z  <= (p_np == 2'd0);
			end
		end
	end
`else
	(* keep = "true", dont_touch = "true" *) reg [5:0] r_row_read_d1;
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_st_lp_wd, r_st_fp_wd;
	integer i_rn;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st <= 5'd0;
			is_idle_reg <= 1'b1;
			is_idle_drep <= {N_DREP{1'b1}};
			is_idle_drep_a <= {N_IA{1'b1}};
			idle_grp_r  <= 16'hFFFF;
			idle_bsrc_r <= {64{1'b1}};
			idle_eid_r  <= {16{1'b1}};
			is_idle_rt   <= 1'b1;
			r_st_row     <= 1'b0;
			r_st_row_ni  <= 9'd0;
			r_st_row_addr <= 4'd0;
			r_st_blend   <= 1'b0;
			r_st_blend_ebl <= 8'd0;
			r_st_blend_xsh <= 7'd0;
			r_st_bcommit <= 1'b0;
			r_st_rw1 <= 1'b0; r_st_rw2 <= 1'b0; r_st_rw3 <= 1'b0; r_st_rw4 <= 1'b0;
			r_st_rw5 <= 1'b0; r_st_rw6 <= 1'b0; r_st_rp  <= 1'b0; r_st_rp2 <= 1'b0; r_st_lp  <= 1'b0;
			r_st_rw6_crb <= 4'd0; r_st_rp2_crb <= 4'd0; r_st_rw6_sel <= 8'd0;
			r_st_look <= 1'b0; r_st_evw <= 1'b0; r_st_fill <= 1'b0; r_st_fill_fw <= {N_FW{1'b0}};
			r_st_look_rw <= 7'd0; r_st_flush_rw <= 7'd0; r_row_read_rw <= 7'd0;
			r_st_fill_et <= 4'd0; r_row_read_et <= 4'd0;
			r_st_bp1 <= 1'b0; r_st_bp2 <= 1'b0; r_st_bp2_pz <= 1'b0;
			r_st_bp1_c <= 3'd0; r_st_bp2_c <= 3'd0; r_st_bwait_c <= 3'd0;
			r_st_bp2_bp <= 4'd0; r_bl_multi_bp <= 4'd0;
			for (i_rn = 0; i_rn < 4; i_rn = i_rn + 1) g_fsm_bp[i_rn] <= 2'd0;
			r_st_bwait <= 1'b0; r_st_bwait_fsm <= 1'b0; r_st_bwait_lce <= 1'b0;
			r_st_bwait_lpe <= 10'd0; bwait_cw <= 10'd0;
			r_st_flush_prep <= 1'b0; r_st_flush <= 1'b0; r_st_flw <= 1'b0;
			r_st_lp_wd <= 8'd0; r_st_fp_wd <= 8'd0;
			r_j_eq_pnl <= 1'b0;
			r_g_eq_pnp <= 1'b0;
			r_ev_any <= 1'b0;
			r_row_drop <= 1'b0;
			r_row_lw <= 1'b0;
			r_row_multi <= 1'b0;
			r_row_read <= 1'b0;
			r_row_read_fill <= 1'b0;
			r_row_read_d1 <= 6'd0;
			r_row_read_fw <= {N_FW{1'b0}};
			r_row_read_ed0 <= {N_PRED{1'b0}};
			r_row_read_ed1 <= {N_PRED{1'b0}};
			r_bl_multi <= 1'b0;
			r_bl_path <= 2'd0;
			r_bl_path_fsm <= 2'd0;
			r_bl_path_lce <= 2'd0;
			r_bl_np_z <= 1'b0;
			r_pmask_z_ebl <= 10'd0;
		end else begin
			st <= st_next_full;
			is_idle_reg <= nxt_idle_m[0];
			is_idle_rt  <= nxt_idle_m[0];
			idle_grp_r[12:0]  <= {13{nxt_idle_m[0]}};
			idle_grp_r[15:13] <= {3{nxt_idle_m[1]}};
			is_idle_drep_a[11:0]  <= {12{nxt_idle_m[1]}};
			is_idle_drep_a[16]    <= nxt_idle_m[1];
			is_idle_drep_a[15:12] <= {4{nxt_idle_m[2]}};
			idle_eid_r[11:0]  <= {12{nxt_idle_m[2]}};
			idle_eid_r[15:12] <= {4{nxt_idle_m[3]}};
			idle_bsrc_r[11:0]  <= {12{nxt_idle_m[3]}};
			idle_bsrc_r[24:12] <= {13{nxt_idle_m[4]}};
			idle_bsrc_r[37:25] <= {13{nxt_idle_m[5]}};
			idle_bsrc_r[50:38] <= {13{nxt_idle_m[6]}};
			idle_bsrc_r[63:51] <= {13{nxt_idle_m[7]}};
			is_idle_drep <= {N_DREP{nxt_idle_m[8]}};
			r_st_row     <= nxt_row;
			r_st_row_ni  <= {9{nxt_row}};
			r_st_row_addr <= {4{nxt_row}};
			r_st_blend   <= nxt_blend;
			r_st_blend_ebl <= {8{r_st_bp2_bp[1]}};
			r_st_blend_xsh <= {7{r_st_bp2_bp[0]}};
			r_st_bcommit <= nxt_bcommit;
			r_st_rw1     <= nxt_rw1;
			r_st_rw2     <= nxt_rw2;
			r_st_rw3     <= nxt_rw3;
			r_st_rw4     <= nxt_rw4;
			r_st_rw5     <= nxt_rw5;
			r_st_rw6     <= nxt_rw6;
			r_st_rw6_crb <= {4{nxt_rw6}};
			r_st_rw6_sel <= {8{nxt_rw6}};
			r_st_rp      <= nxt_rp;
			r_st_rp2     <= nxt_rp2;
			r_st_rp2_crb <= {4{nxt_rp2}};
			r_st_lp      <= nxt_lp;
			r_st_lp_wd   <= {8{nxt_lp}};
			r_st_look    <= nxt_look;
			r_st_look_rw <= {7{nxt_look}};
			r_st_evw     <= nxt_evw;
			r_st_fill    <= nxt_fill;
			r_st_fill_fw <= {N_FW{nxt_fill_fw}};
			r_st_fill_et <= {4{nxt_fill}};
			r_st_bp1     <= nxt_bp1;
			r_st_bp1_c   <= {3{nxt_bp1}};
			r_st_bp2     <= nxt_bp2;
			r_st_bp2_pz  <= nxt_bp2;
			r_st_bp2_c   <= {3{nxt_bp2}};
			r_st_bp2_bp  <= {4{nxt_bp2}};
			r_st_bwait   <= nxt_bwait;
			r_st_bwait_fsm <= nxt_bwait;
			r_st_bwait_lce <= nxt_bwait;
			r_st_bwait_lpe <= {10{nxt_bwait}};
			r_st_bwait_c <= {3{nxt_bwait}};
			bwait_cw     <= {10{nxt_bwait_cw}};
			r_st_flush_prep <= nxt_flush_prep;
			r_st_fp_wd   <= {8{nxt_flush_prep}};
			r_st_flush   <= nxt_flush;
			r_st_flush_rw <= {7{nxt_flush}};
			r_st_flw     <= nxt_flw;
			r_ev_any     <= ev[0] || ev[1];
			r_row_read_d1 <= {6{r_row_read}};
			r_row_read_fw <= {N_FW{r_row_read_d1[0]}};
			r_row_read_et <= {4{r_row_read_d1[5]}};
			for (i_rn = 0; i_rn < N_PRED; i_rn = i_rn + 1) begin
				r_row_read_ed0[i_rn] <= (i_rn < (N_PRED / 2)) ? r_row_read_d1[1] : r_row_read_d1[2];
				r_row_read_ed1[i_rn] <= (i_rn < (N_PRED / 2)) ? r_row_read_d1[3] : r_row_read_d1[4];
			end
			if (r_st_bp2_pz)
				r_pmask_z_ebl <= {10{(p_mask == 4'd0)}};
			if (r_st_rw6 || r_st_rp2) begin
				r_j_eq_pnl  <= (j == p_nl);
				r_row_drop  <= p_drop;
				r_row_lw    <= p_lw;
				r_row_multi <= p_multi;
				r_row_read  <= p_read;
				r_row_read_fill <= p_read;
				r_row_read_rw <= {7{p_read}};
			end
			if (r_st_bp1 || r_st_bp2 || r_st_bwait) begin
				r_j_eq_pnl <= (j == p_nl);
				r_g_eq_pnp <= (g_fsm == p_np);
				r_bl_multi <= p_multi;
				r_bl_multi_bp <= {4{p_multi}};
				r_bl_path  <= p_path;
				r_bl_path_fsm <= p_path;
				r_bl_path_lce <= p_path;
				r_bl_np_z  <= (p_np == 2'd0);
			end
			for (i_rn = 0; i_rn < 4; i_rn = i_rn + 1) g_fsm_bp[i_rn] <= g_nxt;
		end
	end
`endif

	/* Flat parallel next-value logic for r, j, g, ev, erd, idle, r_line_stream_ok (<= 7 cmos3, FO <= 16) */
`ifdef SYNTH_KINTEX7
	wire r_clr0 =
		(idle_grp[10] && !di_valid && !s1_v && !pipe_busy && (idle == 5'd16) && r_ev_any) ||
`elsif SYNTH_KINTEX_ULTRASCALE
	wire r_clr0 =
		(idle_grp[10] && !di_valid && !s1_v && !pipe_busy && (idle == 5'd16) && r_ev_any) ||
`else
	wire r_clr0 =
		(idle_grp_r[12] && !s1_or_di_v && !pipe_busy && (idle == 5'd16) && r_ev_any) ||
`endif
		r_st_rw1 ||
		(r_st_row && (r_row_drop || (!r_row_lw && r_fsm && r_row_multi && r_j_eq_pnl))) ||
		(blend_fin_go && ((!r_bl_multi && r_g_eq_pnp) || (r_bl_multi && r_j_eq_pnl && r_fsm))) ||
		(r_st_flush && !r_edirty_nz && r_fsm);
`ifdef SYNTH_KINTEX7
	wire r_set1 =
		(r_st_row && !r_row_drop && !r_row_lw && !(r_row_multi && !r_j_eq_pnl) && !r_fsm) ||
		(r_st_look && r_look_hit && !r_row_multi) ||
		(r_st_fill && fill_done && !r_row_multi) ||
		(blend_fin_go && r_bl_multi && r_j_eq_pnl && !r_fsm) ||
		(r_st_flush && !r_edirty_nz && !r_fsm);
	wire r_nxt = r_set1 || (r_fsm && !r_clr0);
`elsif SYNTH_KINTEX_ULTRASCALE
	wire r_set1 =
		(r_st_row && !r_row_drop && !r_row_lw && !(r_row_multi && !r_j_eq_pnl) && !r_fsm) ||
		(r_st_look && r_look_hit && !r_row_multi) ||
		(r_st_fill && fill_done && !r_row_multi) ||
		(blend_fin_go && r_bl_multi && r_j_eq_pnl && !r_fsm) ||
		(r_st_flush && !r_edirty_nz && !r_fsm);
	wire r_nxt = r_set1 || (r_fsm && !r_clr0);
`else
	wire r_set1 =
		(r_st_row && !r_row_drop && !r_row_lw && !(r_row_multi && !r_j_eq_pnl) && !r_fsm) ||
		(r_st_look && r_look_hit && !r_row_multi) ||
		(r_st_fill && fill_done && !r_row_multi) ||
		(blend_fin_go && r_bl_multi && r_j_eq_pnl && !r_fsm) ||
		(r_st_flush && !r_edirty_nz && !r_fsm);
	localparam integer N_RN = 15;
	(* keep = "true", dont_touch = "true" *) reg [N_RN-1:0] r_fsm_rn;
	wire [N_RN-1:0] r_nxt_g;
	generate
	for (gh = 0; gh < N_RN; gh = gh + 1) begin : g_rn
		assign r_nxt_g[gh] = r_set1 || (r_fsm_rn[gh] && !r_clr0);
	end
	endgenerate
	wire r_nxt = r_nxt_g[0];
`endif

	wire j_clr0 =
		r_st_rw1 ||
		(r_st_row && (r_row_drop || (!r_row_lw && !(r_row_multi && !r_j_eq_pnl)))) ||
		(blend_fin_go && (!r_bl_multi || r_j_eq_pnl)) ||
		(r_st_flush && !r_edirty_nz && r_fsm);
	wire j_inc =
		(r_st_row && !r_row_drop && !r_row_lw && r_row_multi && !r_j_eq_pnl) ||
		(blend_fin_go && r_bl_multi && !r_j_eq_pnl);
	wire [1:0] j_nxt = j_inc ? j1 : (j_clr0 ? 2'd0 : j);

	wire g_clr0 =
		r_st_rw1 ||
		(r_st_row && (r_row_drop || (!r_row_lw && !(r_row_multi && !r_j_eq_pnl) && (r_fsm || !r_row_multi) && r_row_multi))) ||
		(r_st_look && r_look_hit) ||
		(r_st_fill && fill_done) ||
		(blend_fin_go && (!r_bl_multi ? r_g_eq_pnp : (!r_j_eq_pnl ? 1'b0 : r_fsm))) ||
		(r_st_flush && !r_edirty_nz && r_fsm);
	wire g_inc = blend_fin_go && !r_bl_multi && !r_g_eq_pnp;
	wire [1:0] g_nxt = g_inc ? g1 : (g_clr0 ? 2'd0 : g);

	wire tag_x0_hi_z = (tag_x0_r[LA_W-1 : TAG_CMP_BITS] == {(LA_W-TAG_CMP_BITS){1'b0}});
	wire tag_x1_hi_z = (tag_x1_r[LA_W-1 : TAG_CMP_BITS] == {(LA_W-TAG_CMP_BITS){1'b0}});
	wire bp2_stream_ok = r_scfg_tag_ok && r_scfg_ev_ok && !r_bl_multi && r_bl_np_z && (r_bl_path == 2'd0) && tag_x0_hi_z && tag_x1_hi_z;
	reg r_pipe_v_04_nz;

`ifdef SYNTH_KINTEX7
	genvar gcwr;
	generate
	for (gcwr = 0; gcwr < N_BE16; gcwr = gcwr + 1) begin : g_cwr
		always @(posedge clk or posedge rst_sync_t[gcwr % 4]) begin
			if (rst_sync_t[gcwr % 4])
				commit_wr0_en[16 * gcwr +: 16] <= 16'd0;
			else
				commit_wr0_en[16 * gcwr +: 16] <= lce_leaf[2 * N_PRED + gcwr] ? pre_wr0_en[16 * gcwr +: 16] : 16'd0;
		end
		always @(posedge clk or posedge rst_sync_t[4 + (gcwr % 4)]) begin
			if (rst_sync_t[4 + (gcwr % 4)])
				commit_wr1_en[16 * gcwr +: 16] <= 16'd0;
			else
				commit_wr1_en[16 * gcwr +: 16] <= lce_leaf[2 * N_PRED + N_BE16 + gcwr] ? pre_wr1_en[16 * gcwr +: 16] : 16'd0;
		end
	end
	for (gcwr = 0; gcwr < N_PRED; gcwr = gcwr + 1) begin : g_wdce
		always @(posedge clk or posedge rst_sync_t[8 + (gcwr / 16)]) begin
			if (rst_sync_t[8 + (gcwr / 16)])
				r_wdata_ce_r[gcwr] <= 1'b0;
			else
				r_wdata_ce_r[gcwr] <= r_st_lp || r_st_flush_prep;
		end
	end
	endgenerate
	always @(posedge clk or posedge rst_sync_t[10]) begin
		if (rst_sync_t[10]) begin
			release_valid <= 1'b0;
			release_id    <= 4'd0;
			release_oh    <= 16'd0;
		end else if (commit_v && commit_is_stream) begin
			release_valid <= 1'b1;
			release_id    <= commit_id;
			release_oh    <= {
				(commit_id == 4'd15), (commit_id == 4'd14), (commit_id == 4'd13), (commit_id == 4'd12),
				(commit_id == 4'd11), (commit_id == 4'd10), (commit_id == 4'd9),  (commit_id == 4'd8),
				(commit_id == 4'd7),  (commit_id == 4'd6),  (commit_id == 4'd5),  (commit_id == 4'd4),
				(commit_id == 4'd3),  (commit_id == 4'd2),  (commit_id == 4'd1),  (commit_id == 4'd0)
			};
		end else begin
			release_valid <= 1'b0;
			release_oh    <= 16'd0;
		end
	end
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			fsm_b_valid <= 1'b0;
			f_go <= 1'b0;
			r <= 1'b0; r_fsm <= 1'b0; r_fill <= 1'b0; r_tag <= 1'b0;
			r_req_ln <= 1'b0; r_dty_lo <= 1'b0; r_dty_hi <= 1'b0;
			j <= 2'd0;
			j_wpix <= 2'd0;
			g <= 2'd0;
			g_fsm <= 2'd0;
			req_valid <= 1'b0;
			wait_rsp <= 1'b0;
			ev[0] <= 1'b0;
			ev[1] <= 1'b0;
			erd[0] <= 1'b0;
			erd[1] <= 1'b0;
			line_match_valid <= 1'b0;
			stream_cfg_ok <= 1'b0;
			r_line_stream_ok <= 1'b0;
			line_stream_ok_drep <= {N_DREP{1'b0}};
			off[0] <= {LINE_SHIFT{1'b0}};
			off[1] <= {LINE_SHIFT{1'b0}};
			off_p1[0] <= {LINE_SHIFT{1'b0}};
			off_p1[1] <= {LINE_SHIFT{1'b0}};
			cached_row_base0 <= 32'd0;
			cached_row_base1 <= 32'd0;
			cached_multi <= 1'b0;
			cached_np <= 2'd0;
			cached_path <= 2'd0;
			cached_read <= 1'b0;
			idle <= 5'd0;
			pipe_v <= 11'd0;
			pipe_v0_drep <= {N_DREP{1'b0}};
			r_pipe_nz_0 <= 1'b0;
			r_pipe_v_04_nz <= 1'b0;
			r_pipe_hi_empty <= 1'b1;
			pipe_hi_empty_drep <= {N_DREP{1'b1}};
			r_idle_is16 <= 1'b0;
			pipe_v0_bdst <= 8'd0;
			pipe_nz_1_r <= 1'b0;
			commit_v <= 1'b0;
			commit_v_rep <= {N_CREP{1'b0}};
			commit_is_stream <= 1'b0;
			commit_id <= 4'd0;
			commit_wr0_en <= {LINE_BYTES{1'b0}};
			commit_wr1_en <= {LINE_BYTES{1'b0}};
			bwait_d1 <= 1'b0;
			r_look_hit <= 1'b0;
			r_edirty_nz <= 1'b0;
			r_pmask <= 4'd0;
			r_pmask_z <= 1'b0;
			s1_sh0 <= 1'b0;
			s1_sh1 <= 1'b0;
			s1_sh0_drep <= {N_DREP{1'b0}};
			s1_sh1_drep <= {N_DREP{1'b0}};
		end else begin
			if (!idle_grp[7] || di_ready) begin
				s1_sh0 <= s1_sh0_nxt;
				s1_sh1 <= s1_sh1_nxt;
			end
			for (i_dr = 0; i_dr < N_DREP; i_dr = i_dr + 1) begin
				if (!is_idle_drep[i_dr] || ((i_dr < 5) ? di_ready_rep[47] : di_ready_rep[129])) begin
					s1_sh0_drep[i_dr] <= s1_sh0_nxt;
					s1_sh1_drep[i_dr] <= s1_sh1_nxt;
				end
			end
			fsm_b_valid <= r_st_blend && !r_pmask_z && (r_bl_path == 2'd0);
			f_go        <= r_st_blend && !r_pmask_z && (r_bl_path == 2'd1);
			if (req_valid && req_ready) begin
				req_valid <= 1'b0;
				wait_rsp <= 1'b1;
			end else if (req_go_w) begin
				req_valid <= 1'b1;
			end
`ifdef SYNTH_KINTEX7
			if (req_go_wr_b)
				req_write <= req_wr_go_w;
`else
			if (req_go_w)
				req_write <= req_wr_go_w;
`endif
			if (req_go_leaf[N_BE16 + 0])
				req_line[15:0] <= req_wr_leaf[N_BE16 + 0] ? etag[r_req_ln][15:0] : addr_ext[LINE_SHIFT +: 16];
			if (req_go_leaf[N_BE16 + 1])
				req_line[LA_W-1:16] <= req_wr_leaf[N_BE16 + 1] ? etag[r_req_ln][LA_W-1:16] : addr_ext[ADDR_W-1 : LINE_SHIFT+16];
			for (l = 0; l < N_BE16; l = l + 1) begin
				if (req_wr_leaf[l])
					req_be[16 * l +: 16] <= (l < (N_BE16/2) ? r_dty_lo : r_dty_hi) ? edirty[1][16 * l +: 16] : edirty[0][16 * l +: 16];
				else if (req_rd_leaf[l])
					req_be[16 * l +: 16] <= 16'd0;
			end
			for (l = 0; l < N_PRED; l = l + 1) begin
				if (r_wdata_ce_r[l])
					req_wdata[16 * l +: 16] <= r_wdata_leaf[l] ? edat[1][16 * l +: 16] : edat[0][16 * l +: 16];
			end
			if (rsp_valid)
				wait_rsp <= 1'b0;

			/* Advance 11-stage streaming shift register */
			pipe_nz_1_r <= (pipe_v[9:5] != 5'd0) || lce_leaf[N_LCE - 1];
			r_pipe_v_04_nz <= do_stream_pv || (pipe_v[3:0] != 4'd0);
			r_pipe_nz_0 <= do_stream_pv || r_pipe_v_04_nz;
			r_pipe_hi_empty <= (pipe_v[9:0] == 10'd0) && !lce_leaf[N_LCE - 1];
			pipe_hi_empty_drep <= {N_DREP{(pipe_v[9:0] == 10'd0) && !lce_leaf[N_LCE - 1]}};
			pipe_v0_drep <= {N_DREP{do_stream_drep}};
			pipe_v0_bdst <= {8{do_stream_bdst}};
			pipe_v[0] <= do_stream_pv;
			for (ps_i = 1; ps_i <= 10; ps_i = ps_i + 1)
				pipe_v[ps_i] <= pipe_v[ps_i - 1];

			if (do_stream) begin
				pipe_id[0] <= alloc_id;
				pipe_soff[0] <= {str_line_off_p1, str_line_off, str_line_off_p1, str_line_off};
				pipe_mask[0] <= s0_mask;
				pipe_ent[0] <= 4'b1100;
				pipe_ps[0] <= cached_ps;
				pipe_lm[0] <= cached_lm;
			end
			for (ps_i = 1; ps_i <= 9; ps_i = ps_i + 1) begin
				if (pipe_v[ps_i - 1]) begin
					pipe_ent[ps_i] <= pipe_ent[ps_i - 1];
					pipe_ps[ps_i] <= pipe_ps[ps_i - 1];
					pipe_lm[ps_i] <= pipe_lm[ps_i - 1];
				end
				if (pipe_v_id_b[ps_i - 1]) begin
					pipe_id[ps_i] <= pipe_id[ps_i - 1];
					pipe_soff[ps_i] <= pipe_soff[ps_i - 1];
				end
				if (pipe_v_msk_b[ps_i - 1])
					pipe_mask[ps_i] <= pipe_mask[ps_i - 1];
			end
			if (pipe_v[9])
				pipe_id[10] <= pipe_id[9];

			/* Stage B -> C: pre-gate commit_wr0_en and commit_wr1_en with lce_leaf every cycle */
			commit_v <= lce_leaf[N_LCE - 1];
			if (lce_leaf[N_LCE - 1]) begin
				commit_is_stream <= pipe_v[10] && b_rvalid;
				commit_id <= pipe_id[10];
			end

			r <= r_nxt; r_fsm <= r_nxt; r_fill <= r_nxt; r_tag <= r_nxt;
			r_req_ln <= r_nxt; r_dty_lo <= r_nxt; r_dty_hi <= r_nxt;
			j <= j_nxt;
			j_wpix <= j_nxt;
			g <= g_nxt;
			g_fsm <= g_nxt;

			if (st_we || r_st_rw1 || r_st_evw || r_st_flush_prep) begin
				line_match_valid <= 1'b0;
				stream_cfg_ok <= 1'b0;
				r_line_stream_ok <= 1'b0;
			line_stream_ok_drep <= {N_DREP{1'b0}};
			end else if (r_st_bp2 && !r_bl_multi && g_fsm == 2'd0) begin
				line_match_valid <= 1'b1;
				stream_cfg_ok <= bp2_stream_ok;
				r_line_stream_ok <= bp2_stream_ok;
				line_stream_ok_drep <= {N_DREP{bp2_stream_ok}};
			end

			if ((idle_grp[7] && (di_valid || s1_v)) || (r_st_flush && !r_edirty_nz && r_fsm)) begin
				idle <= 5'd0;
				r_idle_is16 <= 1'b0;
			end else if (idle_grp[7] && !pipe_busy && (idle != 5'd16)) begin
				idle <= idle1;
				r_idle_is16 <= (idle == 5'd15);
			end

			if (r_st_fill && fill_done) begin
				ev[r_fill] <= 1'b1;
				erd[r_fill] <= r_row_read;
			end else if (r_st_flush && !r_edirty_nz) begin
				ev[r_fill] <= 1'b0;
			end

			if (r_st_lp) begin
				off[r] <= addr[LINE_SHIFT-1:0];
				off_p1[r] <= off_p1_comb;
				r_look_hit <= hit;
				r_edirty_nz <= ev[r_tag] && edirty_nz;
			end
			if (r_st_flush_prep)
				r_edirty_nz <= ev[r_tag] && edirty_nz;

			if (r_st_bp1) begin
				r_scfg_tag_ok <= rb0_aligned_r && rb1_aligned_r;
				r_scfg_ev_ok <= ev[0] && ev[1] &&
					(mask[7:0] != 8'd0) && (mask[15:8] != 8'd0) &&
					(erd[0] || !r_row_read) && (erd[1] || !r_row_read);
			end
			if (r_st_bp2) begin
				r_pmask <= p_mask;
				r_pmask_z <= (p_mask == 4'd0);
			end
			if (r_st_blend && !r_pmask_z)
				bwait_d1 <= 1'b0;
			else if (r_st_bwait)
				bwait_d1 <= 1'b1;
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gcwr;
	generate
	for (gcwr = 0; gcwr < N_BE16; gcwr = gcwr + 1) begin : g_cwr
		always @(posedge clk or posedge rst_sync_t[gcwr % 4]) begin
			if (rst_sync_t[gcwr % 4])
				commit_wr0_en[16 * gcwr +: 16] <= 16'd0;
			else
				commit_wr0_en[16 * gcwr +: 16] <= lce_leaf[2 * N_PRED + gcwr] ? pre_wr0_en[16 * gcwr +: 16] : 16'd0;
		end
		always @(posedge clk or posedge rst_sync_t[4 + (gcwr % 4)]) begin
			if (rst_sync_t[4 + (gcwr % 4)])
				commit_wr1_en[16 * gcwr +: 16] <= 16'd0;
			else
				commit_wr1_en[16 * gcwr +: 16] <= lce_leaf[2 * N_PRED + N_BE16 + gcwr] ? pre_wr1_en[16 * gcwr +: 16] : 16'd0;
		end
	end
	for (gcwr = 0; gcwr < N_PRED; gcwr = gcwr + 1) begin : g_wdce
		always @(posedge clk or posedge rst_sync_t[8 + (gcwr / 16)]) begin
			if (rst_sync_t[8 + (gcwr / 16)])
				r_wdata_ce_r[gcwr] <= 1'b0;
			else
				r_wdata_ce_r[gcwr] <= r_st_lp || r_st_flush_prep;
		end
	end
	endgenerate
	always @(posedge clk or posedge rst_sync_t[10]) begin
		if (rst_sync_t[10]) begin
			release_valid <= 1'b0;
			release_id    <= 4'd0;
			release_oh    <= 16'd0;
		end else if (commit_v && commit_is_stream) begin
			release_valid <= 1'b1;
			release_id    <= commit_id;
			release_oh    <= {
				(commit_id == 4'd15), (commit_id == 4'd14), (commit_id == 4'd13), (commit_id == 4'd12),
				(commit_id == 4'd11), (commit_id == 4'd10), (commit_id == 4'd9),  (commit_id == 4'd8),
				(commit_id == 4'd7),  (commit_id == 4'd6),  (commit_id == 4'd5),  (commit_id == 4'd4),
				(commit_id == 4'd3),  (commit_id == 4'd2),  (commit_id == 4'd1),  (commit_id == 4'd0)
			};
		end else begin
			release_valid <= 1'b0;
			release_oh    <= 16'd0;
		end
	end
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			fsm_b_valid <= 1'b0;
			f_go <= 1'b0;
			r <= 1'b0; r_fsm <= 1'b0; r_fill <= 1'b0; r_tag <= 1'b0;
			r_req_ln <= 1'b0; r_dty_lo <= 1'b0; r_dty_hi <= 1'b0;
			j <= 2'd0;
			j_wpix <= 2'd0;
			g <= 2'd0;
			g_fsm <= 2'd0;
			req_valid <= 1'b0;
			wait_rsp <= 1'b0;
			ev[0] <= 1'b0;
			ev[1] <= 1'b0;
			erd[0] <= 1'b0;
			erd[1] <= 1'b0;
			line_match_valid <= 1'b0;
			stream_cfg_ok <= 1'b0;
			r_line_stream_ok <= 1'b0;
			line_stream_ok_drep <= {N_DREP{1'b0}};
			off[0] <= {LINE_SHIFT{1'b0}};
			off[1] <= {LINE_SHIFT{1'b0}};
			off_p1[0] <= {LINE_SHIFT{1'b0}};
			off_p1[1] <= {LINE_SHIFT{1'b0}};
			cached_row_base0 <= 32'd0;
			cached_row_base1 <= 32'd0;
			cached_multi <= 1'b0;
			cached_np <= 2'd0;
			cached_path <= 2'd0;
			cached_read <= 1'b0;
			idle <= 5'd0;
			pipe_v <= 11'd0;
			pipe_v0_drep <= {N_DREP{1'b0}};
			r_pipe_nz_0 <= 1'b0;
			r_pipe_v_04_nz <= 1'b0;
			r_pipe_hi_empty <= 1'b1;
			pipe_hi_empty_drep <= {N_DREP{1'b1}};
			r_idle_is16 <= 1'b0;
			pipe_v0_bdst <= 8'd0;
			pipe_nz_1_r <= 1'b0;
			commit_v <= 1'b0;
			commit_v_rep <= {N_CREP{1'b0}};
			commit_is_stream <= 1'b0;
			commit_id <= 4'd0;
			commit_wr0_en <= {LINE_BYTES{1'b0}};
			commit_wr1_en <= {LINE_BYTES{1'b0}};
			bwait_d1 <= 1'b0;
			r_look_hit <= 1'b0;
			r_edirty_nz <= 1'b0;
			r_pmask <= 4'd0;
			r_pmask_z <= 1'b0;
			s1_sh0 <= 1'b0;
			s1_sh1 <= 1'b0;
			s1_sh0_drep <= {N_DREP{1'b0}};
			s1_sh1_drep <= {N_DREP{1'b0}};
		end else begin
			if (!idle_grp[7] || di_ready) begin
				s1_sh0 <= s1_sh0_nxt;
				s1_sh1 <= s1_sh1_nxt;
			end
			for (i_dr = 0; i_dr < N_DREP; i_dr = i_dr + 1) begin
				if (!is_idle_drep[i_dr] || ((i_dr < 5) ? di_ready_rep[47] : di_ready_rep[129])) begin
					s1_sh0_drep[i_dr] <= s1_sh0_nxt;
					s1_sh1_drep[i_dr] <= s1_sh1_nxt;
				end
			end
			fsm_b_valid <= r_st_blend && !r_pmask_z && (r_bl_path == 2'd0);
			f_go        <= r_st_blend && !r_pmask_z && (r_bl_path == 2'd1);
			if (req_valid && req_ready) begin
				req_valid <= 1'b0;
				wait_rsp <= 1'b1;
			end else if (req_go_w) begin
				req_valid <= 1'b1;
			end
`ifdef SYNTH_KINTEX7
			if (req_go_wr_b)
				req_write <= req_wr_go_w;
`else
			if (req_go_w)
				req_write <= req_wr_go_w;
`endif
			if (req_go_leaf[N_BE16 + 0])
				req_line[15:0] <= req_wr_leaf[N_BE16 + 0] ? etag[r_req_ln][15:0] : addr_ext[LINE_SHIFT +: 16];
			if (req_go_leaf[N_BE16 + 1])
				req_line[LA_W-1:16] <= req_wr_leaf[N_BE16 + 1] ? etag[r_req_ln][LA_W-1:16] : addr_ext[ADDR_W-1 : LINE_SHIFT+16];
			for (l = 0; l < N_BE16; l = l + 1) begin
				if (req_wr_leaf[l])
					req_be[16 * l +: 16] <= (l < (N_BE16/2) ? r_dty_lo : r_dty_hi) ? edirty[1][16 * l +: 16] : edirty[0][16 * l +: 16];
				else if (req_rd_leaf[l])
					req_be[16 * l +: 16] <= 16'd0;
			end
			for (l = 0; l < N_PRED; l = l + 1) begin
				if (r_wdata_ce_r[l])
					req_wdata[16 * l +: 16] <= r_wdata_leaf[l] ? edat[1][16 * l +: 16] : edat[0][16 * l +: 16];
			end
			if (rsp_valid)
				wait_rsp <= 1'b0;

			/* Advance 11-stage streaming shift register */
			pipe_nz_1_r <= (pipe_v[9:5] != 5'd0) || lce_leaf[N_LCE - 1];
			r_pipe_v_04_nz <= do_stream_pv || (pipe_v[3:0] != 4'd0);
			r_pipe_nz_0 <= do_stream_pv || r_pipe_v_04_nz;
			r_pipe_hi_empty <= (pipe_v[9:0] == 10'd0) && !lce_leaf[N_LCE - 1];
			pipe_hi_empty_drep <= {N_DREP{(pipe_v[9:0] == 10'd0) && !lce_leaf[N_LCE - 1]}};
			pipe_v0_drep <= {N_DREP{do_stream_drep}};
			pipe_v0_bdst <= {8{do_stream_bdst}};
			pipe_v[0] <= do_stream_pv;
			for (ps_i = 1; ps_i <= 10; ps_i = ps_i + 1)
				pipe_v[ps_i] <= pipe_v[ps_i - 1];

			if (do_stream) begin
				pipe_id[0] <= alloc_id;
				pipe_soff[0] <= {str_line_off_p1, str_line_off, str_line_off_p1, str_line_off};
				pipe_mask[0] <= s0_mask;
				pipe_ent[0] <= 4'b1100;
				pipe_ps[0] <= cached_ps;
				pipe_lm[0] <= cached_lm;
			end
			for (ps_i = 1; ps_i <= 9; ps_i = ps_i + 1) begin
				if (pipe_v[ps_i - 1]) begin
					pipe_ent[ps_i] <= pipe_ent[ps_i - 1];
					pipe_ps[ps_i] <= pipe_ps[ps_i - 1];
					pipe_lm[ps_i] <= pipe_lm[ps_i - 1];
				end
				if (pipe_v_id_b[ps_i - 1]) begin
					pipe_id[ps_i] <= pipe_id[ps_i - 1];
					pipe_soff[ps_i] <= pipe_soff[ps_i - 1];
				end
				if (pipe_v_msk_b[ps_i - 1])
					pipe_mask[ps_i] <= pipe_mask[ps_i - 1];
			end
			if (pipe_v[9])
				pipe_id[10] <= pipe_id[9];

			/* Stage B -> C: pre-gate commit_wr0_en and commit_wr1_en with lce_leaf every cycle */
			commit_v <= lce_leaf[N_LCE - 1];
			if (lce_leaf[N_LCE - 1]) begin
				commit_is_stream <= pipe_v[10] && b_rvalid;
				commit_id <= pipe_id[10];
			end

			r <= r_nxt; r_fsm <= r_nxt; r_fill <= r_nxt; r_tag <= r_nxt;
			r_req_ln <= r_nxt; r_dty_lo <= r_nxt; r_dty_hi <= r_nxt;
			j <= j_nxt;
			j_wpix <= j_nxt;
			g <= g_nxt;
			g_fsm <= g_nxt;

			if (st_we || r_st_rw1 || r_st_evw || r_st_flush_prep) begin
				line_match_valid <= 1'b0;
				stream_cfg_ok <= 1'b0;
				r_line_stream_ok <= 1'b0;
			line_stream_ok_drep <= {N_DREP{1'b0}};
			end else if (r_st_bp2 && !r_bl_multi && g_fsm == 2'd0) begin
				line_match_valid <= 1'b1;
				stream_cfg_ok <= bp2_stream_ok;
				r_line_stream_ok <= bp2_stream_ok;
				line_stream_ok_drep <= {N_DREP{bp2_stream_ok}};
			end

			if ((idle_grp[7] && (di_valid || s1_v)) || (r_st_flush && !r_edirty_nz && r_fsm)) begin
				idle <= 5'd0;
				r_idle_is16 <= 1'b0;
			end else if (idle_grp[7] && !pipe_busy && (idle != 5'd16)) begin
				idle <= idle1;
				r_idle_is16 <= (idle == 5'd15);
			end

			if (r_st_fill && fill_done) begin
				ev[r_fill] <= 1'b1;
				erd[r_fill] <= r_row_read;
			end else if (r_st_flush && !r_edirty_nz) begin
				ev[r_fill] <= 1'b0;
			end

			if (r_st_lp) begin
				off[r] <= addr[LINE_SHIFT-1:0];
				off_p1[r] <= off_p1_comb;
				r_look_hit <= hit;
				r_edirty_nz <= ev[r_tag] && edirty_nz;
			end
			if (r_st_flush_prep)
				r_edirty_nz <= ev[r_tag] && edirty_nz;

			if (r_st_bp1) begin
				r_scfg_tag_ok <= rb0_aligned_r && rb1_aligned_r;
				r_scfg_ev_ok <= ev[0] && ev[1] &&
					(mask[7:0] != 8'd0) && (mask[15:8] != 8'd0) &&
					(erd[0] || !r_row_read) && (erd[1] || !r_row_read);
			end
			if (r_st_bp2) begin
				r_pmask <= p_mask;
				r_pmask_z <= (p_mask == 4'd0);
			end
			if (r_st_blend && !r_pmask_z)
				bwait_d1 <= 1'b0;
			else if (r_st_bwait)
				bwait_d1 <= 1'b1;
		end
	end
`else
	(* keep = "true", dont_touch = "true" *) reg pipe_v7_a, pipe_v7_b;
	(* keep = "true", dont_touch = "true" *) reg [8:0] pv8_g;
	(* keep = "true", dont_touch = "true" *) reg pv9_he;
	wire latch_commit_en_a = (pipe_v[10] && b_rvalid) || (r_st_bwait_lce && p_ready_lce);
	wire pipe_v_nz04_w = (pipe_v[4:0] != 5'd0);
	wire pipe_v_nz59_w = (pipe_v[9:5] != 5'd0);
	wire pipe_v_z_9_0_w = !pipe_v_nz04_w && !pipe_v_nz59_w && !pv9_he;
	wire req_go_fw = req_wr_go_w || req_rd_go_w;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fsm_b_valid <= 1'b0;
			f_go <= 1'b0;
			r <= 1'b0; r_fsm <= 1'b0; r_fill <= 1'b0; r_tag <= 1'b0;
			r_req_ln <= 1'b0; r_dty_lo <= 1'b0; r_dty_hi <= 1'b0;
			r_wpix_r <= 1'b0; r_crb_r <= 2'd0; r_req_ln_rep <= 4'd0;
			r_fsm_rn <= {N_RN{1'b0}}; r_tag_cmp <= 3'd0;
			r_dty_cd_r <= 8'd0; r_dty_be_r <= 8'd0;
			r_edclr_r <= {(2*N_BE16){1'b0}}; r_fill_edclr <= {(2*N_BE16){1'b0}};
			r_fill_fw0 <= {N_NIB{1'b0}}; r_fill_fw1 <= {N_NIB{1'b0}}; r_wdata_r <= {N_NIB{1'b0}};
			r_look_hit_rw <= 7'd0; r_edirty_nz_rw <= 7'd0; r_fill_et <= 4'd0;
			j <= 2'd0;
			j_wpix <= 2'd0;
			g <= 2'd0;
			g_fsm <= 2'd0;
			req_valid <= 1'b0; req_valid_fw <= 4'd0;
			wait_rsp <= 1'b0;  wait_rsp_fw <= 4'd0;
			ev[0] <= 1'b0;
			ev[1] <= 1'b0;
			erd[0] <= 1'b0;
			erd[1] <= 1'b0;
			line_match_valid <= 1'b0;
			stream_cfg_ok <= 1'b0;
			r_line_stream_ok <= 1'b0;
			line_stream_ok_drep <= {N_DREP{1'b0}};
			off[0] <= {LINE_SHIFT{1'b0}};
			off[1] <= {LINE_SHIFT{1'b0}};
			off_p1[0] <= {LINE_SHIFT{1'b0}};
			off_p1[1] <= {LINE_SHIFT{1'b0}};
			cached_row_base0 <= 32'd0;
			cached_row_base1 <= 32'd0;
			cached_multi <= 1'b0;
			cached_np <= 2'd0;
			cached_path <= 2'd0;
			cached_read <= 1'b0;
			idle <= 5'd0;
			pipe_v <= 11'd0;
			pipe_v7_a <= 1'b0; pipe_v7_b <= 1'b0;
			pv8_g <= 9'd0;
			pv9_he <= 1'b0;
			pv9_pre_r <= {(5*N_BGRP){1'b0}};
			pv9_u8_r <= 12'd0;
			pv9_lpe <= {N_LPE_P{1'b0}};
			pv10_cw <= {N_CW_P{1'b0}};
			pipe_v0_drep <= {N_DREP{1'b0}};
			r_pipe_nz_0 <= 1'b0;
			r_pipe_v_04_nz <= 1'b0;
			r_pipe_hi_empty <= 1'b1;
			pipe_hi_empty_drep <= {N_DREP{1'b1}};
			r_idle_is16 <= 1'b0;
			pipe_v0_bdst <= 8'd0;
			pipe_v0_bdst_a <= 16'd0;
			pipe_nz_1_r <= 1'b0;
			commit_v <= 1'b0;
			commit_v_rep <= {N_CREP{1'b0}};
			commit_v_rep_a <= {(2*N_BE16){1'b0}};
			commit_is_stream <= 1'b0;
			commit_id <= 4'd0;
			commit_wr0_en <= {LINE_BYTES{1'b0}};
			commit_wr1_en <= {LINE_BYTES{1'b0}};
			bwait_d1 <= 1'b0; bwait_d1_fsm <= 1'b0; bwait_d1_lce <= 1'b0; bwait_d1_lpe <= 10'd0;
			r_look_hit <= 1'b0;
			r_edirty_nz <= 1'b0;
			r_wdata_ce_r <= {N_NIB{1'b0}};
			r_pmask <= 4'd0;
			r_pmask_z <= 1'b0;
			s1_sh <= 1'b0; s1_sh_drep <= {N_DREP{1'b0}};
			s1_sh0 <= 1'b0; s1_sh1 <= 1'b0;
			s1_sh0_drep <= {N_DREP{1'b0}}; s1_sh1_drep <= {N_DREP{1'b0}};
			release_valid <= 1'b0;
			release_id <= 4'd0;
			release_oh <= 16'd0;
		end else begin
			if (!idle_grp_r[12] || s1_ce_leaf[42]) begin
				s1_sh <= s1_sh_nxt;
				s1_sh0 <= s1_sh0_nxt;
				s1_sh1 <= s1_sh1_nxt;
			end
			for (i_dr = 0; i_dr < N_DREP; i_dr = i_dr + 1) begin
				if (!idle_grp_r[12] || di_ready_rep[96 + i_dr]) begin
					s1_sh_drep[i_dr] <= s1_sh_nxt;
					s1_sh0_drep[i_dr] <= s1_sh0_nxt;
					s1_sh1_drep[i_dr] <= s1_sh1_nxt;
				end
			end
			fsm_b_valid <= r_st_blend && !r_pmask_z && (r_bl_path == 2'd0);
			f_go        <= r_st_blend && !r_pmask_z && (r_bl_path == 2'd1);
			for (l = 0; l < N_NIB; l = l + 1)
				r_wdata_ce_r[l] <= r_st_lp_wd[l / ((N_NIB + 7) / 8)] || r_st_fp_wd[l / ((N_NIB + 7) / 8)];
			if (req_valid && req_ready) begin
				req_valid <= 1'b0;
				wait_rsp <= 1'b1;
			end else if (req_go_w) begin
				req_valid <= 1'b1;
			end
			for (l = 0; l < 4; l = l + 1) begin
				if (req_valid_fw[l] && req_ready) begin
					req_valid_fw[l] <= 1'b0;
					wait_rsp_fw[l]  <= 1'b1;
				end else if (req_go_fw) begin
					req_valid_fw[l] <= 1'b1;
				end
			end
`ifdef SYNTH_KINTEX7
			if (req_go_wr_b)
				req_write <= req_wr_go_w;
`else
			if (req_go_w)
				req_write <= req_wr_go_w;
`endif
			if (req_go_a[0])
				req_line[5:0] <= req_wr_a[0] ?
					(r_req_ln_rep[0] ? etag[1][5:0] : etag[0][5:0]) :
					addr_ext[LINE_SHIFT +: 6];
			if (req_go_a[1])
				req_line[11:6] <= req_wr_a[1] ?
					{r_req_ln_rep[1] ? etag[1][11:8] : etag[0][11:8],
					 r_req_ln_rep[0] ? etag[1][7:6]  : etag[0][7:6]} :
					addr_ext[LINE_SHIFT+6 +: 6];
			if (req_go_a[2])
				req_line[17:12] <= req_wr_a[2] ?
					{r_req_ln_rep[2] ? etag[1][17:16] : etag[0][17:16],
					 r_req_ln_rep[1] ? etag[1][15:12] : etag[0][15:12]} :
					addr_ext[LINE_SHIFT+12 +: 6];
			if (req_go_a[3])
				req_line[23:18] <= req_wr_a[3] ?
					(r_req_ln_rep[2] ? etag[1][23:18] : etag[0][23:18]) :
					addr_ext[LINE_SHIFT+18 +: 6];
			if (LA_W > 24 && req_go_a[4])
				req_line[(LA_W > 24 ? 24 : 0) +: (LA_W > 24 ? LA_W-24 : 1)] <= req_line_hi_val;
			for (l = 0; l < N_BE16; l = l + 1) begin
				if (req_go_a[5 + (l % 2)]) begin
					req_be[16 * l +: 8]     <= req_wr_a[5 + (l % 2)] ? (r_dty_be_r[2 * l + 0] ? edirty[1][16 * l +: 8]     : edirty[0][16 * l +: 8])     : 8'd0;
					req_be[16 * l + 8 +: 8] <= req_wr_a[5 + (l % 2)] ? (r_dty_be_r[2 * l + 1] ? edirty[1][16 * l + 8 +: 8] : edirty[0][16 * l + 8 +: 8]) : 8'd0;
				end
			end
			for (l = 0; l < N_NIB; l = l + 1) begin
				if (r_wdata_ce_r[l])
					req_wdata[4 * l +: 4] <= r_wdata_leaf[l] ? edat[1][4 * l +: 4] : edat[0][4 * l +: 4];
			end
			if (rsp_valid) begin
				wait_rsp <= 1'b0;
				wait_rsp_fw <= 4'd0;
			end
			release_valid <= 1'b0;
			release_oh <= 16'd0;

			/* Advance 11-stage streaming shift register */
			pipe_nz_1_r <= pipe_v_nz59_w || latch_commit_en_a;
			r_pipe_v_04_nz <= do_stream || (pipe_v[3:0] != 4'd0);
			r_pipe_nz_0 <= do_stream || r_pipe_v_04_nz;
			r_pipe_hi_empty <= pipe_v_z_9_0_w && !latch_commit_en_a;
			pipe_hi_empty_drep <= {N_DREP{pipe_v_z_9_0_w && !latch_commit_en_a}};
			pipe_v0_drep <= {N_DREP{do_stream_b}};
			pipe_v0_bdst <= {8{do_stream}};
			pipe_v0_bdst_a[5:0]   <= {6{do_stream_b}};
			pipe_v0_bdst_a[15:6]  <= {10{do_stream_c}};
			pipe_v[0] <= do_stream;
			for (ps_i = 1; ps_i <= 10; ps_i = ps_i + 1)
				pipe_v[ps_i] <= (ps_i == 9) ? pv8_g[7] : pipe_v[ps_i - 1];
			pipe_v7_a <= pipe_v[6];
			pipe_v7_b <= pipe_v[6];
			pv8_g[4:0] <= {5{pipe_v7_a}};
			pv8_g[8:5] <= {4{pipe_v7_b}};
			pv9_he <= pv8_g[7];
			for (ps_i = 0; ps_i < 5 * N_BGRP; ps_i = ps_i + 1)
				pv9_pre_r[ps_i] <= pv8_g[ps_i / 12];
			pv9_u8_r[5:0]  <= {6{pv8_g[7]}};
			pv9_u8_r[11:6] <= {6{pv8_g[8]}};
			pv9_lpe  <= {N_LPE_P{pv8_g[7]}};
			pv10_cw  <= {N_CW_P{pipe_v[9]}};

			pipe_id[0] <= alloc_id;
			pipe_soff[0] <= {str_line_off_p1, str_line_off, str_line_off_p1, str_line_off};
			pipe_mask[0] <= s0_mask;
			pipe_ent[0] <= 4'b1100;
			pipe_ps[0] <= cached_ps;
			pipe_lm[0] <= cached_lm;
			for (ps_i = 1; ps_i <= 9; ps_i = ps_i + 1) begin
				pipe_id[ps_i] <= pipe_id[ps_i - 1];
				pipe_soff[ps_i] <= pipe_soff[ps_i - 1];
				pipe_mask[ps_i] <= pipe_mask[ps_i - 1];
				pipe_ent[ps_i] <= pipe_ent[ps_i - 1];
				pipe_ps[ps_i] <= pipe_ps[ps_i - 1];
				pipe_lm[ps_i] <= pipe_lm[ps_i - 1];
			end
			pipe_id[10] <= pipe_id[9];

			commit_v <= latch_commit_en_a;
			commit_v_rep_a <= {(2*N_BE16){latch_commit_en_a}};
			if (latch_commit_en_a) begin
				commit_is_stream <= pipe_v[10] && b_rvalid;
				commit_id <= pipe_id[10];
			end
			if (commit_v && commit_is_stream) begin
				release_valid <= 1'b1;
				release_id <= commit_id;
				release_oh <= {
					(commit_id == 4'd15), (commit_id == 4'd14), (commit_id == 4'd13), (commit_id == 4'd12),
					(commit_id == 4'd11), (commit_id == 4'd10), (commit_id == 4'd9),  (commit_id == 4'd8),
					(commit_id == 4'd7),  (commit_id == 4'd6),  (commit_id == 4'd5),  (commit_id == 4'd4),
					(commit_id == 4'd3),  (commit_id == 4'd2),  (commit_id == 4'd1),  (commit_id == 4'd0)
				};
			end

			r <= r_nxt_g[0]; r_fsm <= r_nxt_g[0]; r_fill <= r_nxt_g[0]; r_tag <= r_nxt_g[0];
			r_req_ln <= r_nxt_g[0]; r_dty_lo <= r_nxt_g[0]; r_dty_hi <= r_nxt_g[0];
			r_wpix_r <= r_nxt_g[0]; r_crb_r <= {2{r_nxt_g[0]}}; r_req_ln_rep <= {4{r_nxt_g[0]}};
			r_fsm_rn[11:0] <= {12{r_nxt_g[1]}}; r_tag_cmp <= {3{r_nxt_g[1]}};
			r_fsm_rn[14:12] <= {3{r_nxt_g[2]}}; r_dty_cd_r <= {8{r_nxt_g[2]}}; r_dty_be_r[3:0] <= {4{r_nxt_g[2]}};
			r_dty_be_r[7:4] <= {4{r_nxt_g[3]}}; r_edclr_r <= {(2*N_BE16){r_nxt_g[3]}};
			r_fill_et <= {4{r_nxt_g[4]}};
			r_fill_edclr <= {(2*N_BE16){r_nxt_g[13]}};
			r_crb_r_a <= {8{r_nxt_g[14]}};
			for (l = 0; l < N_NIB; l = l + 1) begin
				r_fill_fw0[l] <= r_fsm_rn[5 + (l % 5)];
				r_fill_fw1[l] <= r_fsm_rn[10 + (l % 5)];
				r_wdata_r[l]  <= r_fsm_rn[l % 5];
			end
			j <= j_nxt;
			j_wpix <= j_nxt;
			g <= g_nxt;
			g_fsm <= g_nxt;

			if (st_we || r_st_rw1 || r_st_evw || r_st_flush_prep) begin
				line_match_valid <= 1'b0;
				stream_cfg_ok <= 1'b0;
				r_line_stream_ok <= 1'b0;
				line_stream_ok_drep <= {N_DREP{1'b0}};
			end else if (r_st_bp2 && !r_bl_multi && g_fsm == 2'd0) begin
				line_match_valid <= 1'b1;
				stream_cfg_ok <= bp2_stream_ok;
				r_line_stream_ok <= bp2_stream_ok;
				line_stream_ok_drep <= {N_DREP{bp2_stream_ok}};
			end

			if ((idle_grp_r[12] && s1_or_di_v) || (r_st_flush && !r_edirty_nz && r_fsm)) begin
				idle <= 5'd0;
				r_idle_is16 <= 1'b0;
			end else if (idle_grp_r[12] && !pipe_busy && (idle != 5'd16)) begin
				idle <= idle1;
				r_idle_is16 <= (idle == 5'd15);
			end

			if (r_st_fill && fill_done) begin
				ev[r_fill] <= 1'b1;
				erd[r_fill] <= r_row_read;
			end else if (r_st_flush && !r_edirty_nz) begin
				ev[r_fill] <= 1'b0;
			end

			if (r_st_lp) begin
				off[r] <= addr[LINE_SHIFT-1:0];
				off_p1[r] <= off_p1_comb;
				r_look_hit <= hit;
				r_edirty_nz <= ev[r_tag] && edirty_nz;
				r_look_hit_rw <= {7{hit}};
				r_edirty_nz_rw <= {7{(ev[r_tag] && edirty_nz)}};
			end
			if (r_st_flush_prep) begin
				r_edirty_nz <= ev[r_tag] && edirty_nz;
				r_edirty_nz_rw <= {7{(ev[r_tag] && edirty_nz)}};
			end

			if (r_st_bp1) begin
				r_scfg_tag_ok <= rb0_aligned_r && rb1_aligned_r;
				r_scfg_ev_ok <= ev[0] && ev[1] &&
					(mask[7:0] != 8'd0) && (mask[15:8] != 8'd0) &&
					(erd[0] || !r_row_read) && (erd[1] || !r_row_read);
			end
			if (r_st_bp2_pz) begin
				r_pmask <= p_mask;
				r_pmask_z <= (p_mask == 4'd0);
			end
			if (r_st_blend && !r_pmask_z) begin
				bwait_d1 <= 1'b0; bwait_d1_fsm <= 1'b0; bwait_d1_lce <= 1'b0; bwait_d1_lpe <= 10'd0;
			end else if (r_st_bwait) begin
				bwait_d1 <= 1'b1; bwait_d1_fsm <= 1'b1; bwait_d1_lce <= 1'b1; bwait_d1_lpe <= 10'h3FF;
			end
		end
	end
`endif

	/* Datapath entry data: free-running without reset */
	integer b_idx_edat;
	always @(posedge clk) begin
`ifdef SYNTH_KINTEX7
		/* Stage C & S_FILL: update edat[0..1] with buffered slice enables */
		for (b_idx_edat = 0; b_idx_edat < LINE_BYTES; b_idx_edat = b_idx_edat + 1) begin
			if (fill_we0_leaf[b_idx_edat / 2])
				edat[0][8 * b_idx_edat +: 8] <= p_read_edat[b_idx_edat / 2] ? rsp_rdata[8 * b_idx_edat +: 8] : 8'd0;
			else if (commit_wr0_en[b_idx_edat])
				edat[0][8 * b_idx_edat +: 8] <= commit_wdata0[8 * b_idx_edat +: 8];

			if (fill_we1_leaf[b_idx_edat / 2])
				edat[1][8 * b_idx_edat +: 8] <= p_read_edat[N_PRED + (b_idx_edat / 2)] ? rsp_rdata[8 * b_idx_edat +: 8] : 8'd0;
			else if (commit_wr1_en[b_idx_edat])
				edat[1][8 * b_idx_edat +: 8] <= commit_wdata1[8 * b_idx_edat +: 8];
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		/* Stage C & S_FILL: update edat[0..1] with buffered slice enables */
		for (b_idx_edat = 0; b_idx_edat < LINE_BYTES; b_idx_edat = b_idx_edat + 1) begin
			if (fill_we0_leaf[b_idx_edat / 2])
				edat[0][8 * b_idx_edat +: 8] <= p_read_edat[b_idx_edat / 2] ? rsp_rdata[8 * b_idx_edat +: 8] : 8'd0;
			else if (commit_wr0_en[b_idx_edat])
				edat[0][8 * b_idx_edat +: 8] <= commit_wdata0[8 * b_idx_edat +: 8];

			if (fill_we1_leaf[b_idx_edat / 2])
				edat[1][8 * b_idx_edat +: 8] <= p_read_edat[N_PRED + (b_idx_edat / 2)] ? rsp_rdata[8 * b_idx_edat +: 8] : 8'd0;
			else if (commit_wr1_en[b_idx_edat])
				edat[1][8 * b_idx_edat +: 8] <= commit_wdata1[8 * b_idx_edat +: 8];
		end
`else
		for (b_idx_edat = 0; b_idx_edat < N_NIB; b_idx_edat = b_idx_edat + 1) begin
			if (fill_we0_leaf[b_idx_edat])
				edat[0][4 * b_idx_edat +: 4] <= r_row_read_ed0[b_idx_edat / 4] ? rsp_rdata[4 * b_idx_edat +: 4] : 4'd0;
			else if (cw0_en_w[b_idx_edat / 2])
				edat[0][4 * b_idx_edat +: 4] <= commit_wdata0[4 * b_idx_edat +: 4];

			if (fill_we1_leaf[b_idx_edat])
				edat[1][4 * b_idx_edat +: 4] <= r_row_read_ed1[b_idx_edat / 4] ? rsp_rdata[4 * b_idx_edat +: 4] : 4'd0;
			else if (cw1_en_w[b_idx_edat / 2])
				edat[1][4 * b_idx_edat +: 4] <= commit_wdata1[4 * b_idx_edat +: 4];
		end
`endif
	end

`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	wire [(LA_W > 24 ? LA_W-24 : 1)-1:0] req_line_hi_val;
	generate
		if (LA_W > 24) begin : g_req_line_hi_val
			assign req_line_hi_val = req_wr_a[4] ?
				(r_req_ln_rep[3] ? etag[1][LA_W-1:24] : etag[0][LA_W-1:24]) :
				addr_ext[ADDR_W-1 : LINE_SHIFT+24];
		end else begin : g_req_line_no_hi
			assign req_line_hi_val = 1'b0;
		end
	endgenerate
`endif

`ifndef SYNTHESIS
	/* A quad's row on one line stays in it; several lines start a line. */
	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
		end else if (st == S_ROW && !p_drop && p_lw &&
		    (p_multi ? wb_addr_comb[LINE_SHIFT-1:0] != {LINE_SHIFT{1'b0}} :
		    {{(32-LINE_SHIFT){1'b0}}, wb_addr_comb[LINE_SHIFT-1:0]} + 32'd2 * ({30'd0, p_np} + 32'd1) * {27'd0, p_ps} >
		    LINE_BYTES))
			$display("FAIL atg_rop_wb: attachment %0d row at %h crosses a line", rt, wb_addr_comb);
`endif

	wire unused_ok = &{1'b0, rsp_write, rsp_tag, rsp_error, (MRT_COUNT != 0),
		wb_rb1_co, wb_addr_co, tag_x0_co, tag_x1_co, off_p1_co_unused, j1_co_unused, g1_co_unused, idle1_co_unused, p_addr, p_addr1, p_row_base1, p_xoff,
		alloc_ready, release_id, use_stream_res, commit_v_rep, stream_ok, stream_hit_w, lce_mid, xsh_t0[0],
		p_multi_b, p_read, p_path, p_drop, p_lw,
		cached_drop, cached_row_base0, cached_row_base1, cached_xsh, cached_multi, cached_np, cached_path, cached_read,
		cached_tag_x0[LA_W-1:13], cached_tag_x1[LA_W-1:13]};
endmodule

`default_nettype wire
