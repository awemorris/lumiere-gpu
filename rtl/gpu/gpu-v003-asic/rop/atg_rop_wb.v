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

module atg_rop_wb #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter MRT_COUNT = 8,
	parameter MAX_FB_LAYERS = 1,
	parameter ENABLE_MSAA = 1,
	parameter ENABLE_FBLEND = 1,
	parameter ENABLE_PACK = 1
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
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
	input wire [2:0] d_rt,	/* the beat's attachment (MRT 8) */
	input wire d_nocol,	/* a beat without colour */
	input wire [11:0] d_layer,
	/* atg_rop_blend */
	output wire b_valid,
	output wire [511:0] b_src,
	output wire [511:0] b_src1,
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

	/* 2-level registered sess_abort fanout tree (0 feedthrough, FO <= 16 everywhere) */
	(* keep = "true", dont_touch = "true" *) reg [2:0] r_sa_l1;
	(* keep = "true", dont_touch = "true" *) reg r_sa_in, r_sa_skid_rdy, r_sa_skid_out, r_sa_s1;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_sa_skid_v;
	(* keep = "true", dont_touch = "true" *) reg r_sa_haz, r_sa_bv, r_sa_ed, r_sa_ni;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_sa_nxt;
	(* keep = "true", dont_touch = "true" *) reg r_sa_str, r_sa_lce, r_sa_p0, r_sa_p1;
	(* keep = "true", dont_touch = "true" *) reg r_sa_b2a, r_sa_b2b, r_sa_b2c, r_sa_req, r_sa_rel;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_sa_l1       <= 3'd0;
			r_sa_in       <= 1'b0;
			r_sa_skid_rdy <= 1'b0;
			r_sa_skid_out <= 1'b0;
			r_sa_s1       <= 1'b0;
			r_sa_skid_v   <= 4'd0;
			r_sa_haz      <= 1'b0;
			r_sa_bv       <= 1'b0;
			r_sa_ed       <= 1'b0;
			r_sa_ni       <= 1'b0;
			r_sa_nxt      <= 2'd0;
			r_sa_str      <= 1'b0;
			r_sa_lce      <= 1'b0;
			r_sa_p0       <= 1'b0;
			r_sa_p1       <= 1'b0;
			r_sa_b2a      <= 1'b0;
			r_sa_b2b      <= 1'b0;
			r_sa_b2c      <= 1'b0;
			r_sa_req      <= 1'b0;
			r_sa_rel      <= 1'b0;
		end else begin
			r_sa_l1       <= {3{sess_abort}};
			r_sa_in       <= r_sa_l1[0];
			r_sa_skid_rdy <= r_sa_l1[0];
			r_sa_skid_out <= r_sa_l1[0];
			r_sa_s1       <= r_sa_l1[0];
			r_sa_skid_v   <= {4{r_sa_l1[0]}};
			r_sa_haz      <= r_sa_l1[1];
			r_sa_bv       <= r_sa_l1[1];
			r_sa_ed       <= r_sa_l1[1];
			r_sa_ni       <= r_sa_l1[1];
			r_sa_nxt      <= {2{r_sa_l1[1]}};
			r_sa_str      <= r_sa_l1[1];
			r_sa_lce      <= r_sa_l1[2];
			r_sa_p0       <= r_sa_l1[2];
			r_sa_p1       <= r_sa_l1[2];
			r_sa_b2a      <= r_sa_l1[2];
			r_sa_b2b      <= r_sa_l1[2];
			r_sa_b2c      <= r_sa_l1[2];
			r_sa_req      <= r_sa_l1[2];
			r_sa_rel      <= r_sa_l1[2];
		end
	end

	/* Registered input skid buffer to keep module boundary flop-to-flop (Rule 3) */
	wire di_valid, di_nocol;
	wire [31:0] di_xy;
	wire [15:0] di_smask;
	wire [511:0] di_color;
	wire [2:0] di_rt;
	wire [11:0] di_layer;
	wire di_ready;
	localparam integer D_SKID_W = 32 + 16 + 512 + 3 + 1 + 12;
	localparam integer N_DREP = 10;
	localparam integer N_DRDY = 165;
	wire [N_DRDY-1:0] di_ready_rep;
	localparam integer D_SKID_W_A = D_SKID_W + 47;
	wire [31:0] di_xy_h;
	wire [2:0]  di_rt_h;
	wire [11:0] di_layer_h;
	atg_rop_skid_rep #(.W(D_SKID_W_A), .R_W(16)) u_d_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(d_valid && !r_sa_in),
		.in_ready(d_ready),
		.in_data({d_layer, d_xy, d_smask, d_color, d_rt, d_nocol, d_layer, d_xy, d_rt}),
		.out_valid(di_valid),
		.out_ready_vec(di_ready_rep[158:143] | {16{r_sa_skid_rdy}}),
		.out_data({di_layer, di_xy, di_smask, di_color, di_rt, di_nocol, di_layer_h, di_xy_h, di_rt_h})
	);

	/* Stage S1: Decouples u_d_skid / u_d1_skid from CAM hazard, streaming gather, and blend dst */
	wire s1_d_ready_w;
	reg s1_v, s1_nocol, s1_sm_zero;
	reg [31:0] s1_xy;
	reg [15:0] s1_smask;
	reg [511:0] s1_color;
	reg [2:0] s1_rt;
	reg [11:0] s1_layer;
	localparam integer N_IA   = 17;
	(* keep = "true", dont_touch = "true" *)
	reg [N_DREP-1:0] s1_v_drep, s1_nocol_drep, s1_sm_zero_drep;
	(* keep = "true", dont_touch = "true" *)
	reg [N_DREP-1:0] is_idle_drep, pipe_v0_drep, pipe_hi_empty_drep;
	(* keep = "true", dont_touch = "true" *)
	reg [N_DREP-1:0] line_stream_ok_drep, s1_sh0_drep, s1_sh1_drep;
	(* keep = "true", dont_touch = "true" *)
	reg [N_IA-1:0]   is_idle_drep_a;
	(* keep = "true", dont_touch = "true" *)
	reg [N_DREP-1:0] s1_sh_drep;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0]        s1_v_eid;
	(* keep = "true", dont_touch = "true" *)
	reg [31:0]       s1_xy_t, s1_xy_h;
	(* keep = "true", dont_touch = "true" *)
	reg [2:0]        s1_rt_t, s1_rt_h;
	(* keep = "true", dont_touch = "true" *)
	reg [11:0]       s1_layer_t, s1_layer_h;
	(* keep = "true", dont_touch = "true" *)
	reg [2:0] rt_blend, s1_rt_blend, rt_wpix_b, rt_wpix_s;
	(* keep = "true", dont_touch = "true" *)
	reg is_idle_rt;
	(* keep = "true", dont_touch = "true" *)
	reg di_valid_b, di_skid_b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			di_valid_b <= 1'b0;
			di_skid_b  <= 1'b0;
		end else if (r_sa_in) begin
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
	(* keep = "true" *) wire idle_or_drop;
	wire stream_hit_free;
	wire di_ready_fast_w = !s1_v || idle_or_drop;
	assign di_ready = di_ready_fast_w || stream_hit_free;
	wire unused_haz_clr_rep = &{1'b0, haz_clear_rep[6:5], is_idle_drep, s1_sh0_drep, s1_sh1_drep};

	wire [48:0] s1_ce_leaf;
	assign s1_ce_leaf = di_ready_rep[48:0];

	integer i_s1c, i_dr;
	wire di_smz_w = (di_smask == 16'd0);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s1_v <= 1'b0;
			s1_v_drep <= {N_DREP{1'b0}};
			s1_v_eid  <= 4'd0;
		end else if (r_sa_s1) begin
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
		if (di_ready_rep[142]) s1_layer   <= di_layer;
		if (di_ready_rep[162]) s1_layer_t <= di_layer_h;
		if (di_ready_rep[163]) s1_layer_h <= di_layer_h;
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
	(* keep = "true", dont_touch = "true" *)
	reg r_wpix_r;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] r_req_ln_rep;
	(* keep = "true", dont_touch = "true" *)
	reg [1:0] r_crb_r;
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
`ifdef CFG_ROP_DUAL_SOURCE
	reg [511:0] src1;
`endif
	reg [2:0] rt;
	reg [11:0] cur_layer;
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
	reg [1:0] r_bl_path;
	wire f_take = (st == S_BWAIT) && (r_bl_path == 2'd1) && f_done;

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

	reg is_idle_reg;

	/* Line Tracking and Cached Row Base */
	reg line_match_valid;
	reg stream_cfg_ok;
	reg [2:0] line_rt;
	reg [11:0] line_layer;
	reg [15:0] line_y;
	reg [LA_W-1:0] cached_tag_x0;
	reg [LA_W-1:0] cached_tag_x1;
	reg [31:0] cached_row_base0;
	reg [31:0] cached_row_base1;
	reg [2:0] cached_xsh;
	(* keep = "true", dont_touch = "true" *)
	reg [1:0] cached_xsh_rep [0:15];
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
		tag_x0_r <= tag_x0_comb;
		tag_x1_r <= tag_x1_comb;
		rb0_aligned_r <= (wb_row_base0[LINE_SHIFT-1:0] == {LINE_SHIFT{1'b0}});
		rb1_aligned_r <= (wb_row_base1[LINE_SHIFT-1:0] == {LINE_SHIFT{1'b0}});
	end

	/* Fast line-offset calculation for streaming (1 LUT level, 0 CARRY4s) */
	wire [LINE_SHIFT-1:1] d_xy_loff;
	assign d_xy_loff = s1_xy_str[4];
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
	wire [511:0] p_bsrc1;
	wire [127:0] p_bdst;
	reg [511:0] r_bsrc;
`ifdef CFG_ROP_DUAL_SOURCE
	reg [511:0] r_bsrc1;
`endif
	reg [127:0] r_bdst;
	reg [3:0] r_bmask;
	reg [4*LINE_SHIFT-1:0] r_bsoff;
	reg [3:0] r_bent;
	reg [1:0] r_bps;
	reg [3:0] r_blm;

	(* keep = "true", dont_touch = "true" *) reg [15:0] idle_grp_r;
	(* keep = "true", dont_touch = "true" *) reg [63:0] idle_bsrc_r;
	(* keep = "true", dont_touch = "true" *) reg [15:0] idle_eid_r;
	genvar g_bs;
	generate
	for (g_bs = 0; g_bs < 64; g_bs = g_bs + 1) begin : g_bs_mux
		assign b_src[8 * g_bs +: 8] = idle_bsrc_r[g_bs] ? s1_color[8 * g_bs +: 8] : r_bsrc[8 * g_bs +: 8];
`ifdef CFG_ROP_DUAL_SOURCE
		assign b_src1[8 * g_bs +: 8] = idle_bsrc_r[g_bs] ? d_src1[8 * g_bs +: 8] : r_bsrc1[8 * g_bs +: 8];
`else
		assign b_src1[8 * g_bs +: 8] = 8'd0;
`endif
	end
	endgenerate

	/* Split streaming b_dst gather across Cycle 0 (q64_0/1 -> r_q64_0/1) and Cycle 1 (r_q64_0/1 -> b_dst),
	 * matching atg_rop_blend #(.DST_LATE(1)) with zero added latency.
	 */
	localparam integer CHUNK_IDX_W = LINE_SHIFT - 3;
	(* keep = "true" *) wire [CHUNK_IDX_W-1:0] str_c_rep [0:7];
	(* keep = "true" *) wire [63:0] q64_0, q64_1;
	reg [63:0] r_q64_0, r_q64_1;
	reg [2:1] r_str_x21;
	(* keep = "true", dont_touch = "true" *) reg [LINE_SHIFT-1:1] s1_xy_str [0:7];
	(* keep = "true", dont_touch = "true" *) reg [1:0] cached_xsh_rep_q [0:31];
	(* keep = "true", dont_touch = "true" *) reg [1:0] cached_xsh_slo2 [0:3];
	(* keep = "true", dont_touch = "true" *) reg [1:0] cached_xsh_slo3 [0:3];
	(* keep = "true", dont_touch = "true" *) reg [2:1] r_str_x21_p0 [0:7];
	(* keep = "true", dont_touch = "true" *) reg [2:1] r_str_x21_p12 [0:7];
	(* keep = "true", dont_touch = "true" *) reg [2:1] r_str_x21_hi [0:3];
	(* keep = "true", dont_touch = "true" *) reg [15:0] pipe_v0_bdst_a;
	(* keep = "true" *) wire [CHUNK_IDX_W-1:0] str_c_q [0:31];
	(* keep = "true", dont_touch = "true" *)
	reg [7:0] pipe_v0_bdst;
	genvar gc, gbit;
	generate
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
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_bdst_slot
		wire [63:0] q64 = (gc >= 2) ? r_q64_1 : r_q64_0;
		wire [1:0] xsh_slo  = cached_xsh_rep[8 + gc];
		wire [1:0] xsh_shi  = cached_xsh_rep[12 + gc];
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
	end
	endgenerate

	/* wpix is driven exclusively by registered FSM state (0 combinational paths from d_* inputs) */
	atg_rop_wpix #(
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.MRT_COUNT(MRT_COUNT),
		.MAX_FB_LAYERS(MAX_FB_LAYERS),
		.ENABLE_MSAA(ENABLE_MSAA),
		.ENABLE_FBLEND(ENABLE_FBLEND),
		.ENABLE_PACK(ENABLE_PACK)
	) wpix (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
`ifdef CFG_ROP_DUAL_SOURCE
		.i_xy(xy), .i_rt(rt), .i_rt_b(rt_wpix_b), .i_rt_s(rt_wpix_s), .i_layer(cur_layer), .i_smask(mask), .i_color(color), .i_src1(src1),
`else
		.i_xy(xy), .i_rt(rt), .i_rt_b(rt_wpix_b), .i_rt_s(rt_wpix_s), .i_layer(cur_layer), .i_smask(mask), .i_color(color), .i_src1(512'd0),
`endif
		.i_r(r_wpix_r), .i_j(j_wpix), .i_g(g),
		.i_line0(edat0), .i_line1(edat1),
		.i_off0(off[0]), .i_off1(off[1]),
		.i_off0_p1(off_p1[0]), .i_off1_p1(off_p1[1]),
		.i_reg_off0(off[0]), .i_reg_off1(off[1]),
		.i_reg_rt(rt), .i_reg_color(color), .i_reg_mask(mask),
		.b_pix(b_pix), .f_go(f_go), .f_done(f_done), .f_take(f_take), .i_idle(idle_grp_r[15]),
		.o_addr(p_addr), .o_addr1(p_addr1), .o_nl(p_nl), .o_np(p_np), .o_multi(p_multi), .o_drop(p_drop),
		.o_read(p_read), .o_path(p_path), .o_lw(p_lw), .o_mask(p_mask), .o_bsrc(p_bsrc), .o_bsrc1(p_bsrc1),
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
	wire [31:0] sh_xy_cand;
	assign sh_xy_cand[7:0]   = (idle_grp_r[0] || !s1_v) ? di_xy[7:0]   : s1_xy[7:0];
	assign sh_xy_cand[15:8]  = (idle_grp_r[1] || !s1_v) ? di_xy[15:8]  : s1_xy[15:8];
	assign sh_xy_cand[23:16] = (idle_grp_r[2] || !s1_v) ? di_xy[23:16] : s1_xy[23:16];
	assign sh_xy_cand[31:24] = (idle_grp_r[3] || !s1_v) ? di_xy[31:24] : s1_xy[31:24];
	wire [2:0] sh_rt_cand    = (idle_grp_r[4] || !s1_v) ? di_rt        : s1_rt;
	wire [11:0] sh_layer_cand = (MAX_FB_LAYERS <= 1) ? 12'd0 : ((idle_grp_r[4] || !s1_v) ? di_layer : s1_layer);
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
	wire [3:0] ly_eq3;
	assign ly_eq3[0] = (sh_layer_cand[2:0]  == line_layer[2:0]);
	assign ly_eq3[1] = (sh_layer_cand[5:3]  == line_layer[5:3]);
	assign ly_eq3[2] = (sh_layer_cand[8:6]  == line_layer[8:6]);
	assign ly_eq3[3] = (sh_layer_cand[11:9] == line_layer[11:9]);
	(* keep = "true" *) wire hit_layer = (MAX_FB_LAYERS <= 1) || (&ly_eq3);
	(* keep = "true" *) wire dval_col = s1_v && !s1_nocol;
	reg s1_sh0, s1_sh1, s1_sh;
	wire s1_sh0_nxt = &t01_eq[5:0];
	wire s1_sh1_nxt = (&{t01_eq[7:6], y_eq3[4:0]}) && hit_rt && hit_layer;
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
	(* keep = "true", dont_touch = "true" *)
	reg [N_CREP-1:0] commit_v_rep;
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
	assign idle_or_drop =
		idle_grp_r[9] && (s1_nocol || s1_sm_zero || pipe_all_empty);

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
	wire unused_wb_haz_wires = &{1'b0, haz_vhit_any, haz_cam_full, haz_vhit_id,
		haz_cam_full_rep, haz_v16_rep, haz_hv_clear_rep, haz_vrel_or0_rep, haz_vrel_or1_rep,
		haz_arel_or0_rep, haz_arel_or1_rep, haz_vhit_a_rep};
	reg r_line_stream_ok;
	(* keep = "true" *) wire stream_gate_sh = idle_grp_r[5] && r_line_stream_ok && s1_sh;
	(* keep = "true" *) wire sh_grp2_cand   = dval_col && !s1_sm_zero;
	assign stream_hit_free = stream_gate_sh && haz_clear_rep[6];
	(* keep = "true" *) wire stream_cand_haz = stream_gate_sh && sh_grp2_cand;
	wire do_stream   = !r_sa_str && idle_grp_r[6]  && r_line_stream_ok && s1_sh && dval_col && !s1_sm_zero && haz_clear_rep[5];
	wire do_stream_b = !r_sa_str && idle_grp_r[13] && r_line_stream_ok && s1_sh && dval_col && !s1_sm_zero && haz_clear_rep[5];
	wire do_stream_c = !r_sa_str && idle_grp_r[15] && r_line_stream_ok && s1_sh && dval_col && !s1_sm_zero && haz_clear_rep[5];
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

	wire di_rdy_haz_w = di_ready_rep[52];
	wire [42:0] pre_load_vec_w = di_ready_rep[95:53];
	reg [44:0] r_skid_tag;
	wire [11:0] d_layer_tag    = (MAX_FB_LAYERS <= 1) ? 12'd0 : d_layer;
	wire [11:0] di_layer_tag   = (MAX_FB_LAYERS <= 1) ? 12'd0 : di_layer;
	wire [11:0] di_layer_h_tag = (MAX_FB_LAYERS <= 1) ? 12'd0 : di_layer_h;
	wire [11:0] s1_layer_t_tag = (MAX_FB_LAYERS <= 1) ? 12'd0 : s1_layer_t;
	wire [11:0] s1_layer_h_tag = (MAX_FB_LAYERS <= 1) ? 12'd0 : s1_layer_h;
	wire skid_cap_base = d_valid && d_ready && di_valid_b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_skid_tag <= 45'd0;
		else begin
			if (skid_cap_base && !di_ready_rep[49])  r_skid_tag[10:0]  <= d_xy[11:1];
			if (skid_cap_base && !di_ready_rep[50])  r_skid_tag[21:11] <= {d_xy[23:17], d_xy[15:12]};
			if (skid_cap_base && !di_ready_rep[51])  r_skid_tag[32:22] <= {d_rt, d_xy[31:24]};
			if (skid_cap_base && !di_ready_rep[164]) r_skid_tag[44:33] <= d_layer_tag;
		end
	end
	wire di_haz_load_w = !d_ready ? di_rdy_haz_w : (d_valid && (di_rdy_haz_w || !di_valid_b));
	wire [44:0] di_haz_tag_w = !d_ready ? r_skid_tag : {d_layer_tag, d_rt, d_xy[31:17], d_xy[15:1]};

	atg_rop_hazard_pipe #(
		.NUM_ENTRIES(16),
		.TAG_W(45)
	) u_hazard (
		.clk(clk),
		.rst_n(rst_n),
		.clear(r_sa_haz),
		.pre_load(di_rdy_haz_w),
		.pre_load_vec(pre_load_vec_w),
		.pre_tag({di_layer_tag, di_rt, di_xy[31:17], di_xy[15:1]}),
		.pre_tag_b({di_layer_h_tag, di_rt_h, di_xy_h[31:17], di_xy_h[15:1]}),
		.di_load_vec({2{di_haz_load_w}}),
		.di_pre_tag(di_haz_tag_w),
		.alloc_valid(stream_cand_haz && !r_sa_haz),
		.alloc_ready(alloc_ready),
		.alloc_tag({s1_layer_t_tag, s1_rt_t, s1_xy_t[31:17], s1_xy_t[15:1]}),
		.alloc_tag_self({s1_layer_h_tag, s1_rt_h, s1_xy_h[31:17], s1_xy_h[15:1]}),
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
	(* keep = "true" *) wire b_valid_w = idle_grp_r[7] ? do_stream : fsm_b_valid;
	assign b_valid = b_valid_w && !r_sa_bv;
	assign b_mask = idle_grp_r[8] ? s0_mask : r_bmask;
	wire [2:0] eff_rt = is_idle_rt ? s1_rt_blend : rt_blend;
	assign b_rt = eff_rt;

	wire p_ready = (r_bl_path == 2'd2 && bwait_d1) || (r_bl_path == 2'd0 && b_rvalid) || f_done;

	/* Pure-LUT LA_W-bit tag equality and dirty check for FSM (0 CARRY4s, <= 3 LUT levels) */
	localparam integer N_HEQ = (LA_W + 2) / 3;
	localparam integer H_CMP_W = N_HEQ * 3;
	(* keep = "true", dont_touch = "true" *) reg [2:0] r_tag_cmp;
	wire [LA_W-1:0] etag_mux_w;
	assign etag_mux_w[8:0]       = r_tag_cmp[0] ? etag[1][8:0]       : etag[0][8:0];
	assign etag_mux_w[17:9]      = r_tag_cmp[1] ? etag[1][17:9]      : etag[0][17:9];
	assign etag_mux_w[LA_W-1:18] = r_tag_cmp[2] ? etag[1][LA_W-1:18] : etag[0][LA_W-1:18];
	wire [63:0] et_pad = {{(64-LA_W){1'b0}}, etag_mux_w};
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
	reg r_row_drop, r_row_lw, r_row_multi, r_row_read;
	wire hit = ev[r_tag] && hit_g0 && hit_g1 && (erd[r_tag] || !r_row_read);

	localparam integer N_DGRP = (LINE_BYTES + 5) / 6;
	localparam integer D_HALF = LINE_BYTES / 2;
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_dty_cd_r;
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_dty_be_r;
	wire [LINE_BYTES-1:0] cur_edirty;
	generate
	for (gh = 0; gh < 8; gh = gh + 1) begin : g_ced_sl
		localparam integer CSZ = LINE_BYTES / 8;
		assign cur_edirty[CSZ * gh +: CSZ] = r_dty_cd_r[gh] ? edirty1[CSZ * gh +: CSZ] : edirty0[CSZ * gh +: CSZ];
	end
	endgenerate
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
	(* keep = "true", dont_touch = "true" *) reg [N_PRED-1:0] r_row_read_ed0, r_row_read_ed1;

	/* Flat di_ready: parallel pre-qualified stream check + hazard clear (<= 11 cmos3 into skid) */
	assign s1_d_ready_w = idle_or_drop || stream_hit_free;
	assign d_skid_ready = di_ready_rep[139] || r_sa_skid_out;
	assign d_skid_ready_vec = {
		di_ready_rep[138:129] | {10{r_sa_skid_v[3]}},
		di_ready_rep[128:118] | {11{r_sa_skid_v[2]}},
		di_ready_rep[117:107] | {11{r_sa_skid_v[1]}},
		{9{r_sa_skid_v[0]}},
		di_ready_rep[106] | r_sa_skid_v[0]
	};
	wire s1_or_di_v = di_valid_b || s1_v;
	assign busy = !idle_grp_r[12] || ev[0] || ev[1] || pipe_busy || s1_or_di_v || req_valid || wait_rsp;
	assign req_tag = 8'd0;

	/* ---------------------------------------------------------------------
	 * 3-Stage Commit Pipeline (Stage A: pre_wr* -> Stage B: commit_* -> Stage C: edat)
	 * Shared between streaming (pipe_v[9] -> pipe_v[10] -> commit_v)
	 * and FSM (S_BWAIT !bwait_d1 -> S_BWAIT p_ready -> S_BCOMMIT).
	 * --------------------------------------------------------------------- */
	(* keep = "true", dont_touch = "true" *) reg [11:0] pv9_u8_r;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_bps_u8 [0:1];
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_bl_path_u8 [0:1];
	(* keep = "true", dont_touch = "true" *) reg [11:0] pipe_ps9_u8 [0:1];
	(* keep = "true", dont_touch = "true" *) reg [1:0]  pipe_ps_u8 [0:1];
	wire [1:0] pre_u8_sel_in_b [0:3];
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

	/* Replicate pre_in_* into 8 groups of 4 bytes via explicit LUTs so fanouts <= 16 */
	localparam integer N_BGRP = (LINE_BYTES + 3) / 4;
	localparam integer N_PV9 = (N_BGRP + 3) / 4;
	(* keep = "true", dont_touch = "true" *)
	wire [3:0] pre_mask_g [0:N_BGRP-1];
	(* keep = "true", dont_touch = "true" *)
	wire [4*LINE_SHIFT-1:0] pre_soff_g [0:N_BGRP-1];
	(* keep = "true", dont_touch = "true" *)
	wire [3:0] pre_ent_g [0:N_BGRP-1];
	(* keep = "true", dont_touch = "true" *)
	wire [3:0] pre_lm_g [0:N_BGRP-1];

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

	genvar gbg, gb, gbi;
	generate
	for (gbg = 0; gbg < N_BGRP; gbg = gbg + 1) begin : g_pre_grp
		(* keep = "true", dont_touch = "true" *)
		wire [3:0] lm_g;
		localparam integer Q_B = gbg / Q_DIV;
		assign pre_mask_g[gbg] = pv9_pre_r[5*gbg + 0] ? pmask9_q[Q_B] : r_bmask_q[Q_B];
		assign pre_ent_g[gbg]  = pv9_pre_r[5*gbg + 0] ? pent9_q[Q_B]  : r_bent_q[Q_B];
		assign pre_soff_g[gbg][7:0]   = pv9_pre_r[5*gbg + 1] ? psoff9_q[Q_B][7:0]   : r_bsoff_q[Q_B][7:0];
		assign pre_soff_g[gbg][15:8]  = pv9_pre_r[5*gbg + 2] ? psoff9_q[Q_B][15:8]  : r_bsoff_q[Q_B][15:8];
		assign pre_soff_g[gbg][4*LINE_SHIFT-1:16] = pv9_pre_r[5*gbg + 3] ? psoff9_q[Q_B][4*LINE_SHIFT-1:16] : r_bsoff_q[Q_B][4*LINE_SHIFT-1:16];
		assign lm_g            = pv9_pre_r[5*gbg + 4] ? plm9_q[Q_B]   : r_blm_q[Q_B];
		assign pre_lm_g_b[gbg] = pv9_pre_r[5*gbg + 4] ? plm9_q[Q_B]   : r_blm_q[Q_B];
		assign pre_lm_g[gbg] = lm_g;
	end
	endgenerate


	wire [LINE_BYTES-1:0] pre_wr0_en_w, pre_wr1_en_w;
	wire [2*LINE_BYTES-1:0] pre_wr0_sel_w, pre_wr1_sel_w;
	generate
	for (gb = 0; gb < LINE_BYTES; gb = gb + 1) begin : g_pre_dec
		localparam integer G_B = gb / 4;
		localparam [LINE_SHIFT-1:0] B_OFF = gb;
		wire [3:0] mk_g = pre_mask_g[G_B];
		wire [4*LINE_SHIFT-1:0] so_g = pre_soff_g[G_B];
		wire [3:0] en_g = pre_ent_g[G_B];
		wire [3:0] lm_v = ((gb % 4) < 2) ? pre_lm_g[G_B] : pre_lm_g_b[G_B];

		wire [LINE_SHIFT-1:0] so0 = so_g[0 +: LINE_SHIFT];
		wire [LINE_SHIFT-1:0] so1 = so_g[LINE_SHIFT +: LINE_SHIFT];
		wire [LINE_SHIFT-1:0] so2 = so_g[2*LINE_SHIFT +: LINE_SHIFT];
		wire [LINE_SHIFT-1:0] so3 = so_g[3*LINE_SHIFT +: LINE_SHIFT];

		wire m0 = mk_g[0] && (so0[LINE_SHIFT-1:4] == B_OFF[LINE_SHIFT-1:4]) &&
			(B_OFF[0] ? (lm_v[0] ||  so0[0]) : (lm_v[0] || !so0[0])) &&
			(B_OFF[1] ? (lm_v[1] ||  so0[1]) : (lm_v[1] || !so0[1])) &&
			(B_OFF[2] ? (lm_v[2] ||  so0[2]) : (lm_v[2] || !so0[2])) &&
			(B_OFF[3] ? (lm_v[3] ||  so0[3]) : (lm_v[3] || !so0[3]));
		wire m1 = mk_g[1] && (so1[LINE_SHIFT-1:4] == B_OFF[LINE_SHIFT-1:4]) &&
			(B_OFF[0] ? (lm_v[0] ||  so1[0]) : (lm_v[0] || !so1[0])) &&
			(B_OFF[1] ? (lm_v[1] ||  so1[1]) : (lm_v[1] || !so1[1])) &&
			(B_OFF[2] ? (lm_v[2] ||  so1[2]) : (lm_v[2] || !so1[2])) &&
			(B_OFF[3] ? (lm_v[3] ||  so1[3]) : (lm_v[3] || !so1[3]));
		wire m2 = mk_g[2] && (so2[LINE_SHIFT-1:4] == B_OFF[LINE_SHIFT-1:4]) &&
			(B_OFF[0] ? (lm_v[0] ||  so2[0]) : (lm_v[0] || !so2[0])) &&
			(B_OFF[1] ? (lm_v[1] ||  so2[1]) : (lm_v[1] || !so2[1])) &&
			(B_OFF[2] ? (lm_v[2] ||  so2[2]) : (lm_v[2] || !so2[2])) &&
			(B_OFF[3] ? (lm_v[3] ||  so2[3]) : (lm_v[3] || !so2[3]));
		wire m3 = mk_g[3] && (so3[LINE_SHIFT-1:4] == B_OFF[LINE_SHIFT-1:4]) &&
			(B_OFF[0] ? (lm_v[0] ||  so3[0]) : (lm_v[0] || !so3[0])) &&
			(B_OFF[1] ? (lm_v[1] ||  so3[1]) : (lm_v[1] || !so3[1])) &&
			(B_OFF[2] ? (lm_v[2] ||  so3[2]) : (lm_v[2] || !so3[2])) &&
			(B_OFF[3] ? (lm_v[3] ||  so3[3]) : (lm_v[3] || !so3[3]));

		wire w0_0 = m0 && !en_g[0];
		wire w0_1 = m1 && !en_g[1];
		wire w0_2 = m2 && !en_g[2];
		wire w0_3 = m3 && !en_g[3];

		wire w1_0 = m0 && en_g[0];
		wire w1_1 = m1 && en_g[1];
		wire w1_2 = m2 && en_g[2];
		wire w1_3 = m3 && en_g[3];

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
	(* keep = "true", dont_touch = "true" *) reg [1:0] pre_u8_sel_rep [0:127];

	/* Stage B: 2-LUT-level slot byte mux and per-byte cache line mux (fanout <= 16) */
	wire use_stream_res = pipe_v[10] && b_rvalid;
	(* keep = "true" *) wire [127:0] m_raw [0:3];
	generate
	for (gb = 0; gb < 4; gb = gb + 1) begin : g_rep_gen
		genvar gq;
		for (gq = 0; gq < 16; gq = gq + 1) begin : g_m_slice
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
	assign p_multi_b = {2{p_multi}};
	assign p_xsh_b[0] = p_xsh[1:0];
	assign p_xsh_b[1] = p_xsh[1:0];
	assign p_xsh_b[2] = p_xsh[1:0];
	assign p_xsh_b[3] = p_xsh[1:0];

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
	wire latch_pre_en = pipe_v[9] || (r_st_bwait && !bwait_d1);
	wire latch_commit_en = (pipe_v[10] && b_rvalid) || (r_st_bwait && p_ready);

	/* Buffered enables for high-fanout data registers */
	reg r_st_lp, r_st_look, r_st_evw, r_st_fill, r_st_bp1, r_st_bp2, r_st_bwait, r_st_flush_prep, r_st_flush, r_st_flw;
	wire fill_done_w = r_st_fill && (!r_row_read || (!req_valid && wait_rsp && rsp_valid));
	wire fill_we0_w = fill_done_w && !r_fill;
	wire fill_we1_w = fill_done_w && r_fill;
	wire req_wr_go_w = (r_st_look && !r_look_hit && r_edirty_nz) || (r_st_flush && r_edirty_nz);
	wire req_rd_go_w = (r_st_look && !r_look_hit && !r_edirty_nz && r_row_read) ||
	                   (r_st_evw && !req_valid && !wait_rsp && r_row_read);
	wire req_go_w = req_wr_go_w || req_rd_go_w;
	reg r_bl_multi;
	wire en_s_blend_go = r_st_blend && !r_pmask_z;
	wire en_s_idle_miss = idle_grp_r[10] && s1_v;
	wire en_s_row_w = r_st_row;
	wire en_cur_rb_w = r_st_rw6 || r_st_rp2;
	wire en_bprep2_w = r_st_bp2 && !r_bl_multi && (g_fsm == 2'd0);
	wire ed_clr_evw_flw = (r_st_evw || r_st_flw) && !req_valid && !wait_rsp;
	wire ed0_clr_w = r_sa_ed || fill_we0_w || (ed_clr_evw_flw && !r);
	wire ed1_clr_w = r_sa_ed || fill_we1_w || (ed_clr_evw_flw && r);

	localparam integer N_BE16  = LINE_BYTES / 16;
	localparam integer N_SEL16 = LINE_BYTES / 8;
	localparam integer N_LCE   = 2 * N_PRED + 2 * N_BE16 + 1;
	localparam integer N_LPE   = 2 * N_BE16 + 2 * N_SEL16 + 4;
	localparam integer N_RGO   = N_BE16 + 2;
	localparam integer N_RWR   = N_BE16 + 2;

	wire [1:0] en_s_row_buf, en_crb_buf, etag0_we_buf, etag1_we_buf;
	wire [1:0] crb_w5_buf, crb_r_buf;
	wire [5:0] en_bp2_leaf;
	wire [N_BE16-1:0] ed0_clr_buf, ed1_clr_buf;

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
	wire [49:0] eid_leaf;
	wire [N_LPE_A-1:0] lpe_leaf;
	wire [N_CW_A-1:0] cw_leaf;
	wire [6:0] req_go_a, req_wr_a;
	wire [N_RGO-1:0] req_go_leaf = {N_RGO{1'b0}};
	wire [N_RWR-1:0] req_wr_leaf = {N_RWR{1'b0}};
	wire [LINE_BYTES-1:0] cw0_en_w, cw1_en_w;
	wire [8:0] en_bp2_leaf_a;

	assign en_s_row_buf = {2{en_s_row_w}};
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
	assign en_bp2_leaf_a[8] = r_st_bp2_bp[3] && !r_bl_multi_bp[3] && (g_fsm_bp[3] == 2'd0);
	for (gb = 0; gb < N_FW; gb = gb + 1) begin : g_fdfw
		assign fill_done_fw[gb] = r_st_fill_fw[gb] && (!r_row_read_fw[gb] || (!req_valid_fw[gb % 4] && wait_rsp_fw[gb % 4] && rsp_valid));
	end
	for (gb = 0; gb < N_NIB; gb = gb + 1) begin : g_fwl
		assign fill_we0_leaf[gb] = fill_done_fw[gb / 8] && !r_fill_fw0[gb];
		assign fill_we1_leaf[gb] = fill_done_fw[gb / 8] &&  r_fill_fw1[gb];
	end
	for (gb = 0; gb < N_BE16; gb = gb + 1) begin : g_edclrl
		assign ed0_clr_leaf[gb] = r_sa_ed || (fill_done_fw[N_FW - 1] && !r_fill_edclr[gb])          || (ed_clr_evw_flw && !r_edclr_r[gb]);
		assign ed1_clr_leaf[gb] = r_sa_ed || (fill_done_fw[N_FW - 1] &&  r_fill_edclr[N_BE16 + gb]) || (ed_clr_evw_flw &&  r_edclr_r[N_BE16 + gb]);
	end
	for (gb = 0; gb < 71; gb = gb + 1) begin : g_ebll_a
		assign ebl_leaf[gb] = r_st_blend_ebl[gb / 10] && !r_pmask_z_ebl[gb % 10];
	end
	for (gb = 0; gb < 49; gb = gb + 1) begin : g_eidl_a
		assign eid_leaf[gb] = idle_eid_r[gb % 16] && s1_v_eid[gb / 16];
	end
	assign eid_leaf[49] = idle_eid_r[1] && s1_v_eid[3];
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

	/* Pre-shifted tag_x0/x1 for S_BLEND_PREP2 latch (so compare time needs 0 xsh muxes on bits T_HI:2) */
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

		if (etag0_we_buf[0]) etag[0][15:0]      <= addr_ext[LINE_SHIFT +: 16];
		if (etag0_we_buf[1]) etag[0][LA_W-1:16] <= addr_ext[ADDR_W-1 : LINE_SHIFT+16];
		if (etag1_we_buf[0]) etag[1][15:0]      <= addr_ext[LINE_SHIFT +: 16];
		if (etag1_we_buf[1]) etag[1][LA_W-1:16] <= addr_ext[ADDR_W-1 : LINE_SHIFT+16];

		for (l = 0; l < 42; l = l + 1) begin
			if (eid_leaf[l]) begin
				color[12 * l +: 12] <= s1_color[12 * l +: 12];
`ifdef CFG_ROP_DUAL_SOURCE
				src1[12 * l +: 12] <= d_src1[12 * l +: 12];
`endif
			end
		end
		if (eid_leaf[42]) begin
			color[511:504] <= s1_color[511:504];
`ifdef CFG_ROP_DUAL_SOURCE
			src1[511:504] <= d_src1[511:504];
`endif
		end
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
		if (eid_leaf[49])
			cur_layer <= (MAX_FB_LAYERS > 1) ? s1_layer : 12'd0;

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
			if (ebl_leaf[l]) begin
				r_bsrc[12 * l +: 12] <= p_bsrc[12 * l +: 12];
`ifdef CFG_ROP_DUAL_SOURCE
				r_bsrc1[12 * l +: 12] <= p_bsrc1[12 * l +: 12];
`endif
			end
		end
		if (ebl_leaf[42]) begin
			r_bsrc[511:504] <= p_bsrc[511:504];
`ifdef CFG_ROP_DUAL_SOURCE
			r_bsrc1[511:504] <= p_bsrc1[511:504];
`endif
		end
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

		/* Buffered S_BLEND_PREP2 line metadata latches (<= 16 FFs per leaf) */
		if (en_bp2_leaf_a[0]) begin
			line_rt <= rt;
			cached_drop <= p_drop;
			cached_ps <= p_ps[1:0];
			cached_lm <= {p_ps[4], |p_ps[4:3], |p_ps[4:2], |p_ps[4:1]};
			cached_xsh <= p_xsh;
		end
		if (en_bp2_leaf_a[8]) line_layer <= cur_layer;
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
	end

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

	/* Pre-registered wpix control & FSM conditions + flattened 1-hot FSM next-state */
	reg r_st_row, r_st_blend, r_st_bcommit;
	reg r_st_rw1, r_st_rw2, r_st_rw3, r_st_rw4, r_st_rw5, r_st_rw6, r_st_rp, r_st_rp2;
	reg r_scfg_tag_ok, r_scfg_ev_ok, r_bl_np_z;
	reg r_j_eq_pnl, r_g_eq_pnp, r_ev_any;
	(* keep = "true" *) wire idle_flush_go = idle_grp_r[10] && !s1_or_di_v && !r_pipe_nz_0 && !pipe_nz_1 && r_idle_is16 && r_ev_any;
	(* keep = "true" *) wire st0_miss_cand = idle_grp_r[11] && s1_v && !s1_nocol && pipe_all_empty && !s1_sm_zero;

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
	(* keep = "true" *) wire st0_miss = st0_miss_cand && !stream_hit_free;
	wire blend_fin_go = (r_st_blend && r_pmask_z) || r_st_bcommit;
	(* keep = "true", dont_touch = "true" *) reg [8:0] r_st_row_ni;
	wire [8:0] nxt_idle_m;
	wire nxt_idle_other = (blend_fin_go && bl_done_idle) || (r_st_flush && !r_edirty_nz && r_fsm);
	generate
	for (gh = 0; gh < 9; gh = gh + 1) begin : g_ni
		assign nxt_idle_m[gh] = r_sa_ni || (idle_grp_r[14] ? (!idle_flush_go && !st0_miss) :
			((r_st_row_ni[gh] && row_go_idle) || nxt_idle_other));
	end
	endgenerate
	wire nxt_idle = nxt_idle_m[0];
	wire nxt_fill_fw = !r_sa_nxt[0] && ((r_st_look_rw[6] && !r_look_hit_rw[6] && !r_edirty_nz_rw[6]) ||
	                   (r_st_evw && evw_done) || (r_st_fill_fw[N_FW-1] && !fill_done_fw[N_FW-1]));
	wire nxt_rw1        = !r_sa_nxt[0] && st0_miss;
	wire nxt_rw2        = !r_sa_nxt[0] && r_st_rw1;
	wire nxt_rw3        = !r_sa_nxt[0] && r_st_rw2;
	wire nxt_rw4        = !r_sa_nxt[0] && r_st_rw3;
	wire nxt_rw5        = !r_sa_nxt[0] && r_st_rw4;
	wire nxt_rw6        = !r_sa_nxt[0] && r_st_rw5;
	wire nxt_row        = !r_sa_nxt[0] && (r_st_rw6 || r_st_rp2);
	wire nxt_rp         = !r_sa_nxt[0] && ((r_st_row && row_go_prep) || (blend_fin_go && !bl_to_bp1 && bl_next_row) || (lf_st_wait && !lf_to_bp1));
	wire nxt_rp2        = !r_sa_nxt[0] && r_st_rp;
	wire nxt_lp         = !r_sa_nxt[0] && r_st_row && row_to_lp;
	wire nxt_look       = !r_sa_nxt[0] && r_st_lp;
	wire nxt_evw        = !r_sa_nxt[1] && ((r_st_look && !r_look_hit && r_edirty_nz) || (r_st_evw && !evw_done));
	wire nxt_fill       = !r_sa_nxt[1] && ((r_st_look && !r_look_hit && !r_edirty_nz) || (r_st_evw && evw_done) || (r_st_fill && !fill_done));
	wire nxt_bp1        = !r_sa_nxt[1] && ((r_st_row && row_to_bp1) || (blend_fin_go && bl_to_bp1) || (lf_st_wait && lf_to_bp1));
	wire nxt_bp2        = !r_sa_nxt[1] && r_st_bp1;
	wire nxt_blend      = !r_sa_nxt[1] && r_st_bp2;
	(* keep = "true", dont_touch = "true" *) reg r_st_bwait_fsm, bwait_d1_fsm;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_bl_path_fsm;
	(* keep = "true", dont_touch = "true" *) reg r_st_bwait_lce, bwait_d1_lce;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_bl_path_lce;
	wire p_ready_fsm = (r_bl_path_fsm == 2'd2 && bwait_d1_fsm) || (r_bl_path_fsm == 2'd0 && b_rvalid) || f_done;
	wire p_ready_lce = (r_bl_path_lce == 2'd2 && bwait_d1_lce) || (r_bl_path_lce == 2'd0 && b_rvalid) || f_done;
	wire nxt_bwait      = !r_sa_nxt[1] && ((r_st_blend && !r_pmask_z) || (r_st_bwait_fsm && !p_ready_fsm));
	wire nxt_bwait_cw   = !r_sa_nxt[1] && ((r_st_blend && !r_pmask_z) || (r_st_bwait     && !p_ready));
	wire nxt_bcommit    = !r_sa_nxt[1] && r_st_bwait_fsm && p_ready_fsm;
	wire nxt_flush_prep = !r_sa_nxt[1] && ((idle_grp_r[12] && idle_flush_go) || (r_st_flush && !r_edirty_nz && !r_fsm) || (r_st_flw && evw_done));
	wire nxt_flush      = !r_sa_nxt[1] && r_st_flush_prep;
	wire nxt_flw        = !r_sa_nxt[1] && ((r_st_flush && r_edirty_nz) || (r_st_flw && !evw_done));

	wire nxt_bw_or_bc = !r_sa_nxt[1] && ((r_st_blend && !r_pmask_z) || r_st_bwait);
	wire st_nf0_rest = ((nxt_rw3 | nxt_rw5 | nxt_row) | (nxt_evw | nxt_bp1 | nxt_blend | nxt_bcommit)) | (nxt_flw | nxt_flush_prep | nxt_rp2);
	wire [4:0] st_next_full = {
		(nxt_flush | nxt_flw) | (nxt_lp | nxt_flush_prep) | (nxt_rw6 | nxt_rp2),
		((nxt_look | nxt_evw) | (nxt_fill | nxt_bp1)) | ((nxt_bp2 | nxt_blend) | nxt_bw_or_bc),
		((nxt_rw4 | nxt_rw5) | (nxt_rp | nxt_row)) | ((nxt_bp2 | nxt_blend) | nxt_bw_or_bc) | (nxt_rw6 | nxt_rp2),
		((nxt_rw2 | nxt_rw3) | (nxt_rp | nxt_row)) | ((nxt_fill | nxt_bp1) | nxt_bw_or_bc) | (nxt_lp | nxt_flush_prep),
		st_nf0_rest | nxt_rw1
	};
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

	/* Flat parallel next-value logic for r, j, g, ev, erd, idle, r_line_stream_ok (<= 7 cmos3, FO <= 16) */
	wire r_clr0 =
		(idle_grp_r[12] && !s1_or_di_v && !pipe_busy && (idle == 5'd16) && r_ev_any) ||
		r_st_rw1 ||
		(r_st_row && (r_row_drop || (!r_row_lw && r_fsm && r_row_multi && r_j_eq_pnl))) ||
		(blend_fin_go && ((!r_bl_multi && r_g_eq_pnp) || (r_bl_multi && r_j_eq_pnl && r_fsm))) ||
		(r_st_flush && !r_edirty_nz && r_fsm);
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

	(* keep = "true", dont_touch = "true" *) reg pipe_v7_a, pipe_v7_b;
	(* keep = "true", dont_touch = "true" *) reg [8:0] pv8_g;
	(* keep = "true", dont_touch = "true" *) reg pv9_he;
	wire latch_commit_en_a = !r_sa_lce && ((pipe_v[10] && b_rvalid) || (r_st_bwait_lce && p_ready_lce));
	wire pipe_v_nz04_w = (pipe_v[4:0] != 5'd0);
	wire pipe_v_nz59_w = (pipe_v[9:5] != 5'd0);
	wire pipe_v_z_9_0_w = !pipe_v_nz04_w && !pipe_v_nz59_w && !pv9_he;
	wire req_go_fw = req_wr_go_w || req_rd_go_w;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			req_valid <= 1'b0; req_valid_fw <= 4'd0;
			wait_rsp <= 1'b0;  wait_rsp_fw <= 4'd0;
		end else if (r_sa_req) begin
			if (req_valid && req_ready) begin
				req_valid <= 1'b0;
				wait_rsp <= 1'b1;
				req_valid_fw <= 4'd0;
				wait_rsp_fw <= 4'hF;
			end else if (rsp_valid) begin
				wait_rsp <= 1'b0;
				wait_rsp_fw <= 4'd0;
			end
		end else begin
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
			if (rsp_valid) begin
				wait_rsp <= 1'b0;
				wait_rsp_fw <= 4'd0;
			end
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			pipe_v <= 11'd0;
		end else if (r_sa_p0) begin
			pipe_v <= 11'd0;
		end else begin
			pipe_v[0] <= do_stream;
			for (ps_i = 1; ps_i <= 10; ps_i = ps_i + 1)
				pipe_v[ps_i] <= (ps_i == 9) ? pv8_g[7] : pipe_v[ps_i - 1];
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			pipe_v7_a <= 1'b0; pipe_v7_b <= 1'b0;
			pv8_g <= 9'd0;
		end else if (r_sa_p1) begin
			pipe_v7_a <= 1'b0; pipe_v7_b <= 1'b0;
			pv8_g <= 9'd0;
		end else begin
			pipe_v7_a <= pipe_v[6];
			pipe_v7_b <= pipe_v[6];
			pv8_g[4:0] <= {5{pipe_v7_a}};
			pv8_g[8:5] <= {4{pipe_v7_b}};
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fsm_b_valid <= 1'b0;
			f_go <= 1'b0;
			ev[0] <= 1'b0;
			ev[1] <= 1'b0;
			erd[0] <= 1'b0;
			erd[1] <= 1'b0;
			line_match_valid <= 1'b0;
			stream_cfg_ok <= 1'b0;
			r_line_stream_ok <= 1'b0;
			idle <= 5'd0;
			r_idle_is16 <= 1'b0;
			commit_v <= 1'b0;
		end else if (r_sa_b2a) begin
			fsm_b_valid <= 1'b0;
			f_go <= 1'b0;
			ev[0] <= 1'b0;
			ev[1] <= 1'b0;
			erd[0] <= 1'b0;
			erd[1] <= 1'b0;
			line_match_valid <= 1'b0;
			stream_cfg_ok <= 1'b0;
			r_line_stream_ok <= 1'b0;
			idle <= 5'd0;
			r_idle_is16 <= 1'b0;
			commit_v <= 1'b0;
		end else begin
			fsm_b_valid <= r_st_blend && !r_pmask_z && (r_bl_path == 2'd0);
			f_go        <= r_st_blend && !r_pmask_z && (r_bl_path == 2'd1);
			commit_v    <= latch_commit_en_a;
			if (st_we || r_st_rw1 || r_st_evw || r_st_flush_prep) begin
				line_match_valid <= 1'b0;
				stream_cfg_ok <= 1'b0;
				r_line_stream_ok <= 1'b0;
			end else if (r_st_bp2 && !r_bl_multi && g_fsm == 2'd0) begin
				line_match_valid <= 1'b1;
				stream_cfg_ok <= bp2_stream_ok;
				r_line_stream_ok <= bp2_stream_ok;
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
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			line_stream_ok_drep <= {N_DREP{1'b0}};
			bwait_d1 <= 1'b0; bwait_d1_fsm <= 1'b0; bwait_d1_lce <= 1'b0;
			release_valid <= 1'b0;
		end else if (r_sa_b2b) begin
			line_stream_ok_drep <= {N_DREP{1'b0}};
			bwait_d1 <= 1'b0; bwait_d1_fsm <= 1'b0; bwait_d1_lce <= 1'b0;
			release_valid <= 1'b0;
		end else begin
			release_valid <= commit_v && commit_is_stream;
			if (st_we || r_st_rw1 || r_st_evw || r_st_flush_prep)
				line_stream_ok_drep <= {N_DREP{1'b0}};
			else if (r_st_bp2 && !r_bl_multi && g_fsm == 2'd0)
				line_stream_ok_drep <= {N_DREP{bp2_stream_ok}};
			if (r_st_blend && !r_pmask_z) begin
				bwait_d1 <= 1'b0; bwait_d1_fsm <= 1'b0; bwait_d1_lce <= 1'b0;
			end else if (r_st_bwait) begin
				bwait_d1 <= 1'b1; bwait_d1_fsm <= 1'b1; bwait_d1_lce <= 1'b1;
			end
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			bwait_d1_lpe <= 10'd0;
		else if (r_sa_b2c)
			bwait_d1_lpe <= 10'd0;
		else if (r_st_blend && !r_pmask_z)
			bwait_d1_lpe <= 10'd0;
		else if (r_st_bwait)
			bwait_d1_lpe <= 10'h3FF;
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			release_oh <= 16'd0;
		else if (r_sa_rel)
			release_oh <= 16'd0;
		else if (commit_v && commit_is_stream)
			release_oh <= {
				(commit_id == 4'd15), (commit_id == 4'd14), (commit_id == 4'd13), (commit_id == 4'd12),
				(commit_id == 4'd11), (commit_id == 4'd10), (commit_id == 4'd9),  (commit_id == 4'd8),
				(commit_id == 4'd7),  (commit_id == 4'd6),  (commit_id == 4'd5),  (commit_id == 4'd4),
				(commit_id == 4'd3),  (commit_id == 4'd2),  (commit_id == 4'd1),  (commit_id == 4'd0)
			};
		else
			release_oh <= 16'd0;
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
			pipe_v0_bdst <= 8'd0;
			pipe_v0_bdst_a <= 16'd0;
			pipe_nz_1_r <= 1'b0;
			commit_v_rep <= {N_CREP{1'b0}};
			commit_v_rep_a <= {(2*N_BE16){1'b0}};
			commit_is_stream <= 1'b0;
			commit_id <= 4'd0;
			commit_wr0_en <= {LINE_BYTES{1'b0}};
			commit_wr1_en <= {LINE_BYTES{1'b0}};
			r_look_hit <= 1'b0;
			r_edirty_nz <= 1'b0;
			r_wdata_ce_r <= {N_NIB{1'b0}};
			r_pmask <= 4'd0;
			r_pmask_z <= 1'b0;
			s1_sh <= 1'b0; s1_sh_drep <= {N_DREP{1'b0}};
			s1_sh0 <= 1'b0; s1_sh1 <= 1'b0;
			s1_sh0_drep <= {N_DREP{1'b0}}; s1_sh1_drep <= {N_DREP{1'b0}};
			release_id <= 4'd0;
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
			for (l = 0; l < N_NIB; l = l + 1)
				r_wdata_ce_r[l] <= r_st_lp_wd[l / ((N_NIB + 7) / 8)] || r_st_fp_wd[l / ((N_NIB + 7) / 8)];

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
			pv9_he <= pv8_g[7];
			for (ps_i = 0; ps_i < 5 * N_BGRP; ps_i = ps_i + 1)
				pv9_pre_r[ps_i] <= pv8_g[ps_i / 12];
			pv9_u8_r[5:0]  <= {6{pv8_g[7]}};
			pv9_u8_r[11:6] <= {6{pv8_g[8]}};
			pv9_lpe  <= {N_LPE_P{pv8_g[7]}};
			pv10_cw  <= {N_CW_P{pipe_v[9]}};

			commit_v_rep_a <= {(2*N_BE16){latch_commit_en_a}};
			if (latch_commit_en_a) begin
				commit_is_stream <= pipe_v[10] && b_rvalid;
				commit_id <= pipe_id[10];
			end
			if (commit_v && commit_is_stream)
				release_id <= commit_id;

			r <= r_nxt_g[0]; r_fsm <= r_nxt_g[0]; r_fill <= r_nxt_g[0]; r_tag <= r_nxt_g[0];
			r_req_ln <= r_nxt_g[0]; r_dty_lo <= r_nxt_g[0]; r_dty_hi <= r_nxt_g[0];
			r_wpix_r <= r_nxt_g[0]; r_crb_r <= {2{r_nxt_g[0]}}; r_req_ln_rep <= {4{r_nxt_g[0]}};
			r_fsm_rn[11:0] <= {12{r_nxt_g[1]}}; r_tag_cmp <= {3{r_nxt_g[1]}};
			r_fsm_rn[14:12] <= {3{r_nxt_g[2]}}; r_dty_cd_r <= {8{r_nxt_g[2]}}; r_dty_be_r[3:0] <= {4{r_nxt_g[2]}};
			r_dty_be_r[7:4] <= {4{r_nxt_g[3]}}; r_edclr_r <= {(2*N_BE16){r_nxt_g[3]}};
			r_fill_et <= {4{r_nxt_g[4]}};
			r_fill_edclr <= {(2*N_BE16){r_nxt_g[13]}};
			for (l = 0; l < N_NIB; l = l + 1) begin
				r_fill_fw0[l] <= r_fsm_rn[5 + (l % 5)];
				r_fill_fw1[l] <= r_fsm_rn[10 + (l % 5)];
				r_wdata_r[l]  <= r_fsm_rn[l % 5];
			end
			j <= j_nxt;
			j_wpix <= j_nxt;
			g <= g_nxt;
			g_fsm <= g_nxt;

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

			if (r_st_bp2_pz) begin
				r_pmask <= p_mask;
				r_pmask_z <= (p_mask == 4'd0);
			end
		end
	end

	/* Datapath registers: free-running without reset */
	integer l_dp, ps_dp;
	always @(posedge clk) begin
		if (req_go_w)
			req_write <= req_wr_go_w;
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
		for (l_dp = 0; l_dp < N_BE16; l_dp = l_dp + 1) begin
			if (req_go_a[5 + (l_dp % 2)]) begin
				req_be[16 * l_dp +: 8]     <= req_wr_a[5 + (l_dp % 2)] ? (r_dty_be_r[2 * l_dp + 0] ? edirty[1][16 * l_dp +: 8]     : edirty[0][16 * l_dp +: 8])     : 8'd0;
				req_be[16 * l_dp + 8 +: 8] <= req_wr_a[5 + (l_dp % 2)] ? (r_dty_be_r[2 * l_dp + 1] ? edirty[1][16 * l_dp + 8 +: 8] : edirty[0][16 * l_dp + 8 +: 8]) : 8'd0;
			end
		end
		for (l_dp = 0; l_dp < N_NIB; l_dp = l_dp + 1) begin
			if (r_wdata_ce_r[l_dp])
				req_wdata[4 * l_dp +: 4] <= r_wdata_leaf[l_dp] ? edat[1][4 * l_dp +: 4] : edat[0][4 * l_dp +: 4];
		end
		pipe_id[0] <= alloc_id;
		pipe_soff[0] <= {str_line_off_p1, str_line_off, str_line_off_p1, str_line_off};
		pipe_mask[0] <= s0_mask;
		pipe_ent[0] <= 4'b1100;
		pipe_ps[0] <= cached_ps;
		pipe_lm[0] <= cached_lm;
		for (ps_dp = 1; ps_dp <= 9; ps_dp = ps_dp + 1) begin
			pipe_id[ps_dp] <= pipe_id[ps_dp - 1];
			pipe_soff[ps_dp] <= pipe_soff[ps_dp - 1];
			pipe_mask[ps_dp] <= pipe_mask[ps_dp - 1];
			pipe_ent[ps_dp] <= pipe_ent[ps_dp - 1];
			pipe_ps[ps_dp] <= pipe_ps[ps_dp - 1];
			pipe_lm[ps_dp] <= pipe_lm[ps_dp - 1];
		end
		pipe_id[10] <= pipe_id[9];
		r_crb_r_a <= {8{r_nxt_g[14]}};
		if (r_st_bp1) begin
			r_scfg_tag_ok <= rb0_aligned_r && rb1_aligned_r;
			r_scfg_ev_ok <= ev[0] && ev[1] &&
				(mask[7:0] != 8'd0) && (mask[15:8] != 8'd0) &&
				(erd[0] || !r_row_read) && (erd[1] || !r_row_read);
		end
	end

	/* Datapath entry data: free-running without reset */
	integer b_idx_edat;
	always @(posedge clk) begin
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
	end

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

`ifdef CFG_ROP_DUAL_SOURCE
	wire unused_ok = &{1'b0, rsp_write, rsp_tag, rsp_error, (MRT_COUNT != 0),
		wb_rb1_co, wb_addr_co, tag_x0_co, tag_x1_co, off_p1_co_unused, j1_co_unused, g1_co_unused, idle1_co_unused, p_addr, p_addr1, p_row_base1, p_xoff,
		alloc_ready, release_id, use_stream_res, commit_v_rep, stream_ok, stream_hit_w, lce_mid, xsh_t0[0],
		p_multi_b, p_read, p_path, p_drop, p_lw,
		cached_drop, cached_row_base0, cached_row_base1, cached_xsh, cached_multi, cached_np, cached_path, cached_read,
		cached_tag_x0[LA_W-1:13], cached_tag_x1[LA_W-1:13]};
`else
	wire unused_ok = &{1'b0, rsp_write, rsp_tag, rsp_error, (MRT_COUNT != 0), d_src1, p_bsrc1,
		wb_rb1_co, wb_addr_co, tag_x0_co, tag_x1_co, off_p1_co_unused, j1_co_unused, g1_co_unused, idle1_co_unused, p_addr, p_addr1, p_row_base1, p_xoff,
		alloc_ready, release_id, use_stream_res, commit_v_rep, stream_ok, stream_hit_w, lce_mid, xsh_t0[0],
		p_multi_b, p_read, p_path, p_drop, p_lw,
		cached_drop, cached_row_base0, cached_row_base1, cached_xsh, cached_multi, cached_np, cached_path, cached_read,
		cached_tag_x0[LA_W-1:13], cached_tag_x1[LA_W-1:13]};
`endif
endmodule

`default_nettype wire
