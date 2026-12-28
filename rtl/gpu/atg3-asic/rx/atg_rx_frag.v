/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_frag: the RX's fragment warps: packs up to 8
 * covered quads of one triangle (from atg_rx_scan, fq_*) into a 32-lane
 * warp of SU 0, copies the triangle's 3 × VARYING_COUNT varying words
 * from the PT into the warp's primitive table (and its primitive map, 0:
 * one triangle per warp), writes the registers of every lane of the quads
 * and starts the warp with a new sequence number.
 *
 * Per lane (atg_rx_bary does the arithmetic, about 200 cycles a quad):
 * r0-r2 = b0, b1, b2 and r3 = z at the pixel centre (z clamped to [0, 1]
 * with one sample, not clamped with four: the render output adds each
 * sample's depth slope and clamps; not clamped with DEPTH_CLAMP[1]), r4, r5 = x + 0.5, y + 0.5, r6 = the
 * lane's samples (fq_scov, after the sample mask test; 0 in a helper
 * lane), and with MS_CTRL[4] (CENTROID) r7-r9 = b0, b1, b2 at the
 * centroid: the centre when it is inside the triangle (fq_ccov) or the
 * lane has no sample, else the covered sample of the lowest index.
 * With four samples (MS_CTRL[3:0] = 2), once per triangle (the first warp)
 * the depth slopes d_s of the samples (atg_rx_bary), sent with every warp
 * as primitive table words 0xFF8-0xFFB after the map (atg_su_exp keeps
 * them for the render output; atg_su_lda ignores them).
 *
 * States: COL (quads in) →(8 quads, or the triangle's end after some)→
 * ALLOC (fl_req) →(fl_gnt)→ [DZ] → COPY → per quad: [BARY at the
 * centroid] → BARY → WR → GO → COL.  See spec/gpu/rx/atg_rx_frag.md.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"
`ifdef CFG_ENABLE_MSAA
`define ATG_RX_DEFAULT_ENABLE_MSAA (`CFG_ENABLE_MSAA != 0)
`else
`define ATG_RX_DEFAULT_ENABLE_MSAA 0
`endif

module atg_rx_frag_asic #(
	parameter ENABLE_MSAA = `ATG_RX_DEFAULT_ENABLE_MSAA,
	parameter ENABLE_EARLY_DS = 1
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (VARYING_COUNT, 0x05B) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire sess_abort,
	/* The set-up triangle (atg_rx_setup's sp_tri, taken with the scan) */
	input wire t_load,
	input wire [27:0] t_load_v,
	input wire [15:0] fq_valid_v,
	input wire [19:0] fq_end_v,
	output wire [6:0] fq_ready_v,
	output wire [6:0] busy_v,
	input wire [767:0] t_tri,
	input wire [31:0] t_prim_id,
	input wire [31:0] t_layer,
	input wire [31:0] t_vp_idx,
	/* Covered quads from atg_rx_scan */
	input wire fq_valid,
	output wire fq_ready,
	input wire [31:0] fq_xy,
	input wire [15:0] fq_scov,
	input wire [3:0] fq_ccov,
	input wire fq_end,
	output wire busy,
	/* PT of SU 0 (read port shared with atg_rx_clip, which waits while pt_busy) */
	output wire pt_rd,
	output wire [7:0] pt_idx,
	output wire [6:0] pt_word,
	input wire [31:0] pt_rdata,
	output wire pt_busy,
	input wire c_pt_busy,
	/* Fragment warps to the SU (atg_su fl_*) */
	output wire fl_req,
	input wire fl_gnt,
	output wire fl_we,
	output wire [5:0] fl_reg,
	output wire [4:0] fl_lane,
	output wire [31:0] fl_data,
	output wire fl_pw_we,
	output wire [11:0] fl_pw_addr,
	output wire [31:0] fl_pw_data,
	output wire fl_go,
	output wire [31:0] fl_mask,
	output wire [95:0] fl_info,
	/* Early-DS handshake (atg_rx_frag <-> atg_rop_ds) */
	output wire eds_req_valid,
	input wire eds_req_ready,
	output wire [31:0] eds_req_xy,
	output wire [15:0] eds_req_smask,
	output wire [511:0] eds_req_sdepth,
	output wire eds_req_front,
	output wire [11:0] eds_req_layer,
	input wire eds_rsp_valid,
	input wire [15:0] eds_rsp_smask,
	/* Sequence numbers (atg_rx_order) */
	output wire sq_req,
	input wire [15:0] sq_seq
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	localparam [8:0] S_EARLY_Z_CTRL = 9'h02C;
	localparam [3:0] S_COL = 4'd0, S_ALLOC = 4'd1, S_COPY = 4'd2, S_DZ = 4'd3, S_BARYC = 4'd4,
		S_BARY = 4'd5, S_WR = 4'd6, S_GO = 4'd7,
		S_EDS_DZ = 4'd8, S_EDS_BARY = 4'd9, S_EDS_Z = 4'd10, S_EDS_REQ = 4'd11, S_EDS_WAIT = 4'd12;
	localparam [31:0] ONE = 32'h3F800000;

	(* keep = "true", dont_touch = "true" *) reg [7:0] r_sa_l1;
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_sa_int;
	(* keep = "true", dont_touch = "true" *) reg [5:0] r_sa_out;
	(* keep = "true", dont_touch = "true" *) reg r_bary_rst_n;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_sa_l1      <= 8'd0;
			r_sa_int     <= 32'd0;
			r_sa_out     <= 6'd0;
			r_bary_rst_n <= 1'b0;
		end else begin
			r_sa_l1         <= {8{sess_abort}};
			r_sa_int[3:0]   <= {4{r_sa_l1[0]}};
			r_sa_int[7:4]   <= {4{r_sa_l1[1]}};
			r_sa_int[11:8]  <= {4{r_sa_l1[2]}};
			r_sa_int[15:12] <= {4{r_sa_l1[3]}};
			r_sa_int[19:16] <= {4{r_sa_l1[4]}};
			r_sa_int[23:20] <= {4{r_sa_l1[5]}};
			r_sa_int[27:24] <= {4{r_sa_l1[6]}};
			r_sa_int[31:28] <= {4{r_sa_l1[7]}};
			r_sa_out        <= {6{sess_abort || r_sa_l1[0] || r_sa_int[0]}};
			r_bary_rst_n    <= !(sess_abort || r_sa_l1[0]);
		end
	end

	(* max_fanout = 16 *) reg [3:0] st;
	(* max_fanout = 16 *) reg r_st_col, r_st_col_a, r_st_col_b, r_st_col_c, r_st_col_d, r_st_col_e, r_st_col_f;
	(* keep = "true", dont_touch = "true" *) reg [6:0] r_st_col_out_v, r_n3_out_v, r_n_nz_out_v;
	reg r_st_alloc, r_st_alloc_b, r_st_alloc_c, r_st_copy, r_st_dz, r_st_baryc, r_st_bary, r_st_bary_wl, r_st_bary_wr, r_st_bary_z, r_st_wr;
	reg r_st_eds_dz, r_st_eds_bary, r_st_eds_z, r_st_eds_req, r_st_eds_wait;
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_st_eds_z_fa, r_st_eds_z_fb;
	reg [3:0] r_st_copy_map, r_st_copy_ds;
	reg [7:0] r_st_go_v, r_go_seq_done_v, r_fl_we_int_v;
	reg [1:0] r_st_baryc_osel;
	reg [7:0] r_st_alloc_sq;
	reg [9:0] r_sel_qnxt_q;
	reg r_st_wr_wl, r_st_wr_wr, r_copy_armed_b;
	(* keep = "true", dont_touch = "true" *) reg r_st_wr_wl_b, r_st_wr_wl_c, r_st_wr_wr_b, r_st_wr_wr_c;
	(* keep = "true", dont_touch = "true" *) reg r_st_wr_wl_d, r_st_wr_wl_e, r_st_wr_wl_f;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_wl_rep_b, r_wl_rep_c, r_wl_rep_d, r_wl_rep_e, r_wl_rep_f;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_wr_rep_b, r_wr_rep_c;
	(* keep = "true", dont_touch = "true" *) reg r_nreg_m1_cent_b, r_nreg_m1_cent_c;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_cv_a, r_cv_b;
	reg r_n3_a, r_n3_b, r_n3_c, r_n3_d, r_n3_e, r_n3_f;
	reg [7:0] r_qslot_x, r_qslot_y, r_qslot_s0, r_qslot_s1, r_qslot_os;
	reg [7:0] r_qclr_lo, r_qclr_hi;
	reg [1:0] r_cb_s1;
	reg [7:0] r_cb0_we, r_cb1_we, r_cb2_we, r_dz_we, r_zcl_we_lo, r_zcl_we_hi;
	reg r_zcl_s1;

	reg [6:0] vc;	/* VARYING_COUNT, 0-64 */
	reg [6:0] vc_m1;
	reg ms4;	/* MS_CTRL[3:0] = 1 (2x) or 2 (4x) */
	reg ms2;	/* MS_CTRL[3:0] = 1 (2x) */
	reg cent;	/* MS_CTRL[4] */
	reg sample_sh;	/* MS_CTRL[5] */
	reg dclip;	/* DEPTH_CLAMP[1] (CAPS[30]): r3 not clamped when depth clip and not clamp */
	reg [1:0] dc;	/* DEPTH_CLAMP[1:0] */
	reg fs_force_early_tests;
	reg r_raw;
	wire eds_active = (ENABLE_EARLY_DS != 0) && fs_force_early_tests && !r_raw;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_eds_act;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_eds_act <= 4'd0;
		else        r_eds_act <= {4{eds_active}};
	end

	wire [6:0] st_vc_m1;
	wire st_vc_m1_bo_unused;
	am_sub #(.W(7)) u_vcm1 (.a(st_wdata[6:0]), .b(7'd1), .bi(1'b0), .d(st_vc_m1), .bo(st_vc_m1_bo_unused));

	/* Zero-CARRY4 saturation check: st_wdata > 64 */
	(* keep = "true" *) wire vc_hi0 = |st_wdata[12:7];
	(* keep = "true" *) wire vc_hi1 = |st_wdata[18:13];
	(* keep = "true" *) wire vc_hi2 = |st_wdata[24:19];
	(* keep = "true" *) wire vc_hi3 = |st_wdata[31:25];
	(* keep = "true" *) wire vc_lo_nz = |st_wdata[5:0];
	wire vc_gt_64 = vc_hi0 || vc_hi1 || vc_hi2 || vc_hi3 || (st_wdata[6] && vc_lo_nz);

	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			dclip <= 1'b0;
			dc <= 2'd0;
			fs_force_early_tests <= 1'b0;
		end else if (st_we && st_idx == GHCI_S_DEPTH_CLAMP) begin
			dclip <= st_wdata[1] && !st_wdata[0];
			dc <= st_wdata[1:0];
		end else if (st_we && st_idx == S_EARLY_Z_CTRL) begin
			fs_force_early_tests <= st_wdata[0];
		end
	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			vc <= 7'd0;
			vc_m1 <= 7'd0;
		end else if (st_we && st_idx == GHCI_S_VARYING_COUNT) begin
			vc <= vc_gt_64 ? 7'd64 : st_wdata[6:0];
			vc_m1 <= vc_gt_64 ? 7'd63 : st_vc_m1;
		end
	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			ms4 <= 1'b0;
			ms2 <= 1'b0;
			cent <= 1'b0;
			sample_sh <= 1'b0;
		end else if (st_we && st_idx == GHCI_S_MS_CTRL) begin
			ms4 <= (ENABLE_MSAA != 0) && ((st_wdata[3:0] == 4'd1) || (st_wdata[3:0] == 4'd2));
			ms2 <= (ENABLE_MSAA != 0) && (st_wdata[3:0] == 4'd1);
			cent <= st_wdata[4];
			sample_sh <= (ENABLE_MSAA != 0) && st_wdata[5];
		end

	/* The triangle: 12 plane words (z, 1/w, b0/w, b1/w × A, B, C), bbox origin, PT entries. */
	(* extract_reset = "no" *) reg [383:0] pl;
	(* extract_reset = "no" *) reg [15:0] bx0, by0;
	(* extract_reset = "no" *) reg [23:0] ent;
	reg [31:0] r_prim_id;
	reg [31:0] r_layer32;
	reg [31:0] r_vp_idx32;
	reg front;
	reg dz_done;	/* the samples' depth slopes of this triangle are made */
	(* dont_touch = "true" *)
	reg r_fl_we;
	(* max_fanout = 16 *) reg r_fl_we_int;

	wire [27:0] t_load_b = t_load_v;
	genvar gi_t;
	generate
	for (gi_t = 0; gi_t < 24; gi_t = gi_t + 1) begin : g_pl_load
		always @(posedge clk) begin
			if (t_load_b[gi_t])
				pl[16 * gi_t +: 16] <= t_tri[352 + 16 * gi_t +: 16];
		end
	end
	endgenerate

	always @(posedge clk) begin
		if (t_load_b[24])
			bx0 <= t_tri[303:288];
		if (t_load_b[25])
			by0 <= t_tri[319:304];
		if (t_load_b[26])
			ent[15:0] <= t_tri[751:736];
		if (t_load_b[27]) begin
			ent[23:16] <= t_tri[759:752];
			front <= t_tri[763];
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_raw      <= 1'b0;
			r_prim_id  <= 32'd0;
			r_layer32  <= 32'd0;
			r_vp_idx32 <= 32'd0;
		end else begin
			if (t_load_b[27]) r_raw            <= t_tri[764];
			if (t_load_b[24]) r_prim_id[15:0]  <= t_prim_id[15:0];
			if (t_load_b[25]) r_prim_id[31:16] <= t_prim_id[31:16];
			if (t_load_b[26]) r_layer32[15:0]  <= t_layer[15:0];
			if (t_load_b[27]) r_layer32[31:16] <= t_layer[31:16];
			if (t_load_b[24]) r_vp_idx32[15:0] <= t_vp_idx[15:0];
			if (t_load_b[25]) r_vp_idx32[31:16]<= t_vp_idx[31:16];
		end
	end

	/* The warp's quads: position, samples, centres, and pre-decoded centroid offsets. */
	(* extract_reset = "no" *) reg [15:0] qbx_arr [0:7];
	(* extract_reset = "no" *) reg [15:0] qby_arr [0:7];
	reg [15:0] qbs_arr [0:7];
	(* extract_reset = "no" *) reg [11:0] qosel_arr [0:7];
	reg [7:0] qneedc_arr;
	reg [15:0] qcc_lo, qcc_hi;
	wire [31:0] qcc = {qcc_hi, qcc_lo};
	(* max_fanout = 16 *) reg [3:0] n;	/* quads collected */
	(* max_fanout = 16 *) reg [2:0] qi;	/* the quad being written */
	(* dont_touch = "true", extract_reset = "no" *) reg [2:0] r_qi_rep [0:14];
	/* Sample shading splitter (MS_CTRL[5] && ms4): iterate covered samples per quad. */
	reg [1:0] ss_s;
	wire ss_en = sample_sh && ms4;
	wire [1:0] ss_max = ms2 ? 2'd1 : 2'd3;
	wire [3:0] ss_cov = {fq_scov[{2'd3, ss_s}], fq_scov[{2'd2, ss_s}], fq_scov[{2'd1, ss_s}], fq_scov[{2'd0, ss_s}]};
	wire [3:0] ss_lane_mask = (ss_s == 2'd0) ? 4'b0001 : (ss_s == 2'd1) ? 4'b0010 : (ss_s == 2'd2) ? 4'b0100 : 4'b1000;
	wire [15:0] fq_scov_eff = ss_en ? {
		(ss_cov[3] ? ss_lane_mask : 4'd0),
		(ss_cov[2] ? ss_lane_mask : 4'd0),
		(ss_cov[1] ? ss_lane_mask : 4'd0),
		(ss_cov[0] ? ss_lane_mask : 4'd0)
	} : fq_scov;
	wire [3:0] fq_ccov_eff = ss_en ? ss_cov : fq_ccov;
	wire fq_v_ss = fq_valid && (fq_end || (ss_cov != 4'd0));
	wire fq_valid_eff = ss_en ? fq_v_ss : fq_valid;
	wire fq_end_eff = fq_end;
	wire [15:0] fq_valid_v_eff = ss_en ? {16{fq_v_ss}} : fq_valid_v;
	wire [19:0] fq_end_v_eff = ss_en ? {20{fq_end}} : fq_end_v;
	wire fq_ready_int;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			ss_s <= 2'd0;
		else if (r_sa_int[0] || !ss_en)
			ss_s <= 2'd0;
		else if (fq_valid && fq_end && fq_ready_int)
			ss_s <= 2'd0;
		else if (fq_valid && !fq_end && ((ss_cov == 4'd0) || fq_ready_int))
			ss_s <= (ss_s == ss_max) ? 2'd0 : {ss_s[1] ^ ss_s[0], ~ss_s[0]};
	end
	assign fq_ready_v = r_st_col_out_v & (~r_n3_out_v) & ~{7{r_sa_out[5]}};
	assign fq_ready_int = r_st_col && !n[3] && !r_sa_out[4];
	assign fq_ready = ss_en ? (!fq_valid ? fq_ready_int : fq_end ? fq_ready_int : ((ss_cov == 4'd0) ? (ss_s == ss_max) : (fq_ready_int && (ss_s == ss_max)))) : fq_ready_int;
	wire fq_take = fq_valid_v_eff[9] && fq_ready_int;

	/* Early-DS holding registers & 1-cycle registered response capture */
	reg [15:0] eds_qx, eds_qy, eds_scov;
	reg [3:0]  eds_ccov;
	reg [11:0] eds_osel_hold;
	(* extract_reset = "no" *) reg [511:0] r_eds_sdepth;
	reg [4:0] eds_z_cnt;
	reg [3:0] eds_wr_idx;
	wire eds_cap_q = r_st_col && !n[3] && !r_sa_out[4] && r_eds_act[0] && fq_valid_v_eff[9] && !fq_end_v_eff[9];

	reg r_eds_rsp_v;
	reg [15:0] r_eds_rsp_smask;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_eds_accept;
	(* keep = "true", dont_touch = "true" *) reg [5:0]  r_eds_reject;
	wire eds_rsp_nz_w = (|eds_rsp_smask[7:0]) || (|eds_rsp_smask[15:8]);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_eds_rsp_v     <= 1'b0;
			r_eds_rsp_smask <= 16'd0;
			r_eds_accept    <= 12'd0;
			r_eds_reject    <= 6'd0;
		end else if (r_sa_int[1]) begin
			r_eds_rsp_v     <= 1'b0;
			r_eds_accept    <= 12'd0;
			r_eds_reject    <= 6'd0;
		end else begin
			r_eds_rsp_v     <= r_st_eds_wait && eds_rsp_valid && !r_eds_rsp_v;
			r_eds_accept    <= {12{r_st_eds_wait && eds_rsp_valid && !r_eds_rsp_v && eds_rsp_nz_w}};
			r_eds_reject    <= {6{r_st_eds_wait && eds_rsp_valid && !r_eds_rsp_v && !eds_rsp_nz_w}};
			if (r_st_eds_wait && eds_rsp_valid && !r_eds_rsp_v)
				r_eds_rsp_smask <= eds_rsp_smask;
		end
	end

	reg [11:0] eds_osel_out;
	integer k_eds;
	always @(*) begin
		for (k_eds = 0; k_eds < 4; k_eds = k_eds + 1) begin
			eds_osel_out[3 * k_eds +: 3] = ss_en ?
				eds_osel_hold[3 * k_eds +: 3] :
				((eds_ccov[k_eds] || (r_eds_rsp_smask[4 * k_eds +: 4] == 4'd0)) ? 3'd0 :
				ms2 ? (r_eds_rsp_smask[4 * k_eds + 0] ? 3'd5 : 3'd6) :
				r_eds_rsp_smask[4 * k_eds + 0] ? 3'd1 : r_eds_rsp_smask[4 * k_eds + 1] ? 3'd2 :
				r_eds_rsp_smask[4 * k_eds + 2] ? 3'd3 : 3'd4);
		end
	end
	wire eds_needc_out =
		(!eds_ccov[0] && (r_eds_rsp_smask[3:0]   != 4'd0)) ||
		(!eds_ccov[1] && (r_eds_rsp_smask[7:4]   != 4'd0)) ||
		(!eds_ccov[2] && (r_eds_rsp_smask[11:8]  != 4'd0)) ||
		(!eds_ccov[3] && (r_eds_rsp_smask[15:12] != 4'd0));

	/* Buffered fq_xy for 8 quad array entries (fanout 8) */
	wire [31:0] fq_xy_b;
	generate
	for (gi_t = 0; gi_t < 32; gi_t = gi_t + 1) begin : g_fqxy_buf
		assign fq_xy_b[gi_t] = fq_xy[gi_t];
	end
	reg [11:0] fq_osel_in;
	integer k_in;
	always @(*) begin
		for (k_in = 0; k_in < 4; k_in = k_in + 1) begin
			fq_osel_in[3 * k_in +: 3] = ss_en ?
				(ms2 ? (ss_s[0] ? 3'd6 : 3'd5) :
				 (ss_s == 2'd0) ? 3'd1 : (ss_s == 2'd1) ? 3'd2 : (ss_s == 2'd2) ? 3'd3 : 3'd4) :
				((fq_ccov[k_in] || (fq_scov[4 * k_in +: 4] == 4'd0)) ? 3'd0 :
				ms2 ? (fq_scov[4 * k_in + 0] ? 3'd5 : 3'd6) :
				fq_scov[4 * k_in + 0] ? 3'd1 : fq_scov[4 * k_in + 1] ? 3'd2 :
				fq_scov[4 * k_in + 2] ? 3'd3 : 3'd4);
		end
	end
	wire fq_needc_in =
		(!fq_ccov_eff[0] && (fq_scov_eff[3:0]   != 4'd0)) ||
		(!fq_ccov_eff[1] && (fq_scov_eff[7:4]   != 4'd0)) ||
		(!fq_ccov_eff[2] && (fq_scov_eff[11:8]  != 4'd0)) ||
		(!fq_ccov_eff[3] && (fq_scov_eff[15:12] != 4'd0));

	for (gi_t = 0; gi_t < 8; gi_t = gi_t + 1) begin : g_quad_arr
		wire fqv_xy = (gi_t < 4) ? fq_valid_v_eff[0] : fq_valid_v_eff[1];
		wire fqe_xy = (gi_t < 4) ? fq_end_v_eff[0]   : fq_end_v_eff[1];
		wire fqv_s0 = (gi_t < 4) ? fq_valid_v_eff[2] : fq_valid_v_eff[10];
		wire fqe_s0 = (gi_t < 4) ? fq_end_v_eff[2]   : fq_end_v_eff[10];
		wire fqv_s1 = (gi_t < 4) ? fq_valid_v_eff[3] : fq_valid_v_eff[11];
		wire fqe_s1 = (gi_t < 4) ? fq_end_v_eff[3]   : fq_end_v_eff[11];
		wire fqv_os = (gi_t < 4) ? fq_valid_v_eff[4] : fq_valid_v_eff[12];
		wire fqe_os = (gi_t < 4) ? fq_end_v_eff[4]   : fq_end_v_eff[12];
		(* keep = "true" *) wire q_we_x_col  = r_qslot_x[gi_t]  && !r_eds_act[0] && fqv_xy && !fqe_xy;
		(* keep = "true" *) wire q_we_y_col  = r_qslot_y[gi_t]  && !r_eds_act[0] && fqv_xy && !fqe_xy;
		(* keep = "true" *) wire q_we_s0_col = r_qslot_s0[gi_t] && !r_eds_act[1] && fqv_s0 && !fqe_s0;
		(* keep = "true" *) wire q_we_s1_col = r_qslot_s1[gi_t] && !r_eds_act[1] && fqv_s1 && !fqe_s1;
		(* keep = "true" *) wire q_we_nc_col = r_qslot_s1[gi_t] && !r_eds_act[2] && ((gi_t < 4) ? fq_valid_v_eff[13] : fq_valid_v_eff[14]) && !((gi_t < 4) ? fq_end_v_eff[13] : fq_end_v_eff[14]);
		(* keep = "true" *) wire q_we_os_col = r_qslot_os[gi_t] && !r_eds_act[2] && fqv_os && !fqe_os;
		(* keep = "true" *) wire q_we_x_eds  = r_qslot_x[gi_t]  && r_eds_accept[0];
		(* keep = "true" *) wire q_we_y_eds  = r_qslot_y[gi_t]  && r_eds_accept[1];
		(* keep = "true" *) wire q_we_s0_eds = r_qslot_s0[gi_t] && r_eds_accept[2];
		(* keep = "true" *) wire q_we_s1_eds = r_qslot_s1[gi_t] && r_eds_accept[3];
		(* keep = "true" *) wire q_we_os_eds = r_qslot_os[gi_t] && r_eds_accept[4];
		wire q_clr_sync_lo = r_qclr_lo[gi_t] || r_sa_int[2 + (gi_t / 4)];
		wire q_clr_sync_hi = r_qclr_hi[gi_t] || r_sa_int[4 + (gi_t / 4)];

	always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				qbs_arr[gi_t][7:0]  <= 8'd0;
				qbs_arr[gi_t][15:8] <= 8'd0;
			end else begin
				if (q_clr_sync_lo)
					qbs_arr[gi_t][7:0] <= 8'd0;
				else if (q_we_s0_eds)
					qbs_arr[gi_t][7:0] <= r_eds_rsp_smask[7:0];
				else if (q_we_s0_col)
					qbs_arr[gi_t][7:0] <= fq_scov_eff[7:0];
				if (q_clr_sync_hi)
					qbs_arr[gi_t][15:8] <= 8'd0;
				else if (q_we_s1_eds)
					qbs_arr[gi_t][15:8] <= r_eds_rsp_smask[15:8];
				else if (q_we_s1_col)
					qbs_arr[gi_t][15:8] <= fq_scov_eff[15:8];
			end
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				qneedc_arr[gi_t] <= 1'b0;
			else if (q_clr_sync_hi)
				qneedc_arr[gi_t] <= 1'b0;
			else if (q_we_s1_eds)
				qneedc_arr[gi_t] <= eds_needc_out;
			else if (q_we_nc_col)
				qneedc_arr[gi_t] <= fq_needc_in;
		end
		always @(posedge clk) begin
			if (q_we_x_eds)
				qbx_arr[gi_t] <= eds_qx;
			else if (q_we_x_col)
				qbx_arr[gi_t] <= fq_xy_b[15:0];
			if (q_we_y_eds)
				qby_arr[gi_t] <= eds_qy;
			else if (q_we_y_col)
				qby_arr[gi_t] <= fq_xy_b[31:16];
			if (q_we_os_eds)
				qosel_arr[gi_t] <= eds_osel_out;
			else if (q_we_os_col)
				qosel_arr[gi_t] <= fq_osel_in;
		end
	end
	endgenerate

	wire [31:0] qbc;	/* the lanes with a sample (fl_info's coverage) */
	genvar gi_l;
	generate
	for (gi_t = 0; gi_t < 8; gi_t = gi_t + 1) begin : g_qbc_q
		for (gi_l = 0; gi_l < 4; gi_l = gi_l + 1) begin : g_qbc_l
			assign qbc[4 * gi_t + gi_l] = (qbs_arr[gi_t][4 * gi_l +: 4] != 4'd0);
		end
	end
	endgenerate

	integer k;

	reg [15:0] r_qx, r_qy, r_s4q;
	reg [11:0] r_osel;
	reg [3:0]  r_ccq;
	wire [15:0] qx  = r_qx;
	wire [15:0] qy  = r_qy;
	wire [15:0] s4q = r_s4q;	/* the quad's samples */
	wire [3:0]  ccq = r_ccq;

	/* Pre-decoded centroid offsets of the quad's lanes (registered via qi_nxt to eliminate 8:1 mux before bary) */
	wire [11:0] osel = r_osel;
	wire needc = qneedc_arr[r_qi_rep[5]];
	wire needc_b = qneedc_arr[r_qi_rep[4]];
	wire [15:0] s4q_unused = s4q;
	wire [3:0] ccq_unused = ccq;

	wire is_baryc_lo, is_baryc_hi;
	assign is_baryc_lo = r_st_baryc_osel[0];
	assign is_baryc_hi = r_st_baryc_osel[1];
	wire [11:0] bary_osel_in = r_st_eds_bary ? 12'd0 :
		{(is_baryc_hi || ss_en) ? osel[11:6] : 6'd0, (is_baryc_lo || ss_en) ? osel[5:0] : 6'd0};

	/* The lane arithmetic. */
	reg bgo;
	wire b_busy, b_done;
	wire [127:0] ob0, ob1, ob2, oz, ods;
	atg_rx_bary bary (.clk(clk), .rst_n(r_bary_rst_n), .i_start(bgo && !(r_st_dz || r_st_eds_dz)),
		.i_dz(bgo && (r_st_dz || r_st_eds_dz)), .i_ms2(ms2), .i_pl(pl), .i_qx(qx), .i_qy(qy), .i_bx0(bx0), .i_by0(by0),
		.i_osel(bary_osel_in), .busy(b_busy), .o_done(b_done), .o_b0(ob0),
		.o_b1(ob1), .o_b2(ob2), .o_z(oz), .o_ds(ods));
	(* extract_reset = "no" *) reg [127:0] cb0, cb1, cb2;	/* the centroid's barycentrics */
	(* extract_reset = "no" *) reg [127:0] dsv;		/* the triangle's d_s */

	/* Early-DS pipelined depth adder, viewport zmin/zmax tracker, and depth clamper (Depth <= 10, FO <= 16, 0 bare arith) */
	wire eds_z_done;
	generate
	if (ENABLE_EARLY_DS != 0) begin : g_eds_dp
		reg [31:0] vzs, vzo, zmin, zmax;
		reg r_zmin_nan, r_zmin_zero, r_zmax_nan, r_zmax_zero;
		reg eds_fa_v, eds_vz_trig;
		reg [4:0] eds_vz_pipe;
		(* keep = "true", dont_touch = "true" *) reg r_sa_eds;
		(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [31:0] r_eds_fa_a [0:3];
		(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [31:0] r_eds_fa_b [0:3];
		wire eds_fa_o;
		wire [31:0] eds_fa_r;

		atg_rx_fadd_asic #(.LAT(4)) u_eds_fadd (
			.clk(clk), .rst_n(rst_n), .i_valid(eds_fa_v),
			.i_a0(r_eds_fa_a[0]), .i_a1(r_eds_fa_a[0]), .i_a2(r_eds_fa_a[0]),
			.i_a3(r_eds_fa_a[1]), .i_a4(r_eds_fa_a[1]), .i_a5(r_eds_fa_a[1]),
			.i_a6(r_eds_fa_a[2]), .i_a7(r_eds_fa_a[2]), .i_a8(r_eds_fa_a[2]),
			.i_a9(r_eds_fa_a[3]), .i_a10(r_eds_fa_a[3]), .i_a11(r_eds_fa_a[3]),
			.i_b0(r_eds_fa_b[0]), .i_b1(r_eds_fa_b[0]), .i_b2(r_eds_fa_b[0]),
			.i_b3(r_eds_fa_b[1]), .i_b4(r_eds_fa_b[1]), .i_b5(r_eds_fa_b[1]),
			.i_b6(r_eds_fa_b[2]), .i_b7(r_eds_fa_b[2]), .i_b8(r_eds_fa_b[2]),
			.i_b9(r_eds_fa_b[3]), .i_b10(r_eds_fa_b[3]), .i_b11(r_eds_fa_b[3]),
			.i_sub_v(8'd0),
			.o_valid(eds_fa_o), .o_r(eds_fa_r)
		);

		/* Viewport zmin/zmax 2-stage comparator: fp32_le_fn(vzo, r_vz_far, 1'b1) */
		reg [31:0] r_vz_far;
		reg r_vz_cmp_s1, r_vz_cmp_s2;
		reg r_vz_bo_fa_m_o, r_vz_bo_o_m_fa;
		reg r_vzo_nan, r_vzo_zero, r_vzf_nan, r_vzf_zero;
		wire [30:0] vz_d_u0, vz_d_u1;
		wire vz_bo_fa_m_o, vz_bo_o_m_fa;
		am_sub #(.W(31)) u_vz_sub0 (.a(r_vz_far[30:0]), .b(vzo[30:0]), .bi(1'b0), .d(vz_d_u0), .bo(vz_bo_fa_m_o));
		am_sub #(.W(31)) u_vz_sub1 (.a(vzo[30:0]), .b(r_vz_far[30:0]), .bi(1'b0), .d(vz_d_u1), .bo(vz_bo_o_m_fa));
		wire vz_le_w = (r_vzo_nan || r_vzf_nan) ? 1'b1 :
			(r_vzo_zero && r_vzf_zero) ? 1'b1 :
			(vzo[31] != r_vz_far[31]) ? vzo[31] :
			vzo[31] ? !r_vz_bo_o_m_fa : !r_vz_bo_fa_m_o;

		/* Clamp pipeline: S0(in) -> S1a(c0/c1) -> S1b(z1 [0,1]) -> S2a(am_sub) -> S2b(sel) -> S3(out+onehot) -> S4(r_eds_sdepth) */
		reg        r_cz_v, r_cz_is1x, r_cz_last;
		reg [3:0]  r_cz_idx;
		reg [31:0] r_cz_in;

		reg        r_cz_s1a_v, r_cz_s1a_is1x, r_cz_s1a_last;
		reg [3:0]  r_cz_s1a_idx;
		reg [31:0] r_cz_s1a_in;
		(* keep = "true", dont_touch = "true" *) reg [3:0] r_cz_c0, r_cz_c1;

		reg        r_cz_s1_v, r_cz_s1_is1x, r_cz_s1_last;
		reg [3:0]  r_cz_s1_idx;
		reg [31:0] r_cz_z1;

		reg        r_cz_s2a_v, r_cz_s2a_is1x, r_cz_s2a_last;
		reg [3:0]  r_cz_s2a_idx;
		reg [31:0] r_cz_z2a;
		reg        r_bo_zmin_m_z1, r_bo_z1_m_zmin, r_bo_z1_m_zmax, r_bo_zmax_m_z1;
		reg        r_z1_nan, r_z1_zero;

		(* keep = "true", dont_touch = "true" *) reg [7:0] r_cz_s2b_v;
		(* keep = "true", dont_touch = "true" *) reg [3:0] r_cz_s2b_is1x;
		reg        r_cz_s2b_last;
		(* keep = "true", dont_touch = "true" *) reg [3:0] r_cz_s2b_idx [0:7];
		reg [31:0] r_cz_z2b;
		(* keep = "true", dont_touch = "true" *) reg [7:0] r_cz_sel_min, r_cz_sel_max;

		reg        r_cz_s3_v, r_cz_s3_last;
		(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [31:0] r_cz_out_a, r_cz_out_b;
		(* keep = "true", dont_touch = "true" *) reg [15:0] r_eds_we_lo, r_eds_we_hi;
		(* keep = "true", dont_touch = "true" *) reg [15:0] r_eds_clr_lo, r_eds_clr_hi;

		wire [30:0] cz_d_u0, cz_d_u1, cz_d_u2, cz_d_u3;
		wire bo_zmin_m_z1_w, bo_z1_m_zmin_w, bo_z1_m_zmax_w, bo_zmax_m_z1_w;
		am_sub #(.W(31)) u_cz_sub0 (.a(zmin[30:0]),    .b(r_cz_z1[30:0]), .bi(1'b0), .d(cz_d_u0), .bo(bo_zmin_m_z1_w));
		am_sub #(.W(31)) u_cz_sub1 (.a(r_cz_z1[30:0]), .b(zmin[30:0]),    .bi(1'b0), .d(cz_d_u1), .bo(bo_z1_m_zmin_w));
		am_sub #(.W(31)) u_cz_sub2 (.a(r_cz_z1[30:0]), .b(zmax[30:0]),    .bi(1'b0), .d(cz_d_u2), .bo(bo_z1_m_zmax_w));
		am_sub #(.W(31)) u_cz_sub3 (.a(zmax[30:0]),    .b(r_cz_z1[30:0]), .bi(1'b0), .d(cz_d_u3), .bo(bo_zmax_m_z1_w));

		/* S1: [0,1] clamp */
		wire cz_in_mnz = (|r_cz_in[11:0]) || (|r_cz_in[22:12]);
		wire cz_in_nan = (&r_cz_in[30:23]) && cz_in_mnz;
		wire cz_in_gt1 = r_cz_in[30] || ((&r_cz_in[29:23]) && cz_in_mnz);
		wire cz_c0 = !dc[1] && (r_cz_in[31] || cz_in_nan);
		wire cz_c1 = !dc[1] && !cz_c0 && cz_in_gt1;

		/* S2b: fp32_le_fn(z1, zmin, 1'b1) and fp32_le_fn(zmax, z1, 1'b0) */
		wire cz_le_min_w = (r_z1_nan || r_zmin_nan) ? 1'b1 :
			(r_z1_zero && r_zmin_zero) ? 1'b1 :
			(r_cz_z2a[31] != zmin[31]) ? r_cz_z2a[31] :
			r_cz_z2a[31] ? !r_bo_z1_m_zmin : !r_bo_zmin_m_z1;
		wire cz_ge_max_w = (r_zmax_nan || r_z1_nan) ? 1'b0 :
			(r_zmax_zero && r_z1_zero) ? 1'b1 :
			(zmax[31] != r_cz_z2a[31]) ? zmax[31] :
			zmax[31] ? !r_bo_zmax_m_z1 : !r_bo_z1_m_zmax;

		/* Pure Boolean incrementers (0 bare +) */
		wire [4:0] eds_z_cnt_p1 = {
			eds_z_cnt[4] ^ (&eds_z_cnt[3:0]),
			eds_z_cnt[3] ^ (&eds_z_cnt[2:0]),
			eds_z_cnt[2] ^ (&eds_z_cnt[1:0]),
			eds_z_cnt[1] ^ eds_z_cnt[0],
			~eds_z_cnt[0]
		};
		wire [3:0] eds_wr_idx_p1 = {
			eds_wr_idx[3] ^ (&eds_wr_idx[2:0]),
			eds_wr_idx[2] ^ (&eds_wr_idx[1:0]),
			eds_wr_idx[1] ^ eds_wr_idx[0],
			~eds_wr_idx[0]
		};

		/* 4:1 muxes for oz and dsv (0 bare *) */
		wire [31:0] oz_1x_mux = (eds_z_cnt[1:0] == 2'd0) ? oz[31:0] :
			(eds_z_cnt[1:0] == 2'd1) ? oz[63:32] :
			(eds_z_cnt[1:0] == 2'd2) ? oz[95:64] : oz[127:96];
		wire [31:0] oz_ms_mux = (eds_z_cnt[3:2] == 2'd0) ? oz[31:0] :
			(eds_z_cnt[3:2] == 2'd1) ? oz[63:32] :
			(eds_z_cnt[3:2] == 2'd2) ? oz[95:64] : oz[127:96];
		wire [31:0] dsv_ms_mux = (eds_z_cnt[1:0] == 2'd0) ? dsv[31:0] :
			(eds_z_cnt[1:0] == 2'd1) ? dsv[63:32] :
			(eds_z_cnt[1:0] == 2'd2) ? dsv[95:64] : dsv[127:96];

		wire eds_vz_we = st_we && ((st_idx == GHCI_S_VIEWPORT + 9'd4) || (st_idx == GHCI_S_VIEWPORT + 9'd5));
		wire [31:0] eds_fa_a_nxt, eds_fa_b_nxt;
		genvar g_ef;
		for (g_ef = 0; g_ef < 8; g_ef = g_ef + 1) begin : g_eds_fa_mux
			assign eds_fa_a_nxt[4*g_ef +: 4] = r_st_eds_z_fa[g_ef] ? oz_ms_mux[4*g_ef +: 4]  : vzo[4*g_ef +: 4];
			assign eds_fa_b_nxt[4*g_ef +: 4] = r_st_eds_z_fb[g_ef] ? dsv_ms_mux[4*g_ef +: 4] : vzs[4*g_ef +: 4];
		end
		integer ie_s;
		/* Non-reset datapath pipeline registers (RstInD/EN = 0, FO <= 12 on all control nets) */
		always @(posedge clk) begin
			for (ie_s = 0; ie_s < 4; ie_s = ie_s + 1) begin
				r_eds_fa_a[ie_s] <= eds_fa_a_nxt;
				r_eds_fa_b[ie_s] <= eds_fa_b_nxt;
			end
			if (r_st_eds_z && !ms4) begin
				r_cz_in   <= oz_1x_mux;
				r_cz_idx  <= {eds_z_cnt[1:0], 2'b00};
				r_cz_is1x <= 1'b1;
				r_cz_last <= (eds_z_cnt[1:0] == 2'd3);
			end else begin
				r_cz_in   <= eds_fa_r;
				r_cz_idx  <= eds_wr_idx;
				r_cz_is1x <= 1'b0;
				r_cz_last <= (eds_wr_idx == 4'd15);
			end
			r_cz_s1a_is1x <= r_cz_is1x;
			r_cz_s1a_last <= r_cz_last;
			r_cz_s1a_idx  <= r_cz_idx;
			r_cz_s1a_in   <= r_cz_in;
			r_cz_c0       <= {4{cz_c0}};
			r_cz_c1       <= {4{cz_c1}};
			r_cz_s1_is1x  <= r_cz_s1a_is1x;
			r_cz_s1_last  <= r_cz_s1a_last;
			r_cz_s1_idx   <= r_cz_s1a_idx;
			r_cz_z1[7:0]   <= r_cz_c0[0] ? 8'd0 : (r_cz_c1[0] ? ONE[7:0]   : r_cz_s1a_in[7:0]);
			r_cz_z1[15:8]  <= r_cz_c0[1] ? 8'd0 : (r_cz_c1[1] ? ONE[15:8]  : r_cz_s1a_in[15:8]);
			r_cz_z1[23:16] <= r_cz_c0[2] ? 8'd0 : (r_cz_c1[2] ? ONE[23:16] : r_cz_s1a_in[23:16]);
			r_cz_z1[31:24] <= r_cz_c0[3] ? 8'd0 : (r_cz_c1[3] ? ONE[31:24] : r_cz_s1a_in[31:24]);
			r_cz_s2a_is1x  <= r_cz_s1_is1x;
			r_cz_s2a_last  <= r_cz_s1_last;
			r_cz_s2a_idx   <= r_cz_s1_idx;
			r_cz_z2a       <= r_cz_z1;
			r_bo_zmin_m_z1 <= bo_zmin_m_z1_w;
			r_bo_z1_m_zmin <= bo_z1_m_zmin_w;
			r_bo_z1_m_zmax <= bo_z1_m_zmax_w;
			r_bo_zmax_m_z1 <= bo_zmax_m_z1_w;
			r_z1_nan       <= (&r_cz_z1[30:23]) && ((|r_cz_z1[11:0]) || (|r_cz_z1[22:12]));
			r_z1_zero      <= !(|r_cz_z1[30:16]) && !(|r_cz_z1[15:0]);
			r_cz_s2b_is1x  <= {4{r_cz_s2a_is1x}};
			r_cz_s2b_last  <= r_cz_s2a_last;
			for (ie_s = 0; ie_s < 8; ie_s = ie_s + 1)
				r_cz_s2b_idx[ie_s] <= r_cz_s2a_idx;
			r_cz_z2b       <= r_cz_z2a;
			r_cz_sel_min   <= {8{dc[0] && cz_le_min_w}};
			r_cz_sel_max   <= {8{dc[0] && !cz_le_min_w && cz_ge_max_w}};
		end

		/* Resettable viewport zmin/zmax & EDS pipeline valid/counter control (<= 14 FFs per abort leaf) */
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				vzs          <= ONE;
				vzo          <= 32'd0;
				zmin         <= 32'd0;
				zmax         <= ONE;
				r_zmin_nan   <= 1'b0; r_zmin_zero <= 1'b1;
				r_zmax_nan   <= 1'b0; r_zmax_zero <= 1'b0;
				eds_vz_trig  <= 1'b0;
				eds_vz_pipe  <= 5'd0;
				r_sa_eds     <= 1'b0;
				eds_fa_v     <= 1'b0;
				r_vz_far     <= 32'd0;
				r_vz_cmp_s1  <= 1'b0;
				r_vz_cmp_s2  <= 1'b0;
				r_vz_bo_fa_m_o <= 1'b0; r_vz_bo_o_m_fa <= 1'b0;
				r_vzo_nan <= 1'b0; r_vzo_zero <= 1'b1;
				r_vzf_nan <= 1'b0; r_vzf_zero <= 1'b1;
				eds_z_cnt    <= 5'd0;
				eds_wr_idx   <= 4'd0;
				r_cz_v       <= 1'b0;
				r_cz_s1a_v   <= 1'b0;
				r_cz_s1_v    <= 1'b0;
				r_cz_s2a_v   <= 1'b0;
				r_cz_s2b_v   <= 8'd0;
				r_cz_s3_v    <= 1'b0;
				r_cz_s3_last <= 1'b0;
				r_eds_we_lo  <= 16'd0; r_eds_we_hi  <= 16'd0;
				r_eds_clr_lo <= 16'd0; r_eds_clr_hi <= 16'd0;
			end else begin
				r_sa_eds    <= r_sa_l1[1];
				eds_vz_trig <= eds_vz_we;
				eds_vz_pipe[4:1] <= eds_vz_pipe[3:0];
				eds_vz_pipe[0]   <= 1'b0;
				if (st_we && st_idx == GHCI_S_VIEWPORT + 9'd4) vzs <= st_wdata;
				if (st_we && st_idx == GHCI_S_VIEWPORT + 9'd5) vzo <= st_wdata;
				eds_fa_v    <= 1'b0;
				r_vz_cmp_s1 <= 1'b0;
				r_vz_cmp_s2 <= r_vz_cmp_s1;
				if (eds_fa_o && eds_vz_pipe[4]) begin
					r_vz_far    <= eds_fa_r;
					r_vz_cmp_s1 <= 1'b1;
				end
				if (r_vz_cmp_s1) begin
					r_vz_bo_fa_m_o <= vz_bo_fa_m_o;
					r_vz_bo_o_m_fa <= vz_bo_o_m_fa;
					r_vzo_nan  <= (&vzo[30:23]) && ((|vzo[11:0]) || (|vzo[22:12]));
					r_vzo_zero <= !(|vzo[30:16]) && !(|vzo[15:0]);
					r_vzf_nan  <= (&r_vz_far[30:23]) && ((|r_vz_far[11:0]) || (|r_vz_far[22:12]));
					r_vzf_zero <= !(|r_vz_far[30:16]) && !(|r_vz_far[15:0]);
				end
				if (r_vz_cmp_s2) begin
					if (vz_le_w) begin
						zmin <= vzo;      r_zmin_nan <= r_vzo_nan; r_zmin_zero <= r_vzo_zero;
						zmax <= r_vz_far; r_zmax_nan <= r_vzf_nan; r_zmax_zero <= r_vzf_zero;
					end else begin
						zmin <= r_vz_far; r_zmin_nan <= r_vzf_nan; r_zmin_zero <= r_vzf_zero;
						zmax <= vzo;      r_zmax_nan <= r_vzo_nan; r_zmax_zero <= r_vzo_zero;
					end
				end

				if (r_sa_int[6]) begin
					eds_z_cnt  <= 5'd0;
					eds_wr_idx <= 4'd0;
					r_cz_v     <= 1'b0;
					r_cz_s1a_v <= 1'b0;
					r_cz_s1_v  <= 1'b0;
					r_cz_s2a_v <= 1'b0;
				end else begin
					r_cz_v <= 1'b0;
					if (r_st_eds_z) begin
						if (!ms4) begin
							if (!eds_z_cnt[4] && !eds_z_cnt[3] && !eds_z_cnt[2]) begin
								r_cz_v    <= 1'b1;
								eds_z_cnt <= eds_z_cnt_p1;
							end
						end else begin
							if (!eds_z_cnt[4]) begin
								eds_fa_v  <= 1'b1;
								eds_z_cnt <= eds_z_cnt_p1;
							end
							if (eds_fa_o && !eds_vz_pipe[4]) begin
								r_cz_v     <= 1'b1;
								eds_wr_idx <= eds_wr_idx_p1;
							end
						end
					end else begin
						eds_z_cnt  <= 5'd0;
						eds_wr_idx <= 4'd0;
						if (eds_vz_trig) begin
							eds_fa_v       <= 1'b1;
							eds_vz_pipe[0] <= 1'b1;
						end
					end
					r_cz_s1a_v <= r_cz_v;
					r_cz_s1_v  <= r_cz_s1a_v;
					r_cz_s2a_v <= r_cz_s1_v;
				end

				if (r_sa_eds) begin
					r_cz_s2b_v   <= 8'd0;
					r_cz_s3_v    <= 1'b0;
					r_cz_s3_last <= 1'b0;
				end else begin
					r_cz_s2b_v   <= {8{r_cz_s2a_v}};
					r_cz_s3_v    <= r_cz_s2b_v[0];
					r_cz_s3_last <= r_cz_s2b_last;
				end
				for (ie_s = 0; ie_s < 16; ie_s = ie_s + 1) begin
					r_eds_we_lo[ie_s]  <= r_cz_s2b_v[ie_s / 4]     && (r_cz_s2b_idx[ie_s / 4] == ie_s[3:0]);
					r_eds_we_hi[ie_s]  <= r_cz_s2b_v[4 + ie_s / 4] && (r_cz_s2b_idx[4 + ie_s / 4] == ie_s[3:0]);
					r_eds_clr_lo[ie_s] <= r_cz_s2b_v[ie_s / 4]     && r_cz_s2b_is1x[ie_s / 8]     && (ie_s[1:0] != 2'd0) && (r_cz_s2b_idx[ie_s / 4][3:2] == ie_s[3:2]);
					r_eds_clr_hi[ie_s] <= r_cz_s2b_v[4 + ie_s / 4] && r_cz_s2b_is1x[2 + ie_s / 8] && (ie_s[1:0] != 2'd0) && (r_cz_s2b_idx[4 + ie_s / 4][3:2] == ie_s[3:2]);
				end
			end
		end

		always @(posedge clk) begin
			r_cz_out_a[7:0]   <= r_cz_sel_min[0] ? zmin[7:0]   : (r_cz_sel_max[0] ? zmax[7:0]   : r_cz_z2b[7:0]);
			r_cz_out_a[15:8]  <= r_cz_sel_min[1] ? zmin[15:8]  : (r_cz_sel_max[1] ? zmax[15:8]  : r_cz_z2b[15:8]);
			r_cz_out_a[23:16] <= r_cz_sel_min[2] ? zmin[23:16] : (r_cz_sel_max[2] ? zmax[23:16] : r_cz_z2b[23:16]);
			r_cz_out_a[31:24] <= r_cz_sel_min[3] ? zmin[31:24] : (r_cz_sel_max[3] ? zmax[31:24] : r_cz_z2b[31:24]);
			r_cz_out_b[7:0]   <= r_cz_sel_min[4] ? zmin[7:0]   : (r_cz_sel_max[4] ? zmax[7:0]   : r_cz_z2b[7:0]);
			r_cz_out_b[15:8]  <= r_cz_sel_min[5] ? zmin[15:8]  : (r_cz_sel_max[5] ? zmax[15:8]  : r_cz_z2b[15:8]);
			r_cz_out_b[23:16] <= r_cz_sel_min[6] ? zmin[23:16] : (r_cz_sel_max[6] ? zmax[23:16] : r_cz_z2b[23:16]);
			r_cz_out_b[31:24] <= r_cz_sel_min[7] ? zmin[31:24] : (r_cz_sel_max[7] ? zmax[31:24] : r_cz_z2b[31:24]);
		end

		genvar g_ed;
		for (g_ed = 0; g_ed < 16; g_ed = g_ed + 1) begin : g_eds_sd_wr
			always @(posedge clk) begin
				if (r_eds_we_lo[g_ed])       r_eds_sdepth[32 * g_ed +: 16]      <= (g_ed < 8) ? r_cz_out_a[15:0]  : r_cz_out_b[15:0];
				else if (r_eds_clr_lo[g_ed]) r_eds_sdepth[32 * g_ed +: 16]      <= 16'd0;
				if (r_eds_we_hi[g_ed])       r_eds_sdepth[32 * g_ed + 16 +: 16] <= (g_ed < 8) ? r_cz_out_a[31:16] : r_cz_out_b[31:16];
				else if (r_eds_clr_hi[g_ed]) r_eds_sdepth[32 * g_ed + 16 +: 16] <= 16'd0;
			end
		end

		assign eds_z_done     = r_cz_s3_v && r_cz_s3_last;
		assign eds_req_valid  = r_st_eds_req && !r_sa_out[3];
		assign eds_req_xy     = {eds_qy, eds_qx};
		assign eds_req_smask  = eds_scov;
		assign eds_req_sdepth = r_eds_sdepth;
		assign eds_req_front  = front;
		assign eds_req_layer  = r_layer32[11:0];
		wire unused_eds_dp = &{1'b0, vz_d_u0, vz_d_u1, cz_d_u0, cz_d_u1, cz_d_u2, cz_d_u3};
	end else begin : g_no_eds_dp
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				eds_z_cnt    <= 5'd0;
				eds_wr_idx   <= 4'd0;
				r_eds_sdepth <= 512'd0;
			end
		end
		assign eds_z_done     = 1'b1;
		assign eds_req_valid  = 1'b0;
		assign eds_req_xy     = 32'd0;
		assign eds_req_smask  = 16'd0;
		assign eds_req_sdepth = 512'd0;
		assign eds_req_front  = 1'b0;
		assign eds_req_layer  = 12'd0;
		wire unused_no_eds = &{1'b0, eds_req_ready, eds_rsp_valid, eds_rsp_smask, r_eds_sdepth, eds_z_cnt, eds_wr_idx, dc[0], r_sa_int[6], r_st_eds_z_fa, r_st_eds_z_fb};
	end
	endgenerate

	/* Pre-computed lane coordinates x + 0.5, y + 0.5 during S_BARY (LAT = 5 + 1 = 6 cycles, BARY takes > 40 cycles) */
	wire [31:0] x2_p [0:1];
	wire [31:0] y2_p [0:1];
	/* The lane's x and y below 2^15 (the converter takes 15 bits). */
	(* extract_reset = "no" *) reg [14:0] r_xl [0:1];
	(* extract_reset = "no" *) reg [14:0] r_yl [0:1];
	(* extract_reset = "no" *) reg [31:0] r_xc [0:1];
	(* extract_reset = "no" *) reg [31:0] r_yc [0:1];
	wire [3:0] xy_bo_unused;
	generate
	wire [2:0] ss_x_frac = !sample_sh ? 3'd4 :
		(r_osel[2:0] == 3'd1) ? 3'd3 : (r_osel[2:0] == 3'd2) ? 3'd7 :
		(r_osel[2:0] == 3'd3) ? 3'd1 : (r_osel[2:0] == 3'd4) ? 3'd5 :
		(r_osel[2:0] == 3'd5) ? 3'd6 : (r_osel[2:0] == 3'd6) ? 3'd2 : 3'd4;
	wire [2:0] ss_y_frac = !sample_sh ? 3'd4 :
		(r_osel[2:0] == 3'd1) ? 3'd1 : (r_osel[2:0] == 3'd2) ? 3'd3 :
		(r_osel[2:0] == 3'd3) ? 3'd5 : (r_osel[2:0] == 3'd4) ? 3'd7 :
		(r_osel[2:0] == 3'd5) ? 3'd6 : (r_osel[2:0] == 3'd6) ? 3'd2 : 3'd4;
	for (gi_t = 0; gi_t < 2; gi_t = gi_t + 1) begin : g_xy_pipe
		wire [14:0] xl_w = {qx[14:1], (gi_t == 1) ? 1'b1 : qx[0]};
		wire [14:0] yl_w = {qy[14:1], (gi_t == 1) ? 1'b1 : qy[0]};
		always @(posedge clk) begin
			r_xl[gi_t] <= xl_w;
			r_yl[gi_t] <= yl_w;
		end
		atg_rx_fix2f_pipe #(.W(19), .F(0), .SIGNED(0)) u_x2 (.clk(clk), .rst_n(rst_n), .i_v({1'b0, r_xl[gi_t], ss_x_frac}), .o_f(x2_p[gi_t]));
		atg_rx_fix2f_pipe #(.W(19), .F(0), .SIGNED(0)) u_y2 (.clk(clk), .rst_n(rst_n), .i_v({1'b0, r_yl[gi_t], ss_y_frac}), .o_f(y2_p[gi_t]));

		/* Subtract 3 from exponent (bits [30:23]) via 8-bit am_sub (0 Pre-LUTs, 0 Post-LUTs) */
		wire [7:0] exp_x_m1, exp_y_m1;
		am_sub #(.W(8)) u_ex (.a(x2_p[gi_t][30:23]), .b(8'd3), .bi(1'b0), .d(exp_x_m1), .bo(xy_bo_unused[2 * gi_t + 0]));
		am_sub #(.W(8)) u_ey (.a(y2_p[gi_t][30:23]), .b(8'd3), .bi(1'b0), .d(exp_y_m1), .bo(xy_bo_unused[2 * gi_t + 1]));

		always @(posedge clk) begin
			r_xc[gi_t] <= {x2_p[gi_t][31], exp_x_m1, x2_p[gi_t][22:0]};
			r_yc[gi_t] <= {y2_p[gi_t][31], exp_y_m1, y2_p[gi_t][22:0]};
		end
	end
	endgenerate

	/* Pre-computed clamped Z per lane on b_done (0 CARRY4s on fl_data path) */
	wire [3:0] z_gt_one_bo, z_gt_one_unused;
	wire [123:0] z_sub_d_unused;
	(* extract_reset = "no" *) reg [31:0] r_zcl [0:3];
`ifdef MUT_R3_CLAMP
	wire zclamp = 1'b1;
`else
`ifdef MUT_RX_DCLIP
	wire zclamp = !ms4;
`else
	wire zclamp = !ms4 && !dclip;
`endif
`endif
	generate
	for (gi_t = 0; gi_t < 4; gi_t = gi_t + 1) begin : g_zcl_lane
		wire [31:0] z_lane = oz[32 * gi_t +: 32];
		/* ONE = 32'h3F800000: ONE[30:0] < z_lane[30:0] <==> z[30] || (&z[29:23] && |z[22:0]) */
		assign z_gt_one_bo[gi_t] = z_lane[30] || ((&z_lane[29:23]) && (|z_lane[22:0]));
		assign z_sub_d_unused[31 * gi_t +: 31] = 31'd0;
		assign z_gt_one_unused[gi_t] = 1'b0;
		(* keep = "true" *) wire z_ef = &z_lane[30:23];
		(* keep = "true" *) wire z_m0 = |z_lane[5:0];
		(* keep = "true" *) wire z_m1 = |z_lane[11:6];
		(* keep = "true" *) wire z_m2 = |z_lane[17:12];
		(* keep = "true" *) wire z_m3 = |z_lane[22:18];
		(* dont_touch = "true" *)
		reg r_z_zero_lo, r_z_zero_hi, r_z_gt1_lo, r_z_gt1_hi;
		wire z_we_lo = r_zcl_we_lo[gi_t];
		wire z_we_hi = r_zcl_we_hi[gi_t];
		always @(posedge clk) begin
			r_z_zero_lo <= zclamp && (z_lane[31] || (z_ef && (z_m0 || z_m1 || z_m2 || z_m3)));
			r_z_zero_hi <= zclamp && (z_lane[31] || (z_ef && (z_m0 || z_m1 || z_m2 || z_m3)));
			r_z_gt1_lo  <= zclamp && z_gt_one_bo[gi_t];
			r_z_gt1_hi  <= zclamp && z_gt_one_bo[gi_t];
			if (z_we_lo)
				r_zcl[gi_t][15:0]  <= r_z_zero_lo ? 16'd0 : (r_z_gt1_lo ? ONE[15:0]  : z_lane[15:0]);
			if (z_we_hi)
				r_zcl[gi_t][31:16] <= r_z_zero_hi ? 16'd0 : (r_z_gt1_hi ? ONE[31:16] : z_lane[31:16]);
		end
	end
	endgenerate

	/* The copy: reads (cv, cw) → writes 3 cycles later; then the map, then d_s. */
	(* extract_reset = "no" *) reg [1:0] cv;
	(* extract_reset = "no" *) reg [6:0] cw;
	reg rd_done, map_done, pos_phase;
	(* shreg_extract = "no" *) reg [2:0] r_rv_q;
	(* shreg_extract = "no" *) reg [1:0] r_rv_v1, r_rv_v2, r_rv_v3;
	(* shreg_extract = "no" *) reg [6:0] r_rv_w1, r_rv_w2, r_rv_w3;
	wire rv_q3 = r_rv_q[2];
	wire [1:0] rv_v3 = r_rv_v3;
	wire [6:0] rv_w3 = r_rv_w3;
	(* max_fanout = 16 *) reg [2:0] dsn;	/* d_s words written */
	reg [1:0] meta_wr;	/* 0: layer (12'hF44), 1: vp_idx (12'hF45), 2: done */
	wire [1:0] meta_wr1 = {meta_wr[1] ^ meta_wr[0], ~meta_wr[0]};
	reg [1:0] r_dsn_sel [0:7];
	reg r_pt_rd, r_copy_armed;
	reg [7:0] r_pt_idx;
	reg [6:0] r_pt_word, r_pt_w;
	reg [1:0] r_pt_v;
	reg r_fl_pw_we;
	reg [11:0] r_fl_pw_addr;
	reg [31:0] r_fl_pw_data;
	wire [6:0] cw_p4;
	wire rd_now   = r_st_copy && r_copy_armed && !rd_done && !c_pt_busy;
	wire rd_now_b = r_st_copy_ds[0] && r_copy_armed_b && !rd_done && !c_pt_busy;
	wire rd_now_c = r_st_copy_ds[1] && r_copy_armed_b && !rd_done && !c_pt_busy;
	assign pt_rd = r_pt_rd;
	assign pt_idx = r_pt_idx;
	assign pt_word = r_pt_word;
	wire [7:0] fc_carry_unused;
	am_add #(.W(7)) u_pt_word (.a(cw), .b(7'd4), .ci(1'b0), .s(cw_p4), .co(fc_carry_unused[0]));
	assign pt_busy = r_st_copy || (|r_rv_q) || r_pt_rd;
	wire map_we    = r_st_copy_map[3] && rd_done && !r_pt_rd && !(|r_rv_q) && !map_done;
	wire map_we_ad = r_st_copy_map[0] && rd_done && !r_pt_rd && !(|r_rv_q) && !map_done;
	wire map_we_lo = r_st_copy_map[1] && rd_done && !r_pt_rd && !(|r_rv_q) && !map_done;
	wire map_we_hi = r_st_copy_map[2] && rd_done && !r_pt_rd && !(|r_rv_q) && !map_done;
	wire ds_we     = r_st_copy_ds[3]  && map_done && ms4 && dsn != 3'd4;
	wire ds_we_ad  = r_st_copy_ds[0]  && map_done && ms4 && dsn != 3'd4;
	wire ds_we_lo  = r_st_copy_ds[1]  && map_done && ms4 && dsn != 3'd4;
	wire ds_we_hi  = r_st_copy_ds[2]  && map_done && ms4 && dsn != 3'd4;
	wire meta_we   = r_st_copy_ds[3]  && map_done && (!ms4 || dsn == 3'd4) && (meta_wr != 2'd2);
	wire meta_we_ad= r_st_copy_ds[0]  && map_done && (!ms4 || dsn == 3'd4) && (meta_wr != 2'd2);
	wire meta_we_lo= r_st_copy_ds[1]  && map_done && (!ms4 || dsn == 3'd4) && (meta_wr != 2'd2);
	wire meta_we_hi= r_st_copy_ds[2]  && map_done && (!ms4 || dsn == 3'd4) && (meta_wr != 2'd2);
	wire pw_we_nxt = rv_q3 || map_we || ds_we || meta_we;
	wire [11:0] pw_addr_nxt = map_we_ad ? 12'hFFF : ds_we_ad ? {10'h3FE, dsn[1:0]} :
		meta_we_ad ? (meta_wr[0] ? 12'hF45 : 12'hF44) :
		(rv_w3[6] ? {4'hF, 4'd0, rv_v3, rv_w3[1:0]} : {1'b0, 3'd0, rv_v3, rv_w3[5:0]});
	/* With sample shading r3 is the sample's own depth: no offset. */
	wire [31:0] dsv_mux = {32{!ss_en}} & {
		dsv[{r_dsn_sel[7], 5'd28} +: 4], dsv[{r_dsn_sel[6], 5'd24} +: 4],
		dsv[{r_dsn_sel[5], 5'd20} +: 4], dsv[{r_dsn_sel[4], 5'd16} +: 4],
		dsv[{r_dsn_sel[3], 5'd12} +: 4], dsv[{r_dsn_sel[2], 5'd8}  +: 4],
		dsv[{r_dsn_sel[1], 5'd4}  +: 4], dsv[{r_dsn_sel[0], 5'd0}  +: 4]
	};
	wire [15:0] meta_data_lo = meta_wr[0] ? r_vp_idx32[15:0]  : r_layer32[15:0];
	wire [15:0] meta_data_hi = meta_wr[0] ? r_vp_idx32[31:16] : r_layer32[31:16];
	wire [15:0] pw_data_nxt_lo = map_we_lo ? 16'd0 : ds_we_lo ? dsv_mux[15:0]  : meta_we_lo ? meta_data_lo : pt_rdata[15:0];
	wire [15:0] pw_data_nxt_hi = map_we_hi ? 16'd0 : ds_we_hi ? dsv_mux[31:16] : meta_we_hi ? meta_data_hi : pt_rdata[31:16];
	assign fl_pw_we = r_fl_pw_we;
	assign fl_pw_addr = r_fl_pw_addr;
	assign fl_pw_data = r_fl_pw_data;
	wire copy_end = map_done && (!ms4 || dsn == 3'd4) && (meta_wr == 2'd2) && !r_fl_pw_we;

	/* The register writes: lane wl of the quad, register wr (pipelined 1 cycle for 0-LUT outputs) */
	(* max_fanout = 16 *) reg [1:0] wl;
	(* max_fanout = 16 *) reg [3:0] wr;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [63:0] r_wl_s;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [63:0] r_wl_s_cb;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [127:0] r_wr_s;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [31:0] r_needc_s;

	reg r_nreg_m1_cent;
	wire [3:0] nreg = cent ? 4'd10 : 4'd7;
	wire [3:0] nreg_m1 = r_nreg_m1_cent ? 4'd9 : 4'd6;
	reg [2:0] n_m1;
	/* the counters + 1 (flat Boolean incrementers <= 4 cmos3) */
	wire [3:0] n1 = {
		n[3] ^ (&n[2:0]),
		n[2] ^ (&n[1:0]),
		n[1] ^ n[0],
		~n[0]
	};
	wire [3:0] wr1 = {
		wr[3] ^ (&wr[2:0]),
		wr[2] ^ (&wr[1:0]),
		wr[1] ^ wr[0],
		~wr[0]
	};
	wire [3:0] qi1 = {
		&qi[2:0],
		qi[2] ^ (&qi[1:0]),
		qi[1] ^ qi[0],
		~qi[0]
	};
	wire [6:0] cw1;
	wire [1:0] cv1 = {cv[1] ^ cv[0], ~cv[0]};
	wire [1:0] wl1 = {wl[1] ^ wl[0], ~wl[0]};
	wire [2:0] dsn1 = {dsn[2] ^ (&dsn[1:0]), dsn[1] ^ dsn[0], ~dsn[0]};
	assign fc_carry_unused[3:1] = 3'd0;
	assign fc_carry_unused[7:5] = 3'd0;
	am_add #(.W(7)) u_cw1 (.a(cw), .b(7'd0), .ci(1'b1), .s(cw1), .co(fc_carry_unused[4]));

	/* Sliced fl_data mux (ASIC: 32 x 1-bit slices -> fanout <= 14; FPGA: 16 x 2-bit slices) */
	wire [31:0] fl_data_comb;
	generate
	for (gi_t = 0; gi_t < 32; gi_t = gi_t + 1) begin : g_fld_slice
		wire [1:0] wl_s    = r_wl_s[2 * gi_t +: 2];
		wire [1:0] wl_s_cb = r_wl_s_cb[2 * gi_t +: 2];
		wire [3:0] wr_s = r_wr_s[4 * gi_t +: 4];
		wire nc_s       = r_needc_s[gi_t];
		wire b0_s = ob0[{wl_s, gi_t[4:0]}];
		wire b1_s = ob1[{wl_s, gi_t[4:0]}];
		wire b2_s = ob2[{wl_s, gi_t[4:0]}];
		wire c0_s = nc_s ? cb0[{wl_s_cb, gi_t[4:0]}] : b0_s;
		wire c1_s = nc_s ? cb1[{wl_s_cb, gi_t[4:0]}] : b1_s;
		wire c2_s = nc_s ? cb2[{wl_s_cb, gi_t[4:0]}] : b2_s;
		wire zc_s = r_zcl[wl_s_cb][gi_t];
		wire xc_s = r_xc[wl_s[0]][gi_t];
		wire yc_s = r_yc[wl_s[1]][gi_t];
		wire s4_s = (gi_t < 4) ? s4q[{wl_s, gi_t[1:0]}] : 1'b0;

		wire m_03 = wr_s[1] ? (wr_s[0] ? zc_s : b2_s) : (wr_s[0] ? b1_s : b0_s);
		wire m_47 = wr_s[1] ? (wr_s[0] ? c0_s : s4_s) : (wr_s[0] ? yc_s : xc_s);
		wire m_89 = wr_s[0] ? c2_s : c1_s;
		assign fl_data_comb[gi_t] = wr_s[3] ? m_89 : (wr_s[2] ? m_47 : m_03);
	end
	endgenerate

	reg [5:0] r_fl_reg;
	reg [4:0] r_fl_lane;
	(* extract_reset = "no" *) reg [31:0] r_fl_data;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_fl_we     <= 1'b0;
			r_fl_we_int <= 1'b0;
			r_fl_we_int_v <= 8'd0;
			r_fl_reg    <= 6'd0;
		end else if (r_sa_int[7]) begin
			r_fl_we     <= 1'b0;
			r_fl_we_int <= 1'b0;
			r_fl_we_int_v <= 8'd0;
		end else begin
			r_fl_we     <= r_st_wr;
			r_fl_we_int <= r_st_wr;
			r_fl_we_int_v <= {8{r_st_wr}};
			r_fl_reg    <= {2'd0, wr};
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_fl_lane <= 5'd0;
		else
			r_fl_lane <= {qi, wl};
	end

	always @(posedge clk) begin
		r_fl_data <= fl_data_comb;
	end

	assign fl_we = r_fl_we;
	assign fl_reg = r_fl_reg;
	assign fl_lane = r_fl_lane;
	assign fl_data = r_fl_data;

	reg r_fl_go, go_seq_done;
	reg [15:0] r_sq_seq;
	reg r_front;
	reg [31:0] r_qbc;
	assign fl_req = r_st_alloc && !r_sa_out[0];
	assign fl_go = r_fl_go && !r_sa_out[1];
	assign sq_req = r_fl_go && !r_sa_out[2];
	reg [31:0] qmask;
	always @(*)
		for (k = 0; k < 8; k = k + 1)
			qmask[4 * k +: 4] = {4{k < n}};
	assign fl_mask = qmask;
	assign fl_info = {3'd0, r_prim_id[31:0], r_layer32[11:0], r_front, r_sq_seq[15:0], r_qbc[31:0]};
	assign busy_v = (~r_st_col_out_v) | r_n_nz_out_v;
	assign busy = !r_st_col || n != 4'd0;

	wire fl_gnt_ctrl = fl_gnt;
	wire fl_gnt_fsm  = fl_gnt;
	/* Next-cycle replicas for qi, wl, wr, needc, dsn */
	wire [3:0] nreg_m1_b = r_nreg_m1_cent_b ? 4'd9 : 4'd6;
	wire [3:0] nreg_m1_c = r_nreg_m1_cent_c ? 4'd9 : 4'd6;
	wire [2:0] qi_nxt = (r_st_alloc && fl_gnt_ctrl) ? 3'd0 :
		((r_st_wr && (wr == nreg_m1) && wl == 2'd3 && (qi != n_m1)) ? qi1[2:0] : qi);
	wire [1:0] wl_nxt   = (r_st_wr_wl   && (wr       == nreg_m1))   ? wl1 : wl;
	wire [1:0] wl_nxt_b = (r_st_wr_wl_b && (r_wr_rep_b == nreg_m1_b)) ? {r_wl_rep_b[1] ^ r_wl_rep_b[0], ~r_wl_rep_b[0]} : r_wl_rep_b;
	wire [1:0] wl_nxt_c = (r_st_wr_wl_c && (r_wr_rep_c == nreg_m1_c)) ? {r_wl_rep_c[1] ^ r_wl_rep_c[0], ~r_wl_rep_c[0]} : r_wl_rep_c;
	wire [1:0] wl_nxt_d = (r_st_wr_wl_d && (wr         == nreg_m1))   ? {r_wl_rep_d[1] ^ r_wl_rep_d[0], ~r_wl_rep_d[0]} : r_wl_rep_d;
	wire [1:0] wl_nxt_e = (r_st_wr_wl_e && (r_wr_rep_b == nreg_m1_b)) ? {r_wl_rep_e[1] ^ r_wl_rep_e[0], ~r_wl_rep_e[0]} : r_wl_rep_e;
	wire [1:0] wl_nxt_f = (r_st_wr_wl_f && (r_wr_rep_c == nreg_m1_c)) ? {r_wl_rep_f[1] ^ r_wl_rep_f[0], ~r_wl_rep_f[0]} : r_wl_rep_f;
	wire [3:0] wr1_b    = {r_wr_rep_b[3] ^ (&r_wr_rep_b[2:0]), r_wr_rep_b[2] ^ (&r_wr_rep_b[1:0]), r_wr_rep_b[1] ^ r_wr_rep_b[0], ~r_wr_rep_b[0]};
	wire [3:0] wr1_c    = {r_wr_rep_c[3] ^ (&r_wr_rep_c[2:0]), r_wr_rep_c[2] ^ (&r_wr_rep_c[1:0]), r_wr_rep_c[1] ^ r_wr_rep_c[0], ~r_wr_rep_c[0]};
	wire [3:0] wr_nxt   = r_st_wr_wr   ? ((wr         == nreg_m1)   ? 4'd0 : wr1)   : wr;
	wire [3:0] wr_nxt_b = r_st_wr_wr_b ? ((r_wr_rep_b == nreg_m1_b) ? 4'd0 : wr1_b) : r_wr_rep_b;
	wire [3:0] wr_nxt_c = r_st_wr_wr_c ? ((r_wr_rep_c == nreg_m1_c) ? 4'd0 : wr1_c) : r_wr_rep_c;
	wire [1:0] dsn_nxt_sel = (r_st_alloc && fl_gnt_ctrl) ? 2'd0 :
		(ds_we ? dsn1[1:0] : dsn[1:0]);

	reg [15:0] r_qx_q1, r_qy_q1, r_s4q_q1;
	reg [11:0] r_osel_q1;
	reg [3:0]  r_ccq_q1;
	reg        r_needc_q1;
	reg r_needc_fsm;
	wire [7:0] sel_q0_b   = {8{fl_gnt_ctrl}} & r_st_alloc_sq;
	wire [9:0] sel_qnxt_b = r_sel_qnxt_q;
	wire [2:0] qi1_qx_lo, qi1_qx_hi, qi1_qy_lo, qi1_qy_hi, qi1_s4_lo, qi1_s4_hi, qi1_os, qi1_cc, qi1_nc;
	assign qi1_qx_lo = {r_qi_rep[6][2]  ^ (&r_qi_rep[6][1:0]),  r_qi_rep[6][1]  ^ r_qi_rep[6][0],  ~r_qi_rep[6][0]};
	assign qi1_qx_hi = {r_qi_rep[7][2]  ^ (&r_qi_rep[7][1:0]),  r_qi_rep[7][1]  ^ r_qi_rep[7][0],  ~r_qi_rep[7][0]};
	assign qi1_qy_lo = {r_qi_rep[8][2]  ^ (&r_qi_rep[8][1:0]),  r_qi_rep[8][1]  ^ r_qi_rep[8][0],  ~r_qi_rep[8][0]};
	assign qi1_qy_hi = {r_qi_rep[9][2]  ^ (&r_qi_rep[9][1:0]),  r_qi_rep[9][1]  ^ r_qi_rep[9][0],  ~r_qi_rep[9][0]};
	assign qi1_s4_lo = {r_qi_rep[10][2] ^ (&r_qi_rep[10][1:0]), r_qi_rep[10][1] ^ r_qi_rep[10][0], ~r_qi_rep[10][0]};
	assign qi1_s4_hi = {r_qi_rep[11][2] ^ (&r_qi_rep[11][1:0]), r_qi_rep[11][1] ^ r_qi_rep[11][0], ~r_qi_rep[11][0]};
	assign qi1_os    = {r_qi_rep[12][2] ^ (&r_qi_rep[12][1:0]), r_qi_rep[12][1] ^ r_qi_rep[12][0], ~r_qi_rep[12][0]};
	assign qi1_cc    = {r_qi_rep[13][2] ^ (&r_qi_rep[13][1:0]), r_qi_rep[13][1] ^ r_qi_rep[13][0], ~r_qi_rep[13][0]};
	assign qi1_nc    = {r_qi_rep[14][2] ^ (&r_qi_rep[14][1:0]), r_qi_rep[14][1] ^ r_qi_rep[14][0], ~r_qi_rep[14][0]};
	always @(posedge clk) begin
		r_needc_s[15:0]  <= {16{needc}};
		r_needc_s[31:16] <= {16{needc_b}};
		r_qx_q1    <= {qbx_arr[qi1_qx_hi][15:8], qbx_arr[qi1_qx_lo][7:0]};
		r_qy_q1    <= {qby_arr[qi1_qy_hi][15:8], qby_arr[qi1_qy_lo][7:0]};
		r_s4q_q1   <= {qbs_arr[qi1_s4_hi][15:8], qbs_arr[qi1_s4_lo][7:0]};
		r_osel_q1  <= qosel_arr[qi1_os];
		r_ccq_q1   <= qcc[4 * qi1_cc +: 4];
		r_needc_q1 <= qneedc_arr[qi1_nc];
		r_needc_fsm <= sel_q0_b[6] ? qneedc_arr[0] : (sel_qnxt_b[9] ? r_needc_q1 : r_needc_fsm);
		r_qx[7:0]   <= eds_cap_q ? fq_xy_b[7:0]   : (sel_q0_b[0] ? qbx_arr[0][7:0]   : (sel_qnxt_b[0] ? r_qx_q1[7:0]   : r_qx[7:0]));
		r_qx[15:8]  <= eds_cap_q ? fq_xy_b[15:8]  : (sel_q0_b[1] ? qbx_arr[0][15:8]  : (sel_qnxt_b[1] ? r_qx_q1[15:8]  : r_qx[15:8]));
		r_qy[7:0]   <= eds_cap_q ? fq_xy_b[23:16] : (sel_q0_b[2] ? qby_arr[0][7:0]   : (sel_qnxt_b[2] ? r_qy_q1[7:0]   : r_qy[7:0]));
		r_qy[15:8]  <= eds_cap_q ? fq_xy_b[31:24] : (sel_q0_b[3] ? qby_arr[0][15:8]  : (sel_qnxt_b[3] ? r_qy_q1[15:8]  : r_qy[15:8]));
		r_s4q[7:0]  <= sel_q0_b[4] ? qbs_arr[0][7:0]   : (sel_qnxt_b[4] ? r_s4q_q1[7:0]  : r_s4q[7:0]);
		r_s4q[15:8] <= sel_q0_b[5] ? qbs_arr[0][15:8]  : (sel_qnxt_b[5] ? r_s4q_q1[15:8] : r_s4q[15:8]);
		r_osel[5:0]  <= eds_cap_q ? 6'd0 : (sel_q0_b[6] ? qosel_arr[0][5:0]  : (sel_qnxt_b[6] ? r_osel_q1[5:0]  : r_osel[5:0]));
		r_osel[11:6] <= eds_cap_q ? 6'd0 : (sel_q0_b[7] ? qosel_arr[0][11:6] : (sel_qnxt_b[7] ? r_osel_q1[11:6] : r_osel[11:6]));
		r_ccq       <= sel_q0_b[7] ? qcc[3:0]            : (sel_qnxt_b[8] ? r_ccq_q1        : r_ccq);
		for (k = 0; k < 8; k = k + 1)
			r_dsn_sel[k] <= dsn_nxt_sel;
		for (k = 0; k < 15; k = k + 1)
			r_qi_rep[k] <= qi_nxt;
		for (k = 0; k < 11; k = k + 1) begin
			r_wl_s[2 * k +: 2]    <= wl_nxt;
			r_wl_s_cb[2 * k +: 2] <= wl_nxt_d;
			r_wr_s[4 * k +: 4]    <= wr_nxt;
		end
		for (k = 11; k < 22; k = k + 1) begin
			r_wl_s[2 * k +: 2]    <= wl_nxt_b;
			r_wl_s_cb[2 * k +: 2] <= wl_nxt_e;
			r_wr_s[4 * k +: 4]    <= wr_nxt_b;
		end
		for (k = 22; k < 32; k = k + 1) begin
			r_wl_s[2 * k +: 2]    <= wl_nxt_c;
			r_wl_s_cb[2 * k +: 2] <= wl_nxt_f;
			r_wr_s[4 * k +: 4]    <= wr_nxt_c;
		end
	end

	generate
	for (gi_t = 0; gi_t < 8; gi_t = gi_t + 1) begin : g_cbdsv_slice
		always @(posedge clk) begin
			if (r_cb0_we[gi_t])
				cb0[16 * gi_t +: 16] <= ob0[16 * gi_t +: 16];
			if (r_cb1_we[gi_t])
				cb1[16 * gi_t +: 16] <= ob1[16 * gi_t +: 16];
			if (r_cb2_we[gi_t])
				cb2[16 * gi_t +: 16] <= ob2[16 * gi_t +: 16];
			if (r_dz_we[gi_t])
				dsv[16 * gi_t +: 16] <= ods[16 * gi_t +: 16];
		end
	end
	endgenerate

	wire [7:0] go_cap_en;
	genvar g_gce;
	generate
	for (g_gce = 0; g_gce < 8; g_gce = g_gce + 1) begin : g_go_cap
		assign go_cap_en[g_gce] = r_st_go_v[g_gce] && !r_go_seq_done_v[g_gce] && !r_fl_we_int_v[g_gce];
	end
	endgenerate

	/* ---- ASIC split sequential blocks (fanout <= 16 per FF/enable/mux) ---- */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st <= S_COL;
			r_pt_rd <= 1'b0; r_copy_armed <= 1'b0; r_copy_armed_b <= 1'b0;
			r_fl_go <= 1'b0; go_seq_done <= 1'b0;
			bgo <= 1'b0; dz_done <= 1'b0; rd_done <= 1'b0; map_done <= 1'b0; pos_phase <= 1'b0;
			eds_qx <= 16'd0; eds_qy <= 16'd0; eds_scov <= 16'd0; eds_ccov <= 4'd0; eds_osel_hold <= 12'd0;
		end else if (r_sa_int[8]) begin
			st <= S_COL;
			r_pt_rd <= 1'b0; r_copy_armed <= 1'b0; r_copy_armed_b <= 1'b0;
			r_fl_go <= 1'b0; go_seq_done <= 1'b0;
			bgo <= 1'b0; dz_done <= 1'b0; rd_done <= 1'b0; map_done <= 1'b0; pos_phase <= 1'b0;
		end else begin
			r_pt_rd <= 1'b0;
			bgo <= 1'b0;
			if (t_load_b[27]) dz_done <= 1'b0;
			case (st)
			S_COL:
				if (fq_take) begin
					if (fq_end_eff) begin
						if (n != 4'd0) st <= S_ALLOC;
					end else if (r_eds_act[3]) begin
						eds_qx        <= fq_xy_b[15:0];
						eds_qy        <= fq_xy_b[31:16];
						eds_scov      <= fq_scov_eff;
						eds_ccov      <= fq_ccov_eff;
						eds_osel_hold <= fq_osel_in;
						bgo <= 1'b1;
						if (ms4 && !dz_done)
							st <= S_EDS_DZ;
						else
							st <= S_EDS_BARY;
					end else if (n == 4'd7) begin
						st <= S_ALLOC;
					end
				end
			S_EDS_DZ:
				if (b_done) begin
					dz_done <= 1'b1;
					bgo <= 1'b1;
					st <= S_EDS_BARY;
				end
			S_EDS_BARY:
				if (b_done) begin
					st <= S_EDS_Z;
				end
			S_EDS_Z:
				if (eds_z_done) begin
					st <= S_EDS_REQ;
				end
			S_EDS_REQ:
				if (eds_req_ready) begin
					st <= S_EDS_WAIT;
				end
			S_EDS_WAIT:
				if (r_eds_reject[0]) begin
					st <= S_COL;
				end else if (r_eds_accept[5]) begin
					if (n == 4'd7)
						st <= S_ALLOC;
					else
						st <= S_COL;
				end
			S_ALLOC:
				if (fl_gnt_fsm) begin
					pos_phase <= 1'b1;
					rd_done <= 1'b0;
					map_done <= 1'b0;
					r_copy_armed <= 1'b0; r_copy_armed_b <= 1'b0;
					if (ms4 && !dz_done) begin
						bgo <= 1'b1; st <= S_DZ;
					end else begin
						st <= S_COPY;
					end
				end
			S_DZ:
				if (b_done) begin
					dz_done <= 1'b1;
					r_copy_armed <= 1'b0; r_copy_armed_b <= 1'b0;
					st <= S_COPY;
				end
			S_COPY: begin
				r_copy_armed <= 1'b1; r_copy_armed_b <= 1'b1;
				if (rd_now) begin
					r_pt_rd <= 1'b1;
					if (pos_phase ? (cw == 7'd3 && cv == 2'd2) : (cw == vc_m1 && cv == 2'd2)) begin
						if (pos_phase) begin
							pos_phase <= 1'b0;
							if (vc == 7'd0) rd_done <= 1'b1;
						end else
							rd_done <= 1'b1;
					end
				end
				if (map_we) map_done <= 1'b1;
				if (copy_end) begin
					bgo <= 1'b1;
					st <= (!ss_en && cent && ms4 && r_needc_fsm) ? S_BARYC : S_BARY;
				end
			end
			S_BARYC:
				if (b_done) begin
					bgo <= 1'b1; st <= S_BARY;
				end
			S_BARY:
				if (b_done) st <= S_WR;
			S_WR:
				if ((wr == nreg_m1) && (wl == 2'd3)) begin
					if (qi == n_m1) begin
						go_seq_done <= 1'b0; r_fl_go <= 1'b0; st <= S_GO;
					end else begin
						r_copy_armed <= 1'b0; r_copy_armed_b <= 1'b0; st <= S_COPY;
					end
				end
			default:
				if (go_seq_done) begin
					r_fl_go <= 1'b0; go_seq_done <= 1'b0; st <= S_COL;
				end else if (go_cap_en[7]) begin
					r_fl_go <= 1'b1; go_seq_done <= 1'b1;
				end
			endcase
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_rv_q <= 3'd0;
			r_rv_v1 <= 2'd0; r_rv_v2 <= 2'd0; r_rv_v3 <= 2'd0;
			r_rv_w1 <= 7'd0; r_rv_w2 <= 7'd0; r_rv_w3 <= 7'd0;
			r_fl_pw_we <= 1'b0; r_fl_pw_addr <= 12'd0; r_fl_pw_data <= 32'd0;
			r_nreg_m1_cent <= 1'b0; r_nreg_m1_cent_b <= 1'b0; r_nreg_m1_cent_c <= 1'b0;
		end else if (r_sa_int[9]) begin
			r_rv_q <= 3'd0;
			r_fl_pw_we <= 1'b0;
		end else begin
			r_rv_q  <= {r_rv_q[1:0], r_pt_rd};
			r_rv_v1 <= r_pt_v; r_rv_v2 <= r_rv_v1; r_rv_v3 <= r_rv_v2;
			r_rv_w1 <= r_pt_w; r_rv_w2 <= r_rv_w1; r_rv_w3 <= r_rv_w2;
			r_fl_pw_we <= pw_we_nxt;
			r_fl_pw_addr <= pw_addr_nxt;
			r_fl_pw_data <= {pw_data_nxt_hi, pw_data_nxt_lo};
			r_nreg_m1_cent <= cent; r_nreg_m1_cent_b <= cent; r_nreg_m1_cent_c <= cent;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			cv <= 2'd0; r_cv_a <= 2'd0; r_cv_b <= 2'd0; r_pt_idx <= 8'd0;
		end else if (r_sa_int[9] || (r_st_alloc_b && fl_gnt_fsm)) begin
			cv <= 2'd0; r_cv_a <= 2'd0; r_cv_b <= 2'd0;
		end else if (rd_now_b) begin
			r_pt_idx <= {ent[{r_cv_b, 3'd4} +: 4], ent[{r_cv_a, 3'd0} +: 4]};
			if (pos_phase ? (cw == 7'd3) : (cw == vc_m1)) begin
				if (cv == 2'd2) begin
					cv <= 2'd0; r_cv_a <= 2'd0; r_cv_b <= 2'd0;
				end else begin
					cv <= cv1; r_cv_a <= cv1; r_cv_b <= cv1;
				end
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			cw <= 7'd0; r_pt_w <= 7'd0;
		end else if (r_sa_int[9] || (r_st_alloc_c && fl_gnt_fsm)) begin
			cw <= 7'd0;
		end else if (rd_now_c) begin
			r_pt_w <= {pos_phase, cw[5:0]};
			cw <= (pos_phase ? (cw == 7'd3) : (cw == vc_m1)) ? 7'd0 : cw1;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_pt_word <= 7'd0; r_pt_v <= 2'd0;
		end else if (rd_now_b) begin
			r_pt_word <= pos_phase ? {5'd0, cw[1:0]} : cw_p4; r_pt_v <= cv;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			dsn <= 3'd0;
			meta_wr <= 2'd0;
		end else if (r_sa_int[9] || (r_st_alloc_b && fl_gnt_fsm)) begin
			dsn <= 3'd0;
			meta_wr <= 2'd0;
		end else begin
			if (r_st_copy && ds_we)
				dsn <= dsn1;
			if (r_st_copy && meta_we)
				meta_wr <= meta_wr1;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			n <= 4'd0; n_m1 <= 3'd0; qi <= 3'd0;
		end else if (r_sa_int[10]) begin
			n <= 4'd0; n_m1 <= 3'd0; qi <= 3'd0;
		end else begin
			if ((r_st_col_d && !r_n3_d && !r_eds_act[0] && fq_valid_v_eff[8] && !fq_end_v_eff[8]) || r_eds_accept[6]) begin
				n <= n1; n_m1 <= n[2:0];
			end else if (r_st_go_v[4] && r_go_seq_done_v[4]) begin
				n <= 4'd0;
			end
			if (r_st_alloc_b && fl_gnt_fsm) begin
				qi <= 3'd0;
			end else if (r_st_wr && (wr == nreg_m1) && (wl == 2'd3) && (qi != n_m1)) begin
				qi <= qi1[2:0];
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			qcc_lo <= 16'd0;
		end else if (r_sa_int[10] || (r_st_go_v[5] && r_go_seq_done_v[5])) begin
			qcc_lo <= 16'd0;
		end else if (r_eds_accept[7] && !n[2]) begin
			qcc_lo[{n[1:0], 2'b00} +: 4] <= eds_ccov;
		end else if (r_st_col_d && !r_n3_d && !r_eds_act[1] && fq_valid_v_eff[9] && !fq_end_v_eff[9] && !n[2]) begin
			qcc_lo[{n[1:0], 2'b00} +: 4] <= fq_ccov_eff;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			qcc_hi <= 16'd0;
		end else if (r_sa_int[10] || (r_st_go_v[6] && r_go_seq_done_v[6])) begin
			qcc_hi <= 16'd0;
		end else if (r_eds_accept[7] && n[2]) begin
			qcc_hi[{n[1:0], 2'b00} +: 4] <= eds_ccov;
		end else if (r_st_col_e && !r_n3_e && !r_eds_act[1] && fq_valid_v_eff[9] && !fq_end_v_eff[9] && n[2]) begin
			qcc_hi[{n[1:0], 2'b00} +: 4] <= fq_ccov_eff;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wl <= 2'd0; r_wl_rep_b <= 2'd0; r_wl_rep_c <= 2'd0;
			r_wl_rep_d <= 2'd0; r_wl_rep_e <= 2'd0; r_wl_rep_f <= 2'd0;
		end else if (r_sa_int[11] || (r_st_bary_wl && b_done)) begin
			wl <= 2'd0; r_wl_rep_b <= 2'd0; r_wl_rep_c <= 2'd0;
			r_wl_rep_d <= 2'd0; r_wl_rep_e <= 2'd0; r_wl_rep_f <= 2'd0;
		end else if (r_st_wr_wl_b && (wr == nreg_m1)) begin
			wl <= wl1; r_wl_rep_b <= wl1; r_wl_rep_c <= wl1;
			r_wl_rep_d <= wl1; r_wl_rep_e <= wl1; r_wl_rep_f <= wl1;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wr <= 4'd0; r_wr_rep_b <= 4'd0; r_wr_rep_c <= 4'd0;
		end else if (r_sa_int[11] || (r_st_bary_wr && b_done)) begin
			wr <= 4'd0; r_wr_rep_b <= 4'd0; r_wr_rep_c <= 4'd0;
		end else if (r_st_wr_wr_b) begin
			if (wr == nreg_m1) begin
				wr <= 4'd0; r_wr_rep_b <= 4'd0; r_wr_rep_c <= 4'd0;
			end else begin
				wr <= wr1; r_wr_rep_b <= wr1; r_wr_rep_c <= wr1;
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_sq_seq <= 16'd0;
		else begin
			if (go_cap_en[0]) r_sq_seq[7:0]   <= sq_seq[7:0];
			if (go_cap_en[1]) r_sq_seq[15:8]  <= sq_seq[15:8];
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_qbc[15:0] <= 16'd0;
		else begin
			if (go_cap_en[2]) r_qbc[7:0]      <= qbc[7:0];
			if (go_cap_en[3]) r_qbc[15:8]     <= qbc[15:8];
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_qbc[31:16] <= 16'd0;
		else begin
			if (go_cap_en[4]) r_qbc[23:16]    <= qbc[23:16];
			if (go_cap_en[5]) r_qbc[31:24]    <= qbc[31:24];
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_front <= 1'b0;
		else if (go_cap_en[6]) r_front <= front;
	end

	reg r_n_nz_a, r_n_nz_b, r_n_nz_c, r_n_nz_d, r_n_nz_e;
	reg r_n7_a, r_n7_b, r_n7_c, r_n7_d, r_n7_e;
	reg [4:0] r_st_go_qslot, r_go_done_qslot;
	wire fq_take_a = r_st_col_a && !r_n3_a && !r_sa_out[4] && fq_valid_v_eff[5];
	wire fq_take_b = r_st_col_b && !r_n3_b && !r_sa_out[4] && fq_valid_v_eff[5];
	wire fq_take_c = r_st_col_c && !r_n3_c && !r_sa_out[4] && fq_valid_v_eff[5];
	wire fq_take_d = r_st_col_d && !r_n3_d && !r_sa_out[4] && fq_valid_v_eff[6];
	wire fq_take_e = r_st_col_e && !r_n3_e && !r_sa_out[4] && fq_valid_v_eff[6];
	(* keep = "true" *) wire fq_take_st0_a = r_st_col_b && !r_n3_b && !r_sa_out[4] && fq_valid_v_eff[7];
	(* keep = "true" *) wire fq_take_st0_b = r_st_col_a && !r_n3_a && !r_sa_out[4] && fq_valid_v_eff[15];
	(* keep = "true" *) wire fq_take_st1_a = r_st_col_c && !r_n3_c && !r_sa_out[4] && fq_valid_v_eff[8];
	(* keep = "true" *) wire fq_take_st1_b = r_st_col_f && !r_n3_f && !r_sa_out[4] && fq_valid_v_eff[15];
	(* keep = "true" *) wire fq_take_fsm   = r_st_col_a && !r_n3_a && !r_sa_out[4] && fq_valid_v_eff[7];
	wire go_rst_qslot_a = r_st_go_qslot[0] && r_go_done_qslot[0];
	wire go_rst_qslot_b = r_st_go_qslot[1] && r_go_done_qslot[1];
	wire go_rst_qslot_c = r_st_go_qslot[2] && r_go_done_qslot[2];
	wire go_rst_qslot_d = r_st_go_qslot[3] && r_go_done_qslot[3];
	wire go_rst_qslot_e = r_st_go_qslot[4] && r_go_done_qslot[4];

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_qslot_x <= 8'h01;
		else if (r_sa_int[12] || go_rst_qslot_a)
			r_qslot_x <= 8'h01;
		else if (r_eds_accept[8])
			r_qslot_x <= r_n7_a ? 8'd0 : {r_qslot_x[6:0], 1'b0};
		else if (fq_take_a) begin
			if (fq_end_v_eff[5] && r_n_nz_a)              r_qslot_x <= 8'd0;
			else if (!fq_end_v_eff[5] && !r_eds_act[2])   r_qslot_x <= r_n7_a ? 8'd0 : {r_qslot_x[6:0], 1'b0};
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_qslot_y <= 8'h01;
		else if (r_sa_int[12] || go_rst_qslot_d)
			r_qslot_y <= 8'h01;
		else if (r_eds_accept[8])
			r_qslot_y <= r_n7_d ? 8'd0 : {r_qslot_y[6:0], 1'b0};
		else if (fq_take_d) begin
			if (fq_end_v_eff[6] && r_n_nz_d)              r_qslot_y <= 8'd0;
			else if (!fq_end_v_eff[6] && !r_eds_act[2])   r_qslot_y <= r_n7_d ? 8'd0 : {r_qslot_y[6:0], 1'b0};
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_qslot_s0 <= 8'h01;
		else if (r_sa_int[12] || go_rst_qslot_b)
			r_qslot_s0 <= 8'h01;
		else if (r_eds_accept[9])
			r_qslot_s0 <= r_n7_b ? 8'd0 : {r_qslot_s0[6:0], 1'b0};
		else if (fq_take_b) begin
			if (fq_end_v_eff[5] && r_n_nz_b)              r_qslot_s0 <= 8'd0;
			else if (!fq_end_v_eff[5] && !r_eds_act[2])   r_qslot_s0 <= r_n7_b ? 8'd0 : {r_qslot_s0[6:0], 1'b0};
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_qslot_s1 <= 8'h01;
		else if (r_sa_int[13] || go_rst_qslot_e)
			r_qslot_s1 <= 8'h01;
		else if (r_eds_accept[9])
			r_qslot_s1 <= r_n7_e ? 8'd0 : {r_qslot_s1[6:0], 1'b0};
		else if (fq_take_e) begin
			if (fq_end_v_eff[6] && r_n_nz_e)              r_qslot_s1 <= 8'd0;
			else if (!fq_end_v_eff[6] && !r_eds_act[2])   r_qslot_s1 <= r_n7_e ? 8'd0 : {r_qslot_s1[6:0], 1'b0};
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_qslot_os <= 8'h01;
		else if (r_sa_int[13] || go_rst_qslot_c)
			r_qslot_os <= 8'h01;
		else if (r_eds_accept[9])
			r_qslot_os <= r_n7_c ? 8'd0 : {r_qslot_os[6:0], 1'b0};
		else if (fq_take_c) begin
			if (fq_end_v_eff[16] && r_n_nz_c)             r_qslot_os <= 8'd0;
			else if (!fq_end_v_eff[16] && !r_eds_act[2])  r_qslot_os <= r_n7_c ? 8'd0 : {r_qslot_os[6:0], 1'b0};
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_col <= 1'b1; r_st_col_a <= 1'b1;
			r_n3_a <= 1'b0; r_n_nz_a <= 1'b0; r_n7_a <= 1'b0;
		end else if (r_sa_int[13] || (r_st_go_v[6] && r_go_seq_done_v[6])) begin
			r_n3_a <= 1'b0; r_n_nz_a <= 1'b0; r_n7_a <= 1'b0;
			r_st_col <= 1'b1; r_st_col_a <= 1'b1;
		end else if (r_eds_reject[1]) begin
			r_st_col <= 1'b1; r_st_col_a <= 1'b1;
		end else if (r_eds_accept[10]) begin
			r_n3_a <= n1[3];
			r_n_nz_a <= 1'b1;
			r_n7_a <= (n1 == 4'd7);
			if (!r_n7_b) begin
				r_st_col <= 1'b1; r_st_col_a <= 1'b1;
			end
		end else if (fq_take_st0_a) begin
			if (fq_end_v_eff[7] && r_n_nz_b) begin
				r_st_col <= 1'b0; r_st_col_a <= 1'b0;
			end else if (!fq_end_v_eff[7] && r_eds_act[3]) begin
				r_st_col <= 1'b0; r_st_col_a <= 1'b0;
			end else if (!fq_end_v_eff[7]) begin
				r_n3_a <= n1[3];
				r_n_nz_a <= 1'b1;
				r_n7_a <= (n1 == 4'd7);
				if (r_n7_b) begin
					r_st_col <= 1'b0; r_st_col_a <= 1'b0;
				end
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_col_b <= 1'b1; r_st_col_c <= 1'b1;
			r_n3_b <= 1'b0; r_n3_c <= 1'b0;
			r_n_nz_b <= 1'b0; r_n_nz_c <= 1'b0;
			r_n7_b <= 1'b0; r_n7_c <= 1'b0;
		end else if (r_sa_int[14] || (r_st_go_v[6] && r_go_seq_done_v[6])) begin
			r_n3_b <= 1'b0; r_n3_c <= 1'b0;
			r_n_nz_b <= 1'b0; r_n_nz_c <= 1'b0;
			r_n7_b <= 1'b0; r_n7_c <= 1'b0;
			r_st_col_b <= 1'b1; r_st_col_c <= 1'b1;
		end else if (r_eds_reject[2]) begin
			r_st_col_b <= 1'b1; r_st_col_c <= 1'b1;
		end else if (r_eds_accept[10]) begin
			r_n3_b <= n1[3]; r_n3_c <= n1[3];
			r_n_nz_b <= 1'b1; r_n_nz_c <= 1'b1;
			r_n7_b <= (n1 == 4'd7); r_n7_c <= (n1 == 4'd7);
			if (!r_n7_a) begin
				r_st_col_b <= 1'b1; r_st_col_c <= 1'b1;
			end
		end else if (fq_take_st0_b) begin
			if (fq_end_v_eff[15] && r_n_nz_a) begin
				r_st_col_b <= 1'b0; r_st_col_c <= 1'b0;
			end else if (!fq_end_v_eff[15] && r_eds_act[3]) begin
				r_st_col_b <= 1'b0; r_st_col_c <= 1'b0;
			end else if (!fq_end_v_eff[15]) begin
				r_n3_b <= n1[3]; r_n3_c <= n1[3];
				r_n_nz_b <= 1'b1; r_n_nz_c <= 1'b1;
				r_n7_b <= (n1 == 4'd7); r_n7_c <= (n1 == 4'd7);
				if (r_n7_a) begin
					r_st_col_b <= 1'b0; r_st_col_c <= 1'b0;
				end
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_col_d <= 1'b1; r_st_col_e <= 1'b1; r_st_col_f <= 1'b1;
			r_n3_d <= 1'b0; r_n3_e <= 1'b0; r_n3_f <= 1'b0;
			r_n_nz_d <= 1'b0; r_n_nz_e <= 1'b0;
			r_n7_d <= 1'b0; r_n7_e <= 1'b0;
		end else if (r_sa_int[14] || (r_st_go_v[7] && r_go_seq_done_v[7])) begin
			r_n3_d <= 1'b0; r_n3_e <= 1'b0; r_n3_f <= 1'b0;
			r_n_nz_d <= 1'b0; r_n_nz_e <= 1'b0;
			r_n7_d <= 1'b0; r_n7_e <= 1'b0;
			r_st_col_d <= 1'b1; r_st_col_e <= 1'b1; r_st_col_f <= 1'b1;
		end else if (r_eds_reject[3]) begin
			r_st_col_d <= 1'b1; r_st_col_e <= 1'b1; r_st_col_f <= 1'b1;
		end else if (r_eds_accept[11]) begin
			r_n3_d <= n1[3]; r_n3_e <= n1[3]; r_n3_f <= n1[3];
			r_n_nz_d <= 1'b1; r_n_nz_e <= 1'b1;
			r_n7_d <= (n1 == 4'd7); r_n7_e <= (n1 == 4'd7);
			if (!r_n7_c) begin
				r_st_col_d <= 1'b1; r_st_col_e <= 1'b1; r_st_col_f <= 1'b1;
			end
		end else if (fq_take_st1_a) begin
			if (fq_end_v_eff[8] && r_n_nz_c) begin
				r_st_col_d <= 1'b0; r_st_col_e <= 1'b0; r_st_col_f <= 1'b0;
			end else if (!fq_end_v_eff[8] && r_eds_act[3]) begin
				r_st_col_d <= 1'b0; r_st_col_e <= 1'b0; r_st_col_f <= 1'b0;
			end else if (!fq_end_v_eff[8]) begin
				r_n3_d <= n1[3]; r_n3_e <= n1[3]; r_n3_f <= n1[3];
				r_n_nz_d <= 1'b1; r_n_nz_e <= 1'b1;
				r_n7_d <= (n1 == 4'd7); r_n7_e <= (n1 == 4'd7);
				if (r_n7_c) begin
					r_st_col_d <= 1'b0; r_st_col_e <= 1'b0; r_st_col_f <= 1'b0;
				end
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_col_out_v <= 7'h7F; r_n3_out_v <= 7'd0;
		end else if (r_sa_int[15] || (r_st_go_v[7] && r_go_seq_done_v[7])) begin
			r_st_col_out_v <= 7'h7F; r_n3_out_v <= 7'd0;
		end else if (r_eds_reject[4]) begin
			r_st_col_out_v <= 7'h7F;
		end else if (r_eds_accept[11]) begin
			r_n3_out_v <= {7{n1[3]}};
			if (!r_n7_c)
				r_st_col_out_v <= 7'h7F;
		end else if (fq_take_st1_b) begin
			if (fq_end_v_eff[15] && r_n_nz_c) begin
				r_st_col_out_v <= 7'd0;
			end else if (!fq_end_v_eff[15] && r_eds_act[3]) begin
				r_st_col_out_v <= 7'd0;
			end else if (!fq_end_v_eff[15]) begin
				r_n3_out_v <= {7{n1[3]}};
				if (r_n7_c)
					r_st_col_out_v <= 7'd0;
			end
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_n_nz_out_v <= 7'd0;
		end else if (r_sa_int[16] || (r_st_go_v[7] && r_go_seq_done_v[7])) begin
			r_n_nz_out_v <= 7'd0;
		end else if (r_eds_accept[11]) begin
			r_n_nz_out_v <= 7'h7F;
		end else if (fq_take_st1_b && !fq_end_v_eff[15] && !r_eds_act[3]) begin
			r_n_nz_out_v <= 7'h7F;
		end
	end

	/* Decoupled 1-cycle WE/clear pulses (FO <= 12 per r_sa_int leaf) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_qclr_lo <= 8'd0; r_qclr_hi <= 8'd0;
		end else begin
			r_qclr_lo[3:0] <= r_sa_int[17] ? 4'd0 : {4{r_st_go_v[0] && r_fl_we_int_v[0]}};
			r_qclr_lo[7:4] <= r_sa_int[17] ? 4'd0 : {4{r_st_go_v[1] && r_fl_we_int_v[1]}};
			r_qclr_hi[3:0] <= r_sa_int[18] ? 4'd0 : {4{r_st_go_v[2] && r_fl_we_int_v[2]}};
			r_qclr_hi[7:4] <= r_sa_int[18] ? 4'd0 : {4{r_st_go_v[3] && r_fl_we_int_v[3]}};
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_cb_s1 <= 2'd0; r_cb0_we <= 8'd0; r_cb1_we <= 8'd0; r_cb2_we <= 8'd0;
		end else begin
			r_cb_s1  <= r_sa_int[19] ? 2'd0 : {2{r_st_baryc && b_done}};
			r_cb0_we <= r_sa_int[19] ? 8'd0 : {8{r_cb_s1[0]}};
			r_cb1_we <= r_sa_int[20] ? 8'd0 : {{4{r_cb_s1[1]}}, {4{r_cb_s1[0]}}};
			r_cb2_we <= r_sa_int[20] ? 8'd0 : {8{r_cb_s1[1]}};
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_dz_we <= 8'd0; r_zcl_s1 <= 1'b0; r_zcl_we_lo <= 8'd0; r_zcl_we_hi <= 8'd0;
			r_sel_qnxt_q <= 10'd0;
		end else begin
			r_dz_we      <= r_sa_int[21] ? 8'd0  : {8{(r_st_dz || r_st_eds_dz) && b_done}};
			r_zcl_s1     <= r_sa_int[21] ? 1'b0  : (r_st_bary_z && b_done);
			r_zcl_we_lo  <= r_sa_int[22] ? 8'd0  : {8{r_zcl_s1}};
			r_zcl_we_hi  <= r_sa_int[22] ? 8'd0  : {8{r_zcl_s1}};
			r_sel_qnxt_q <= r_sa_int[28] ? 10'd0 : {10{r_st_wr && (wr1 == nreg_m1) && (wl == 2'd3) && (qi != n_m1)}};
		end
	end

	/* Split one-hot state flags across r_sa_int[23..27] (<= 14 FFs per leaf) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_eds_dz <= 1'b0; r_st_eds_bary <= 1'b0; r_st_eds_z <= 1'b0;
			r_st_eds_req <= 1'b0; r_st_eds_wait <= 1'b0;
		end else if (r_sa_int[23]) begin
			r_st_eds_dz <= 1'b0; r_st_eds_bary <= 1'b0; r_st_eds_z <= 1'b0;
			r_st_eds_req <= 1'b0; r_st_eds_wait <= 1'b0;
		end else begin
			case (st)
			S_COL:
				if (fq_take_fsm && !fq_end_v_eff[7] && r_eds_act[3]) begin
					if (ms4 && !dz_done) r_st_eds_dz   <= 1'b1;
					else                 r_st_eds_bary <= 1'b1;
				end
			S_EDS_DZ:   if (b_done)        begin r_st_eds_dz   <= 1'b0; r_st_eds_bary <= 1'b1; end
			S_EDS_BARY: if (b_done)        begin r_st_eds_bary <= 1'b0; r_st_eds_z    <= 1'b1; end
			S_EDS_Z:    if (eds_z_done)    begin r_st_eds_z    <= 1'b0; r_st_eds_req  <= 1'b1; end
			S_EDS_REQ:  if (eds_req_ready) begin r_st_eds_req  <= 1'b0; r_st_eds_wait <= 1'b1; end
			S_EDS_WAIT: if (r_eds_reject[5] || r_eds_accept[5]) r_st_eds_wait <= 1'b0;
			default: ;
			endcase
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_eds_z_fa <= 8'd0;
		end else if (r_sa_int[29]) begin
			r_st_eds_z_fa <= 8'd0;
		end else begin
			if ((st == S_EDS_BARY) && b_done)
				r_st_eds_z_fa <= 8'hFF;
			else if ((st == S_EDS_Z) && eds_z_done)
				r_st_eds_z_fa <= 8'd0;
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_eds_z_fb <= 8'd0;
		end else if (r_sa_int[30]) begin
			r_st_eds_z_fb <= 8'd0;
		end else begin
			if ((st == S_EDS_BARY) && b_done)
				r_st_eds_z_fb <= 8'hFF;
			else if ((st == S_EDS_Z) && eds_z_done)
				r_st_eds_z_fb <= 8'd0;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_alloc <= 1'b0; r_st_alloc_b <= 1'b0; r_st_alloc_c <= 1'b0;
			r_st_alloc_sq <= 8'd0; r_st_dz <= 1'b0;
		end else if (r_sa_int[24]) begin
			r_st_alloc <= 1'b0; r_st_alloc_b <= 1'b0; r_st_alloc_c <= 1'b0;
			r_st_alloc_sq <= 8'd0; r_st_dz <= 1'b0;
		end else begin
			case (st)
			S_COL:
				if (fq_take_fsm && ((fq_end_v_eff[7] && r_n_nz_a) || (!fq_end_v_eff[7] && !r_eds_act[3] && r_n7_a))) begin
					r_st_alloc <= 1'b1; r_st_alloc_b <= 1'b1; r_st_alloc_c <= 1'b1;
					r_st_alloc_sq <= 8'hFF;
				end
			S_EDS_WAIT:
				if (!r_eds_reject[5] && r_eds_accept[5] && r_n7_a) begin
					r_st_alloc <= 1'b1; r_st_alloc_b <= 1'b1; r_st_alloc_c <= 1'b1;
					r_st_alloc_sq <= 8'hFF;
				end
			S_ALLOC:
				if (fl_gnt_fsm) begin
					r_st_alloc <= 1'b0; r_st_alloc_b <= 1'b0; r_st_alloc_c <= 1'b0;
					r_st_alloc_sq <= 8'd0;
					if (ms4 && !dz_done) r_st_dz <= 1'b1;
				end
			S_DZ: if (b_done) r_st_dz <= 1'b0;
			default: ;
			endcase
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_copy <= 1'b0; r_st_copy_map <= 4'd0; r_st_copy_ds <= 4'd0;
			r_st_baryc <= 1'b0; r_st_baryc_osel <= 2'b00;
			r_st_bary <= 1'b0; r_st_bary_wl <= 1'b0; r_st_bary_wr <= 1'b0; r_st_bary_z <= 1'b0;
		end else if (r_sa_int[25]) begin
			r_st_copy <= 1'b0; r_st_copy_map <= 4'd0; r_st_copy_ds <= 4'd0;
			r_st_baryc <= 1'b0; r_st_baryc_osel <= 2'b00;
			r_st_bary <= 1'b0; r_st_bary_wl <= 1'b0; r_st_bary_wr <= 1'b0; r_st_bary_z <= 1'b0;
		end else begin
			case (st)
			S_ALLOC:
				if (fl_gnt_fsm && !(ms4 && !dz_done)) begin
					r_st_copy <= 1'b1; r_st_copy_map <= 4'hF; r_st_copy_ds <= 4'hF;
				end
			S_DZ:
				if (b_done) begin
					r_st_copy <= 1'b1; r_st_copy_map <= 4'hF; r_st_copy_ds <= 4'hF;
				end
			S_COPY:
				if (copy_end) begin
					r_st_copy <= 1'b0; r_st_copy_map <= 4'd0; r_st_copy_ds <= 4'd0;
					if (!ss_en && cent && ms4 && r_needc_fsm) begin
						r_st_baryc <= 1'b1; r_st_baryc_osel <= 2'b11;
					end else begin
						r_st_bary <= 1'b1; r_st_bary_wl <= 1'b1; r_st_bary_wr <= 1'b1; r_st_bary_z <= 1'b1;
					end
				end
			S_BARYC:
				if (b_done) begin
					r_st_baryc <= 1'b0; r_st_baryc_osel <= 2'b00;
					r_st_bary <= 1'b1; r_st_bary_wl <= 1'b1; r_st_bary_wr <= 1'b1; r_st_bary_z <= 1'b1;
				end
			S_BARY:
				if (b_done) begin
					r_st_bary <= 1'b0; r_st_bary_wl <= 1'b0; r_st_bary_wr <= 1'b0; r_st_bary_z <= 1'b0;
				end
			S_WR:
				if (wr == nreg_m1 && wl == 2'd3 && qi != n_m1) begin
					r_st_copy <= 1'b1; r_st_copy_map <= 4'hF; r_st_copy_ds <= 4'hF;
				end
			default: ;
			endcase
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_wr <= 1'b0;
			r_st_wr_wl <= 1'b0; r_st_wr_wr <= 1'b0;
			r_st_wr_wl_b <= 1'b0; r_st_wr_wl_c <= 1'b0; r_st_wr_wr_b <= 1'b0; r_st_wr_wr_c <= 1'b0;
			r_st_wr_wl_d <= 1'b0; r_st_wr_wl_e <= 1'b0; r_st_wr_wl_f <= 1'b0;
		end else if (r_sa_int[26]) begin
			r_st_wr <= 1'b0;
			r_st_wr_wl <= 1'b0; r_st_wr_wr <= 1'b0;
			r_st_wr_wl_b <= 1'b0; r_st_wr_wl_c <= 1'b0; r_st_wr_wr_b <= 1'b0; r_st_wr_wr_c <= 1'b0;
			r_st_wr_wl_d <= 1'b0; r_st_wr_wl_e <= 1'b0; r_st_wr_wl_f <= 1'b0;
		end else begin
			if ((st == S_BARY) && b_done) begin
				r_st_wr <= 1'b1; r_st_wr_wl <= 1'b1; r_st_wr_wr <= 1'b1;
				r_st_wr_wl_b <= 1'b1; r_st_wr_wl_c <= 1'b1; r_st_wr_wr_b <= 1'b1; r_st_wr_wr_c <= 1'b1;
				r_st_wr_wl_d <= 1'b1; r_st_wr_wl_e <= 1'b1; r_st_wr_wl_f <= 1'b1;
			end else if ((st == S_WR) && (wr == nreg_m1) && (wl == 2'd3)) begin
				r_st_wr <= 1'b0; r_st_wr_wl <= 1'b0; r_st_wr_wr <= 1'b0;
				r_st_wr_wl_b <= 1'b0; r_st_wr_wl_c <= 1'b0; r_st_wr_wr_b <= 1'b0; r_st_wr_wr_c <= 1'b0;
				r_st_wr_wl_d <= 1'b0; r_st_wr_wl_e <= 1'b0; r_st_wr_wl_f <= 1'b0;
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st_go_v <= 8'd0; r_st_go_qslot <= 5'd0;
		end else if (r_sa_int[27]) begin
			r_st_go_v <= 8'd0; r_st_go_qslot <= 5'd0;
		end else begin
			if ((st == S_WR) && (wr == nreg_m1) && (wl == 2'd3) && (qi == n_m1)) begin
				r_st_go_v <= 8'hFF; r_st_go_qslot <= 5'h1F;
			end else if ((st == S_GO) && go_seq_done) begin
				r_st_go_v <= 8'd0; r_st_go_qslot <= 5'd0;
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_go_seq_done_v <= 8'd0; r_go_done_qslot <= 5'd0;
		end else if (r_sa_int[31]) begin
			r_go_seq_done_v <= 8'd0; r_go_done_qslot <= 5'd0;
		end else begin
			if ((st == S_WR) && (wr == nreg_m1) && (wl == 2'd3) && (qi == n_m1)) begin
				r_go_seq_done_v <= 8'd0; r_go_done_qslot <= 5'd0;
			end else if (st == S_GO) begin
				if (go_seq_done) begin
					r_go_seq_done_v <= 8'd0; r_go_done_qslot <= 5'd0;
				end else if (go_cap_en[7]) begin
					r_go_seq_done_v <= 8'hFF; r_go_done_qslot <= 5'h1F;
				end
			end
		end
	end

	wire unused_ok = &{1'b0, rv_w3[6], t_tri[767:765], t_tri[762:760], t_tri[351:320],
		t_tri[287:0], b_busy, fc_carry_unused, xy_bo_unused, z_gt_one_unused, z_sub_d_unused,
		st_vc_m1_bo_unused, nreg[3:0], t_load, fq_valid, fq_end, r_layer32[31:12]};
endmodule

(* keep_hierarchy = "yes" *)
module atg_rx_frag #(
	parameter ENABLE_MSAA = `ATG_RX_DEFAULT_ENABLE_MSAA,
	parameter ENABLE_EARLY_DS = 1
) (
	input wire clk,
	input wire rst_n,
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire sess_abort,
	input wire t_load,
	input wire [767:0] t_tri,
	input wire [31:0] t_prim_id,
	input wire [31:0] t_layer,
	input wire [31:0] t_vp_idx,
	input wire fq_valid,
	output wire fq_ready,
	input wire [31:0] fq_xy,
	input wire [15:0] fq_scov,
	input wire [3:0] fq_ccov,
	input wire fq_end,
	output wire busy,
	output wire pt_rd,
	output wire [7:0] pt_idx,
	output wire [6:0] pt_word,
	input wire [31:0] pt_rdata,
	output wire pt_busy,
	input wire c_pt_busy,
	output wire fl_req,
	input wire fl_gnt,
	output wire fl_we,
	output wire [5:0] fl_reg,
	output wire [4:0] fl_lane,
	output wire [31:0] fl_data,
	output wire fl_pw_we,
	output wire [11:0] fl_pw_addr,
	output wire [31:0] fl_pw_data,
	output wire fl_go,
	output wire [31:0] fl_mask,
	output wire [95:0] fl_info,
	output wire eds_req_valid,
	input wire eds_req_ready,
	output wire [31:0] eds_req_xy,
	output wire [15:0] eds_req_smask,
	output wire [511:0] eds_req_sdepth,
	output wire eds_req_front,
	output wire [11:0] eds_req_layer,
	input wire eds_rsp_valid,
	input wire [15:0] eds_rsp_smask,
	output wire sq_req,
	input wire [15:0] sq_seq
);
	wire [6:0] unused_fqr_v, unused_bsy_v;
	atg_rx_frag_asic #(.ENABLE_MSAA(ENABLE_MSAA), .ENABLE_EARLY_DS(ENABLE_EARLY_DS)) u_frag (
		.clk(clk), .rst_n(rst_n),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata), .sess_abort(sess_abort),
		.t_load(t_load), .t_load_v({28{t_load}}),
		.fq_valid_v({16{fq_valid}}), .fq_end_v({20{fq_end}}),
		.fq_ready_v(unused_fqr_v), .busy_v(unused_bsy_v),
		.t_tri(t_tri), .t_prim_id(t_prim_id), .t_layer(t_layer), .t_vp_idx(t_vp_idx),
		.fq_valid(fq_valid), .fq_ready(fq_ready), .fq_xy(fq_xy), .fq_scov(fq_scov), .fq_ccov(fq_ccov),
		.fq_end(fq_end), .busy(busy),
		.pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word), .pt_rdata(pt_rdata),
		.pt_busy(pt_busy), .c_pt_busy(c_pt_busy),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane), .fl_data(fl_data),
		.fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr), .fl_pw_data(fl_pw_data),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.eds_req_valid(eds_req_valid), .eds_req_ready(eds_req_ready),
		.eds_req_xy(eds_req_xy), .eds_req_smask(eds_req_smask), .eds_req_sdepth(eds_req_sdepth),
		.eds_req_front(eds_req_front), .eds_req_layer(eds_req_layer),
		.eds_rsp_valid(eds_rsp_valid), .eds_rsp_smask(eds_rsp_smask),
		.sq_req(sq_req), .sq_seq(sq_seq)
	);
	wire unused_wrap = &{1'b0, unused_fqr_v, unused_bsy_v};
endmodule

`default_nettype wire
