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
	parameter ENABLE_MSAA = `ATG_RX_DEFAULT_ENABLE_MSAA
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (VARYING_COUNT, 0x05B) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	/* The set-up triangle (atg_rx_setup's sp_tri, taken with the scan) */
	input wire t_load,
	input wire [27:0] t_load_v,
	input wire [15:0] fq_valid_v,
	input wire [19:0] fq_end_v,
	output wire [6:0] fq_ready_v,
	output wire [6:0] busy_v,
	input wire [767:0] t_tri,
	input wire [14:0] t_prim_id,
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
	output wire [63:0] fl_info,
	/* Sequence numbers (atg_rx_order) */
	output wire sq_req,
	input wire [15:0] sq_seq
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	localparam [2:0] S_COL = 3'd0, S_ALLOC = 3'd1, S_COPY = 3'd2, S_DZ = 3'd3, S_BARYC = 3'd4,
		S_BARY = 3'd5, S_WR = 3'd6, S_GO = 3'd7;
	localparam [31:0] ONE = 32'h3F800000;

	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  frag_rst_n_l1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [63:0] frag_rst_n_l2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			frag_rst_n_l1 <= 4'd0;
		else
			frag_rst_n_l1 <= 4'hF;
	end
	genvar gr_fr;
	generate
		for (gr_fr = 0; gr_fr < 4; gr_fr = gr_fr + 1) begin : g_frag_rst_l2
			always @(posedge clk or negedge frag_rst_n_l1[gr_fr]) begin
				if (!frag_rst_n_l1[gr_fr])
					frag_rst_n_l2[16*gr_fr +: 16] <= 16'd0;
				else
					frag_rst_n_l2[16*gr_fr +: 16] <= 16'hFFFF;
			end
		end
	endgenerate
	(* max_fanout = 16 *) reg [2:0] st;
	(* max_fanout = 16 *) reg r_st_col, r_st_col_a, r_st_col_b, r_st_col_c, r_st_col_d, r_st_col_e, r_st_col_f;
	(* keep = "true", dont_touch = "true" *) reg [6:0] r_st_col_out_v, r_n3_out_v, r_n_nz_out_v;
	reg r_st_alloc, r_st_alloc_b, r_st_alloc_c, r_st_copy, r_st_dz, r_st_baryc, r_st_bary, r_st_bary_wl, r_st_bary_wr, r_st_bary_z, r_st_wr;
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

	always @(posedge clk or negedge frag_rst_n_l2[0])
		if (!frag_rst_n_l2[0])
			dclip <= 1'b0;
		else if (st_we && st_idx == GHCI_S_DEPTH_CLAMP)
			dclip <= st_wdata[1] && !st_wdata[0];
	always @(posedge clk or negedge frag_rst_n_l2[0])
		if (!frag_rst_n_l2[0]) begin
			vc <= 7'd0;
			vc_m1 <= 7'd0;
		end else if (st_we && st_idx == GHCI_S_VARYING_COUNT) begin
			vc <= vc_gt_64 ? 7'd64 : st_wdata[6:0];
			vc_m1 <= vc_gt_64 ? 7'd63 : st_vc_m1;
		end
	always @(posedge clk or negedge frag_rst_n_l2[1])
		if (!frag_rst_n_l2[1]) begin
			ms4 <= 1'b0;
			ms2 <= 1'b0;
			cent <= 1'b0;
			sample_sh <= 1'b0;
		end else if (st_we && st_idx == GHCI_S_MS_CTRL) begin
			ms4 <= (ENABLE_MSAA != 0) && ((st_wdata[3:0] == 4'd1) || (st_wdata[3:0] == 4'd2));
			ms2 <= (ENABLE_MSAA != 0) && (st_wdata[3:0] == 4'd1);
			cent <= (ENABLE_MSAA != 0) && st_wdata[4];
			sample_sh <= (ENABLE_MSAA != 0) && st_wdata[5];
		end

	/* The triangle: 12 plane words (z, 1/w, b0/w, b1/w × A, B, C), bbox origin, PT entries. */
	(* extract_reset = "no" *) reg [383:0] pl;
	(* extract_reset = "no" *) reg [15:0] bx0, by0;
	(* extract_reset = "no" *) reg [23:0] ent;
	reg [14:0] r_prim_id;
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
	always @(posedge clk or negedge frag_rst_n_l2[2])
		if (!frag_rst_n_l2[2]) r_prim_id <= 15'd0;
		else if (t_load_b[24]) r_prim_id <= t_prim_id;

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
	always @(posedge clk or negedge frag_rst_n_l2[1]) begin
		if (!frag_rst_n_l2[1])
			ss_s <= 2'd0;
		else if (!ss_en)
			ss_s <= 2'd0;
		else if (fq_valid && fq_end && fq_ready_int)
			ss_s <= 2'd0;
		else if (fq_valid && !fq_end && ((ss_cov == 4'd0) || fq_ready_int))
			ss_s <= (ss_s == ss_max) ? 2'd0 : {ss_s[1] ^ ss_s[0], ~ss_s[0]};
	end
	assign fq_ready_v = r_st_col_out_v & (~r_n3_out_v);
	assign fq_ready_int = r_st_col && !n[3];
	assign fq_ready = ss_en ? (!fq_valid ? fq_ready_int : fq_end ? fq_ready_int : ((ss_cov == 4'd0) ? (ss_s == ss_max) : (fq_ready_int && (ss_s == ss_max)))) : fq_ready_int;
	wire fq_take = fq_valid_v_eff[9] && fq_ready_int;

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
		(* keep = "true" *) wire q_we_x  = r_qslot_x[gi_t]  && fqv_xy && !fqe_xy;
		(* keep = "true" *) wire q_we_y  = r_qslot_y[gi_t]  && fqv_xy && !fqe_xy;
		(* keep = "true" *) wire q_we_s0 = r_qslot_s0[gi_t] && fqv_s0 && !fqe_s0;
		(* keep = "true" *) wire q_we_s1_a = r_qslot_s1[gi_t] && fqv_s1 && !fqe_s1;
		(* keep = "true" *) wire q_we_s1_b = r_qslot_s1[gi_t] && ((gi_t < 4) ? fq_valid_v_eff[13] : fq_valid_v_eff[14]) && !((gi_t < 4) ? fq_end_v_eff[13] : fq_end_v_eff[14]);
		wire q_clr_sync_lo = r_qclr_lo[gi_t];
		wire q_clr_sync_hi = r_qclr_hi[gi_t];

	always @(posedge clk or negedge frag_rst_n_l2[3 + gi_t]) begin
			if (!frag_rst_n_l2[3 + gi_t]) begin
				qbs_arr[gi_t][7:0]  <= 8'd0;
				qbs_arr[gi_t][15:8] <= 8'd0;
			end else begin
				if (q_clr_sync_lo)
					qbs_arr[gi_t][7:0] <= 8'd0;
				else if (q_we_s0)
					qbs_arr[gi_t][7:0] <= fq_scov_eff[7:0];
				if (q_clr_sync_hi)
					qbs_arr[gi_t][15:8] <= 8'd0;
				else if (q_we_s1_a)
					qbs_arr[gi_t][15:8] <= fq_scov_eff[15:8];
			end
		end
		always @(posedge clk or negedge frag_rst_n_l2[11]) begin
			if (!frag_rst_n_l2[11])
				qneedc_arr[gi_t] <= 1'b0;
			else if (q_clr_sync_hi)
				qneedc_arr[gi_t] <= 1'b0;
			else if (q_we_s1_b)
				qneedc_arr[gi_t] <= fq_needc_in;
		end
		always @(posedge clk) begin
			if (q_we_x)
				qbx_arr[gi_t] <= fq_xy_b[15:0];
			if (q_we_y)
				qby_arr[gi_t] <= fq_xy_b[31:16];
			if (r_qslot_os[gi_t] && fqv_os && !fqe_os)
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
	wire [11:0] bary_osel_in = {(is_baryc_hi || ss_en) ? osel[11:6] : 6'd0, (is_baryc_lo || ss_en) ? osel[5:0] : 6'd0};

	/* The lane arithmetic. */
	reg bgo;
	wire b_busy, b_done;
	wire [127:0] ob0, ob1, ob2, oz, ods;
	atg_rx_bary bary (.clk(clk), .rst_n(frag_rst_n_l2[12]), .i_start(bgo && !r_st_dz),
		.i_dz(bgo && r_st_dz), .i_ms2(ms2), .i_pl(pl), .i_qx(qx), .i_qy(qy), .i_bx0(bx0), .i_by0(by0),
		.i_osel(bary_osel_in), .busy(b_busy), .o_done(b_done), .o_b0(ob0),
		.o_b1(ob1), .o_b2(ob2), .o_z(oz), .o_ds(ods));
	(* extract_reset = "no" *) reg [127:0] cb0, cb1, cb2;	/* the centroid's barycentrics */
	(* extract_reset = "no" *) reg [127:0] dsv;		/* the triangle's d_s */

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
		atg_rx_fix2f_pipe #(.W(19), .F(0), .SIGNED(0)) u_x2 (.clk(clk), .rst_n(frag_rst_n_l2[13 + gi_t]), .i_v({1'b0, r_xl[gi_t], ss_x_frac}), .o_f(x2_p[gi_t]));
		atg_rx_fix2f_pipe #(.W(19), .F(0), .SIGNED(0)) u_y2 (.clk(clk), .rst_n(frag_rst_n_l2[17 + gi_t]), .i_v({1'b0, r_yl[gi_t], ss_y_frac}), .o_f(y2_p[gi_t]));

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
	wire pw_we_nxt = rv_q3 || map_we || ds_we;
	wire [11:0] pw_addr_nxt = map_we_ad ? 12'hFFF : ds_we_ad ? {10'h3FE, dsn[1:0]} :
		(rv_w3[6] ? {4'hF, 4'd0, rv_v3, rv_w3[1:0]} : {1'b0, 3'd0, rv_v3, rv_w3[5:0]});
	wire [31:0] dsv_mux = {
		dsv[{r_dsn_sel[7], 5'd28} +: 4], dsv[{r_dsn_sel[6], 5'd24} +: 4],
		dsv[{r_dsn_sel[5], 5'd20} +: 4], dsv[{r_dsn_sel[4], 5'd16} +: 4],
		dsv[{r_dsn_sel[3], 5'd12} +: 4], dsv[{r_dsn_sel[2], 5'd8}  +: 4],
		dsv[{r_dsn_sel[1], 5'd4}  +: 4], dsv[{r_dsn_sel[0], 5'd0}  +: 4]
	};
	wire [15:0] pw_data_nxt_lo = map_we_lo ? 16'd0 : ds_we_lo ? dsv_mux[15:0]  : pt_rdata[15:0];
	wire [15:0] pw_data_nxt_hi = map_we_hi ? 16'd0 : ds_we_hi ? dsv_mux[31:16] : pt_rdata[31:16];
	assign fl_pw_we = r_fl_pw_we;
	assign fl_pw_addr = r_fl_pw_addr;
	assign fl_pw_data = r_fl_pw_data;
	wire copy_end = map_done && (!ms4 || dsn == 3'd4) && !r_fl_pw_we;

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

	always @(posedge clk or negedge frag_rst_n_l2[21]) begin
		if (!frag_rst_n_l2[21]) begin
			r_fl_we     <= 1'b0;
			r_fl_we_int <= 1'b0;
			r_fl_we_int_v <= 8'd0;
			r_fl_reg    <= 6'd0;
		end else begin
			r_fl_we     <= r_st_wr;
			r_fl_we_int <= r_st_wr;
			r_fl_we_int_v <= {8{r_st_wr}};
			r_fl_reg    <= {2'd0, wr};
		end
	end
	always @(posedge clk or negedge frag_rst_n_l2[22]) begin
		if (!frag_rst_n_l2[22])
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
	assign fl_req = r_st_alloc;
	assign fl_go = r_fl_go;
	assign sq_req = r_fl_go;
	reg [31:0] qmask;
	always @(*)
		for (k = 0; k < 8; k = k + 1)
			qmask[4 * k +: 4] = {4{k < n}};
	assign fl_mask = qmask;
	assign fl_info = {r_prim_id, r_front, r_sq_seq, r_qbc};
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
		r_qx[7:0]   <= sel_q0_b[0] ? qbx_arr[0][7:0]   : (sel_qnxt_b[0] ? r_qx_q1[7:0]   : r_qx[7:0]);
		r_qx[15:8]  <= sel_q0_b[1] ? qbx_arr[0][15:8]  : (sel_qnxt_b[1] ? r_qx_q1[15:8]  : r_qx[15:8]);
		r_qy[7:0]   <= sel_q0_b[2] ? qby_arr[0][7:0]   : (sel_qnxt_b[2] ? r_qy_q1[7:0]   : r_qy[7:0]);
		r_qy[15:8]  <= sel_q0_b[3] ? qby_arr[0][15:8]  : (sel_qnxt_b[3] ? r_qy_q1[15:8]  : r_qy[15:8]);
		r_s4q[7:0]  <= sel_q0_b[4] ? qbs_arr[0][7:0]   : (sel_qnxt_b[4] ? r_s4q_q1[7:0]  : r_s4q[7:0]);
		r_s4q[15:8] <= sel_q0_b[5] ? qbs_arr[0][15:8]  : (sel_qnxt_b[5] ? r_s4q_q1[15:8] : r_s4q[15:8]);
		r_osel[5:0]  <= sel_q0_b[6] ? qosel_arr[0][5:0]  : (sel_qnxt_b[6] ? r_osel_q1[5:0]  : r_osel[5:0]);
		r_osel[11:6] <= sel_q0_b[7] ? qosel_arr[0][11:6] : (sel_qnxt_b[7] ? r_osel_q1[11:6] : r_osel[11:6]);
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
	always @(posedge clk or negedge frag_rst_n_l2[23]) begin
		if (!frag_rst_n_l2[23]) begin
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
					end else if (n == 4'd7) begin
						st <= S_ALLOC;
					end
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

	always @(posedge clk or negedge frag_rst_n_l2[24]) begin
		if (!frag_rst_n_l2[24]) begin
			r_rv_q <= 3'd0;
			r_rv_v1 <= 2'd0; r_rv_v2 <= 2'd0; r_rv_v3 <= 2'd0;
			r_rv_w1 <= 7'd0; r_rv_w2 <= 7'd0; r_rv_w3 <= 7'd0;
			r_fl_pw_we <= 1'b0; r_fl_pw_addr <= 12'd0; r_fl_pw_data <= 32'd0;
			r_nreg_m1_cent <= 1'b0; r_nreg_m1_cent_b <= 1'b0; r_nreg_m1_cent_c <= 1'b0;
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

	always @(posedge clk or negedge frag_rst_n_l2[25]) begin
		if (!frag_rst_n_l2[25]) begin
			cv <= 2'd0; r_cv_a <= 2'd0; r_cv_b <= 2'd0; r_pt_idx <= 8'd0;
		end else if (r_st_alloc_b && fl_gnt_fsm) begin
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

	always @(posedge clk or negedge frag_rst_n_l2[26]) begin
		if (!frag_rst_n_l2[26]) begin
			cw <= 7'd0; r_pt_w <= 7'd0;
		end else if (r_st_alloc_c && fl_gnt_fsm) begin
			cw <= 7'd0;
		end else if (rd_now_c) begin
			r_pt_w <= {pos_phase, cw[5:0]};
			cw <= (pos_phase ? (cw == 7'd3) : (cw == vc_m1)) ? 7'd0 : cw1;
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[27]) begin
		if (!frag_rst_n_l2[27]) begin
			r_pt_word <= 7'd0; r_pt_v <= 2'd0;
		end else if (rd_now_b) begin
			r_pt_word <= pos_phase ? {5'd0, cw[1:0]} : cw_p4; r_pt_v <= cv;
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[28]) begin
		if (!frag_rst_n_l2[28]) begin
			dsn <= 3'd0;
		end else if (r_st_alloc_b && fl_gnt_fsm) begin
			dsn <= 3'd0;
		end else if (r_st_copy && ds_we) begin
			dsn <= dsn1;
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[29]) begin
		if (!frag_rst_n_l2[29]) begin
			n <= 4'd0; n_m1 <= 3'd0; qi <= 3'd0;
		end else begin
			if (r_st_col_d && !r_n3_d && fq_valid_v_eff[8] && !fq_end_v_eff[8]) begin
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

	always @(posedge clk or negedge frag_rst_n_l2[30]) begin
		if (!frag_rst_n_l2[30]) begin
			qcc_lo <= 16'd0;
		end else if (r_st_go_v[5] && r_go_seq_done_v[5]) begin
			qcc_lo <= 16'd0;
		end else if (r_st_col_d && !r_n3_d && fq_valid_v_eff[9] && !fq_end_v_eff[9] && !n[2]) begin
			qcc_lo[{n[1:0], 2'b00} +: 4] <= fq_ccov_eff;
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[31]) begin
		if (!frag_rst_n_l2[31]) begin
			qcc_hi <= 16'd0;
		end else if (r_st_go_v[6] && r_go_seq_done_v[6]) begin
			qcc_hi <= 16'd0;
		end else if (r_st_col_e && !r_n3_e && fq_valid_v_eff[9] && !fq_end_v_eff[9] && n[2]) begin
			qcc_hi[{n[1:0], 2'b00} +: 4] <= fq_ccov_eff;
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[32]) begin
		if (!frag_rst_n_l2[32]) begin
			wl <= 2'd0; r_wl_rep_b <= 2'd0; r_wl_rep_c <= 2'd0;
			r_wl_rep_d <= 2'd0; r_wl_rep_e <= 2'd0; r_wl_rep_f <= 2'd0;
		end else if (r_st_bary_wl && b_done) begin
			wl <= 2'd0; r_wl_rep_b <= 2'd0; r_wl_rep_c <= 2'd0;
			r_wl_rep_d <= 2'd0; r_wl_rep_e <= 2'd0; r_wl_rep_f <= 2'd0;
		end else if (r_st_wr_wl_b && (wr == nreg_m1)) begin
			wl <= wl1; r_wl_rep_b <= wl1; r_wl_rep_c <= wl1;
			r_wl_rep_d <= wl1; r_wl_rep_e <= wl1; r_wl_rep_f <= wl1;
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[33]) begin
		if (!frag_rst_n_l2[33]) begin
			wr <= 4'd0; r_wr_rep_b <= 4'd0; r_wr_rep_c <= 4'd0;
		end else if (r_st_bary_wr && b_done) begin
			wr <= 4'd0; r_wr_rep_b <= 4'd0; r_wr_rep_c <= 4'd0;
		end else if (r_st_wr_wr_b) begin
			if (wr == nreg_m1) begin
				wr <= 4'd0; r_wr_rep_b <= 4'd0; r_wr_rep_c <= 4'd0;
			end else begin
				wr <= wr1; r_wr_rep_b <= wr1; r_wr_rep_c <= wr1;
			end
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[45]) begin
		if (!frag_rst_n_l2[45]) r_sq_seq <= 16'd0;
		else begin
			if (go_cap_en[0]) r_sq_seq[7:0]   <= sq_seq[7:0];
			if (go_cap_en[1]) r_sq_seq[15:8]  <= sq_seq[15:8];
		end
	end
	always @(posedge clk or negedge frag_rst_n_l2[46]) begin
		if (!frag_rst_n_l2[46]) r_qbc[15:0] <= 16'd0;
		else begin
			if (go_cap_en[2]) r_qbc[7:0]      <= qbc[7:0];
			if (go_cap_en[3]) r_qbc[15:8]     <= qbc[15:8];
		end
	end
	always @(posedge clk or negedge frag_rst_n_l2[47]) begin
		if (!frag_rst_n_l2[47]) r_qbc[31:16] <= 16'd0;
		else begin
			if (go_cap_en[4]) r_qbc[23:16]    <= qbc[23:16];
			if (go_cap_en[5]) r_qbc[31:24]    <= qbc[31:24];
		end
	end
	always @(posedge clk or negedge frag_rst_n_l2[48]) begin
		if (!frag_rst_n_l2[48]) r_front <= 1'b0;
		else if (go_cap_en[6]) r_front <= front;
	end

	reg r_n_nz_a, r_n_nz_b, r_n_nz_c, r_n_nz_d, r_n_nz_e;
	reg r_n7_a, r_n7_b, r_n7_c, r_n7_d, r_n7_e;
	reg [4:0] r_st_go_qslot, r_go_done_qslot;
	wire fq_take_a = r_st_col_a && !r_n3_a && fq_valid_v_eff[5];
	wire fq_take_b = r_st_col_b && !r_n3_b && fq_valid_v_eff[5];
	wire fq_take_c = r_st_col_c && !r_n3_c && fq_valid_v_eff[5];
	wire fq_take_d = r_st_col_d && !r_n3_d && fq_valid_v_eff[6];
	wire fq_take_e = r_st_col_e && !r_n3_e && fq_valid_v_eff[6];
	(* keep = "true" *) wire fq_take_st0_a = r_st_col_b && !r_n3_b && fq_valid_v_eff[7];
	(* keep = "true" *) wire fq_take_st0_b = r_st_col_a && !r_n3_a && fq_valid_v_eff[15];
	(* keep = "true" *) wire fq_take_st1_a = r_st_col_c && !r_n3_c && fq_valid_v_eff[8];
	(* keep = "true" *) wire fq_take_st1_b = r_st_col_f && !r_n3_f && fq_valid_v_eff[15];
	(* keep = "true" *) wire fq_take_fsm   = r_st_col_a && !r_n3_a && fq_valid_v_eff[7];
	wire go_rst_qslot_a = r_st_go_qslot[0] && r_go_done_qslot[0];
	wire go_rst_qslot_b = r_st_go_qslot[1] && r_go_done_qslot[1];
	wire go_rst_qslot_c = r_st_go_qslot[2] && r_go_done_qslot[2];
	wire go_rst_qslot_d = r_st_go_qslot[3] && r_go_done_qslot[3];
	wire go_rst_qslot_e = r_st_go_qslot[4] && r_go_done_qslot[4];

	always @(posedge clk or negedge frag_rst_n_l2[34]) begin
		if (!frag_rst_n_l2[34])
			r_qslot_x <= 8'h01;
		else if (go_rst_qslot_a)
			r_qslot_x <= 8'h01;
		else if (fq_take_a) begin
			if ((fq_end_v_eff[5] && r_n_nz_a) || (!fq_end_v_eff[5] && r_n7_a)) r_qslot_x <= 8'd0;
			else if (!fq_end_v_eff[5])                                      r_qslot_x <= {r_qslot_x[6:0], 1'b0};
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[35]) begin
		if (!frag_rst_n_l2[35])
			r_qslot_y <= 8'h01;
		else if (go_rst_qslot_d)
			r_qslot_y <= 8'h01;
		else if (fq_take_d) begin
			if ((fq_end_v_eff[6] && r_n_nz_d) || (!fq_end_v_eff[6] && r_n7_d)) r_qslot_y <= 8'd0;
			else if (!fq_end_v_eff[6])                                      r_qslot_y <= {r_qslot_y[6:0], 1'b0};
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[36]) begin
		if (!frag_rst_n_l2[36])
			r_qslot_s0 <= 8'h01;
		else if (go_rst_qslot_b)
			r_qslot_s0 <= 8'h01;
		else if (fq_take_b) begin
			if ((fq_end_v_eff[5] && r_n_nz_b) || (!fq_end_v_eff[5] && r_n7_b)) r_qslot_s0 <= 8'd0;
			else if (!fq_end_v_eff[5])                                      r_qslot_s0 <= {r_qslot_s0[6:0], 1'b0};
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[37]) begin
		if (!frag_rst_n_l2[37])
			r_qslot_s1 <= 8'h01;
		else if (go_rst_qslot_e)
			r_qslot_s1 <= 8'h01;
		else if (fq_take_e) begin
			if ((fq_end_v_eff[6] && r_n_nz_e) || (!fq_end_v_eff[6] && r_n7_e)) r_qslot_s1 <= 8'd0;
			else if (!fq_end_v_eff[6])                                      r_qslot_s1 <= {r_qslot_s1[6:0], 1'b0};
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[38]) begin
		if (!frag_rst_n_l2[38])
			r_qslot_os <= 8'h01;
		else if (go_rst_qslot_c)
			r_qslot_os <= 8'h01;
		else if (fq_take_c) begin
			if ((fq_end_v_eff[16] && r_n_nz_c) || (!fq_end_v_eff[16] && r_n7_c)) r_qslot_os <= 8'd0;
			else if (!fq_end_v_eff[16])                                       r_qslot_os <= {r_qslot_os[6:0], 1'b0};
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[39]) begin
		if (!frag_rst_n_l2[39]) begin
			r_st_col <= 1'b1; r_st_col_a <= 1'b1; r_st_col_b <= 1'b1; r_st_col_c <= 1'b1;
			r_n3_a <= 1'b0; r_n3_b <= 1'b0; r_n3_c <= 1'b0;
			r_n_nz_a <= 1'b0; r_n_nz_b <= 1'b0; r_n_nz_c <= 1'b0;
			r_n7_a <= 1'b0; r_n7_b <= 1'b0; r_n7_c <= 1'b0;
		end else if (fq_take_st0_a) begin
			if (fq_end_v_eff[7] && r_n_nz_b) begin
				r_st_col <= 1'b0; r_st_col_a <= 1'b0;
			end else if (!fq_end_v_eff[7]) begin
				r_n3_a <= n1[3];
				r_n_nz_a <= 1'b1;
				r_n7_a <= (n1 == 4'd7);
				if (r_n7_b) begin
					r_st_col <= 1'b0; r_st_col_a <= 1'b0;
				end
			end
		end else if (r_st_go_v[6] && r_go_seq_done_v[6]) begin
			r_n3_a <= 1'b0; r_n_nz_a <= 1'b0; r_n7_a <= 1'b0;
			r_st_col <= 1'b1; r_st_col_a <= 1'b1;
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[40]) begin
		if (!frag_rst_n_l2[40]) begin
			r_st_col_b <= 1'b1; r_st_col_c <= 1'b1;
			r_n3_b <= 1'b0; r_n3_c <= 1'b0;
			r_n_nz_b <= 1'b0; r_n_nz_c <= 1'b0;
			r_n7_b <= 1'b0; r_n7_c <= 1'b0;
		end else if (fq_take_st0_b) begin
			if (fq_end_v_eff[15] && r_n_nz_a) begin
				r_st_col_b <= 1'b0; r_st_col_c <= 1'b0;
			end else if (!fq_end_v_eff[15]) begin
				r_n3_b <= n1[3]; r_n3_c <= n1[3];
				r_n_nz_b <= 1'b1; r_n_nz_c <= 1'b1;
				r_n7_b <= (n1 == 4'd7); r_n7_c <= (n1 == 4'd7);
				if (r_n7_a) begin
					r_st_col_b <= 1'b0; r_st_col_c <= 1'b0;
				end
			end
		end else if (r_st_go_v[6] && r_go_seq_done_v[6]) begin
			r_n3_b <= 1'b0; r_n3_c <= 1'b0;
			r_n_nz_b <= 1'b0; r_n_nz_c <= 1'b0;
			r_n7_b <= 1'b0; r_n7_c <= 1'b0;
			r_st_col_b <= 1'b1; r_st_col_c <= 1'b1;
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[41]) begin
		if (!frag_rst_n_l2[41]) begin
			r_st_col_d <= 1'b1; r_st_col_e <= 1'b1; r_st_col_f <= 1'b1;
			r_n3_d <= 1'b0; r_n3_e <= 1'b0; r_n3_f <= 1'b0;
			r_n_nz_d <= 1'b0; r_n_nz_e <= 1'b0;
			r_n7_d <= 1'b0; r_n7_e <= 1'b0;
		end else if (fq_take_st1_a) begin
			if (fq_end_v_eff[8] && r_n_nz_c) begin
				r_st_col_d <= 1'b0; r_st_col_e <= 1'b0; r_st_col_f <= 1'b0;
			end else if (!fq_end_v_eff[8]) begin
				r_n3_d <= n1[3]; r_n3_e <= n1[3]; r_n3_f <= n1[3];
				r_n_nz_d <= 1'b1; r_n_nz_e <= 1'b1;
				r_n7_d <= (n1 == 4'd7); r_n7_e <= (n1 == 4'd7);
				if (r_n7_c) begin
					r_st_col_d <= 1'b0; r_st_col_e <= 1'b0; r_st_col_f <= 1'b0;
				end
			end
		end else if (r_st_go_v[7] && r_go_seq_done_v[7]) begin
			r_n3_d <= 1'b0; r_n3_e <= 1'b0; r_n3_f <= 1'b0;
			r_n_nz_d <= 1'b0; r_n_nz_e <= 1'b0;
			r_n7_d <= 1'b0; r_n7_e <= 1'b0;
			r_st_col_d <= 1'b1; r_st_col_e <= 1'b1; r_st_col_f <= 1'b1;
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[42]) begin
		if (!frag_rst_n_l2[42]) begin
			r_st_col_out_v <= 7'h7F; r_n3_out_v <= 7'd0; r_n_nz_out_v <= 7'd0;
		end else if (fq_take_st1_b) begin
			if (fq_end_v_eff[15] && r_n_nz_c) begin
				r_st_col_out_v <= 7'd0;
			end else if (!fq_end_v_eff[15]) begin
				r_n3_out_v <= {7{n1[3]}};
				r_n_nz_out_v <= 7'h7F;
				if (r_n7_c)
					r_st_col_out_v <= 7'd0;
			end
		end else if (r_st_go_v[7] && r_go_seq_done_v[7]) begin
			r_st_col_out_v <= 7'h7F; r_n3_out_v <= 7'd0; r_n_nz_out_v <= 7'd0;
		end
	end

	always @(posedge clk or negedge frag_rst_n_l2[43]) begin
		if (!frag_rst_n_l2[43]) begin
			r_st_alloc <= 1'b0; r_st_alloc_b <= 1'b0; r_st_alloc_c <= 1'b0;
			r_st_copy <= 1'b0; r_st_dz <= 1'b0;
			r_st_baryc <= 1'b0; r_st_bary <= 1'b0;
			r_st_bary_wl <= 1'b0; r_st_bary_wr <= 1'b0; r_st_bary_z <= 1'b0;
			r_st_wr <= 1'b0;
			r_st_copy_map <= 4'd0; r_st_copy_ds <= 4'd0;
			r_st_go_v <= 8'd0; r_go_seq_done_v <= 8'd0;
			r_st_go_qslot <= 5'd0; r_go_done_qslot <= 5'd0;
			r_st_baryc_osel <= 2'b00; r_st_alloc_sq <= 8'd0; r_sel_qnxt_q <= 10'd0;
			r_st_wr_wl <= 1'b0; r_st_wr_wr <= 1'b0;
			r_st_wr_wl_b <= 1'b0; r_st_wr_wl_c <= 1'b0; r_st_wr_wr_b <= 1'b0; r_st_wr_wr_c <= 1'b0;
			r_st_wr_wl_d <= 1'b0; r_st_wr_wl_e <= 1'b0; r_st_wr_wl_f <= 1'b0;
			r_qclr_lo <= 8'd0; r_qclr_hi <= 8'd0;
			r_cb_s1 <= 2'd0; r_cb0_we <= 8'd0; r_cb1_we <= 8'd0; r_cb2_we <= 8'd0;
			r_dz_we <= 8'd0; r_zcl_s1 <= 1'b0; r_zcl_we_lo <= 8'd0; r_zcl_we_hi <= 8'd0;
		end else begin
			r_qclr_lo[3:0] <= {4{r_st_go_v[0] && r_fl_we_int_v[0]}};
			r_qclr_lo[7:4] <= {4{r_st_go_v[1] && r_fl_we_int_v[1]}};
			r_qclr_hi[3:0] <= {4{r_st_go_v[2] && r_fl_we_int_v[2]}};
			r_qclr_hi[7:4] <= {4{r_st_go_v[3] && r_fl_we_int_v[3]}};
			r_cb_s1     <= {2{r_st_baryc && b_done}};
			r_cb0_we    <= {8{r_cb_s1[0]}};
			r_cb1_we    <= {{4{r_cb_s1[1]}}, {4{r_cb_s1[0]}}};
			r_cb2_we    <= {8{r_cb_s1[1]}};
			r_dz_we     <= {8{r_st_dz && b_done}};
			r_zcl_s1    <= r_st_bary_z && b_done;
			r_zcl_we_lo <= {8{r_zcl_s1}};
			r_zcl_we_hi <= {8{r_zcl_s1}};
			r_sel_qnxt_q <= {10{r_st_wr && (wr1 == nreg_m1) && (wl == 2'd3) && (qi != n_m1)}};

			case (st)
			S_COL:
				if (fq_take_fsm && ((fq_end_v_eff[7] && r_n_nz_a) || (!fq_end_v_eff[7] && r_n7_a))) begin
					r_st_alloc <= 1'b1; r_st_alloc_b <= 1'b1; r_st_alloc_c <= 1'b1;
					r_st_alloc_sq <= 8'hFF;
				end
			S_ALLOC:
				if (fl_gnt_fsm) begin
					r_st_alloc <= 1'b0; r_st_alloc_b <= 1'b0; r_st_alloc_c <= 1'b0;
					r_st_alloc_sq <= 8'd0;
					if (ms4 && !dz_done) begin
						r_st_dz <= 1'b1;
					end else begin
						r_st_copy <= 1'b1; r_st_copy_map <= 4'hF; r_st_copy_ds <= 4'hF;
					end
				end
			S_DZ:
				if (b_done) begin
					r_st_dz <= 1'b0;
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
					r_st_wr <= 1'b1; r_st_wr_wl <= 1'b1; r_st_wr_wr <= 1'b1;
					r_st_wr_wl_b <= 1'b1; r_st_wr_wl_c <= 1'b1; r_st_wr_wr_b <= 1'b1; r_st_wr_wr_c <= 1'b1;
					r_st_wr_wl_d <= 1'b1; r_st_wr_wl_e <= 1'b1; r_st_wr_wl_f <= 1'b1;
				end
			S_WR:
				if (wr == nreg_m1 && wl == 2'd3) begin
					r_st_wr <= 1'b0; r_st_wr_wl <= 1'b0; r_st_wr_wr <= 1'b0;
					r_st_wr_wl_b <= 1'b0; r_st_wr_wl_c <= 1'b0; r_st_wr_wr_b <= 1'b0; r_st_wr_wr_c <= 1'b0;
					r_st_wr_wl_d <= 1'b0; r_st_wr_wl_e <= 1'b0; r_st_wr_wl_f <= 1'b0;
					if (qi == n_m1) begin
						r_go_seq_done_v <= 8'd0; r_go_done_qslot <= 5'd0;
						r_st_go_v <= 8'hFF; r_st_go_qslot <= 5'h1F;
					end else begin
						r_st_copy <= 1'b1; r_st_copy_map <= 4'hF; r_st_copy_ds <= 4'hF;
					end
				end
			default: begin
				if (go_seq_done) begin
					r_go_seq_done_v <= 8'd0; r_go_done_qslot <= 5'd0;
					r_st_go_v <= 8'd0; r_st_go_qslot <= 5'd0;
				end else if (go_cap_en[7]) begin
					r_go_seq_done_v <= 8'hFF; r_go_done_qslot <= 5'h1F;
				end
			end
			endcase
		end
	end

	wire unused_ok = &{1'b0, rv_w3[6], t_tri[767:764], t_tri[762:760], t_tri[351:320],
		t_tri[287:0], b_busy, fc_carry_unused, xy_bo_unused, z_gt_one_unused, z_sub_d_unused,
		st_vc_m1_bo_unused, nreg[3:0], t_load, fq_valid, fq_end};
endmodule

(* keep_hierarchy = "yes" *)
module atg_rx_frag #(
	parameter ENABLE_MSAA = `ATG_RX_DEFAULT_ENABLE_MSAA
) (
	input wire clk,
	input wire rst_n,
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire t_load,
	input wire [767:0] t_tri,
	input wire [14:0] t_prim_id,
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
	output wire [63:0] fl_info,
	output wire sq_req,
	input wire [15:0] sq_seq
);
	wire [6:0] unused_fqr_v, unused_bsy_v;
	atg_rx_frag_asic #(.ENABLE_MSAA(ENABLE_MSAA)) u_frag (
		.clk(clk), .rst_n(rst_n),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.t_load(t_load), .t_load_v({28{t_load}}),
		.fq_valid_v({16{fq_valid}}), .fq_end_v({20{fq_end}}),
		.fq_ready_v(unused_fqr_v), .busy_v(unused_bsy_v),
		.t_tri(t_tri), .t_prim_id(t_prim_id),
		.fq_valid(fq_valid), .fq_ready(fq_ready), .fq_xy(fq_xy), .fq_scov(fq_scov), .fq_ccov(fq_ccov),
		.fq_end(fq_end), .busy(busy),
		.pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word), .pt_rdata(pt_rdata),
		.pt_busy(pt_busy), .c_pt_busy(c_pt_busy),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane), .fl_data(fl_data),
		.fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr), .fl_pw_data(fl_pw_data),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.sq_req(sq_req), .sq_seq(sq_seq)
	);
	wire unused_wrap = &{1'b0, unused_fqr_v, unused_bsy_v};
endmodule

`default_nettype wire
