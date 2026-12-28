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


module atg_rx_frag #(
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

	wire rst_sync = !rst_n;
	reg [3:0] st;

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

	wire [6:0] st_vc_m1;
	wire st_vc_m1_bo_unused;
	am_sub #(.W(7)) u_vcm1 (.a(st_wdata[6:0]), .b(7'd1), .bi(1'b0), .d(st_vc_m1), .bo(st_vc_m1_bo_unused));

	/* Zero-CARRY4 saturation check: st_wdata > 64 */
	wire vc_hi0 = |st_wdata[12:7];
	wire vc_hi1 = |st_wdata[18:13];
	wire vc_hi2 = |st_wdata[24:19];
	wire vc_hi3 = |st_wdata[31:25];
	wire vc_lo_nz = |st_wdata[5:0];
	wire vc_gt_64 = vc_hi0 || vc_hi1 || vc_hi2 || vc_hi3 || (st_wdata[6] && vc_lo_nz);

	always @(posedge clk or posedge rst_sync)
		if (rst_sync) begin
			dclip <= 1'b0;
			dc <= 2'd0;
			fs_force_early_tests <= 1'b0;
		end else if (st_we && st_idx == GHCI_S_DEPTH_CLAMP) begin
			dclip <= st_wdata[1] && !st_wdata[0];
			dc <= st_wdata[1:0];
		end else if (st_we && st_idx == S_EARLY_Z_CTRL) begin
			fs_force_early_tests <= st_wdata[0];
		end
	always @(posedge clk or posedge rst_sync)
		if (rst_sync) begin
			vc <= 7'd0;
			vc_m1 <= 7'd0;
			ms4 <= 1'b0;
			ms2 <= 1'b0;
			cent <= 1'b0;
			sample_sh <= 1'b0;
		end else if (st_we && st_idx == GHCI_S_VARYING_COUNT) begin
			vc <= vc_gt_64 ? 7'd64 : st_wdata[6:0];
			vc_m1 <= vc_gt_64 ? 7'd63 : st_vc_m1;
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
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg r_fl_we;
	reg r_fl_we_int;

	wire [1:0] t_load_r;
	wire [27:0] t_load_b;
	genvar gi_t;
	generate
	for (gi_t = 0; gi_t < 2; gi_t = gi_t + 1) begin : g_tload_root
`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'h2)) u_tlr (.I0(t_load), .O(t_load_r[gi_t]));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign t_load_r[gi_t] = t_load;
`else
		assign t_load_r[gi_t] = t_load;
`endif
	end
	for (gi_t = 0; gi_t < 28; gi_t = gi_t + 1) begin : g_tload_buf
`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'h2)) u_tl (.I0(t_load_r[gi_t / 14]), .O(t_load_b[gi_t]));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign t_load_b[gi_t] = t_load_r[gi_t / 14];
`else
		assign t_load_b[gi_t] = t_load_r[gi_t / 14];
`endif
	end
	endgenerate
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
			r_raw <= t_tri[764];
		end
	end
	always @(posedge clk or posedge rst_sync)
		if (rst_sync) begin
			r_prim_id  <= 32'd0;
			r_layer32  <= 32'd0;
			r_vp_idx32 <= 32'd0;
		end else if (t_load_b[24]) begin
			r_prim_id  <= t_prim_id;
			r_layer32  <= t_layer;
			r_vp_idx32 <= t_vp_idx;
		end

	/* The warp's quads: position, samples, centres, and pre-decoded centroid offsets. */
	(* extract_reset = "no" *) reg [15:0] qbx_arr [0:7];
	(* extract_reset = "no" *) reg [15:0] qby_arr [0:7];
	reg [15:0] qbs_arr [0:7];
	(* extract_reset = "no" *) reg [11:0] qosel_arr [0:7];
	reg [7:0] qneedc_arr;
	reg [15:0] qcc_lo, qcc_hi;
	wire [31:0] qcc = {qcc_hi, qcc_lo};
	reg [3:0] n;	/* quads collected */
	reg [2:0] qi;	/* the quad being written */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [2:0] r_qi_rep [0:6];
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
	wire fq_ready_int;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync)
			ss_s <= 2'd0;
		else if (sess_abort || !ss_en)
			ss_s <= 2'd0;
		else if (fq_valid && fq_end && fq_ready_int)
			ss_s <= 2'd0;
		else if (fq_valid && !fq_end && ((ss_cov == 4'd0) || fq_ready_int))
			ss_s <= (ss_s == ss_max) ? 2'd0 : {ss_s[1] ^ ss_s[0], ~ss_s[0]};
	end
	assign fq_ready_int = (st == S_COL) && !n[3] && !sess_abort;
	assign fq_ready = ss_en ? (!fq_valid ? fq_ready_int : fq_end ? fq_ready_int : ((ss_cov == 4'd0) ? (ss_s == ss_max) : (fq_ready_int && (ss_s == ss_max)))) : fq_ready_int;
	wire fq_take = fq_valid_eff && fq_ready_int;

	/* Early-DS holding registers & depth clamping */
	reg [15:0] eds_qx, eds_qy, eds_scov;
	reg [3:0]  eds_ccov;
	reg [11:0] eds_osel_hold;
	reg [511:0] r_eds_sdepth;
	reg [4:0]  eds_z_cnt;
	reg [3:0]  eds_wr_idx;
	reg [31:0] eds_z_pre_r;
	reg        eds_z_pre_v;
	reg [3:0]  eds_z_pre_idx;
	wire eds_cap_q = (st == S_COL) && eds_active && fq_take && !fq_end_eff;
	wire eds_accept_q = (st == S_EDS_WAIT) && eds_rsp_valid && (eds_rsp_smask != 16'd0);

	reg [11:0] eds_osel_out;
	integer k_eds;
	always @(*) begin
		for (k_eds = 0; k_eds < 4; k_eds = k_eds + 1) begin
			eds_osel_out[3 * k_eds +: 3] = ss_en ?
				eds_osel_hold[3 * k_eds +: 3] :
				((eds_ccov[k_eds] || (eds_rsp_smask[4 * k_eds +: 4] == 4'd0)) ? 3'd0 :
				ms2 ? (eds_rsp_smask[4 * k_eds + 0] ? 3'd5 : 3'd6) :
				eds_rsp_smask[4 * k_eds + 0] ? 3'd1 : eds_rsp_smask[4 * k_eds + 1] ? 3'd2 :
				eds_rsp_smask[4 * k_eds + 2] ? 3'd3 : 3'd4);
		end
	end
	wire eds_needc_out =
		(!eds_ccov[0] && (eds_rsp_smask[3:0]   != 4'd0)) ||
		(!eds_ccov[1] && (eds_rsp_smask[7:4]   != 4'd0)) ||
		(!eds_ccov[2] && (eds_rsp_smask[11:8]  != 4'd0)) ||
		(!eds_ccov[3] && (eds_rsp_smask[15:12] != 4'd0));

	function fp32_le_fn;
		input [31:0] a;
		input [31:0] b;
		input nan_true;
		reg a_nan, b_nan, both_zero;
		begin
			a_nan = (&a[30:23]) && (|a[22:0]);
			b_nan = (&b[30:23]) && (|b[22:0]);
			both_zero = (a[30:0] == 31'd0) && (b[30:0] == 31'd0);
			if (a_nan || b_nan)
				fp32_le_fn = nan_true;
			else if (both_zero)
				fp32_le_fn = 1'b1;
			else if (a[31] != b[31])
				fp32_le_fn = a[31];
			else if (a[31])
				fp32_le_fn = (a[30:0] >= b[30:0]);
			else
				fp32_le_fn = (a[30:0] <= b[30:0]);
		end
	endfunction

	function [31:0] clamp_eds_z1;
		input [31:0] zin;
		input        dc_no_unit;
		reg z_nan, z_gt1;
		begin
			z_nan = (&zin[30:23]) && (|zin[22:0]);
			z_gt1 = zin[30] || ((&zin[29:23]) && (|zin[22:0]));
			if (!dc_no_unit) begin
				if (zin[31] || z_nan) clamp_eds_z1 = 32'd0;
				else if (z_gt1)       clamp_eds_z1 = ONE;
				else                  clamp_eds_z1 = zin;
			end else begin
				clamp_eds_z1 = zin;
			end
		end
	endfunction

	function [31:0] clamp_eds_z2;
		input [31:0] z1;
		input        dc_clamp;
		input [31:0] zmin_in;
		input [31:0] zmax_in;
		begin
			if (dc_clamp) begin
				if (fp32_le_fn(z1, zmin_in, 1'b1))      clamp_eds_z2 = zmin_in;
				else if (fp32_le_fn(zmax_in, z1, 1'b0)) clamp_eds_z2 = zmax_in;
				else                                     clamp_eds_z2 = z1;
			end else begin
				clamp_eds_z2 = z1;
			end
		end
	endfunction

`ifndef SYNTHESIS
	/* verilator lint_off BLKSEQ */
	function [31:0] clamp_eds_z_ref;
		input [31:0] zin;
		input [1:0]  dc_in;
		input [31:0] zmin_in;
		input [31:0] zmax_in;
		reg z_nan, z_gt1;
		reg [31:0] z1;
		begin
			z_nan = (&zin[30:23]) && (|zin[22:0]);
			z_gt1 = zin[30] || ((&zin[29:23]) && (|zin[22:0]));
			if (!dc_in[1]) begin
				if (zin[31] || z_nan) z1 = 32'd0;
				else if (z_gt1)       z1 = ONE;
				else                  z1 = zin;
			end else begin
				z1 = zin;
			end
			if (dc_in[0]) begin
				if (fp32_le_fn(z1, zmin_in, 1'b1))      clamp_eds_z_ref = zmin_in;
				else if (fp32_le_fn(zmax_in, z1, 1'b0)) clamp_eds_z_ref = zmax_in;
				else                                     clamp_eds_z_ref = z1;
			end else begin
				clamp_eds_z_ref = z1;
			end
		end
	endfunction
	/* verilator lint_on BLKSEQ */
`endif

	/* Buffered fq_xy for 8 quad array entries (fanout 8) */
	wire [31:0] fq_xy_b;
	generate
	for (gi_t = 0; gi_t < 32; gi_t = gi_t + 1) begin : g_fqxy_buf
`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'h2)) u_xy (.I0(fq_xy[gi_t]), .O(fq_xy_b[gi_t]));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign fq_xy_b[gi_t] = fq_xy[gi_t];
`else
		assign fq_xy_b[gi_t] = fq_xy[gi_t];
`endif
	end
	reg [11:0] fq_osel_in;
	integer k_in;
	always @(*) begin
		for (k_in = 0; k_in < 4; k_in = k_in + 1) begin
			fq_osel_in[3 * k_in +: 3] = ss_en ?
				(ms2 ? (ss_s[0] ? 3'd6 : 3'd5) :
				 (ss_s == 2'd0) ? 3'd1 : (ss_s == 2'd1) ? 3'd2 : (ss_s == 2'd2) ? 3'd3 : 3'd4) :
				((fq_ccov_eff[k_in] || (fq_scov_eff[4 * k_in +: 4] == 4'd0)) ? 3'd0 :
				ms2 ? (fq_scov_eff[4 * k_in + 0] ? 3'd5 : 3'd6) :
				fq_scov_eff[4 * k_in + 0] ? 3'd1 : fq_scov_eff[4 * k_in + 1] ? 3'd2 :
				fq_scov_eff[4 * k_in + 2] ? 3'd3 : 3'd4);
		end
	end
	wire fq_needc_in =
		(!fq_ccov_eff[0] && (fq_scov_eff[3:0]   != 4'd0)) ||
		(!fq_ccov_eff[1] && (fq_scov_eff[7:4]   != 4'd0)) ||
		(!fq_ccov_eff[2] && (fq_scov_eff[11:8]  != 4'd0)) ||
		(!fq_ccov_eff[3] && (fq_scov_eff[15:12] != 4'd0));

	for (gi_t = 0; gi_t < 8; gi_t = gi_t + 1) begin : g_quad_arr
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		wire q_we_col = (st == S_COL) && !eds_active && fq_valid_eff && !n[3] && !fq_end_eff && (n[2:0] == gi_t[2:0]);
		wire q_we_eds = eds_accept_q && !n[3] && (n[2:0] == gi_t[2:0]);
		wire q_we_x  = q_we_col || q_we_eds;
		wire q_we_y  = q_we_col || q_we_eds;
		wire q_we_s  = q_we_col || q_we_eds;
		wire q_we_s0 = q_we_s;
		wire q_we_s1 = q_we_s;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		wire q_clr_sync_lo = (st == S_GO && !r_fl_we_int) || sess_abort;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		wire q_clr_sync_hi = (st == S_GO && !r_fl_we_int) || sess_abort;

	always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				qbs_arr[gi_t][7:0]  <= 8'd0;
				qbs_arr[gi_t][15:8] <= 8'd0;
				qneedc_arr[gi_t] <= 1'b0;
			end else begin
				if (q_clr_sync_lo)
					qbs_arr[gi_t][7:0] <= 8'd0;
				else if (q_we_s0)
					qbs_arr[gi_t][7:0] <= q_we_eds ? eds_rsp_smask[7:0] : fq_scov_eff[7:0];
				if (q_clr_sync_hi) begin
					qbs_arr[gi_t][15:8] <= 8'd0;
					qneedc_arr[gi_t] <= 1'b0;
				end else if (q_we_s1) begin
					qbs_arr[gi_t][15:8] <= q_we_eds ? eds_rsp_smask[15:8] : fq_scov_eff[15:8];
					qneedc_arr[gi_t] <= q_we_eds ? eds_needc_out : fq_needc_in;
				end
			end
		end
		always @(posedge clk) begin
			if (q_we_x)
				qbx_arr[gi_t] <= q_we_eds ? eds_qx : fq_xy_b[15:0];
			if (q_we_y)
				qby_arr[gi_t] <= q_we_eds ? eds_qy : fq_xy_b[31:16];
			if (q_we_s1)
				qosel_arr[gi_t] <= q_we_eds ? eds_osel_out : fq_osel_in;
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
	wire [15:0] s4q_unused = s4q;
	wire [3:0] ccq_unused = ccq;

	wire is_baryc_lo, is_baryc_hi;
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'h2)) u_osel_lo (.I0(st == S_BARYC), .O(is_baryc_lo));
	LUT1 #(.INIT(2'h2)) u_osel_hi (.I0(st == S_BARYC), .O(is_baryc_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign is_baryc_lo = st == S_BARYC;
	assign is_baryc_hi = st == S_BARYC;
`else
	assign is_baryc_lo = (st == S_BARYC);
	assign is_baryc_hi = (st == S_BARYC);
`endif
	wire [11:0] bary_osel_in = (st == S_EDS_BARY) ? 12'd0 :
		{(is_baryc_hi || ss_en) ? osel[11:6] : 6'd0, (is_baryc_lo || ss_en) ? osel[5:0] : 6'd0};

	/* The lane arithmetic. */
	reg bgo;
	wire b_busy, b_done;
	wire [127:0] ob0, ob1, ob2, oz, ods;
	wire eds_fa_v_c;
	wire [31:0] eds_fa_a_c, eds_fa_b_c;
	wire eds_fa_o_raw;
	wire [31:0] eds_fa_r_raw;
	atg_rx_bary #(.ENABLE_MSAA(ENABLE_MSAA)) bary (.clk(clk), .rst_n(rst_n && !sess_abort),
		.i_start(bgo && (st != S_DZ) && (st != S_EDS_DZ)),
		.i_dz(bgo && ((st == S_DZ) || (st == S_EDS_DZ))),
		.i_ms2(ms2), .i_pl(pl), .i_qx(qx), .i_qy(qy), .i_bx0(bx0), .i_by0(by0),
		.i_osel(bary_osel_in), .busy(b_busy), .o_done(b_done), .o_b0(ob0),
		.o_b1(ob1), .o_b2(ob2), .o_z(oz), .o_ds(ods),
		.i_ext_fa_v(eds_fa_v_c), .i_ext_fa_a(eds_fa_a_c), .i_ext_fa_b(eds_fa_b_c),
		.o_ext_fa_v(eds_fa_o_raw), .o_ext_fa_r(eds_fa_r_raw));
	(* extract_reset = "no" *) reg [127:0] cb0, cb1, cb2;	/* the centroid's barycentrics */
	(* extract_reset = "no" *) reg [127:0] dsv;		/* the triangle's d_s */

	/* Early-DS depth adder & viewport zmin/zmax tracker */
	reg [31:0] vzs, vzo, zmin, zmax;
	wire eds_fa_o;
	wire [31:0] eds_fa_r;
	reg eds_vz_pend;
	reg eds_vz_need;

	wire eds_vz_we = (ENABLE_EARLY_DS != 0) && st_we &&
		((st_idx == GHCI_S_VIEWPORT + 9'd4) || (st_idx == GHCI_S_VIEWPORT + 9'd5));
	wire eds_vz_launch = (ENABLE_EARLY_DS != 0) && eds_vz_need && !eds_vz_we &&
		!eds_vz_pend && !sess_abort && !b_busy && !bgo && (st != S_EDS_Z);
	wire eds_fa_z_en  = (ENABLE_EARLY_DS != 0) && !sess_abort && (st == S_EDS_Z) && ms4 && (eds_z_cnt < 5'd16);
	wire eds_fa_vz_en = eds_vz_launch;
	assign eds_fa_v_c = eds_fa_z_en || eds_fa_vz_en;
	assign eds_fa_a_c = eds_fa_z_en ? oz[32 * eds_z_cnt[3:2] +: 32] : vzo;
	assign eds_fa_b_c = eds_fa_z_en ? dsv[32 * eds_z_cnt[1:0] +: 32] : vzs;

	generate
	if (ENABLE_EARLY_DS != 0) begin : g_eds_dp
		assign eds_fa_o       = eds_fa_o_raw;
		assign eds_fa_r       = eds_fa_r_raw;
		assign eds_req_valid  = (st == S_EDS_REQ) && !sess_abort;
		assign eds_req_xy     = {eds_qy, eds_qx};
		assign eds_req_smask  = eds_scov;
		assign eds_req_sdepth = r_eds_sdepth;
		assign eds_req_front  = front;
		assign eds_req_layer  = r_layer32[11:0];
	end else begin : g_no_eds_dp
		assign eds_fa_o       = 1'b0;
		assign eds_fa_r       = 32'd0;
		assign eds_req_valid  = 1'b0;
		assign eds_req_xy     = 32'd0;
		assign eds_req_smask  = 16'd0;
		assign eds_req_sdepth = 512'd0;
		assign eds_req_front  = 1'b0;
		assign eds_req_layer  = 12'd0;
	end
	endgenerate

	wire [31:0] eds_z1_in_1x  = clamp_eds_z1(oz[32 * eds_z_cnt[1:0] +: 32], dc[1]);
	wire [31:0] eds_z1_in_ms  = clamp_eds_z1(eds_fa_r, dc[1]);
	wire [31:0] eds_z_clamped = clamp_eds_z2(eds_z_pre_r, dc[0], zmin, zmax);
`ifndef SYNTHESIS
	reg [31:0] eds_z_pre_raw_sh;
`endif
	wire eds_vzo_le_far = fp32_le_fn(vzo, eds_fa_r, 1'b1);
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			vzs           <= ONE;
			vzo           <= 32'd0;
			zmin          <= 32'd0;
			zmax          <= ONE;
			eds_vz_need   <= 1'b0;
			eds_vz_pend   <= 1'b0;
			eds_z_cnt     <= 5'd0;
			eds_wr_idx    <= 4'd0;
			eds_z_pre_r   <= 32'd0;
			eds_z_pre_v   <= 1'b0;
			eds_z_pre_idx <= 4'd0;
`ifndef SYNTHESIS
			eds_z_pre_raw_sh <= 32'd0;
`endif
			r_eds_sdepth  <= 512'd0;
		end else begin
			if (eds_vz_we)
				eds_vz_need <= 1'b1;
			if (st_we && st_idx == GHCI_S_VIEWPORT + 9'd4) vzs <= st_wdata;
			if (st_we && st_idx == GHCI_S_VIEWPORT + 9'd5) vzo <= st_wdata;
`ifndef SYNTHESIS
			if (!sess_abort && (st == S_EDS_BARY) && b_done && (eds_vz_need || eds_vz_pend)) begin
				$display("FAIL atg_rx_frag: entering S_EDS_Z with eds_vz_need=%b eds_vz_pend=%b",
					eds_vz_need, eds_vz_pend);
				$fatal(1);
			end
`endif
			if (sess_abort) begin
				eds_z_cnt   <= 5'd0;
				eds_wr_idx  <= 4'd0;
				eds_z_pre_v <= 1'b0;
				if (eds_vz_pend)
					eds_vz_need <= 1'b1;
				eds_vz_pend <= 1'b0;
			end else if (st == S_EDS_Z) begin
				if (!ms4) begin
					if (eds_z_cnt < 5'd4) begin
						eds_z_pre_r   <= eds_z1_in_1x;
`ifndef SYNTHESIS
						eds_z_pre_raw_sh <= oz[32 * eds_z_cnt[1:0] +: 32];
`endif
						eds_z_pre_v   <= 1'b1;
						eds_z_pre_idx <= {2'd0, eds_z_cnt[1:0]};
						eds_z_cnt     <= eds_z_cnt + 5'd1;
					end else begin
						eds_z_pre_v   <= 1'b0;
					end
					if (eds_z_pre_v) begin
`ifndef SYNTHESIS
						if (eds_z_clamped !== clamp_eds_z_ref(eds_z_pre_raw_sh, dc, zmin, zmax)) begin
							$display("FAIL atg_rx_frag: 1x clamp mismatch got=%h exp=%h raw=%h dc=%b zmin=%h zmax=%h",
								eds_z_clamped, clamp_eds_z_ref(eds_z_pre_raw_sh, dc, zmin, zmax),
								eds_z_pre_raw_sh, dc, zmin, zmax);
							$fatal(1);
						end
`endif
						r_eds_sdepth[32 * (4 * eds_z_pre_idx[1:0] + 0) +: 32] <= eds_z_clamped;
						r_eds_sdepth[32 * (4 * eds_z_pre_idx[1:0] + 1) +: 32] <= 32'd0;
						r_eds_sdepth[32 * (4 * eds_z_pre_idx[1:0] + 2) +: 32] <= 32'd0;
						r_eds_sdepth[32 * (4 * eds_z_pre_idx[1:0] + 3) +: 32] <= 32'd0;
					end
				end else begin
					if (eds_z_cnt < 5'd16) begin
						eds_z_cnt <= eds_z_cnt + 5'd1;
					end
					if (eds_fa_o && !eds_vz_pend) begin
						eds_z_pre_r   <= eds_z1_in_ms;
`ifndef SYNTHESIS
						eds_z_pre_raw_sh <= eds_fa_r;
`endif
						eds_z_pre_v   <= 1'b1;
						eds_z_pre_idx <= eds_wr_idx;
						eds_wr_idx    <= eds_wr_idx + 4'd1;
					end else begin
						eds_z_pre_v   <= 1'b0;
					end
					if (eds_z_pre_v) begin
`ifndef SYNTHESIS
						if (eds_z_clamped !== clamp_eds_z_ref(eds_z_pre_raw_sh, dc, zmin, zmax)) begin
							$display("FAIL atg_rx_frag: ms clamp mismatch got=%h exp=%h raw=%h dc=%b zmin=%h zmax=%h",
								eds_z_clamped, clamp_eds_z_ref(eds_z_pre_raw_sh, dc, zmin, zmax),
								eds_z_pre_raw_sh, dc, zmin, zmax);
							$fatal(1);
						end
`endif
						r_eds_sdepth[32 * eds_z_pre_idx +: 32] <= eds_z_clamped;
					end
				end
			end else begin
				eds_z_cnt   <= 5'd0;
				eds_wr_idx  <= 4'd0;
				eds_z_pre_v <= 1'b0;
				if (eds_vz_launch) begin
					eds_vz_need <= 1'b0;
					eds_vz_pend <= 1'b1;
				end else if (eds_fa_o && eds_vz_pend) begin
					eds_vz_pend <= 1'b0;
					if (!eds_vz_need && !eds_vz_we) begin
						if (eds_vzo_le_far) begin
							zmin <= vzo;
							zmax <= eds_fa_r;
						end else begin
							zmin <= eds_fa_r;
							zmax <= vzo;
						end
					end
				end
			end
		end
	end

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
		wire z_ef = &z_lane[30:23];
		wire z_m0 = |z_lane[5:0];
		wire z_m1 = |z_lane[11:6];
		wire z_m2 = |z_lane[17:12];
		wire z_m3 = |z_lane[22:18];
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg r_z_zero_lo, r_z_zero_hi, r_z_gt1_lo, r_z_gt1_hi;
		wire z_we_raw = (st == S_BARY) && b_done;
		wire z_we_lo, z_we_hi;
`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'h2)) u_zwl (.I0(z_we_raw), .O(z_we_lo));
		LUT1 #(.INIT(2'h2)) u_zwh (.I0(z_we_raw), .O(z_we_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign z_we_lo = z_we_raw;
		assign z_we_hi = z_we_raw;
`else
		assign z_we_lo = z_we_raw;
		assign z_we_hi = z_we_raw;
`endif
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
	reg [2:0] dsn;	/* d_s words written */
	reg [1:0] meta_wr;	/* 0: layer (12'hF44), 1: vp_idx (12'hF45), 2: done */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [1:0] r_dsn_sel [0:1];
	reg r_pt_rd, r_copy_armed;
	reg [7:0] r_pt_idx;
	reg [6:0] r_pt_word, r_pt_w;
	reg [1:0] r_pt_v;
	reg r_fl_pw_we;
	reg [11:0] r_fl_pw_addr;
	reg [31:0] r_fl_pw_data;
	wire [6:0] cw_p4;
	wire rd_now = (st == S_COPY) && r_copy_armed && !rd_done && !c_pt_busy;
	assign pt_rd = r_pt_rd;
	assign pt_idx = r_pt_idx;
	assign pt_word = r_pt_word;
	wire [7:0] fc_carry_unused;
	am_add #(.W(7)) u_pt_word (.a(cw), .b(7'd4), .ci(1'b0), .s(cw_p4), .co(fc_carry_unused[0]));
	assign pt_busy = (st == S_COPY) || (|r_rv_q) || r_pt_rd;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire map_we    = st == S_COPY && rd_done && !r_pt_rd && !(|r_rv_q) && !map_done;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire map_we_ad = st == S_COPY && rd_done && !r_pt_rd && !(|r_rv_q) && !map_done;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire map_we_lo = st == S_COPY && rd_done && !r_pt_rd && !(|r_rv_q) && !map_done;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire map_we_hi = st == S_COPY && rd_done && !r_pt_rd && !(|r_rv_q) && !map_done;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire ds_we     = st == S_COPY && map_done && ms4 && dsn != 3'd4;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire ds_we_ad  = st == S_COPY && map_done && ms4 && dsn != 3'd4;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire ds_we_lo  = st == S_COPY && map_done && ms4 && dsn != 3'd4;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire ds_we_hi  = st == S_COPY && map_done && ms4 && dsn != 3'd4;
	wire meta_we   = st == S_COPY && map_done && (!ms4 || dsn == 3'd4) && (meta_wr != 2'd2);
	wire pw_we_nxt = rv_q3 || map_we || ds_we || meta_we;
	wire [11:0] pw_addr_nxt = map_we_ad ? 12'hFFF : ds_we_ad ? {10'h3FE, dsn[1:0]} :
		meta_we ? (meta_wr[0] ? 12'hF45 : 12'hF44) :
		(rv_w3[6] ? {4'hF, 4'd0, rv_v3, rv_w3[1:0]} : {1'b0, 3'd0, rv_v3, rv_w3[5:0]});
	/* With sample shading r3 is the sample's own depth: no offset. */
	wire [31:0] dsv_mux = {32{!ss_en}} & {dsv[{r_dsn_sel[1], 1'b1, 4'd0} +: 16], dsv[{r_dsn_sel[0], 5'd0} +: 16]};
	wire [31:0] meta_data_w = meta_wr[0] ? r_vp_idx32 : r_layer32;
	wire [15:0] pw_data_nxt_lo = map_we_lo ? 16'd0 : ds_we_lo ? dsv_mux[15:0]  : meta_we ? meta_data_w[15:0]  : pt_rdata[15:0];
	wire [15:0] pw_data_nxt_hi = map_we_hi ? 16'd0 : ds_we_hi ? dsv_mux[31:16] : meta_we ? meta_data_w[31:16] : pt_rdata[31:16];
	assign fl_pw_we = r_fl_pw_we;
	assign fl_pw_addr = r_fl_pw_addr;
	assign fl_pw_data = r_fl_pw_data;
	wire copy_end = map_done && (!ms4 || dsn == 3'd4) && (meta_wr == 2'd2) && !r_fl_pw_we;

	/* The register writes: lane wl of the quad, register wr (pipelined 1 cycle for 0-LUT outputs) */
	reg [1:0] wl;
	reg [3:0] wr;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [1:0] r_wl_s [0:15];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [3:0] r_wr_s [0:15];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [15:0] r_needc_s;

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
	for (gi_t = 0; gi_t < 16; gi_t = gi_t + 1) begin : g_fld_slice
		wire [1:0] wl_s = r_wl_s[gi_t];
		wire [3:0] wr_s = r_wr_s[gi_t];
		wire nc_s       = r_needc_s[gi_t];
		wire [1:0] b0_s = ob0[{wl_s, gi_t[3:0], 1'b0} +: 2];
		wire [1:0] b1_s = ob1[{wl_s, gi_t[3:0], 1'b0} +: 2];
		wire [1:0] b2_s = ob2[{wl_s, gi_t[3:0], 1'b0} +: 2];
		wire [1:0] c0_s = nc_s ? cb0[{wl_s, gi_t[3:0], 1'b0} +: 2] : b0_s;
		wire [1:0] c1_s = nc_s ? cb1[{wl_s, gi_t[3:0], 1'b0} +: 2] : b1_s;
		wire [1:0] c2_s = nc_s ? cb2[{wl_s, gi_t[3:0], 1'b0} +: 2] : b2_s;
		wire [1:0] zc_s = r_zcl[wl_s][2 * gi_t +: 2];
		wire [1:0] xc_s = r_xc[wl_s[0]][2 * gi_t +: 2];
		wire [1:0] yc_s = r_yc[wl_s[1]][2 * gi_t +: 2];
		wire [1:0] s4_s = (gi_t < 2) ? s4q[{wl_s, gi_t[0], 1'b0} +: 2] : 2'd0;

		wire [1:0] m_03 = wr_s[1] ?
			(wr_s[0] ? zc_s : b2_s) :
			(wr_s[0] ? b1_s : b0_s);
		wire [1:0] m_47 = wr_s[1] ?
			(wr_s[0] ? c0_s : s4_s) :
			(wr_s[0] ? yc_s : xc_s);
		wire [1:0] m_89 = wr_s[0] ? c2_s : c1_s;
		assign fl_data_comb[2 * gi_t +: 2] = wr_s[3] ? m_89 : (wr_s[2] ? m_47 : m_03);
	end
	endgenerate

	reg [5:0] r_fl_reg;
	reg [4:0] r_fl_lane;
	(* extract_reset = "no" *) reg [31:0] r_fl_data;

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_fl_we     <= 1'b0;
			r_fl_we_int <= 1'b0;
			r_fl_reg    <= 6'd0;
			r_fl_lane   <= 5'd0;
		end else if (sess_abort) begin
			r_fl_we     <= 1'b0;
			r_fl_we_int <= 1'b0;
		end else begin
			r_fl_we     <= (st == S_WR);
			r_fl_we_int <= (st == S_WR);
			r_fl_reg    <= {2'd0, wr};
			r_fl_lane   <= {qi, wl};
		end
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
	reg fl_req_r;
	assign fl_req = fl_req_r && !sess_abort;
	assign fl_go = r_fl_go && !sess_abort;
	assign sq_req = r_fl_go && !sess_abort;
	reg [31:0] qmask;
	always @(*)
		for (k = 0; k < 8; k = k + 1)
			qmask[4 * k +: 4] = {4{k < n}};
	assign fl_mask = qmask;
	assign fl_info = {3'd0, r_prim_id[31:0], r_layer32[11:0], r_front, r_sq_seq[15:0], r_qbc[31:0]};
	assign busy = st != S_COL || n != 4'd0;

`ifdef SYNTH_KINTEX7
	wire fl_gnt_ctrl, fl_gnt_fsm;
	LUT1 #(.INIT(2'h2)) u_fgc (.I0(fl_gnt), .O(fl_gnt_ctrl));
	LUT1 #(.INIT(2'h2)) u_fgf (.I0(fl_gnt), .O(fl_gnt_fsm));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire fl_gnt_ctrl, fl_gnt_fsm;
	assign fl_gnt_ctrl = fl_gnt;
	assign fl_gnt_fsm = fl_gnt;
`else
	wire fl_gnt_ctrl = fl_gnt;
	wire fl_gnt_fsm  = fl_gnt;
`endif
	/* Next-cycle replicas for qi, wl, wr, needc, dsn */
	wire [2:0] qi_nxt = (st == S_ALLOC && fl_gnt_ctrl) ? 3'd0 :
		((st == S_WR && (wr == nreg_m1) && wl == 2'd3 && (qi != n_m1)) ? qi1[2:0] : qi);
	wire [1:0] wl_nxt = (st == S_BARY && b_done) ? 2'd0 :
		((st == S_WR && (wr == nreg_m1)) ? wl1 : wl);
	wire [3:0] wr_nxt = (st == S_BARY && b_done) ? 4'd0 :
		((st == S_WR) ? ((wr == nreg_m1) ? 4'd0 : wr1) : wr);
	wire [1:0] dsn_nxt_sel = (st == S_ALLOC && fl_gnt_ctrl) ? 2'd0 :
		(ds_we ? dsn1[1:0] : dsn[1:0]);

	reg [15:0] r_qx_q1, r_qy_q1, r_s4q_q1;
	reg [11:0] r_osel_q1;
	reg [3:0]  r_ccq_q1;
	reg        r_needc_q1;
	reg r_needc_fsm;
	wire sel_q0_raw   = (st == S_ALLOC) && fl_gnt_ctrl;
	wire sel_qnxt_raw = (st == S_WR) && (wr == nreg_m1) && (wl == 2'd3) && (qi != n_m1);
	wire [4:0] sel_q0_b, sel_qnxt_b;
`ifdef SYNTH_KINTEX7
	genvar g_sq;
	generate
	for (g_sq = 0; g_sq < 5; g_sq = g_sq + 1) begin : g_sq_buf
		LUT1 #(.INIT(2'h2)) u_sq0  (.I0(sel_q0_raw),   .O(sel_q0_b[g_sq]));
		LUT1 #(.INIT(2'h2)) u_sqnx (.I0(sel_qnxt_raw), .O(sel_qnxt_b[g_sq]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar g_sq;
	generate
	for (g_sq = 0; g_sq < 5; g_sq = g_sq + 1) begin : g_sq_buf
		assign sel_q0_b[g_sq] = sel_q0_raw;
		assign sel_qnxt_b[g_sq] = sel_qnxt_raw;
	end
	endgenerate
`else
	assign sel_q0_b   = {5{sel_q0_raw}};
	assign sel_qnxt_b = {5{sel_qnxt_raw}};
`endif
	wire [2:0] qi1_qx_lo, qi1_qx_hi, qi1_qy_lo, qi1_qy_hi, qi1_s4_lo, qi1_s4_hi, qi1_os, qi1_cc, qi1_nc;
`ifdef SYNTH_KINTEX7
	genvar g_q1b;
	generate
	for (g_q1b = 0; g_q1b < 3; g_q1b = g_q1b + 1) begin : g_qi1_buf
		LUT1 #(.INIT(2'h2)) u_q1qxl (.I0(qi1[g_q1b]), .O(qi1_qx_lo[g_q1b]));
		LUT1 #(.INIT(2'h2)) u_q1qxh (.I0(qi1[g_q1b]), .O(qi1_qx_hi[g_q1b]));
		LUT1 #(.INIT(2'h2)) u_q1qyl (.I0(qi1[g_q1b]), .O(qi1_qy_lo[g_q1b]));
		LUT1 #(.INIT(2'h2)) u_q1qyh (.I0(qi1[g_q1b]), .O(qi1_qy_hi[g_q1b]));
		LUT1 #(.INIT(2'h2)) u_q1s4l (.I0(qi1[g_q1b]), .O(qi1_s4_lo[g_q1b]));
		LUT1 #(.INIT(2'h2)) u_q1s4h (.I0(qi1[g_q1b]), .O(qi1_s4_hi[g_q1b]));
		LUT1 #(.INIT(2'h2)) u_q1os  (.I0(qi1[g_q1b]), .O(qi1_os[g_q1b]));
		LUT1 #(.INIT(2'h2)) u_q1cc  (.I0(qi1[g_q1b]), .O(qi1_cc[g_q1b]));
		LUT1 #(.INIT(2'h2)) u_q1nc  (.I0(qi1[g_q1b]), .O(qi1_nc[g_q1b]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar g_q1b;
	generate
	for (g_q1b = 0; g_q1b < 3; g_q1b = g_q1b + 1) begin : g_qi1_buf
		assign qi1_qx_lo[g_q1b] = qi1[g_q1b];
		assign qi1_qx_hi[g_q1b] = qi1[g_q1b];
		assign qi1_qy_lo[g_q1b] = qi1[g_q1b];
		assign qi1_qy_hi[g_q1b] = qi1[g_q1b];
		assign qi1_s4_lo[g_q1b] = qi1[g_q1b];
		assign qi1_s4_hi[g_q1b] = qi1[g_q1b];
		assign qi1_os[g_q1b] = qi1[g_q1b];
		assign qi1_cc[g_q1b] = qi1[g_q1b];
		assign qi1_nc[g_q1b] = qi1[g_q1b];
	end
	endgenerate
`else
	assign qi1_qx_lo = qi1[2:0]; assign qi1_qx_hi = qi1[2:0];
	assign qi1_qy_lo = qi1[2:0]; assign qi1_qy_hi = qi1[2:0];
	assign qi1_s4_lo = qi1[2:0]; assign qi1_s4_hi = qi1[2:0];
	assign qi1_os    = qi1[2:0];
	assign qi1_cc    = qi1[2:0];
	assign qi1_nc    = qi1[2:0];
`endif
	always @(posedge clk) begin
		r_needc_s  <= {16{needc}};
		r_qx_q1    <= {qbx_arr[qi1_qx_hi][15:8], qbx_arr[qi1_qx_lo][7:0]};
		r_qy_q1    <= {qby_arr[qi1_qy_hi][15:8], qby_arr[qi1_qy_lo][7:0]};
		r_s4q_q1   <= {qbs_arr[qi1_s4_hi][15:8], qbs_arr[qi1_s4_lo][7:0]};
		r_osel_q1  <= qosel_arr[qi1_os];
		r_ccq_q1   <= qcc[4 * qi1_cc +: 4];
		r_needc_q1 <= qneedc_arr[qi1_nc];
		r_needc_fsm <= sel_q0_b[4] ? qneedc_arr[0] : (sel_qnxt_b[4] ? r_needc_q1 : r_needc_fsm);
		r_qx        <= eds_cap_q ? fq_xy_b[15:0]  : (sel_q0_b[0] ? qbx_arr[0]    : (sel_qnxt_b[0] ? r_qx_q1    : r_qx));
		r_qy        <= eds_cap_q ? fq_xy_b[31:16] : (sel_q0_b[1] ? qby_arr[0]    : (sel_qnxt_b[1] ? r_qy_q1    : r_qy));
		r_s4q       <= sel_q0_b[2] ? qbs_arr[0]    : (sel_qnxt_b[2] ? r_s4q_q1   : r_s4q);
		r_osel      <= eds_cap_q ? 12'd0          : (sel_q0_b[3] ? qosel_arr[0]  : (sel_qnxt_b[3] ? r_osel_q1  : r_osel));
		r_ccq       <= sel_q0_b[4] ? qcc[3:0]      : (sel_qnxt_b[4] ? r_ccq_q1   : r_ccq);
		r_dsn_sel[0] <= dsn_nxt_sel;
		r_dsn_sel[1] <= dsn_nxt_sel;
		for (k = 0; k < 7; k = k + 1)
			r_qi_rep[k] <= qi_nxt;
		for (k = 0; k < 16; k = k + 1) begin
			r_wl_s[k] <= wl_nxt;
			r_wr_s[k] <= wr_nxt;
		end
	end

	wire cb_we_root = (st == S_BARYC) && b_done;
	wire [1:0] cb_we_mid;
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'h2)) u_cbm0 (.I0(cb_we_root), .O(cb_we_mid[0]));
	LUT1 #(.INIT(2'h2)) u_cbm1 (.I0(cb_we_root), .O(cb_we_mid[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign cb_we_mid[0] = cb_we_root;
	assign cb_we_mid[1] = cb_we_root;
`else
	assign cb_we_mid = {2{cb_we_root}};
`endif
	generate
	for (gi_t = 0; gi_t < 8; gi_t = gi_t + 1) begin : g_cbdsv_slice
		wire cb_we_raw = cb_we_mid[gi_t / 4];
		wire ds_we_raw = ((st == S_DZ) || (st == S_EDS_DZ)) && b_done;
		wire cb0_we_s, cb1_we_s, cb2_we_s, dsv_we_s;
`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'h2)) u_cb0 (.I0(cb_we_raw), .O(cb0_we_s));
		LUT1 #(.INIT(2'h2)) u_cb1 (.I0(cb_we_raw), .O(cb1_we_s));
		LUT1 #(.INIT(2'h2)) u_cb2 (.I0(cb_we_raw), .O(cb2_we_s));
		LUT1 #(.INIT(2'h2)) u_dsv (.I0(ds_we_raw), .O(dsv_we_s));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign cb0_we_s = cb_we_raw;
		assign cb1_we_s = cb_we_raw;
		assign cb2_we_s = cb_we_raw;
		assign dsv_we_s = ds_we_raw;
`else
		assign cb0_we_s = cb_we_raw;
		assign cb1_we_s = cb_we_raw;
		assign cb2_we_s = cb_we_raw;
		assign dsv_we_s = ds_we_raw;
`endif
		always @(posedge clk) begin
			if (cb0_we_s)
				cb0[16 * gi_t +: 16] <= ob0[16 * gi_t +: 16];
			if (cb1_we_s)
				cb1[16 * gi_t +: 16] <= ob1[16 * gi_t +: 16];
			if (cb2_we_s)
				cb2[16 * gi_t +: 16] <= ob2[16 * gi_t +: 16];
			if (dsv_we_s)
				dsv[16 * gi_t +: 16] <= ods[16 * gi_t +: 16];
		end
	end
	endgenerate

	wire [3:0] go_cap_en;
	wire go_cap_raw = (st == S_GO) && !go_seq_done && !r_fl_we_int;
`ifdef SYNTH_KINTEX7
	genvar g_gce;
	generate
	for (g_gce = 0; g_gce < 4; g_gce = g_gce + 1) begin : g_go_cap
		LUT1 #(.INIT(2'h2)) u_gce (.I0(go_cap_raw), .O(go_cap_en[g_gce]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar g_gce;
	generate
	for (g_gce = 0; g_gce < 4; g_gce = g_gce + 1) begin : g_go_cap
		assign go_cap_en[g_gce] = go_cap_raw;
	end
	endgenerate
`else
	assign go_cap_en = {4{go_cap_raw}};
`endif

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			st <= S_COL;
			fl_req_r <= 1'b0;
			n <= 4'd0;
			qcc_lo <= 16'd0; qcc_hi <= 16'd0;
			r_rv_q <= 3'd0;
			r_rv_v1 <= 2'd0; r_rv_v2 <= 2'd0; r_rv_v3 <= 2'd0;
			r_rv_w1 <= 7'd0; r_rv_w2 <= 7'd0; r_rv_w3 <= 7'd0;
			r_pt_rd <= 1'b0; r_copy_armed <= 1'b0;
			r_pt_idx <= 8'd0; r_pt_word <= 7'd0; r_pt_v <= 2'd0; r_pt_w <= 7'd0;
			r_fl_pw_we <= 1'b0; r_fl_pw_addr <= 12'd0; r_fl_pw_data <= 32'd0;
			r_fl_go <= 1'b0; go_seq_done <= 1'b0;
			r_sq_seq <= 16'd0; r_front <= 1'b0; r_qbc <= 32'd0;
			bgo <= 1'b0;
			dz_done <= 1'b0;
			rd_done <= 1'b0;
			pos_phase <= 1'b0;
			map_done <= 1'b0;
			dsn <= 3'd0;
			meta_wr <= 2'd0;
			eds_qx <= 16'd0;
			eds_qy <= 16'd0;
			eds_scov <= 16'd0;
			eds_ccov <= 4'd0;
			eds_osel_hold <= 12'd0;
			qi <= 3'd0;
			n_m1 <= 3'd0;
			r_nreg_m1_cent <= 1'b0;
			cv <= 2'd0;
			cw <= 7'd0;
			wl <= 2'd0;
			wr <= 4'd0;
		end else if (sess_abort) begin
			st <= S_COL;
			fl_req_r <= 1'b0;
			n <= 4'd0;
			qcc_lo <= 16'd0; qcc_hi <= 16'd0;
			r_rv_q <= 3'd0;
			r_pt_rd <= 1'b0; r_copy_armed <= 1'b0;
			r_fl_pw_we <= 1'b0;
			r_fl_go <= 1'b0; go_seq_done <= 1'b0;
			bgo <= 1'b0;
			dz_done <= 1'b0;
			rd_done <= 1'b0;
			map_done <= 1'b0;
			dsn <= 3'd0;
			meta_wr <= 2'd0;
			qi <= 3'd0;
		end else begin
			r_rv_q  <= {r_rv_q[1:0], r_pt_rd};
			r_rv_v1 <= r_pt_v;
			r_rv_v2 <= r_rv_v1;
			r_rv_v3 <= r_rv_v2;
			r_rv_w1 <= r_pt_w;
			r_rv_w2 <= r_rv_w1;
			r_rv_w3 <= r_rv_w2;
			r_fl_pw_we <= pw_we_nxt;
			r_fl_pw_addr <= pw_addr_nxt;
			r_fl_pw_data <= {pw_data_nxt_hi, pw_data_nxt_lo};
			r_nreg_m1_cent <= cent;
			r_pt_rd <= 1'b0;
			bgo <= 1'b0;
			if (t_load)
				dz_done <= 1'b0;
			case (st)
			S_COL:
				if (fq_take) begin
					if (fq_end_eff) begin
						if (n != 4'd0) begin
							st <= S_ALLOC;
							fl_req_r <= 1'b1;
						end
					end else if (eds_active) begin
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
					end else begin
						if (!n[2]) qcc_lo[{n[1:0], 2'b00} +: 4] <= fq_ccov_eff;
						else       qcc_hi[{n[1:0], 2'b00} +: 4] <= fq_ccov_eff;
						n <= n1;
						n_m1 <= n[2:0];
						if (n == 4'd7) begin
							st <= S_ALLOC;
							fl_req_r <= 1'b1;
						end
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
				if (eds_z_pre_v && ((!ms4 && (eds_z_pre_idx[1:0] == 2'd3)) || (ms4 && (eds_z_pre_idx == 4'd15)))) begin
					st <= S_EDS_REQ;
				end
			S_EDS_REQ:
				if (eds_req_ready) begin
					st <= S_EDS_WAIT;
				end
			S_EDS_WAIT:
				if (eds_rsp_valid) begin
					if (eds_rsp_smask == 16'd0) begin
						st <= S_COL;
					end else begin
						if (!n[2]) qcc_lo[{n[1:0], 2'b00} +: 4] <= eds_ccov;
						else       qcc_hi[{n[1:0], 2'b00} +: 4] <= eds_ccov;
						n <= n1;
						n_m1 <= n[2:0];
						if (n == 4'd7) begin
							st <= S_ALLOC;
							fl_req_r <= 1'b1;
						end else begin
							st <= S_COL;
						end
					end
				end
			S_ALLOC:
				if (fl_gnt_fsm) begin
					fl_req_r <= 1'b0;
					cv <= 2'd0;
					cw <= 7'd0;
					pos_phase <= 1'b1;
					rd_done <= 1'b0;
					map_done <= 1'b0;
					dsn <= 3'd0;
					meta_wr <= 2'd0;
					qi <= 3'd0;
					r_copy_armed <= 1'b0;
					if (ms4 && !dz_done) begin
						bgo <= 1'b1;
						st <= S_DZ;
					end else
						st <= S_COPY;
				end
			S_DZ:
				if (b_done) begin
					dz_done <= 1'b1;
					r_copy_armed <= 1'b0;
					st <= S_COPY;
				end
			S_COPY: begin
				r_copy_armed <= 1'b1;
				if (rd_now) begin
					r_pt_rd <= 1'b1;
					r_pt_idx <= ent[8 * cv +: 8];
					r_pt_word <= pos_phase ? {5'd0, cw[1:0]} : cw_p4;
					r_pt_v <= cv;
					r_pt_w <= {pos_phase, cw[5:0]};
					if (pos_phase ? (cw == 7'd3) : (cw == vc_m1)) begin
						cw <= 7'd0;
						if (cv == 2'd2) begin
							cv <= 2'd0;
							if (pos_phase) begin
								pos_phase <= 1'b0;
								if (vc == 7'd0) rd_done <= 1'b1;
							end else
								rd_done <= 1'b1;
						end else
							cv <= cv1;
					end else
						cw <= cw1;
				end
				if (map_we)
					map_done <= 1'b1;
				if (ds_we)
					dsn <= dsn1;
				if (meta_we)
					meta_wr <= meta_wr + 2'd1;
				if (copy_end) begin
					bgo <= 1'b1;
					st <= (!ss_en && cent && ms4 && r_needc_fsm) ? S_BARYC : S_BARY;
				end
			end
			S_BARYC:
				if (b_done) begin
					bgo <= 1'b1;
					st <= S_BARY;
				end
			S_BARY:
				if (b_done) begin
					wl <= 2'd0;
					wr <= 4'd0;
					st <= S_WR;
				end
			S_WR:
				if (wr == nreg_m1) begin
					wr <= 4'd0;
					wl <= wl1;
					if (wl == 2'd3) begin
						if (qi == n_m1) begin
							go_seq_done <= 1'b0;
							r_fl_go <= 1'b0;
							st <= S_GO;
						end else begin
							qi <= qi1[2:0];
							r_copy_armed <= 1'b0;
							st <= S_COPY;	/* copy_end holds: on to the next quad */
						end
					end
				end else begin
					wr <= wr1;
				end
			default: begin	/* S_GO: wait 1 cycle for r_fl_we to drain, then register & pulse fl_go */
				if (go_seq_done) begin
					r_fl_go <= 1'b0;
					go_seq_done <= 1'b0;
					n <= 4'd0;
					qcc_lo <= 16'd0;
					qcc_hi <= 16'd0;
					st <= S_COL;
			fl_req_r <= 1'b0;
				end else begin
					if (go_cap_en[0]) r_sq_seq <= sq_seq;
					if (go_cap_en[1]) r_qbc[15:0] <= qbc[15:0];
					if (go_cap_en[2]) r_qbc[31:16] <= qbc[31:16];
					if (go_cap_en[3]) begin
						r_front <= front;
						r_fl_go <= 1'b1;
						go_seq_done <= 1'b1;
					end
				end
			end
			endcase
		end
	end


	wire unused_ok = &{1'b0, rv_w3[6], t_tri[767:764], t_tri[762:760], t_tri[351:320],
		t_tri[287:0], b_busy, fc_carry_unused, xy_bo_unused, z_gt_one_unused, z_sub_d_unused,
		st_vc_m1_bo_unused, nreg[3:0]};
endmodule


`default_nettype wire
