/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_frag: Fragment warp generator for RX.
 *
 * Buffers incoming covered quads from atg_rx_scan in a 16-entry FIFO, splits
 * sample-shaded quads at the FIFO exit, optionally runs early depth/stencil
 * testing, evaluates barycentrics and depth in atg_rx_bary, and stores results
 * in a 16-quad per-lane LUTRAM result buffer.
 *
 * Once a warp group (8 quads, or fewer on triangle end) has completed
 * barycentric evaluation, an independent back-end FSM allocates an SU warp
 * slot and overlaps primitive-table COPY with register writes (WR), then
 * launches the warp with fl_go.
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
`ifdef CFG_HAS_STG
	parameter NPHYS = 4,
	parameter BEAT_W = NPHYS * 32,
`endif
	parameter ENABLE_EARLY_DS = 1
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (VARYING_COUNT, MS_CTRL, DEPTH_CLAMP, VIEWPORT, EARLY_Z) */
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
	output wire [1:0] pt_vtx,
	output wire [6:0] pt_word,
	input wire [31:0] pt_rdata,
`ifdef CFG_HAS_STG
	input wire [BEAT_W-1:0] pt_rdata_w,
`endif
	output wire pt_busy,
	input wire c_pt_busy,
	/* Fragment warps to the SU (atg_su fl_*) */
	output wire fl_req,
	input wire fl_gnt,
	output wire fl_we,
	output wire [5:0] fl_reg,
	output wire [4:0] fl_lane,
`ifdef CFG_HAS_STG
	output wire [NPHYS-1:0] fl_lmask,
	output wire [BEAT_W-1:0] fl_data,
`else
	output wire [31:0] fl_data,
`endif
	output wire fl_pw_we,
	output wire [11:0] fl_pw_addr,
`ifdef CFG_HAS_STG
	output wire [3:0] fl_pw_wmask,
	output wire [127:0] fl_pw_data,
`else
	output wire [31:0] fl_pw_data,
`endif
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

`ifdef CFG_HAS_STG
	generate
	if (NPHYS < 4) begin : g_err_nphys
		atg_error_CFG_HAS_STG_requires_NPHYS_ge_4 u_stop ();
	end
	endgenerate
`endif
	localparam [8:0] S_EARLY_Z_CTRL = 9'h02C;
	localparam [31:0] ONE = 32'h3F800000;

	/* Front-end FSM states */
	localparam [3:0]
		FE_IDLE      = 4'd0,
		FE_DZ        = 4'd1,
		FE_BARYC     = 4'd2,
		FE_BARY      = 4'd3,
		FE_EDS_BARY  = 4'd4,
		FE_EDS_Z     = 4'd5,
		FE_EDS_REQ   = 4'd6,
		FE_EDS_WAIT  = 4'd7,
		FE_EDS_BARYC = 4'd8;

	/* Back-end warp launch FSM states */
	localparam [1:0]
		WS_IDLE  = 2'd0,
		WS_ALLOC = 2'd1,
		WS_RUN   = 2'd2,
		WS_GO    = 2'd3;

	wire rst_sync = !rst_n;

	/* --------------------------------------------------------------------
	 * Draw state registers
	 * -------------------------------------------------------------------- */
	reg [6:0] vc;
	reg [6:0] vc_m1;
	reg ms4;
	reg ms2;
	reg cent;
	reg sample_sh;
	reg dclip;
	reg [1:0] dc;
	reg fs_force_early_tests;
	reg r_raw;
	wire eds_active = (ENABLE_EARLY_DS != 0) && fs_force_early_tests && !r_raw;

	wire [6:0] st_vc_m1;
	wire st_vc_m1_bo_unused;
	am_sub #(.W(7)) u_vcm1 (.a(st_wdata[6:0]), .b(7'd1), .bi(1'b0), .d(st_vc_m1), .bo(st_vc_m1_bo_unused));

	wire vc_hi0 = |st_wdata[12:7];
	wire vc_hi1 = |st_wdata[18:13];
	wire vc_hi2 = |st_wdata[24:19];
	wire vc_hi3 = |st_wdata[31:25];
	wire vc_lo_nz = |st_wdata[5:0];
	wire vc_gt_64 = vc_hi0 || vc_hi1 || vc_hi2 || vc_hi3 || (st_wdata[6] && vc_lo_nz);

	always @(posedge clk or posedge rst_sync) begin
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
	end

	always @(posedge clk or posedge rst_sync) begin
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
	end

	/* --------------------------------------------------------------------
	 * Current triangle data (single set; scan holds next triangle while busy)
	 * -------------------------------------------------------------------- */
	(* extract_reset = "no" *) reg [383:0] pl;
	(* extract_reset = "no" *) reg [15:0] bx0, by0;
	(* extract_reset = "no" *) reg [23:0] ent;
	(* extract_reset = "no" *) reg [31:0] r_prim_id;
	(* extract_reset = "no" *) reg [31:0] r_layer32;
	(* extract_reset = "no" *) reg [31:0] r_vp_idx32;
	(* extract_reset = "no" *) reg front;
	reg dz_done;

	always @(posedge clk) begin
		if (t_load) begin
			pl <= t_tri[735:352];
			bx0 <= t_tri[303:288];
			by0 <= t_tri[319:304];
			ent <= t_tri[759:736];
			front <= t_tri[763];
			r_prim_id <= t_prim_id;
			r_layer32 <= t_layer;
			r_vp_idx32 <= t_vp_idx;
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync)
			r_raw <= 1'b0;
		else if (t_load)
			r_raw <= t_tri[764];
	end

	/* --------------------------------------------------------------------
	 * Quad input FIFO: depth 16, 53-bit entries {fq_end, fq_xy, fq_scov, fq_ccov}
	 * -------------------------------------------------------------------- */
	(* ram_style = "distributed" *) reg [52:0] qf_mem [0:15];
	(* extract_reset = "no" *) reg [52:0] qf_head_data;
	reg [3:0] qf_wp, qf_rp;
	reg [4:0] qf_mem_cnt;
	reg [4:0] qf_total;
	reg qf_head_v;
	reg r_qf_ready;

	assign fq_ready = r_qf_ready && !sess_abort;
	wire qf_push = fq_valid && fq_ready;
	wire qf_head_pop;
	wire qf_mem_pop = (!qf_head_v || qf_head_pop) && (qf_mem_cnt != 5'd0);

	wire [3:0] qf_wp1 = {qf_wp[3] ^ (&qf_wp[2:0]), qf_wp[2] ^ (&qf_wp[1:0]), qf_wp[1] ^ qf_wp[0], ~qf_wp[0]};
	wire [3:0] qf_rp1 = {qf_rp[3] ^ (&qf_rp[2:0]), qf_rp[2] ^ (&qf_rp[1:0]), qf_rp[1] ^ qf_rp[0], ~qf_rp[0]};
	wire [4:0] qf_mem_cnt_p1, qf_mem_cnt_m1, qf_total_p1, qf_total_m1;
	wire [3:0] qf_cnt_co_unused;
	am_add #(.W(5)) u_qfm_p1 (.a(qf_mem_cnt), .b(5'd1), .ci(1'b0), .s(qf_mem_cnt_p1), .co(qf_cnt_co_unused[0]));
	am_sub #(.W(5)) u_qfm_m1 (.a(qf_mem_cnt), .b(5'd1), .bi(1'b0), .d(qf_mem_cnt_m1), .bo(qf_cnt_co_unused[1]));
	am_add #(.W(5)) u_qft_p1 (.a(qf_total),   .b(5'd1), .ci(1'b0), .s(qf_total_p1),   .co(qf_cnt_co_unused[2]));
	am_sub #(.W(5)) u_qft_m1 (.a(qf_total),   .b(5'd1), .bi(1'b0), .d(qf_total_m1),   .bo(qf_cnt_co_unused[3]));

	wire [4:0] qf_mem_cnt_nxt = (qf_push && !qf_mem_pop) ? qf_mem_cnt_p1 :
		(!qf_push && qf_mem_pop) ? qf_mem_cnt_m1 : qf_mem_cnt;
	wire [4:0] qf_total_nxt = (qf_push && !qf_head_pop) ? qf_total_p1 :
		(!qf_push && qf_head_pop) ? qf_total_m1 : qf_total;

	always @(posedge clk) begin
		if (qf_push)
			qf_mem[qf_wp] <= {fq_end, fq_xy, fq_scov, fq_ccov};
		if (qf_mem_pop)
			qf_head_data <= qf_mem[qf_rp];
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			qf_wp <= 4'd0;
			qf_rp <= 4'd0;
			qf_mem_cnt <= 5'd0;
			qf_total <= 5'd0;
			qf_head_v <= 1'b0;
			r_qf_ready <= 1'b1;
		end else if (sess_abort) begin
			qf_wp <= 4'd0;
			qf_rp <= 4'd0;
			qf_mem_cnt <= 5'd0;
			qf_total <= 5'd0;
			qf_head_v <= 1'b0;
			r_qf_ready <= 1'b1;
		end else begin
			if (qf_push)
				qf_wp <= qf_wp1;
			if (qf_mem_pop)
				qf_rp <= qf_rp1;
			qf_mem_cnt <= qf_mem_cnt_nxt;
			qf_total <= qf_total_nxt;
			if (qf_mem_pop)
				qf_head_v <= 1'b1;
			else if (qf_head_pop)
				qf_head_v <= 1'b0;
			r_qf_ready <= !qf_total_nxt[4];
		end
	end

	/* FIFO exit fields and sample-shading splitter */
	wire qf_head_end = qf_head_data[52];
	wire [31:0] qf_head_xy = qf_head_data[51:20];
	wire [15:0] qf_head_scov = qf_head_data[19:4];
	wire [3:0] qf_head_ccov = qf_head_data[3:0];

	reg [1:0] ss_s;
	wire ss_en = sample_sh && ms4;
	wire [1:0] ss_max = ms2 ? 2'd1 : 2'd3;
	wire [3:0] ss_cov = {
		qf_head_scov[{2'd3, ss_s}],
		qf_head_scov[{2'd2, ss_s}],
		qf_head_scov[{2'd1, ss_s}],
		qf_head_scov[{2'd0, ss_s}]
	};
	wire [3:0] ss_lane_mask = (ss_s == 2'd0) ? 4'b0001 : (ss_s == 2'd1) ? 4'b0010 :
		(ss_s == 2'd2) ? 4'b0100 : 4'b1000;
	wire [15:0] eff_scov = ss_en ? {
		(ss_cov[3] ? ss_lane_mask : 4'd0),
		(ss_cov[2] ? ss_lane_mask : 4'd0),
		(ss_cov[1] ? ss_lane_mask : 4'd0),
		(ss_cov[0] ? ss_lane_mask : 4'd0)
	} : qf_head_scov;
	wire [3:0] eff_ccov = ss_en ? ss_cov : qf_head_ccov;

	reg [11:0] eff_osel;
	integer k_in;
	always @(*) begin
		for (k_in = 0; k_in < 4; k_in = k_in + 1) begin
			eff_osel[3 * k_in +: 3] = ss_en ?
				(ms2 ? (ss_s[0] ? 3'd6 : 3'd5) :
				 (ss_s == 2'd0) ? 3'd1 : (ss_s == 2'd1) ? 3'd2 : (ss_s == 2'd2) ? 3'd3 : 3'd4) :
				((eff_ccov[k_in] || (eff_scov[4 * k_in +: 4] == 4'd0)) ? 3'd0 :
				ms2 ? (eff_scov[4 * k_in + 0] ? 3'd5 : 3'd6) :
				eff_scov[4 * k_in + 0] ? 3'd1 : eff_scov[4 * k_in + 1] ? 3'd2 :
				eff_scov[4 * k_in + 2] ? 3'd3 : 3'd4);
		end
	end
	wire eff_needc =
		(!eff_ccov[0] && (eff_scov[3:0]   != 4'd0)) ||
		(!eff_ccov[1] && (eff_scov[7:4]   != 4'd0)) ||
		(!eff_ccov[2] && (eff_scov[11:8]  != 4'd0)) ||
		(!eff_ccov[3] && (eff_scov[15:12] != 4'd0));

	/* --------------------------------------------------------------------
	 * Front-end / Back-end shared counters, group queue, and result RAM
	 * -------------------------------------------------------------------- */
	reg [3:0] fe_st;
	reg [1:0] ws;

	/* Result RAM reservation and completion tracking (16 quads) */
	reg [3:0] res_alloc_ptr;
	reg [3:0] res_ret_ptr;
	reg [4:0] res_used;
	reg [4:0] res_done_cnt;
	reg r_res_has_space;

	/* Open warp accumulator and 4-entry closed warp group queue */
	reg [3:0] open_base;
	reg [3:0] open_cnt;
	reg [3:0] grp_base [0:3];
	reg [3:0] grp_cnt [0:3];
	reg [1:0] grp_wp, grp_rp;
	reg [2:0] grp_count;

	wire [3:0] head_base = grp_base[grp_rp];
	wire [3:0] head_cnt  = grp_cnt[grp_rp];
	wire [2:0] head_cnt_m1;
	wire head_cnt_m1_bo_unused;
	am_sub #(.W(3)) u_hcm1 (.a(head_cnt[2:0]), .b(3'd1), .bi(1'b0), .d(head_cnt_m1), .bo(head_cnt_m1_bo_unused));

	/* Per-quad metadata (16 entries, value registers not reset) */
	(* extract_reset = "no" *) reg [14:0] qmeta_qx [0:15];
	(* extract_reset = "no" *) reg [14:0] qmeta_qy [0:15];
	(* extract_reset = "no" *) reg [15:0] qmeta_scov [0:15];
	(* extract_reset = "no" *) reg qmeta_needc [0:15];
	(* extract_reset = "no" *) reg [2:0] qmeta_osel0 [0:15];

	/* Result RAM: 4 lanes x 64 x 32-bit LUTRAM (16 quads x 4 words: b0, b1, b2, z)
	 * When ENABLE_MSAA != 0, centroid RAM adds 4 lanes x 64 x 32-bit LUTRAM (cb0, cb1, cb2). */
	reg rw_active;
	reg rw_cent;
	reg rw_mark_done;
	reg [3:0] rw_slot;
	reg [1:0] rw_word;

	reg [3:0] r_rd_slot;
	reg [1:0] r_rd_word;
	wire [5:0] res_wr_addr = {rw_slot, rw_word};
	wire [5:0] res_rd_addr = {r_rd_slot, r_rd_word};

	(* extract_reset = "no" *) reg [31:0] r_res_rd [0:3];
	wire [31:0] r_cres_rd [0:3];

	/* Barycentric engine interface */
	reg r_bgo;
	reg r_bdz;
	(* extract_reset = "no" *) reg [3:0] fe_slot;
	(* extract_reset = "no" *) reg [15:0] r_qx, r_qy;
	(* extract_reset = "no" *) reg [11:0] r_osel;
	wire b_busy, b_done;
	wire [127:0] ob0, ob1, ob2, oz, ods;
	wire eds_fa_v_c;
	wire [31:0] eds_fa_a_c, eds_fa_b_c;
	wire eds_fa_o_raw;
	wire [31:0] eds_fa_r_raw;

	atg_rx_bary #(.ENABLE_MSAA(ENABLE_MSAA)) bary (
		.clk(clk),
		.rst_n(rst_n && !sess_abort),
		.i_start(r_bgo && !r_bdz),
		.i_dz(r_bgo && r_bdz),
		.i_ms2(ms2),
		.i_pl(pl),
		.i_qx(r_qx),
		.i_qy(r_qy),
		.i_bx0(bx0),
		.i_by0(by0),
		.i_osel(r_osel),
		.busy(b_busy),
		.o_done(b_done),
		.o_b0(ob0),
		.o_b1(ob1),
		.o_b2(ob2),
		.o_z(oz),
		.o_ds(ods),
		.i_ext_fa_v(eds_fa_v_c),
		.i_ext_fa_a(eds_fa_a_c),
		.i_ext_fa_b(eds_fa_b_c),
		.o_ext_fa_v(eds_fa_o_raw),
		.o_ext_fa_r(eds_fa_r_raw)
	);

	(* extract_reset = "no" *) reg [127:0] dsv;

	/* Clamped Z per lane, registered on b_done of FE_BARY / FE_EDS_BARY */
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
	wire z_we_raw = ((fe_st == FE_BARY) || (fe_st == FE_EDS_BARY)) && b_done;

	genvar gl;
	generate
	for (gl = 0; gl < 4; gl = gl + 1) begin : g_res_lane
		wire [31:0] z_lane = oz[32 * gl +: 32];
		wire z_gt_one = z_lane[30] || ((&z_lane[29:23]) && (|z_lane[22:0]));
		wire z_ef = &z_lane[30:23];
		wire z_nan = z_ef && (|z_lane[22:0]);
		reg r_z_zero, r_z_gt1;

		always @(posedge clk) begin
			r_z_zero <= zclamp && (z_lane[31] || z_nan);
			r_z_gt1  <= zclamp && z_gt_one;
			if (z_we_raw)
				r_zcl[gl] <= r_z_zero ? 32'd0 : (r_z_gt1 ? ONE : z_lane);
		end

		(* ram_style = "distributed" *) reg [31:0] res_ram [0:63];
		wire [31:0] res_wdata =
			(rw_word == 2'd0) ? ob0[32 * gl +: 32] :
			(rw_word == 2'd1) ? ob1[32 * gl +: 32] :
			(rw_word == 2'd2) ? ob2[32 * gl +: 32] : r_zcl[gl];

		always @(posedge clk) begin
			if (rw_active && !rw_cent)
				res_ram[res_wr_addr] <= res_wdata;
			r_res_rd[gl] <= res_ram[res_rd_addr];
		end

		if (ENABLE_MSAA != 0) begin : g_cres
			(* ram_style = "distributed" *) reg [31:0] cres_ram [0:63];
			(* extract_reset = "no" *) reg [31:0] r_cres_lane;
			wire [31:0] cres_wdata =
				(rw_word == 2'd0) ? ob0[32 * gl +: 32] :
				(rw_word == 2'd1) ? ob1[32 * gl +: 32] : ob2[32 * gl +: 32];
			always @(posedge clk) begin
				if (rw_active && rw_cent)
					cres_ram[res_wr_addr] <= cres_wdata;
				r_cres_lane <= cres_ram[res_rd_addr];
			end
			assign r_cres_rd[gl] = r_cres_lane;
		end else begin : g_no_cres
			assign r_cres_rd[gl] = 32'd0;
		end
	end
	endgenerate

	always @(posedge clk) begin
		if ((fe_st == FE_DZ) && b_done)
			dsv <= ods;
	end

	/* --------------------------------------------------------------------
	 * Early-DS holding registers, depth clamping, and viewport zmin/zmax
	 * -------------------------------------------------------------------- */
	(* extract_reset = "no" *) reg [15:0] eds_qx, eds_qy, eds_scov;
	(* extract_reset = "no" *) reg [3:0] eds_ccov;
	(* extract_reset = "no" *) reg [11:0] eds_osel_hold;
	(* extract_reset = "no" *) reg [511:0] r_eds_sdepth;
	reg [4:0] eds_z_cnt;
	reg [3:0] eds_wr_idx;
	(* extract_reset = "no", max_fanout = 16 *) reg [31:0] eds_z_pre_r;
	reg eds_z_pre_v;
	(* extract_reset = "no" *) reg [3:0] eds_z_pre_idx;

`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *)
`endif
	reg [31:0] vzs, vzo, zmin, zmax;
	wire eds_fa_o;
	wire [31:0] eds_fa_r;
	reg eds_vz_pend;
	reg eds_vz_need;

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

	wire eds_vz_we = (ENABLE_EARLY_DS != 0) && st_we &&
		((st_idx == GHCI_S_VIEWPORT + 9'd4) || (st_idx == GHCI_S_VIEWPORT + 9'd5));
	wire eds_vz_launch = (ENABLE_EARLY_DS != 0) && eds_vz_need && !eds_vz_we &&
		!eds_vz_pend && !sess_abort && !b_busy && !r_bgo && (fe_st == FE_IDLE);
	wire eds_fa_z_en  = (ENABLE_EARLY_DS != 0) && !sess_abort && (fe_st == FE_EDS_Z) && ms4 && (eds_z_cnt < 5'd16);
	wire eds_fa_vz_en = eds_vz_launch;
	assign eds_fa_v_c = eds_fa_z_en || eds_fa_vz_en;
	assign eds_fa_a_c = eds_fa_z_en ? oz[32 * eds_z_cnt[3:2] +: 32] : vzo;
	assign eds_fa_b_c = eds_fa_z_en ? dsv[32 * eds_z_cnt[1:0] +: 32] : vzs;

	generate
	if (ENABLE_EARLY_DS != 0) begin : g_eds_dp
		assign eds_fa_o       = eds_fa_o_raw;
		assign eds_fa_r       = eds_fa_r_raw;
		assign eds_req_valid  = (fe_st == FE_EDS_REQ) && !sess_abort;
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

	wire [4:0] eds_z_cnt1;
	wire [3:0] eds_wr_idx1 = {
		eds_wr_idx[3] ^ (&eds_wr_idx[2:0]),
		eds_wr_idx[2] ^ (&eds_wr_idx[1:0]),
		eds_wr_idx[1] ^ eds_wr_idx[0],
		~eds_wr_idx[0]
	};
	wire eds_zc_co_unused;
	am_add #(.W(5)) u_edzc (.a(eds_z_cnt), .b(5'd1), .ci(1'b0), .s(eds_z_cnt1), .co(eds_zc_co_unused));

	wire [31:0] eds_z1_in_1x  = clamp_eds_z1(oz[32 * eds_z_cnt[1:0] +: 32], dc[1]);
	wire [31:0] eds_z1_in_ms  = clamp_eds_z1(eds_fa_r, dc[1]);
	wire [31:0] eds_z_clamped = clamp_eds_z2(eds_z_pre_r, dc[0], zmin, zmax);
`ifndef SYNTHESIS
	reg [31:0] eds_z_pre_raw_sh;
`endif
	wire eds_vzo_le_far = fp32_le_fn(vzo, eds_fa_r, 1'b1);

	/* Early-DS value registers (no reset) */
	always @(posedge clk) begin
		if (!sess_abort && (fe_st == FE_EDS_Z)) begin
			if (!ms4) begin
				if (eds_z_cnt < 5'd4) begin
					eds_z_pre_r   <= eds_z1_in_1x;
					eds_z_pre_idx <= {2'd0, eds_z_cnt[1:0]};
`ifndef SYNTHESIS
					eds_z_pre_raw_sh <= oz[32 * eds_z_cnt[1:0] +: 32];
`endif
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
				if (eds_fa_o && !eds_vz_pend) begin
					eds_z_pre_r   <= eds_z1_in_ms;
					eds_z_pre_idx <= eds_wr_idx;
`ifndef SYNTHESIS
					eds_z_pre_raw_sh <= eds_fa_r;
`endif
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
		end
	end

	/* Early-DS control and viewport zmin/zmax registers */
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
			eds_z_pre_v   <= 1'b0;
		end else begin
			if (eds_vz_we)
				eds_vz_need <= 1'b1;
			if (st_we && st_idx == GHCI_S_VIEWPORT + 9'd4) vzs <= st_wdata;
			if (st_we && st_idx == GHCI_S_VIEWPORT + 9'd5) vzo <= st_wdata;
`ifndef SYNTHESIS
			if (!sess_abort && (fe_st == FE_EDS_BARY) && b_done && (eds_vz_need || eds_vz_pend)) begin
				$display("FAIL atg_rx_frag: entering FE_EDS_Z with eds_vz_need=%b eds_vz_pend=%b",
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
			end else if (fe_st == FE_EDS_Z) begin
				if (!ms4) begin
					if (eds_z_cnt < 5'd4) begin
						eds_z_pre_v <= 1'b1;
						eds_z_cnt   <= eds_z_cnt1;
					end else begin
						eds_z_pre_v <= 1'b0;
					end
				end else begin
					if (eds_z_cnt < 5'd16)
						eds_z_cnt <= eds_z_cnt1;
					if (eds_fa_o && !eds_vz_pend) begin
						eds_z_pre_v <= 1'b1;
						eds_wr_idx  <= eds_wr_idx1;
					end else begin
						eds_z_pre_v <= 1'b0;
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

	/* --------------------------------------------------------------------
	 * Front-end control: sample-shading skip, barycentric scheduling, and
	 * 4-cycle result RAM burst writer
	 * -------------------------------------------------------------------- */
	wire ss_skip_now = qf_head_v && !qf_head_end && ss_en && (ss_cov == 4'd0);
	wire fe_can_start = qf_head_v && !qf_head_end && (!ss_en || (ss_cov != 4'd0)) &&
		r_res_has_space && (grp_count < 3'd4) && (!ms4 || dz_done) &&
		!eds_vz_need && !eds_vz_pend && !eds_vz_we;
	wire fe_idle_end_pop = (fe_st == FE_IDLE) && !eds_vz_need && !eds_vz_pend && !eds_vz_we &&
		qf_head_v && qf_head_end && ((open_cnt == 4'd0) || (grp_count < 3'd4));
	wire fe_idle_start = (fe_st == FE_IDLE) && fe_can_start;
	wire fe_bary_b2b_start = (fe_st == FE_BARY) && b_done && !eds_active && fe_can_start;
	wire fe_take_sample = fe_idle_start || fe_bary_b2b_start;
	wire fe_eds_accept = (fe_st == FE_EDS_WAIT) && eds_rsp_valid && (eds_rsp_smask != 16'd0);

	/* Pop qf_head when triangle-end is consumed, non-SS quad is taken, or last SS sample finishes */
	wire ss_adv = ss_skip_now || (ss_en && fe_take_sample);
	assign qf_head_pop = !sess_abort && (
		fe_idle_end_pop ||
		(ss_adv && (ss_s == ss_max)) ||
		(!ss_en && fe_take_sample)
	);

	/* Result slot allocation and open-group / warp-group-queue updates */
	wire res_alloc_en = !sess_abort && ((fe_take_sample && !eds_active) || fe_eds_accept);
	wire [3:0] res_alloc_ptr1 = {
		res_alloc_ptr[3] ^ (&res_alloc_ptr[2:0]),
		res_alloc_ptr[2] ^ (&res_alloc_ptr[1:0]),
		res_alloc_ptr[1] ^ res_alloc_ptr[0],
		~res_alloc_ptr[0]
	};
	wire [3:0] open_cnt1 = {
		open_cnt[3] ^ (&open_cnt[2:0]),
		open_cnt[2] ^ (&open_cnt[1:0]),
		open_cnt[1] ^ open_cnt[0],
		~open_cnt[0]
	};

	wire grp_push_full = res_alloc_en && (open_cnt == 4'd7);
	wire grp_push_end  = !sess_abort && fe_idle_end_pop && (open_cnt != 4'd0);
	wire grp_push_en   = grp_push_full || grp_push_end;
	wire [3:0] grp_push_base = (open_cnt == 4'd0) ? res_alloc_ptr : open_base;
	wire [3:0] grp_push_cnt  = grp_push_full ? 4'd8 : open_cnt;

	wire grp_claim_en = !sess_abort && (ws == WS_IDLE) && (grp_count != 3'd0) &&
		(res_done_cnt >= {1'b0, head_cnt}) && (!ms4 || dz_done);

	wire rw_burst_end = rw_active && (rw_cent ? (rw_word == 2'd2) : (rw_word == 2'd3));
	wire quad_res_done = !sess_abort && rw_burst_end && rw_mark_done;

	reg go_seq_done;
	reg [3:0] w_base;
	reg [3:0] w_cnt;
	reg [2:0] w_cnt_m1;
	reg [3:0] w_next_slot;
	wire res_free_en = !sess_abort && (ws == WS_GO) && go_seq_done;

	wire [4:0] res_used_p1, res_used_sub;
	wire [4:0] res_done_p1, res_done_sub;
	wire [3:0] res_cnt_co_unused;
	am_add #(.W(5)) u_ru_p1 (.a(res_used), .b(5'd1), .ci(1'b0), .s(res_used_p1), .co(res_cnt_co_unused[0]));
	am_sub #(.W(5)) u_ru_sb (.a(res_used), .b(res_alloc_en ? {2'd0, w_cnt_m1} : {1'b0, w_cnt}),
		.bi(1'b0), .d(res_used_sub), .bo(res_cnt_co_unused[1]));
	am_add #(.W(5)) u_rd_p1 (.a(res_done_cnt), .b(5'd1), .ci(1'b0), .s(res_done_p1), .co(res_cnt_co_unused[2]));
	am_sub #(.W(5)) u_rd_sb (.a(res_done_cnt), .b(quad_res_done ? {2'd0, head_cnt_m1} : {1'b0, head_cnt}),
		.bi(1'b0), .d(res_done_sub), .bo(res_cnt_co_unused[3]));

	wire [4:0] res_used_nxt = res_free_en ? res_used_sub :
		res_alloc_en ? res_used_p1 : res_used;
	wire [4:0] res_done_nxt = grp_claim_en ? res_done_sub :
		quad_res_done ? res_done_p1 : res_done_cnt;

	wire [1:0] grp_wp1 = {grp_wp[1] ^ grp_wp[0], ~grp_wp[0]};
	wire [1:0] grp_rp1 = {grp_rp[1] ^ grp_rp[0], ~grp_rp[0]};
	wire [2:0] grp_cnt_p1 = {grp_count[2] ^ (&grp_count[1:0]), grp_count[1] ^ grp_count[0], ~grp_count[0]};
	wire [2:0] grp_cnt_m1;
	wire grp_cnt_bo_unused;
	am_sub #(.W(3)) u_gcm1 (.a(grp_count), .b(3'd1), .bi(1'b0), .d(grp_cnt_m1), .bo(grp_cnt_bo_unused));
	wire [2:0] grp_count_nxt = (grp_push_en && !grp_claim_en) ? grp_cnt_p1 :
		(!grp_push_en && grp_claim_en) ? grp_cnt_m1 : grp_count;

	wire [1:0] rw_word1 = {rw_word[1] ^ rw_word[0], ~rw_word[0]};

	/* Quad metadata write (value registers, no reset).
	 * qx/qy/osel0 are also written when an Early-DS quad starts FE_EDS_BARY
	 * so the coordinate converter pipeline has full latency lead time before
	 * FE_EDS_WAIT accepts into res_ram. */
	always @(posedge clk) begin
		if (fe_take_sample && !sess_abort) begin
			qmeta_qx[res_alloc_ptr]    <= qf_head_xy[14:0];
			qmeta_qy[res_alloc_ptr]    <= qf_head_xy[30:16];
			qmeta_osel0[res_alloc_ptr] <= eff_osel[2:0];
		end
		if (res_alloc_en) begin
			qmeta_qx[res_alloc_ptr]    <= fe_eds_accept ? eds_qx[14:0] : qf_head_xy[14:0];
			qmeta_qy[res_alloc_ptr]    <= fe_eds_accept ? eds_qy[14:0] : qf_head_xy[30:16];
			qmeta_scov[res_alloc_ptr]  <= fe_eds_accept ? eds_rsp_smask : eff_scov;
			qmeta_needc[res_alloc_ptr] <= fe_eds_accept ?
				(!ss_en && cent && ms4 && eds_needc_out) :
				(!ss_en && cent && ms4 && eff_needc);
			qmeta_osel0[res_alloc_ptr] <= fe_eds_accept ? eds_osel_out[2:0] : eff_osel[2:0];
		end
	end

	/* Front-end value registers (no reset) */
	always @(posedge clk) begin
		if (fe_take_sample) begin
			if (eds_active) begin
				eds_qx        <= qf_head_xy[15:0];
				eds_qy        <= qf_head_xy[31:16];
				eds_scov      <= eff_scov;
				eds_ccov      <= eff_ccov;
				eds_osel_hold <= eff_osel;
				r_qx          <= qf_head_xy[15:0];
				r_qy          <= qf_head_xy[31:16];
				r_osel        <= 12'd0;
			end else begin
				fe_slot <= res_alloc_ptr;
				r_qx    <= qf_head_xy[15:0];
				r_qy    <= qf_head_xy[31:16];
				r_osel  <= (!ss_en && cent && ms4 && eff_needc) ? eff_osel :
					(ss_en ? eff_osel : 12'd0);
			end
		end else if ((fe_st == FE_BARYC) && b_done) begin
			r_osel <= 12'd0;
		end else if (fe_eds_accept) begin
			if (ss_en || (cent && ms4 && eds_needc_out)) begin
				fe_slot <= res_alloc_ptr;
				r_qx    <= eds_qx;
				r_qy    <= eds_qy;
				r_osel  <= eds_osel_out;
			end
		end

		if (grp_push_en) begin
			grp_base[grp_wp] <= grp_push_base;
			grp_cnt[grp_wp]  <= grp_push_cnt;
		end
		if (res_alloc_en && (open_cnt == 4'd0))
			open_base <= res_alloc_ptr;

		if ((fe_st == FE_BARY) && b_done)
			rw_slot <= fe_slot;
		else if ((fe_st == FE_BARYC) && b_done)
			rw_slot <= fe_slot;
		else if ((fe_st == FE_EDS_BARYC) && b_done)
			rw_slot <= fe_slot;
		else if (fe_eds_accept && !ss_en)
			rw_slot <= res_alloc_ptr;
	end

	/* Front-end control / FSM / counters (reset) */
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			fe_st <= FE_IDLE;
			ss_s <= 2'd0;
			dz_done <= 1'b0;
			r_bgo <= 1'b0;
			r_bdz <= 1'b0;
			rw_active <= 1'b0;
			rw_cent <= 1'b0;
			rw_mark_done <= 1'b0;
			rw_word <= 2'd0;
			res_alloc_ptr <= 4'd0;
			res_used <= 5'd0;
			res_done_cnt <= 5'd0;
			r_res_has_space <= 1'b1;
			open_cnt <= 4'd0;
			grp_wp <= 2'd0;
			grp_rp <= 2'd0;
			grp_count <= 3'd0;
		end else if (sess_abort) begin
			fe_st <= FE_IDLE;
			ss_s <= 2'd0;
			dz_done <= 1'b0;
			r_bgo <= 1'b0;
			r_bdz <= 1'b0;
			rw_active <= 1'b0;
			rw_cent <= 1'b0;
			rw_mark_done <= 1'b0;
			rw_word <= 2'd0;
			res_alloc_ptr <= 4'd0;
			res_used <= 5'd0;
			res_done_cnt <= 5'd0;
			r_res_has_space <= 1'b1;
			open_cnt <= 4'd0;
			grp_wp <= 2'd0;
			grp_rp <= 2'd0;
			grp_count <= 3'd0;
		end else begin
			r_bgo <= 1'b0;
			r_bdz <= 1'b0;
			if (t_load)
				dz_done <= 1'b0;

			/* Sample-shading sub-sample counter */
			if (!ss_en || fe_idle_end_pop)
				ss_s <= 2'd0;
			else if (ss_adv)
				ss_s <= (ss_s == ss_max) ? 2'd0 : {ss_s[1] ^ ss_s[0], ~ss_s[0]};

			/* Reservation, done, and group-queue counters */
			if (res_alloc_en)
				res_alloc_ptr <= res_alloc_ptr1;
			res_used <= res_used_nxt;
			res_done_cnt <= res_done_nxt;
			r_res_has_space <= !res_used_nxt[4];

			if (grp_push_full || grp_push_end)
				open_cnt <= 4'd0;
			else if (res_alloc_en)
				open_cnt <= open_cnt1;

			if (grp_push_en)
				grp_wp <= grp_wp1;
			if (grp_claim_en)
				grp_rp <= grp_rp1;
			grp_count <= grp_count_nxt;

			/* Result RAM burst writer advancement */
			if (rw_active) begin
				if (rw_burst_end)
					rw_active <= 1'b0;
				else
					rw_word <= rw_word1;
			end

			/* Front-end FSM */
			case (fe_st)
			FE_IDLE: begin
				if (!eds_vz_need && !eds_vz_pend && !eds_vz_we) begin
					if (qf_head_v && !qf_head_end && (!ss_en || (ss_cov != 4'd0))) begin
						if (ms4 && !dz_done) begin
							r_bgo <= 1'b1;
							r_bdz <= 1'b1;
							fe_st <= FE_DZ;
						end else if (r_res_has_space && (grp_count < 3'd4)) begin
							r_bgo <= 1'b1;
							r_bdz <= 1'b0;
							if (eds_active)
								fe_st <= FE_EDS_BARY;
							else if (!ss_en && cent && ms4 && eff_needc)
								fe_st <= FE_BARYC;
							else
								fe_st <= FE_BARY;
						end
					end
				end
			end

			FE_DZ: begin
				if (b_done) begin
					dz_done <= 1'b1;
					fe_st <= FE_IDLE;
				end
			end

			FE_BARYC: begin
				if (b_done) begin
					rw_active    <= 1'b1;
					rw_cent      <= 1'b1;
					rw_mark_done <= 1'b0;
					rw_word      <= 2'd0;
					r_bgo        <= 1'b1;
					r_bdz        <= 1'b0;
					fe_st        <= FE_BARY;
				end
			end

			FE_BARY: begin
				if (b_done) begin
					rw_active    <= 1'b1;
					rw_cent      <= 1'b0;
					rw_mark_done <= 1'b1;
					rw_word      <= 2'd0;
					if (fe_bary_b2b_start) begin
						r_bgo <= 1'b1;
						r_bdz <= 1'b0;
						if (!ss_en && cent && ms4 && eff_needc)
							fe_st <= FE_BARYC;
						else
							fe_st <= FE_BARY;
					end else begin
						fe_st <= FE_IDLE;
					end
				end
			end

			FE_EDS_BARY: begin
				if (b_done)
					fe_st <= FE_EDS_Z;
			end

			FE_EDS_Z: begin
				if (eds_z_pre_v && ((!ms4 && (eds_z_pre_idx[1:0] == 2'd3)) || (ms4 && (eds_z_pre_idx == 4'd15))))
					fe_st <= FE_EDS_REQ;
			end

			FE_EDS_REQ: begin
				if (eds_req_ready)
					fe_st <= FE_EDS_WAIT;
			end

			FE_EDS_WAIT: begin
				if (eds_rsp_valid) begin
					if (eds_rsp_smask == 16'd0) begin
						fe_st <= FE_IDLE;
					end else if (ss_en) begin
						r_bgo <= 1'b1;
						r_bdz <= 1'b0;
						fe_st <= FE_BARY;
					end else begin
						rw_active <= 1'b1;
						rw_cent   <= 1'b0;
						rw_word   <= 2'd0;
						if (cent && ms4 && eds_needc_out) begin
							rw_mark_done <= 1'b0;
							r_bgo        <= 1'b1;
							r_bdz        <= 1'b0;
							fe_st        <= FE_EDS_BARYC;
						end else begin
							rw_mark_done <= 1'b1;
							fe_st        <= FE_IDLE;
						end
					end
				end
			end

			FE_EDS_BARYC: begin
				if (b_done) begin
					rw_active    <= 1'b1;
					rw_cent      <= 1'b1;
					rw_mark_done <= 1'b1;
					rw_word      <= 2'd0;
					fe_st        <= FE_IDLE;
				end
			end

			default:
				fe_st <= FE_IDLE;
			endcase
		end
	end

	/* --------------------------------------------------------------------
	 * Back-end coordinate converter (x + frac, y + frac) for WR lookahead
	 * -------------------------------------------------------------------- */
	wire [3:0] xy_idx = ((ws == WS_RUN) || (ws == WS_GO)) ? w_next_slot : res_ret_ptr;
	wire [14:0] xy_qx = qmeta_qx[xy_idx];
	wire [14:0] xy_qy = qmeta_qy[xy_idx];
	wire [2:0]  xy_os = qmeta_osel0[xy_idx];

	wire [2:0] ss_x_frac = !sample_sh ? 3'd4 :
		(xy_os == 3'd1) ? 3'd3 : (xy_os == 3'd2) ? 3'd7 :
		(xy_os == 3'd3) ? 3'd1 : (xy_os == 3'd4) ? 3'd5 :
		(xy_os == 3'd5) ? 3'd6 : (xy_os == 3'd6) ? 3'd2 : 3'd4;
	wire [2:0] ss_y_frac = !sample_sh ? 3'd4 :
		(xy_os == 3'd1) ? 3'd1 : (xy_os == 3'd2) ? 3'd3 :
		(xy_os == 3'd3) ? 3'd5 : (xy_os == 3'd4) ? 3'd7 :
		(xy_os == 3'd5) ? 3'd6 : (xy_os == 3'd6) ? 3'd2 : 3'd4;

	wire [31:0] x2_p [0:1];
	wire [31:0] y2_p [0:1];
	(* extract_reset = "no" *) reg [14:0] r_xl [0:1];
	(* extract_reset = "no" *) reg [14:0] r_yl [0:1];
	(* extract_reset = "no" *) reg [2:0] r_xf_s, r_yf_s;
	(* extract_reset = "no" *) reg [31:0] r_xc [0:1];
	(* extract_reset = "no" *) reg [31:0] r_yc [0:1];
	wire [3:0] xy_bo_unused;

	always @(posedge clk) begin
		r_xf_s <= ss_x_frac;
		r_yf_s <= ss_y_frac;
	end

	genvar gi_xy;
	generate
	for (gi_xy = 0; gi_xy < 2; gi_xy = gi_xy + 1) begin : g_xy_pipe
		wire [14:0] xl_w = {xy_qx[14:1], (gi_xy == 1) ? 1'b1 : xy_qx[0]};
		wire [14:0] yl_w = {xy_qy[14:1], (gi_xy == 1) ? 1'b1 : xy_qy[0]};
		always @(posedge clk) begin
			r_xl[gi_xy] <= xl_w;
			r_yl[gi_xy] <= yl_w;
		end
		atg_rx_fix2f_pipe #(.W(19), .F(0), .SIGNED(0)) u_x2 (.clk(clk), .rst_n(rst_n), .i_v({1'b0, r_xl[gi_xy], r_xf_s}), .o_f(x2_p[gi_xy]));
		atg_rx_fix2f_pipe #(.W(19), .F(0), .SIGNED(0)) u_y2 (.clk(clk), .rst_n(rst_n), .i_v({1'b0, r_yl[gi_xy], r_yf_s}), .o_f(y2_p[gi_xy]));

		wire [7:0] exp_x_m1, exp_y_m1;
		am_sub #(.W(8)) u_ex (.a(x2_p[gi_xy][30:23]), .b(8'd3), .bi(1'b0), .d(exp_x_m1), .bo(xy_bo_unused[2 * gi_xy + 0]));
		am_sub #(.W(8)) u_ey (.a(y2_p[gi_xy][30:23]), .b(8'd3), .bi(1'b0), .d(exp_y_m1), .bo(xy_bo_unused[2 * gi_xy + 1]));

		always @(posedge clk) begin
			r_xc[gi_xy] <= {x2_p[gi_xy][31], exp_x_m1, x2_p[gi_xy][22:0]};
			r_yc[gi_xy] <= {y2_p[gi_xy][31], exp_y_m1, y2_p[gi_xy][22:0]};
		end
	end
	endgenerate

	/* --------------------------------------------------------------------
	 * Back-end COPY + WR (overlapping during WS_RUN) and GO
	 * -------------------------------------------------------------------- */
	/* COPY registers */
	reg [1:0] cv;
	reg [6:0] cw;
	reg rd_done, map_done, pos_phase;
	(* shreg_extract = "no" *) reg [2:0] r_rv_q;
	(* shreg_extract = "no" *) reg [1:0] r_rv_v1, r_rv_v2, r_rv_v3;
	(* shreg_extract = "no" *) reg [6:0] r_rv_w1, r_rv_w2, r_rv_w3;
	reg [2:0] dsn;
	reg [1:0] meta_wr;
	reg r_pt_rd, r_copy_armed;
	(* extract_reset = "no" *) reg [7:0] r_pt_idx;
	(* extract_reset = "no" *) reg [6:0] r_pt_word, r_pt_w;
	(* extract_reset = "no" *) reg [1:0] r_pt_v;
	reg r_fl_pw_we;
	(* extract_reset = "no" *) reg [11:0] r_fl_pw_addr;
`ifdef CFG_HAS_STG
	(* extract_reset = "no" *) reg [3:0] r_fl_pw_wmask;
	(* extract_reset = "no" *) reg [127:0] r_fl_pw_data;
`else
	(* extract_reset = "no" *) reg [31:0] r_fl_pw_data;
`endif

	wire [6:0] cw_p4, cw1;
	wire [1:0] fc_carry_unused;
	am_add #(.W(7)) u_pt_word (.a(cw), .b(7'd4), .ci(1'b0), .s(cw_p4), .co(fc_carry_unused[0]));
	am_add #(.W(7)) u_cw1     (.a(cw), .b(7'd0), .ci(1'b1), .s(cw1),   .co(fc_carry_unused[1]));
	wire [1:0] cv1 = {cv[1] ^ cv[0], ~cv[0]};
	wire [2:0] dsn1 = {dsn[2] ^ (&dsn[1:0]), dsn[1] ^ dsn[0], ~dsn[0]};
	wire [1:0] meta_wr1 = {meta_wr[1] ^ meta_wr[0], ~meta_wr[0]};

`ifdef CFG_HAS_STG
	wire [6:0] cw_pN;
	wire cwn_co_unused;
	am_add #(.W(7)) u_cw_pN (.a(cw), .b(NPHYS[6:0]), .ci(1'b0), .s(cw_pN), .co(cwn_co_unused));
	reg [2:0]  r_pw_cnt;
	reg [127:0] r_pw_buf [0:6];
	reg [1:0]  r_pw_v;
	reg [6:0]  r_pw_w;
	reg [6:0]  r_pw_rem;
	wire [6:0] rv_rem_w, r_pw_rem_m4;
	wire rv_rem_bo, r_pw_rem_bo;
	am_sub #(.W(7)) u_rv_rem    (.a({1'b0, vc_m1}), .b({1'b0, r_rv_w3[5:0]}), .bi(1'b0), .d(rv_rem_w),    .bo(rv_rem_bo));
	am_sub #(.W(7)) u_pw_rem_m4 (.a(r_pw_rem),      .b(7'd4),                .bi(1'b0), .d(r_pw_rem_m4), .bo(r_pw_rem_bo));
	wire [6:0] r_pw_w_p4;
	wire r_pw_w_co;
	am_add #(.W(7)) u_pw_w_p4 (.a(r_rv_q[2] ? r_rv_w3 : r_pw_w), .b(7'd4), .ci(1'b0), .s(r_pw_w_p4), .co(r_pw_w_co));
	wire [2:0] r_pw_cnt_m1;
	wire pw_cnt_bo;
	am_sub #(.W(3)) u_pw_cnt_m1 (.a(r_pw_cnt), .b(3'd1), .bi(1'b0), .d(r_pw_cnt_m1), .bo(pw_cnt_bo));
	wire [6:0] rv_rem_eff = r_rv_w3[6] ? 7'd3 : (rv_rem_bo ? 7'd0 : rv_rem_w);
	wire [2:0] rv_extra_beats = (NPHYS <= 4) ? 3'd0 :
		(r_rv_w3[6] ? 3'd0 :
		((rv_rem_eff[6:2] >= ((NPHYS / 4) - 1)) ? ((NPHYS / 4) - 1) : rv_rem_eff[4:2]));
	wire rd_now  = (NPHYS <= 4) ?
		((ws == WS_RUN) && r_copy_armed && !rd_done && !c_pt_busy) :
		((ws == WS_RUN) && r_copy_armed && !rd_done && !c_pt_busy && !r_pt_rd && !(|r_rv_q[1:0]) && (r_pw_cnt <= 3'd3) && !(r_rv_q[2] && (rv_extra_beats > 3'd3)));
	wire map_we  = (ws == WS_RUN) && rd_done && !r_pt_rd && !(|r_rv_q) && (r_pw_cnt == 3'd0) && !map_done;
	wire ds_we   = (ws == WS_RUN) && map_done && ms4 && (dsn == 3'd0);
	wire meta_we = (ws == WS_RUN) && map_done && (!ms4 || (dsn != 3'd0)) && (meta_wr == 2'd0);
	wire pw_we_nxt = r_rv_q[2] || (r_pw_cnt != 3'd0) || map_we || ds_we || meta_we;
	wire [1:0] pw_v_cur = r_rv_q[2] ? r_rv_v3 : r_pw_v;
	wire [6:0] pw_w_cur = r_rv_q[2] ? r_rv_w3 : r_pw_w;
	wire [6:0] pw_rem_cur = r_rv_q[2] ? rv_rem_eff : r_pw_rem;
	wire [3:0] pw_wmask_4 = (pw_rem_cur >= 7'd3) ? 4'b1111 :
		(pw_rem_cur == 7'd2) ? 4'b0111 :
		(pw_rem_cur == 7'd1) ? 4'b0011 : 4'b0001;
	wire [3:0] pw_wmask_nxt = map_we ? 4'b0001 : ds_we ? 4'b1111 : meta_we ? 4'b0011 : pw_wmask_4;
	wire [11:0] pw_addr_nxt = map_we ? 12'hFFF : ds_we ? 12'hFF8 :
		meta_we ? 12'hF44 :
		(pw_w_cur[6] ? {4'hF, 4'd0, pw_v_cur, 2'b00} : {1'b0, 3'd0, pw_v_cur, pw_w_cur[5:0]});
	wire [127:0] dsv_mux128 = {128{!ss_en}} & dsv[127:0];
	wire [127:0] meta_data_w = {64'd0, r_vp_idx32, r_layer32};
	wire [127:0] pw_data_nxt = map_we ? 128'd0 : ds_we ? dsv_mux128 : meta_we ? meta_data_w :
		(r_rv_q[2] ? pt_rdata_w[127:0] : r_pw_buf[0]);
	wire copy_end = map_done && (!ms4 || (dsn != 3'd0)) && (meta_wr != 2'd0) && !r_fl_pw_we && (r_pw_cnt == 3'd0);
	wire unused_pt_rdata = &{1'b0, pt_rdata, r_pw_w_co, cw1, cwn_co_unused, pw_cnt_bo, r_pw_rem_bo, dsn1, meta_wr1};
`else
	wire rd_now  = (ws == WS_RUN) && r_copy_armed && !rd_done && !c_pt_busy;
	wire map_we  = (ws == WS_RUN) && rd_done && !r_pt_rd && !(|r_rv_q) && !map_done;
	wire ds_we   = (ws == WS_RUN) && map_done && ms4 && (dsn != 3'd4);
	wire meta_we = (ws == WS_RUN) && map_done && (!ms4 || (dsn == 3'd4)) && (meta_wr != 2'd2);
	wire pw_we_nxt = r_rv_q[2] || map_we || ds_we || meta_we;
	wire [11:0] pw_addr_nxt = map_we ? 12'hFFF : ds_we ? {10'h3FE, dsn[1:0]} :
		meta_we ? (meta_wr[0] ? 12'hF45 : 12'hF44) :
		(r_rv_w3[6] ? {4'hF, 4'd0, r_rv_v3, r_rv_w3[1:0]} : {1'b0, 3'd0, r_rv_v3, r_rv_w3[5:0]});
	wire [31:0] dsv_mux = {32{!ss_en}} & dsv[{dsn[1:0], 5'd0} +: 32];
	wire [31:0] meta_data_w = meta_wr[0] ? r_vp_idx32 : r_layer32;
	wire [31:0] pw_data_nxt = map_we ? 32'd0 : ds_we ? dsv_mux : meta_we ? meta_data_w : pt_rdata;
	wire copy_end = map_done && (!ms4 || (dsn == 3'd4)) && (meta_wr == 2'd2) && !r_fl_pw_we;
`endif

	assign pt_rd = r_pt_rd;
	assign pt_idx = r_pt_idx;
	assign pt_vtx = r_pt_v;
	assign pt_word = r_pt_word;
	assign pt_busy = ((ws == WS_RUN) && !rd_done) || (|r_rv_q) || r_pt_rd;
	assign fl_pw_we = r_fl_pw_we;
	assign fl_pw_addr = r_fl_pw_addr;
`ifdef CFG_HAS_STG
	assign fl_pw_wmask = r_fl_pw_wmask;
`endif
	assign fl_pw_data = r_fl_pw_data;

	/* WR pipeline: W0 (LUTRAM addr) -> W1 (registered LUTRAM data) -> fl_* output */
	reg r_nreg_m1_cent;
	wire [3:0] nreg_m1 = r_nreg_m1_cent ? 4'd9 : 4'd6;

	reg r_w0_v, r_w1_v, wr_gen_done;
	reg [2:0] r_w0_qi, r_w1_qi;
	reg [1:0] r_w0_wl, r_w1_wl;
	reg [3:0] r_w0_wr, r_w1_wr;
	(* extract_reset = "no" *) reg [31:0] cur_xc [0:1];
	(* extract_reset = "no" *) reg [31:0] cur_yc [0:1];
	(* extract_reset = "no" *) reg [15:0] cur_scov, r_w1_scov;
	(* extract_reset = "no" *) reg cur_needc, r_w1_needc;
	(* extract_reset = "no" *) reg [31:0] w_qbc_acc;

	wire [3:0] w0_wr1 = {
		r_w0_wr[3] ^ (&r_w0_wr[2:0]),
		r_w0_wr[2] ^ (&r_w0_wr[1:0]),
		r_w0_wr[1] ^ r_w0_wr[0],
		~r_w0_wr[0]
	};
	wire [1:0] w0_wl1 = {r_w0_wl[1] ^ r_w0_wl[0], ~r_w0_wl[0]};
	wire [2:0] w0_qi1 = {r_w0_qi[2] ^ (&r_w0_qi[1:0]), r_w0_qi[1] ^ r_w0_qi[0], ~r_w0_qi[0]};
	wire [3:0] w_base_p1 = {w_base[3] ^ (&w_base[2:0]), w_base[2] ^ (&w_base[1:0]), w_base[1] ^ w_base[0], ~w_base[0]};
	wire [3:0] w_next_slot1 = {
		w_next_slot[3] ^ (&w_next_slot[2:0]),
		w_next_slot[2] ^ (&w_next_slot[1:0]),
		w_next_slot[1] ^ w_next_slot[0],
		~w_next_slot[0]
	};
	wire [1:0] w0_wr1_rd_word =
		(w0_wr1 == 4'd7) ? 2'd0 :
		(w0_wr1 == 4'd8) ? 2'd1 :
		(w0_wr1 == 4'd9) ? 2'd2 : w0_wr1[1:0];

	wire [15:0] qmeta_scov_base = qmeta_scov[w_base];
	wire [15:0] qmeta_scov_next = qmeta_scov[w_next_slot];
	wire [3:0] qbc4_base = {
		|qmeta_scov_base[15:12], |qmeta_scov_base[11:8],
		|qmeta_scov_base[7:4],   |qmeta_scov_base[3:0]
	};
	wire [3:0] qbc4_next = {
		|qmeta_scov_next[15:12], |qmeta_scov_next[11:8],
		|qmeta_scov_next[7:4],   |qmeta_scov_next[3:0]
	};

	wire [31:0] res_lane_w  = r_res_rd[r_w1_wl];
	wire [31:0] cres_lane_w = (ENABLE_MSAA != 0) ? r_cres_rd[r_w1_wl] : res_lane_w;
	wire [31:0] c_or_b_w    = ((ENABLE_MSAA != 0) && r_w1_needc) ? cres_lane_w : res_lane_w;
	wire [31:0] xc_lane_w   = r_w1_wl[0] ? cur_xc[1] : cur_xc[0];
	wire [31:0] yc_lane_w   = r_w1_wl[1] ? cur_yc[1] : cur_yc[0];
	wire [3:0]  scov_lane_w = r_w1_scov[{r_w1_wl, 2'b00} +: 4];
	reg [31:0] fl_data_comb;
	always @(*) begin
		case (r_w1_wr)
		4'd0, 4'd1, 4'd2, 4'd3: fl_data_comb = res_lane_w;
		4'd4: fl_data_comb = xc_lane_w;
		4'd5: fl_data_comb = yc_lane_w;
		4'd6: fl_data_comb = {28'd0, scov_lane_w};
		default: fl_data_comb = c_or_b_w;
		endcase
	end

`ifdef CFG_HAS_STG
	wire [31:0] fl_data_q [0:3];
	genvar gfq;
	generate
	for (gfq = 0; gfq < 4; gfq = gfq + 1) begin : g_fl_q
		wire [31:0] res_q  = r_res_rd[gfq];
		wire [31:0] cres_q = (ENABLE_MSAA != 0) ? r_cres_rd[gfq] : res_q;
		wire [31:0] cb_q   = ((ENABLE_MSAA != 0) && r_w1_needc) ? cres_q : res_q;
		wire [31:0] xc_q   = gfq[0] ? cur_xc[1] : cur_xc[0];
		wire [31:0] yc_q   = gfq[1] ? cur_yc[1] : cur_yc[0];
		wire [3:0]  sc_q   = r_w1_scov[gfq*4 +: 4];
		reg  [31:0] d_q;
		always @(*) begin
			case (r_w1_wr)
			4'd0, 4'd1, 4'd2, 4'd3: d_q = res_q;
			4'd4: d_q = xc_q;
			4'd5: d_q = yc_q;
			4'd6: d_q = {28'd0, sc_q};
			default: d_q = cb_q;
			endcase
		end
		assign fl_data_q[gfq] = d_q;
	end
	endgenerate
`endif

	reg r_fl_we;
	reg r_fl_we_int;
	(* extract_reset = "no" *) reg [5:0] r_fl_reg;
	(* extract_reset = "no" *) reg [4:0] r_fl_lane;
`ifdef CFG_HAS_STG
	(* extract_reset = "no" *) reg [NPHYS-1:0] r_fl_lmask;
	(* extract_reset = "no" *) reg [BEAT_W-1:0] r_fl_data;
`else
	(* extract_reset = "no" *) reg [31:0] r_fl_data;
`endif

	reg fl_req_r;
	reg fl_gnt_r;
	reg r_fl_go;
	(* extract_reset = "no" *) reg [15:0] r_sq_seq;
	(* extract_reset = "no" *) reg r_front;
	(* extract_reset = "no" *) reg [31:0] r_qbc;

	assign fl_req  = fl_req_r && !sess_abort;
	assign fl_we   = r_fl_we;
	assign fl_reg  = r_fl_reg;
	assign fl_lane = r_fl_lane;
`ifdef CFG_HAS_STG
	assign fl_lmask = r_fl_lmask;
`endif
	assign fl_data = r_fl_data;
	assign fl_go   = r_fl_go && !sess_abort;
	assign sq_req  = r_fl_go && !sess_abort;

	reg [31:0] qmask;
	integer km;
	always @(*)
		for (km = 0; km < 8; km = km + 1)
			qmask[4 * km +: 4] = {4{km < w_cnt}};
	assign fl_mask = qmask;
	assign fl_info = {3'd0, r_prim_id[31:0], r_layer32[11:0], r_front, r_sq_seq[15:0], r_qbc[31:0]};

	assign busy = (qf_mem_cnt != 5'd0) || qf_head_v ||
		(fe_st != FE_IDLE) || rw_active ||
		(res_used != 5'd0) || (grp_count != 3'd0) || (open_cnt != 4'd0) ||
		(ws != WS_IDLE) || r_fl_we_int || r_fl_pw_we || (|r_rv_q) || r_pt_rd || r_fl_go;

`ifdef CFG_HAS_STG
	wire w0_quad_last = r_w0_v && (r_w0_wr == nreg_m1);
`else
	wire w0_quad_last = r_w0_v && (r_w0_wr == nreg_m1) && (r_w0_wl == 2'd3);
`endif
	wire w0_next_quad = (ws == WS_RUN) && w0_quad_last && (r_w0_qi != w_cnt_m1);
	wire wr_pipe_empty = wr_gen_done && !r_w0_v && !r_w1_v;

	/* Back-end value registers (no reset) */
	always @(posedge clk) begin
		r_rv_v1 <= r_pt_v;
		r_rv_v2 <= r_rv_v1;
		r_rv_v3 <= r_rv_v2;
		r_rv_w1 <= r_pt_w;
		r_rv_w2 <= r_rv_w1;
		r_rv_w3 <= r_rv_w2;
		r_fl_pw_addr <= pw_addr_nxt;
`ifdef CFG_HAS_STG
		r_fl_pw_wmask <= pw_wmask_nxt;
`endif
		r_fl_pw_data <= pw_data_nxt;
		if (rd_now) begin
			r_pt_idx  <= ent[8 * cv +: 8];
			r_pt_word <= pos_phase ? {5'd0, cw[1:0]} : cw_p4;
			r_pt_v    <= cv;
			r_pt_w    <= {pos_phase, cw[5:0]};
		end

		r_w1_qi    <= r_w0_qi;
		r_w1_wl    <= r_w0_wl;
		r_w1_wr    <= r_w0_wr;
		r_w1_scov  <= cur_scov;
		r_w1_needc <= cur_needc;

		r_fl_reg  <= {2'd0, r_w1_wr};
		r_fl_lane <= {r_w1_qi, r_w1_wl};
`ifdef CFG_HAS_STG
		begin : b_fl_pack
			integer bl;
			for (bl = 0; bl < NPHYS; bl = bl + 1) begin
				r_fl_data[bl*32 +: 32] <= fl_data_q[bl[1:0]];
				r_fl_lmask[bl] <= (NPHYS <= 4) ? 1'b1 :
					(({27'd0, r_w1_qi, 2'b00} % NPHYS) == (bl & ~(32'd3)));
			end
		end
`else
		r_fl_data <= fl_data_comb;
`endif

		if (grp_claim_en) begin
			w_base   <= head_base;
			w_cnt    <= head_cnt;
			w_cnt_m1 <= head_cnt_m1;
		end

		if ((ws == WS_ALLOC) && fl_gnt_r) begin
			cur_xc[0]   <= r_xc[0];
			cur_xc[1]   <= r_xc[1];
			cur_yc[0]   <= r_yc[0];
			cur_yc[1]   <= r_yc[1];
			cur_scov    <= qmeta_scov_base;
			cur_needc   <= qmeta_needc[w_base];
			w_qbc_acc   <= {28'd0, qbc4_base};
			w_next_slot <= w_base_p1;
			r_rd_slot   <= w_base;
			r_rd_word   <= 2'd0;
		end else if (w0_next_quad) begin
			cur_xc[0]   <= r_xc[0];
			cur_xc[1]   <= r_xc[1];
			cur_yc[0]   <= r_yc[0];
			cur_yc[1]   <= r_yc[1];
			cur_scov    <= qmeta_scov_next;
			cur_needc   <= qmeta_needc[w_next_slot];
			w_qbc_acc[{w0_qi1, 2'b00} +: 4] <= qbc4_next;
			w_next_slot <= w_next_slot1;
			r_rd_slot   <= w_next_slot;
			r_rd_word   <= 2'd0;
		end else if ((ws == WS_RUN) && r_w0_v) begin
			if (r_w0_wr == nreg_m1)
				r_rd_word <= 2'd0;
			else
				r_rd_word <= w0_wr1_rd_word;
		end

		if ((ws == WS_GO) && !go_seq_done && !r_fl_we_int) begin
			r_sq_seq <= sq_seq;
			r_qbc    <= w_qbc_acc;
			r_front  <= front;
		end
	end

	/* Back-end control / FSM / valid registers (reset) */
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			ws <= WS_IDLE;
			res_ret_ptr <= 4'd0;
			fl_req_r <= 1'b0;
			fl_gnt_r <= 1'b0;
			r_fl_go <= 1'b0;
			go_seq_done <= 1'b0;
			r_fl_we <= 1'b0;
			r_fl_we_int <= 1'b0;
			r_fl_pw_we <= 1'b0;
			r_rv_q <= 3'd0;
			r_pt_rd <= 1'b0;
			r_copy_armed <= 1'b0;
			cv <= 2'd0;
			cw <= 7'd0;
			pos_phase <= 1'b0;
			rd_done <= 1'b0;
			map_done <= 1'b0;
			dsn <= 3'd0;
			meta_wr <= 2'd0;
			r_nreg_m1_cent <= 1'b0;
			r_w0_v <= 1'b0;
			r_w1_v <= 1'b0;
			wr_gen_done <= 1'b0;
			r_w0_qi <= 3'd0;
			r_w0_wl <= 2'd0;
			r_w0_wr <= 4'd0;
`ifdef CFG_HAS_STG
			r_pw_cnt <= 3'd0;
			r_pw_v <= 2'd0;
			r_pw_w <= 7'd0;
			r_pw_rem <= 7'd0;
`endif
		end else if (sess_abort) begin
			ws <= WS_IDLE;
			res_ret_ptr <= 4'd0;
			fl_req_r <= 1'b0;
			fl_gnt_r <= 1'b0;
			r_fl_go <= 1'b0;
			go_seq_done <= 1'b0;
			r_fl_we <= 1'b0;
			r_fl_we_int <= 1'b0;
			r_fl_pw_we <= 1'b0;
			r_rv_q <= 3'd0;
			r_pt_rd <= 1'b0;
			r_copy_armed <= 1'b0;
			rd_done <= 1'b0;
			map_done <= 1'b0;
			dsn <= 3'd0;
			meta_wr <= 2'd0;
			r_w0_v <= 1'b0;
			r_w1_v <= 1'b0;
			wr_gen_done <= 1'b0;
`ifdef CFG_HAS_STG
			r_pw_cnt <= 3'd0;
`endif
		end else begin
			r_rv_q <= {r_rv_q[1:0], r_pt_rd};
			fl_gnt_r <= fl_gnt;
			r_fl_pw_we <= pw_we_nxt;
			r_pt_rd <= 1'b0;
			r_nreg_m1_cent <= cent;
			r_w1_v <= r_w0_v;
			r_fl_we <= r_w1_v;
			r_fl_we_int <= r_w1_v;

			case (ws)
			WS_IDLE: begin
				if (grp_claim_en) begin
					fl_req_r <= 1'b1;
					ws <= WS_ALLOC;
				end
			end

			WS_ALLOC: begin
				if (fl_gnt_r) begin
					fl_req_r <= 1'b0;
					cv <= 2'd0;
					cw <= 7'd0;
					pos_phase <= 1'b1;
					rd_done <= 1'b0;
					map_done <= 1'b0;
					dsn <= 3'd0;
					meta_wr <= 2'd0;
					r_copy_armed <= 1'b0;
					r_w0_v <= 1'b1;
					r_w0_qi <= 3'd0;
					r_w0_wl <= 2'd0;
					r_w0_wr <= 4'd0;
					wr_gen_done <= 1'b0;
					ws <= WS_RUN;
				end
			end

			WS_RUN: begin
				/* COPY engine */
				r_copy_armed <= 1'b1;
`ifdef CFG_HAS_STG
				if (NPHYS > 4) begin
					if (r_rv_q[2]) begin
						integer kpb;
						r_pw_cnt <= rv_extra_beats;
						r_pw_v <= r_rv_v3;
						r_pw_w <= r_pw_w_p4;
						r_pw_rem <= rv_rem_eff - 7'd4;
						for (kpb = 0; kpb < 7; kpb = kpb + 1)
							if ((kpb + 1) < (NPHYS / 4))
								r_pw_buf[kpb] <= pt_rdata_w[(kpb + 1) * 128 +: 128];
					end else if (r_pw_cnt != 3'd0) begin
						integer kpb;
						r_pw_cnt <= r_pw_cnt_m1;
						r_pw_w <= r_pw_w_p4;
						r_pw_rem <= r_pw_rem_m4;
						for (kpb = 0; kpb < 6; kpb = kpb + 1)
							r_pw_buf[kpb] <= r_pw_buf[kpb + 1];
					end
				end
				if (rd_now) begin
					r_pt_rd <= 1'b1;
					if (pos_phase ? 1'b1 : (cw_pN > {1'b0, vc_m1})) begin
						cw <= 7'd0;
						if (cv == 2'd2) begin
							cv <= 2'd0;
							if (pos_phase) begin
								pos_phase <= 1'b0;
								if (vc == 7'd0)
									rd_done <= 1'b1;
							end else begin
								rd_done <= 1'b1;
							end
						end else begin
							cv <= cv1;
						end
					end else begin
						cw <= cw_pN;
					end
				end
`else
				if (rd_now) begin
					r_pt_rd <= 1'b1;
					if (pos_phase ? (cw == 7'd3) : (cw == vc_m1)) begin
						cw <= 7'd0;
						if (cv == 2'd2) begin
							cv <= 2'd0;
							if (pos_phase) begin
								pos_phase <= 1'b0;
								if (vc == 7'd0)
									rd_done <= 1'b1;
							end else begin
								rd_done <= 1'b1;
							end
						end else begin
							cv <= cv1;
						end
					end else begin
						cw <= cw1;
					end
				end
`endif
				if (map_we)
					map_done <= 1'b1;
				if (ds_we)
					dsn <= dsn1;
				if (meta_we)
					meta_wr <= meta_wr1;

				/* WR engine (runs concurrently with COPY) */
				if (r_w0_v) begin
`ifdef CFG_HAS_STG
					if (r_w0_wr == nreg_m1) begin
						r_w0_wr <= 4'd0;
						r_w0_wl <= 2'd0;
						if (r_w0_qi == w_cnt_m1) begin
							r_w0_v <= 1'b0;
							wr_gen_done <= 1'b1;
						end else begin
							r_w0_qi <= w0_qi1;
						end
					end else begin
						r_w0_wr <= w0_wr1;
					end
`else
					if (r_w0_wr == nreg_m1) begin
						r_w0_wr <= 4'd0;
						if (r_w0_wl == 2'd3) begin
							r_w0_wl <= 2'd0;
							if (r_w0_qi == w_cnt_m1) begin
								r_w0_v <= 1'b0;
								wr_gen_done <= 1'b1;
							end else begin
								r_w0_qi <= w0_qi1;
							end
						end else begin
							r_w0_wl <= w0_wl1;
						end
					end else begin
						r_w0_wr <= w0_wr1;
					end
`endif
				end

				if (copy_end && wr_pipe_empty) begin
					go_seq_done <= 1'b0;
					r_fl_go <= 1'b0;
					ws <= WS_GO;
				end
			end

			default: begin /* WS_GO */
				if (go_seq_done) begin
					r_fl_go <= 1'b0;
					go_seq_done <= 1'b0;
					res_ret_ptr <= w_next_slot;
					ws <= WS_IDLE;
				end else if (!r_fl_we_int) begin
					r_fl_go <= 1'b1;
					go_seq_done <= 1'b1;
				end
			end
			endcase
		end
	end

	wire unused_ok = &{1'b0,
		t_tri[767:765], t_tri[762:760], t_tri[351:320], t_tri[287:0],
		b_busy, qf_cnt_co_unused, res_cnt_co_unused, grp_cnt_bo_unused,
		head_cnt_m1_bo_unused, fc_carry_unused, xy_bo_unused,
		st_vc_m1_bo_unused, eds_zc_co_unused, r_cres_rd[0], r_cres_rd[1], r_cres_rd[2], r_cres_rd[3]};
endmodule

`default_nettype wire
