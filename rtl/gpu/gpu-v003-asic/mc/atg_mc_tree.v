/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_tree: Memory Controller Flat Crossbar & QoS Arbiter (ws001-p028).
 *
 * Replaces the multi-hop binary tree of atg_rt routers with a 2-stage flat
 * matrix crossbar and QoS priority arbiter, reducing roundtrip latency from
 * 8 cycles to 2 cycles.
 *
 * QoS Priorities:
 *   - Priority Level 1 (Strict Priority): Clients with HIGH_MASK (e.g. DC).
 *   - Priority Level 0 (Fair Round Robin): 3D/compute clients (SU, TU, ROP, VF, BLT).
 *
 * Multi-flit packet atomicity:
 *   - Arbiter locks to the winning client until its last flit (grant_last) completes.
 *
 * Channel Splitting:
 *   - When HAS_ROOT != 0 && ROOT_SPLIT != 0, ROOT_CLIENT has a dedicated channel
 *     to the root (s_req_*, s_rsp_*), while the remaining NCLIENT-1 clients are
 *     arbitrated through the flat crossbar to r_req_*, r_rsp_*.
 *   - When ROOT_SPLIT == 0, all NCLIENT clients are arbitrated through the flat
 *     crossbar to r_req_*, r_rsp_*, and s_req_* is held idle.
 *
 * Latency:
 *   - Request path: 1 cycle (via am_skid register slice).
 *   - Response path: 1 cycle (via registered demux slice).
 *   - Total roundtrip latency: 2 cycles.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_tree #(
	parameter NCLIENT = 2,
	parameter [NCLIENT-1:0] HIGH_MASK = {NCLIENT{1'b0}},
	parameter HAS_ROOT = 0,	/* 1: ROOT_CLIENT sits next to the root */
	parameter ROOT_SPLIT = 0,	/* 1: ROOT_CLIENT has its own channel to the root (s_*) */
	parameter ROOT_KEEP = 0,	/* 1 (with ROOT_SPLIT): flush leaves ROOT_CLIENT's leaf alone */
	parameter ROOT_CLIENT = 0,
	parameter TREE_L = 1,	/* clog2(NCLIENT - HAS_ROOT) */
	parameter RW = 1,	/* route bits: max(1, TREE_L + HAS_ROOT) */
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter VRAM_AW = 32,
	parameter [ADDR_W-1:0] VRAM_BASE = {ADDR_W{1'b0}}
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire [NCLIENT-1:0] hold,	/* per client: start no new packet (quiesce) */

	/* The clients (packed, client 0 in the low bits). */
	input wire [NCLIENT-1:0] c_req_valid,
	output wire [NCLIENT-1:0] c_req_ready,
	input wire [NCLIENT-1:0] c_req_write,
	input wire [NCLIENT*(ADDR_W-LINE_SHIFT)-1:0] c_req_line,
	input wire [NCLIENT*LINE_BYTES-1:0] c_req_be,
	input wire [NCLIENT*LINE_BYTES*8-1:0] c_req_wdata,
	input wire [NCLIENT*8-1:0] c_req_tag,
	input wire [NCLIENT-1:0] c_req_chk,
	input wire [NCLIENT-1:0] c_req_tbl,
	input wire [NCLIENT*6-1:0] c_req_slot,
	input wire [NCLIENT-1:0] c_req_nocache,
	input wire [NCLIENT-1:0] c_req_prot,
	output wire [NCLIENT-1:0] c_rsp_valid,
	output wire [NCLIENT-1:0] c_rsp_write,
	output wire [NCLIENT*8-1:0] c_rsp_tag,
	output wire [NCLIENT*LINE_BYTES*8-1:0] c_rsp_rdata,
	output wire [NCLIENT-1:0] c_rsp_error,
	output wire [NCLIENT-1:0] rsp_nocache,

	/* The root. */
	output wire r_req_valid,
	input wire r_req_ready,
	output wire [LINE_BYTES*8-1:0] r_req_data,
	output wire r_req_last,
	input wire r_rsp_valid,
	output wire r_rsp_ready,
	input wire [LINE_BYTES*8+10+RW:0] r_rsp_data,

	/* ROOT_CLIENT's own channel (ROOT_SPLIT; its responses always taken). */
	output wire s_req_valid,
	input wire s_req_ready,
	output wire [LINE_BYTES*8-1:0] s_req_data,
	output wire s_req_last,
	input wire s_rsp_valid,
	input wire [LINE_BYTES*8+10+RW:0] s_rsp_data,

	output wire rsp_idle	/* no response flit in crossbar */
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam FW = LB;
	localparam RFW = LB + 10 + RW + 1;
	localparam SPLIT_ROOT = (HAS_ROOT != 0 && ROOT_SPLIT != 0) ? 1 : 0;
	localparam NX = SPLIT_ROOT ? (NCLIENT - 1) : NCLIENT;
	localparam CW = (NX > 1) ? $clog2(NX) : 1;

	/* The route of client c_idx */
	function [RW-1:0] client_route;
		input integer c_idx;
		integer jj, l;
		begin
			client_route = {RW{1'b0}};
			if (HAS_ROOT != 0 && c_idx == ROOT_CLIENT) begin
				client_route = {RW{1'b0}};
			end else begin
				if (HAS_ROOT != 0) begin
					client_route[0] = 1'b1;
					jj = (c_idx > ROOT_CLIENT) ? (c_idx - 1) : c_idx;
				end else begin
					jj = c_idx;
				end
				for (l = 0; l < TREE_L; l = l + 1)
					client_route[l + HAS_ROOT] = ((jj >> (TREE_L - 1 - l)) & 1) != 0;
			end
		end
	endfunction

	/* Crossbar leaf signals */
	wire [NX-1:0] leaf_req_valid;
	wire [NX-1:0] leaf_req_valid_b;
	wire [NX-1:0] leaf_req_valid_c;
	wire [NX-1:0] leaf_req_ready;
	wire [NX*FW-1:0] leaf_req_data;
	wire [NX-1:0] leaf_req_last;
	wire [NX-1:0] leaf_rsp_valid;
	wire [NX-1:0] leaf_rsp_ready;
	wire [NX*RFW-1:0] leaf_rsp_data;

	/* ASIC flush distribution tree (PORT_IN flush FO <= 8 even at NCLIENT=16) */
	localparam integer N_LSK = 4;
	localparam integer N_RSK = 4;
	localparam integer N_FL_HALF = (N_LSK * NX) / 2;
	(* keep = "true", dont_touch = "true" *) reg [5:0] flush_q0;
	(* keep = "true", dont_touch = "true" *) reg [NCLIENT-1:0] flush_cross_q;
	(* keep = "true", dont_touch = "true" *) reg [N_LSK*NX-1:0] flush_leaf_q;
	(* keep = "true", dont_touch = "true" *) reg [3:0]         flush_mid_q, flush_mid_leaf_q;
	(* keep = "true", dont_touch = "true" *) reg [N_RSK-1:0]   flush_req_sk_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			flush_q0         <= 6'd0;
			flush_cross_q    <= {NCLIENT{1'b0}};
			flush_leaf_q     <= {(N_LSK*NX){1'b0}};
			flush_mid_q      <= 4'd0;
			flush_mid_leaf_q <= 4'd0;
			flush_req_sk_q   <= {N_RSK{1'b0}};
		end else begin
			flush_q0         <= {6{flush}};
			flush_cross_q    <= {NCLIENT{flush_q0[0]}};
			flush_leaf_q[N_FL_HALF-1:0] <= {N_FL_HALF{flush_q0[1]}};
			flush_leaf_q[N_LSK*NX-1:N_FL_HALF] <= {(N_LSK*NX - N_FL_HALF){flush_q0[5]}};
			flush_mid_q      <= {4{flush_q0[2]}};
			flush_req_sk_q   <= {N_RSK{flush_q0[3]}};
			flush_mid_leaf_q <= {4{flush_q0[4]}};
		end
	end

	genvar c;
	generate
	for (c = 0; c < NCLIENT; c = c + 1) begin : g_client
		localparam [7:0] C8 = c[7:0];
		if (SPLIT_ROOT && c == ROOT_CLIENT) begin : g_split_leaf
			wire rc_rsp_ready_unused;
			atg_mc_amb2rt #(
				.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE), .RW(RW), .ROUTE(client_route(c)),
				.CLIENT(C8), .CLIENT_HI(4'd0), .PRIO(HIGH_MASK[c] ? 1 : 0)
			) leaf_split (
`ifdef MUT_MC_NOKEEP
				.clk(clk), .rst_n(rst_n), .flush(flush_cross_q[c]), .hold(hold[c]),
`else
				.clk(clk), .rst_n(rst_n), .flush(flush_cross_q[c] && !(ROOT_KEEP != 0)),
				.hold(hold[c]),
`endif
				.req_valid(c_req_valid[c]), .req_ready(c_req_ready[c]),
				.req_write(c_req_write[c]), .req_line(c_req_line[c*LA_W +: LA_W]),
				.req_be(c_req_be[c*LINE_BYTES +: LINE_BYTES]),
				.req_wdata(c_req_wdata[c*LB +: LB]), .req_tag(c_req_tag[c*8 +: 8]),
				.req_chk(c_req_chk[c]), .req_tbl(c_req_tbl[c]),
				.req_slot(c_req_slot[c*6 +: 6]),
				.req_session(4'd0), .req_exec_type(2'd0),
				.req_nocache(c_req_nocache[c]), .req_prot(c_req_prot[c]),
				.rsp_valid(c_rsp_valid[c]), .rsp_write(c_rsp_write[c]),
				.rsp_tag(c_rsp_tag[c*8 +: 8]), .rsp_rdata(c_rsp_rdata[c*LB +: LB]),
				.rsp_error(c_rsp_error[c]), .rsp_nocache(rsp_nocache[c]),
				.t_req_valid(s_req_valid), .t_req_ready(s_req_ready),
				.t_req_data(s_req_data), .t_req_last(s_req_last),
				.t_rsp_valid(s_rsp_valid), .t_rsp_ready(rc_rsp_ready_unused),
				.t_rsp_data(s_rsp_data)
			);
			wire unused_rc_rdy = rc_rsp_ready_unused;
		end else begin : g_cross_leaf
			localparam J = (SPLIT_ROOT && c > ROOT_CLIENT) ? (c - 1) : c;
			wire pre_req_valid, pre_req_ready, pre_req_last;
			wire [FW-1:0] pre_req_data;
			atg_mc_amb2rt #(
				.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE), .RW(RW), .ROUTE(client_route(c)),
				.CLIENT(C8), .CLIENT_HI(4'd0), .PRIO(HIGH_MASK[c] ? 1 : 0)
			) leaf_cross (
				.clk(clk), .rst_n(rst_n), .flush(flush_cross_q[c]), .hold(hold[c]),
				.req_valid(c_req_valid[c]), .req_ready(c_req_ready[c]),
				.req_write(c_req_write[c]), .req_line(c_req_line[c*LA_W +: LA_W]),
				.req_be(c_req_be[c*LINE_BYTES +: LINE_BYTES]),
				.req_wdata(c_req_wdata[c*LB +: LB]), .req_tag(c_req_tag[c*8 +: 8]),
				.req_chk(c_req_chk[c]), .req_tbl(c_req_tbl[c]),
				.req_slot(c_req_slot[c*6 +: 6]),
				.req_session(4'd0), .req_exec_type(2'd0),
				.req_nocache(c_req_nocache[c]), .req_prot(c_req_prot[c]),
				.rsp_valid(c_rsp_valid[c]), .rsp_write(c_rsp_write[c]),
				.rsp_tag(c_rsp_tag[c*8 +: 8]), .rsp_rdata(c_rsp_rdata[c*LB +: LB]),
				.rsp_error(c_rsp_error[c]), .rsp_nocache(rsp_nocache[c]),
				.t_req_valid(pre_req_valid), .t_req_ready(pre_req_ready),
				.t_req_data(pre_req_data), .t_req_last(pre_req_last),
				.t_rsp_valid(leaf_rsp_valid[J]), .t_rsp_ready(leaf_rsp_ready[J]),
				.t_rsp_data(leaf_rsp_data[J*RFW +: RFW])
			);
			/* Multi-lane leaf skid (WIDTH <= 65 -> N_GRP <= 6, zero FO > 16) */
			localparam integer LSK_W = (FW + 1 + N_LSK - 1) / N_LSK;
			wire [FW:0] pre_req_vec = {pre_req_last, pre_req_data};
			wire [FW:0] leaf_req_vec;
			wire [N_LSK-1:0] leaf_sk_v, pre_sk_r;
			assign pre_req_ready = pre_sk_r[0];
			assign leaf_req_valid[J] = leaf_sk_v[0];
			assign leaf_req_valid_b[J] = leaf_sk_v[1];
			assign leaf_req_valid_c[J] = leaf_sk_v[2];
			assign leaf_req_last[J] = leaf_req_vec[FW];
			assign leaf_req_data[J*FW +: FW] = leaf_req_vec[FW-1:0];
			genvar gls;
			for (gls = 0; gls < N_LSK; gls = gls + 1) begin : g_lsk
				localparam integer LB0 = gls * LSK_W;
				localparam integer LBW = (LB0 + LSK_W <= FW + 1) ? LSK_W : (FW + 1 - LB0);
				atg_mc_skid #(.WIDTH(LBW), .RST_DATA(0)) u_leaf_skid (
					.clk(clk), .rst_n(rst_n), .flush(flush_leaf_q[N_LSK*J + gls]),
					.in_valid(pre_req_valid), .in_ready(pre_sk_r[gls]), .in_ready_b(), .in_ready_c(),
					.in_data(pre_req_vec[LB0 +: LBW]),
					.out_valid(leaf_sk_v[gls]), .out_valid_b(), .out_ready(leaf_req_ready[J]),
					.out_data(leaf_req_vec[LB0 +: LBW])
				);
			end
			wire unused_lsk = &{1'b0, leaf_sk_v[N_LSK-1:3], pre_sk_r[N_LSK-1:1]};
		end
	end
	endgenerate

	generate
	if (!SPLIT_ROOT) begin : g_no_split
		assign s_req_valid = 1'b0;
		assign s_req_data = {FW{1'b0}};
		assign s_req_last = 1'b0;
		wire unused_split_inputs = &{1'b0, s_req_ready, s_rsp_valid, s_rsp_data};
	end
	endgenerate

	/*
	 * QoS Priority Arbitration across the NX crossbar clients
	 * Level 1: Strict Priority (HIGH_MASK)
	 * Level 0: Fair Round Robin (normal 3D/compute clients)
	 */
	wire [NX-1:0] prio_req;
	wire [NX-1:0] norm_req;

	genvar j;
	generate
	for (j = 0; j < NX; j = j + 1) begin : g_prio_split
		localparam C = (SPLIT_ROOT && j >= ROOT_CLIENT) ? (j + 1) : j;
		assign prio_req[j] = leaf_req_valid[j] && (HIGH_MASK[C] != 0);
		assign norm_req[j] = leaf_req_valid[j] && (HIGH_MASK[C] == 0);
	end
	endgenerate

	wire skid_in_ready;
	wire [3:0] skid_in_ready_g;
	wire [FW-1:0] grant_data;
	wire grant_v;
	wire grant_last;

	generate
	if (NX == 1) begin : g_arb_nx1
		assign grant_v           = leaf_req_valid[0];
		assign grant_last        = leaf_req_last[0];
		assign grant_data        = leaf_req_data[FW-1:0];
		assign leaf_req_ready[0] = skid_in_ready;
	end else begin : g_arb_nxn
		/* 4 replicated mid-groups x 8 leaf slices (SL_W = 8 -> FO <= 12, depth <= 11) */
		localparam integer N_MID = 4;
		localparam integer SL_PER_MID = 8;
		localparam integer SL_W = (FW + (N_MID * SL_PER_MID) - 1) / (N_MID * SL_PER_MID);

		wire [N_MID-1:0] gv_gm, gl_gm;
		genvar gm, glf, gs;
		for (gm = 0; gm < N_MID; gm = gm + 1) begin : g_mid
			(* keep = "true", dont_touch = "true" *) reg locked_m, locked_ma, locked_mb;
			(* keep = "true", dont_touch = "true" *) reg [NX-1:0] locked_oh_m, locked_oh_mb, rr_ge_m;
			(* keep = "true", dont_touch = "true" *) reg [3:0] flush_leaf_g;
			(* keep = "true", dont_touch = "true" *) reg flush_mid_self;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					flush_leaf_g   <= 4'd0;
					flush_mid_self <= 1'b0;
				end else begin
					flush_leaf_g   <= {4{flush_mid_leaf_q[gm]}};
					flush_mid_self <= flush_mid_q[gm];
				end
			end

			wire rdy_m = skid_in_ready_g[gm];
			wire [NX-1:0] norm_hi_m = norm_req & rr_ge_m;
			wire [NX-1:0] prio_1h_m, norm_hi_1h_m, norm_lo_1h_m;
			for (gs = 0; gs < NX; gs = gs + 1) begin : g_arb_1h
				if (gs == 0) begin : g_j0
					assign prio_1h_m[0]    = prio_req[0];
					assign norm_hi_1h_m[0] = norm_hi_m[0];
					assign norm_lo_1h_m[0] = norm_req[0];
				end else begin : g_jn
					assign prio_1h_m[gs]    = prio_req[gs]    && !(|prio_req[gs-1:0]);
					assign norm_hi_1h_m[gs] = norm_hi_m[gs]   && !(|norm_hi_m[gs-1:0]);
					assign norm_lo_1h_m[gs] = norm_req[gs]    && !(|norm_req[gs-1:0]);
				end
			end

			wire has_prio_m    = |prio_req;
			wire has_norm_hi_m = |norm_hi_m;
			wire has_norm_lo_m = |norm_req;

			wire sel_prio_m = has_prio_m;
			wire sel_hi_m   = !has_prio_m;
			wire sel_lo_m   = !has_prio_m && !has_norm_hi_m;
			wire [NX-1:0] new_oh_m    = ({NX{sel_prio_m}} & prio_1h_m) |
			                            ({NX{sel_hi_m}}   & norm_hi_1h_m) |
			                            ({NX{sel_lo_m}}   & norm_lo_1h_m);
			wire [NX-1:0] grant_oh_m  = locked_m ? locked_oh_m  : new_oh_m;
			wire [NX-1:0] grant_oh_mb = locked_m ? locked_oh_mb : new_oh_m;
			wire [NX-1:0] mid_lv = (gm < 2) ? leaf_req_valid_b : leaf_req_valid_c;
			wire grant_v_m    = locked_m  ? (|(locked_oh_m  & mid_lv)) : (has_prio_m || has_norm_lo_m);
			wire grant_v_la   = locked_ma ? (|(locked_oh_m  & mid_lv)) : (has_prio_m || has_norm_lo_m);
			wire grant_v_lb   = locked_mb ? (|(locked_oh_mb & mid_lv)) : (has_prio_m || has_norm_lo_m);
			wire grant_last_m = |(grant_oh_m & leaf_req_last);
			wire grant_last_b = |(grant_oh_mb & leaf_req_last);
			wire skid_fire_m  = grant_v_m  && rdy_m;
			wire skid_fire_l0 = grant_v_la && rdy_m;
			wire skid_fire_l1 = grant_v_lb && rdy_m;
			wire upd_oh_l0    = grant_v_la && rdy_m && !grant_last_m;
			wire upd_oh_l1    = grant_v_la && rdy_m && !grant_last_m;
			wire upd_oh_l2    = grant_v_lb && rdy_m && !grant_last_b;
			wire upd_oh_l3    = grant_v_lb && rdy_m && !grant_last_b;

			wire [NX-1:0] next_rr_ge_m;
			for (gs = 0; gs < NX; gs = gs + 1) begin : g_nrr
				if (gs == 0) begin : g_nrr0
					assign next_rr_ge_m[0] = grant_oh_m[NX-1];
				end else begin : g_nrrn
					assign next_rr_ge_m[gs] = grant_oh_m[NX-1] || (|grant_oh_m[gs-1:0]);
				end
			end

			assign gv_gm[gm] = grant_v_m;
			assign gl_gm[gm] = grant_last_m;
			if (gm == 0) begin : g_rdy_drv
				for (gs = 0; gs < NX; gs = gs + 1) begin : g_rdy
					assign leaf_req_ready[gs] = locked_m ?
						(locked_oh_mb[gs] && leaf_req_valid_c[gs] && skid_in_ready_g[gs & 3]) :
						(new_oh_m[gs] && skid_in_ready_g[gs & 3]);
				end
			end

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					locked_m     <= 1'b0;
					locked_ma    <= 1'b0;
					locked_mb    <= 1'b0;
					locked_oh_m  <= {NX{1'b0}};
					locked_oh_mb <= {NX{1'b0}};
					rr_ge_m      <= {NX{1'b1}};
				end else if (flush_mid_self) begin
					locked_m     <= 1'b0;
					locked_ma    <= 1'b0;
					locked_mb    <= 1'b0;
					locked_oh_m  <= {NX{1'b0}};
					locked_oh_mb <= {NX{1'b0}};
					rr_ge_m      <= {NX{1'b1}};
				end else if (skid_fire_m) begin
					if (!grant_last_m) begin
						locked_m     <= 1'b1;
						locked_ma    <= 1'b1;
						locked_mb    <= 1'b1;
						locked_oh_m  <= grant_oh_m;
						locked_oh_mb <= grant_oh_m;
					end else begin
						locked_m  <= 1'b0;
						locked_ma <= 1'b0;
						locked_mb <= 1'b0;
						rr_ge_m   <= next_rr_ge_m;
					end
				end
			end

			for (glf = 0; glf < SL_PER_MID; glf = glf + 1) begin : g_leaf
				localparam integer S_IDX = gm * SL_PER_MID + glf;
				localparam integer B0 = S_IDX * SL_W;
				localparam integer BW = (B0 + SL_W <= FW) ? SL_W : ((B0 < FW) ? (FW - B0) : 0);
				if (BW > 0) begin : g_sact
					(* keep = "true", dont_touch = "true" *) reg locked_l;
					(* keep = "true", dont_touch = "true" *) reg [NX-1:0] locked_oh_l;
					wire [NX-1:0] src_oh_l = (glf < 4) ? grant_oh_m : grant_oh_mb;
					wire [NX-1:0] pick_oh_l = locked_l ? locked_oh_l : new_oh_m;
					wire gl_l     = (glf < 4) ? grant_last_m : grant_last_b;
					wire sf_l     = (glf < 4) ? skid_fire_l0 : skid_fire_l1;
					wire upd_oh_l = (glf < 2) ? upd_oh_l0 : ((glf < 4) ? upd_oh_l1 : ((glf < 6) ? upd_oh_l2 : upd_oh_l3));
					wire fl_l     = flush_leaf_g[glf >> 1];
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n) begin
							locked_l    <= 1'b0;
							locked_oh_l <= {NX{1'b0}};
						end else if (fl_l) begin
							locked_l    <= 1'b0;
							locked_oh_l <= {NX{1'b0}};
						end else begin
							if (sf_l)
								locked_l <= !gl_l;
							if (upd_oh_l)
								locked_oh_l <= src_oh_l;
						end
					end
					if (NX == 4) begin : g_mux4
						wire [BW-1:0] m01 = ({BW{pick_oh_l[0]}} & leaf_req_data[0*FW + B0 +: BW]) |
						                    ({BW{pick_oh_l[1]}} & leaf_req_data[1*FW + B0 +: BW]);
						wire [BW-1:0] m23 = ({BW{pick_oh_l[2]}} & leaf_req_data[2*FW + B0 +: BW]) |
						                    ({BW{pick_oh_l[3]}} & leaf_req_data[3*FW + B0 +: BW]);
						assign grant_data[B0 +: BW] = m01 | m23;
					end else begin : g_muxn
						reg [BW-1:0] slice_mux;
						integer mx_s;
						always @(*) begin
							slice_mux = {BW{1'b0}};
							for (mx_s = 0; mx_s < NX; mx_s = mx_s + 1)
								slice_mux = slice_mux | ({BW{pick_oh_l[mx_s]}} & leaf_req_data[mx_s*FW + B0 +: BW]);
						end
						assign grant_data[B0 +: BW] = slice_mux;
					end
				end
			end
		end
		assign grant_v    = gv_gm[0];
		assign grant_last = gl_gm[0];
		wire unused_gm = &{1'b0, gv_gm[N_MID-1:1], gl_gm[N_MID-1:1]};
	end
	endgenerate

	/* Flat crossbar request path with skid buffer */
	/* Multi-lane root request skid (WIDTH <= 65 -> N_GRP <= 6, zero FO > 16) */
	localparam integer RSK_W = (FW + 1 + N_RSK - 1) / N_RSK;
	wire [FW:0] req_sk_in = {grant_last, grant_data};
	wire [FW:0] req_sk_out;
	wire [N_RSK-1:0] req_sk_ir, req_sk_ov;
	assign skid_in_ready   = req_sk_ir[0];
	assign skid_in_ready_g = req_sk_ir[3:0];
	assign r_req_valid   = req_sk_ov[0];
	assign r_req_last    = req_sk_out[FW];
	assign r_req_data    = req_sk_out[FW-1:0];
	genvar grs;
	generate
		for (grs = 0; grs < N_RSK; grs = grs + 1) begin : g_req_sk
			localparam integer RB0 = grs * RSK_W;
			localparam integer RBW = (RB0 + RSK_W <= FW + 1) ? RSK_W : (FW + 1 - RB0);
			atg_mc_skid #(.WIDTH(RBW), .RST_DATA(0)) u_req_skid (
				.clk(clk), .rst_n(rst_n), .flush(flush_req_sk_q[grs]),
				.in_valid(grant_v), .in_ready(req_sk_ir[grs]), .in_ready_b(), .in_ready_c(),
				.in_data(req_sk_in[RB0 +: RBW]),
				.out_valid(req_sk_ov[grs]), .out_valid_b(), .out_ready(r_req_ready),
				.out_data(req_sk_out[RB0 +: RBW])
			);
		end
	endgenerate
	wire unused_rsk = &{1'b0, req_sk_ir[N_RSK-1:1], req_sk_ov[N_RSK-1:1]};

	/* Flat crossbar response path with 1-cycle registered demux */
	reg rsp_reg_v;
	reg [RFW-1:0] rsp_reg_data;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rsp_reg_v <= 1'b0;
		else if (flush)
			rsp_reg_v <= 1'b0;
		else
			rsp_reg_v <= r_rsp_valid;
	end
	always @(posedge clk) begin
		rsp_reg_data <= r_rsp_data;
	end

	assign r_rsp_ready = 1'b1;
	assign rsp_idle = !rsp_reg_v;

	generate
	for (j = 0; j < NX; j = j + 1) begin : g_rsp_demux
		localparam C = (SPLIT_ROOT && j >= ROOT_CLIENT) ? (j + 1) : j;
		wire match = (rsp_reg_data[10 +: RW] == client_route(C));
		assign leaf_rsp_valid[j] = rsp_reg_v && match;
		assign leaf_rsp_data[j*RFW +: RFW] = rsp_reg_data;
	end
	endgenerate

	wire unused_co = &{1'b0, leaf_rsp_ready};
endmodule

`default_nettype wire
