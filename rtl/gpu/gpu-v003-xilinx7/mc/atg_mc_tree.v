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
wire [NX-1:0] leaf_req_ready;
wire [NX*FW-1:0] leaf_req_data;
wire [NX-1:0] leaf_req_last;
wire [NX-1:0] leaf_rsp_valid;
wire [NX-1:0] leaf_rsp_ready;
wire [NX*RFW-1:0] leaf_rsp_data;
wire [NCLIENT-1:0] dp_active;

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
				.clk(clk), .rst_n(rst_n), .flush(flush), .hold(hold[c]),
`else
				.clk(clk), .rst_n(rst_n), .flush(flush && !(ROOT_KEEP != 0)),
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
		assign dp_active[c] = 1'b0;
		end else begin : g_cross_leaf
		localparam J = (SPLIT_ROOT && c > ROOT_CLIENT) ? (c - 1) : c;
		localparam LAW_C = VRAM_AW - LINE_SHIFT;
		localparam HW_C = 20 + RW + LAW_C + LINE_BYTES + 7;
			localparam EXTHW_C = HW_C + 10;
			localparam EXTHW2_C = EXTHW_C + 2;
		localparam [RW-1:0] CRT_C = client_route(c);
		localparam PRIO_C = HIGH_MASK[c] ? 1 : 0;

			reg data_phase;
			reg [1:0] data_phase_d;
		wire outside_c;
		if (VRAM_AW < ADDR_W) begin : g_outside_c
			assign outside_c =
				(c_req_line[c*LA_W + LAW_C +: (LA_W - LAW_C)] !=
				 VRAM_BASE[ADDR_W-1 : VRAM_AW]);
		end else begin : g_no_outside_c
			assign outside_c = 1'b0;
		end
		wire [EXTHW2_C-1:0] header_c = {
				c_req_prot[c], c_req_nocache[c], 10'd0,
				c_req_slot[c*6 +: 6], c_req_tbl[c], c_req_be[c*LINE_BYTES +: LINE_BYTES],
				c_req_line[c*LA_W +: LAW_C], CRT_C, C8, c_req_tag[c*8 +: 8],
				c_req_chk[c], outside_c, c_req_write[c], PRIO_C != 0
			};
			wire [FW-1:0] header_pad = {{(FW - EXTHW2_C){1'b0}}, header_c};
		wire go_c = data_phase || !hold[c];

		assign leaf_req_valid[J] = c_req_valid[c] && go_c;
		assign dp_active[c]      = data_phase;
		assign leaf_req_last[J]  = data_phase || !c_req_write[c];
		assign c_req_ready[c]    = leaf_req_ready[J] && leaf_req_last[J] && go_c;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					data_phase   <= 1'b0;
					data_phase_d <= 2'b00;
				end else if (flush) begin
					data_phase   <= 1'b0;
					data_phase_d <= 2'b00;
				end else if (leaf_req_valid[J] && leaf_req_ready[J]) begin
					data_phase   <= !leaf_req_last[J];
					data_phase_d <= {2{!leaf_req_last[J]}};
				end
			end

		localparam NS_DP = (FW + 7) / 8;
		wire [NS_DP-1:0] dp_b;
			genvar gs_c;
			for (gs_c = 0; gs_c < NS_DP; gs_c = gs_c + 1) begin : g_dp_slice
			localparam B0_DP = gs_c * 8;
			localparam BW_DP = (B0_DP + 8 <= FW) ? 8 : (FW - B0_DP);
			localparam DP_G = (gs_c * 2) / NS_DP;
				assign dp_b[gs_c] = data_phase_d[DP_G];
			assign leaf_req_data[J*FW + B0_DP +: BW_DP] = dp_b[gs_c] ?
					c_req_wdata[c*LB + B0_DP +: BW_DP] : header_pad[B0_DP +: BW_DP];
			end

		assign leaf_rsp_ready[J] = 1'b1;
		assign c_rsp_valid[c] = leaf_rsp_valid[J];
		assign c_rsp_write[c] = leaf_rsp_data[J*RFW + 0];
		assign c_rsp_error[c] = leaf_rsp_data[J*RFW + 1];
		assign c_rsp_tag[c*8 +: 8] = leaf_rsp_data[J*RFW + 2 +: 8];
		assign c_rsp_rdata[c*LB +: LB] = leaf_rsp_data[J*RFW + 10 + RW +: LB];
			assign rsp_nocache[c] = leaf_rsp_data[J*RFW + 10 + RW + LB];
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

reg locked;
reg [CW-1:0] locked_client;
reg [CW-1:0] rr_ptr;

reg grant_v;
reg [CW-1:0] grant_idx;
	integer k;

	always @(*) begin
		grant_v = 1'b0;
		grant_idx = {CW{1'b0}};
		if (locked) begin
			grant_v = leaf_req_valid[locked_client];
			grant_idx = locked_client;
		end else if (|prio_req) begin
			/* Priority Level 1: Strict priority */
			grant_v = 1'b1;
			for (k = NX - 1; k >= 0; k = k - 1) begin
				if (prio_req[k])
					grant_idx = k[CW-1:0];
			end
		end else if (|norm_req) begin
			/* Priority Level 0: Round Robin */
			grant_v = 1'b1;
			for (k = NX - 1; k >= 0; k = k - 1) begin
				if (k < rr_ptr && norm_req[k])
					grant_idx = k[CW-1:0];
			end
			for (k = NX - 1; k >= 0; k = k - 1) begin
				if (k >= rr_ptr && norm_req[k])
					grant_idx = k[CW-1:0];
			end
		end
	end

wire [CW:0] grant_plus1;
wire rr_co;
	am_add #(.W(CW+1)) u_rr_add (
		.a({1'b0, grant_idx}), .b({(CW+1){1'b0}}), .ci(1'b1),
		.s(grant_plus1), .co(rr_co)
	);
wire [CW-1:0] next_rr = (grant_plus1 >= NX[CW:0]) ? {CW{1'b0}} : grant_plus1[CW-1:0];

wire skid_in_ready;
wire skid_fire = grant_v && skid_in_ready;

wire [FW-1:0] grant_data;
reg grant_last_mux;
	integer mxi;
	always @(*) begin
		grant_last_mux = 1'b0;
		for (mxi = 0; mxi < NX; mxi = mxi + 1) begin
			if (grant_idx == mxi[CW-1:0])
				grant_last_mux = leaf_req_last[mxi];
		end
	end
wire grant_last = grant_last_mux;

localparam NG_MX = 12;
localparam NB_MX = 96;
localparam NS_MX = (FW + 3) / 4;
wire [CW-1:0] gidx_pre [0:NG_MX-1];
wire [CW-1:0] gidx_grp [0:NB_MX-1];
	genvar gg_m, gb_m, gs_m, gl_m;
	generate
		for (gg_m = 0; gg_m < NG_MX; gg_m = gg_m + 1) begin : g_mux_grp
			if (NX == 2 && HIGH_MASK == 2'b00) begin : g_idx_nx2
				LUT5 #(.INIT(32'hFF00C4C4)) u_gi (
					.I0(leaf_req_valid[0]),
					.I1(leaf_req_valid[1]),
					.I2(rr_ptr[0]),
					.I3(locked_client[0]),
					.I4(locked),
					.O(gidx_pre[gg_m][0])
				);
			end else begin : g_idx_gen
				for (gb_m = 0; gb_m < CW; gb_m = gb_m + 1) begin : g_gi_buf
					assign gidx_pre[gg_m][gb_m] = grant_idx[gb_m];
				end
			end
		end
		for (gl_m = 0; gl_m < NB_MX; gl_m = gl_m + 1) begin : g_mux_leaf
		localparam PRE_G = (gl_m * NG_MX) / NB_MX;
			for (gb_m = 0; gb_m < CW; gb_m = gb_m + 1) begin : g_gl_b
				assign gidx_grp[gl_m][gb_m] = gidx_pre[PRE_G][gb_m];
			end
		end
		for (gs_m = 0; gs_m < NS_MX; gs_m = gs_m + 1) begin : g_mux_slice
		localparam B0_M = gs_m * 4;
		localparam BW_M = (B0_M + 4 <= FW) ? 4 : (FW - B0_M);
		localparam MX_G = (gs_m * NB_MX) / NS_MX;
		wire [CW-1:0] gidx_b = gidx_grp[MX_G];
		reg [BW_M-1:0] slice_mux;
			integer mx_s;
			always @(*) begin
				slice_mux = {BW_M{1'b0}};
				for (mx_s = 0; mx_s < NX; mx_s = mx_s + 1) begin
					if (gidx_b == mx_s[CW-1:0])
						slice_mux = leaf_req_data[mx_s*FW + B0_M +: BW_M];
				end
			end
		assign grant_data[B0_M +: BW_M] = slice_mux;
		end
	endgenerate

	generate
	for (j = 0; j < NX; j = j + 1) begin : g_rdy
	assign leaf_req_ready[j] = grant_v && (grant_idx == j[CW-1:0]) && skid_in_ready;
	end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			locked <= 1'b0;
			locked_client <= {CW{1'b0}};
			rr_ptr <= {CW{1'b0}};
		end else if (flush) begin
			locked <= 1'b0;
			locked_client <= {CW{1'b0}};
			rr_ptr <= {CW{1'b0}};
		end else if (skid_fire) begin
			if (!grant_last) begin
				locked <= 1'b1;
				locked_client <= grant_idx;
			end else begin
				locked <= 1'b0;
				rr_ptr <= next_rr;
			end
		end
	end

	/* Flat crossbar request path with skid buffer */
reg sk_in_ready, sk_out_valid, sk_valid;
reg [FW:0] sk_out_data, sk_data;
wire [FW:0] sk_in_vec = {grant_last, grant_data};

assign skid_in_ready = sk_in_ready;
assign r_req_valid = sk_out_valid;
assign {r_req_last, r_req_data} = sk_out_data;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sk_in_ready <= 1'b1;
			sk_out_valid <= 1'b0;
			sk_valid <= 1'b0;
		end else if (flush) begin
			sk_in_ready <= 1'b1;
			sk_out_valid <= 1'b0;
			sk_valid <= 1'b0;
		end else begin
			if (sk_valid) begin
				if (r_req_ready) begin
					sk_out_valid <= 1'b1;
					sk_valid <= 1'b0;
					sk_in_ready <= 1'b1;
				end
			end else begin
				if (r_req_ready || !sk_out_valid) begin
					sk_out_valid <= grant_v;
				end else if (grant_v && sk_in_ready) begin
					sk_valid <= 1'b1;
					sk_in_ready <= 1'b0;
				end
			end
		end
	end

wire [3:0] sk_ov_g, sk_iv_g, sk_sv_g, sk_ir_g;
	genvar gg_k;
	generate
		for (gg_k = 0; gg_k < 4; gg_k = gg_k + 1) begin : g_sk_grp
			assign sk_ov_g[gg_k] = sk_out_valid;
			assign sk_iv_g[gg_k] = grant_v;
			assign sk_sv_g[gg_k] = sk_valid;
			assign sk_ir_g[gg_k] = sk_in_ready;
		end
	endgenerate

localparam NS_SK = (FW + 1 + 15) / 16;
wire [NS_SK-1:0] sk_lo_b, sk_ls_b, sk_ss_b;
	genvar gs_k, gb_k;
	generate
		for (gs_k = 0; gs_k < NS_SK; gs_k = gs_k + 1) begin : g_sk_slice
		localparam GRP = (gs_k * 4) / NS_SK;
		localparam B0 = gs_k * 16;
		localparam BW = (B0 + 16 <= FW + 1) ? 16 : (FW + 1 - B0);
			LUT4 #(.INIT(16'hCCD0)) u_lo (
				.I0(sk_ov_g[GRP]), .I1(r_req_ready), .I2(sk_iv_g[GRP]), .I3(sk_sv_g[GRP]),
				.O(sk_lo_b[gs_k])
			);
			LUT2 #(.INIT(4'h8)) u_ls (
				.I0(sk_iv_g[GRP]), .I1(sk_ir_g[GRP]), .O(sk_ls_b[gs_k])
			);
		wire sk_ss_b0, sk_ss_b1;
			assign sk_ss_b0 = sk_sv_g[GRP];
			assign sk_ss_b1 = sk_sv_g[GRP];
		wire [BW-1:0] slice_next;
			if (BW > 8) begin : g_sn_hi
			assign slice_next[7:0] = sk_ss_b0 ? sk_data[B0 +: 8] : sk_in_vec[B0 +: 8];
			assign slice_next[BW-1:8] = sk_ss_b1 ? sk_data[B0+8 +: BW-8] : sk_in_vec[B0+8 +: BW-8];
			end else begin : g_sn_lo
			assign slice_next = sk_ss_b0 ? sk_data[B0 +: BW] : sk_in_vec[B0 +: BW];
			wire unused_ss1 = sk_ss_b1;
			end
		assign sk_ss_b[gs_k] = sk_ss_b0;
			always @(posedge clk) begin
				if (sk_lo_b[gs_k])
					sk_out_data[B0 +: BW] <= slice_next;
				if (sk_ls_b[gs_k])
					sk_data[B0 +: BW] <= sk_in_vec[B0 +: BW];
			end
		end
	endgenerate

	/* Flat crossbar response path with 1-cycle registered demux (replicated per client group for low broadcast fanout) */
localparam N_RSP_REP = (NX > 6) ? 4 : (NX > 3) ? 2 : 1;
reg rsp_reg_v;
(* equivalent_register_removal = "no" *) reg [RFW-1:0] rsp_reg_data_rep [0:N_RSP_REP-1];

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rsp_reg_v <= 1'b0;
		else if (flush)
			rsp_reg_v <= 1'b0;
		else
			rsp_reg_v <= r_rsp_valid;
	end
	integer rr_i;
	always @(posedge clk) begin
		for (rr_i = 0; rr_i < N_RSP_REP; rr_i = rr_i + 1)
			rsp_reg_data_rep[rr_i] <= r_rsp_data;
	end

assign r_rsp_ready = 1'b1;
assign rsp_idle = !rsp_reg_v && !(|dp_active) && !sk_out_valid && !sk_valid;

	generate
	for (j = 0; j < NX; j = j + 1) begin : g_rsp_demux
	localparam C = (SPLIT_ROOT && j >= ROOT_CLIENT) ? (j + 1) : j;
	localparam RGRP = (j * N_RSP_REP) / NX;
	wire match = (rsp_reg_data_rep[RGRP][10 +: RW] == client_route(C));
	assign leaf_rsp_valid[j] = rsp_reg_v && match;
	assign leaf_rsp_data[j*RFW +: RFW] = rsp_reg_data_rep[RGRP];
	end
	endgenerate

wire unused_co = &{1'b0, rr_co, leaf_rsp_ready};
endmodule

`default_nettype wire
