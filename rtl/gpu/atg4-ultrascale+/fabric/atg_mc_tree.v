`ifdef SYNTH_ASIC
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_tree: Memory Controller Flat Crossbar & QoS Arbiter.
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
 *   - Request path: 1 cycle (via am_skid_usp register slice).
 *   - Response path: 1 cycle (via registered demux slice).
 *   - Total roundtrip latency: 2 cycles.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_tree #(
	parameter NCLIENT = 2,
	parameter [NCLIENT-1:0] HIGH_MASK = {NCLIENT{1'b0}},
	parameter [NCLIENT-1:0] SPLIT_MASK = {NCLIENT{1'b0}},	/* clients whose tag bit 6 requests */
	parameter [7:0] ALT_CLIENT = 8'd0,			/* carry this client number */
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
	input wire [NCLIENT*4-1:0] c_req_session,
	input wire [NCLIENT*2-1:0] c_req_exec_type,
	input wire [NCLIENT-1:0] c_req_nocache,
	input wire [NCLIENT-1:0] c_req_prot,
	input wire [NCLIENT-1:0] c_req_virt,
	input wire [NCLIENT-1:0] c_req_atom,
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

`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
	/* ASIC flush distribution tree (PORT_IN flush FO <= 8 even at NCLIENT=16) */
	reg [4:0] flush_q0;
	reg [NCLIENT-1:0] flush_cross_q;
	reg [4*NX-1:0]    flush_leaf_q;
	reg [3:0]         flush_mid_q, flush_mid_leaf_q, flush_req_sk_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			flush_q0         <= 5'd0;
			flush_cross_q    <= {NCLIENT{1'b0}};
			flush_leaf_q     <= {(4*NX){1'b0}};
			flush_mid_q      <= 4'd0;
			flush_mid_leaf_q <= 4'd0;
			flush_req_sk_q   <= 4'd0;
		end else begin
			flush_q0         <= {5{flush}};
			flush_cross_q    <= {NCLIENT{flush_q0[0]}};
			flush_leaf_q     <= {(4*NX){flush_q0[1]}};
			flush_mid_q      <= {4{flush_q0[2]}};
			flush_req_sk_q   <= {4{flush_q0[3]}};
			flush_mid_leaf_q <= {4{flush_q0[4]}};
		end
	end
`endif
`endif

	genvar c;
	generate
	for (c = 0; c < NCLIENT; c = c + 1) begin : g_client
		localparam [7:0] C8 = c[7:0];
		if (SPLIT_ROOT && c == ROOT_CLIENT) begin : g_split_leaf
			localparam integer DC_HOPS = (TREE_L > 0) ? TREE_L : 1;
			wire rc_rsp_ready_unused;
			wire dc_leaf_req_v, dc_leaf_req_r, dc_leaf_req_l;
			wire [FW-1:0] dc_leaf_req_d;
			wire dc_leaf_rsp_v;
			wire [RFW-1:0] dc_leaf_rsp_d;
			wire dc_flush =
`ifdef MUT_MC_NOKEEP
				flush;
`else
				flush && !(ROOT_KEEP != 0);
`endif
			atg_mc_amb2rt #(
				.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE), .RW(RW), .ROUTE(client_route(c)),
				.CLIENT(C8), .CLIENT_HI(4'd0), .PRIO(HIGH_MASK[c] ? 1 : 0),
				.SPLIT(SPLIT_MASK[c] ? 1 : 0), .ALT_CLIENT(ALT_CLIENT)
			) leaf_split (
				.clk(clk), .rst_n(rst_n), .flush(dc_flush), .hold(hold[c]),
				.req_valid(c_req_valid[c]), .req_ready(c_req_ready[c]),
				.req_write(c_req_write[c]), .req_line(c_req_line[c*LA_W +: LA_W]),
				.req_be(c_req_be[c*LINE_BYTES +: LINE_BYTES]),
				.req_wdata(c_req_wdata[c*LB +: LB]), .req_tag(c_req_tag[c*8 +: 8]),
				.req_chk(c_req_chk[c]), .req_tbl(c_req_tbl[c]),
				.req_slot(c_req_slot[c*6 +: 6]),
				.req_session(c_req_session[c*4 +: 4]), .req_exec_type(c_req_exec_type[c*2 +: 2]),
				.req_nocache(c_req_nocache[c]), .req_prot(c_req_prot[c]), .req_virt(c_req_virt[c]), .req_atom(c_req_atom[c]),
				.rsp_valid(c_rsp_valid[c]), .rsp_write(c_rsp_write[c]),
				.rsp_tag(c_rsp_tag[c*8 +: 8]), .rsp_rdata(c_rsp_rdata[c*LB +: LB]),
				.rsp_error(c_rsp_error[c]), .rsp_nocache(rsp_nocache[c]),
				.t_req_valid(dc_leaf_req_v), .t_req_ready(dc_leaf_req_r),
				.t_req_data(dc_leaf_req_d), .t_req_last(dc_leaf_req_l),
				.t_rsp_valid(dc_leaf_rsp_v), .t_rsp_ready(rc_rsp_ready_unused),
				.t_rsp_data(dc_leaf_rsp_d)
			);
			/* DC priority-class hops through the tree depth (no bypass around fabric) */
			wire [DC_HOPS:0] dc_req_v, dc_req_r, dc_req_l;
			wire [FW-1:0] dc_req_d [0:DC_HOPS];
			wire [DC_HOPS:0] dc_rsp_v;
			wire [RFW-1:0] dc_rsp_d [0:DC_HOPS];
			assign dc_req_v[0] = dc_leaf_req_v;
			assign dc_req_d[0] = dc_leaf_req_d;
			assign dc_req_l[0] = dc_leaf_req_l;
			assign dc_leaf_req_r = dc_req_r[0];
			assign s_req_valid = dc_req_v[DC_HOPS];
			assign s_req_data  = dc_req_d[DC_HOPS];
			assign s_req_last  = dc_req_l[DC_HOPS];
			assign dc_req_r[DC_HOPS] = s_req_ready;
			assign dc_rsp_v[0] = s_rsp_valid;
			assign dc_rsp_d[0] = s_rsp_data;
			assign dc_leaf_rsp_v = dc_rsp_v[DC_HOPS];
			assign dc_leaf_rsp_d = dc_rsp_d[DC_HOPS];
			genvar dh;
			for (dh = 0; dh < DC_HOPS; dh = dh + 1) begin : g_dc_hop
				reg dv_r, dl_r, drv_r;
				reg [FW-1:0] dd_r;
				reg [RFW-1:0] drd_r;
				assign dc_req_r[dh] = !dv_r;
				assign dc_req_v[dh+1] = dv_r;
				assign dc_req_d[dh+1] = dd_r;
				assign dc_req_l[dh+1] = dl_r;
				assign dc_rsp_v[dh+1] = drv_r;
				assign dc_rsp_d[dh+1] = drd_r;
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						dv_r  <= 1'b0;
						dl_r  <= 1'b0;
						drv_r <= 1'b0;
					end else if (dc_flush) begin
						dv_r  <= 1'b0;
						dl_r  <= 1'b0;
						drv_r <= 1'b0;
					end else begin
						if (dv_r) begin
							if (dc_req_r[dh+1])
								dv_r <= 1'b0;
						end else if (dc_req_v[dh]) begin
							dv_r <= 1'b1;
							dl_r <= dc_req_l[dh];
						end
						drv_r <= dc_rsp_v[dh];
					end
				end
				always @(posedge clk) begin
					if (!dv_r)
						dd_r <= dc_req_d[dh];
					drd_r <= dc_rsp_d[dh];
				end
			end
			wire unused_rc_rdy = rc_rsp_ready_unused;
		end else begin : g_cross_leaf
			localparam J = (SPLIT_ROOT && c > ROOT_CLIENT) ? (c - 1) : c;
`ifdef SYNTH_KINTEX7
			localparam LAW_C = VRAM_AW - LINE_SHIFT;
			localparam HW_C = 20 + RW + LAW_C + LINE_BYTES + 7;
			localparam EXTHW_C = HW_C + 10;
			localparam EXTHW2_C = EXTHW_C + 4;
			localparam [RW-1:0] CRT_C = client_route(c);
			localparam PRIO_C = HIGH_MASK[c] ? 1 : 0;

			reg data_phase;
			reg [1:0] data_phase_d;
/* verilator lint_off SELRANGE */
			wire outside_c = (VRAM_AW < ADDR_W) ?
				(c_req_line[c*LA_W + LAW_C +: (LA_W - LAW_C > 0 ? LA_W - LAW_C : 1)] !=
				 VRAM_BASE[ADDR_W-1 : (VRAM_AW < ADDR_W ? VRAM_AW : 0)]) : 1'b0;
/* verilator lint_on SELRANGE */
			wire [EXTHW2_C-1:0] header_c = {
				c_req_atom[c], c_req_virt[c], c_req_prot[c], c_req_nocache[c], c_req_exec_type[c*2 +: 2], c_req_session[c*4 +: 4], 4'd0,
				c_req_slot[c*6 +: 6], c_req_tbl[c], c_req_be[c*LINE_BYTES +: LINE_BYTES],
				c_req_line[c*LA_W +: LAW_C], CRT_C,
				(SPLIT_MASK[c] && c_req_tag[c*8 + 6]) ? ALT_CLIENT : C8, c_req_tag[c*8 +: 8],
				c_req_chk[c], outside_c, c_req_write[c], PRIO_C != 0
			};
			wire [FW-1:0] header_pad = {{(FW - EXTHW2_C){1'b0}}, header_c};
			wire go_c = data_phase || !hold[c];

			assign leaf_req_valid[J] = c_req_valid[c] && go_c;
			assign leaf_req_valid_b[J] = leaf_req_valid[J];
			assign leaf_req_valid_c[J] = leaf_req_valid[J];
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
				LUT1 #(.INIT(2'h2)) u_dp (
					.I0(data_phase_d[DP_G]), .O(dp_b[gs_c])
				);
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
`elsif SYNTH_KINTEX_ULTRASCALE
			wire pre_req_valid, pre_req_ready, pre_req_last;
			wire [FW-1:0] pre_req_data;
			atg_mc_amb2rt #(
				.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE), .RW(RW), .ROUTE(client_route(c)),
				.CLIENT(C8), .CLIENT_HI(4'd0), .PRIO(HIGH_MASK[c] ? 1 : 0),
				.SPLIT(SPLIT_MASK[c] ? 1 : 0), .ALT_CLIENT(ALT_CLIENT)
			) leaf_cross (
				.clk(clk), .rst_n(rst_n), .flush(flush), .hold(hold[c]),
				.req_valid(c_req_valid[c]), .req_ready(c_req_ready[c]),
				.req_write(c_req_write[c]), .req_line(c_req_line[c*LA_W +: LA_W]),
				.req_be(c_req_be[c*LINE_BYTES +: LINE_BYTES]),
				.req_wdata(c_req_wdata[c*LB +: LB]), .req_tag(c_req_tag[c*8 +: 8]),
				.req_chk(c_req_chk[c]), .req_tbl(c_req_tbl[c]),
				.req_slot(c_req_slot[c*6 +: 6]),
				.req_session(c_req_session[c*4 +: 4]), .req_exec_type(c_req_exec_type[c*2 +: 2]),
				.req_nocache(c_req_nocache[c]), .req_prot(c_req_prot[c]), .req_virt(c_req_virt[c]), .req_atom(c_req_atom[c]),
				.rsp_valid(c_rsp_valid[c]), .rsp_write(c_rsp_write[c]),
				.rsp_tag(c_rsp_tag[c*8 +: 8]), .rsp_rdata(c_rsp_rdata[c*LB +: LB]),
				.rsp_error(c_rsp_error[c]), .rsp_nocache(rsp_nocache[c]),
				.t_req_valid(pre_req_valid), .t_req_ready(pre_req_ready),
				.t_req_data(pre_req_data), .t_req_last(pre_req_last),
				.t_rsp_valid(leaf_rsp_valid[J]), .t_rsp_ready(leaf_rsp_ready[J]),
				.t_rsp_data(leaf_rsp_data[J*RFW +: RFW])
			);
			am_skid_usp #(.WIDTH(FW + 1)) u_leaf_skid (
				.clk(clk), .rst_n(rst_n && !flush),
				.in_valid(pre_req_valid), .in_ready(pre_req_ready),
				.in_data({pre_req_last, pre_req_data}),
				.out_valid(leaf_req_valid[J]), .out_ready(leaf_req_ready[J]),
				.out_data({leaf_req_last[J], leaf_req_data[J*FW +: FW]})
			);
			assign leaf_req_valid_b[J] = leaf_req_valid[J];
			assign leaf_req_valid_c[J] = leaf_req_valid[J];
`else
			wire pre_req_valid, pre_req_ready, pre_req_last;
			wire [FW-1:0] pre_req_data;
			atg_mc_amb2rt #(
				.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE), .RW(RW), .ROUTE(client_route(c)),
				.CLIENT(C8), .CLIENT_HI(4'd0), .PRIO(HIGH_MASK[c] ? 1 : 0),
				.SPLIT(SPLIT_MASK[c] ? 1 : 0), .ALT_CLIENT(ALT_CLIENT)
			) leaf_cross (
				.clk(clk), .rst_n(rst_n), .flush(flush_cross_q[c]), .hold(hold[c]),
				.req_valid(c_req_valid[c]), .req_ready(c_req_ready[c]),
				.req_write(c_req_write[c]), .req_line(c_req_line[c*LA_W +: LA_W]),
				.req_be(c_req_be[c*LINE_BYTES +: LINE_BYTES]),
				.req_wdata(c_req_wdata[c*LB +: LB]), .req_tag(c_req_tag[c*8 +: 8]),
				.req_chk(c_req_chk[c]), .req_tbl(c_req_tbl[c]),
				.req_slot(c_req_slot[c*6 +: 6]),
				.req_session(c_req_session[c*4 +: 4]), .req_exec_type(c_req_exec_type[c*2 +: 2]),
				.req_nocache(c_req_nocache[c]), .req_prot(c_req_prot[c]), .req_virt(c_req_virt[c]), .req_atom(c_req_atom[c]),
				.rsp_valid(c_rsp_valid[c]), .rsp_write(c_rsp_write[c]),
				.rsp_tag(c_rsp_tag[c*8 +: 8]), .rsp_rdata(c_rsp_rdata[c*LB +: LB]),
				.rsp_error(c_rsp_error[c]), .rsp_nocache(rsp_nocache[c]),
				.t_req_valid(pre_req_valid), .t_req_ready(pre_req_ready),
				.t_req_data(pre_req_data), .t_req_last(pre_req_last),
				.t_rsp_valid(leaf_rsp_valid[J]), .t_rsp_ready(leaf_rsp_ready[J]),
				.t_rsp_data(leaf_rsp_data[J*RFW +: RFW])
			);
			/* 4-lane leaf skid (WIDTH <= 65 -> N_GRP <= 6, zero FO > 16) */
			localparam integer N_LSK = 4;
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
					.clk(clk), .rst_n(rst_n), .flush(flush_leaf_q[4*J + gls]),
					.in_valid(pre_req_valid), .in_ready(pre_sk_r[gls]), .in_ready_b(), .in_ready_c(),
					.in_data(pre_req_vec[LB0 +: LBW]),
					.out_valid(leaf_sk_v[gls]), .out_valid_b(), .out_ready(leaf_req_ready[J]),
					.out_data(leaf_req_vec[LB0 +: LBW])
				);
			end
			wire unused_lsk = &{1'b0, leaf_sk_v[N_LSK-1], pre_sk_r[N_LSK-1:1]};
`endif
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

`ifdef SYNTH_KINTEX7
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
					LUT1 #(.INIT(2'h2)) u_gib (.I0(grant_idx[gb_m]), .O(gidx_pre[gg_m][gb_m]));
				end
			end
		end
		for (gl_m = 0; gl_m < NB_MX; gl_m = gl_m + 1) begin : g_mux_leaf
			localparam PRE_G = (gl_m * NG_MX) / NB_MX;
			for (gb_m = 0; gb_m < CW; gb_m = gb_m + 1) begin : g_gl_b
				LUT1 #(.INIT(2'h2)) u_glb (.I0(gidx_pre[PRE_G][gb_m]), .O(gidx_grp[gl_m][gb_m]));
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
`elsif SYNTH_KINTEX_ULTRASCALE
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
				assign gidx_pre[gg_m][0] = |(((32'hFF00C4C4) >> ({locked, locked_client[0], rr_ptr[0], leaf_req_valid[1], leaf_req_valid[0]})) & 1'b1);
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
`else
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
			reg locked_m, locked_ma, locked_mb;
			reg [NX-1:0] locked_oh_m, locked_oh_mb, rr_ge_m;
			reg [3:0] flush_leaf_g;
			reg flush_mid_self;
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

			wire [NX-1:0] new_oh_m    = prio_1h_m | ({NX{!has_prio_m}} & (norm_hi_1h_m | ({NX{!has_norm_hi_m}} & norm_lo_1h_m)));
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
					assign leaf_req_ready[gs] = grant_oh_mb[gs] && (!locked_m || leaf_req_valid_c[gs]) && skid_in_ready_g[gs & 3];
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
					reg locked_l;
					reg [NX-1:0] locked_oh_l;
					wire [NX-1:0] src_oh_l = (glf < 4) ? grant_oh_m : grant_oh_mb;
					wire [NX-1:0] pick_oh_l = locked_l ? locked_oh_l : src_oh_l;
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
		assign grant_v    = gv_gm[0];
		assign grant_last = gl_gm[0];
		wire unused_gm = &{1'b0, gv_gm[N_MID-1:1], gl_gm[N_MID-1:1]};
	end
	endgenerate
`endif

	/* Flat crossbar request path with skid buffer */
`ifdef SYNTH_KINTEX7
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
			LUT1 #(.INIT(2'h2)) u_sk_ov (.I0(sk_out_valid), .O(sk_ov_g[gg_k]));
			LUT1 #(.INIT(2'h2)) u_sk_iv (.I0(grant_v),      .O(sk_iv_g[gg_k]));
			LUT1 #(.INIT(2'h2)) u_sk_sv (.I0(sk_valid),     .O(sk_sv_g[gg_k]));
			LUT1 #(.INIT(2'h2)) u_sk_ir (.I0(sk_in_ready),  .O(sk_ir_g[gg_k]));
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
			LUT1 #(.INIT(2'h2)) u_ss0 (
				.I0(sk_sv_g[GRP]), .O(sk_ss_b0)
			);
			LUT1 #(.INIT(2'h2)) u_ss1 (
				.I0(sk_sv_g[GRP]), .O(sk_ss_b1)
			);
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
`elsif SYNTH_KINTEX_ULTRASCALE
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
			assign sk_lo_b[gs_k] = |(((16'hCCD0) >> ({sk_sv_g[GRP], sk_iv_g[GRP], r_req_ready, sk_ov_g[GRP]})) & 1'b1);
			assign sk_ls_b[gs_k] = |(((4'h8) >> ({sk_ir_g[GRP], sk_iv_g[GRP]})) & 1'b1);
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
`else
	/* 4-lane root request skid (WIDTH <= 65 -> N_GRP <= 6, zero FO > 16) */
	localparam integer N_RSK = 4;
	localparam integer RSK_W = (FW + 1 + N_RSK - 1) / N_RSK;
	wire [FW:0] req_sk_in = {grant_last, grant_data};
	wire [FW:0] req_sk_out;
	wire [N_RSK-1:0] req_sk_ir, req_sk_ov;
	assign skid_in_ready   = req_sk_ir[0];
	assign skid_in_ready_g = req_sk_ir;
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
`endif

	/* Flat crossbar response path with 1-cycle registered demux */
	reg rsp_reg_v;
	reg [RFW-1:0] rsp_reg_data;

`ifdef SYNTH_KINTEX7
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
`elsif SYNTH_KINTEX_ULTRASCALE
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
`else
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
`endif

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

`ifdef SYNTH_KINTEX7
	wire unused_co = &{1'b0, rr_co, leaf_rsp_ready};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire unused_co = &{1'b0, rr_co, leaf_rsp_ready};
`else
	wire unused_co = &{1'b0, leaf_rsp_ready};
`endif
endmodule

`default_nettype wire
`else
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_tree: Memory Controller Flat Crossbar & QoS Arbiter.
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
 *   - Request path: 1 cycle (via am_skid_usp register slice).
 *   - Response path: 1 cycle (via registered demux slice).
 *   - Total roundtrip latency: 2 cycles.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_tree #(
	parameter NCLIENT = 2,
	parameter [NCLIENT-1:0] HIGH_MASK = {NCLIENT{1'b0}},
	parameter [NCLIENT-1:0] SPLIT_MASK = {NCLIENT{1'b0}},	/* clients whose tag bit 6 requests */
	parameter [7:0] ALT_CLIENT = 8'd0,			/* carry this client number */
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
	input wire [NCLIENT*4-1:0] c_req_session,
	input wire [NCLIENT*2-1:0] c_req_exec_type,
	input wire [NCLIENT-1:0] c_req_nocache,
	input wire [NCLIENT-1:0] c_req_prot,
	input wire [NCLIENT-1:0] c_req_virt,
	input wire [NCLIENT-1:0] c_req_atom,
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

	genvar c;
	generate
	for (c = 0; c < NCLIENT; c = c + 1) begin : g_client
		localparam [7:0] C8 = c[7:0];
		if (SPLIT_ROOT && c == ROOT_CLIENT) begin : g_split_leaf
			localparam integer DC_HOPS = (TREE_L > 0) ? TREE_L : 1;
			wire rc_rsp_ready_unused;
			wire dc_leaf_req_v, dc_leaf_req_r, dc_leaf_req_l;
			wire [FW-1:0] dc_leaf_req_d;
			wire dc_leaf_rsp_v;
			wire [RFW-1:0] dc_leaf_rsp_d;
			wire dc_flush =
`ifdef MUT_MC_NOKEEP
				flush;
`else
				flush && !(ROOT_KEEP != 0);
`endif
			atg_mc_amb2rt #(
				.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE), .RW(RW), .ROUTE(client_route(c)),
				.CLIENT(C8), .CLIENT_HI(4'd0), .PRIO(HIGH_MASK[c] ? 1 : 0),
				.SPLIT(SPLIT_MASK[c] ? 1 : 0), .ALT_CLIENT(ALT_CLIENT)
			) leaf_split (
				.clk(clk), .rst_n(rst_n), .flush(dc_flush), .hold(hold[c]),
				.req_valid(c_req_valid[c]), .req_ready(c_req_ready[c]),
				.req_write(c_req_write[c]), .req_line(c_req_line[c*LA_W +: LA_W]),
				.req_be(c_req_be[c*LINE_BYTES +: LINE_BYTES]),
				.req_wdata(c_req_wdata[c*LB +: LB]), .req_tag(c_req_tag[c*8 +: 8]),
				.req_chk(c_req_chk[c]), .req_tbl(c_req_tbl[c]),
				.req_slot(c_req_slot[c*6 +: 6]),
				.req_session(c_req_session[c*4 +: 4]), .req_exec_type(c_req_exec_type[c*2 +: 2]),
				.req_nocache(c_req_nocache[c]), .req_prot(c_req_prot[c]), .req_virt(c_req_virt[c]), .req_atom(c_req_atom[c]),
				.rsp_valid(c_rsp_valid[c]), .rsp_write(c_rsp_write[c]),
				.rsp_tag(c_rsp_tag[c*8 +: 8]), .rsp_rdata(c_rsp_rdata[c*LB +: LB]),
				.rsp_error(c_rsp_error[c]), .rsp_nocache(rsp_nocache[c]),
				.t_req_valid(dc_leaf_req_v), .t_req_ready(dc_leaf_req_r),
				.t_req_data(dc_leaf_req_d), .t_req_last(dc_leaf_req_l),
				.t_rsp_valid(dc_leaf_rsp_v), .t_rsp_ready(rc_rsp_ready_unused),
				.t_rsp_data(dc_leaf_rsp_d)
			);
			/* DC priority-class hops through the tree depth (no bypass around fabric) */
			wire [DC_HOPS:0] dc_req_v, dc_req_r, dc_req_l;
			wire [FW-1:0] dc_req_d [0:DC_HOPS];
			wire [DC_HOPS:0] dc_rsp_v;
			wire [RFW-1:0] dc_rsp_d [0:DC_HOPS];
			assign dc_req_v[0] = dc_leaf_req_v;
			assign dc_req_d[0] = dc_leaf_req_d;
			assign dc_req_l[0] = dc_leaf_req_l;
			assign dc_leaf_req_r = dc_req_r[0];
			assign s_req_valid = dc_req_v[DC_HOPS];
			assign s_req_data  = dc_req_d[DC_HOPS];
			assign s_req_last  = dc_req_l[DC_HOPS];
			assign dc_req_r[DC_HOPS] = s_req_ready;
			assign dc_rsp_v[0] = s_rsp_valid;
			assign dc_rsp_d[0] = s_rsp_data;
			assign dc_leaf_rsp_v = dc_rsp_v[DC_HOPS];
			assign dc_leaf_rsp_d = dc_rsp_d[DC_HOPS];
			genvar dh;
			for (dh = 0; dh < DC_HOPS; dh = dh + 1) begin : g_dc_hop
				reg dv_r, dl_r, drv_r;
				reg [FW-1:0] dd_r;
				reg [RFW-1:0] drd_r;
				assign dc_req_r[dh] = !dv_r;
				assign dc_req_v[dh+1] = dv_r;
				assign dc_req_d[dh+1] = dd_r;
				assign dc_req_l[dh+1] = dl_r;
				assign dc_rsp_v[dh+1] = drv_r;
				assign dc_rsp_d[dh+1] = drd_r;
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						dv_r  <= 1'b0;
						dl_r  <= 1'b0;
						drv_r <= 1'b0;
					end else if (dc_flush) begin
						dv_r  <= 1'b0;
						dl_r  <= 1'b0;
						drv_r <= 1'b0;
					end else begin
						if (dv_r) begin
							if (dc_req_r[dh+1])
								dv_r <= 1'b0;
						end else if (dc_req_v[dh]) begin
							dv_r <= 1'b1;
							dl_r <= dc_req_l[dh];
						end
						drv_r <= dc_rsp_v[dh];
					end
				end
				always @(posedge clk) begin
					if (!dv_r)
						dd_r <= dc_req_d[dh];
					drd_r <= dc_rsp_d[dh];
				end
			end
			wire unused_rc_rdy = rc_rsp_ready_unused;
		end else begin : g_cross_leaf
			localparam J = (SPLIT_ROOT && c > ROOT_CLIENT) ? (c - 1) : c;
`ifdef SYNTH_KINTEX7
			localparam LAW_C = VRAM_AW - LINE_SHIFT;
			localparam HW_C = 20 + RW + LAW_C + LINE_BYTES + 7;
			localparam EXTHW_C = HW_C + 10;
			localparam EXTHW2_C = EXTHW_C + 4;
			localparam [RW-1:0] CRT_C = client_route(c);
			localparam PRIO_C = HIGH_MASK[c] ? 1 : 0;

			reg data_phase;
			reg [1:0] data_phase_d;
/* verilator lint_off SELRANGE */
			wire outside_c = (VRAM_AW < ADDR_W) ?
				(c_req_line[c*LA_W + LAW_C +: (LA_W - LAW_C > 0 ? LA_W - LAW_C : 1)] !=
				 VRAM_BASE[ADDR_W-1 : (VRAM_AW < ADDR_W ? VRAM_AW : 0)]) : 1'b0;
/* verilator lint_on SELRANGE */
			wire [EXTHW2_C-1:0] header_c = {
				c_req_atom[c], c_req_virt[c], c_req_prot[c], c_req_nocache[c], c_req_exec_type[c*2 +: 2], c_req_session[c*4 +: 4], 4'd0,
				c_req_slot[c*6 +: 6], c_req_tbl[c], c_req_be[c*LINE_BYTES +: LINE_BYTES],
				c_req_line[c*LA_W +: LAW_C], CRT_C,
				(SPLIT_MASK[c] && c_req_tag[c*8 + 6]) ? ALT_CLIENT : C8, c_req_tag[c*8 +: 8],
				c_req_chk[c], outside_c, c_req_write[c], PRIO_C != 0
			};
			wire [FW-1:0] header_pad = {{(FW - EXTHW2_C){1'b0}}, header_c};
			wire go_c = data_phase || !hold[c];

			assign leaf_req_valid[J] = c_req_valid[c] && go_c;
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
				LUT1 #(.INIT(2'h2)) u_dp (
					.I0(data_phase_d[DP_G]), .O(dp_b[gs_c])
				);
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
`elsif SYNTH_KINTEX_ULTRASCALE
			wire pre_req_valid, pre_req_ready, pre_req_last;
			wire [FW-1:0] pre_req_data;
			atg_mc_amb2rt #(
				.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE), .RW(RW), .ROUTE(client_route(c)),
				.CLIENT(C8), .CLIENT_HI(4'd0), .PRIO(HIGH_MASK[c] ? 1 : 0),
				.SPLIT(SPLIT_MASK[c] ? 1 : 0), .ALT_CLIENT(ALT_CLIENT)
			) leaf_cross (
				.clk(clk), .rst_n(rst_n), .flush(flush), .hold(hold[c]),
				.req_valid(c_req_valid[c]), .req_ready(c_req_ready[c]),
				.req_write(c_req_write[c]), .req_line(c_req_line[c*LA_W +: LA_W]),
				.req_be(c_req_be[c*LINE_BYTES +: LINE_BYTES]),
				.req_wdata(c_req_wdata[c*LB +: LB]), .req_tag(c_req_tag[c*8 +: 8]),
				.req_chk(c_req_chk[c]), .req_tbl(c_req_tbl[c]),
				.req_slot(c_req_slot[c*6 +: 6]),
				.req_session(c_req_session[c*4 +: 4]), .req_exec_type(c_req_exec_type[c*2 +: 2]),
				.req_nocache(c_req_nocache[c]), .req_prot(c_req_prot[c]), .req_virt(c_req_virt[c]), .req_atom(c_req_atom[c]),
				.rsp_valid(c_rsp_valid[c]), .rsp_write(c_rsp_write[c]),
				.rsp_tag(c_rsp_tag[c*8 +: 8]), .rsp_rdata(c_rsp_rdata[c*LB +: LB]),
				.rsp_error(c_rsp_error[c]), .rsp_nocache(rsp_nocache[c]),
				.t_req_valid(pre_req_valid), .t_req_ready(pre_req_ready),
				.t_req_data(pre_req_data), .t_req_last(pre_req_last),
				.t_rsp_valid(leaf_rsp_valid[J]), .t_rsp_ready(leaf_rsp_ready[J]),
				.t_rsp_data(leaf_rsp_data[J*RFW +: RFW])
			);
			am_skid_usp #(.WIDTH(FW + 1)) u_leaf_skid (
				.clk(clk), .rst_n(rst_n && !flush),
				.in_valid(pre_req_valid), .in_ready(pre_req_ready),
				.in_data({pre_req_last, pre_req_data}),
				.out_valid(leaf_req_valid[J]), .out_ready(leaf_req_ready[J]),
				.out_data({leaf_req_last[J], leaf_req_data[J*FW +: FW]})
			);
`else
			wire pre_req_valid, pre_req_ready, pre_req_last;
			wire [FW-1:0] pre_req_data;
			atg_mc_amb2rt #(
				.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE), .RW(RW), .ROUTE(client_route(c)),
				.CLIENT(C8), .CLIENT_HI(4'd0), .PRIO(HIGH_MASK[c] ? 1 : 0),
				.SPLIT(SPLIT_MASK[c] ? 1 : 0), .ALT_CLIENT(ALT_CLIENT)
			) leaf_cross (
				.clk(clk), .rst_n(rst_n), .flush(flush), .hold(hold[c]),
				.req_valid(c_req_valid[c]), .req_ready(c_req_ready[c]),
				.req_write(c_req_write[c]), .req_line(c_req_line[c*LA_W +: LA_W]),
				.req_be(c_req_be[c*LINE_BYTES +: LINE_BYTES]),
				.req_wdata(c_req_wdata[c*LB +: LB]), .req_tag(c_req_tag[c*8 +: 8]),
				.req_chk(c_req_chk[c]), .req_tbl(c_req_tbl[c]),
				.req_slot(c_req_slot[c*6 +: 6]),
				.req_session(c_req_session[c*4 +: 4]), .req_exec_type(c_req_exec_type[c*2 +: 2]),
				.req_nocache(c_req_nocache[c]), .req_prot(c_req_prot[c]), .req_virt(c_req_virt[c]), .req_atom(c_req_atom[c]),
				.rsp_valid(c_rsp_valid[c]), .rsp_write(c_rsp_write[c]),
				.rsp_tag(c_rsp_tag[c*8 +: 8]), .rsp_rdata(c_rsp_rdata[c*LB +: LB]),
				.rsp_error(c_rsp_error[c]), .rsp_nocache(rsp_nocache[c]),
				.t_req_valid(pre_req_valid), .t_req_ready(pre_req_ready),
				.t_req_data(pre_req_data), .t_req_last(pre_req_last),
				.t_rsp_valid(leaf_rsp_valid[J]), .t_rsp_ready(leaf_rsp_ready[J]),
				.t_rsp_data(leaf_rsp_data[J*RFW +: RFW])
			);
			am_skid_usp #(.WIDTH(FW + 1)) u_leaf_skid (
				.clk(clk), .rst_n(rst_n && !flush),
				.in_valid(pre_req_valid), .in_ready(pre_req_ready),
				.in_data({pre_req_last, pre_req_data}),
				.out_valid(leaf_req_valid[J]), .out_ready(leaf_req_ready[J]),
				.out_data({leaf_req_last[J], leaf_req_data[J*FW +: FW]})
			);
`endif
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

`ifdef SYNTH_KINTEX7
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
					LUT1 #(.INIT(2'h2)) u_gib (.I0(grant_idx[gb_m]), .O(gidx_pre[gg_m][gb_m]));
				end
			end
		end
		for (gl_m = 0; gl_m < NB_MX; gl_m = gl_m + 1) begin : g_mux_leaf
			localparam PRE_G = (gl_m * NG_MX) / NB_MX;
			for (gb_m = 0; gb_m < CW; gb_m = gb_m + 1) begin : g_gl_b
				LUT1 #(.INIT(2'h2)) u_glb (.I0(gidx_pre[PRE_G][gb_m]), .O(gidx_grp[gl_m][gb_m]));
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
`elsif SYNTH_KINTEX_ULTRASCALE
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
				assign gidx_pre[gg_m][0] = |(((32'hFF00C4C4) >> ({locked, locked_client[0], rr_ptr[0], leaf_req_valid[1], leaf_req_valid[0]})) & 1'b1);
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
`else
	reg locked;
	reg [NX-1:0] locked_oh;
	reg [NX-1:0] rr_ge_r;

	wire [NX-1:0] norm_hi = norm_req & rr_ge_r;
	wire [NX-1:0] prio_1h, norm_hi_1h, norm_lo_1h;

	generate
		for (j = 0; j < NX; j = j + 1) begin : g_arb_1h
			if (j == 0) begin : g_j0
				assign prio_1h[0]    = prio_req[0];
				assign norm_hi_1h[0] = norm_hi[0];
				assign norm_lo_1h[0] = norm_req[0];
			end else begin : g_jn
				assign prio_1h[j]    = prio_req[j] && !(|prio_req[j-1:0]);
				assign norm_hi_1h[j] = norm_hi[j]  && !(|norm_hi[j-1:0]);
				assign norm_lo_1h[j] = norm_req[j] && !(|norm_req[j-1:0]);
			end
		end
	endgenerate

	wire has_prio    = |prio_req;
	wire has_norm_hi = |norm_hi;
	wire has_norm_lo = |norm_req;

	wire [NX-1:0] new_oh   = has_prio ? prio_1h : (has_norm_hi ? norm_hi_1h : norm_lo_1h);
	wire [NX-1:0] grant_oh = locked ? locked_oh : new_oh;
	wire grant_v = locked ? (|(locked_oh & leaf_req_valid)) : (has_prio || has_norm_lo);

	wire [NX-1:0] next_rr_ge;
	generate
		for (j = 0; j < NX; j = j + 1) begin : g_nrr
			if (j == 0) begin : g_nrr0
				assign next_rr_ge[0] = grant_oh[NX-1];
			end else begin : g_nrrn
				assign next_rr_ge[j] = grant_oh[NX-1] || (|grant_oh[j-1:0]);
			end
		end
	endgenerate

	wire skid_in_ready;
	wire skid_fire = grant_v && skid_in_ready;

	reg [FW-1:0] grant_data;
	integer gj;
	always @(*) begin
		grant_data = {FW{1'b0}};
		for (gj = 0; gj < NX; gj = gj + 1)
			grant_data = grant_data | ({FW{grant_oh[gj]}} & leaf_req_data[gj*FW +: FW]);
	end

	wire grant_last = |(grant_oh & leaf_req_last);

	generate
		for (j = 0; j < NX; j = j + 1) begin : g_rdy
			assign leaf_req_ready[j] = grant_oh[j] && (!locked || leaf_req_valid[j]) && skid_in_ready;
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			locked    <= 1'b0;
			locked_oh <= {NX{1'b0}};
			rr_ge_r   <= {NX{1'b1}};
		end else if (flush) begin
			locked    <= 1'b0;
			locked_oh <= {NX{1'b0}};
			rr_ge_r   <= {NX{1'b1}};
		end else if (skid_fire) begin
			if (!grant_last) begin
				locked    <= 1'b1;
				locked_oh <= grant_oh;
			end else begin
				locked  <= 1'b0;
				rr_ge_r <= next_rr_ge;
			end
		end
	end
`endif

	/* Flat crossbar request path with skid buffer */
`ifdef SYNTH_KINTEX7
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
			LUT1 #(.INIT(2'h2)) u_sk_ov (.I0(sk_out_valid), .O(sk_ov_g[gg_k]));
			LUT1 #(.INIT(2'h2)) u_sk_iv (.I0(grant_v),      .O(sk_iv_g[gg_k]));
			LUT1 #(.INIT(2'h2)) u_sk_sv (.I0(sk_valid),     .O(sk_sv_g[gg_k]));
			LUT1 #(.INIT(2'h2)) u_sk_ir (.I0(sk_in_ready),  .O(sk_ir_g[gg_k]));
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
			LUT1 #(.INIT(2'h2)) u_ss0 (
				.I0(sk_sv_g[GRP]), .O(sk_ss_b0)
			);
			LUT1 #(.INIT(2'h2)) u_ss1 (
				.I0(sk_sv_g[GRP]), .O(sk_ss_b1)
			);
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
`elsif SYNTH_KINTEX_ULTRASCALE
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
			assign sk_lo_b[gs_k] = |(((16'hCCD0) >> ({sk_sv_g[GRP], sk_iv_g[GRP], r_req_ready, sk_ov_g[GRP]})) & 1'b1);
			assign sk_ls_b[gs_k] = |(((4'h8) >> ({sk_ir_g[GRP], sk_iv_g[GRP]})) & 1'b1);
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
`else
	am_skid_usp #(.WIDTH(FW + 1)) u_req_skid (
		.clk(clk), .rst_n(rst_n && !flush),
		.in_valid(grant_v), .in_ready(skid_in_ready),
		.in_data({grant_last, grant_data}),
		.out_valid(r_req_valid), .out_ready(r_req_ready),
		.out_data({r_req_last, r_req_data})
	);
`endif

	/* Flat crossbar response path with 1-cycle registered demux */
	reg rsp_reg_v;
	reg [RFW-1:0] rsp_reg_data;

`ifdef SYNTH_KINTEX7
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
`elsif SYNTH_KINTEX_ULTRASCALE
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
`else
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rsp_reg_v <= 1'b0;
			rsp_reg_data <= {RFW{1'b0}};
		end else if (flush) begin
			rsp_reg_v <= 1'b0;
			rsp_reg_data <= {RFW{1'b0}};
		end else begin
			rsp_reg_v <= r_rsp_valid;
			rsp_reg_data <= r_rsp_data;
		end
	end
`endif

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

`ifdef SYNTH_KINTEX7
	wire unused_co = &{1'b0, rr_co, leaf_rsp_ready};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire unused_co = &{1'b0, rr_co, leaf_rsp_ready};
`else
	wire unused_co = &{1'b0, leaf_rsp_ready};
`endif
endmodule

`default_nettype wire
`endif
