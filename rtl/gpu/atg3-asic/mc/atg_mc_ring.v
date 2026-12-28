/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_ring: FPGA-only registered token-ring interconnect for atg_mc.
 *
 * Drop-in replacement for atg_mc_tree under SYNTH_KINTEX_ULTRASCALE when
 * USE_NOC_FABRIC == 0:
 *   - ROOT_CLIENT (DC) keeps its dedicated root channel s_* (ROOT_SPLIT).
 *   - Non-root clients form a unidirectional registered ring (1-to-1 FF-to-FF
 *     hops, 1 flit per 2 cycles per station via !out_v_r ready) with local
 *     2-to-1 fair arbitration and packet-level locking until last=1.
 *   - Responses shift down a registered daisy-chain (r_rsp_ready = 1) and
 *     are consumed at the matching client station.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_ring #(
	parameter NCLIENT = 2,
	parameter [NCLIENT-1:0] HIGH_MASK = {NCLIENT{1'b0}},
	parameter HAS_ROOT = 0,
	parameter ROOT_SPLIT = 0,
	parameter ROOT_KEEP = 0,
	parameter ROOT_CLIENT = 0,
	parameter HAS_BLT = 1,
	parameter TREE_L = 1,
	parameter RW = 1,
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter VRAM_AW = 32,
	parameter [ADDR_W-1:0] VRAM_BASE = {ADDR_W{1'b0}}
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire [NCLIENT-1:0] hold,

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

	output wire rsp_idle
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam FW = LB;
	localparam RFW = LB + 10 + RW + 1;
	localparam SPLIT_ROOT = (HAS_ROOT != 0 && ROOT_SPLIT != 0) ? 1 : 0;
	localparam NX = SPLIT_ROOT ? (NCLIENT - 1) : NCLIENT;

	/* Route encoding matching atg_mc_tree */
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

	/* Client leaves */
	wire [NX-1:0] leaf_req_valid;
	wire [NX-1:0] leaf_req_ready;
	wire [NX*FW-1:0] leaf_req_data;
	wire [NX-1:0] leaf_req_last;
	wire [NX-1:0] leaf_rsp_valid;
	wire [NX-1:0] leaf_rsp_ready;
	wire [NX*RFW-1:0] leaf_rsp_data;

	/* Registered flush fanout tree (FO <= 12 everywhere) */
	(* keep = "true", dont_touch = "true" *) reg [2:0] fl_q0;
	(* keep = "true", dont_touch = "true" *) reg [NCLIENT-1:0] fl_leaf_q;
	(* keep = "true", dont_touch = "true" *) reg [NX-1:0] fl_req_q;
	(* keep = "true", dont_touch = "true" *) reg [NX-1:0] fl_rsp_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fl_q0     <= 3'd0;
			fl_leaf_q <= {NCLIENT{1'b0}};
			fl_req_q  <= {NX{1'b0}};
			fl_rsp_q  <= {NX{1'b0}};
		end else begin
			fl_q0     <= {3{flush}};
			fl_leaf_q <= {NCLIENT{fl_q0[0]}};
			fl_req_q  <= {NX{fl_q0[1]}};
			fl_rsp_q  <= {NX{fl_q0[2]}};
		end
	end

	genvar c;
	generate
	for (c = 0; c < NCLIENT; c = c + 1) begin : g_client
		localparam [7:0] C8 = c;
		localparam [3:0] C4_HI = c >> 8;
		if (SPLIT_ROOT && c == ROOT_CLIENT) begin : g_root_split
			wire rc_rsp_ready_unused;
			atg_mc_amb2rt #(
				.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE), .RW(RW), .ROUTE(client_route(c)),
				.CLIENT(C8), .CLIENT_HI(C4_HI), .PRIO(HIGH_MASK[c] ? 1 : 0)
			) leaf_split (
`ifdef MUT_MC_NOKEEP
				.clk(clk), .rst_n(rst_n), .flush(fl_leaf_q[c]), .hold(hold[c]),
`else
				.clk(clk), .rst_n(rst_n), .flush(fl_leaf_q[c] && !(ROOT_KEEP != 0)), .hold(hold[c]),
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
		end else if (HAS_BLT == 0 && c == 1 && !(SPLIT_ROOT && ROOT_CLIENT == 1)) begin : g_blt_unused
			localparam J = (SPLIT_ROOT && c > ROOT_CLIENT) ? (c - 1) : c;
			assign c_req_ready[c] = 1'b0;
			assign c_rsp_valid[c] = 1'b0;
			assign c_rsp_write[c] = 1'b0;
			assign c_rsp_tag[c*8 +: 8] = 8'd0;
			assign c_rsp_rdata[c*LB +: LB] = {LB{1'b0}};
			assign c_rsp_error[c] = 1'b0;
			assign rsp_nocache[c] = 1'b0;
			assign leaf_req_valid[J] = 1'b0;
			assign leaf_req_data[J*FW +: FW] = {FW{1'b0}};
			assign leaf_req_last[J] = 1'b0;
			assign leaf_rsp_ready[J] = 1'b1;
			wire unused_blt = &{1'b0, leaf_req_ready[J], leaf_rsp_valid[J], leaf_rsp_data[J*RFW +: RFW],
				c_req_nocache[c], c_req_prot[c]};
		end else begin : g_ring_leaf
			localparam J = (SPLIT_ROOT && c > ROOT_CLIENT) ? (c - 1) : c;
			atg_mc_amb2rt #(
				.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE), .RW(RW), .ROUTE(client_route(c)),
				.CLIENT(C8), .CLIENT_HI(C4_HI), .PRIO(HIGH_MASK[c] ? 1 : 0)
			) leaf_ring (
				.clk(clk), .rst_n(rst_n), .flush(fl_leaf_q[c]), .hold(hold[c]),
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
				.t_req_valid(leaf_req_valid[J]), .t_req_ready(leaf_req_ready[J]),
				.t_req_data(leaf_req_data[J*FW +: FW]), .t_req_last(leaf_req_last[J]),
				.t_rsp_valid(leaf_rsp_valid[J]), .t_rsp_ready(leaf_rsp_ready[J]),
				.t_rsp_data(leaf_rsp_data[J*RFW +: RFW])
			);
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
	 * Request Token Ring:
	 * Station s=0 .. NX-1 connected strictly FF-to-FF to root (r_req_*).
	 * Each station holds 1 output register (out_v_r) and exposes registered
	 * in_ready (!out_v_r) to upstream, giving 1 flit per 2 cycles per link
	 * with zero combinational ready propagation across stations.
	 */
	/* verilator lint_off UNOPTFLAT */
	wire st_req_v [0:NX-1];
	wire st_req_rdy [0:NX-1];
	wire [FW-1:0] st_req_d [0:NX-1];
	wire st_req_l [0:NX-1];
	/* verilator lint_on UNOPTFLAT */

	genvar s;
	generate
	for (s = 0; s < NX; s = s + 1) begin : g_req_ring
		if (HAS_BLT == 0 && s == 1 && !(SPLIT_ROOT && ROOT_CLIENT <= 1)) begin : g_skip_blt
			if (s == 0) begin : g_s0
				assign st_req_v[s] = 1'b0;
				assign st_req_d[s] = {FW{1'b0}};
				assign st_req_l[s] = 1'b0;
			end else begin : g_spass
				assign st_req_v[s] = st_req_v[s-1];
				assign st_req_d[s] = st_req_d[s-1];
				assign st_req_l[s] = st_req_l[s-1];
				assign st_req_rdy[s-1] = st_req_rdy[s];
			end
			assign leaf_req_ready[s] = 1'b0;
		end else begin : g_node
			wire up_v, up_l;
			wire [FW-1:0] up_d;
			if (s == 0) begin : g_up0
				assign up_v = 1'b0;
				assign up_d = {FW{1'b0}};
				assign up_l = 1'b0;
			end else begin : g_upn
				assign up_v = st_req_v[s-1];
				assign up_d = st_req_d[s-1];
				assign up_l = st_req_l[s-1];
			end
			wire loc_v = leaf_req_valid[s];
			wire [FW-1:0] loc_d = leaf_req_data[s*FW +: FW];
			wire loc_l = leaf_req_last[s];
			wire dn_rdy = st_req_rdy[s];

			reg out_v_r, out_v_up_r, out_l_r;
			reg [FW-1:0] out_d_r;
			reg lock_up_r, lock_loc_r, turn_r;
			(* keep = "true", dont_touch = "true" *) reg [4:0] fl_st_q;
			(* keep = "true", dont_touch = "true" *) reg [9:0] out_v_n_g;
			(* keep = "true", dont_touch = "true" *) reg [9:0] lock_up_g, lock_loc_g, turn_g;

			wire can_take = !out_v_r;
			wire up_rdy   = can_take && !lock_loc_r && !(loc_v && !lock_up_r && turn_r);
			wire loc_rdy  = can_take && !lock_up_r  && !(up_v  && !lock_loc_r && !turn_r);
			wire take_up  = up_rdy && up_v;
			wire take_loc = loc_rdy && loc_v;

			if (s > 0) begin : g_up_rdy
				assign st_req_rdy[s-1] = up_rdy;
			end
			assign leaf_req_ready[s] = loc_rdy;

			wire next_out_v = out_v_r ? !dn_rdy : (take_up || take_loc);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					fl_st_q <= 5'd0;
				else
					fl_st_q <= {5{fl_req_q[s]}};
			end

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					out_v_r    <= 1'b0;
					out_v_up_r <= 1'b0;
					out_l_r    <= 1'b0;
					lock_up_r  <= 1'b0;
					lock_loc_r <= 1'b0;
					turn_r     <= 1'b0;
				end else if (fl_st_q[0]) begin
					out_v_r    <= 1'b0;
					out_v_up_r <= 1'b0;
					out_l_r    <= 1'b0;
					lock_up_r  <= 1'b0;
					lock_loc_r <= 1'b0;
					turn_r     <= 1'b0;
				end else begin
					out_v_r    <= next_out_v;
					out_v_up_r <= next_out_v;
					if (!out_v_r && (take_up || take_loc)) begin
						out_l_r <= take_up ? up_l : loc_l;
						if (take_up) begin
							lock_up_r <= !up_l;
							if (up_l && loc_v)
								turn_r <= 1'b1;
						end else begin
							lock_loc_r <= !loc_l;
							if (loc_l && up_v)
								turn_r <= 1'b0;
						end
					end
				end
			end

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					out_v_n_g <= 10'h3FF;
				else if (fl_st_q[1])
					out_v_n_g <= 10'h3FF;
				else
					out_v_n_g <= {10{!next_out_v}};
			end

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					lock_up_g <= 10'd0;
				else if (fl_st_q[2])
					lock_up_g <= 10'd0;
				else if (!out_v_r && take_up)
					lock_up_g <= {10{!up_l}};
			end

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					lock_loc_g <= 10'd0;
				else if (fl_st_q[3])
					lock_loc_g <= 10'd0;
				else if (!out_v_r && take_loc)
					lock_loc_g <= {10{!loc_l}};
			end

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					turn_g <= 10'd0;
				else if (fl_st_q[4])
					turn_g <= 10'd0;
				else if (!out_v_r && take_up && up_l && loc_v)
					turn_g <= 10'h3FF;
				else if (!out_v_r && take_loc && loc_l && up_v)
					turn_g <= 10'd0;
			end

			/* C(5,2) x C(5,2) = 100 distinct 4-subsets of out_v_n_g[9:0] for FO <= 14 */
			wire [9:0] ov_lp, ov_rp;
			assign ov_lp[0] = out_v_n_g[0] && out_v_n_g[1];
			assign ov_lp[1] = out_v_n_g[0] && out_v_n_g[2];
			assign ov_lp[2] = out_v_n_g[0] && out_v_n_g[3];
			assign ov_lp[3] = out_v_n_g[0] && out_v_n_g[4];
			assign ov_lp[4] = out_v_n_g[1] && out_v_n_g[2];
			assign ov_lp[5] = out_v_n_g[1] && out_v_n_g[3];
			assign ov_lp[6] = out_v_n_g[1] && out_v_n_g[4];
			assign ov_lp[7] = out_v_n_g[2] && out_v_n_g[3];
			assign ov_lp[8] = out_v_n_g[2] && out_v_n_g[4];
			assign ov_lp[9] = out_v_n_g[3] && out_v_n_g[4];
			assign ov_rp[0] = out_v_n_g[5] && out_v_n_g[6];
			assign ov_rp[1] = out_v_n_g[5] && out_v_n_g[7];
			assign ov_rp[2] = out_v_n_g[5] && out_v_n_g[8];
			assign ov_rp[3] = out_v_n_g[5] && out_v_n_g[9];
			assign ov_rp[4] = out_v_n_g[6] && out_v_n_g[7];
			assign ov_rp[5] = out_v_n_g[6] && out_v_n_g[8];
			assign ov_rp[6] = out_v_n_g[6] && out_v_n_g[9];
			assign ov_rp[7] = out_v_n_g[7] && out_v_n_g[8];
			assign ov_rp[8] = out_v_n_g[7] && out_v_n_g[9];
			assign ov_rp[9] = out_v_n_g[8] && out_v_n_g[9];
			wire [99:0] ov_q4;
			genvar g_oli, g_olj, g_dsl;
			for (g_oli = 0; g_oli < 10; g_oli = g_oli + 1) begin : g_ovl
				for (g_olj = 0; g_olj < 10; g_olj = g_olj + 1) begin : g_ovr
					assign ov_q4[g_oli*10 + g_olj] = ov_lp[g_oli] && ov_rp[g_olj];
				end
			end

			wire [9:0] tu_g;
			for (g_oli = 0; g_oli < 10; g_oli = g_oli + 1) begin : g_tug
				assign tu_g[g_oli] = up_v && !lock_loc_g[g_oli] && !(loc_v && !lock_up_g[g_oli] && turn_g[g_oli]);
			end

			localparam integer D_SLW = 6;
			localparam integer N_DSL = (FW + D_SLW - 1) / D_SLW;
			for (g_dsl = 0; g_dsl < N_DSL; g_dsl = g_dsl + 1) begin : g_od_sl
				localparam integer B0 = g_dsl * D_SLW;
				localparam integer BW = (B0 + D_SLW <= FW) ? D_SLW : (FW - B0);
				if (s == 0) begin : g_s0_d
					always @(posedge clk) begin
						if (ov_q4[g_dsl])
							out_d_r[B0 +: BW] <= loc_d[B0 +: BW];
					end
				end else begin : g_sn_d
					wire tu_sl = ov_q4[g_dsl] && tu_g[g_dsl / 9];
					always @(posedge clk) begin
						if (ov_q4[g_dsl])
							out_d_r[B0 +: BW] <= tu_sl ? up_d[B0 +: BW] : loc_d[B0 +: BW];
					end
				end
			end
			wire unused_node = &{1'b0, ov_q4, tu_g, up_d};

			assign st_req_v[s] = out_v_up_r;
			assign st_req_d[s] = out_d_r;
			assign st_req_l[s] = out_l_r;
		end
	end
	endgenerate

	assign r_req_valid = st_req_v[NX-1];
	assign r_req_data  = st_req_d[NX-1];
	assign r_req_last  = st_req_l[NX-1];
	assign st_req_rdy[NX-1] = r_req_ready;

	/*
	 * Response Daisy-Chain Ring:
	 * Root r_rsp_* shifts down 1 hop per cycle (r_rsp_ready = 1) and is
	 * absorbed at the station whose client_route(C) matches.
	 */
	/* verilator lint_off UNOPTFLAT */
	wire rsp_pipe_v [0:NX-1];
	wire [RFW-1:0] rsp_pipe_d [0:NX-1];
	/* verilator lint_on UNOPTFLAT */
	wire [NX-1:0] rsp_pipe_v_vec;

	generate
	for (s = 0; s < NX; s = s + 1) begin : g_rsp_ring
		localparam C = (SPLIT_ROOT && s >= ROOT_CLIENT) ? (s + 1) : s;
		if (HAS_BLT == 0 && s == 1 && !(SPLIT_ROOT && ROOT_CLIENT <= 1)) begin : g_rsp_skip_blt
			if (s == 0) begin : g_rsp_skip0
				assign rsp_pipe_v[s] = r_rsp_valid;
				assign rsp_pipe_d[s] = r_rsp_data;
			end else begin : g_rsp_skipn
				assign rsp_pipe_v[s] = rsp_pipe_v[s-1];
				assign rsp_pipe_d[s] = rsp_pipe_d[s-1];
			end
			assign leaf_rsp_valid[s] = 1'b0;
			assign leaf_rsp_data[s*RFW +: RFW] = {RFW{1'b0}};
		end else begin : g_rsp_node
			wire in_v;
			wire [RFW-1:0] in_d;
			if (s == 0) begin : g_in0
				assign in_v = r_rsp_valid;
				assign in_d = r_rsp_data;
			end else begin : g_inn
				assign in_v = rsp_pipe_v[s-1];
				assign in_d = rsp_pipe_d[s-1];
			end
			wire hit = in_v && (in_d[10 +: RW] == client_route(C));

			reg rv_r, hit_r;
			reg [RFW-1:0] rd_r;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					rv_r  <= 1'b0;
					hit_r <= 1'b0;
				end else if (fl_rsp_q[s]) begin
					rv_r  <= 1'b0;
					hit_r <= 1'b0;
				end else begin
					rv_r  <= in_v && !hit;
					hit_r <= hit;
				end
			end

			always @(posedge clk) begin
				rd_r <= in_d;
			end

			assign leaf_rsp_valid[s] = hit_r;
			assign leaf_rsp_data[s*RFW +: RFW] = rd_r;
			assign rsp_pipe_v[s] = rv_r;
			assign rsp_pipe_d[s] = rd_r;
		end
		assign rsp_pipe_v_vec[s] = rsp_pipe_v[s];
	end
	endgenerate

	assign r_rsp_ready = 1'b1;
	assign rsp_idle = !r_rsp_valid && !(|rsp_pipe_v_vec) && !(|leaf_rsp_valid);

	wire unused_leaf_rsp_rdy = &{1'b0, leaf_rsp_ready, rsp_pipe_d[NX-1]};
endmodule

`default_nettype wire
