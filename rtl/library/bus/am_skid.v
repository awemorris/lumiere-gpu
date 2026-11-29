/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_skid: A full registered skid buffer (register slice) providing zero-bubble
 * 100% throughput while completely isolating both forward (valid/data) and
 * reverse (ready) paths using flip-flops.
 *
 * Both in_ready and out_valid/out_data are driven directly from registers,
 * breaking all combinational paths between upstream and downstream interfaces.
 * Internal 2-entry capacity ensures that when downstream deasserts out_ready,
 * in-flight data accepted via in_ready is captured into the skid register without loss.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_skid #(
	parameter W = 32,
	parameter WIDTH = W,
	parameter RST_DATA = 1
) (
	input wire clk,
	input wire rst_n,

	input wire in_valid,
	output reg in_ready,
	input wire [WIDTH-1:0] in_data,

	output reg out_valid,
	input wire out_ready,
	(* max_fanout = 24 *) output reg [WIDTH-1:0] out_data
);
	(* max_fanout = 24 *) reg [WIDTH-1:0] skid_data;
	reg skid_valid;

`ifdef SYNTH_ASIC
	localparam integer SL_W = 7;
	localparam integer FULL_SL = WIDTH / SL_W;
	localparam integer REM_W   = WIDTH - FULL_SL * SL_W;
	localparam integer SKID_SL = FULL_SL + ((REM_W > 0) ? 1 : 0);
	localparam integer GRP_SZ  = 4;
	localparam integer N_GRP   = (SKID_SL + GRP_SZ - 1) / GRP_SZ;
	localparam integer Q_SZ    = 2;
	localparam integer N_QUAD  = (N_GRP + Q_SZ - 1) / Q_SZ;
	localparam integer TOP_SZ  = 3;
	localparam integer N_TOP   = (N_QUAD + TOP_SZ - 1) / TOP_SZ;

	(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0]   skid_valid_t;
	(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0]   out_valid_t;
	(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0]   in_ready_t;

	(* keep = "true", dont_touch = "true" *) reg [N_QUAD-1:0]  skid_valid_q;
	(* keep = "true", dont_touch = "true" *) reg [N_QUAD-1:0]  out_valid_q;
	(* keep = "true", dont_touch = "true" *) reg [N_QUAD-1:0]  in_ready_q;

	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0]   skid_valid_g;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0]   out_valid_g;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0]   in_ready_g;

	(* keep = "true", dont_touch = "true" *) reg [SKID_SL-1:0] skid_valid_sl;
	(* keep = "true", dont_touch = "true" *) reg [SKID_SL-1:0] in_ready_sl;

	wire [N_TOP-1:0] t_skid_rdy;
	wire [N_TOP-1:0] t_pass_ok;
	wire [N_TOP-1:0] t_in_rdy;

	wire [N_QUAD-1:0] q_skid_rdy;
	wire [N_QUAD-1:0] q_pass_ok;
	wire [N_QUAD-1:0] q_in_rdy;

	wire [N_GRP-1:0] g_skid_rdy;
	wire [N_GRP-1:0] g_pass_ok;
	wire [N_GRP-1:0] g_in_rdy;
	wire [N_GRP-1:0] g_set_skid;
	wire [N_GRP-1:0] g_clr_skid;

	wire [SKID_SL-1:0] load_out_v;
	wire [SKID_SL-1:0] load_skid_v;
	wire [WIDTH-1:0]   next_out_v;

	genvar gt, gq, gg, gs;
	generate
		for (gt = 0; gt < N_TOP; gt = gt + 1) begin : g_top
			assign t_skid_rdy[gt] = skid_valid_t[gt] && out_ready;
			assign t_pass_ok[gt]  = out_ready || !out_valid_t[gt];
			assign t_in_rdy[gt]   = in_valid && in_ready_t[gt];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_t[gt] <= 1'b0;
					out_valid_t[gt]  <= 1'b0;
					in_ready_t[gt]   <= 1'b1;
				end else begin
					if (t_skid_rdy[gt]) begin
						out_valid_t[gt]  <= 1'b1;
						skid_valid_t[gt] <= 1'b0;
						in_ready_t[gt]   <= 1'b1;
					end else if (!skid_valid_t[gt] && t_pass_ok[gt]) begin
						out_valid_t[gt] <= in_valid;
					end else if (!skid_valid_t[gt] && t_in_rdy[gt]) begin
						skid_valid_t[gt] <= 1'b1;
						in_ready_t[gt]   <= 1'b0;
					end
				end
			end
		end

		for (gq = 0; gq < N_QUAD; gq = gq + 1) begin : g_quad
			localparam integer TIDX = gq / TOP_SZ;
			assign q_skid_rdy[gq] = t_skid_rdy[TIDX] && skid_valid_q[gq];
			assign q_pass_ok[gq]  = t_pass_ok[TIDX] || !out_valid_q[gq];
			assign q_in_rdy[gq]   = t_in_rdy[TIDX] && in_ready_q[gq];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_q[gq] <= 1'b0;
					out_valid_q[gq]  <= 1'b0;
					in_ready_q[gq]   <= 1'b1;
				end else begin
					if (q_skid_rdy[gq]) begin
						out_valid_q[gq]  <= 1'b1;
						skid_valid_q[gq] <= 1'b0;
						in_ready_q[gq]   <= 1'b1;
					end else if (!skid_valid_q[gq] && q_pass_ok[gq]) begin
						out_valid_q[gq] <= t_in_rdy[TIDX];
					end else if (!skid_valid_q[gq] && q_in_rdy[gq]) begin
						skid_valid_q[gq] <= 1'b1;
						in_ready_q[gq]   <= 1'b0;
					end
				end
			end
		end

		for (gg = 0; gg < N_GRP; gg = gg + 1) begin : g_grp
			localparam integer QIDX = gg / Q_SZ;
			assign g_skid_rdy[gg] = q_skid_rdy[QIDX] && skid_valid_g[gg];
			assign g_pass_ok[gg]  = q_pass_ok[QIDX] || !out_valid_g[gg];
			assign g_in_rdy[gg]   = q_in_rdy[QIDX] && in_ready_g[gg];
			assign g_set_skid[gg] = !skid_valid_g[gg] && !g_pass_ok[gg] && g_in_rdy[gg];
			assign g_clr_skid[gg] = g_skid_rdy[gg];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_g[gg] <= 1'b0;
					out_valid_g[gg]  <= 1'b0;
					in_ready_g[gg]   <= 1'b1;
				end else begin
					if (g_clr_skid[gg]) begin
						out_valid_g[gg]  <= 1'b1;
						skid_valid_g[gg] <= 1'b0;
						in_ready_g[gg]   <= 1'b1;
					end else if (!skid_valid_g[gg] && g_pass_ok[gg]) begin
						out_valid_g[gg] <= q_in_rdy[QIDX];
					end else if (g_set_skid[gg]) begin
						skid_valid_g[gg] <= 1'b1;
						in_ready_g[gg]   <= 1'b0;
					end
				end
			end
		end

		for (gs = 0; gs < FULL_SL; gs = gs + 1) begin : g_full
			localparam integer GIDX = gs / GRP_SZ;
			assign load_out_v[gs]  = (g_skid_rdy[GIDX] && skid_valid_sl[gs]) ||
				(!skid_valid_sl[gs] && g_in_rdy[GIDX] && g_pass_ok[GIDX]);
			assign load_skid_v[gs] = g_in_rdy[GIDX] && in_ready_sl[gs];
			assign next_out_v[gs*SL_W +: SL_W] = skid_valid_sl[gs] ?
				skid_data[gs*SL_W +: SL_W] : in_data[gs*SL_W +: SL_W];
			if (RST_DATA != 0) begin : g_rst
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						out_data[gs*SL_W +: SL_W]  <= {SL_W{1'b0}};
						skid_data[gs*SL_W +: SL_W] <= {SL_W{1'b0}};
					end else begin
						if (load_out_v[gs])
							out_data[gs*SL_W +: SL_W] <= next_out_v[gs*SL_W +: SL_W];
						if (load_skid_v[gs])
							skid_data[gs*SL_W +: SL_W] <= in_data[gs*SL_W +: SL_W];
					end
				end
			end else begin : g_norst
				always @(posedge clk) begin
					if (load_out_v[gs])
						out_data[gs*SL_W +: SL_W] <= next_out_v[gs*SL_W +: SL_W];
					if (load_skid_v[gs])
						skid_data[gs*SL_W +: SL_W] <= in_data[gs*SL_W +: SL_W];
				end
			end
		end
		if (REM_W > 0) begin : g_rem
			localparam integer R0 = FULL_SL * SL_W;
			localparam integer RS = FULL_SL;
			localparam integer GIDX = RS / GRP_SZ;
			assign load_out_v[RS]  = (g_skid_rdy[GIDX] && skid_valid_sl[RS]) ||
				(!skid_valid_sl[RS] && g_in_rdy[GIDX] && g_pass_ok[GIDX]);
			assign load_skid_v[RS] = g_in_rdy[GIDX] && in_ready_sl[RS];
			assign next_out_v[R0 +: REM_W] = skid_valid_sl[RS] ?
				skid_data[R0 +: REM_W] : in_data[R0 +: REM_W];
			if (RST_DATA != 0) begin : g_rst_r
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						out_data[R0 +: REM_W]  <= {REM_W{1'b0}};
						skid_data[R0 +: REM_W] <= {REM_W{1'b0}};
					end else begin
						if (load_out_v[RS])
							out_data[R0 +: REM_W] <= next_out_v[R0 +: REM_W];
						if (load_skid_v[RS])
							skid_data[R0 +: REM_W] <= in_data[R0 +: REM_W];
					end
				end
			end else begin : g_norst_r
				always @(posedge clk) begin
					if (load_out_v[RS])
						out_data[R0 +: REM_W] <= next_out_v[R0 +: REM_W];
					if (load_skid_v[RS])
						skid_data[R0 +: REM_W] <= in_data[R0 +: REM_W];
				end
			end
		end

		for (gs = 0; gs < SKID_SL; gs = gs + 1) begin : g_sl_ctl
			localparam integer GIDX = gs / GRP_SZ;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_sl[gs] <= 1'b0;
					in_ready_sl[gs]   <= 1'b1;
				end else begin
					if (g_clr_skid[GIDX]) begin
						skid_valid_sl[gs] <= 1'b0;
						in_ready_sl[gs]   <= 1'b1;
					end else if (g_set_skid[GIDX]) begin
						skid_valid_sl[gs] <= 1'b1;
						in_ready_sl[gs]   <= 1'b0;
					end
				end
			end
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			in_ready   <= 1'b1;
			out_valid  <= 1'b0;
			skid_valid <= 1'b0;
		end else begin
			if (skid_valid) begin
				if (out_ready) begin
					out_valid  <= 1'b1;
					skid_valid <= 1'b0;
					in_ready   <= 1'b1;
				end
			end else begin
				if (out_ready || !out_valid) begin
					out_valid <= in_valid;
				end else if (in_valid && in_ready) begin
					skid_valid <= 1'b1;
					in_ready   <= 1'b0;
				end
			end
		end
	end
`else
	localparam integer SL_W = 16;
	localparam integer FULL_SL = (WIDTH > 32) ? (WIDTH / SL_W) : 0;
	localparam integer REM_W   = (WIDTH > 32) ? (WIDTH - FULL_SL * SL_W) : WIDTH;
	localparam integer SKID_SL = FULL_SL + ((REM_W > 0) ? 1 : 0);

	(* keep = "true", dont_touch = "true" *) reg [SKID_SL-1:0] skid_valid_sl;
	(* keep = "true", dont_touch = "true" *) reg [SKID_SL-1:0] out_valid_sl;
	(* keep = "true", dont_touch = "true" *) reg [SKID_SL-1:0] in_ready_sl;

	wire [SKID_SL-1:0] load_out_v;
	wire [SKID_SL-1:0] load_skid_v;
	wire [WIDTH-1:0]   next_out_v;

	genvar gs;
	generate
		for (gs = 0; gs < FULL_SL; gs = gs + 1) begin : g_full
			assign load_out_v[gs] = skid_valid_sl[gs] ? out_ready :
				(in_valid && (out_ready || !out_valid_sl[gs]));
			assign load_skid_v[gs] = in_valid && in_ready_sl[gs];
			assign next_out_v[gs*SL_W +: SL_W] = skid_valid_sl[gs] ?
				skid_data[gs*SL_W +: SL_W] : in_data[gs*SL_W +: SL_W];
			if (RST_DATA != 0) begin : g_rst
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						out_data[gs*SL_W +: SL_W]  <= {SL_W{1'b0}};
						skid_data[gs*SL_W +: SL_W] <= {SL_W{1'b0}};
					end else begin
						if (load_out_v[gs])
							out_data[gs*SL_W +: SL_W] <= next_out_v[gs*SL_W +: SL_W];
						if (load_skid_v[gs])
							skid_data[gs*SL_W +: SL_W] <= in_data[gs*SL_W +: SL_W];
					end
				end
			end else begin : g_norst
				always @(posedge clk) begin
					if (load_out_v[gs])
						out_data[gs*SL_W +: SL_W] <= next_out_v[gs*SL_W +: SL_W];
					if (load_skid_v[gs])
						skid_data[gs*SL_W +: SL_W] <= in_data[gs*SL_W +: SL_W];
				end
			end
		end
		if (REM_W > 0) begin : g_rem
			localparam integer R0 = FULL_SL * SL_W;
			localparam integer RS = FULL_SL;
			assign load_out_v[RS] = skid_valid_sl[RS] ? out_ready :
				(in_valid && (out_ready || !out_valid_sl[RS]));
			assign load_skid_v[RS] = in_valid && in_ready_sl[RS];
			assign next_out_v[R0 +: REM_W] = skid_valid_sl[RS] ?
				skid_data[R0 +: REM_W] : in_data[R0 +: REM_W];
			if (RST_DATA != 0) begin : g_rst_r
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						out_data[R0 +: REM_W]  <= {REM_W{1'b0}};
						skid_data[R0 +: REM_W] <= {REM_W{1'b0}};
					end else begin
						if (load_out_v[RS])
							out_data[R0 +: REM_W] <= next_out_v[R0 +: REM_W];
						if (load_skid_v[RS])
							skid_data[R0 +: REM_W] <= in_data[R0 +: REM_W];
					end
				end
			end else begin : g_norst_r
				always @(posedge clk) begin
					if (load_out_v[RS])
						out_data[R0 +: REM_W] <= next_out_v[R0 +: REM_W];
					if (load_skid_v[RS])
						skid_data[R0 +: REM_W] <= in_data[R0 +: REM_W];
				end
			end
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			in_ready      <= 1'b1;
			out_valid     <= 1'b0;
			skid_valid    <= 1'b0;
			skid_valid_sl <= {SKID_SL{1'b0}};
			out_valid_sl  <= {SKID_SL{1'b0}};
			in_ready_sl   <= {SKID_SL{1'b1}};
		end else begin
			if (skid_valid) begin
				if (out_ready) begin
					out_valid     <= 1'b1;
					skid_valid    <= 1'b0;
					in_ready      <= 1'b1;
					out_valid_sl  <= {SKID_SL{1'b1}};
					skid_valid_sl <= {SKID_SL{1'b0}};
					in_ready_sl   <= {SKID_SL{1'b1}};
				end
			end else begin
				if (out_ready || !out_valid) begin
					out_valid    <= in_valid;
					out_valid_sl <= {SKID_SL{in_valid}};
				end else if (in_valid && in_ready) begin
					skid_valid    <= 1'b1;
					in_ready      <= 1'b0;
					skid_valid_sl <= {SKID_SL{1'b1}};
					in_ready_sl   <= {SKID_SL{1'b0}};
				end
			end
		end
	end
`endif

endmodule

`default_nettype wire
