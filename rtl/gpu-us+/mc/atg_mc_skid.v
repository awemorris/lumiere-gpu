/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_skid: Synchronous-flush 2-entry skid buffer (<= 6 CMOS3 depth for
 * all supported widths, <= 15 fanout on every internal FF, combinational gate,
 * and input port).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_skid #(
	parameter WIDTH    = 32,
	parameter RST_DATA = 0
) (
	input  wire             clk,
	input  wire             rst_n,
	input  wire             flush,
	input  wire             in_valid,
	output wire             in_ready,
	output wire             in_ready_b,
	output wire             in_ready_c,
	input  wire [WIDTH-1:0] in_data,
	output wire             out_valid,
	output wire             out_valid_b,
	input  wire             out_ready,
	output wire [WIDTH-1:0] out_data
);
	localparam integer SL_W    = 6;
	localparam integer GRP_SZ  = 2;
	localparam integer SKID_SL = (WIDTH + SL_W - 1) / SL_W;
	localparam integer FULL_SL = WIDTH / SL_W;
	localparam integer REM_W   = WIDTH - FULL_SL * SL_W;
	localparam integer N_GRP   = (SKID_SL + GRP_SZ - 1) / GRP_SZ;
	localparam integer USE_Q   = (N_GRP > 6) ? 1 : 0;
	localparam integer Q_SZ    = 3;
	localparam integer N_QUAD  = (USE_Q != 0) ? ((N_GRP + Q_SZ - 1) / Q_SZ) : 1;
	localparam integer TOP_SZ  = 10;
	localparam integer N_TOP   = (USE_Q != 0) ? ((N_QUAD + TOP_SZ - 1) / TOP_SZ) : 1;

	reg [WIDTH-1:0] out_data_r;
	reg [WIDTH-1:0] skid_data;
	assign out_data = out_data_r;

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_TOP-1:0]  flush_t_q;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_QUAD-1:0] flush_q_q;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_GRP-1:0]  flush_g_q;

	generate
		if (USE_Q != 0) begin : g_fl_pre
`ifndef SYNTH_KINTEX_ULTRASCALE
			(* keep = "true", dont_touch = "true" *)
`endif
			reg [4:0] flush_p_q;
			localparam integer T_GRP = N_GRP / 3;
			localparam integer M_GRP = N_GRP / 3;
			localparam integer H_GRP = N_GRP - T_GRP - M_GRP;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					flush_p_q <= 5'd0;
					flush_t_q <= {N_TOP{1'b0}};
					flush_q_q <= {N_QUAD{1'b0}};
					flush_g_q <= {N_GRP{1'b0}};
				end else begin
					flush_p_q <= {5{flush}};
					flush_t_q <= {N_TOP{flush_p_q[0]}};
					flush_q_q <= {N_QUAD{flush_p_q[1]}};
					flush_g_q <= {{H_GRP{flush_p_q[4]}}, {M_GRP{flush_p_q[3]}}, {T_GRP{flush_p_q[2]}}};
				end
			end
		end else begin : g_fl_dir
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					flush_t_q <= {N_TOP{1'b0}};
					flush_q_q <= {N_QUAD{1'b0}};
					flush_g_q <= {N_GRP{1'b0}};
				end else begin
					flush_t_q <= {N_TOP{flush}};
					flush_q_q <= {N_QUAD{flush}};
					flush_g_q <= {N_GRP{flush}};
				end
			end
		end
	endgenerate

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_TOP-1:0]   skid_valid_t, out_valid_t, in_ready_t;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg               in_ready_ext_q;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_QUAD-1:0]  skid_valid_q, out_valid_q, in_ready_q;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_GRP-1:0]   skid_valid_g, out_valid_g, in_ready_g;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [SKID_SL-1:0] skid_valid_sl, in_ready_sl;

	assign in_ready    = in_ready_ext_q;
	assign in_ready_b  = in_ready_g[N_GRP-1];
	assign in_ready_c  = in_ready_g[(N_GRP >= 2) ? 1 : 0];
	assign out_valid   = out_valid_t[0];
	assign out_valid_b = out_valid_g[N_GRP-1];

	/* Polarity-alternating control tree: 1 gate per tree level -> depth <= 6 */
	wire [N_TOP-1:0]   t_clr_n, t_pass_n, t_in_n, t_set_p;
	wire [N_QUAD-1:0]  q_clr_p, q_pass_p, q_in_p, q_set_n;
	wire [N_GRP-1:0]   g_clr_n, g_pass_n, g_in_n, g_set_p;
	wire [SKID_SL-1:0] load_out_v, load_skid_v;
	wire [WIDTH-1:0]   next_out_v;

	genvar gt, gq, gg, gs;
	generate
		for (gt = 0; gt < N_TOP; gt = gt + 1) begin : g_top
			assign t_clr_n[gt]  = !(skid_valid_t[gt] && out_ready);
			assign t_pass_n[gt] = !(in_ready_t[gt] && (out_ready || !out_valid_t[gt]));
			assign t_in_n[gt]   = !(in_valid && in_ready_t[gt]);
			assign t_set_p[gt]  = !t_in_n[gt] && !out_ready && out_valid_t[gt];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_t[gt] <= 1'b0;
					out_valid_t[gt]  <= 1'b0;
					in_ready_t[gt]   <= 1'b1;
					if (gt == 0)
						in_ready_ext_q <= 1'b1;
				end else if (flush_t_q[gt]) begin
					skid_valid_t[gt] <= 1'b0;
					out_valid_t[gt]  <= 1'b0;
					in_ready_t[gt]   <= 1'b1;
					if (gt == 0)
						in_ready_ext_q <= 1'b1;
				end else begin
					if (!t_clr_n[gt]) begin
						out_valid_t[gt]  <= 1'b1;
						skid_valid_t[gt] <= 1'b0;
						in_ready_t[gt]   <= 1'b1;
						if (gt == 0)
							in_ready_ext_q <= 1'b1;
					end else if (!t_pass_n[gt]) begin
						out_valid_t[gt] <= !t_in_n[gt];
					end else if (t_set_p[gt]) begin
						skid_valid_t[gt] <= 1'b1;
						in_ready_t[gt]   <= 1'b0;
						if (gt == 0)
							in_ready_ext_q <= 1'b0;
					end
				end
			end
		end

		if (USE_Q != 0) begin : g_has_q
			for (gq = 0; gq < N_QUAD; gq = gq + 1) begin : g_quad
				localparam integer TIDX = gq / TOP_SZ;
				assign q_clr_p[gq]  = !t_clr_n[TIDX]  && skid_valid_q[gq];
				assign q_pass_p[gq] = !t_pass_n[TIDX] && in_ready_q[gq];
				assign q_in_p[gq]   = !t_in_n[TIDX]   && in_ready_q[gq];
				assign q_set_n[gq]  = !(t_set_p[TIDX] && in_ready_q[gq]);
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						skid_valid_q[gq] <= 1'b0;
						out_valid_q[gq]  <= 1'b0;
						in_ready_q[gq]   <= 1'b1;
					end else if (flush_q_q[gq]) begin
						skid_valid_q[gq] <= 1'b0;
						out_valid_q[gq]  <= 1'b0;
						in_ready_q[gq]   <= 1'b1;
					end else begin
						if (q_clr_p[gq]) begin
							out_valid_q[gq]  <= 1'b1;
							skid_valid_q[gq] <= 1'b0;
							in_ready_q[gq]   <= 1'b1;
						end else if (q_pass_p[gq]) begin
							out_valid_q[gq] <= q_in_p[gq];
						end else if (!q_set_n[gq]) begin
							skid_valid_q[gq] <= 1'b1;
							in_ready_q[gq]   <= 1'b0;
						end
					end
				end
			end
		end else begin : g_no_q
			assign q_clr_p[0]  = !t_clr_n[0];
			assign q_pass_p[0] = !t_pass_n[0];
			assign q_in_p[0]   = !t_in_n[0];
			assign q_set_n[0]  = !t_set_p[0];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_q[0] <= 1'b0;
					out_valid_q[0]  <= 1'b0;
					in_ready_q[0]   <= 1'b1;
				end else if (flush_q_q[0]) begin
					skid_valid_q[0] <= 1'b0;
					out_valid_q[0]  <= 1'b0;
					in_ready_q[0]   <= 1'b1;
				end
			end
		end

		for (gg = 0; gg < N_GRP; gg = gg + 1) begin : g_grp
			localparam integer QIDX = (USE_Q != 0) ? (gg / Q_SZ) : 0;
			assign g_clr_n[gg]  = !(q_clr_p[QIDX]  && skid_valid_g[gg]);
			assign g_pass_n[gg] = !(q_pass_p[QIDX] && in_ready_g[gg]);
			assign g_in_n[gg]   = !(q_in_p[QIDX]   && in_ready_g[gg]);
			assign g_set_p[gg]  = !q_set_n[QIDX]   && in_ready_g[gg];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_g[gg] <= 1'b0;
					out_valid_g[gg]  <= 1'b0;
					in_ready_g[gg]   <= 1'b1;
				end else if (flush_g_q[gg]) begin
					skid_valid_g[gg] <= 1'b0;
					out_valid_g[gg]  <= 1'b0;
					in_ready_g[gg]   <= 1'b1;
				end else begin
					if (!g_clr_n[gg]) begin
						out_valid_g[gg]  <= 1'b1;
						skid_valid_g[gg] <= 1'b0;
						in_ready_g[gg]   <= 1'b1;
					end else if (!g_pass_n[gg]) begin
						out_valid_g[gg] <= !g_in_n[gg];
					end else if (g_set_p[gg]) begin
						skid_valid_g[gg] <= 1'b1;
						in_ready_g[gg]   <= 1'b0;
					end
				end
			end
		end

		for (gs = 0; gs < FULL_SL; gs = gs + 1) begin : g_full
			localparam integer GIDX = gs / GRP_SZ;
			assign load_out_v[gs]  = (!g_clr_n[GIDX] && skid_valid_sl[gs]) ||
				(!skid_valid_sl[gs] && !g_in_n[GIDX] && !g_pass_n[GIDX]);
			assign load_skid_v[gs] = !g_in_n[GIDX] && in_ready_sl[gs];
			assign next_out_v[gs*SL_W +: SL_W] = skid_valid_sl[gs] ?
				skid_data[gs*SL_W +: SL_W] : in_data[gs*SL_W +: SL_W];
			if (RST_DATA != 0) begin : g_rst
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						out_data_r[gs*SL_W +: SL_W] <= {SL_W{1'b0}};
						skid_data[gs*SL_W +: SL_W]  <= {SL_W{1'b0}};
					end else begin
						if (load_out_v[gs])
							out_data_r[gs*SL_W +: SL_W] <= next_out_v[gs*SL_W +: SL_W];
						if (load_skid_v[gs])
							skid_data[gs*SL_W +: SL_W] <= in_data[gs*SL_W +: SL_W];
					end
				end
			end else begin : g_norst
				always @(posedge clk) begin
					if (load_out_v[gs])
						out_data_r[gs*SL_W +: SL_W] <= next_out_v[gs*SL_W +: SL_W];
					if (load_skid_v[gs])
						skid_data[gs*SL_W +: SL_W] <= in_data[gs*SL_W +: SL_W];
				end
			end
		end

		if (REM_W > 0) begin : g_rem
			localparam integer R0   = FULL_SL * SL_W;
			localparam integer RS   = FULL_SL;
			localparam integer GIDX = RS / GRP_SZ;
			assign load_out_v[RS]  = (!g_clr_n[GIDX] && skid_valid_sl[RS]) ||
				(!skid_valid_sl[RS] && !g_in_n[GIDX] && !g_pass_n[GIDX]);
			assign load_skid_v[RS] = !g_in_n[GIDX] && in_ready_sl[RS];
			assign next_out_v[R0 +: REM_W] = skid_valid_sl[RS] ?
				skid_data[R0 +: REM_W] : in_data[R0 +: REM_W];
			if (RST_DATA != 0) begin : g_rst_r
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						out_data_r[R0 +: REM_W] <= {REM_W{1'b0}};
						skid_data[R0 +: REM_W]  <= {REM_W{1'b0}};
					end else begin
						if (load_out_v[RS])
							out_data_r[R0 +: REM_W] <= next_out_v[R0 +: REM_W];
						if (load_skid_v[RS])
							skid_data[R0 +: REM_W] <= in_data[R0 +: REM_W];
					end
				end
			end else begin : g_norst_r
				always @(posedge clk) begin
					if (load_out_v[RS])
						out_data_r[R0 +: REM_W] <= next_out_v[R0 +: REM_W];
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
				end else if (flush_g_q[GIDX]) begin
					skid_valid_sl[gs] <= 1'b0;
					in_ready_sl[gs]   <= 1'b1;
				end else begin
					if (!g_clr_n[GIDX]) begin
						skid_valid_sl[gs] <= 1'b0;
						in_ready_sl[gs]   <= 1'b1;
					end else if (g_set_p[GIDX]) begin
						skid_valid_sl[gs] <= 1'b1;
						in_ready_sl[gs]   <= 1'b0;
					end
				end
			end
		end
	endgenerate
endmodule

`default_nettype wire
