/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_amb_to_rt: GPU SU-tile leaf adapter turning one client's AMB port
 * into NoC flit packets and back (ASIC-optimized extension of am_amb_to_rt).
 *
 * Full flop-to-flop boundaries (upstream/downstream am_skid + registered
 * response path): Feedthrough == 0, Depth <= 12, Fanout <= 16, RstInD/EN == 0.
 *
 * Response flit layout:
 *   [0]                write
 *   [1]                error
 *   [9:2]              tag
 *   [10+RW-1:10]       route bits
 *   [10+RW+LB-1:10+RW] rdata (LINE_BITS)
 *   [10+RW+LB]         rsp_nocache (MSB, RFW = LINE_BYTES * 8 + 10 + RW + 1)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_amb_to_rt #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter VRAM_AW = 32,	/* address bits of the VRAM window (LINE_SHIFT < VRAM_AW <= ADDR_W) */
	parameter [ADDR_W-1:0] VRAM_BASE = {ADDR_W{1'b0}},	/* the window's base (aligned to its size) */
	parameter RW = 1,	/* route bits */
	parameter [RW-1:0] ROUTE = {RW{1'b0}},
	parameter [7:0] CLIENT = 8'd0,
	parameter [3:0] CLIENT_HI = 4'd0,
	parameter PRIO = 0,
	parameter FW = LINE_BYTES * 8,	/* request flit width (a line) */
	parameter RFW = LINE_BYTES * 8 + 10 + RW + 1	/* response flit width (+1 MSB rsp_nocache) */
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire hold,	/* start no new packet (quiesce); a write's data flit still goes */

	/* The client's AMB port (this module is its server side). */
	input wire req_valid,
	output wire req_ready,
	input wire req_write,
	input wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	input wire [LINE_BYTES-1:0] req_be,
	input wire [LINE_BYTES*8-1:0] req_wdata,
	input wire [7:0] req_tag,
	input wire req_chk,	/* session protection: held with the request like the rest */
	input wire req_tbl,
	input wire [5:0] req_slot,
	input wire [3:0] req_session,
	input wire [1:0] req_exec_type,
	output reg rsp_valid,
	output reg rsp_write,
	output reg [7:0] rsp_tag,
	output reg [LINE_BYTES*8-1:0] rsp_rdata,
	output reg rsp_error,
	output reg rsp_nocache,

	/* The tree. */
	output wire t_req_valid,
	input wire t_req_ready,
	output wire [FW-1:0] t_req_data,
	output wire t_req_last,
	input wire t_rsp_valid,
	output wire t_rsp_ready,
	input wire [RFW-1:0] t_rsp_data
);
	localparam LA_FULL = ADDR_W - LINE_SHIFT;
	localparam LAW = VRAM_AW - LINE_SHIFT;
	localparam HW = 20 + RW + LAW + LINE_BYTES + 7;
	localparam EXTHW = HW + 10;	/* +{req_exec_type[1:0], req_session[3:0], CLIENT_HI[3:0]} */
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam IN_W = 1 + LA_FULL + LINE_BYTES + LINE_BITS + 8 + 1 + 1 + 6 + 4 + 2;

	/* Upstream input skid isolates req_* -> t_req_* and t_req_ready -> req_ready */
	wire sk_v, sk_r;
	wire sk_write;
	wire [LA_FULL-1:0] sk_line;
	wire [LINE_BYTES-1:0] sk_be;
	wire [LINE_BITS-1:0] sk_wdata;
	wire [7:0] sk_tag;
	wire sk_chk, sk_tbl;
	wire [5:0] sk_slot;
	wire [3:0] sk_session;
	wire [1:0] sk_exec_type;

	am_skid #(.WIDTH(IN_W), .RST_DATA(0)) u_in_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(req_valid), .in_ready(req_ready),
		.in_data({req_write, req_line, req_be, req_wdata, req_tag,
			req_chk, req_tbl, req_slot, req_session, req_exec_type}),
		.out_valid(sk_v), .out_ready(sk_r),
		.out_data({sk_write, sk_line, sk_be, sk_wdata, sk_tag,
			sk_chk, sk_tbl, sk_slot, sk_session, sk_exec_type})
	);

	wire outside;
	generate
	if (VRAM_AW < ADDR_W) begin : g_window
		assign outside = sk_line[LA_FULL-1:LAW] != VRAM_BASE[ADDR_W-1:VRAM_AW];
		wire unused_base = &{1'b0, VRAM_BASE[VRAM_AW-1:0]};
	end else begin : g_flat
		assign outside = 1'b0;
		wire unused_base = &{1'b0, VRAM_BASE};
	end
	endgenerate

	wire [EXTHW-1:0] header = {sk_exec_type, sk_session, CLIENT_HI,
		sk_slot, sk_tbl, sk_be, sk_line[LAW-1:0], ROUTE, CLIENT, sk_tag,
		sk_chk, outside, sk_write, PRIO != 0};

	/* 0: header goes next, 1: write data flit goes next. */
	reg data_phase;
	(* keep = "true", dont_touch = "true" *) reg flush_q;
	wire out_sk_v, out_sk_r;
	wire [FW-1:0] out_sk_data;
	wire out_sk_last;

	wire go = data_phase || !hold;
	assign out_sk_v = sk_v && go && !flush_q;
	assign out_sk_last = data_phase || !sk_write;
	assign sk_r = flush_q ? 1'b1 : (out_sk_r && out_sk_last && go);

	/* Fanout-balanced data_phase tree (<= 16 per leaf, <= 6 per group) */
	localparam integer DP_SLW_LO = 8;
	localparam integer DP_LO_END = ((EXTHW + DP_SLW_LO - 1) / DP_SLW_LO) * DP_SLW_LO;
	localparam integer DP_NSL_LO = DP_LO_END / DP_SLW_LO;
	localparam integer DP_SLW_HI = 16;
	localparam integer DP_REM    = FW - DP_LO_END;
	localparam integer DP_NSL_HI = (DP_REM + DP_SLW_HI - 1) / DP_SLW_HI;
	localparam integer DP_NSL    = DP_NSL_LO + DP_NSL_HI;
	localparam integer DP_GSZ    = 10;
	localparam integer DP_NGRP   = (DP_NSL + DP_GSZ - 1) / DP_GSZ;

	wire [DP_LO_END-1:0] hdr_padded = {{(DP_LO_END - EXTHW){1'b0}}, header};
	(* keep = "true", dont_touch = "true" *) reg [DP_NGRP-1:0] data_phase_g;
	(* keep = "true", dont_touch = "true" *) reg [DP_NSL-1:0]  data_phase_sl;
	(* keep = "true", dont_touch = "true" *) reg [DP_NGRP-1:0] flush_g;
	(* keep = "true", dont_touch = "true" *) reg [1:0] out_rdy_sh, out_ov_sh, out_sv_sh;
	wire [DP_NGRP-1:0] g_go, g_req_v, g_fire, g_dp_next;
	wire dp_fire = out_sk_v && out_sk_r;
	wire dp_next = !out_sk_last;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			data_phase <= 1'b0;
			flush_q    <= 1'b0;
		end else begin
			flush_q <= flush;
			if (flush_q)
				data_phase <= 1'b0;
			else if (dp_fire)
				data_phase <= dp_next;
		end
	end

	genvar gsh, gg, gs;
	generate
		for (gsh = 0; gsh < 2; gsh = gsh + 1) begin : g_out_sh
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					out_rdy_sh[gsh] <= 1'b1;
					out_ov_sh[gsh]  <= 1'b0;
					out_sv_sh[gsh]  <= 1'b0;
				end else if (out_sv_sh[gsh]) begin
					if (t_req_ready) begin
						out_ov_sh[gsh]  <= 1'b1;
						out_sv_sh[gsh]  <= 1'b0;
						out_rdy_sh[gsh] <= 1'b1;
					end
				end else begin
					if (t_req_ready || !out_ov_sh[gsh]) begin
						out_ov_sh[gsh] <= out_sk_v;
					end else if (out_sk_v && out_rdy_sh[gsh]) begin
						out_sv_sh[gsh]  <= 1'b1;
						out_rdy_sh[gsh] <= 1'b0;
					end
				end
			end
		end
		for (gg = 0; gg < DP_NGRP; gg = gg + 1) begin : g_dp_grp
			wire rdy_sel = (gg == 0) ? out_rdy_sh[0] : (gg == 1) ? out_rdy_sh[1] : out_sk_r;
			assign g_go[gg]      = data_phase_g[gg] || !hold;
			assign g_req_v[gg]   = sk_v && g_go[gg] && !flush_g[gg];
			assign g_fire[gg]    = g_req_v[gg] && rdy_sel;
			assign g_dp_next[gg] = !(data_phase_g[gg] || !sk_write);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					data_phase_g[gg] <= 1'b0;
					flush_g[gg]      <= 1'b0;
				end else begin
					flush_g[gg] <= flush;
					if (flush_g[gg])
						data_phase_g[gg] <= 1'b0;
					else if (g_fire[gg])
						data_phase_g[gg] <= g_dp_next[gg];
				end
			end
		end
		for (gs = 0; gs < DP_NSL_LO; gs = gs + 1) begin : g_dp_lo
			localparam integer GIDX = gs / DP_GSZ;
			localparam integer LO = gs * DP_SLW_LO;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					data_phase_sl[gs] <= 1'b0;
				else if (flush_g[GIDX])
					data_phase_sl[gs] <= 1'b0;
				else if (g_fire[GIDX])
					data_phase_sl[gs] <= g_dp_next[GIDX];
			end
			assign out_sk_data[LO +: DP_SLW_LO] = data_phase_sl[gs] ? sk_wdata[LO +: DP_SLW_LO] : hdr_padded[LO +: DP_SLW_LO];
		end
		for (gs = 0; gs < DP_NSL_HI; gs = gs + 1) begin : g_dp_hi
			localparam integer SLIDX = DP_NSL_LO + gs;
			localparam integer GIDX  = SLIDX / DP_GSZ;
			localparam integer LO = DP_LO_END + gs * DP_SLW_HI;
			localparam integer HI = ((LO + DP_SLW_HI) > FW) ? (FW - 1) : (LO + DP_SLW_HI - 1);
			localparam integer SW = HI - LO + 1;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					data_phase_sl[SLIDX] <= 1'b0;
				else if (flush_g[GIDX])
					data_phase_sl[SLIDX] <= 1'b0;
				else if (g_fire[GIDX])
					data_phase_sl[SLIDX] <= g_dp_next[GIDX];
			end
			assign out_sk_data[LO +: SW] = data_phase_sl[SLIDX] ? sk_wdata[LO +: SW] : {SW{1'b0}};
		end
	endgenerate

	/* Downstream output skid breaks all remaining combinational paths */
	am_skid #(.WIDTH(FW + 1), .RST_DATA(0)) u_out_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(out_sk_v), .in_ready(out_sk_r),
		.in_data({out_sk_last, out_sk_data}),
		.out_valid(t_req_valid), .out_ready(t_req_ready),
		.out_data({t_req_last, t_req_data})
	);

	/* Registered response channel (FT == 0, AMB has no rsp_ready) */
	assign t_rsp_ready = 1'b1;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rsp_valid <= 1'b0;
		else
			rsp_valid <= t_rsp_valid && !flush;
	end
	always @(posedge clk) begin
		rsp_write   <= t_rsp_data[0];
		rsp_error   <= t_rsp_data[1];
		rsp_tag     <= t_rsp_data[9:2];
		rsp_rdata   <= t_rsp_data[10+RW +: LINE_BITS];
		rsp_nocache <= t_rsp_data[10+RW+LINE_BITS];
	end

	wire unused_ok = &{1'b0, t_rsp_data[10 +: RW]};
endmodule

`default_nettype wire
