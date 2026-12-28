/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt: the blitter.  It takes its parameters from the BLT range of the
 * state register file (docs/ghci.md section 8.2), seen as the CP writes
 * them (st_we), and runs one operation per kick through its AMB port
 * (atg_mc): FILL, COPY, TILE and UNTILE in atg_blt_2d, RESOLVE
 * (BLT_OP[2:0] = 4, with MS4) in atg_blt_rsv.  BLT_OP[2] at the kick picks
 * the engine (owner); the kick goes to it alone.
 *
 * The two engines never run at once: the CP kicks only an idle blitter.
 * The port: an idle engine holds no request, so req_valid is the OR of
 * the two, req_ready goes to both and the request's fields come from the
 * owner (a register, so that the mux is not on the request's path into
 * the MC).  The responses go to the owner only (an engine counts every
 * response it sees); the owner changes only at a kick, after every
 * response of the previous operation.  busy, done and error are the OR of
 * the engines'; error_kind is that of the engine whose error pulses.
 * Without MS4 there is no RESOLVE engine and a kick with BLT_OP[2] = 1 is
 * refused: error of kind OPCODE the next cycle, busy stays 0.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"
`ifdef CFG_BLT_ENABLE_SCALE
`define ATG_DEFAULT_BLT_ENABLE_SCALE (`CFG_BLT_ENABLE_SCALE != 0)
`else
`define ATG_DEFAULT_BLT_ENABLE_SCALE 1
`endif

`ifdef CFG_BLT_ENABLE_BLEND
`define ATG_DEFAULT_BLT_ENABLE_BLEND (`CFG_BLT_ENABLE_BLEND != 0)
`else
`define ATG_DEFAULT_BLT_ENABLE_BLEND 1
`endif

`ifdef CFG_BLT_ENABLE_TILE
`define ATG_DEFAULT_BLT_ENABLE_TILE (`CFG_BLT_ENABLE_TILE != 0)
`else
`define ATG_DEFAULT_BLT_ENABLE_TILE 1
`endif

module atg_blt #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter MS4 = 0,		/* RESOLVE (CAPS[29]) */
	parameter ENABLE_DS_RESOLVE = 0,	/* GHCI 1.1 DS_RESOLVE */
	parameter ENABLE_SCALE = `ATG_DEFAULT_BLT_ENABLE_SCALE,
	parameter ENABLE_BLEND = `ATG_DEFAULT_BLT_ENABLE_BLEND,
	parameter ENABLE_TILE = `ATG_DEFAULT_BLT_ENABLE_TILE
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,

	input wire kick,
	output wire busy,
	output wire [3:0] fsm,
	output wire done,
	output wire error,
	output wire [3:0] error_kind,

	output wire req_valid,
	input wire req_ready,
	output wire req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,

	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LBITS = LINE_BYTES * 8;
	localparam HAS_RSV = (MS4 != 0) || (ENABLE_DS_RESOLVE != 0);
	localparam integer OWN_WD_N = LBITS / 4;
	localparam integer OWN_BE_N = LINE_BYTES / 4;

	/* BLT_OP[2] as written, and the owner taken at the kick (3-level FO <= 12 tree). */
	reg op2;
	(* keep = "true", dont_touch = "true" *) reg own;
	(* keep = "true", dont_touch = "true" *) reg [7:0] own_l1;
	(* keep = "true", dont_touch = "true" *) reg [OWN_WD_N-1:0] own_wd_r;
	(* keep = "true", dont_touch = "true" *) reg [OWN_BE_N-1:0] own_be_r;
	(* keep = "true", dont_touch = "true" *) reg [7:0] own_ctl_r;
	(* keep = "true", dont_touch = "true" *) reg [1:0] sess_abort_r;
	(* keep = "true", dont_touch = "true" *) wire rst_blt_high = !rst_n;

	integer oi;
	always @(posedge clk or posedge rst_blt_high) begin
		if (rst_blt_high) begin
			op2 <= 1'b0;
			own <= 1'b0;
			own_l1 <= 8'd0;
			own_wd_r <= {OWN_WD_N{1'b0}};
			own_be_r <= {OWN_BE_N{1'b0}};
			own_ctl_r <= 8'd0;
			sess_abort_r <= 2'd0;
		end else begin
			sess_abort_r <= {2{sess_abort}};
			if (st_we && st_idx == GHCI_S_BLT_OP)
				op2 <= st_wdata[2];
			if (kick && !busy && !sess_abort)
				own <= op2 && (HAS_RSV != 0);
			own_l1 <= {8{own}};
			for (oi = 0; oi < OWN_WD_N; oi = oi + 1)
				own_wd_r[oi] <= own_l1[oi / (OWN_WD_N / 8)];
			for (oi = 0; oi < OWN_BE_N; oi = oi + 1)
				own_be_r[oi] <= own_l1[oi % 8];
			own_ctl_r <= own_l1;
		end
	end

	(* keep = "true", dont_touch = "true" *) reg req_valid_r;
	(* keep = "true", dont_touch = "true" *) reg [7:0]  rv_l0;
	(* keep = "true", dont_touch = "true" *) reg [55:0] rv_l1;
	wire [7:0]  rdy_l0 = ~rv_l0 | {8{req_ready}};
	wire [55:0] rdy_l1;
	genvar gri;
	generate
		for (gri = 0; gri < 56; gri = gri + 1) begin : g_rdy_l1
			assign rdy_l1[gri] = rdy_l0[gri / 7] || !rv_l1[gri];
		end
	endgenerate
	wire blt_int_req_ready = !req_valid_r || req_ready;
	wire d_busy;
	wire [3:0] d_fsm;
	wire d_done;
	wire d_error;
	wire [3:0] d_kind;
	wire d_req_valid;
	wire d_req_write;
	wire [LA_W-1:0] d_req_line;
	wire [LINE_BYTES-1:0] d_req_be;
	wire [LBITS-1:0] d_req_wdata;
	wire [7:0] d_req_tag;

	wire rsp_valid_b2d = rsp_valid && !own;
	wire rsp_write_b2d = rsp_write;
	wire [7:0] rsp_tag_b2d = rsp_tag;
	wire [8:0] st_idx_b2d = st_idx;

	atg_blt_2d #(
		.ADDR_W(ADDR_W),
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.ENABLE_SCALE(ENABLE_SCALE),
		.ENABLE_BLEND(ENABLE_BLEND),
		.ENABLE_TILE(ENABLE_TILE)
	) b2d (
		.clk(clk),
		.rst_n(rst_n),
		.sess_abort(sess_abort_r[0]),
		.st_we(st_we),
		.st_idx(st_idx_b2d),
		.st_wdata(st_wdata),
		.kick(kick && !op2 && !sess_abort),
		.busy(d_busy),
		.fsm(d_fsm),
		.done(d_done),
		.error(d_error),
		.error_kind(d_kind),
		.req_valid(d_req_valid),
		.req_ready(blt_int_req_ready),
		.req_write(d_req_write),
		.req_line(d_req_line),
		.req_be(d_req_be),
		.req_wdata(d_req_wdata),
		.req_tag(d_req_tag),
		.rsp_valid(rsp_valid_b2d),
		.rsp_write(rsp_write_b2d),
		.rsp_tag(rsp_tag_b2d),
		.rsp_rdata(rsp_rdata),
		.rsp_error(rsp_error)
	);

	/* The RESOLVE engine, or the refusal of its kicks. */
	wire r_busy;
	wire r_done;
	wire r_error;
	wire [3:0] r_kind;
	wire r_req_valid;
	wire r_req_write;
	wire [LA_W-1:0] r_req_line;
	wire [LINE_BYTES-1:0] r_req_be;
	wire [LBITS-1:0] r_req_wdata;
	wire [7:0] r_req_tag;

	generate
		if (HAS_RSV != 0) begin : g_rsv
			atg_blt_rsv #(
				.ADDR_W(ADDR_W),
				.LINE_BYTES(LINE_BYTES),
				.LINE_SHIFT(LINE_SHIFT),
				.MS4(MS4),
				.ENABLE_DS_RESOLVE(ENABLE_DS_RESOLVE)
			) rsv (
				.clk(clk),
				.rst_n(rst_n),
				.sess_abort(sess_abort_r[1]),
				.st_we(st_we),
				.st_idx(st_idx),
				.st_wdata(st_wdata),
				.kick(kick && op2 && !sess_abort),
				.busy(r_busy),
				.done(r_done),
				.error(r_error),
				.error_kind(r_kind),
				.req_valid(r_req_valid),
				.req_ready(blt_int_req_ready),
				.req_write(r_req_write),
				.req_line(r_req_line),
				.req_be(r_req_be),
				.req_wdata(r_req_wdata),
				.req_tag(r_req_tag),
`ifdef MUT_RSV_RSP
				.rsp_valid(rsp_valid),
`else
				.rsp_valid(rsp_valid && own),
`endif
				.rsp_write(rsp_write),
				.rsp_tag(rsp_tag),
				.rsp_rdata(rsp_rdata),
				.rsp_error(rsp_error)
			);
		end else begin : g_nrsv
			reg w_error;

			always @(posedge clk or posedge rst_blt_high) begin
				if (rst_blt_high)
					w_error <= 1'b0;
				else
					w_error <= kick && op2 && !sess_abort;
			end
			assign r_busy = 1'b0;
			assign r_done = 1'b0;
			assign r_error = w_error;
			assign r_kind = GHCI_FAULT_KIND_INVALID_OP;
			assign r_req_valid = 1'b0;
			assign r_req_write = 1'b0;
			assign r_req_line = {LA_W{1'b0}};
			assign r_req_be = {LINE_BYTES{1'b0}};
			assign r_req_wdata = {LBITS{1'b0}};
			assign r_req_tag = 8'd0;
			wire unused_nrsv = &{1'b0, sess_abort_r[1]};
		end
	endgenerate

	assign busy = d_busy || r_busy || req_valid_r;
	assign done = d_done || r_done;
	assign error = d_error || r_error;
	assign error_kind = r_error ? r_kind : d_kind;
	(* extract_reset = "no" *) reg req_write_r;
	(* extract_reset = "no" *) reg [LA_W-1:0] req_line_r;
	(* extract_reset = "no" *) reg [LINE_BYTES-1:0] req_be_r;
	(* extract_reset = "no" *) reg [LBITS-1:0] req_wdata_r;
	(* extract_reset = "no" *) reg [7:0] req_tag_r;

	wire [LBITS-1:0] blt_req_wdata_a;
	wire [LINE_BYTES-1:0] blt_req_be_a;
	wire [LA_W-1:0] blt_req_line_a;
	wire [7:0] blt_req_tag_a;
	wire blt_req_write_a = own_ctl_r[0] ? r_req_write : d_req_write;
	genvar owia;
	generate
		for (owia = 0; owia < OWN_WD_N; owia = owia + 1) begin : g_own_wd_a
			assign blt_req_wdata_a[owia*4 +: 4] = own_wd_r[owia] ?
				r_req_wdata[owia*4 +: 4] : d_req_wdata[owia*4 +: 4];
		end
		for (owia = 0; owia < OWN_BE_N; owia = owia + 1) begin : g_own_be_a
			assign blt_req_be_a[owia*4 +: 4] = own_be_r[owia] ?
				r_req_be[owia*4 +: 4] : d_req_be[owia*4 +: 4];
		end
		for (owia = 0; owia < LA_W; owia = owia + 1) begin : g_own_ln_a
			assign blt_req_line_a[owia] = own_ctl_r[1 + (owia / 6)] ? r_req_line[owia] : d_req_line[owia];
		end
		for (owia = 0; owia < 8; owia = owia + 1) begin : g_own_tg_a
			assign blt_req_tag_a[owia] = own_ctl_r[6 + (owia / 4)] ? r_req_tag[owia] : d_req_tag[owia];
		end
	endgenerate

	wire [7:0] req_v_g;
	generate
		for (owia = 0; owia < 8; owia = owia + 1) begin : g_req_vg
			assign req_v_g[owia] = own_ctl_r[owia] ? r_req_valid : d_req_valid;
		end
	endgenerate
	wire req_v_in = d_req_valid || r_req_valid;
	always @(posedge clk or posedge rst_blt_high) begin
		if (rst_blt_high) begin
			req_valid_r <= 1'b0;
			rv_l0       <= 8'd0;
			rv_l1       <= 56'd0;
		end else begin
			if (blt_int_req_ready) req_valid_r <= req_v_in;
			for (oi = 0; oi < 8; oi = oi + 1)
				if (rdy_l0[oi]) rv_l0[oi] <= req_v_g[oi];
			for (oi = 0; oi < 56; oi = oi + 1)
				if (rdy_l1[oi]) rv_l1[oi] <= req_v_g[oi / 7];
		end
	end

	localparam integer WD_SLICES = (LBITS + 11) / 12;
	localparam integer BE_SLICES = (LINE_BYTES + 11) / 12;
	genvar gdr;
	generate
		for (gdr = 0; gdr < WD_SLICES; gdr = gdr + 1) begin : g_rwd_r
			localparam integer SW = ((gdr + 1) * 12 <= LBITS) ? 12 : (LBITS - gdr * 12);
			always @(posedge clk) begin
				if (rdy_l1[gdr])
					req_wdata_r[gdr*12 +: SW] <= blt_req_wdata_a[gdr*12 +: SW];
			end
		end
		for (gdr = 0; gdr < BE_SLICES; gdr = gdr + 1) begin : g_rbe_r
			localparam integer SW = ((gdr + 1) * 12 <= LINE_BYTES) ? 12 : (LINE_BYTES - gdr * 12);
			always @(posedge clk) begin
				if (rdy_l1[44 + gdr])
					req_be_r[gdr*12 +: SW] <= blt_req_be_a[gdr*12 +: SW];
			end
		end
	endgenerate
	always @(posedge clk) begin
		if (rdy_l1[52]) begin
			req_write_r <= blt_req_write_a;
			req_tag_r   <= blt_req_tag_a;
		end
		if (rdy_l1[53]) req_line_r[13:0]      <= blt_req_line_a[13:0];
		if (rdy_l1[54]) req_line_r[LA_W-1:14] <= blt_req_line_a[LA_W-1:14];
	end
	wire unused_rdy_hi = &{1'b0, rdy_l1};

	assign req_valid = req_valid_r;
	assign req_write = req_write_r;
	assign req_line  = req_line_r;
	assign req_be    = req_be_r;
	assign req_wdata = req_wdata_r;
	assign req_tag   = req_tag_r;
	assign fsm = d_fsm;
endmodule

`default_nettype wire
