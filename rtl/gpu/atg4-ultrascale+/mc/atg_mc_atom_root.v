/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_atom_root: Performs the SUs' atomic operations at the root of the
 * memory controller.  It sits in the stream of checked requests (i_* in,
 * o_* out) and beside the responses (r_* in, p_* out).  A write with
 * i_atom asserted (dedicated is_atom bit on the request, spec §4) is an
 * atomic (its layout: atg_su_atreq); this module takes it out of the stream,
 * reads the line, writes the new word, and lets the write's response
 * through as the atomic's, with the old value in rdata[31:0].  One atomic
 * at a time; others pass it.
 *
 * Response matching relies on the uniqueness of user_r (r_user == user_r
 * while st is RWAIT or WWAIT): atg_su_atreq (L2-less) guarantees tag[7]=1
 * is exclusive to atomics, and atg_stg_l2 (L2) assigns a unique active
 * store/fill slot tag per in-flight transaction.
 *
 * The read and the write carry the atomic's user bits.  A read with an
 * error is answered with the read's own response, and nothing is written.
 * p_write, p_user, p_error and the rest of the data are r_* unchanged.
 * There is no abort: an atomic taken is always finished.
 *
 * The module's own request is put below only when no plain request is shown
 * there and not taken, so that a shown request never changes.  The plain
 * requests behind a second atomic wait with it; the module's own requests
 * go below them, so the running one finishes.
 *
 * States: IDLE -(atomic)-> RREQ -(o_ready)-> RWAIT -(read rsp)-> CALC ->
 * CALC2 -> WREQ -(o_ready)-> WWAIT -(write rsp)-> IDLE; RWAIT -(error)->
 * IDLE.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_atom_root #(
	parameter LA_W = 26,	/* line address */
	parameter LINE_BYTES = 64,
	parameter UW = 32	/* user bits: ..., client [15:8], tag [7:0] */
) (
	input wire clk,
	input wire rst_n,
	output wire busy,
	input wire i_valid,
	output wire i_ready,
	input wire i_write,
	input wire i_atom,
	input wire [LA_W-1:0] i_line,
	input wire [LINE_BYTES-1:0] i_be,
	input wire [LINE_BYTES*8-1:0] i_wdata,
	input wire i_nc,
	input wire [UW-1:0] i_user,
	output wire o_valid,
	input wire o_ready,
	output wire o_write,
	output wire [LA_W-1:0] o_line,
	output wire [LINE_BYTES-1:0] o_be,
	output wire [LINE_BYTES*8-1:0] o_wdata,
	output wire o_nc,
	output wire [UW-1:0] o_user,
	input wire r_valid,
	input wire r_write,
	input wire [UW-1:0] r_user,
	input wire [LINE_BYTES*8-1:0] r_rdata,
	input wire r_error,
	output wire p_valid,
	output wire [31:0] p_rdata_lo	/* for rdata[31:0]; the rest is r_rdata */
);
	localparam WPL = LINE_BYTES / 4;
	localparam WW = $clog2(WPL);
	localparam [2:0] IDLE = 3'd0, RREQ = 3'd1, RWAIT = 3'd2, CALC = 3'd3,
		CALC2 = 3'd4, WREQ = 3'd5, WWAIT = 3'd6;

	reg [2:0] st;
	reg st_idle_r;
	reg own_r;	/* the module's request is below: RREQ and WREQ */
	reg own_wr_r;	/* ... and it is the write: WREQ */

	reg [LA_W-1:0] line_r;
	reg [LINE_BYTES-1:0] be_r;
	reg nc_r;
	reg [UW-1:0] user_r;
	reg [31:0] a_r, b_r, old_r, res_r;
	reg [3:0] op_r;
	reg [WW-1:0] widx_r;

	/* Dedicated is_atom bit on the request (spec §4): works across any number
	 * of STCs and GPCs without client-ID masking. */
	wire is_atom = i_write && i_atom;
	wire take = i_valid && i_ready && is_atom;

	assign o_valid = own_r || (i_valid && !is_atom);
	assign i_ready = !own_r && (is_atom ? st_idle_r : o_ready);
	assign o_write = own_r ? own_wr_r : i_write;
	assign o_line = own_r ? line_r : i_line;
	assign o_be = own_r ? be_r : i_be;
	/* The new word in every place of the line; be_r picks the word. */
	assign o_wdata = own_r ? {WPL{res_r}} : i_wdata;
	assign o_nc = own_r ? nc_r : i_nc;
	assign o_user = own_r ? user_r : i_user;
	assign busy = !st_idle_r;

	/* No plain request is left shown below after this cycle. */
	wire below_free = !(o_valid && !o_ready);

	/* One atomic is in flight at a time; match its latched user_r on response. */
	wire mine = r_valid && (st == RWAIT || st == WWAIT) && (r_user == user_r);
	assign p_valid = r_valid && !(mine && st == RWAIT && !r_error);
	assign p_rdata_lo = (mine && st == WWAIT) ? old_r : r_rdata[31:0];

	/* The operation: CALC registers the sum and the comparisons, CALC2 the
	 * new word. */
	wire [31:0] as_res;
	wire as_co;
	am_addsub #(.W(32)) u_addsub (
		.a(old_r), .b(a_r), .sub(op_r != 4'd4), .s(as_res), .co(as_co)
	);
	wire cmp_eq = (as_res == 32'd0);
	wire cmp_lt_u = !as_co;
	wire cmp_gt_u = !cmp_lt_u && !cmp_eq;
	wire cmp_lt_s = (old_r[31] ^ a_r[31]) ? old_r[31] : cmp_lt_u;
	wire cmp_gt_s = !cmp_lt_s && !cmp_eq;
	wire cmp_cas = (old_r == b_r);

	reg [31:0] res_as_r;
	reg cmp_gts_r, cmp_lts_r, cmp_gtu_r, cmp_ltu_r, cmp_cas_r;

	reg [31:0] new_word;
	always @(*) begin
		case (op_r)
		4'd0:    new_word = old_r & a_r;
		4'd1:    new_word = old_r | a_r;
		4'd2:    new_word = old_r ^ a_r;
		4'd3:    new_word = a_r;
		4'd4:    new_word = res_as_r;
		4'd5:    new_word = res_as_r;
		4'd6:    new_word = cmp_gts_r ? old_r : a_r;
		4'd7:    new_word = cmp_lts_r ? old_r : a_r;
		4'd8:    new_word = cmp_gtu_r ? old_r : a_r;
		4'd9:    new_word = cmp_ltu_r ? old_r : a_r;
		4'd10:   new_word = cmp_cas_r ? a_r : old_r;
		default: new_word = old_r;
		endcase
	end

	/* The byte enables of the word of the atomic at the input. */
	reg [LINE_BYTES-1:0] be_dec;
	integer i;
	always @(*) begin
		for (i = 0; i < WPL; i = i + 1)
			be_dec[i*4 +: 4] = (i_wdata[68 +: WW] == i) ? 4'hF : 4'h0;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st <= IDLE;
			st_idle_r <= 1'b1;
			own_r <= 1'b0;
			own_wr_r <= 1'b0;
		end else begin
			case (st)
			IDLE: if (take) begin
				st <= RREQ;
				st_idle_r <= 1'b0;
				own_r <= 1'b1;
			end
			RREQ: if (o_ready) begin
				st <= RWAIT;
				own_r <= 1'b0;
			end
			RWAIT: if (mine) begin
				if (r_error) begin
					st <= IDLE;
					st_idle_r <= 1'b1;
				end else begin
					st <= CALC;
				end
			end
			CALC: st <= CALC2;
			CALC2: if (below_free) begin
				st <= WREQ;
				own_r <= 1'b1;
				own_wr_r <= 1'b1;
			end
			WREQ: if (o_ready) begin
				st <= WWAIT;
				own_r <= 1'b0;
				own_wr_r <= 1'b0;
			end
			WWAIT: if (mine) begin
				st <= IDLE;
				st_idle_r <= 1'b1;
			end
			default: begin
				st <= IDLE;
				st_idle_r <= 1'b1;
				own_r <= 1'b0;
				own_wr_r <= 1'b0;
			end
			endcase
		end
	end

	always @(posedge clk) begin
		if (take) begin
			line_r <= i_line;
			be_r <= be_dec;
			nc_r <= i_nc;
			user_r <= i_user;
			a_r <= i_wdata[31:0];
			b_r <= i_wdata[63:32];
			op_r <= i_wdata[67:64];
			widx_r <= i_wdata[68 +: WW];
		end
		if (st == RWAIT && mine)
			old_r <= r_rdata[{widx_r, 5'd0} +: 32];
		if (st == CALC) begin
			res_as_r <= as_res;
			cmp_gts_r <= cmp_gt_s;
			cmp_lts_r <= cmp_lt_s;
			cmp_gtu_r <= cmp_gt_u;
			cmp_ltu_r <= cmp_lt_u;
			cmp_cas_r <= cmp_cas;
		end
		if (st == CALC2)
			res_r <= new_word;
	end
endmodule

`default_nettype wire
