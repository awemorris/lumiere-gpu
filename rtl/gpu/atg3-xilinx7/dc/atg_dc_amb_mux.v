/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_amb_mux: Round-robin N-to-1 AMB client multiplexer for merging
 * multiple atg_dc scanout controllers (N = 1..7) into the single C_DC root
 * port of atg_mc.
 *
 * When N == 1, acts as a zero-overhead passthrough.
 * When N > 1, arbitrates round-robin across requesters 0..N-1 (locking the
 * chosen requester until o_req_ready), stamps the requester index into
 * o_req_tag[7:8-ID_W] (o_req_tag[7:5] for ID_W=3), and routes responses
 * back using o_rsp_tag[7:8-ID_W].
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_amb_mux #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter N = 1,
	parameter ID_W = 3
) (
	input wire clk,
	input wire rst_n,

	/* Per-DC requesters (packed, DC 0 in low bits) */
	input wire [N-1:0] i_req_valid,
	output wire [N-1:0] i_req_ready,
	input wire [N-1:0] i_req_write,
	input wire [N*(ADDR_W-LINE_SHIFT)-1:0] i_req_line,
	input wire [N*LINE_BYTES-1:0] i_req_be,
	input wire [N*LINE_BYTES*8-1:0] i_req_wdata,
	input wire [N*8-1:0] i_req_tag,
	output wire [N-1:0] i_rsp_valid,
	output wire i_rsp_write,
	output wire [7:0] i_rsp_tag,
	output wire [LINE_BYTES*8-1:0] i_rsp_rdata,
	output wire i_rsp_error,

	/* Merged C_DC AMB root client port */
	output wire o_req_valid,
	input wire o_req_ready,
	output wire o_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] o_req_line,
	output wire [LINE_BYTES-1:0] o_req_be,
	output wire [LINE_BYTES*8-1:0] o_req_wdata,
	output wire [7:0] o_req_tag,
	input wire o_rsp_valid,
	input wire o_rsp_write,
	input wire [7:0] o_rsp_tag,
	input wire [LINE_BYTES*8-1:0] o_rsp_rdata,
	input wire o_rsp_error
);
	localparam SLA_W  = ADDR_W - LINE_SHIFT;
	localparam SLB    = LINE_BYTES * 8;
	localparam TAG_LO = 8 - ID_W;

	generate
	if (N == 1) begin : g_pass
		assign o_req_valid    = i_req_valid[0];
		assign i_req_ready[0] = o_req_ready;
		assign o_req_write    = i_req_write[0];
		assign o_req_line     = i_req_line;
		assign o_req_be       = i_req_be;
		assign o_req_wdata    = i_req_wdata;
		assign o_req_tag      = i_req_tag;

		assign i_rsp_valid[0] = o_rsp_valid;
		assign i_rsp_write    = o_rsp_write;
		assign i_rsp_tag      = o_rsp_tag;
		assign i_rsp_rdata    = o_rsp_rdata;
		assign i_rsp_error    = o_rsp_error;

		wire unused_ok = &{1'b0, clk, rst_n};
	end else begin : g_mux
		reg lock;
		reg [ID_W-1:0] lock_k;
		reg [ID_W-1:0] rr_ptr;

		reg [ID_W-1:0] pick;
		reg any;
		integer s;
		integer idx;
		always @(*) begin
			pick = {ID_W{1'b0}};
			any  = 1'b0;
			for (s = N - 1; s >= 0; s = s - 1) begin
				idx = s + {{(32-ID_W){1'b0}}, rr_ptr};
				if (idx >= N)
					idx = idx - N;
				if (i_req_valid[idx]) begin
					/* verilator lint_off WIDTHTRUNC */
					pick = idx[ID_W-1:0];
					/* verilator lint_on WIDTHTRUNC */
					any  = 1'b1;
				end
			end
		end

		wire [ID_W-1:0] k = lock ? lock_k : pick;
		wire [5*ID_W-1:0] k_sl;
		genvar gks;
		for (gks = 0; gks < 5; gks = gks + 1) begin : g_k_sl
			assign k_sl[gks*ID_W +: ID_W] = k;
		end
		wire [ID_W-1:0] k_ctl = k_sl[4*ID_W +: ID_W];
		wire [ID_W-1:0] k_tag = k_sl[3*ID_W +: ID_W];

		reg [7:0] tag_k;
		reg [SLA_W-1:0] o_req_line_mux;
		reg o_req_write_mux;
		integer gi;
		always @(*) begin
			tag_k           = 8'd0;
			o_req_line_mux  = {SLA_W{1'b0}};
			o_req_write_mux = 1'b0;
			for (gi = 0; gi < N; gi = gi + 1) begin
				if (k_tag == gi[ID_W-1:0])
					tag_k = i_req_tag[gi*8 +: 8];
				if (k_ctl == gi[ID_W-1:0]) begin
					o_req_line_mux  = i_req_line[gi*SLA_W +: SLA_W];
					o_req_write_mux = i_req_write[gi];
				end
			end
		end

		assign o_req_valid = lock ? 1'b1 : any;
		assign o_req_write = o_req_write_mux;
		assign o_req_line  = o_req_line_mux;
		assign o_req_tag   = {k_tag, tag_k[TAG_LO-1:0]};

		localparam integer BE_SL = LINE_BYTES / 4;
		localparam integer WD_SL = SLB / 4;
		genvar gds;
		for (gds = 0; gds < 4; gds = gds + 1) begin : g_data_sl
			wire [ID_W-1:0] k_ds = k_sl[gds*ID_W +: ID_W];
			reg [BE_SL-1:0] be_sl_mux;
			reg [WD_SL-1:0] wd_sl_mux;
			integer ig;
			always @(*) begin
				be_sl_mux = {BE_SL{1'b0}};
				wd_sl_mux = {WD_SL{1'b0}};
				for (ig = 0; ig < N; ig = ig + 1)
					if (k_ds == ig[ID_W-1:0]) begin
						be_sl_mux = i_req_be[ig*LINE_BYTES + gds*BE_SL +: BE_SL];
						wd_sl_mux = i_req_wdata[ig*SLB + gds*WD_SL +: WD_SL];
					end
			end
			assign o_req_be[gds*BE_SL +: BE_SL]    = be_sl_mux;
			assign o_req_wdata[gds*WD_SL +: WD_SL] = wd_sl_mux;
		end

		genvar g;
		for (g = 0; g < N; g = g + 1) begin : g_port
			assign i_req_ready[g] = o_req_valid && o_req_ready && (k_ctl == g[ID_W-1:0]);
			assign i_rsp_valid[g] = o_rsp_valid && (o_rsp_tag[7:TAG_LO] == g[ID_W-1:0]);
		end

		assign i_rsp_write = o_rsp_write;
		assign i_rsp_tag   = {{ID_W{1'b0}}, o_rsp_tag[TAG_LO-1:0]};
		assign i_rsp_rdata = o_rsp_rdata;
		assign i_rsp_error = o_rsp_error;

		wire [ID_W-1:0] next_rr = (k == (N - 1)) ? {ID_W{1'b0}} : (k + {{(ID_W-1){1'b0}}, 1'b1});

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				lock   <= 1'b0;
				lock_k <= {ID_W{1'b0}};
				rr_ptr <= {ID_W{1'b0}};
			end else begin
				lock   <= o_req_valid && !o_req_ready;
				lock_k <= k;
				if (o_req_valid && o_req_ready)
					rr_ptr <= next_rr;
			end
		end

		wire unused_ok = &{1'b0, tag_k[7:TAG_LO]};
	end
	endgenerate
endmodule

`default_nettype wire
