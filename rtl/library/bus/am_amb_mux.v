/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_amb_mux: Merges N AMB requesters into one AMB client port: fixed
 * priority (requester 0 first), the requester number in the top bits of
 * the tag, responses routed back by those bits.
 *
 * A requester's valid must stay up until its ready (docs/style.md): the
 * choice is locked while the offered request waits, so a lower-numbered
 * requester that becomes valid meanwhile does not change the payload.
 * The requesters' tags must leave their top ID_W bits 0.  Behaviour:
 * spec/library/bus/am_amb_mux.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_amb_mux #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter N = 2,	/* Number of requesters, 2..4 */
	parameter ID_W = 1	/* log2(N) rounded up: the tag bits [7:8-ID_W] carry the requester */
) (
	input wire clk,
	input wire rst_n,
	/* Requesters (packed, requester 0 in the low bits) */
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
	/* AMB client port (design §4.1) */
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
	localparam SLA_W = ADDR_W - LINE_SHIFT;
	localparam SLB = LINE_BYTES * 8;
	localparam TAG_LO = 8 - ID_W;

	/* The chosen requester: locked while its request waits for ready. */
	reg lock;
	reg [ID_W-1:0] lock_k;
	(* keep = "true" *) reg [4:0] lock_rep;
	(* keep = "true" *) reg [4:0] lock_k_b0_rep, lock_k_b1_rep;
	reg [ID_W-1:0] pick;
	reg any;
	integer i;

	always @(*) begin
		pick = {ID_W{1'b0}};
		any = 1'b0;
		for (i = N - 1; i >= 0; i = i - 1)
			if (i_req_valid[i]) begin
				/* verilator lint_off WIDTHTRUNC */
				pick = i;
				/* verilator lint_on WIDTHTRUNC */
				any = 1'b1;
			end
	end

	wire [ID_W-1:0] k = lock ? lock_k : pick;
	wire [5*ID_W-1:0] k_sl;
	genvar gks;
	generate
		for (gks = 0; gks < 5; gks = gks + 1) begin : g_k_sl
			wire [ID_W-1:0] lk_s = (ID_W == 1) ? lock_k_b0_rep[gks] : {lock_k_b1_rep[gks], lock_k_b0_rep[gks]};
			assign k_sl[gks*ID_W +: ID_W] = lock_rep[gks] ? lk_s : pick;
		end
	endgenerate
	wire [ID_W-1:0] k_ctl = k_sl[4*ID_W +: ID_W];
	wire [7:0] tag_k = i_req_tag[k_sl[3*ID_W +: ID_W] * 8 +: 8];

`ifdef SYNTH_ASIC
	localparam integer LA_SL = 4;
	localparam integer N_LASL = (SLA_W + LA_SL - 1) / LA_SL;
	localparam integer LA_GSZ = 4;
	localparam integer N_LAG  = (N_LASL + LA_GSZ - 1) / LA_GSZ;
	(* keep = "true", dont_touch = "true" *) reg [N_LAG-1:0]  lock_la_g, lock_k0_lag, lock_k1_lag;
	(* keep = "true", dont_touch = "true" *) reg [N_LASL-1:0] lock_la_sl, lock_k0_la, lock_k1_la;
	wire [N_LAG*ID_W-1:0] k_lag;
	wire [N_LAG-1:0] lag_next_lock;
	genvar glag, gla;
	generate
		for (glag = 0; glag < N_LAG; glag = glag + 1) begin : g_la_g
			wire [ID_W-1:0] lk_lg = (ID_W == 1) ? lock_k0_lag[glag] : {lock_k1_lag[glag], lock_k0_lag[glag]};
			assign k_lag[glag*ID_W +: ID_W] = lock_la_g[glag] ? lk_lg : pick;
			assign lag_next_lock[glag] = (lock_la_g[glag] ? 1'b1 : any) && !o_req_ready;
		end
		for (gla = 0; gla < N_LASL; gla = gla + 1) begin : g_la_sl
			localparam integer GIDX = gla / LA_GSZ;
			localparam integer LO = gla * LA_SL;
			localparam integer HI = ((gla + 1) * LA_SL > SLA_W) ? (SLA_W - 1) : ((gla + 1) * LA_SL - 1);
			localparam integer SW = HI - LO + 1;
			wire [ID_W-1:0] lk_l = (ID_W == 1) ? lock_k0_la[gla] : {lock_k1_la[gla], lock_k0_la[gla]};
			wire [ID_W-1:0] k_la = lock_la_sl[gla] ? lk_l : k_lag[GIDX*ID_W +: ID_W];
			reg [SW-1:0] la_sl_mux;
			integer il;
			always @(*) begin
				la_sl_mux = {SW{1'b0}};
				for (il = 0; il < N; il = il + 1)
					if (k_la == il[ID_W-1:0])
						la_sl_mux = i_req_line[il*SLA_W + LO +: SW];
			end
			assign o_req_line[LO +: SW] = la_sl_mux;
		end
	endgenerate
`else
	reg [SLA_W-1:0] o_req_line_mux;
	integer gi;
	always @(*) begin
		o_req_line_mux = {SLA_W{1'b0}};
		for (gi = 0; gi < N; gi = gi + 1)
			if (k_ctl == gi[ID_W-1:0])
				o_req_line_mux = i_req_line[gi * SLA_W +: SLA_W];
	end
	assign o_req_line = o_req_line_mux;
`endif

	assign o_req_valid = lock_rep[4] ? 1'b1 : any;
	assign o_req_write = i_req_write[k_sl[0 +: ID_W]];
	assign o_req_tag = {k_sl[3*ID_W +: ID_W], tag_k[TAG_LO-1:0]};

`ifdef SYNTH_ASIC
	localparam integer WD_SL = 6;
	localparam integer N_WDSL = (SLB + WD_SL - 1) / WD_SL;
	localparam integer SG_SZ = 2;
	localparam integer N_SG = (N_WDSL + SG_SZ - 1) / SG_SZ;
	localparam integer N_BESL = (LINE_BYTES + 3) / 4;

	localparam integer ST_SZ = 4;
	localparam integer N_ST  = (N_SG + ST_SZ - 1) / ST_SZ;
	(* keep = "true", dont_touch = "true" *) reg [N_ST-1:0]   lock_st;
	(* keep = "true", dont_touch = "true" *) reg [N_ST-1:0]   lock_k0_st, lock_k1_st;
	(* keep = "true", dont_touch = "true" *) reg [N_SG-1:0]   lock_sg;
	(* keep = "true", dont_touch = "true" *) reg [N_SG-1:0]   lock_k0_sg, lock_k1_sg;
	(* keep = "true", dont_touch = "true" *) reg [N_WDSL-1:0] lock_wd_sl;
	(* keep = "true", dont_touch = "true" *) reg [N_WDSL-1:0] lock_k0_wd, lock_k1_wd;
	(* keep = "true", dont_touch = "true" *) reg [N_BESL-1:0] lock_be_sl;
	(* keep = "true", dont_touch = "true" *) reg [N_BESL-1:0] lock_k0_be, lock_k1_be;

	wire [N_ST*ID_W-1:0] k_st;
	wire [N_ST-1:0] st_next_lock;
	wire [N_SG*ID_W-1:0] k_sg;
	wire [N_SG-1:0] sg_next_lock;
	genvar gst, gsg, gds, gbe;
	generate
		for (gst = 0; gst < N_ST; gst = gst + 1) begin : g_st
			wire [ID_W-1:0] lk_st = (ID_W == 1) ? lock_k0_st[gst] : {lock_k1_st[gst], lock_k0_st[gst]};
			assign k_st[gst*ID_W +: ID_W] = lock_st[gst] ? lk_st : pick;
			assign st_next_lock[gst] = (lock_st[gst] ? 1'b1 : |i_req_valid) && !o_req_ready;
		end
		for (gsg = 0; gsg < N_SG; gsg = gsg + 1) begin : g_sg
			localparam integer STIDX = gsg / ST_SZ;
			wire [ID_W-1:0] lk_sg = (ID_W == 1) ? lock_k0_sg[gsg] : {lock_k1_sg[gsg], lock_k0_sg[gsg]};
			assign k_sg[gsg*ID_W +: ID_W] = lock_sg[gsg] ? lk_sg : k_st[STIDX*ID_W +: ID_W];
			assign sg_next_lock[gsg] = (lock_sg[gsg] ? 1'b1 : lock_st[STIDX] || (|i_req_valid)) && !o_req_ready;
		end
		for (gds = 0; gds < N_WDSL; gds = gds + 1) begin : g_wd_sl
			localparam integer SGIDX = gds / SG_SZ;
			localparam integer LO = gds * WD_SL;
			localparam integer HI = ((gds + 1) * WD_SL > SLB) ? (SLB - 1) : ((gds + 1) * WD_SL - 1);
			localparam integer SW = HI - LO + 1;
			wire [ID_W-1:0] lk_s = (ID_W == 1) ? lock_k0_wd[gds] : {lock_k1_wd[gds], lock_k0_wd[gds]};
			wire [ID_W-1:0] k_ds = lock_wd_sl[gds] ? lk_s : k_sg[SGIDX*ID_W +: ID_W];
			reg [SW-1:0] wd_sl_mux;
			integer ig;
			always @(*) begin
				wd_sl_mux = {SW{1'b0}};
				for (ig = 0; ig < N; ig = ig + 1)
					if (k_ds == ig[ID_W-1:0])
						wd_sl_mux = i_req_wdata[ig*SLB + LO +: SW];
			end
			assign o_req_wdata[LO +: SW] = wd_sl_mux;
		end
		for (gbe = 0; gbe < N_BESL; gbe = gbe + 1) begin : g_be_sl
			localparam integer LO = gbe * 4;
			localparam integer HI = ((gbe + 1) * 4 > LINE_BYTES) ? (LINE_BYTES - 1) : ((gbe + 1) * 4 - 1);
			localparam integer SW = HI - LO + 1;
			localparam integer KIDX = (gbe < (N_BESL / 2)) ? 1 : 2;
			wire [ID_W-1:0] lk_b = (ID_W == 1) ? lock_k0_be[gbe] : {lock_k1_be[gbe], lock_k0_be[gbe]};
			wire [ID_W-1:0] k_be = lock_be_sl[gbe] ? lk_b : k_sl[KIDX*ID_W +: ID_W];
			reg [SW-1:0] be_sl_mux;
			integer ib;
			always @(*) begin
				be_sl_mux = {SW{1'b0}};
				for (ib = 0; ib < N; ib = ib + 1)
					if (k_be == ib[ID_W-1:0])
						be_sl_mux = i_req_be[ib*LINE_BYTES + LO +: SW];
			end
			assign o_req_be[LO +: SW] = be_sl_mux;
		end
	endgenerate
`else
	localparam integer BE_SL = LINE_BYTES / 4;
	localparam integer WD_SL = SLB / 4;
	genvar gds;
	generate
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
	endgenerate
`endif

	genvar g;
	generate
		for (g = 0; g < N; g = g + 1) begin : g_port
			assign i_req_ready[g] = o_req_valid && o_req_ready && k_ctl == g;
			assign i_rsp_valid[g] = o_rsp_valid && o_rsp_tag[7:TAG_LO] == g;
		end
	endgenerate

	assign i_rsp_write = o_rsp_write;
	assign i_rsp_tag = {{ID_W{1'b0}}, o_rsp_tag[TAG_LO-1:0]};
	assign i_rsp_rdata = o_rsp_rdata;
	assign i_rsp_error = o_rsp_error;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			lock <= 1'b0;
			lock_k <= {ID_W{1'b0}};
			lock_rep <= 5'd0;
			lock_k_b0_rep <= 5'd0;
			lock_k_b1_rep <= 5'd0;
`ifdef SYNTH_ASIC
			lock_st <= {N_ST{1'b0}};
			lock_k0_st <= {N_ST{1'b0}};
			lock_k1_st <= {N_ST{1'b0}};
			lock_sg <= {N_SG{1'b0}};
			lock_k0_sg <= {N_SG{1'b0}};
			lock_k1_sg <= {N_SG{1'b0}};
			lock_wd_sl <= {N_WDSL{1'b0}};
			lock_k0_wd <= {N_WDSL{1'b0}};
			lock_k1_wd <= {N_WDSL{1'b0}};
			lock_be_sl <= {N_BESL{1'b0}};
			lock_k0_be <= {N_BESL{1'b0}};
			lock_k1_be <= {N_BESL{1'b0}};
			lock_la_g <= {N_LAG{1'b0}};
			lock_k0_lag <= {N_LAG{1'b0}};
			lock_k1_lag <= {N_LAG{1'b0}};
			lock_la_sl <= {N_LASL{1'b0}};
			lock_k0_la <= {N_LASL{1'b0}};
			lock_k1_la <= {N_LASL{1'b0}};
`endif
		end else begin
			lock <= o_req_valid && !o_req_ready;
			lock_k <= k;
			lock_rep <= {5{o_req_valid && !o_req_ready}};
			lock_k_b0_rep <= {5{k[0]}};
			lock_k_b1_rep <= (ID_W > 1) ? {5{k[(ID_W > 1) ? 1 : 0]}} : 5'd0;
`ifdef SYNTH_ASIC
			begin : b_lock_tree
				integer kt, ks, kw, kb, kl, klg;
				for (kt = 0; kt < N_ST; kt = kt + 1) begin
					lock_st[kt] <= st_next_lock[kt];
					lock_k0_st[kt] <= k_st[kt*ID_W];
					lock_k1_st[kt] <= (ID_W > 1) ? k_st[kt*ID_W + ((ID_W > 1) ? 1 : 0)] : 1'b0;
				end
				for (ks = 0; ks < N_SG; ks = ks + 1) begin
					lock_sg[ks] <= sg_next_lock[ks];
					lock_k0_sg[ks] <= k_sg[ks*ID_W];
					lock_k1_sg[ks] <= (ID_W > 1) ? k_sg[ks*ID_W + ((ID_W > 1) ? 1 : 0)] : 1'b0;
				end
				for (kw = 0; kw < N_WDSL; kw = kw + 1) begin
					lock_wd_sl[kw] <= sg_next_lock[kw / SG_SZ];
					lock_k0_wd[kw] <= k_sg[(kw / SG_SZ)*ID_W];
					lock_k1_wd[kw] <= (ID_W > 1) ? k_sg[(kw / SG_SZ)*ID_W + ((ID_W > 1) ? 1 : 0)] : 1'b0;
				end
				for (kb = 0; kb < N_BESL; kb = kb + 1) begin
					lock_be_sl[kb] <= o_req_valid && !o_req_ready;
					lock_k0_be[kb] <= k_sl[((kb < (N_BESL / 2)) ? 1 : 2)*ID_W];
					lock_k1_be[kb] <= (ID_W > 1) ? k_sl[((kb < (N_BESL / 2)) ? 1 : 2)*ID_W + ((ID_W > 1) ? 1 : 0)] : 1'b0;
				end
				for (klg = 0; klg < N_LAG; klg = klg + 1) begin
					lock_la_g[klg] <= lag_next_lock[klg];
					lock_k0_lag[klg] <= k_lag[klg*ID_W];
					lock_k1_lag[klg] <= (ID_W > 1) ? k_lag[klg*ID_W + ((ID_W > 1) ? 1 : 0)] : 1'b0;
				end
				for (kl = 0; kl < N_LASL; kl = kl + 1) begin
					lock_la_sl[kl] <= lag_next_lock[kl / LA_GSZ];
					lock_k0_la[kl] <= k_lag[(kl / LA_GSZ)*ID_W];
					lock_k1_la[kl] <= (ID_W > 1) ? k_lag[(kl / LA_GSZ)*ID_W + ((ID_W > 1) ? 1 : 0)] : 1'b0;
				end
			end
`endif
		end
	end

	wire unused_ok = &{1'b0, tag_k[7:TAG_LO]};
endmodule

`default_nettype wire
