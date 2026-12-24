/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * hw_axi_split: one AXI4 slave (s_*) to two AXI4 masters (m0_*, m1_*) by
 * address (ws288 p039; spec/library/bus/hw_axi_split.md).  A burst whose start
 * address is in [BASE0, BASE0 + SIZE0) goes to m0, else one in [BASE1,
 * BASE1 + SIZE1) to m1 (range 0 first; SIZE 0 = no range); any other is
 * answered here with DECERR (a write after its last beat, a read with
 * AxLEN + 1 beats of zeros).  A burst must not leave its range (ranges on
 * 4 KiB boundaries: AXI bursts do not cross 4 KiB).  The data width, the
 * IDs and the clock are not changed.
 *
 * Order (AXI): the transactions of one ID and direction in flight all go
 * to one destination; a request of an ID that has transactions in flight
 * at another destination (DECERR included) waits until they are answered,
 * so the responses of each ID come back in order.  2^CNT_W - 1 of them per
 * ID and direction at most.  W follows the order of the AWs: an AW taken
 * from s_* puts its destination in a queue of 2^WQ_LOG2, and its beats go
 * there, also before the destination took the AW (a slave may wait for
 * WVALID before AWREADY).  Responses: B from m0, m1 and the DECERR queue
 * in turn; R one burst at a time (a source keeps R until its RLAST), so
 * the bursts on s_* never interleave.  AW and AR pass through a register
 * stage each (a new one is taken when the stage is empty or leaving).
 * Carried: id, addr, len, size, burst, cache, prot (no lock, qos, region).
 */

`timescale 1ns / 1ps
`default_nettype none

module hw_axi_split_usp #(
	parameter A_W = 32,
	parameter D_W = 64,
	parameter ID_W = 1,
	parameter [A_W-1:0] BASE0 = {A_W{1'b0}},
	parameter [A_W-1:0] SIZE0 = {A_W{1'b0}},
	parameter [A_W-1:0] BASE1 = {A_W{1'b0}},
	parameter [A_W-1:0] SIZE1 = {A_W{1'b0}},
	parameter CNT_W = 3,	/* transactions in flight per ID and direction < 2^CNT_W */
	parameter WQ_LOG2 = 2	/* AWs whose beats are not all through */
) (
	input wire clk,
	input wire rst_n,

	input wire [ID_W-1:0] s_awid,
	input wire [A_W-1:0] s_awaddr,
	input wire [7:0] s_awlen,
	input wire [2:0] s_awsize,
	input wire [1:0] s_awburst,
	input wire [3:0] s_awcache,
	input wire [2:0] s_awprot,
	input wire s_awvalid,
	output wire s_awready,
	input wire [D_W-1:0] s_wdata,
	input wire [D_W/8-1:0] s_wstrb,
	input wire s_wlast,
	input wire s_wvalid,
	output wire s_wready,
	output wire [ID_W-1:0] s_bid,
	output wire [1:0] s_bresp,
	output wire s_bvalid,
	input wire s_bready,
	input wire [ID_W-1:0] s_arid,
	input wire [A_W-1:0] s_araddr,
	input wire [7:0] s_arlen,
	input wire [2:0] s_arsize,
	input wire [1:0] s_arburst,
	input wire [3:0] s_arcache,
	input wire [2:0] s_arprot,
	input wire s_arvalid,
	output wire s_arready,
	output wire [ID_W-1:0] s_rid,
	output wire [D_W-1:0] s_rdata,
	output wire [1:0] s_rresp,
	output wire s_rlast,
	output wire s_rvalid,
	input wire s_rready,

	output wire [ID_W-1:0] m0_awid,
	output wire [A_W-1:0] m0_awaddr,
	output wire [7:0] m0_awlen,
	output wire [2:0] m0_awsize,
	output wire [1:0] m0_awburst,
	output wire [3:0] m0_awcache,
	output wire [2:0] m0_awprot,
	output wire m0_awvalid,
	input wire m0_awready,
	output wire [D_W-1:0] m0_wdata,
	output wire [D_W/8-1:0] m0_wstrb,
	output wire m0_wlast,
	output wire m0_wvalid,
	input wire m0_wready,
	input wire [ID_W-1:0] m0_bid,
	input wire [1:0] m0_bresp,
	input wire m0_bvalid,
	output wire m0_bready,
	output wire [ID_W-1:0] m0_arid,
	output wire [A_W-1:0] m0_araddr,
	output wire [7:0] m0_arlen,
	output wire [2:0] m0_arsize,
	output wire [1:0] m0_arburst,
	output wire [3:0] m0_arcache,
	output wire [2:0] m0_arprot,
	output wire m0_arvalid,
	input wire m0_arready,
	input wire [ID_W-1:0] m0_rid,
	input wire [D_W-1:0] m0_rdata,
	input wire [1:0] m0_rresp,
	input wire m0_rlast,
	input wire m0_rvalid,
	output wire m0_rready,

	output wire [ID_W-1:0] m1_awid,
	output wire [A_W-1:0] m1_awaddr,
	output wire [7:0] m1_awlen,
	output wire [2:0] m1_awsize,
	output wire [1:0] m1_awburst,
	output wire [3:0] m1_awcache,
	output wire [2:0] m1_awprot,
	output wire m1_awvalid,
	input wire m1_awready,
	output wire [D_W-1:0] m1_wdata,
	output wire [D_W/8-1:0] m1_wstrb,
	output wire m1_wlast,
	output wire m1_wvalid,
	input wire m1_wready,
	input wire [ID_W-1:0] m1_bid,
	input wire [1:0] m1_bresp,
	input wire m1_bvalid,
	output wire m1_bready,
	output wire [ID_W-1:0] m1_arid,
	output wire [A_W-1:0] m1_araddr,
	output wire [7:0] m1_arlen,
	output wire [2:0] m1_arsize,
	output wire [1:0] m1_arburst,
	output wire [3:0] m1_arcache,
	output wire [2:0] m1_arprot,
	output wire m1_arvalid,
	input wire m1_arready,
	input wire [ID_W-1:0] m1_rid,
	input wire [D_W-1:0] m1_rdata,
	input wire [1:0] m1_rresp,
	input wire m1_rlast,
	input wire m1_rvalid,
	output wire m1_rready
);
	localparam [A_W:0] END0 = {1'b0, BASE0} + {1'b0, SIZE0};
	localparam [A_W:0] END1 = {1'b0, BASE1} + {1'b0, SIZE1};
	localparam [1:0] T_ERR = 2'd2;
	/* An AW or AR stage: {id, addr, len, size, burst, cache, prot}. */
	localparam AXW = ID_W + A_W + 8 + 3 + 2 + 4 + 3;

	function [1:0] dest;
		input [A_W-1:0] a;
		begin
			/* a >= BASE as {a, 1} > {BASE, 0} (no constant compare for BASE 0) */
			if (SIZE0 != {A_W{1'b0}} && {a, 1'b1} > {BASE0, 1'b0} && {1'b0, a} < END0)
				dest = 2'd0;
			else if (SIZE1 != {A_W{1'b0}} && {a, 1'b1} > {BASE1, 1'b0} && {1'b0, a} < END1)
				dest = 2'd1;
			else
				dest = T_ERR;
		end
	endfunction

	wire [1:0] aw_t_pre = dest(s_awaddr);
	wire [1:0] ar_t_pre = dest(s_araddr);

	wire aw_s_valid, aw_s_ready;
	wire [1:0] aw_s_t;
	wire [ID_W-1:0] aw_s_id;
	wire [A_W-1:0] aw_s_addr;
	wire [7:0] aw_s_len;
	wire [2:0] aw_s_size;
	wire [1:0] aw_s_burst;
	wire [3:0] aw_s_cache;
	wire [2:0] aw_s_prot;
	hw_skid_usp #(.WIDTH(2 + AXW), .RST_DATA(0)) u_aw_in_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(s_awvalid), .in_ready(s_awready),
		.in_data({aw_t_pre, s_awid, s_awaddr, s_awlen, s_awsize, s_awburst, s_awcache, s_awprot}),
		.out_valid(aw_s_valid), .out_ready(aw_s_ready),
		.out_data({aw_s_t, aw_s_id, aw_s_addr, aw_s_len, aw_s_size, aw_s_burst, aw_s_cache, aw_s_prot})
	);

	wire ar_s_valid, ar_s_ready;
	wire [1:0] ar_s_t;
	wire [ID_W-1:0] ar_s_id;
	wire [A_W-1:0] ar_s_addr;
	wire [7:0] ar_s_len;
	wire [2:0] ar_s_size;
	wire [1:0] ar_s_burst;
	wire [3:0] ar_s_cache;
	wire [2:0] ar_s_prot;
	hw_skid_usp #(.WIDTH(2 + AXW), .RST_DATA(0)) u_ar_in_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(s_arvalid), .in_ready(s_arready),
		.in_data({ar_t_pre, s_arid, s_araddr, s_arlen, s_arsize, s_arburst, s_arcache, s_arprot}),
		.out_valid(ar_s_valid), .out_ready(ar_s_ready),
		.out_data({ar_s_t, ar_s_id, ar_s_addr, ar_s_len, ar_s_size, ar_s_burst, ar_s_cache, ar_s_prot})
	);

	/* The transactions in flight per ID: writes from the AW taken to the B
	 * given, reads from the AR to the last R beat. */
	wire aw_new, ar_new, b_done, r_done, aw_ok, ar_ok;
`ifdef MUT_SPLIT_NOWAIT
	wire aw_id_ok = 1'b1, ar_id_ok = 1'b1;
`else
	wire aw_id_ok = aw_ok, ar_id_ok = ar_ok;
`endif
	wire [1:0] aw_t_in = aw_s_t;
	wire [1:0] ar_t_in = ar_s_t;

	hw_axi_idtrack #(.ID_W(ID_W), .CNT_W(CNT_W)) wtr (
		.clk(clk), .rst_n(rst_n), .take(aw_new), .take_id(aw_s_id), .take_dst(aw_t_in),
		.done(b_done), .done_id(s_bid), .q_id(aw_s_id), .q_dst(aw_t_in), .ok(aw_ok)
	);
	hw_axi_idtrack #(.ID_W(ID_W), .CNT_W(CNT_W)) rtr (
		.clk(clk), .rst_n(rst_n), .take(ar_new), .take_id(ar_s_id), .take_dst(ar_t_in),
		.done(r_done), .done_id(s_rid), .q_id(ar_s_id), .q_dst(ar_t_in), .ok(ar_ok)
	);

	/* ---------------------------------------------------- AW and W */

	reg aw_v;
	reg [1:0] aw_t;
	reg [AXW-1:0] aw_p;
	wire wq_in_ready, wq_out_valid;
	wire [1:0] w_t;
	wire [ID_W-1:0] w_id;
	wire eb_in_ready;

	/* The stage leaves: its destination took it (DECERR: at once). */
	wire aw_go = aw_v && (aw_t == 2'd0 ? m0_awready : aw_t == 2'd1 ? m1_awready : 1'b1);
	assign aw_s_ready = rst_n && (!aw_v || aw_go) && wq_in_ready && aw_id_ok;
	assign aw_new = aw_s_valid && aw_s_ready;

`ifdef SYNTH_ASIC
	localparam integer AX_SLW = 12;
	localparam integer AX_NSL = (AXW + AX_SLW - 1) / AX_SLW;
	wire [AXW-1:0] aw_in_bus = {s_awid, s_awaddr, s_awlen, s_awsize, s_awburst, s_awcache, s_awprot};
	(* keep = "true", dont_touch = "true" *) reg [AX_NSL-1:0] aw_v_sl;
	(* keep = "true", dont_touch = "true" *) reg [1:0] aw_t_sl [0:AX_NSL-1];
	wire [AX_NSL-1:0] aw_go_sl, aw_new_sl;
	genvar gaw;
	generate
		for (gaw = 0; gaw < AX_NSL; gaw = gaw + 1) begin : g_aw_sl
			localparam integer LO = gaw * AX_SLW;
			localparam integer HI = ((gaw + 1) * AX_SLW > AXW) ? (AXW - 1) : ((gaw + 1) * AX_SLW - 1);
			localparam integer SW = HI - LO + 1;
			assign aw_go_sl[gaw]  = aw_v_sl[gaw] && (aw_t_sl[gaw] == 2'd0 ? m0_awready : aw_t_sl[gaw] == 2'd1 ? m1_awready : 1'b1);
			assign aw_new_sl[gaw] = s_awvalid && rst_n && (!aw_v_sl[gaw] || aw_go_sl[gaw]) && wq_in_ready && aw_id_ok;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					aw_v_sl[gaw] <= 1'b0;
					aw_t_sl[gaw] <= 2'd0;
					aw_p[LO +: SW] <= {SW{1'b0}};
				end else if (aw_new_sl[gaw]) begin
					aw_v_sl[gaw] <= 1'b1;
					aw_t_sl[gaw] <= aw_t_in;
					aw_p[LO +: SW] <= aw_in_bus[LO +: SW];
				end else if (aw_go_sl[gaw]) begin
					aw_v_sl[gaw] <= 1'b0;
				end
			end
		end
	endgenerate
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			aw_v <= 1'b0;
			aw_t <= 2'd0;
		end else if (aw_new) begin
			aw_v <= 1'b1;
			aw_t <= aw_t_in;
		end else if (aw_go) begin
			aw_v <= 1'b0;
		end
	end
`else
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			aw_v <= 1'b0;
			aw_t <= 2'd0;
			aw_p <= {AXW{1'b0}};
		end else if (aw_new) begin
			aw_v <= 1'b1;
			aw_t <= aw_t_in;
			aw_p <= {aw_s_id, aw_s_addr, aw_s_len, aw_s_size, aw_s_burst, aw_s_cache, aw_s_prot};
		end else if (aw_go) begin
			aw_v <= 1'b0;
		end
	end
`endif

	assign {m0_awid, m0_awaddr, m0_awlen, m0_awsize, m0_awburst, m0_awcache, m0_awprot} = aw_p;
	assign {m1_awid, m1_awaddr, m1_awlen, m1_awsize, m1_awburst, m1_awcache, m1_awprot} = aw_p;
	assign m0_awvalid = aw_v && aw_t == 2'd0;
	assign m1_awvalid = aw_v && aw_t == 2'd1;

	/* The destinations of the bursts whose beats are owed, in AW order. */
	wire [WQ_LOG2:0] wq_count;
	wire w_ok = s_wvalid && wq_out_valid;
	wire w_err = w_t == T_ERR;
	wire w_fire = w_ok && (w_t == 2'd0 ? m0_wready : w_t == 2'd1 ? m1_wready :
		!s_wlast || eb_in_ready);

	hw_fifo #(.W(2 + ID_W), .DEPTH_LOG2(WQ_LOG2)) wq (
		.clk(clk), .rst_n(rst_n), .in_valid(aw_new), .in_ready(wq_in_ready),
		.in_data({aw_t_in, aw_s_id}), .out_valid(wq_out_valid),
		.out_ready(w_fire && s_wlast), .out_data({w_t, w_id}), .count(wq_count)
	);

	assign s_wready = wq_out_valid && (w_t == 2'd0 ? m0_wready : w_t == 2'd1 ? m1_wready :
		!s_wlast || eb_in_ready);
	assign m0_wdata = s_wdata;
	assign m0_wstrb = s_wstrb;
	assign m0_wlast = s_wlast;
`ifdef MUT_SPLIT_WAFTER
	assign m0_wvalid = w_ok && w_t == 2'd0 && !(aw_v && aw_t == 2'd0);
`else
	assign m0_wvalid = w_ok && w_t == 2'd0;
`endif
	assign m1_wdata = s_wdata;
	assign m1_wstrb = s_wstrb;
	assign m1_wlast = s_wlast;
`ifdef MUT_SPLIT_WAFTER
	assign m1_wvalid = w_ok && w_t == 2'd1 && !(aw_v && aw_t == 2'd1);
`else
	assign m1_wvalid = w_ok && w_t == 2'd1;
`endif

	/* The DECERR writes' responses, after their last beat. */
	wire eb_valid;
	wire [ID_W-1:0] eb_id;
	wire [WQ_LOG2:0] eb_count;
	wire eb_take;

	hw_fifo #(.W(ID_W), .DEPTH_LOG2(WQ_LOG2)) eb (
		.clk(clk), .rst_n(rst_n), .in_valid(w_fire && s_wlast && w_err),
		.in_ready(eb_in_ready), .in_data(w_id), .out_valid(eb_valid), .out_ready(eb_take),
		.out_data(eb_id), .count(eb_count)
	);

	/* ------------------------------------------------------------ B */

	/* The source shown on s_b*: 0 m0, 1 m1, 2 DECERR, in turn. */
	wire [2:0] b_v = {eb_valid, m1_bvalid, m0_bvalid};
	wire [1:0] b_sel;

	hw_arb3 barb (.clk(clk), .rst_n(rst_n), .v(b_v), .fire(b_done), .last(1'b1), .sel(b_sel));

`ifdef SYNTH_ASIC
	reg b_hold_r;
	reg [1:0] b_hsel_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			b_hold_r <= 1'b0;
			b_hsel_r <= 2'd0;
		end else begin
			b_hold_r <= 1'b0; /* last is 1: b_hold_r tracks !fire && shown only */
			if (!b_done && s_bvalid)
				b_hold_r <= 1'b1;
			b_hsel_r <= b_sel;
		end
	end
	assign s_bvalid = b_hold_r ? b_v[b_hsel_r] : (|b_v);
`else
	assign s_bvalid = b_sel == 2'd0 ? b_v[0] : b_sel == 2'd1 ? b_v[1] : b_v[2];
`endif
	assign s_bid = b_sel == 2'd0 ? m0_bid : b_sel == 2'd1 ? m1_bid : eb_id;
	assign s_bresp = b_sel == 2'd0 ? m0_bresp : b_sel == 2'd1 ? m1_bresp : 2'b11;
	assign m0_bready = s_bready && b_sel == 2'd0;
	assign m1_bready = s_bready && b_sel == 2'd1;
	assign eb_take = s_bready && b_sel == 2'd2;
	assign b_done = s_bvalid && s_bready;

	/* ---------------------------------------------------- AR and R */

	reg ar_v;
	reg [1:0] ar_t;
	reg [AXW-1:0] ar_p;
	reg er_v;	/* a DECERR read being answered */
	reg [ID_W-1:0] er_id;
	reg [7:0] er_left;	/* beats after the one shown */
	wire er_beat;

	wire ar_go = ar_v && (ar_t == 2'd0 ? m0_arready : ar_t == 2'd1 ? m1_arready : !er_v);
	assign ar_s_ready = rst_n && (!ar_v || ar_go) && ar_id_ok;
	assign ar_new = ar_s_valid && ar_s_ready;

`ifdef SYNTH_ASIC
	wire [AXW-1:0] ar_in_bus = {s_arid, s_araddr, s_arlen, s_arsize, s_arburst, s_arcache, s_arprot};
	(* keep = "true", dont_touch = "true" *) reg [AX_NSL-1:0] ar_v_sl;
	(* keep = "true", dont_touch = "true" *) reg [1:0] ar_t_sl [0:AX_NSL-1];
	wire [AX_NSL-1:0] ar_go_sl, ar_new_sl;
	genvar gar;
	generate
		for (gar = 0; gar < AX_NSL; gar = gar + 1) begin : g_ar_sl
			localparam integer LO = gar * AX_SLW;
			localparam integer HI = ((gar + 1) * AX_SLW > AXW) ? (AXW - 1) : ((gar + 1) * AX_SLW - 1);
			localparam integer SW = HI - LO + 1;
			assign ar_go_sl[gar]  = ar_v_sl[gar] && (ar_t_sl[gar] == 2'd0 ? m0_arready : ar_t_sl[gar] == 2'd1 ? m1_arready : !er_v);
			assign ar_new_sl[gar] = s_arvalid && rst_n && (!ar_v_sl[gar] || ar_go_sl[gar]) && ar_id_ok;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					ar_v_sl[gar] <= 1'b0;
					ar_t_sl[gar] <= 2'd0;
					ar_p[LO +: SW] <= {SW{1'b0}};
				end else if (ar_new_sl[gar]) begin
					ar_v_sl[gar] <= 1'b1;
					ar_t_sl[gar] <= ar_t_in;
					ar_p[LO +: SW] <= ar_in_bus[LO +: SW];
				end else if (ar_go_sl[gar]) begin
					ar_v_sl[gar] <= 1'b0;
				end
			end
		end
	endgenerate
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ar_v <= 1'b0;
			ar_t <= 2'd0;
		end else if (ar_new) begin
			ar_v <= 1'b1;
			ar_t <= ar_t_in;
		end else if (ar_go) begin
			ar_v <= 1'b0;
		end
	end
`else
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ar_v <= 1'b0;
			ar_t <= 2'd0;
			ar_p <= {AXW{1'b0}};
		end else if (ar_new) begin
			ar_v <= 1'b1;
			ar_t <= ar_t_in;
			ar_p <= {ar_s_id, ar_s_addr, ar_s_len, ar_s_size, ar_s_burst, ar_s_cache, ar_s_prot};
		end else if (ar_go) begin
			ar_v <= 1'b0;
		end
	end
`endif

	assign {m0_arid, m0_araddr, m0_arlen, m0_arsize, m0_arburst, m0_arcache, m0_arprot} = ar_p;
	assign {m1_arid, m1_araddr, m1_arlen, m1_arsize, m1_arburst, m1_arcache, m1_arprot} = ar_p;
	assign m0_arvalid = ar_v && ar_t == 2'd0;
	assign m1_arvalid = ar_v && ar_t == 2'd1;

	wire [ID_W-1:0] arp_id = ar_p[AXW-1 -: ID_W];
	wire [7:0] arp_len = ar_p[AXW-ID_W-A_W-1 -: 8];
	wire [7:0] er_left_n;
	wire unused_er_co;

	hw_sub #(.W(8)) er_sub (.a(er_left), .b(8'd1), .bi(1'b0), .d(er_left_n), .bo(unused_er_co));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			er_v <= 1'b0;
			er_id <= {ID_W{1'b0}};
			er_left <= 8'd0;
`ifdef SYNTH_ASIC
		end else if (ar_go_err_l) begin
`else
		end else if (ar_go && ar_t == T_ERR) begin
`endif
			er_v <= 1'b1;
			er_id <= arp_id;
			er_left <= arp_len;
		end else if (er_beat) begin
			if (er_left == 8'd0)
				er_v <= 1'b0;
			else
				er_left <= er_left_n;
		end
	end

	/* The source shown on s_r*, kept for a whole burst. */
	wire [2:0] r_v = {er_v, m1_rvalid, m0_rvalid};
	wire [1:0] r_sel;
	wire r_fire = s_rvalid && s_rready;

	hw_arb3 rarb (.clk(clk), .rst_n(rst_n), .v(r_v), .fire(r_fire), .last(s_rlast), .sel(r_sel));

`ifdef SYNTH_ASIC
	reg r_hold_r;
	reg [1:0] r_hsel_r;
	reg [2:0] r_prev_oh;
	(* keep = "true", dont_touch = "true" *) reg [7:0] er_left_e;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_hold_r  <= 1'b0;
			r_hsel_r  <= 2'd0;
			r_prev_oh <= 3'b100;
			er_left_e <= 8'd0;
		end else begin
			r_hold_r <= r_fire ? !s_rlast : (r_hold_r || s_rvalid);
			r_hsel_r <= r_sel;
			if (r_done)
				r_prev_oh <= {r_sel[1], !r_sel[1] && r_sel[0], !r_sel[1] && !r_sel[0]};
			if (ar_go_err_e)
				er_left_e[3:0] <= arp_len[3:0];
			else if (er_beat && (er_left_e != 8'd0))
				er_left_e[3:0] <= er_left_n[3:0];
			if (ar_go_err_e2)
				er_left_e[7:4] <= arp_len[7:4];
			else if (er_beat && (er_left_e != 8'd0))
				er_left_e[7:4] <= er_left_n[7:4];
		end
	end
	wire r_pick_oh0 = (r_prev_oh[2] && r_v[0]) || (r_prev_oh[1] && !r_v[2] && r_v[0]) || (r_prev_oh[0] && !r_v[1] && !r_v[2]);
	wire r_pick_oh1 = (r_prev_oh[0] && r_v[1]) || (r_prev_oh[2] && !r_v[0] && r_v[1]) || (r_prev_oh[1] && !r_v[2] && !r_v[0]);
	wire r_pick_oh2 = !(r_pick_oh0 || r_pick_oh1);
	wire [2:0] r_pick_oh = {r_pick_oh2, r_pick_oh1, r_pick_oh0};
	wire [2:0] r_sel_oh = r_hold_r ? {r_hsel_r[1], !r_hsel_r[1] && r_hsel_r[0], !r_hsel_r[1] && !r_hsel_r[0]} : r_pick_oh;

	assign s_rvalid = r_hold_r ? r_v[r_hsel_r] : (|r_v);
	assign s_rid    = r_sel_oh[0] ? m0_rid    : r_sel_oh[1] ? m1_rid    : er_id;
	assign s_rresp  = r_sel_oh[0] ? m0_rresp  : r_sel_oh[1] ? m1_rresp  : 2'b11;
	assign s_rlast  = r_sel_oh[0] ? m0_rlast  : r_sel_oh[1] ? m1_rlast  : (er_left_e == 8'd0);

	localparam integer RD_SLW  = 11;
	localparam integer RD_NSL  = (D_W + RD_SLW - 1) / RD_SLW;
	(* keep = "true", dont_touch = "true" *) reg [RD_NSL-1:0] r_hold_sl, r_hsel0_sl, r_hsel1_sl, er_v_sl;
	(* keep = "true", dont_touch = "true" *) reg [2:0] r_prev_sl [0:RD_NSL-1];
	(* keep = "true", dont_touch = "true" *) reg [3:0] ar_v_er, er_v_er;
	(* keep = "true", dont_touch = "true" *) reg [1:0] ar_t_erd, ar_t_erl, ar_t_erle, ar_t_erle2;
	wire ar_go_err_d  = ar_v_er[0] && !er_v_er[0] && (ar_t_erd   == T_ERR);
	wire ar_go_err_l  = ar_v_er[1] && !er_v_er[1] && (ar_t_erl   == T_ERR);
	wire ar_go_err_e  = ar_v_er[2] && !er_v_er[2] && (ar_t_erle  == T_ERR);
	wire ar_go_err_e2 = ar_v_er[3] && !er_v_er[3] && (ar_t_erle2 == T_ERR);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ar_v_er    <= 4'd0;
			er_v_er    <= 4'd0;
			ar_t_erd   <= 2'd0;
			ar_t_erl   <= 2'd0;
			ar_t_erle  <= 2'd0;
			ar_t_erle2 <= 2'd0;
		end else begin
			if (ar_new) begin
				ar_v_er    <= 4'hF;
				ar_t_erd   <= ar_t_in;
				ar_t_erl   <= ar_t_in;
				ar_t_erle  <= ar_t_in;
				ar_t_erle2 <= ar_t_in;
			end else if (ar_go) begin
				ar_v_er <= 4'd0;
			end
			if (ar_go_err_d)  er_v_er[0] <= 1'b1;
			else if (er_beat && (er_left_e == 8'd0)) er_v_er[0] <= 1'b0;
			if (ar_go_err_l)  er_v_er[1] <= 1'b1;
			else if (er_beat && (er_left_e == 8'd0)) er_v_er[1] <= 1'b0;
			if (ar_go_err_e)  er_v_er[2] <= 1'b1;
			else if (er_beat && (er_left_e == 8'd0)) er_v_er[2] <= 1'b0;
			if (ar_go_err_e2) er_v_er[3] <= 1'b1;
			else if (er_beat && (er_left_e == 8'd0)) er_v_er[3] <= 1'b0;
		end
	end
	genvar grd;
	generate
		for (grd = 0; grd < RD_NSL; grd = grd + 1) begin : g_rdata_sl
			localparam integer LO = grd * RD_SLW;
			localparam integer HI = ((grd + 1) * RD_SLW > D_W) ? (D_W - 1) : ((grd + 1) * RD_SLW - 1);
			localparam integer SW = HI - LO + 1;
			wire rv2_s = er_v_sl[grd];
			wire p0 = (r_prev_sl[grd][2] && r_v[0]) || (r_prev_sl[grd][1] && !rv2_s && r_v[0]) || (r_prev_sl[grd][0] && !r_v[1] && !rv2_s);
			wire p1 = (r_prev_sl[grd][0] && r_v[1]) || (r_prev_sl[grd][2] && !r_v[0] && r_v[1]) || (r_prev_sl[grd][1] && !rv2_s && !r_v[0]);
			wire sel0 = r_hold_sl[grd] ? r_hsel0_sl[grd] : p0;
			wire sel1 = r_hold_sl[grd] ? r_hsel1_sl[grd] : p1;
			wire sel2 = !(sel0 || sel1);
			wire r_sv_s   = r_hold_sl[grd] ? (r_hsel0_sl[grd] ? r_v[0] : r_hsel1_sl[grd] ? r_v[1] : rv2_s) : (r_v[0] || r_v[1] || rv2_s);
			wire r_last_s = sel0 ? m0_rlast : sel1 ? m1_rlast : (er_left_e == 8'd0);
			wire r_fire_s = r_sv_s && s_rready;
			wire r_done_s = r_fire_s && r_last_s;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					er_v_sl[grd]    <= 1'b0;
					r_hold_sl[grd]  <= 1'b0;
					r_hsel0_sl[grd] <= 1'b0;
					r_hsel1_sl[grd] <= 1'b0;
					r_prev_sl[grd]  <= 3'b100;
				end else begin
					if (ar_go_err_d)
						er_v_sl[grd] <= 1'b1;
					else if (er_beat && (er_left_e == 8'd0))
						er_v_sl[grd] <= 1'b0;
					r_hold_sl[grd]  <= r_fire_s ? !r_last_s : (r_hold_sl[grd] || r_sv_s);
					r_hsel0_sl[grd] <= sel0;
					r_hsel1_sl[grd] <= sel1;
					if (r_done_s)
						r_prev_sl[grd] <= {sel2, sel1, sel0};
				end
			end
			assign s_rdata[LO +: SW] = ({SW{sel0}} & m0_rdata[LO +: SW]) |
			                           ({SW{sel1}} & m1_rdata[LO +: SW]);
		end
	endgenerate
`else
	assign s_rvalid = r_sel == 2'd0 ? r_v[0] : r_sel == 2'd1 ? r_v[1] : r_v[2];
	assign s_rid = r_sel == 2'd0 ? m0_rid : r_sel == 2'd1 ? m1_rid : er_id;
	assign s_rresp = r_sel == 2'd0 ? m0_rresp : r_sel == 2'd1 ? m1_rresp : 2'b11;
	assign s_rlast = r_sel == 2'd0 ? m0_rlast : r_sel == 2'd1 ? m1_rlast : er_left == 8'd0;
	assign s_rdata = r_sel == 2'd0 ? m0_rdata : r_sel == 2'd1 ? m1_rdata : {D_W{1'b0}};
`endif
	assign m0_rready = s_rready && r_sel == 2'd0;
	assign m1_rready = s_rready && r_sel == 2'd1;
	assign er_beat = s_rready && r_sel == 2'd2 && er_v;
	assign r_done = r_fire && s_rlast;

	wire unused_ok = &{1'b0, wq_count, eb_count, unused_er_co};
endmodule

`default_nettype wire
