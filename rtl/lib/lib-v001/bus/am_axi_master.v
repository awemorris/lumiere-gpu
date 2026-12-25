/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_axi_master: turns memory-line requests into AXI bursts.  One request
 * is one line of LINE_BYTES: a read returns the line, a write sends it with
 * per-byte enables.  A line is one INCR burst of LINE_BYTES * 8 / DATA_W
 * beats of DATA_W bits (4 beats of 64 bits for a 32-byte line on a Zynq HP
 * port; 1 beat of 512 bits for a 64-byte line on the KC705's MIG).  Lines
 * are aligned, so no burst crosses a 4 KiB boundary.
 *
 * Every request carries UW bits of user data (the MC puts the client and
 * its tag there) that come back with its response.  Every request has
 * exactly one response: a read's with the line, a write's after its BRESP.
 * error is set for SLVERR and DECERR.  There is no back-pressure on
 * responses: the receiver takes rsp_valid when it comes.  R is always
 * ready; B waits for a cycle in which no read response is made.
 *
 * IDs (ws288 p039): each request names one of NID AXI IDs (req_id; the MC
 * uses one per destination, docs/ghci.md section 11.2).  The bursts of one
 * ID are answered in order (AXI), reads and writes separately; those of
 * different IDs may be answered in any order, and the read beats of
 * different IDs may interleave (each ID has its own line buffer).  The
 * order key (req_key, the MC's client): a request is not accepted while a
 * burst of the same direction and key is outstanding on another ID, so the
 * requests of one key are answered in order, reads and writes each (a read
 * and a write are not ordered against each other).  NID = 1: one ID, 0.
 *
 * Up to 2^OUTSTANDING_LOG2 reads and as many writes are in flight per ID.  A write
 * is accepted when its address and all of its beats can go out, and its
 * beats follow from a line buffer, so W never waits for a request.
 *
 * Quiesce: while halt is 1 no new request is accepted (req_ready is 0);
 * an accepted write still sends all of its beats and every outstanding
 * burst still gets its response.  idle is 1 when every accepted request's
 * response has been delivered (rsp_valid included).
 *
 * The AXI signals follow AXI4; an AXI3 port (a Zynq HP port) takes the low
 * four bits of m_awlen/m_arlen and the low two of m_awsize/m_arsize, and
 * its WID is 0 (and its AxID the low bits of m_awid/m_arid).  AxCACHE is 0011 (normal, non-cacheable, bufferable),
 * AxPROT 000, AxBURST INCR.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_axi_master #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter DATA_W = 64,
	parameter UW = 16,
	parameter OUTSTANDING_LOG2 = 5,	/* per ID and direction */
	parameter NID = 1,	/* AXI IDs used: 1 (ID 0) or 2^ID_W */
	parameter ID_W = 1,	/* AxID bits */
	parameter KEY_W = 8	/* order key bits */
) (
	input wire clk,
	input wire rst_n,

	input wire halt,
	output wire idle,

	input wire req_valid,
	output wire req_ready,
	input wire req_write,
	input wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	input wire [LINE_BYTES-1:0] req_be,
	input wire [LINE_BYTES*8-1:0] req_wdata,
	input wire [UW-1:0] req_user,
	input wire [ID_W-1:0] req_id,
	input wire [KEY_W-1:0] req_key,

	output reg rsp_valid,
	output reg rsp_write,
	output reg [UW-1:0] rsp_user,
	output reg [LINE_BYTES*8-1:0] rsp_rdata,
	output reg rsp_error,

	output wire [ID_W-1:0] m_awid,
	output wire [ADDR_W-1:0] m_awaddr,
	output wire [7:0] m_awlen,
	output wire [2:0] m_awsize,
	output wire [1:0] m_awburst,
	output wire [3:0] m_awcache,
	output wire [2:0] m_awprot,
	output wire m_awvalid,
	input wire m_awready,
	output wire [DATA_W-1:0] m_wdata,
	output wire [DATA_W/8-1:0] m_wstrb,
	output wire m_wlast,
	output wire m_wvalid,
	input wire m_wready,
	input wire [ID_W-1:0] m_bid,
	input wire [1:0] m_bresp,
	input wire m_bvalid,
	output wire m_bready,
	output wire [ID_W-1:0] m_arid,
	output wire [ADDR_W-1:0] m_araddr,
	output wire [7:0] m_arlen,
	output wire [2:0] m_arsize,
	output wire [1:0] m_arburst,
	output wire [3:0] m_arcache,
	output wire [2:0] m_arprot,
	output wire m_arvalid,
	input wire m_arready,
	input wire [ID_W-1:0] m_rid,
	input wire [DATA_W-1:0] m_rdata,
	input wire [1:0] m_rresp,
	input wire m_rlast,
	input wire m_rvalid,
	output wire m_rready
);
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam BEATS = LINE_BITS / DATA_W;
	/* verilator lint_off WIDTHTRUNC */
	localparam [7:0] AXLEN = BEATS - 1;
	/* verilator lint_on WIDTHTRUNC */
	localparam [2:0] AXSIZE = DATA_W == 8 ? 3'd0 : DATA_W == 16 ? 3'd1 :
		DATA_W == 32 ? 3'd2 : DATA_W == 64 ? 3'd3 : DATA_W == 128 ? 3'd4 :
		DATA_W == 256 ? 3'd5 : DATA_W == 512 ? 3'd6 : 3'd7;
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam O = OUTSTANDING_LOG2;

	/* The burst attributes. */
	assign m_awlen = AXLEN;
	assign m_arlen = AXLEN;
	assign m_awsize = AXSIZE;
	assign m_arsize = AXSIZE;
	assign m_awburst = 2'b01;
	assign m_arburst = 2'b01;
	assign m_awcache = 4'b0011;
	assign m_arcache = 4'b0011;
	assign m_awprot = 3'b000;
	assign m_arprot = 3'b000;

	/* The IDs as indices (NID = 1: all 0). */
	wire [ID_W-1:0] q_id = NID > 1 ? req_id : {ID_W{1'b0}};
	wire [ID_W-1:0] b_id = NID > 1 ? m_bid : {ID_W{1'b0}};
	wire [ID_W-1:0] r_id = NID > 1 ? m_rid : {ID_W{1'b0}};

	/* Users of the outstanding bursts, in order, per ID: their room
	 * (wq_rdy/rq_rdy), the key's presence (wq_has/rq_has), the oldest's
	 * user (wq_user/rq_user) and whether any is outstanding. */
	wire [NID-1:0] wq_rdy, wq_has, wq_any, rq_rdy, rq_has, rq_any;
	wire [NID*UW-1:0] wq_user, rq_user;

	/* Write path: the address skid buffer, the line buffer and the beat. */
	localparam AW_SKID_W = ID_W + LA_W;
	wire [AW_SKID_W-1:0] aw_skid_in_data = {q_id, req_line};
	wire aw_skid_in_ready;
	wire aw_skid_out_valid;
	wire [AW_SKID_W-1:0] aw_skid_out_data;
	wire [ID_W-1:0] aw_skid_out_id;
	wire [LA_W-1:0] aw_skid_out_line;
	assign {aw_skid_out_id, aw_skid_out_line} = aw_skid_out_data;

	am_skid #(.W(AW_SKID_W)) u_aw_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(wr_take),
		.in_ready(aw_skid_in_ready),
		.in_data(aw_skid_in_data),
		.out_valid(aw_skid_out_valid),
		.out_ready(m_awready),
		.out_data(aw_skid_out_data)
	);

	reg w_busy;
`ifdef SYNTH_ASIC
	(* keep = "true", dont_touch = "true" *) reg w_busy_ctl, w_busy_beat;
`endif
	reg [7:0] w_beat;
	reg [LINE_BITS-1:0] w_buf;
	reg [LINE_BYTES-1:0] w_be;

	/* Read path via am_skid: provides full 100% throughput, back-to-back
	 * continuous address issue without the 1-cycle serialization bubble. */
	localparam AR_SKID_W = ID_W + LA_W;
	wire [AR_SKID_W-1:0] ar_skid_in_data = {q_id, req_line};
	wire ar_skid_in_ready;
	wire ar_skid_out_valid;
	wire [AR_SKID_W-1:0] ar_skid_out_data;
	wire [ID_W-1:0] ar_skid_out_id;
	wire [LA_W-1:0] ar_skid_out_line;
	assign {ar_skid_out_id, ar_skid_out_line} = ar_skid_out_data;

	am_skid #(.W(AR_SKID_W)) u_ar_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(rd_take_sk),
		.in_ready(ar_skid_in_ready),
		.in_data(ar_skid_in_data),
		.out_valid(ar_skid_out_valid),
		.out_ready(m_arready),
		.out_data(ar_skid_out_data)
	);

	/* A burst of the key on another ID (same direction). */
`ifdef MUT_AXI_NOKEY
	wire w_other = 1'b0, r_other = 1'b0;
`else
	wire w_other = |(wq_has & ~({{(NID-1){1'b0}}, 1'b1} << q_id));
	wire r_other = |(rq_has & ~({{(NID-1){1'b0}}, 1'b1} << q_id));
`endif

	reg rst_active_r;
	(* keep = "true", dont_touch = "true" *) reg rst_act_sk, rst_act_rq, rst_act_rd, rst_act_wq, rst_act_wb2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rst_active_r <= 1'b1;
			rst_act_sk   <= 1'b1;
			rst_act_rq   <= 1'b1;
			rst_act_rd   <= 1'b1;
			rst_act_wq   <= 1'b1;
			rst_act_wb2  <= 1'b1;
		end else begin
			rst_active_r <= 1'b0;
			rst_act_sk   <= 1'b0;
			rst_act_rq   <= 1'b0;
			rst_act_rd   <= 1'b0;
			rst_act_wq   <= 1'b0;
			rst_act_wb2  <= 1'b0;
		end
	end

`ifdef SYNTH_ASIC
	wire wr_can = !halt && aw_skid_in_ready && !w_busy_ctl && wq_rdy[q_id] && !w_other;
`else
	wire wr_can = !halt && aw_skid_in_ready && !w_busy && wq_rdy[q_id] && !w_other;
`endif
	wire rd_can = !halt && ar_skid_in_ready && rq_rdy[q_id] && !r_other;

	assign req_ready = !rst_active_r && (req_write ? wr_can : rd_can);
`ifdef SYNTH_ASIC
	wire wr_take     = !rst_active_r && req_valid && req_write && wr_can;
	wire wr_take_wq  = !rst_act_wq   && req_valid && req_write && wr_can;
	wire wr_take_wb2 = !rst_act_wb2  && req_valid && req_write && wr_can;
	wire rd_take     = !rst_active_r && req_valid && !req_write && rd_can;
	wire rd_take_sk  = !rst_act_sk   && req_valid && !req_write && rd_can;
	wire rd_take_rq  = !rst_act_rq   && req_valid && !req_write && rd_can;
	wire rd_take_rd  = !rst_act_rd   && req_valid && !req_write && rd_can;
`else
	wire wr_take = req_valid && req_ready && req_write;
	wire wr_take_wq = wr_take;
	wire wr_take_wb2 = wr_take;
	wire rd_take = req_valid && req_ready && !req_write;
	wire rd_take_sk = rd_take;
	wire rd_take_rq = rd_take;
	wire rd_take_rd = rd_take;
`endif

	assign idle = !aw_skid_out_valid && !w_busy && !ar_skid_out_valid && !(|wq_any) && !(|rq_any) && !rsp_valid;

	assign m_awid = aw_skid_out_id;
	assign m_awaddr = {aw_skid_out_line, {LINE_SHIFT{1'b0}}};
	assign m_awvalid = aw_skid_out_valid;
	assign m_wdata = w_buf[DATA_W-1:0];
	assign m_wstrb = w_be[DATA_W/8-1:0];
	assign m_wlast = w_beat == AXLEN;
	assign m_wvalid = w_busy;

	assign m_arid = ar_skid_out_id;
	assign m_araddr = {ar_skid_out_line, {LINE_SHIFT{1'b0}}};
	assign m_arvalid = ar_skid_out_valid;
	assign m_rready = 1'b1;

	wire r_done = m_rvalid && m_rlast;
	assign m_bready = !r_done;
	wire b_fire = m_bvalid && m_bready;

	/* Per ID: the user FIFOs and the line being read (beat 0 lowest: the
	 * beats so far are kept in the top of r_buf and shifted down as the
	 * next one arrives), with its error. */
	wire [NID*LINE_BITS-1:0] r_lines;
	wire [NID-1:0] r_errs;

	genvar g;
	generate
		for (g = 0; g < NID; g = g + 1) begin : ids
			localparam [ID_W-1:0] GID = g;
			wire [O:0] wq_count, rq_count;
			wire wq_out_valid, rq_out_valid;
			wire me_r = m_rvalid && r_id == GID;
			reg r_err;

			am_fifo_key #(.W(UW), .KEY_W(KEY_W), .DEPTH_LOG2(O)) wq (
				.clk(clk), .rst_n(rst_n),
				.in_valid(wr_take_wq && q_id == GID), .in_ready(wq_rdy[g]),
				.in_data(req_user), .in_key(req_key),
				.out_valid(wq_out_valid), .out_ready(b_fire && b_id == GID),
				.out_data(wq_user[g*UW +: UW]), .count(wq_count), .key(req_key),
				.has(wq_has[g])
			);
			am_fifo_key #(.W(UW), .KEY_W(KEY_W), .DEPTH_LOG2(O)) rq (
				.clk(clk), .rst_n(rst_n),
				.in_valid(rd_take_rq && q_id == GID), .in_ready(rq_rdy[g]),
				.in_data(req_user), .in_key(req_key),
				.out_valid(rq_out_valid), .out_ready(r_done && r_id == GID),
				.out_data(rq_user[g*UW +: UW]), .count(rq_count), .key(req_key),
				.has(rq_has[g])
			);

			assign wq_any[g] = wq_count != {(O + 1){1'b0}};
			assign rq_any[g] = rq_count != {(O + 1){1'b0}};

`ifdef SYNTH_ASIC
			if (BEATS == 1) begin : one_beat
				assign r_lines[g*LINE_BITS +: LINE_BITS] = m_rdata;
			end else begin : beats
				localparam integer RBW = LINE_BITS - DATA_W;
				localparam integer RB_SLW = 8;
				localparam integer RB_NSL = (RBW + RB_SLW - 1) / RB_SLW;
				localparam integer RB_GSZ = 2;
				localparam integer RB_NGRP = (RB_NSL + RB_GSZ - 1) / RB_GSZ;
				localparam integer RB_TSZ = 4;
				localparam integer RB_NTOP = (RB_NGRP + RB_TSZ - 1) / RB_TSZ;
				reg [RBW-1:0] r_buf;
				(* keep = "true", dont_touch = "true" *) reg [RB_NTOP-1:0] rd_pend_t;
				(* keep = "true", dont_touch = "true" *) reg [RB_NGRP-1:0] rd_pend_g;
				(* keep = "true", dont_touch = "true" *) reg [RB_NSL-1:0]  rd_pend_sl;
				wire [RB_NTOP-1:0] rd_p_nxt_t, me_r_t;
				wire [RB_NGRP-1:0] me_r_g;
				assign r_lines[g*LINE_BITS +: LINE_BITS] = {m_rdata, r_buf};
				genvar grb, grg, grs;
				for (grb = 0; grb < RB_NTOP; grb = grb + 1) begin : g_rb_top
					assign rd_p_nxt_t[grb] = (rd_take && q_id == GID) ? 1'b1 :
						((r_done && r_id == GID && rq_count == {{(O){1'b0}}, 1'b1}) ? 1'b0 : rq_any[g]);
					assign me_r_t[grb] = rd_pend_t[grb] && m_rvalid && (r_id == GID);
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n) rd_pend_t[grb] <= 1'b0;
						else        rd_pend_t[grb] <= rd_p_nxt_t[grb];
					end
				end
				for (grg = 0; grg < RB_NGRP; grg = grg + 1) begin : g_rb_grp
					localparam integer TIDX = grg / RB_TSZ;
					wire rd_p_nxt_g = rd_pend_t[TIDX];
					assign me_r_g[grg] = rd_pend_g[grg] && me_r_t[TIDX];
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n) rd_pend_g[grg] <= 1'b0;
						else        rd_pend_g[grg] <= rd_p_nxt_g;
					end
				end
				for (grs = 0; grs < RB_NSL; grs = grs + 1) begin : g_rb_sl
					localparam integer GIDX = grs / RB_GSZ;
					localparam integer TIDX = GIDX / RB_TSZ;
					localparam integer LO = grs * RB_SLW;
					localparam integer HI = ((grs + 1) * RB_SLW > RBW) ? (RBW - 1) : ((grs + 1) * RB_SLW - 1);
					localparam integer SW = HI - LO + 1;
					wire rd_p_nxt_s = rd_pend_t[TIDX];
					wire me_r_sl = me_r_g[GIDX] && rd_pend_sl[grs];
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n) begin
							rd_pend_sl[grs] <= 1'b0;
							r_buf[LO +: SW] <= {SW{1'b0}};
						end else begin
							rd_pend_sl[grs] <= rd_p_nxt_s;
							if (me_r_sl)
								r_buf[LO +: SW] <= r_lines[g*LINE_BITS + DATA_W + LO +: SW];
						end
					end
				end
			end
`else
			if (BEATS == 1) begin : one_beat
				assign r_lines[g*LINE_BITS +: LINE_BITS] = m_rdata;
			end else begin : beats
				reg [LINE_BITS-DATA_W-1:0] r_buf;

				assign r_lines[g*LINE_BITS +: LINE_BITS] = {m_rdata, r_buf};

				always @(posedge clk or negedge rst_n) begin
					if (!rst_n)
						r_buf <= {(LINE_BITS - DATA_W){1'b0}};
					else if (me_r)
						r_buf <= r_lines[g*LINE_BITS+DATA_W +: LINE_BITS-DATA_W];
				end
			end
`endif

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_err <= 1'b0;
				else if (me_r)
					r_err <= m_rlast ? 1'b0 : r_err | m_rresp[1];
			end

			assign r_errs[g] = r_err;

			/* A response with nothing outstanding is a broken slave; the
			 * FIFOs do not underflow on it (sim/models/axi_mem.v checks the
			 * slave). */
			wire unused_q = &{1'b0, wq_out_valid, rq_out_valid};
		end
	endgenerate

	wire [7:0] w_beat_n;
	wire unused_wb_co;
	am_add #(.W(8)) u_w_beat (
		.a(w_beat), .b(8'd1), .ci(1'b0), .s(w_beat_n), .co(unused_wb_co)
	);

`ifdef SYNTH_ASIC
	wire wr_take_wb = !rst_act_be && req_valid && req_write && !halt && aw_skid_in_ready && !w_busy_ctl && wq_rdy[q_id] && !w_other;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			w_busy      <= 1'b0;
			w_beat      <= 8'd0;
		end else begin
			if (wr_take_wb2) begin
				w_busy      <= 1'b1;
				w_beat      <= 8'd0;
			end else if (w_busy_beat && m_wready) begin
				w_beat <= w_beat_n;
				if (m_wlast)
					w_busy <= 1'b0;
			end
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			w_busy_ctl  <= 1'b0;
			w_busy_beat <= 1'b0;
		end else begin
			if (wr_take_wb) begin
				w_busy_ctl  <= 1'b1;
				w_busy_beat <= 1'b1;
			end else if (w_busy_beat && m_wready && (w_beat == AXLEN)) begin
				w_busy_ctl  <= 1'b0;
				w_busy_beat <= 1'b0;
			end
		end
	end

	localparam integer WB_SLW  = 6;
	localparam integer WB_NSL  = (LINE_BITS + WB_SLW - 1) / WB_SLW;
	localparam integer WBE_NSL = (LINE_BYTES + WB_SLW - 1) / WB_SLW;
	localparam integer WB_GSZ  = 1;
	localparam integer WB_NGRP = (WB_NSL + WB_GSZ - 1) / WB_GSZ;
	localparam integer WB_TSZ  = 2;
	localparam integer WB_NTOP = (WB_NGRP + WB_TSZ - 1) / WB_TSZ;
	localparam integer WB_MSZ  = 2;
	localparam integer WB_NMID = (WB_NTOP + WB_MSZ - 1) / WB_MSZ;

	(* keep = "true", dont_touch = "true" *) reg [WB_NMID-1:0]  w_busy_m, rst_act_wm;
	(* keep = "true", dont_touch = "true" *) reg [WB_NTOP-1:0]  w_busy_t;
	(* keep = "true", dont_touch = "true" *) reg [WB_NGRP-1:0]  w_busy_g;
	(* keep = "true", dont_touch = "true" *) reg [WBE_NSL-1:0]  w_busy_besl;
	(* keep = "true", dont_touch = "true" *) reg                w_busy_be, rst_act_be;

	wire [LINE_BITS-1:0]  w_buf_nxt_shift = w_buf >> DATA_W;
	wire [LINE_BYTES-1:0] w_be_nxt_shift  = w_be >> (DATA_W / 8);
	wire [WB_NMID-1:0]  wr_take_m, w_adv_m, w_clr_m;
	wire [WB_NTOP-1:0]  wr_take_t, w_adv_t, w_clr_t;
	wire [WB_NGRP-1:0]  wr_take_g, w_adv_g, w_clr_g;
	wire wr_take_be = !rst_act_be && req_valid && req_write && !halt && aw_skid_in_ready && !w_busy_be && wq_rdy[q_id] && !w_other;
	wire w_adv_be   = w_busy_be && m_wready;
	wire w_clr_be   = w_adv_be && m_wlast;

	genvar gwm, gwt, gwg, gws, gbe, grt, grp, grq;
	generate
		for (gwm = 0; gwm < WB_NMID; gwm = gwm + 1) begin : g_wb_mid
			assign wr_take_m[gwm] = !rst_act_wm[gwm] && req_valid && req_write && !halt && aw_skid_in_ready && !w_busy_m[gwm] && wq_rdy[q_id] && !w_other;
			assign w_adv_m[gwm]   = w_busy_m[gwm] && m_wready;
			assign w_clr_m[gwm]   = w_adv_m[gwm]  && m_wlast;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					rst_act_wm[gwm] <= 1'b1;
					w_busy_m[gwm]   <= 1'b0;
				end else begin
					rst_act_wm[gwm] <= 1'b0;
					if (wr_take_m[gwm])
						w_busy_m[gwm] <= 1'b1;
					else if (w_clr_m[gwm])
						w_busy_m[gwm] <= 1'b0;
				end
			end
		end
		for (gwt = 0; gwt < WB_NTOP; gwt = gwt + 1) begin : g_wb_top
			localparam integer MIDX = gwt / WB_MSZ;
			assign wr_take_t[gwt] = wr_take_m[MIDX] && !w_busy_t[gwt];
			assign w_adv_t[gwt]   = w_busy_t[gwt]   && w_adv_m[MIDX];
			assign w_clr_t[gwt]   = w_busy_t[gwt]   && w_clr_m[MIDX];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					w_busy_t[gwt] <= 1'b0;
				else if (wr_take_m[MIDX])
					w_busy_t[gwt] <= 1'b1;
				else if (w_clr_t[gwt])
					w_busy_t[gwt] <= 1'b0;
			end
		end
		for (gwg = 0; gwg < WB_NGRP; gwg = gwg + 1) begin : g_wb_grp
			localparam integer TIDX = gwg / WB_TSZ;
			assign wr_take_g[gwg]  = wr_take_t[TIDX] && !w_busy_g[gwg];
			assign w_adv_g[gwg]    = w_busy_g[gwg]   && w_adv_t[TIDX];
			assign w_clr_g[gwg]    = w_busy_g[gwg]   && w_clr_t[TIDX];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					w_busy_g[gwg]  <= 1'b0;
				end else if (wr_take_t[TIDX]) begin
					w_busy_g[gwg]  <= 1'b1;
				end else if (w_clr_g[gwg]) begin
					w_busy_g[gwg]  <= 1'b0;
				end
			end
		end
		for (gws = 0; gws < WB_NSL; gws = gws + 1) begin : g_wb_sl
			localparam integer GIDX = gws / WB_GSZ;
			localparam integer LO = gws * WB_SLW;
			localparam integer HI = ((gws + 1) * WB_SLW > LINE_BITS) ? (LINE_BITS - 1) : ((gws + 1) * WB_SLW - 1);
			localparam integer SW = HI - LO + 1;
			wire sel_tk = wr_take_g[GIDX];
			wire en_sl  = wr_take_g[GIDX] || w_adv_g[GIDX];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					w_buf[LO +: SW] <= {SW{1'b0}};
				else if (en_sl)
					w_buf[LO +: SW] <= sel_tk ? req_wdata[LO +: SW] : w_buf_nxt_shift[LO +: SW];
			end
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				rst_act_be <= 1'b1;
				w_busy_be  <= 1'b0;
			end else begin
				rst_act_be <= 1'b0;
				if (wr_take_be)
					w_busy_be <= 1'b1;
				else if (w_clr_be)
					w_busy_be <= 1'b0;
			end
		end
		for (gbe = 0; gbe < WBE_NSL; gbe = gbe + 1) begin : g_wbe_sl
			localparam integer LO = gbe * WB_SLW;
			localparam integer HI = ((gbe + 1) * WB_SLW > LINE_BYTES) ? (LINE_BYTES - 1) : ((gbe + 1) * WB_SLW - 1);
			localparam integer SW = HI - LO + 1;
			wire sel_tk = wr_take_be && !w_busy_besl[gbe];
			wire sel_ad = w_busy_besl[gbe] && w_adv_be;
			wire en_sl  = sel_tk || sel_ad;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					w_busy_besl[gbe] <= 1'b0;
					w_be[LO +: SW] <= {SW{1'b0}};
				end else begin
					if (wr_take_be)
						w_busy_besl[gbe] <= 1'b1;
					else if (w_busy_besl[gbe] && w_clr_be)
						w_busy_besl[gbe] <= 1'b0;
					if (en_sl)
						w_be[LO +: SW] <= sel_tk ? req_be[LO +: SW] : w_be_nxt_shift[LO +: SW];
				end
			end
		end
	endgenerate

	localparam integer RD_SLW  = 8;
	localparam integer RD_NSL  = (LINE_BITS + RD_SLW - 1) / RD_SLW;
	localparam integer RD_GSZ  = 2;
	localparam integer RD_NGRP = (RD_NSL + RD_GSZ - 1) / RD_GSZ;
	localparam integer RD_TSZ  = 2;
	localparam integer RD_NTOP = (RD_NGRP + RD_TSZ - 1) / RD_TSZ;
	(* keep = "true", dont_touch = "true" *) reg [RD_NTOP-1:0] rd_pend_rsp_t;
	(* keep = "true", dont_touch = "true" *) reg [RD_NGRP-1:0] rd_pend_rsp_g;
	(* keep = "true", dont_touch = "true" *) reg [RD_NSL-1:0]  rd_pend_rsp_sl;
	wire [RD_NTOP-1:0] r_done_t, rsp_rd_p_nxt_t;
	wire [RD_NGRP-1:0] r_done_g;

	generate
		for (grt = 0; grt < RD_NTOP; grt = grt + 1) begin : g_rd_top
			assign r_done_t[grt] = rd_pend_rsp_t[grt] && m_rvalid && m_rlast;
			assign rsp_rd_p_nxt_t[grt] = rd_take_rd ? 1'b1 : (|rq_any);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) rd_pend_rsp_t[grt] <= 1'b0;
				else        rd_pend_rsp_t[grt] <= rsp_rd_p_nxt_t[grt];
			end
		end
		for (grq = 0; grq < RD_NGRP; grq = grq + 1) begin : g_rd_grp
			localparam integer TIDX = grq / RD_TSZ;
			assign r_done_g[grq] = rd_pend_rsp_g[grq] && r_done_t[TIDX];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) rd_pend_rsp_g[grq] <= 1'b0;
				else        rd_pend_rsp_g[grq] <= rd_pend_rsp_t[TIDX];
			end
		end
		for (grp = 0; grp < RD_NSL; grp = grp + 1) begin : g_rd_sl
			localparam integer GIDX = grp / RD_GSZ;
			localparam integer TIDX = GIDX / RD_TSZ;
			localparam integer LO = grp * RD_SLW;
			localparam integer HI = ((grp + 1) * RD_SLW > LINE_BITS) ? (LINE_BITS - 1) : ((grp + 1) * RD_SLW - 1);
			localparam integer SW = HI - LO + 1;
			wire r_done_sl = r_done_g[GIDX] && rd_pend_rsp_sl[grp];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					rd_pend_rsp_sl[grp] <= 1'b0;
					rsp_rdata[LO +: SW] <= {SW{1'b0}};
				end else begin
					rd_pend_rsp_sl[grp] <= rd_pend_rsp_t[TIDX];
					if (r_done_sl)
						rsp_rdata[LO +: SW] <= r_lines[r_id*LINE_BITS + LO +: SW];
				end
			end
		end
	endgenerate

	/* One response per cycle: a finished read first, else a BRESP (split user slices for FO <= 16). */
	localparam integer RU_SLW = 6;
	localparam integer RU_NSL = (UW + RU_SLW - 1) / RU_SLW;
	(* keep = "true", dont_touch = "true" *) reg [RU_NSL-1:0] rd_pend_u;
	(* keep = "true", dont_touch = "true" *) reg rd_pend_ctl;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rd_pend_u   <= {RU_NSL{1'b0}};
			rd_pend_ctl <= 1'b0;
		end else begin
			rd_pend_u   <= {RU_NSL{rd_pend_rsp_t[0]}};
			rd_pend_ctl <= rd_pend_rsp_t[0];
		end
	end
	genvar gru;
	generate
		for (gru = 0; gru < RU_NSL; gru = gru + 1) begin : g_rsp_u
			localparam integer LO = gru * RU_SLW;
			localparam integer HI = ((gru + 1) * RU_SLW > UW) ? (UW - 1) : ((gru + 1) * RU_SLW - 1);
			localparam integer SW = HI - LO + 1;
			wire r_d_u  = rd_pend_u[gru] && m_rvalid && m_rlast;
			wire b_f_u  = m_bvalid && !r_d_u;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					rsp_user[LO +: SW] <= {SW{1'b0}};
				else if (r_d_u)
					rsp_user[LO +: SW] <= rq_user[r_id*UW + LO +: SW];
				else if (b_f_u)
					rsp_user[LO +: SW] <= wq_user[b_id*UW + LO +: SW];
			end
		end
	endgenerate
	wire r_done_ctl = rd_pend_ctl && m_rvalid && m_rlast;
	wire b_fire_ctl = m_bvalid && !r_done_ctl;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rsp_valid <= 1'b0;
			rsp_write <= 1'b0;
			rsp_error <= 1'b0;
		end else if (r_done_ctl) begin
			rsp_valid <= 1'b1;
			rsp_write <= 1'b0;
			rsp_error <= r_errs[r_id] | m_rresp[1];
		end else if (b_fire_ctl) begin
			rsp_valid <= 1'b1;
			rsp_write <= 1'b1;
			rsp_error <= m_bresp[1];
		end else begin
			rsp_valid <= 1'b0;
		end
	end
`else
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			w_busy <= 1'b0;
			w_beat <= 8'd0;
			w_buf <= {LINE_BITS{1'b0}};
			w_be <= {LINE_BYTES{1'b0}};
		end else begin
			if (wr_take) begin
				w_busy <= 1'b1;
				w_beat <= 8'd0;
				w_buf <= req_wdata;
				w_be <= req_be;
			end else if (w_busy && m_wready) begin
				w_beat <= w_beat_n;
				w_buf <= w_buf >> DATA_W;
				w_be <= w_be >> (DATA_W / 8);
				if (m_wlast)
					w_busy <= 1'b0;
			end
		end
	end

	/* One response per cycle: a finished read first, else a BRESP. */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rsp_valid <= 1'b0;
			rsp_write <= 1'b0;
			rsp_user <= {UW{1'b0}};
			rsp_rdata <= {LINE_BITS{1'b0}};
			rsp_error <= 1'b0;
		end else if (r_done) begin
			rsp_valid <= 1'b1;
			rsp_write <= 1'b0;
			rsp_user <= rq_user[r_id*UW +: UW];
			rsp_rdata <= r_lines[r_id*LINE_BITS +: LINE_BITS];
			rsp_error <= r_errs[r_id] | m_rresp[1];
		end else if (b_fire) begin
			rsp_valid <= 1'b1;
			rsp_write <= 1'b1;
			rsp_user <= wq_user[b_id*UW +: UW];
			rsp_error <= m_bresp[1];
		end else begin
			rsp_valid <= 1'b0;
		end
	end
`endif

	wire unused_ok = &{1'b0, m_bresp[0], m_rresp[0]};
endmodule

`default_nettype wire
