/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_rt_to_amb: Spine-side NoC flit trunk to AMB bridge (counterpart to
 * am_amb_to_rt).
 *
 * Unpacks 1-flit (read) or 2-flit (write) NoC packets arriving from a trunk
 * of atg_su_fabric_n* into an AMB client port for am_mmu_bridge / atg_mc.
 * Up to 64 outstanding transactions are tracked by a 6-bit allocated tag
 * (stored route[RW-1:0] and original 8-bit tag in distributed RAM), allowing
 * arbitrary out-of-order returns and lossless response delivery via a
 * 64-entry response FIFO + output am_skid.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_rt_to_amb #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter RW = 5,
	parameter FW = LINE_BYTES * 8,
	parameter RFW = LINE_BYTES * 8 + 10 + RW
) (
	input wire clk,
	input wire rst_n,
	input wire flush,

	/* Trunk NoC flit port (from atg_su_fabric_n*) */
	input wire t_req_valid,
	output wire t_req_ready,
	input wire [FW-1:0] t_req_data,
	input wire t_req_last,
	output wire t_rsp_valid,
	input wire t_rsp_ready,
	output wire [RFW-1:0] t_rsp_data,

	/* Downstream AMB port (to am_mmu_bridge / atg_mc) */
	output wire m_req_valid,
	input wire m_req_ready,
	output wire m_req_write,
	output wire m_req_exec,
	output wire [ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output wire [LINE_BYTES-1:0] m_req_be,
	output wire [LINE_BYTES*8-1:0] m_req_wdata,
	output wire [7:0] m_req_tag,
	output wire m_req_chk,
	output wire m_req_tbl,
	output wire [5:0] m_req_slot,
	output wire [3:0] m_req_session,
	input wire m_rsp_valid,
	input wire m_rsp_write,
	input wire [7:0] m_rsp_tag,
	input wire [LINE_BYTES*8-1:0] m_rsp_rdata,
	input wire m_rsp_error
);
	localparam LAW = ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam EXTHW = 30 + RW + LAW + LINE_BYTES + 7;
	localparam M_REQ_W = 1 + 1 + LAW + LINE_BYTES + LINE_BITS + 8 + 1 + 1 + 6 + 4;

	wire rst_int_n = rst_n && !flush;

	/* Input skid buffer */
	wire sk_v, sk_r, sk_last;
	wire [FW-1:0] sk_data;

	am_skid #(.WIDTH(FW + 1), .RST_DATA(0)) u_in_skid (
		.clk(clk), .rst_n(rst_int_n),
		.in_valid(t_req_valid), .in_ready(t_req_ready),
		.in_data({t_req_last, t_req_data}),
		.out_valid(sk_v), .out_ready(sk_r),
		.out_data({sk_last, sk_data})
	);

	/* 64-entry slot ID allocator (seed 0..63, then recycle via FIFO) */
	reg [6:0] seed_ptr;
	wire [6:0] seed_next;
	wire unused_seed_co;
	am_add #(.W(7)) u_seed_add (
		.a(seed_ptr), .b(7'd0), .ci(1'b1), .s(seed_next), .co(unused_seed_co)
	);
	wire seed_done = seed_ptr[6];
`ifdef SYNTH_ASIC
	(* keep = "true", dont_touch = "true" *) reg seed_done_q0, seed_done_q1;
	wire seed_done_a = seed_done_q0;
	wire seed_done_b = seed_done_q1;
`else
	wire seed_done_a = seed_done;
	wire seed_done_b = seed_done;
`endif

	wire ff_out_v;
	wire [5:0] ff_out_sid;
	wire unused_ff_in_rdy;
	wire [6:0] unused_ff_cnt;
	wire alloc_fire;

	am_fifo #(.W(6), .DEPTH_LOG2(6)) u_free_fifo (
		.clk(clk), .rst_n(rst_int_n),
		.in_valid(m_rsp_valid), .in_ready(unused_ff_in_rdy), .in_data(m_rsp_tag[5:0]),
		.out_valid(ff_out_v), .out_ready(alloc_fire && seed_done_b), .out_data(ff_out_sid),
		.count(unused_ff_cnt)
	);

	wire alloc_avail = !seed_done_a || ff_out_v;
	wire [5:0] alloc_sid = !seed_done_a ? seed_ptr[5:0] : ff_out_sid;

	/* Header / data assembly */
	reg hdr_seen;
	reg [EXTHW-1:0] hdr_r;
	reg [5:0] sid_r;

	wire m_sk_in_v, m_sk_in_r;
	wire [5:0] sid_sel = hdr_seen ? sid_r : alloc_sid;

	/* Unpack header fields per am_amb_to_rt */
	localparam OFF_TAG     = 4;
	localparam OFF_ROUTE   = 20;
	localparam OFF_LINE    = 20 + RW;
	localparam OFF_BE      = 20 + RW + LAW;
	localparam OFF_TBL     = 20 + RW + LAW + LINE_BYTES;
	localparam OFF_SLOT    = OFF_TBL + 1;
	localparam OFF_SESS    = OFF_TBL + 11;
	localparam OFF_EXEC    = OFF_TBL + 15;

	wire [7:0]    h_tag   = sk_data[OFF_TAG +: 8];
	wire [RW-1:0] h_route = sk_data[OFF_ROUTE +: RW];

`ifdef SYNTH_ASIC
	localparam integer HS_SLW  = 4;
	localparam integer HS_NSL  = (EXTHW + HS_SLW - 1) / HS_SLW;
	localparam integer WD_SLW  = 16;
	localparam integer WD_NSL  = (LINE_BITS + WD_SLW - 1) / WD_SLW;
	localparam integer HK_CNT  = 10;

	(* keep = "true", dont_touch = "true" *) reg [HK_CNT-1:0] hdr_seen_k, seed_done_k;
	(* keep = "true", dont_touch = "true" *) reg [HS_NSL-1:0] hdr_seen_hsl;
	(* keep = "true", dont_touch = "true" *) reg [WD_NSL-1:0] hdr_seen_wsl;
	(* keep = "true", dont_touch = "true" *) reg              hdr_seen_ctl;
	(* keep = "true", dont_touch = "true" *) reg              seed_done_mtag, seed_done_mrt;

	wire do_hdr_clr = sk_v && m_sk_in_r;
	wire [HK_CNT-1:0] k_hdr_set, k_hdr_clr;
	wire [EXTHW-1:0]     hdr_sel;
	wire [LINE_BITS-1:0] wdata_sel;
	genvar gh, gw, gk;
	generate
		for (gk = 0; gk < HK_CNT; gk = gk + 1) begin : g_hk
			wire alloc_avail_k = !seed_done_k[gk] || ff_out_v;
			wire do_hdr_set_k  = sk_v && alloc_avail_k && !sk_last;
			assign k_hdr_set[gk] = do_hdr_set_k && !hdr_seen_k[gk];
			assign k_hdr_clr[gk] = do_hdr_clr   &&  hdr_seen_k[gk];
			always @(posedge clk or negedge rst_int_n) begin
				if (!rst_int_n) begin
					hdr_seen_k[gk]  <= 1'b0;
					seed_done_k[gk] <= 1'b0;
				end else begin
					if (alloc_fire && !seed_done && seed_next[6])
						seed_done_k[gk] <= 1'b1;
					if (k_hdr_set[gk])
						hdr_seen_k[gk] <= 1'b1;
					else if (k_hdr_clr[gk])
						hdr_seen_k[gk] <= 1'b0;
				end
			end
		end
		for (gh = 0; gh < HS_NSL; gh = gh + 1) begin : g_h_sl
			localparam integer KIDX = (gh * 6) / HS_NSL;
			localparam integer LO = gh * HS_SLW;
			localparam integer HI = ((gh + 1) * HS_SLW > EXTHW) ? (EXTHW - 1) : ((gh + 1) * HS_SLW - 1);
			localparam integer SW = HI - LO + 1;
			always @(posedge clk or negedge rst_int_n) begin
				if (!rst_int_n) begin
					hdr_seen_hsl[gh] <= 1'b0;
					hdr_r[LO +: SW]  <= {SW{1'b0}};
				end else begin
					if (k_hdr_set[KIDX])      hdr_seen_hsl[gh] <= 1'b1;
					else if (k_hdr_clr[KIDX]) hdr_seen_hsl[gh] <= 1'b0;
					if (!hdr_seen_hsl[gh])
						hdr_r[LO +: SW] <= sk_data[LO +: SW];
				end
			end
			assign hdr_sel[LO +: SW] = hdr_seen_hsl[gh] ? hdr_r[LO +: SW] : sk_data[LO +: SW];
		end
		for (gw = 0; gw < WD_NSL; gw = gw + 1) begin : g_w_sl
			localparam integer KIDX = 6 + ((gw * 4) / WD_NSL);
			localparam integer LO = gw * WD_SLW;
			localparam integer HI = ((gw + 1) * WD_SLW > LINE_BITS) ? (LINE_BITS - 1) : ((gw + 1) * WD_SLW - 1);
			localparam integer SW = HI - LO + 1;
			always @(posedge clk or negedge rst_int_n) begin
				if (!rst_int_n)
					hdr_seen_wsl[gw] <= 1'b0;
				else if (k_hdr_set[KIDX])
					hdr_seen_wsl[gw] <= 1'b1;
				else if (k_hdr_clr[KIDX])
					hdr_seen_wsl[gw] <= 1'b0;
			end
			assign wdata_sel[LO +: SW] = hdr_seen_wsl[gw] ? sk_data[LO +: SW] : {SW{1'b0}};
		end
	endgenerate

	always @(posedge clk or negedge rst_int_n) begin
		if (!rst_int_n)
			hdr_seen_ctl <= 1'b0;
		else if (sk_v && sk_r) begin
			if (!hdr_seen_ctl && !sk_last)
				hdr_seen_ctl <= 1'b1;
			else if (hdr_seen_ctl)
				hdr_seen_ctl <= 1'b0;
		end
	end

	wire alloc_avail_mtag = !seed_done_mtag || ff_out_v;
	wire alloc_avail_mrt  = !seed_done_mrt  || ff_out_v;
	wire alloc_fire_mtag  = sk_v && !hdr_seen_ctl && alloc_avail_mtag && (sk_last ? m_sk_in_r : 1'b1);
	wire alloc_fire_mrt   = sk_v && !hdr_seen_ctl && alloc_avail_mrt  && (sk_last ? m_sk_in_r : 1'b1);
	assign alloc_fire = sk_v && !hdr_seen_ctl && alloc_avail && (sk_last ? m_sk_in_r : 1'b1);
	assign sk_r = hdr_seen_ctl ? m_sk_in_r : (alloc_avail && (sk_last ? m_sk_in_r : 1'b1));
	assign m_sk_in_v = sk_v && (hdr_seen_ctl || (sk_last && alloc_avail));
`else
	wire [EXTHW-1:0] hdr_sel = hdr_seen ? hdr_r : sk_data[EXTHW-1:0];
	assign alloc_fire = sk_v && !hdr_seen && alloc_avail && (sk_last ? m_sk_in_r : 1'b1);
	assign sk_r = hdr_seen ? m_sk_in_r : (alloc_avail && (sk_last ? m_sk_in_r : 1'b1));
	assign m_sk_in_v = sk_v && (hdr_seen || (sk_last && alloc_avail));
	wire [LINE_BITS-1:0] wdata_sel = hdr_seen ? sk_data : {LINE_BITS{1'b0}};
`endif

	wire        h_write   = hdr_sel[1];
	wire        h_chk     = hdr_sel[3];
	wire [LAW-1:0] h_line = hdr_sel[OFF_LINE +: LAW];
	wire [LINE_BYTES-1:0] h_be = hdr_sel[OFF_BE +: LINE_BYTES];
	wire        h_tbl     = hdr_sel[OFF_TBL];
	wire [5:0]  h_slot    = hdr_sel[OFF_SLOT +: 6];
	wire [3:0]  h_sess    = hdr_sel[OFF_SESS +: 4];
	wire [1:0]  h_exec_t  = hdr_sel[OFF_EXEC +: 2];
	wire        h_exec    = (h_exec_t == 2'b10);

	wire [M_REQ_W-1:0] m_sk_in_data = {
		h_write, h_exec, h_line, h_be, wdata_sel,
		{2'b00, sid_sel}, h_chk, h_tbl, h_slot, h_sess
	};

	am_skid #(.WIDTH(M_REQ_W), .RST_DATA(0)) u_out_skid (
		.clk(clk), .rst_n(rst_int_n),
		.in_valid(m_sk_in_v), .in_ready(m_sk_in_r),
		.in_data(m_sk_in_data),
		.out_valid(m_req_valid), .out_ready(m_req_ready),
		.out_data({
			m_req_write, m_req_exec, m_req_line, m_req_be, m_req_wdata,
			m_req_tag, m_req_chk, m_req_tbl, m_req_slot, m_req_session
		})
	);

	/* Metadata RAM: {route[RW-1:0], orig_tag[7:0]} */
`ifdef SYNTH_ASIC
	(* ram_style = "distributed" *) reg [7:0]    mem_meta_tag [0:63];
	(* ram_style = "distributed" *) reg [RW-1:0] mem_meta_rt  [0:63];
	always @(posedge clk) begin
		if (alloc_fire_mtag)
			mem_meta_tag[alloc_sid] <= h_tag;
		if (alloc_fire_mrt)
			mem_meta_rt[alloc_sid]  <= h_route;
	end
`else
	(* ram_style = "distributed" *) reg [RW+8-1:0] mem_meta [0:63];

	always @(posedge clk) begin
		if (alloc_fire)
			mem_meta[alloc_sid] <= {h_route, h_tag};
	end
`endif

	always @(posedge clk or negedge rst_int_n) begin
		if (!rst_int_n) begin
			seed_ptr <= 7'd0;
			seed_done_q0 <= 1'b0;
			seed_done_q1 <= 1'b0;
`ifdef SYNTH_ASIC
			seed_done_mtag <= 1'b0;
			seed_done_mrt  <= 1'b0;
`endif
			hdr_seen <= 1'b0;
`ifndef SYNTH_ASIC
			hdr_r <= {EXTHW{1'b0}};
`endif
			sid_r <= 6'd0;
		end else begin
			if (alloc_fire && !seed_done) begin
				seed_ptr <= seed_next;
				if (seed_next[6]) begin
					seed_done_q0 <= 1'b1;
					seed_done_q1 <= 1'b1;
`ifdef SYNTH_ASIC
					seed_done_mtag <= 1'b1;
					seed_done_mrt  <= 1'b1;
`endif
				end
			end
			if (sk_v && sk_r) begin
				if (!hdr_seen && !sk_last) begin
					hdr_seen <= 1'b1;
`ifndef SYNTH_ASIC
					hdr_r <= sk_data[EXTHW-1:0];
`endif
					sid_r <= alloc_sid;
				end else if (hdr_seen) begin
					hdr_seen <= 1'b0;
				end
			end
		end
	end

	/* Lossless 64-entry response FIFO + output skid */
`ifdef SYNTH_ASIC
	wire [RW-1:0] rsp_route    = mem_meta_rt[m_rsp_tag[5:0]];
	wire [7:0]    rsp_orig_tag = mem_meta_tag[m_rsp_tag[5:0]];
`else
	wire [RW+8-1:0] rsp_meta = mem_meta[m_rsp_tag[5:0]];
	wire [RW-1:0]   rsp_route = rsp_meta[8 +: RW];
	wire [7:0]      rsp_orig_tag = rsp_meta[7:0];
`endif
	wire [RFW-1:0]  rsp_flit_in = {m_rsp_rdata, rsp_route, rsp_orig_tag, m_rsp_error, m_rsp_write};

	wire rf_out_v, rf_out_r;
	wire [RFW-1:0] rf_out_d;
	wire unused_rf_in_rdy;
	wire [6:0] unused_rf_cnt;

	am_fifo #(.W(RFW), .DEPTH_LOG2(6)) u_rsp_fifo (
		.clk(clk), .rst_n(rst_int_n),
		.in_valid(m_rsp_valid), .in_ready(unused_rf_in_rdy), .in_data(rsp_flit_in),
		.out_valid(rf_out_v), .out_ready(rf_out_r), .out_data(rf_out_d),
		.count(unused_rf_cnt)
	);

	am_skid #(.WIDTH(RFW), .RST_DATA(0)) u_rsp_skid (
		.clk(clk), .rst_n(rst_int_n),
		.in_valid(rf_out_v), .in_ready(rf_out_r),
		.in_data(rf_out_d),
		.out_valid(t_rsp_valid), .out_ready(t_rsp_ready),
		.out_data(t_rsp_data)
	);

	wire unused_ok = &{1'b0, sk_data, m_rsp_tag[7:6], unused_seed_co, unused_ff_in_rdy,
		unused_ff_cnt, unused_rf_in_rdy, unused_rf_cnt};
endmodule

`default_nettype wire
