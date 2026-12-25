/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_mmu_bridge: Flop-to-flop virtual-to-physical AMB translation bridge.
 *
 * Sits on the request/response path between one GPU execution unit (UNIT_ADDR_W
 * virtual line space) and atg_mc / Fat-Tree NoC (MC_ADDR_W physical line space).
 * All upstream/downstream request and response ports are registered at the module
 * boundary (Rule 3: zero combinational feedthrough, <= 4 LUT levels per stage).
 *
 * Operation:
 *   1. Accepts an upstream AMB request when idle (u_req_ready = 1) and latches it.
 *   2. Submits {session, va, req_type} to one client port of atg_mmu (mmu_req_*).
 *      - On mmu_ack: checks W/X permissions against mmu_flags when CHECK_PERM=1.
 *        If permitted, forwards the translated physical line address (m_req_valid)
 *        to atg_mc; once m_req_ready accepts it, returns to idle for the next request.
 *        If permission fails, raises perm_fault_valid for 1 cycle, suppresses MC
 *        access completely, and returns a synthetic u_rsp_error=1 response.
 *      - On mmu_fault: suppresses MC access completely and returns u_rsp_error=1.
 *   3. Downstream MC responses take strict priority over synthetic error responses
 *      on u_rsp_* so responses are never dropped or stalled (AMB has no rsp_ready).
 *   4. Maintains an exact 8-bit in-flight transaction count (accepted u_req to
 *      delivered u_rsp) without multi-client simultaneous-fire drift.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_mmu_bridge #(
	parameter UNIT_ADDR_W = 32,
	parameter MC_ADDR_W = 40,
	parameter VA_BITS = 32,
	parameter PA_BITS = 40,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter CHECK_PERM = 1
) (
	input wire clk,
	input wire rst_n,

	/* Upstream AMB unit port (VA space) */
	input wire u_req_valid,
	output reg u_req_ready,
	input wire u_req_write,
	input wire u_req_exec,
	input wire [UNIT_ADDR_W-LINE_SHIFT-1:0] u_req_line,
	input wire [LINE_BYTES-1:0] u_req_be,
	input wire [LINE_BYTES*8-1:0] u_req_wdata,
	input wire [7:0] u_req_tag,
	input wire [3:0] u_req_session,
	input wire u_req_chk,
	input wire u_req_tbl,
	input wire [5:0] u_req_slot,
	output reg u_rsp_valid,
	output reg u_rsp_write,
	output reg [7:0] u_rsp_tag,
	output reg [LINE_BYTES*8-1:0] u_rsp_rdata,
	output reg u_rsp_error,

	/* To/from one client slice of atg_mmu */
	output reg mmu_req_valid,
	output wire [3:0] mmu_req_session,
	output wire [VA_BITS-1:0] mmu_req_va,
	output wire [1:0] mmu_req_type,
	input wire mmu_ack,
	input wire [PA_BITS-1:0] mmu_pa,
	input wire [5:0] mmu_flags,
	input wire mmu_fault,

	/* Downstream AMB port (PA space -> MC / NoC) */
	output reg m_req_valid,
	input wire m_req_ready,
	output wire m_req_write,
	output wire [MC_ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output wire [LINE_BYTES-1:0] m_req_be,
	output wire [LINE_BYTES*8-1:0] m_req_wdata,
	output wire [7:0] m_req_tag,
	output wire m_req_chk,
	output wire m_req_tbl,
	output wire [5:0] m_req_slot,
	output wire [3:0] m_req_session,
	output wire [1:0] m_req_exec_type,
	input wire m_rsp_valid,
	input wire m_rsp_write,
	input wire [7:0] m_rsp_tag,
	input wire [LINE_BYTES*8-1:0] m_rsp_rdata,
	input wire m_rsp_error,

	/* L1/L2 cached hit permission fault reporting & exact in-flight counter */
	output reg perm_fault_valid,
	output reg [3:0] perm_fault_session,
	output reg [VA_BITS-1:0] perm_fault_addr,
	output reg perm_fault_write,
	output wire [7:0] inflight_cnt
);
	localparam UNIT_LA_W = UNIT_ADDR_W - LINE_SHIFT;
	localparam MC_LA_W   = MC_ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;

	localparam [1:0] ST_IDLE    = 2'd0;
	localparam [1:0] ST_XLAT    = 2'd1;
	localparam [1:0] ST_MC_REQ  = 2'd2;
	localparam [1:0] ST_ERR_RSP = 2'd3;

	reg [1:0] st;

	/* Latched upstream request */
	reg q_write;
	reg q_exec;
	reg [VA_BITS-1:0] q_va;
	reg [LINE_BYTES-1:0] q_be;
	reg [LINE_BITS-1:0] q_wdata;
	reg [7:0] q_tag;
	reg [3:0] q_sess;
	reg q_chk;
	reg q_tbl;
	reg [5:0] q_slot;
	reg [MC_LA_W-1:0] q_pa_line;

	wire [63:0] u_line64 = {{(64-UNIT_LA_W){1'b0}}, u_req_line};
	wire [63:0] mmu_pa64 = {{(64-PA_BITS){1'b0}}, mmu_pa};
	wire [VA_BITS-1:0] next_va = {u_line64[VA_BITS-LINE_SHIFT-1:0], {LINE_SHIFT{1'b0}}};

	wire [1:0] q_exec_type = q_exec ? 2'd2 : (q_write ? 2'd1 : 2'd0);
	/* flags: [0]=V, [1]=R, [2]=W, [3]=X */
	wire perm_ok = (CHECK_PERM == 0) ||
		(((q_write || q_exec) || mmu_flags[1]) && (!q_write || mmu_flags[2]) && (!q_exec || mmu_flags[3]));

	assign mmu_req_session = q_sess;
	assign mmu_req_va      = q_va;
	assign mmu_req_type    = q_exec_type;

	assign m_req_write     = q_write;
	assign m_req_line      = q_pa_line;
	assign m_req_be        = q_be;
	assign m_req_wdata     = q_wdata;
	assign m_req_tag       = q_tag;
	assign m_req_chk       = q_chk;
	assign m_req_tbl       = q_tbl;
	assign m_req_slot      = q_slot;
	assign m_req_session   = q_sess;
	assign m_req_exec_type = q_exec_type;

	/* Exact single-port in-flight counter (accepted u_req to delivered u_rsp) */
	reg [7:0] r_inflight;
	wire u_take = u_req_valid && u_req_ready;
	wire send_err = (st == ST_ERR_RSP) && !m_rsp_valid;
	wire u_rsp_next_v = m_rsp_valid || send_err;
	wire cnt_en  = u_take ^ u_rsp_valid;
	wire cnt_sub = u_rsp_valid;
	wire [7:0] next_inflight;
	wire unused_cnt_co;

`ifdef SYNTH_ASIC
	wire [7:0] inf_p1, inf_m1;
	wire unused_cp_co, unused_cm_bo;
	am_add #(.W(8)) u_cnt_p1 (.a(r_inflight), .b(8'd1), .ci(1'b0), .s(inf_p1), .co(unused_cp_co));
	am_sub #(.W(8)) u_cnt_m1 (.a(r_inflight), .b(8'd1), .bi(1'b0), .d(inf_m1), .bo(unused_cm_bo));
	assign next_inflight = cnt_sub ? inf_m1 : inf_p1;
	assign unused_cnt_co = unused_cp_co ^ unused_cm_bo;

	localparam integer QWD_SLW = 8;
	localparam integer QWD_NSL = (LINE_BITS + QWD_SLW - 1) / QWD_SLW;
	localparam integer QBE_NSL = (LINE_BYTES + QWD_SLW - 1) / QWD_SLW;
	localparam integer RD_NSL  = (LINE_BITS + QWD_SLW - 1) / QWD_SLW;
	localparam integer Q_ALL   = QWD_NSL + QBE_NSL;
	localparam integer Q_GSZ   = 4;
	localparam integer Q_NGRP  = (Q_ALL + Q_GSZ - 1) / Q_GSZ;
	localparam integer Q_TSZ   = 3;
	localparam integer Q_NTOP  = (Q_NGRP + Q_TSZ - 1) / Q_TSZ;

	(* keep = "true", dont_touch = "true" *) reg [Q_NTOP-1:0]  u_rdy_t, st_xlat_t, st_mcreq_t, st_err_t;
	(* keep = "true", dont_touch = "true" *) reg [Q_NGRP-1:0]  u_rdy_g, st_xlat_g, st_mcreq_g, st_err_g;
	(* keep = "true", dont_touch = "true" *) reg [QWD_NSL-1:0] u_rdy_wd;
	(* keep = "true", dont_touch = "true" *) reg [QBE_NSL-1:0] u_rdy_be;
	(* keep = "true", dont_touch = "true" *) reg [RD_NSL-1:0]  st_err_sl;
	(* keep = "true", dont_touch = "true" *) reg [RD_NSL-1:0]  u_rsp_zero_sl;
	(* keep = "true", dont_touch = "true" *) reg               u_rsp_valid_sub;
	(* keep = "true", dont_touch = "true" *) reg               u_rdy_ctl0, u_rdy_ctl1, u_rdy_ctl2, u_rdy_ctl3, st_xlat_ctl0, st_xlat_ctl1, st_xlat_ctl2, st_xlat_ctl3;
	(* keep = "true", dont_touch = "true" *) reg               u_rdy_meta0, u_rdy_meta1;
	reg [LINE_BITS-1:0] u_rsp_rdata_raw;
	wire [Q_NTOP-1:0]  clr_busy_t, xlat_err_t, xlat_ok_t;
	wire [Q_NGRP-1:0]  clr_busy_g, xlat_err_g, xlat_ok_g;

	wire cnt_en_asic  = u_take ^ u_rsp_valid_sub;
	wire cnt_sub_asic = u_rsp_valid_sub;

	genvar qt, qg, qw, qb, qr;
	generate
		for (qt = 0; qt < Q_NTOP; qt = qt + 1) begin : g_qrdy_top
			assign xlat_err_t[qt] = st_xlat_t[qt] && (mmu_fault || (mmu_ack && !perm_ok));
			assign xlat_ok_t[qt]  = st_xlat_t[qt] && mmu_ack && perm_ok;
			assign clr_busy_t[qt] = (st_mcreq_t[qt] && m_req_ready) || (st_err_t[qt] && !m_rsp_valid);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					u_rdy_t[qt]    <= 1'b1;
					st_xlat_t[qt]  <= 1'b0;
					st_mcreq_t[qt] <= 1'b0;
					st_err_t[qt]   <= 1'b0;
				end else begin
					if (u_rdy_t[qt] && u_req_valid) begin
						u_rdy_t[qt]   <= 1'b0;
						st_xlat_t[qt] <= 1'b1;
					end else if (xlat_err_t[qt]) begin
						st_xlat_t[qt] <= 1'b0;
						st_err_t[qt]  <= 1'b1;
					end else if (xlat_ok_t[qt]) begin
						st_xlat_t[qt]  <= 1'b0;
						st_mcreq_t[qt] <= 1'b1;
					end else if (clr_busy_t[qt]) begin
						st_mcreq_t[qt] <= 1'b0;
						st_err_t[qt]   <= 1'b0;
						u_rdy_t[qt]    <= 1'b1;
					end
				end
			end
		end
		for (qg = 0; qg < Q_NGRP; qg = qg + 1) begin : g_qrdy_grp
			localparam integer TIDX = qg / Q_TSZ;
			assign xlat_err_g[qg] = st_xlat_g[qg] && xlat_err_t[TIDX];
			assign xlat_ok_g[qg]  = st_xlat_g[qg] && xlat_ok_t[TIDX];
			assign clr_busy_g[qg] = (st_mcreq_g[qg] && clr_busy_t[TIDX]) || (st_err_g[qg] && clr_busy_t[TIDX]);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					u_rdy_g[qg]    <= 1'b1;
					st_xlat_g[qg]  <= 1'b0;
					st_mcreq_g[qg] <= 1'b0;
					st_err_g[qg]   <= 1'b0;
				end else begin
					if (u_rdy_g[qg] && u_req_valid) begin
						u_rdy_g[qg]   <= 1'b0;
						st_xlat_g[qg] <= 1'b1;
					end else if (xlat_err_g[qg]) begin
						st_xlat_g[qg] <= 1'b0;
						st_err_g[qg]  <= 1'b1;
					end else if (xlat_ok_g[qg]) begin
						st_xlat_g[qg]  <= 1'b0;
						st_mcreq_g[qg] <= 1'b1;
					end else if (clr_busy_g[qg]) begin
						st_mcreq_g[qg] <= 1'b0;
						st_err_g[qg]   <= 1'b0;
						u_rdy_g[qg]    <= 1'b1;
					end
				end
			end
		end
		for (qw = 0; qw < QWD_NSL; qw = qw + 1) begin : g_qwd
			localparam integer GIDX = qw / Q_GSZ;
			localparam integer LO = qw * QWD_SLW;
			localparam integer HI = ((qw + 1) * QWD_SLW > LINE_BITS) ? (LINE_BITS - 1) : ((qw + 1) * QWD_SLW - 1);
			localparam integer SW = HI - LO + 1;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					u_rdy_wd[qw] <= 1'b1;
					q_wdata[LO +: SW] <= {SW{1'b0}};
				end else begin
					if (u_rdy_wd[qw]) begin
						if (u_req_valid)
							u_rdy_wd[qw] <= 1'b0;
					end else if (clr_busy_g[GIDX]) begin
						u_rdy_wd[qw] <= 1'b1;
					end
					if (u_rdy_wd[qw])
						q_wdata[LO +: SW] <= u_req_wdata[LO +: SW];
				end
			end
		end
		for (qb = 0; qb < QBE_NSL; qb = qb + 1) begin : g_qbe
			localparam integer GIDX = (QWD_NSL + qb) / Q_GSZ;
			localparam integer LO = qb * QWD_SLW;
			localparam integer HI = ((qb + 1) * QWD_SLW > LINE_BYTES) ? (LINE_BYTES - 1) : ((qb + 1) * QWD_SLW - 1);
			localparam integer SW = HI - LO + 1;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					u_rdy_be[qb] <= 1'b1;
					q_be[LO +: SW] <= {SW{1'b0}};
				end else begin
					if (u_rdy_be[qb]) begin
						if (u_req_valid)
							u_rdy_be[qb] <= 1'b0;
					end else if (clr_busy_g[GIDX]) begin
						u_rdy_be[qb] <= 1'b1;
					end
					if (u_rdy_be[qb])
						q_be[LO +: SW] <= u_req_be[LO +: SW];
				end
			end
		end
		for (qr = 0; qr < RD_NSL; qr = qr + 1) begin : g_ursp_rd
			localparam integer GIDX = qr / Q_GSZ;
			localparam integer LO = qr * QWD_SLW;
			localparam integer HI = ((qr + 1) * QWD_SLW > LINE_BITS) ? (LINE_BITS - 1) : ((qr + 1) * QWD_SLW - 1);
			localparam integer SW = HI - LO + 1;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					st_err_sl[qr] <= 1'b0;
					u_rsp_zero_sl[qr] <= 1'b0;
					u_rsp_rdata_raw[LO +: SW] <= {SW{1'b0}};
				end else begin
					if (xlat_err_g[GIDX])
						st_err_sl[qr] <= 1'b1;
					else if (st_err_g[GIDX] && clr_busy_g[GIDX])
						st_err_sl[qr] <= 1'b0;
					if (m_rsp_valid || st_err_sl[qr])
						u_rsp_zero_sl[qr] <= !m_rsp_valid && st_err_sl[qr];
					if (m_rsp_valid)
						u_rsp_rdata_raw[LO +: SW] <= m_rsp_rdata[LO +: SW];
				end
			end
			always @(*)
				u_rsp_rdata[LO +: SW] = u_rsp_zero_sl[qr] ? {SW{1'b0}} : u_rsp_rdata_raw[LO +: SW];
		end
	endgenerate
	wire cnt_en_use  = cnt_en_asic;
	wire cnt_sub_use = cnt_sub_asic;
`else
	wire cnt_en_use  = cnt_en;
	wire cnt_sub_use = cnt_sub;
	am_addsub #(.W(8), .USE_DSP(0)) u_cnt_addsub (
		.a(r_inflight),
		.b(8'd1),
		.sub(cnt_sub_use),
		.s(next_inflight),
		.co(unused_cnt_co)
	);
`endif
	assign inflight_cnt = r_inflight;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st                 <= ST_IDLE;
			u_req_ready        <= 1'b1;
			mmu_req_valid      <= 1'b0;
			m_req_valid        <= 1'b0;
			perm_fault_valid   <= 1'b0;
			perm_fault_session <= 4'd0;
			perm_fault_addr    <= {VA_BITS{1'b0}};
			perm_fault_write   <= 1'b0;
			q_write            <= 1'b0;
			q_exec             <= 1'b0;
			q_va               <= {VA_BITS{1'b0}};
`ifndef SYNTH_ASIC
			q_be               <= {LINE_BYTES{1'b0}};
			q_wdata            <= {LINE_BITS{1'b0}};
			u_rsp_rdata        <= {LINE_BITS{1'b0}};
`else
			u_rsp_valid_sub <= 1'b0;
			u_rdy_ctl0      <= 1'b1;
			u_rdy_ctl1      <= 1'b1;
			u_rdy_ctl2      <= 1'b1;
			u_rdy_ctl3      <= 1'b1;
			u_rdy_meta0     <= 1'b1;
			u_rdy_meta1     <= 1'b1;
			st_xlat_ctl0    <= 1'b0;
			st_xlat_ctl1    <= 1'b0;
			st_xlat_ctl2    <= 1'b0;
			st_xlat_ctl3    <= 1'b0;
`endif
			q_tag              <= 8'd0;
			q_sess             <= 4'd0;
			q_chk              <= 1'b0;
			q_tbl              <= 1'b0;
			q_slot             <= 6'd0;
			q_pa_line          <= {MC_LA_W{1'b0}};
			u_rsp_valid        <= 1'b0;
			u_rsp_write        <= 1'b0;
			u_rsp_tag          <= 8'd0;
			u_rsp_error        <= 1'b0;
			r_inflight         <= 8'd0;
		end else begin
			perm_fault_valid <= 1'b0;

			if (cnt_en_use)
				r_inflight <= next_inflight;

			/* Response path: real MC response beats synthetic error response */
			u_rsp_valid <= u_rsp_next_v;
`ifdef SYNTH_ASIC
			u_rsp_valid_sub <= u_rsp_next_v;
			if (u_rdy_ctl0 && u_req_valid) begin
				u_rdy_ctl0   <= 1'b0;
				st_xlat_ctl0 <= 1'b1;
				q_va[7:0]    <= next_va[7:0];
			end else if (st_xlat_ctl0) begin
				if (mmu_fault)
					st_xlat_ctl0 <= 1'b0;
				else if (mmu_ack) begin
					st_xlat_ctl0 <= 1'b0;
					if (perm_ok)
						q_pa_line[8:0] <= mmu_pa64[LINE_SHIFT +: 9];
					else
						perm_fault_addr[7:0] <= q_va[7:0];
				end
			end else if (clr_busy_t[0]) begin
				u_rdy_ctl0 <= 1'b1;
			end
			if (u_rdy_ctl1 && u_req_valid) begin
				u_rdy_ctl1    <= 1'b0;
				st_xlat_ctl1  <= 1'b1;
				q_va[15:8]    <= next_va[15:8];
			end else if (st_xlat_ctl1) begin
				if (mmu_fault)
					st_xlat_ctl1 <= 1'b0;
				else if (mmu_ack) begin
					st_xlat_ctl1 <= 1'b0;
					if (perm_ok)
						q_pa_line[17:9] <= mmu_pa64[LINE_SHIFT+9 +: 9];
					else
						perm_fault_addr[15:8] <= q_va[15:8];
				end
			end else if (clr_busy_t[1]) begin
				u_rdy_ctl1 <= 1'b1;
			end
			if (u_rdy_ctl2 && u_req_valid) begin
				u_rdy_ctl2    <= 1'b0;
				st_xlat_ctl2  <= 1'b1;
				q_va[23:16]   <= next_va[23:16];
			end else if (st_xlat_ctl2) begin
				if (mmu_fault)
					st_xlat_ctl2 <= 1'b0;
				else if (mmu_ack) begin
					st_xlat_ctl2 <= 1'b0;
					if (perm_ok)
						q_pa_line[26:18] <= mmu_pa64[LINE_SHIFT+18 +: 9];
					else
						perm_fault_addr[23:16] <= q_va[23:16];
				end
			end else if (clr_busy_t[0]) begin
				u_rdy_ctl2 <= 1'b1;
			end
			if (u_rdy_ctl3 && u_req_valid) begin
				u_rdy_ctl3         <= 1'b0;
				st_xlat_ctl3       <= 1'b1;
				q_va[VA_BITS-1:24] <= next_va[VA_BITS-1:24];
			end else if (st_xlat_ctl3) begin
				if (mmu_fault)
					st_xlat_ctl3 <= 1'b0;
				else if (mmu_ack) begin
					st_xlat_ctl3 <= 1'b0;
					if (perm_ok)
						q_pa_line[MC_LA_W-1:27] <= mmu_pa64[LINE_SHIFT+27 +: (MC_LA_W-27)];
					else
						perm_fault_addr[VA_BITS-1:24] <= q_va[VA_BITS-1:24];
				end
			end else if (clr_busy_t[1]) begin
				u_rdy_ctl3 <= 1'b1;
			end
			if (u_rdy_meta0 && u_req_valid) begin
				u_rdy_meta0 <= 1'b0;
				q_tag       <= u_req_tag;
				q_chk       <= u_req_chk;
				q_tbl       <= u_req_tbl;
			end else if (clr_busy_t[0]) begin
				u_rdy_meta0 <= 1'b1;
			end
			if (u_rdy_meta1 && u_req_valid) begin
				u_rdy_meta1 <= 1'b0;
				q_sess      <= u_req_session;
				q_slot      <= u_req_slot;
			end else if (clr_busy_t[1]) begin
				u_rdy_meta1 <= 1'b1;
			end
`endif
			if (m_rsp_valid) begin
				u_rsp_write <= m_rsp_write;
				u_rsp_tag   <= m_rsp_tag;
`ifndef SYNTH_ASIC
				u_rsp_rdata <= m_rsp_rdata;
`endif
				u_rsp_error <= m_rsp_error;
			end else if (send_err) begin
				u_rsp_write <= q_write;
				u_rsp_tag   <= q_tag;
`ifndef SYNTH_ASIC
				u_rsp_rdata <= {LINE_BITS{1'b0}};
`endif
				u_rsp_error <= 1'b1;
			end

			case (st)
			ST_IDLE: begin
				if (u_take) begin
					u_req_ready   <= 1'b0;
					mmu_req_valid <= 1'b1;
					q_write       <= u_req_write;
					q_exec        <= u_req_exec;
`ifndef SYNTH_ASIC
					q_va          <= next_va;
					q_be          <= u_req_be;
					q_wdata       <= u_req_wdata;
					q_tag         <= u_req_tag;
					q_sess        <= u_req_session;
					q_chk         <= u_req_chk;
					q_tbl         <= u_req_tbl;
					q_slot        <= u_req_slot;
`endif
					st            <= ST_XLAT;
				end
			end

			ST_XLAT: begin
				if (mmu_fault) begin
					mmu_req_valid <= 1'b0;
					st            <= ST_ERR_RSP;
				end else if (mmu_ack) begin
					mmu_req_valid <= 1'b0;
					if (!perm_ok) begin
						perm_fault_valid   <= 1'b1;
						perm_fault_session <= q_sess;
						perm_fault_write   <= q_write;
`ifndef SYNTH_ASIC
						perm_fault_addr    <= q_va;
`endif
						st                 <= ST_ERR_RSP;
					end else begin
`ifndef SYNTH_ASIC
						q_pa_line   <= mmu_pa64[LINE_SHIFT +: MC_LA_W];
`endif
						m_req_valid <= 1'b1;
						st          <= ST_MC_REQ;
					end
				end
			end

			ST_MC_REQ: begin
				if (m_req_valid && m_req_ready) begin
					m_req_valid <= 1'b0;
					u_req_ready <= 1'b1;
					st          <= ST_IDLE;
				end
			end

			ST_ERR_RSP: begin
				if (!m_rsp_valid) begin
					u_req_ready <= 1'b1;
					st          <= ST_IDLE;
				end
			end

			default: st <= ST_IDLE;
			endcase
		end
	end

	wire unused_ok = &{1'b0, unused_cnt_co, mmu_flags[5:4], mmu_flags[1:0], u_line64, mmu_pa64};
endmodule

`default_nettype wire
