/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_dcache: The SU's data cache: 1 KiB direct-mapped (32 lines of 32
 * bytes), write-through, read-allocate, flash-invalidated; between the
 * LSU's line requests and the MC.
 *
 * One request at a time (u_req_ready only in IDLE).  Read hit: the
 * response the next cycle.  Read miss: the line is read from the MC,
 * filled (unless inv came meanwhile or the MC answered an error) and
 * returned.  Write: through to the MC with the byte enables; a line that
 * is present when the MC answers is updated with the written bytes; the
 * response follows the MC's.  inv clears every valid bit at once.  The
 * response carries the request's tag; m_req_tag is 0 (one outstanding).
 *
 * States: IDLE →(hit)→ RESP → IDLE; IDLE →(miss / write)→ MREQ
 * →(m_req_ready)→ MWAIT →(m_rsp)→ RESP → IDLE.
*/

`timescale 1ns / 1ps
`default_nettype none

module atg_su_dcache #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter DC_BYTES = 1024	/* Size in bytes */
) (
	input wire clk,
	input wire rst_n,
	input wire inv,
	/* AMB client port (design §4.1) */
	input wire u_req_valid,
	output wire u_req_ready,
	input wire u_req_write,
	input wire [ADDR_W-LINE_SHIFT-1:0] u_req_line,
	input wire [LINE_BYTES-1:0] u_req_be,
	input wire [LINE_BYTES*8-1:0] u_req_wdata,
	input wire [7:0] u_req_tag,
	output wire u_rsp_valid,
	output wire u_rsp_write,
	output wire [7:0] u_rsp_tag,
	output wire [LINE_BYTES*8-1:0] u_rsp_rdata,
	output wire u_rsp_error,
	/* AMB client port (design §4.1) */
	output wire m_req_valid,
	input wire m_req_ready,
	output wire m_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output wire [LINE_BYTES-1:0] m_req_be,
	output wire [LINE_BYTES*8-1:0] m_req_wdata,
	output wire [7:0] m_req_tag,
	input wire m_rsp_valid,
	input wire m_rsp_write,
	input wire [7:0] m_rsp_tag,
	input wire [LINE_BYTES*8-1:0] m_rsp_rdata,
	input wire m_rsp_error
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam NL = DC_BYTES / LINE_BYTES;
	localparam IW = NL > 1 ? $clog2(NL) : 1;
	localparam TW = LA_W - IW;
	localparam [2:0] IDLE = 3'd0, MREQ = 3'd1, MWAIT = 3'd2, RESP = 3'd3, HIT_WAIT = 3'd4;

	localparam TW0 = TW / 4;
	localparam TW1 = TW / 4;
	localparam TW2 = TW / 4;
	localparam TW3 = TW - TW0 - TW1 - TW2;
	localparam LA_LO = LA_W / 2;
	localparam LA_HI = LA_W - LA_LO;
	localparam LB_HALF = LB / 2;
	localparam N_SL = LB / 16;
	localparam N_BSL = LB / 8;
	localparam N_NSL = LB / 4;
	localparam HB = LB_HALF / 8;
	localparam V_SL = (NL >= 8) ? (NL / 8) : 1;
	localparam V_SW = NL / V_SL;
	localparam N_TEQ = (TW + 2) / 3;

	wire rst_p = !rst_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_dc0, en_post_dc1, en_post_dc2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			en_post_dc0 <= 16'd0;
			en_post_dc1 <= 16'd0;
			en_post_dc2 <= 16'd0;
		end else begin
			en_post_dc0 <= 16'hFFFF;
			en_post_dc1 <= 16'hFFFF;
			en_post_dc2 <= 16'hFFFF;
		end
	end
	(* max_fanout = 12 *) reg [2:0] st;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] st_idle_ctl, st_mreq_ctl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] st_resp_ctl, st_hwait_ctl, st_mwait_ctl;
	localparam N_TSL = TW;
	(* keep = "true", equivalent_register_removal = "no" *) reg [14:0] st_mreq_cap;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_BSL-1:0] st_idle_bs, st_mwait_bs;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_BSL-1:0] q_write_bs;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] q_write_h;
	(* keep = "true", equivalent_register_removal = "no" *) reg [V_SL-1:0] st_mwait_v, q_write_v, q_drop_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_NSL-1:0] r_hit_n;
	wire [NL-1:0] valid;
	/* tags_s declared in g_tag_sl */
	(* ram_style = "block" *) reg [LB_HALF-1:0] data_lo [0:NL-1];
	(* ram_style = "block" *) reg [LB_HALF-1:0] data_hi [0:NL-1];
	/* The request in progress. */
	(* max_fanout = 12 *) reg q_write, q_drop;
	(* shreg_extract = "no", max_fanout = 12 *) reg [LA_LO-1:0] q_line_lo;
	(* shreg_extract = "no", max_fanout = 12 *) reg [LA_HI-1:0] q_line_hi;
	wire [LA_W-1:0] q_line = {q_line_hi, q_line_lo};
	(* keep = "true", max_fanout = 12 *) reg [IW-1:0] q_idx_d_lo, q_idx_d_hi;
	(* keep = "true", max_fanout = 12 *) reg [IW-1:0] q_idx_r0_r, q_idx_r1_r, q_idx_r2_r, q_idx_r3_r;
	(* keep = "true", max_fanout = 12 *) reg [IW-1:0] q_idx_w0_r, q_idx_w1_r, q_idx_w2_r, q_idx_w3_r;
	wire [LINE_BYTES-1:0] q_be;
	wire [LB-1:0] q_wdata;
	(* max_fanout = 12 *) reg [7:0] q_tag;
	/* The response. */
	(* max_fanout = 12 *) reg r_write, r_error;
	wire [LB-1:0] r_rdata;

	wire [LA_W-1:0] u_req_line_tag;
	wire [LA_W-1:0] u_req_line_reg;
	wire [IW-1:0] u_idx_v0, u_idx_v1;
`ifdef SYNTH_KINTEX7
	genvar grl;
	generate
		for (grl = 0; grl < LA_W; grl = grl + 1) begin : g_buf_rl
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_tag (.I0(u_req_line[grl]), .O(u_req_line_tag[grl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_reg (.I0(u_req_line[grl]), .O(u_req_line_reg[grl]));
		end
		for (grl = 0; grl < IW; grl = grl + 1) begin : g_buf_v
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_v0 (.I0(u_req_line[grl]), .O(u_idx_v0[grl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_v1 (.I0(u_req_line[grl]), .O(u_idx_v1[grl]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar grl;
	generate
		for (grl = 0; grl < LA_W; grl = grl + 1) begin : g_buf_rl
			assign u_req_line_tag[grl] = u_req_line[grl];
			assign u_req_line_reg[grl] = u_req_line[grl];
		end
		for (grl = 0; grl < IW; grl = grl + 1) begin : g_buf_v
			assign u_idx_v0[grl] = u_req_line[grl];
			assign u_idx_v1[grl] = u_req_line[grl];
		end
	endgenerate
`else
	assign u_req_line_tag = u_req_line;
	assign u_req_line_reg = u_req_line;
	assign u_idx_v0 = u_req_line[IW-1:0];
	assign u_idx_v1 = u_req_line[IW-1:0];
`endif

	wire [TW-1:0] u_tag_rd;
	wire [TW-1:0] q_tag_rd;
	wire [TW-1:0] u_tag_in = u_req_line_tag[LA_W-1:IW];
	(* keep = "true", dont_touch = "true" *) reg [N_TSL-1:0] wr_tag_pend_lo, wr_tag_pend_hi;
	genvar gts;
	generate
		for (gts = 0; gts < N_TSL; gts = gts + 1) begin : g_tag_sl
			localparam integer T_Q  = (gts * 4) / N_TSL;
			(* ram_style = "registers" *) reg tags_s [0:NL-1];
			wire [IW-1:0] u_idx_s;
			wire [IW-1:0] q_idx_r_s = (T_Q == 0) ? q_idx_r0_r : (T_Q == 1) ? q_idx_r1_r : (T_Q == 2) ? q_idx_r2_r : q_idx_r3_r;
			wire [IW-1:0] q_idx_w_s = (T_Q == 0) ? q_idx_w0_r : (T_Q == 1) ? q_idx_w1_r : (T_Q == 2) ? q_idx_w2_r : q_idx_w3_r;
`ifdef SYNTH_KINTEX7
			genvar gti;
			for (gti = 0; gti < IW; gti = gti + 1) begin : g_utidx
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tidx (.I0(u_req_line_tag[gti]), .O(u_idx_s[gti]));
			end
`else
			assign u_idx_s = u_req_line_tag[IW-1:0];
`endif
			assign u_tag_rd[gts] = tags_s[u_idx_s];
			assign q_tag_rd[gts] = tags_s[q_idx_r_s];
			integer kt;
			always @(posedge clk) begin
				if (wr_tag_pend_lo[gts]) begin
					for (kt = 0; kt < NL/2; kt = kt + 1)
						if (q_idx_w_s == kt[IW-1:0]) tags_s[kt] <= q_line[IW + gts];
				end
				if (wr_tag_pend_hi[gts]) begin
					for (kt = NL/2; kt < NL; kt = kt + 1)
						if (q_idx_w_s == kt[IW-1:0]) tags_s[kt] <= q_line[IW + gts];
				end
			end
		end
	endgenerate
	wire [LA_W-1:0] q_line_tag, q_line_mreq;
	wire [IW-1:0] q_idx_v_rd, q_idx_v_wr;
`ifdef SYNTH_KINTEX7
	genvar gqb;
	generate
		for (gqb = 0; gqb < LA_W; gqb = gqb + 1) begin : g_ql_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ql_m (.I0(q_line[gqb]), .O(q_line_mreq[gqb]));
		end
		for (gqb = 0; gqb < TW; gqb = gqb + 1) begin : g_qt_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ql_t (.I0(q_line[IW+gqb]), .O(q_line_tag[IW+gqb]));
		end
		for (gqb = 0; gqb < IW; gqb = gqb + 1) begin : g_qi_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qi_r (.I0(q_line[gqb]), .O(q_idx_v_rd[gqb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qi_w (.I0(q_line[gqb]), .O(q_idx_v_wr[gqb]));
		end
	endgenerate
	assign q_line_tag[IW-1:0] = q_idx_v_rd;
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gqb;
	generate
		for (gqb = 0; gqb < LA_W; gqb = gqb + 1) begin : g_ql_buf
			assign q_line_mreq[gqb] = q_line[gqb];
		end
		for (gqb = 0; gqb < TW; gqb = gqb + 1) begin : g_qt_buf
			assign q_line_tag[IW+gqb] = q_line[IW+gqb];
		end
		for (gqb = 0; gqb < IW; gqb = gqb + 1) begin : g_qi_buf
			assign q_idx_v_rd[gqb] = q_line[gqb];
			assign q_idx_v_wr[gqb] = q_line[gqb];
		end
	endgenerate
	assign q_line_tag[IW-1:0] = q_idx_v_rd;
`else
	assign q_line_tag  = q_line;
	assign q_line_mreq = q_line;
	assign q_idx_v_rd  = q_line[IW-1:0];
	assign q_idx_v_wr  = q_line[IW-1:0];
`endif
	(* keep = "true", max_fanout = 12 *) wire [IW-1:0] q_idx_v = q_idx_v_rd;
	/* q_tag_rd driven by g_tag_sl */
	wire [TW-1:0] q_tag_in = q_line_tag[LA_W-1:IW];

	/* Pure-LUT 3-bit chunk tag comparators (0 CARRY4s, 2 LUT levels) */
	(* keep = "true" *) wire [N_TEQ-1:0] u_teq_g;
	(* keep = "true" *) wire [N_TEQ-1:0] q_teq_g;
	genvar gteq;
	generate
		for (gteq = 0; gteq < N_TEQ; gteq = gteq + 1) begin : g_teq
			localparam TB = gteq * 3;
			localparam TW_C = (TB + 3 <= TW) ? 3 : (TW - TB);
			assign u_teq_g[gteq] = (u_tag_rd[TB +: TW_C] == u_tag_in[TB +: TW_C]);
			assign q_teq_g[gteq] = (q_tag_rd[TB +: TW_C] == q_tag_in[TB +: TW_C]);
		end
	endgenerate
	wire [V_SL-1:0] val_u_g, val_q_g;
	wire val_u = (V_SL > 1) ? val_u_g[u_req_line[IW-1:3]] : val_u_g[0];
	wire val_q = (V_SL > 1) ? val_q_g[q_idx_r0_r[IW-1:3]] : val_q_g[0];
	(* keep = "true" *) wire u_hit_lo = val_u && (&u_teq_g[N_TEQ/2-1:0]);
	(* keep = "true" *) wire u_hit_hi = &u_teq_g[N_TEQ-1:N_TEQ/2];
	wire u_hit = u_hit_lo && u_hit_hi;
	(* keep = "true" *) wire q_hit_lo = val_q && (&q_teq_g[N_TEQ/2-1:0]);
	(* keep = "true" *) wire q_hit_hi = &q_teq_g[N_TEQ-1:N_TEQ/2];
	wire q_hit = q_hit_lo && q_hit_hi;
	wire unused_uv_pair = &{1'b0, u_idx_v0, u_idx_v1, q_idx_v};
	wire u_req_valid_ctl;
	wire u_req_valid_sl0;
	wire u_req_valid_sl1;
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'h2)) u_buf_rq_ctl (.O(u_req_valid_ctl), .I0(u_req_valid));
	LUT1 #(.INIT(2'h2)) u_buf_rq_sl0 (.O(u_req_valid_sl0), .I0(u_req_valid));
	LUT1 #(.INIT(2'h2)) u_buf_rq_sl1 (.O(u_req_valid_sl1), .I0(u_req_valid));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign u_req_valid_ctl = u_req_valid;
	assign u_req_valid_sl0 = u_req_valid;
	assign u_req_valid_sl1 = u_req_valid;
`else
	assign u_req_valid_ctl = u_req_valid;
	assign u_req_valid_sl0 = u_req_valid;
	assign u_req_valid_sl1 = u_req_valid;
`endif

	(* keep = "true", max_fanout = 12 *) wire take = st == IDLE && u_req_valid_ctl;
	(* keep = "true", max_fanout = 12 *) wire take_d_lo = (st == IDLE) && u_req_valid_ctl;
	(* keep = "true", max_fanout = 12 *) wire take_d_hi = (st == IDLE) && u_req_valid_ctl;

	/* The data are read synchronously (block RAM): d_q is the request's
	 * line, read when it is taken; d_q_pipe is the dedicated fabric output
	 * register (Rule 4: 0 LUTs after BRAM DOUT). */
	reg [LB_HALF-1:0] d_q_lo, d_q_hi;
	(* dont_touch = "true" *) reg [LB-1:0] d_q_pipe;
	(* max_fanout = 12 *) reg r_hit;	/* the response is d_q_pipe (a read hit) */
	always @(posedge clk) begin
		if (take_d_lo)
			d_q_lo <= data_lo[u_req_line[IW-1:0]];
		if (take_d_hi)
			d_q_hi <= data_hi[u_req_line[IW-1:0]];
		d_q_pipe <= {d_q_hi, d_q_lo};
	end
	/* The line with the written bytes merged, plus 16-bit sliced registers/muxes. */
	wire [LB-1:0] q_old = d_q_pipe;
	wire [LB-1:0] merged;
	wire [LB-1:0] dc_wdata_in;
	wire [LB-1:0] dc_wdata_r;
	wire mrspv_ctl, mrspv_sl0, mrspv_sl1, mrspv_v0, mrspv_v1, mrspv_slv;
	wire inv_ctl, inv_v0, inv_v1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mrv_c  (.I0(m_rsp_valid), .O(mrspv_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mrv_s0 (.I0(m_rsp_valid), .O(mrspv_sl0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mrv_s1 (.I0(m_rsp_valid), .O(mrspv_sl1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mrv_v0 (.I0(m_rsp_valid), .O(mrspv_v0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mrv_v1 (.I0(m_rsp_valid), .O(mrspv_v1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mrv_slv (.I0(m_rsp_valid), .O(mrspv_slv));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_inv_c  (.I0(inv),         .O(inv_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_inv_v0 (.I0(inv),         .O(inv_v0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_inv_v1 (.I0(inv),         .O(inv_v1));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign mrspv_ctl = m_rsp_valid;
	assign mrspv_sl0 = m_rsp_valid;
	assign mrspv_sl1 = m_rsp_valid;
	assign mrspv_v0 = m_rsp_valid;
	assign mrspv_v1 = m_rsp_valid;
	assign mrspv_slv = m_rsp_valid;
	assign inv_ctl = inv;
	assign inv_v0 = inv;
	assign inv_v1 = inv;
`else
	assign mrspv_ctl = m_rsp_valid;
	assign mrspv_sl0 = m_rsp_valid;
	assign mrspv_sl1 = m_rsp_valid;
	assign mrspv_v0  = m_rsp_valid;
	assign mrspv_v1  = m_rsp_valid;
	assign mrspv_slv = m_rsp_valid;
	assign inv_ctl   = inv;
	assign inv_v0    = inv;
	assign inv_v1    = inv;
`endif
	genvar gsl, gvs, gvi;
	generate
		for (gsl = 0; gsl < N_SL; gsl = gsl + 1) begin : g_dc_sl
			(* shreg_extract = "no" *) reg [7:0] q_wdata_lo, q_wdata_hi, r_rdata_lo, r_rdata_hi, dc_wdata_r_lo, dc_wdata_r_hi;
			(* shreg_extract = "no" *) reg [1:0] q_be_sl;
			wire take_lo  = st_idle_bs[gsl*2];
			wire take_hi  = st_idle_bs[gsl*2 + 1];
			wire mwait_lo = st_mwait_bs[gsl*2];
			wire mwait_hi = st_mwait_bs[gsl*2 + 1];
			wire q_wr_lo  = q_write_bs[gsl*2];
			wire q_wr_hi  = q_write_bs[gsl*2 + 1];
			always @(posedge clk) begin
				if (take_lo) begin
					q_wdata_lo <= u_req_wdata[gsl*16 +: 8];
					q_be_sl[0] <= u_req_be[gsl*2];
				end
				if (take_hi) begin
					q_wdata_hi <= u_req_wdata[gsl*16 + 8 +: 8];
					q_be_sl[1] <= u_req_be[gsl*2 + 1];
				end
				if (mwait_lo) begin
					r_rdata_lo    <= m_rsp_rdata[gsl*16 +: 8];
					dc_wdata_r_lo <= q_wr_lo ? merged[gsl*16 +: 8] : m_rsp_rdata[gsl*16 +: 8];
				end
				if (mwait_hi) begin
					r_rdata_hi    <= m_rsp_rdata[gsl*16 + 8 +: 8];
					dc_wdata_r_hi <= q_wr_hi ? merged[gsl*16 + 8 +: 8] : m_rsp_rdata[gsl*16 + 8 +: 8];
				end
			end
			assign q_wdata[gsl*16 +: 16]     = {q_wdata_hi, q_wdata_lo};
			assign q_be[gsl*2 +: 2]          = q_be_sl;
			assign r_rdata[gsl*16 +: 16]     = {r_rdata_hi, r_rdata_lo};
			assign dc_wdata_r[gsl*16 +: 16]  = {dc_wdata_r_hi, dc_wdata_r_lo};
			assign merged[gsl*16 +: 8]       = q_be_sl[0] ? q_wdata_lo : q_old[gsl*16 +: 8];
			assign merged[gsl*16 + 8 +: 8]   = q_be_sl[1] ? q_wdata_hi : q_old[gsl*16 + 8 +: 8];
			assign dc_wdata_in[gsl*16 +: 16] = {dc_wdata_r_hi, dc_wdata_r_lo};
			assign u_rsp_rdata[gsl*16 + 0 +: 4]  = r_hit_n[gsl*4 + 0] ? d_q_pipe[gsl*16 + 0 +: 4]  : r_rdata_lo[3:0];
			assign u_rsp_rdata[gsl*16 + 4 +: 4]  = r_hit_n[gsl*4 + 1] ? d_q_pipe[gsl*16 + 4 +: 4]  : r_rdata_lo[7:4];
			assign u_rsp_rdata[gsl*16 + 8 +: 4]  = r_hit_n[gsl*4 + 2] ? d_q_pipe[gsl*16 + 8 +: 4]  : r_rdata_hi[3:0];
			assign u_rsp_rdata[gsl*16 + 12 +: 4] = r_hit_n[gsl*4 + 3] ? d_q_pipe[gsl*16 + 12 +: 4] : r_rdata_hi[7:4];
		end
		for (gvs = 0; gvs < V_SL; gvs = gvs + 1) begin : g_val_sl
			wire [2:0] u_idx_g = u_req_line[2:0] & {3{en_post_dc0[gvs % 16]}};
			assign val_u_g[gvs] = valid[gvs*V_SW + u_idx_g];
			reg [IW-1:0] q_idx_v_sl_r;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p)
					q_idx_v_sl_r <= {IW{1'b0}};
				else if (st_mreq_cap[8 + (gvs / 2)])
					q_idx_v_sl_r <= (gvs < 4) ? q_idx_r0_r : q_idx_r1_r;
			end
			assign val_q_g[gvs] = valid[gvs*V_SW + q_idx_v_sl_r[2:0]];
			wire [35:0] q_idx_pad = {{(36-IW){1'b0}}, q_idx_v_sl_r};
			(* keep = "true", max_fanout = 12 *) wire v_set_sl = st_mwait_v[gvs] && mrspv_slv && !m_rsp_error && !q_drop_v[gvs] && !q_write_v[gvs] &&
				(q_idx_pad[35:3] == gvs);
			wire inv_v_sl;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ivsl (.I0((gvs < (V_SL / 2)) ? inv_v0 : inv_v1), .O(inv_v_sl));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign inv_v_sl = (gvs < (V_SL / 2)) ? inv_v0 : inv_v1;
`else
			assign inv_v_sl = inv && en_post_dc1[gvs % 16];
`endif
			for (gvi = 0; gvi < V_SW; gvi = gvi + 1) begin : g_val_bit
				reg valid_bit;
				always @(posedge clk or posedge rst_p) begin
					if (rst_p)
						valid_bit <= 1'b0;
					else if (inv_v_sl)
						valid_bit <= 1'b0;
					else if (v_set_sl && (q_idx_pad[2:0] == gvi[2:0]))
						valid_bit <= 1'b1;
				end
				assign valid[gvs*V_SW + gvi] = valid_bit;
			end
		end
	endgenerate

	/* wr_tag_pend_t declared above */
	(* keep = "true", equivalent_register_removal = "no" *) reg [HB-1:0] wr_data_pend_lo_b, wr_data_pend_hi_b;
	wire wr_tag_next  = (st == MWAIT) && mrspv_ctl && !m_rsp_error && !q_drop && !inv_ctl && !q_write;
	wire wr_data_next = (st == MWAIT) && mrspv_ctl && !m_rsp_error && !q_drop && !inv_ctl && (!q_write || q_hit);
	wire wr_data_next_l0 = wr_data_next && en_post_dc0[8];
	wire wr_data_next_l1 = wr_data_next && en_post_dc0[9];
	wire wr_data_next_h0 = wr_data_next && en_post_dc0[10];
	wire wr_data_next_h1 = wr_data_next && en_post_dc0[11];
	wire [3:0] wr_tag_next_g;
`ifdef SYNTH_KINTEX7
	genvar gwtn;
	generate
		for (gwtn = 0; gwtn < 4; gwtn = gwtn + 1) begin : g_wtn_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wtn (.I0(wr_tag_next), .O(wr_tag_next_g[gwtn]));
		end
	endgenerate
`else
	assign wr_tag_next_g = {4{wr_tag_next}};
`endif
	integer kwtn;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			wr_tag_pend_lo <= {N_TSL{1'b0}};
			wr_tag_pend_hi <= {N_TSL{1'b0}};
			wr_data_pend_lo_b <= {HB{1'b0}};
			wr_data_pend_hi_b <= {HB{1'b0}};
		end else begin
			for (kwtn = 0; kwtn < N_TSL; kwtn = kwtn + 1) begin : g_wtn_assign
				wr_tag_pend_lo[kwtn] <= wr_tag_next_g[kwtn % 4];
				wr_tag_pend_hi[kwtn] <= wr_tag_next_g[kwtn % 4];
			end
			wr_data_pend_lo_b[HB/2-1:0]  <= {(HB/2){wr_data_next_l0}};
			wr_data_pend_lo_b[HB-1:HB/2] <= {(HB - HB/2){wr_data_next_l1}};
			wr_data_pend_hi_b[HB/2-1:0]  <= {(HB/2){wr_data_next_h0}};
			wr_data_pend_hi_b[HB-1:HB/2] <= {(HB - HB/2){wr_data_next_h1}};
		end
	end
	/* tag writes handled in g_tag_sl */
	genvar gdh;
	generate
		for (gdh = 0; gdh < HB; gdh = gdh + 1) begin : g_dc_wr_b
			always @(posedge clk) begin
				if (wr_data_pend_lo_b[gdh])
					data_lo[q_idx_d_lo][gdh*8 +: 8] <= dc_wdata_in[gdh*8 +: 8];
				if (wr_data_pend_hi_b[gdh])
					data_hi[q_idx_d_hi][gdh*8 +: 8] <= dc_wdata_in[LB_HALF + gdh*8 +: 8];
			end
		end
	endgenerate

	wire dc_idle_ce_0, dc_idle_ce_0b, dc_idle_ce_0c, dc_idle_ce_1, dc_idle_ce_1b, dc_idle_ce_1c, dc_idle_ce_1d, dc_idle_ce_2, dc_idle_ce_3, dc_idle_ce_3b, dc_idle_ce_4, dc_idle_ce_5;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce0  (.I0((st == IDLE) && u_req_valid_ctl), .O(dc_idle_ce_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce0b (.I0(dc_idle_ce_0), .O(dc_idle_ce_0b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce0c (.I0(dc_idle_ce_0), .O(dc_idle_ce_0c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce1  (.I0((st == IDLE) && u_req_valid_ctl), .O(dc_idle_ce_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce1b (.I0(dc_idle_ce_1), .O(dc_idle_ce_1b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce1c (.I0(dc_idle_ce_1), .O(dc_idle_ce_1c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce1d (.I0(dc_idle_ce_1), .O(dc_idle_ce_1d));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce2  (.I0((st == IDLE) && u_req_valid_ctl), .O(dc_idle_ce_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce3  (.I0((st == IDLE) && u_req_valid_ctl), .O(dc_idle_ce_3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce3b (.I0(dc_idle_ce_3), .O(dc_idle_ce_3b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce4  (.I0((st == IDLE) && u_req_valid_ctl), .O(dc_idle_ce_4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dce5  (.I0((st == IDLE) && u_req_valid_ctl), .O(dc_idle_ce_5));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign dc_idle_ce_0 = (st == IDLE) && u_req_valid_ctl && en_post_dc1[9];
	assign dc_idle_ce_0b = dc_idle_ce_0; assign dc_idle_ce_0c = dc_idle_ce_0;
	assign dc_idle_ce_1 = (st == IDLE) && u_req_valid_ctl && en_post_dc1[10];
	assign dc_idle_ce_1b = dc_idle_ce_1;
	assign dc_idle_ce_1c = dc_idle_ce_1;
	assign dc_idle_ce_1d = dc_idle_ce_1;
	assign dc_idle_ce_2 = (st == IDLE) && u_req_valid_ctl && en_post_dc1[11];
	assign dc_idle_ce_3 = (st == IDLE) && u_req_valid_ctl && en_post_dc1[12];
	assign dc_idle_ce_3b = dc_idle_ce_3;
	assign dc_idle_ce_4 = (st == IDLE) && u_req_valid_ctl && en_post_dc1[7];
	assign dc_idle_ce_5 = (st == IDLE) && u_req_valid_ctl && en_post_dc1[8];
`else
	assign dc_idle_ce_0 = (st == IDLE) && en_post_dc1[9];
	assign dc_idle_ce_0b = dc_idle_ce_0; assign dc_idle_ce_0c = dc_idle_ce_0;
	assign dc_idle_ce_1 = (st == IDLE) && en_post_dc1[10];
	assign dc_idle_ce_1b = dc_idle_ce_1;
	assign dc_idle_ce_1c = dc_idle_ce_1;
	assign dc_idle_ce_1d = dc_idle_ce_1;
	assign dc_idle_ce_2 = (st == IDLE) && en_post_dc1[11];
	assign dc_idle_ce_3 = (st == IDLE) && en_post_dc1[12];
	assign dc_idle_ce_3b = dc_idle_ce_3;
	assign dc_idle_ce_4 = (st == IDLE) && en_post_dc1[7];
	assign dc_idle_ce_5 = (st == IDLE) && en_post_dc1[8];
`endif

	wire take_ctl = (st == IDLE) && u_req_valid_ctl;
	wire take_a   = take_ctl && en_post_dc0[12];
	wire take_b   = take_ctl && en_post_dc0[13];
	wire [3:0] take_s = {
		take_a && en_post_dc2[3],
		take_a && en_post_dc2[2],
		take_a && en_post_dc2[1],
		take_a && en_post_dc2[0]
	};
	(* keep = "true" *) wire [3:0] take_bs = {
		take_b && en_post_dc2[7],
		take_b && en_post_dc2[6],
		take_b && en_post_dc2[5],
		take_b && en_post_dc2[4]
	};
	wire mreq_go = (st == MREQ) && m_req_ready;
	wire mrsp_go = (st == MWAIT) && mrspv_ctl;
	(* keep = "true" *) wire [3:0] mreq_go_bs = {
		mreq_go && en_post_dc2[11],
		mreq_go && en_post_dc2[10],
		mreq_go && en_post_dc2[9],
		mreq_go && en_post_dc2[8]
	};
	(* keep = "true" *) wire [3:0] mrsp_go_bs = {
		mrsp_go && en_post_dc2[15],
		mrsp_go && en_post_dc2[14],
		mrsp_go && en_post_dc2[13],
		mrsp_go && en_post_dc2[12]
	};
	wire take_hit_1 = !u_req_write && u_hit && en_post_dc1[13];
	wire take_hit_2 = !u_req_write && u_hit && en_post_dc1[14];
	integer krh, kbs;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st <= IDLE;
			st_idle_ctl  <= 5'h1F;
			st_resp_ctl  <= 8'd0;
			st_mreq_ctl  <= 5'd0;
			st_mreq_cap  <= 15'd0;
			st_mwait_ctl <= 8'd0;
			st_hwait_ctl <= 8'd0;
			st_idle_bs  <= {N_BSL{1'b1}};
			st_mwait_bs <= {N_BSL{1'b0}};
			q_write_bs  <= {N_BSL{1'b0}};
			q_write_h   <= 4'd0;
			st_mwait_v  <= {V_SL{1'b0}};
			q_write_v   <= {V_SL{1'b0}};
			q_drop_v    <= {V_SL{1'b0}};
			q_drop <= 1'b0;
			r_write <= 1'b0;
			r_error <= 1'b0;
			r_hit <= 1'b0;
			r_hit_n <= {N_NSL{1'b0}};
			q_line_lo <= {LA_LO{1'b0}};
			q_line_hi <= {LA_HI{1'b0}};
			q_write <= 1'b0;
			q_tag <= 8'd0;
			q_idx_d_lo <= {IW{1'b0}};
			q_idx_d_hi <= {IW{1'b0}};
			q_idx_r0_r <= {IW{1'b0}};
			q_idx_r1_r <= {IW{1'b0}};
			q_idx_r2_r <= {IW{1'b0}};
			q_idx_r3_r <= {IW{1'b0}};
			q_idx_w0_r <= {IW{1'b0}};
			q_idx_w1_r <= {IW{1'b0}};
			q_idx_w2_r <= {IW{1'b0}};
			q_idx_w3_r <= {IW{1'b0}};
		end else begin
			if (dc_idle_ce_0b)
				q_line_lo[7:0] <= u_req_line_reg[7:0];
			if (dc_idle_ce_0c) begin
				q_line_lo[LA_LO-1:8] <= u_req_line_reg[LA_LO-1:8];
				q_write   <= u_req_write;
			end
			if (st_idle_ctl[4])
				q_write_h <= {4{u_req_write}};
			if (dc_idle_ce_1b)
				q_line_hi[5:0] <= u_req_line_reg[LA_LO +: 6];
			if (dc_idle_ce_1d)
				q_line_hi[11:6] <= u_req_line_reg[LA_LO+6 +: 6];
			if (dc_idle_ce_1c) begin
				for (kbs = 12; kbs < LA_HI; kbs = kbs + 1)
					q_line_hi[kbs] <= u_req_line_reg[LA_LO + kbs];
			end
			if (dc_idle_ce_2) begin
				q_tag <= u_req_tag;
			end
			if (dc_idle_ce_3)
				q_idx_r0_r <= u_req_line_reg[IW-1:0];
			if (dc_idle_ce_3b)
				q_idx_r1_r <= u_req_line_reg[IW-1:0];
			if (st_mreq_cap[4])
				q_idx_r2_r <= q_idx_r0_r;
			if (st_mreq_cap[12])
				q_idx_r3_r <= q_idx_r1_r;
			if (st_mreq_cap[5])
				q_idx_w0_r <= q_idx_r0_r;
			if (st_mreq_cap[13])
				q_idx_w1_r <= q_idx_r1_r;
			if (st_mreq_cap[6])
				q_idx_w2_r <= q_idx_r0_r;
			if (st_mreq_cap[14])
				q_idx_w3_r <= q_idx_r1_r;
			if (st_mreq_cap[7]) begin
				q_idx_d_lo <= q_idx_r0_r;
				q_idx_d_hi <= q_idx_r1_r;
			end
			if (st_mreq_cap[3])
				q_write_v <= {V_SL{q_write_h[0]}};
			for (kbs = 0; kbs < N_BSL; kbs = kbs + 1) begin
				if (st_mreq_cap[kbs / ((N_BSL + 3) / 4)])
					q_write_bs[kbs] <= q_write_h[kbs / ((N_BSL + 3) / 4)];
				if (take_bs[kbs / ((N_BSL + 3) / 4)])
					st_idle_bs[kbs] <= 1'b0;
				else if (st_resp_ctl[kbs / ((N_BSL + 3) / 4)])
					st_idle_bs[kbs] <= 1'b1;
				if (mreq_go_bs[kbs / ((N_BSL + 3) / 4)])
					st_mwait_bs[kbs] <= 1'b1;
				else if (mrsp_go_bs[kbs / ((N_BSL + 3) / 4)])
					st_mwait_bs[kbs] <= 1'b0;
			end
			for (krh = 0; krh < N_NSL; krh = krh + 1) begin
				if (st_hwait_ctl[krh / ((N_NSL + 4) / 5)])
					r_hit_n[krh] <= 1'b1;
				else if (st_mwait_ctl[krh / ((N_NSL + 7) / 8)])
					r_hit_n[krh] <= 1'b0;
			end
			if (take_s[0]) begin
				q_drop   <= 1'b0;
				q_drop_v <= {V_SL{1'b0}};
			end else if (inv_ctl) begin
				q_drop   <= 1'b1;
				q_drop_v <= {V_SL{1'b1}};
			end
			if (take_s[1]) begin
				st_idle_ctl <= 5'd0;
			end else if (st_resp_ctl[0]) begin
				st_idle_ctl <= 5'h1F;
			end
			if (take_s[1]) begin
				st_hwait_ctl <= {8{take_hit_1}};
			end else if (st_hwait_ctl[4]) begin
				st_hwait_ctl <= 8'd0;
			end
			if (st_hwait_ctl[5] || (st_mwait_ctl[7] && mrspv_ctl)) begin
				st_resp_ctl <= 8'hFF;
			end else if (st_resp_ctl[1]) begin
				st_resp_ctl <= 8'd0;
			end
			if (take_s[3])
				st_mreq_ctl <= {5{!take_hit_2}};
			else if (st_mreq_ctl[4] && m_req_ready)
				st_mreq_ctl <= 5'd0;
			if (st_mreq_ctl[0]) begin
				st_mreq_cap <= 15'h7FFF;
				if (m_req_ready)
					st_mwait_ctl <= 8'hFF;
			end else begin
				st_mreq_cap <= 15'd0;
			end
			if (!take_s[1] && !st_hwait_ctl[6] && st_mwait_ctl[7] && mrspv_ctl)
				st_mwait_ctl <= 8'd0;
			case (st)
			IDLE: if (take_s[2]) begin
				r_write <= u_req_write;
				r_error <= 1'b0;
				r_hit <= !u_req_write && u_hit;
				if (!u_req_write && u_hit)
					st <= HIT_WAIT;
				else
					st <= MREQ;
			end
			HIT_WAIT:
				st <= RESP;
			MREQ: if (m_req_ready) begin
				st <= MWAIT;
				st_mwait_v <= {V_SL{1'b1}};
			end
			MWAIT: if (mrspv_ctl) begin
				r_error <= m_rsp_error;
				st <= RESP;
				st_mwait_v <= {V_SL{1'b0}};
			end
			default:
				st <= IDLE;
			endcase
		end
	end

	assign u_req_ready = st == IDLE;
	assign u_rsp_valid = st == RESP;
	assign u_rsp_write = r_write;
	assign u_rsp_tag = q_tag;
	assign u_rsp_error = r_error;
	assign m_req_valid = st == MREQ;
	assign m_req_write = q_write;
	assign m_req_line = q_line_mreq;
	assign m_req_be = q_be;
	assign m_req_wdata = q_wdata;
	assign m_req_tag = q_tag;

	wire unused_ok = &{1'b0, m_rsp_write, m_rsp_tag};
endmodule

`default_nettype wire
