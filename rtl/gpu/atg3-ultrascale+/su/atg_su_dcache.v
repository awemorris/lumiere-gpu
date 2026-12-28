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
	input wire m_rsp_error,
	input wire m_rsp_nocache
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
	localparam BE_HALF = LINE_BYTES / 2;
	localparam N_TEQ = (TW + 2) / 3;

	wire rst_p = !rst_n;
	reg [2:0] st;
	(* shreg_extract = "no" *) reg [7:0] st_idle_rep;
	(* shreg_extract = "no" *) reg [7:0] st_hwait_rep;
	(* shreg_extract = "no" *) reg [7:0] st_mwait_rd_rep;
	reg [NL-1:0] valid;
	reg [TW0-1:0] tags_0 [0:NL-1];
	reg [TW1-1:0] tags_1 [0:NL-1];
	reg [TW2-1:0] tags_2 [0:NL-1];
	reg [TW3-1:0] tags_3 [0:NL-1];
	(* ram_style = "block" *) reg [LB_HALF-1:0] data_lo [0:NL-1];
	(* ram_style = "block" *) reg [LB_HALF-1:0] data_hi [0:NL-1];
	/* The request in progress. */
	reg q_write, q_drop;
	(* shreg_extract = "no" *) reg [LA_LO-1:0] q_line_lo;
	(* shreg_extract = "no" *) reg [LA_HI-1:0] q_line_hi;
	wire [LA_W-1:0] q_line = {q_line_hi, q_line_lo};
	wire [IW-1:0] q_idx = q_line[IW-1:0];
	reg [IW-1:0] q_idx_d_lo, q_idx_d_hi;
	(* shreg_extract = "no" *) reg [LINE_BYTES-1:0] q_be_r;
	(* shreg_extract = "no" *) reg [LB-1:0] buf_data;
	reg [7:0] q_tag;
	/* The response. */
	reg r_write, r_error;

	wire [IW-1:0] u_idx = u_req_line[IW-1:0];
	wire [TW-1:0] u_tag_rd = {tags_3[u_idx], tags_2[u_idx], tags_1[u_idx], tags_0[u_idx]};
	wire [TW-1:0] u_tag_in = u_req_line[LA_W-1:IW];
	wire [TW-1:0] q_tag_rd = {tags_3[q_idx], tags_2[q_idx], tags_1[q_idx], tags_0[q_idx]};
	wire [TW-1:0] q_tag_in = q_line[LA_W-1:IW];

	/* Pure-LUT 3-bit chunk tag comparators (0 CARRY4s, 2 LUT levels) */
	wire [N_TEQ-1:0] u_teq_g;
	wire [N_TEQ-1:0] q_teq_g;
	genvar gteq;
	generate
		for (gteq = 0; gteq < N_TEQ; gteq = gteq + 1) begin : g_teq
			localparam TB = gteq * 3;
			localparam TW_C = (TB + 3 <= TW) ? 3 : (TW - TB);
			assign u_teq_g[gteq] = (u_tag_rd[TB +: TW_C] == u_tag_in[TB +: TW_C]);
			assign q_teq_g[gteq] = (q_tag_rd[TB +: TW_C] == q_tag_in[TB +: TW_C]);
		end
	endgenerate
	wire u_hit_lo = valid[u_idx] && (&u_teq_g[N_TEQ/2-1:0]);
	wire u_hit_hi = &u_teq_g[N_TEQ-1:N_TEQ/2];
	wire u_hit = u_hit_lo && u_hit_hi;
	wire q_hit_lo = valid[q_idx] && (&q_teq_g[N_TEQ/2-1:0]);
	wire q_hit_hi = &q_teq_g[N_TEQ-1:N_TEQ/2];
	wire q_hit = q_hit_lo && q_hit_hi;

	wire take = (st == IDLE) && u_req_valid;

	/* Synchronous BRAM read. */
	reg [LB_HALF-1:0] d_q_lo, d_q_hi;
	always @(posedge clk)
		if (take)
			d_q_lo <= data_lo[u_idx];
	always @(posedge clk)
		if (take)
			d_q_hi <= data_hi[u_idx];
	wire [LB-1:0] dq_bus = {d_q_hi, d_q_lo};

	/* Unified line buffer: holds write data (IDLE..RESP), read-hit data (HIT_WAIT->RESP), or fill data (MWAIT->RESP). */
	genvar gsl;
	generate
		for (gsl = 0; gsl < 8; gsl = gsl + 1) begin : g_dc_sl
			localparam integer SL_BITS = LB / 8;
			localparam integer SL_BE   = LINE_BYTES / 8;
			wire ce_buf = st_idle_rep[gsl] || st_hwait_rep[gsl] || st_mwait_rd_rep[gsl];
			wire [SL_BITS-1:0] buf_next =
				st_idle_rep[gsl]  ? u_req_wdata[gsl*SL_BITS +: SL_BITS] :
				st_hwait_rep[gsl] ? dq_bus[gsl*SL_BITS +: SL_BITS] :
				                    m_rsp_rdata[gsl*SL_BITS +: SL_BITS];
			always @(posedge clk) begin
				if (ce_buf)
					buf_data[gsl*SL_BITS +: SL_BITS] <= buf_next;
				if (st_idle_rep[gsl])
					q_be_r[gsl*SL_BE +: SL_BE] <= u_req_be[gsl*SL_BE +: SL_BE];
			end
		end
	endgenerate
	assign u_rsp_rdata = buf_data;

	reg wr_tag_pend;
	reg [BE_HALF-1:0] wr_be_lo, wr_be_hi;
	wire wr_tag_next  = (st == MWAIT) && m_rsp_valid && !m_rsp_error && !m_rsp_nocache && !q_drop && !inv && !q_write;
	wire wr_data_next = (st == MWAIT) && m_rsp_valid && !m_rsp_error && !q_drop && !inv && ((!q_write && !m_rsp_nocache) || (q_write && q_hit));
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			wr_tag_pend <= 1'b0;
			wr_be_lo    <= {BE_HALF{1'b0}};
			wr_be_hi    <= {BE_HALF{1'b0}};
		end else begin
			wr_tag_pend <= wr_tag_next;
			if (wr_data_next) begin
				wr_be_lo <= q_write ? q_be_r[BE_HALF-1:0] : {BE_HALF{1'b1}};
				wr_be_hi <= q_write ? q_be_r[LINE_BYTES-1:BE_HALF] : {BE_HALF{1'b1}};
			end else begin
				wr_be_lo <= {BE_HALF{1'b0}};
				wr_be_hi <= {BE_HALF{1'b0}};
			end
		end
	end
	always @(posedge clk) begin
		if (wr_tag_pend) begin
			tags_0[q_idx] <= q_line[IW +: TW0];
			tags_1[q_idx] <= q_line[IW + TW0 +: TW1];
			tags_2[q_idx] <= q_line[IW + TW0 + TW1 +: TW2];
			tags_3[q_idx] <= q_line[IW + TW0 + TW1 + TW2 +: TW3];
		end
	end
	/* Byte-write-enabled block RAM update (full line on fill, q_be on write hit). */
	integer bi;
	always @(posedge clk) begin
		for (bi = 0; bi < BE_HALF; bi = bi + 1)
			if (wr_be_lo[bi])
				data_lo[q_idx_d_lo][bi*8 +: 8] <= buf_data[bi*8 +: 8];
	end
	integer bh;
	always @(posedge clk) begin
		for (bh = 0; bh < BE_HALF; bh = bh + 1)
			if (wr_be_hi[bh])
				data_hi[q_idx_d_hi][bh*8 +: 8] <= buf_data[LB_HALF + bh*8 +: 8];
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st              <= IDLE;
			st_idle_rep     <= 8'hFF;
			st_hwait_rep    <= 8'd0;
			st_mwait_rd_rep <= 8'd0;
			valid           <= {NL{1'b0}};
			q_drop          <= 1'b0;
			r_write         <= 1'b0;
			r_error         <= 1'b0;
			q_line_lo       <= {LA_LO{1'b0}};
			q_line_hi       <= {LA_HI{1'b0}};
			q_write         <= 1'b0;
			q_tag           <= 8'd0;
			q_idx_d_lo      <= {IW{1'b0}};
			q_idx_d_hi      <= {IW{1'b0}};
		end else begin
			if (inv)
				valid <= {NL{1'b0}};
			else if ((st == MWAIT) && m_rsp_valid && !m_rsp_error && !m_rsp_nocache && !q_drop && !q_write)
				valid[q_idx] <= 1'b1;

			if (take)
				q_drop <= 1'b0;
			else if (inv)
				q_drop <= 1'b1;

			case (st)
			IDLE: if (take) begin
				q_line_lo    <= u_req_line[LA_LO-1:0];
				q_line_hi    <= u_req_line[LA_W-1:LA_LO];
				q_idx_d_lo   <= u_idx;
				q_idx_d_hi   <= u_idx;
				q_write      <= u_req_write;
				q_tag        <= u_req_tag;
				r_write      <= u_req_write;
				r_error      <= 1'b0;
				st_idle_rep  <= 8'd0;
				st_hwait_rep <= {8{!u_req_write && u_hit}};
				if (!u_req_write && u_hit)
					st <= HIT_WAIT;
				else
					st <= MREQ;
			end
			HIT_WAIT: begin
				st_hwait_rep <= 8'd0;
				st           <= RESP;
			end
			MREQ: if (m_req_ready) begin
				st              <= MWAIT;
				st_mwait_rd_rep <= {8{!q_write}};
			end
			MWAIT: if (m_rsp_valid) begin
				r_error         <= m_rsp_error;
				st_mwait_rd_rep <= 8'd0;
				st              <= RESP;
			end
			default: begin
				st_idle_rep <= 8'hFF;
				st          <= IDLE;
			end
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
	assign m_req_line = q_line;
	assign m_req_be = q_be_r;
	assign m_req_wdata = buf_data;
	assign m_req_tag = q_tag;

	wire unused_ok = &{1'b0, m_rsp_write, m_rsp_tag};
endmodule

`default_nettype wire
