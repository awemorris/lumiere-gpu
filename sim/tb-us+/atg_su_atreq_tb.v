/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_atreq_tb: atg_su_atreq with 32-byte and with 64-byte lines.  A
 * data cache driver and an atomic driver offer requests at random times and
 * hold them until taken; the memory side takes them with random ready and
 * answers in order after a random delay, with random old value and error.
 * Now and then sess_abort is raised for a few cycles.  Checked every cycle:
 *   - what goes out is the data cache's request (unchanged) or the atomic
 *     in the layout of the module's head (the upper bits of wdata are the
 *     data cache's), and only the side that goes out is taken;
 *   - a request shown to the memory and not taken is shown again, unchanged
 *     (of an atomic's wdata, the 72 bits it uses);
 *   - the data cache goes first unless the atomic was already shown;
 *   - at most one atomic is outstanding (at_ready 0 meanwhile), busy is 1
 *     exactly while one is, and the data cache's requests go on meanwhile;
 *   - responses are split by tag bit 7; an atomic answers with the old
 *     value and the error, unless sess_abort was seen while it ran.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_atreq_chk #(
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter SEED = 1
) (
	input wire clk,
	output reg done,
	output reg [31:0] errs
);
	localparam LA_W = 32 - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam NREQ = 2500;
	localparam QD = 64;

	reg rst_n = 1'b0;
	reg sess_abort = 1'b0;
	reg d_req_valid = 1'b0, d_req_write = 1'b0;
	reg [LA_W-1:0] d_req_line = 0;
	reg [LINE_BYTES-1:0] d_req_be = 0;
	reg [LB-1:0] d_req_wdata = 0;
	reg [7:0] d_req_tag = 0;
	reg at_valid = 1'b0;
	reg [3:0] at_op = 0;
	reg [29:0] at_addr = 0;
	reg [31:0] at_a = 0, at_b = 0;
	reg [1:0] at_stage = 0;
	reg m_req_ready = 1'b0;
	reg m_rsp_valid = 1'b0, m_rsp_error = 1'b0;
	reg [7:0] m_rsp_tag = 0;
	reg [31:0] m_rsp_old = 0;

	wire busy, d_req_ready, d_rsp_valid, at_ready, at_rsp_valid, at_error;
	wire [31:0] at_old;
	wire m_req_valid, m_req_write;
	wire [LA_W-1:0] m_req_line;
	wire [LINE_BYTES-1:0] m_req_be;
	wire [LB-1:0] m_req_wdata;
	wire [7:0] m_req_tag;

	atg_su_atreq #(
		.ADDR_W(32), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort), .busy(busy),
		.d_req_valid(d_req_valid), .d_req_ready(d_req_ready), .d_req_write(d_req_write),
		.d_req_line(d_req_line), .d_req_be(d_req_be), .d_req_wdata(d_req_wdata),
		.d_req_tag(d_req_tag), .d_rsp_valid(d_rsp_valid),
		.at_valid(at_valid), .at_ready(at_ready), .at_op(at_op), .at_addr(at_addr),
		.at_a(at_a), .at_b(at_b), .at_stage(at_stage), .at_rsp_valid(at_rsp_valid),
		.at_old(at_old), .at_error(at_error),
		.m_req_valid(m_req_valid), .m_req_ready(m_req_ready), .m_req_write(m_req_write),
		.m_req_line(m_req_line), .m_req_be(m_req_be), .m_req_wdata(m_req_wdata),
		.m_req_tag(m_req_tag), .m_rsp_valid(m_rsp_valid), .m_rsp_tag(m_rsp_tag),
		.m_rsp_old(m_rsp_old), .m_rsp_error(m_rsp_error)
	);

	integer seed, sm, sa, sd;
	integer i;

	/* The memory side: a queue of the tags taken, answered in order. */
	reg [7:0] q_tag [0:QD-1];
	integer q_due [0:QD-1];
	integer q_head, q_tail, now;

	always @(negedge clk) begin
		m_rsp_valid = 1'b0;
		m_rsp_tag = $random(sm);
		m_rsp_old = $random(sm);
		m_rsp_error = $random(sm);
		if (rst_n && q_head != q_tail && q_due[q_head % QD] <= now) begin
			m_rsp_valid = 1'b1;
			m_rsp_tag = q_tag[q_head % QD];
			m_rsp_error = $unsigned($random(sm)) % 8 == 0;
		end
		m_req_ready = (q_tail - q_head) < (QD - 2) && $unsigned($random(sm)) % 3 != 0;
	end

	/* The data cache: a new request at random times, held until taken. */
	reg d_taken = 1'b0;
	always @(negedge clk) if (rst_n) begin
		if (!d_req_valid || d_taken) begin
			d_req_valid = $unsigned($random(sd)) % 3 == 0;
			d_req_write = $random(sd);
			d_req_line = $random(sd);
			for (i = 0; i < LINE_BYTES; i = i + 1) begin
				d_req_be[i] = $random(sd);
				d_req_wdata[i*8 +: 8] = $random(sd);
			end
			d_req_tag = {1'b0, 5'd0, 2'd0} | ($random(sd) & 8'h7F);
		end
	end

	/* The atomics: held until taken, as the LSU does; sometimes the next one
	 * is offered while the last still runs. */
	reg at_taken = 1'b0;
	always @(negedge clk) if (rst_n) begin
		if (!at_valid || at_taken) begin
			at_valid = $unsigned($random(sa)) % 4 == 0;
			at_op = $random(sa);
			at_addr = $random(sa);
			at_a = $random(sa);
			at_b = $random(sa);
			at_stage = $random(sa);
		end
	end

	/* sess_abort: a few cycles now and then. */
	integer abort_left = 0;
	always @(negedge clk) if (rst_n) begin
		if (abort_left > 0)
			abort_left = abort_left - 1;
		else if ($unsigned($random(seed)) % 97 == 0)
			abort_left = 1 + $unsigned($random(seed)) % 20;
		sess_abort = abort_left > 0;
	end

	/* The reference. */
	reg outst, sent, aborted;
	reg [3:0] e_op;
	reg [29:0] e_addr;
	reg [31:0] e_a, e_b;
	reg [1:0] e_stage;
	reg p_hold, p_write;
	reg [LA_W-1:0] p_line;
	reg [LINE_BYTES-1:0] p_be;
	reg [LB-1:0] p_wdata;
	reg [7:0] p_tag;
	reg at_shown;
	integer n_d, n_at, n_both, n_hold, n_abort, n_err, n_d_waiting, n_refused;
	reg [LB-1:0] e_wdata;
	reg [LINE_BYTES-1:0] e_be;
	integer widx;

	task err;
		input [511:0] what;
		begin
			$display("FAIL atg_su_atreq: %0s (L%0d, cycle %0d)", what, LINE_BYTES, now);
			errs = errs + 1;
		end
	endtask

	always @(posedge clk) begin
		now = now + 1;
		d_taken = d_req_valid && d_req_ready;
		at_taken = at_valid && at_ready;
		if (rst_n) begin
			/* held requests do not change */
			if (p_hold && (m_req_valid !== 1'b1 || m_req_write !== p_write ||
					m_req_line !== p_line || m_req_be !== p_be ||
					m_req_wdata[71:0] !== p_wdata[71:0] || m_req_tag !== p_tag ||
					(!p_tag[7] && m_req_wdata !== p_wdata)))
				err("a waiting request changed");
			p_hold = m_req_valid && !m_req_ready;
			p_write = m_req_write;
			p_line = m_req_line;
			p_be = m_req_be;
			p_wdata = m_req_wdata;
			p_tag = m_req_tag;
			if (p_hold)
				n_hold = n_hold + 1;

			if (busy !== outst)
				err("busy");
			if (outst && at_ready !== 1'b0)
				err("at_ready while an atomic runs");
			if (at_valid && outst)
				n_refused = n_refused + 1;

			if (m_req_valid && m_req_tag[7]) begin
				widx = e_addr % (LINE_BYTES / 4);
				e_be = 0;
				e_be[widx*4 +: 4] = 4'hF;
				e_wdata = d_req_wdata;
				e_wdata[31:0] = e_a;
				e_wdata[63:32] = e_b;
				e_wdata[67:64] = e_op;
				e_wdata[71:68] = widx;
				if (!outst || sent)
					err("an atomic goes out twice or from nowhere");
				if (m_req_write !== 1'b1 || m_req_line !== e_addr[29:LINE_SHIFT-2] ||
						m_req_be !== e_be || m_req_wdata !== e_wdata ||
						m_req_tag !== {1'b1, 5'd0, e_stage})
					err("the atomic's request");
				if (d_req_ready !== 1'b0)
					err("data cache taken while the atomic goes out");
				if (d_req_valid && !at_shown)
					err("the atomic overtook the data cache");
				if (d_req_valid)
					n_both = n_both + 1;
			end else if (m_req_valid) begin
				if (!d_req_valid || m_req_write !== d_req_write ||
						m_req_line !== d_req_line || m_req_be !== d_req_be ||
						m_req_wdata !== d_req_wdata || m_req_tag !== d_req_tag)
					err("the data cache's request");
				if (outst && !sent)
					n_both = n_both + 1;
			end else if (d_req_valid || (outst && !sent)) begin
				err("no request although one waits");
			end
			if (d_req_valid && d_req_ready && !(m_req_valid && m_req_ready && !m_req_tag[7]))
				err("data cache taken without going out");
			if (m_req_valid && m_req_ready && !m_req_tag[7] && !(d_req_valid && d_req_ready))
				err("data cache's request gone out without being taken");
			at_shown = m_req_valid && m_req_tag[7] && !m_req_ready;

			/* responses */
			if (d_rsp_valid !== (m_rsp_valid && !m_rsp_tag[7]))
				err("d_rsp_valid");
			if (sess_abort && outst)
				aborted = 1'b1;
			if (at_rsp_valid !== (m_rsp_valid && m_rsp_tag[7] && !aborted && !sess_abort))
				err("at_rsp_valid");
			if (at_rsp_valid && (at_old !== m_rsp_old || at_error !== m_rsp_error))
				err("old value or error");
			if (at_rsp_valid && at_error)
				n_err = n_err + 1;

			/* the memory side's bookkeeping */
			if (m_req_valid && m_req_ready) begin
				q_tag[q_tail % QD] = m_req_tag;
				q_due[q_tail % QD] = now + 1 + $unsigned($random(seed)) % 12;
				q_tail = q_tail + 1;
				if (m_req_tag[7]) begin
					sent = 1'b1;
				end else begin
					n_d = n_d + 1;
					if (outst && sent)
						n_d_waiting = n_d_waiting + 1;
				end
			end
			if (m_rsp_valid) begin
				q_head = q_head + 1;
				if (m_rsp_tag[7]) begin
					if (!outst)
						err("an atomic's response from nowhere");
					if (aborted || sess_abort)
						n_abort = n_abort + 1;
					outst = 1'b0;
					sent = 1'b0;
				end
			end
			if (at_valid && at_ready) begin
				e_op = at_op;
				e_addr = at_addr;
				e_a = at_a;
				e_b = at_b;
				e_stage = at_stage;
				outst = 1'b1;
				aborted = 1'b0;
				n_at = n_at + 1;
			end
		end
	end

	initial begin
		done = 1'b0;
		errs = 0;
		outst = 1'b0;
		sent = 1'b0;
		aborted = 1'b0;
		p_hold = 1'b0;
		at_shown = 1'b0;
		now = 0;
		q_head = 0;
		q_tail = 0;
		n_d = 0;
		n_at = 0;
		n_both = 0;
		n_hold = 0;
		n_abort = 0;
		n_err = 0;
		n_d_waiting = 0;
		n_refused = 0;
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		seed = seed * 16 + SEED;
		sm = seed + 3;
		sa = seed + 5;
		sd = seed + 7;
		repeat (4) @(posedge clk);
		@(negedge clk);
		rst_n = 1'b1;
		wait (n_at + n_d >= NREQ);
		repeat (200) @(posedge clk);
		if (n_at < 200 || n_d < 500 || n_both < 20 || n_hold < 100 || n_abort < 5 ||
				n_err < 5 || n_d_waiting < 20 || n_refused < 20) begin
			$display("atomics %0d, data cache %0d, both %0d, held %0d, aborted %0d, errors %0d, past a waiting atomic %0d, refused %0d",
				n_at, n_d, n_both, n_hold, n_abort, n_err, n_d_waiting, n_refused);
			err("too little of some case");
		end
		done = 1'b1;
	end
endmodule

module atg_su_atreq_tb;
	reg clk = 1'b0;
	always #5 clk = !clk;

	wire done32, done64;
	wire [31:0] errs32, errs64;
	atg_su_atreq_chk #(.LINE_BYTES(32), .LINE_SHIFT(5), .SEED(1)) l32 (
		.clk(clk), .done(done32), .errs(errs32)
	);
	atg_su_atreq_chk #(.LINE_BYTES(64), .LINE_SHIFT(6), .SEED(2)) l64 (
		.clk(clk), .done(done64), .errs(errs64)
	);

	initial begin
		wait (done32 && done64);
		if (errs32 + errs64 == 0) $display("PASS atg_su_atreq");
		$finish;
	end

	initial begin
		#20000000;
		$display("FAIL atg_su_atreq timeout");
		$finish;
	end
endmodule

`default_nettype wire
