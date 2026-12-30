/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_atom_root_tb: atg_mc_atom_root in a stream of requests, with
 * 32-byte and with 64-byte lines.  Above it a driver offers atomics (all 16
 * operations) and plain reads and writes of other lines; below it a small
 * memory takes requests with random ready, serves them in the order taken
 * and answers after a random delay, with random errors.  The words the
 * atomics use have a shadow copy.  Checked:
 *   - plain requests go through unchanged in the same cycle, also while an
 *     atomic runs;
 *   - a request shown below and not taken is shown again, unchanged;
 *   - an atomic is taken out of the stream, then one read and one write of
 *     its line (the word's byte enables, the new word) go down with its
 *     user bits; no write after a read error;
 *   - the next atomic waits for the one that runs;
 *   - one response per request with its user bits: the write's response
 *     with the old value in the low 32 bits for an atomic, the read's when
 *     it failed; busy while an atomic runs;
 *   - memory equals the shadow at the end.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_atom_root_chk #(
	parameter LINE_BYTES = 32,
	parameter SEED = 1
) (
	input wire clk,
	output reg done,
	output reg [31:0] errs
);
	localparam LA_W = 8;
	localparam LB = LINE_BYTES * 8;
	localparam WPL = LINE_BYTES / 4;
	localparam WW = (LINE_BYTES == 32) ? 3 : 4;
	localparam UW = 32;
	localparam [7:0] ATOM_CLIENT = 8'd5;
	localparam NATOM_LINES = 3;	/* lines 0..2 are the atomics' */
	localparam NLINES = 8;
	localparam NREQ = 3000;
	localparam QD = 64;

	reg rst_n = 1'b0;
	reg i_valid = 1'b0, i_write = 1'b0, i_nc = 1'b0;
	reg [LA_W-1:0] i_line = 0;
	reg [LINE_BYTES-1:0] i_be = 0;
	reg [LB-1:0] i_wdata = 0;
	reg [UW-1:0] i_user = 0;
	reg o_ready = 1'b0;
	reg r_valid = 1'b0, r_write = 1'b0, r_error = 1'b0;
	reg [UW-1:0] r_user = 0;
	reg [LB-1:0] r_rdata = 0;

	wire busy, i_ready, o_valid, o_write, o_nc, p_valid;
	wire [LA_W-1:0] o_line;
	wire [LINE_BYTES-1:0] o_be;
	wire [LB-1:0] o_wdata;
	wire [UW-1:0] o_user;
	wire [31:0] p_rdata_lo;

	atg_mc_atom_root #(
		.LA_W(LA_W), .LINE_BYTES(LINE_BYTES), .UW(UW), .ATOM_CLIENT(ATOM_CLIENT)
	) dut (
		.clk(clk), .rst_n(rst_n), .busy(busy),
		.i_valid(i_valid), .i_ready(i_ready), .i_write(i_write), .i_line(i_line),
		.i_be(i_be), .i_wdata(i_wdata), .i_nc(i_nc), .i_user(i_user),
		.o_valid(o_valid), .o_ready(o_ready), .o_write(o_write), .o_line(o_line),
		.o_be(o_be), .o_wdata(o_wdata), .o_nc(o_nc), .o_user(o_user),
		.r_valid(r_valid), .r_write(r_write), .r_user(r_user), .r_rdata(r_rdata),
		.r_error(r_error), .p_valid(p_valid), .p_rdata_lo(p_rdata_lo)
	);

	/* The reference operations (the reference model gsi1model's atom). */
	function [31:0] atom_ref;
		input [3:0] op;
		input [31:0] old, a, b;
		case (op)
		4'd0: atom_ref = old & a;
		4'd1: atom_ref = old | a;
		4'd2: atom_ref = old ^ a;
		4'd3: atom_ref = a;
		4'd4: atom_ref = old + a;
		4'd5: atom_ref = old - a;
		4'd6: atom_ref = $signed(old) > $signed(a) ? old : a;
		4'd7: atom_ref = $signed(old) < $signed(a) ? old : a;
		4'd8: atom_ref = old > a ? old : a;
		4'd9: atom_ref = old < a ? old : a;
		4'd10: atom_ref = old == b ? a : old;
		default: atom_ref = old;
		endcase
	endfunction

	/* An operand: edge values or random. */
	function [31:0] operand;
		input [31:0] r;
		input [31:0] s;
		case (r[2:0])
		3'd0: operand = 32'd0;
		3'd1: operand = 32'd1;
		3'd2: operand = 32'hFFFFFFFF;
		3'd3: operand = 32'h7FFFFFFF;
		3'd4: operand = 32'h80000000;
		default: operand = s;
		endcase
	endfunction

	integer seed, sd, sm;
	integer i, b, now;
	reg [15:0] seqno;

	/* The memory below, one word per (line, word). */
	reg [31:0] mem [0:NLINES*WPL-1];
	reg [31:0] shadow [0:NATOM_LINES*WPL-1];
	reg q_write [0:QD-1];
	reg [UW-1:0] q_user [0:QD-1];
	reg [LB-1:0] q_data [0:QD-1];
	reg q_err [0:QD-1];
	integer q_due [0:QD-1];
	integer q_head, q_tail;

	/* The request being driven: whether it is an atomic, and its fields. */
	reg d_atom = 1'b0, d_taken = 1'b0;
	reg stop = 1'b0;	/* no new requests */
	reg [3:0] d_op = 0;
	reg [31:0] d_a = 0, d_bv = 0;
	integer d_word = 0;

	function is_atom_req;
		input write;
		input [UW-1:0] user;
		is_atom_req = write && user[7] && user[15:8] == ATOM_CLIENT;
	endfunction

	always @(negedge clk) if (rst_n) begin
		if (!i_valid || d_taken) begin
			i_valid = !stop && $unsigned($random(sd)) % 3 != 0;
			seqno = seqno + 1;
			i_nc = $random(sd);
			for (i = 0; i < LINE_BYTES; i = i + 1) begin
				i_be[i] = $random(sd);
				i_wdata[i*8 +: 8] = $random(sd);
			end
			d_atom = $unsigned($random(sd)) % 3 == 0;
			if (d_atom) begin
				i_write = 1'b1;
				i_line = $unsigned($random(sd)) % NATOM_LINES;
				d_word = $unsigned($random(sd)) % WPL;
				d_op = $random(sd);
				d_a = operand($random(sd), $random(sd));
				d_bv = (d_op == 4'd10 && $unsigned($random(sd)) % 2 == 0) ?
					shadow[i_line * WPL + d_word] : operand($random(sd), $random(sd));
				i_wdata[31:0] = d_a;
				i_wdata[63:32] = d_bv;
				i_wdata[67:64] = d_op;
				i_wdata[71:68] = d_word;
				i_be = 0;
				i_be[d_word*4 +: 4] = 4'hF;
				i_user = {seqno, ATOM_CLIENT, 1'b1, 7'h0};
				i_user[6:0] = $random(sd);
			end else begin
				i_write = $random(sd);
				i_line = NATOM_LINES + $unsigned($random(sd)) % (NLINES - NATOM_LINES);
				/* the atomics' client with tag bit 7 clear, and other
				 * clients with any tag, pass */
				i_user = {seqno, ATOM_CLIENT, 1'b0, 7'h0};
				i_user[7:0] = $random(sd);
				if ($random(sd) & 1) begin
					i_user[15:8] = $unsigned($random(sd)) % 4;
				end else begin
					i_user[7] = 1'b0;
				end
			end
		end
	end

	always @(negedge clk) begin
		r_valid = 1'b0;
		r_write = $random(sm);
		r_user = $random(sm);
		for (i = 0; i < WPL; i = i + 1)
			r_rdata[i*32 +: 32] = $random(sm);
		r_error = $random(sm);
		if (rst_n && q_head != q_tail && q_due[q_head % QD] <= now) begin
			r_valid = 1'b1;
			r_write = q_write[q_head % QD];
			r_user = q_user[q_head % QD];
			r_error = q_err[q_head % QD];
			if (!q_write[q_head % QD])
				r_rdata = q_data[q_head % QD];
		end
		o_ready = (q_tail - q_head) < (QD - 2) && $unsigned($random(sm)) % 3 != 0;
	end

	/* The reference. */
	reg running, a_read, a_wrote, a_rerr, a_werr;
	reg [UW-1:0] a_user;
	reg [LA_W-1:0] a_line;
	reg [3:0] a_op;
	reg [31:0] a_a, a_b, a_old;
	integer a_word;
	reg p_hold, p_write_h, p_nc_h;
	reg [LA_W-1:0] p_line_h;
	reg [LINE_BYTES-1:0] p_be_h;
	reg [LB-1:0] p_wdata_h;
	reg [UW-1:0] p_user_h;
	reg [65535:0] live;	/* by sequence number: taken, not answered */
	integer n_req, n_rsp, n_atom, n_plain, n_rerr, n_werr, n_wait, n_pass, n_held, n_cas;
	integer n_op [0:15];
	reg [31:0] newv;

	task err;
		input [511:0] what;
		begin
			$display("FAIL atg_mc_atom_root: %0s (L%0d, cycle %0d)", what, LINE_BYTES, now);
			errs = errs + 1;
		end
	endtask

	always @(posedge clk) begin
		now = now + 1;
		d_taken = i_valid && i_ready;
		if (rst_n) begin
			if (p_hold && (o_valid !== 1'b1 || o_write !== p_write_h || o_line !== p_line_h ||
					o_be !== p_be_h || o_wdata !== p_wdata_h || o_user !== p_user_h ||
					o_nc !== p_nc_h))
				err("a waiting request changed");
			p_hold = o_valid && !o_ready;
			p_write_h = o_write;
			p_line_h = o_line;
			p_be_h = o_be;
			p_wdata_h = o_wdata;
			p_user_h = o_user;
			p_nc_h = o_nc;
			if (p_hold)
				n_held = n_held + 1;

			if (busy !== running)
				err("busy");
			if (i_valid && is_atom_req(i_write, i_user) && running && i_ready !== 1'b0)
				err("a second atomic taken");
			if (i_valid && is_atom_req(i_write, i_user) && running)
				n_wait = n_wait + 1;
			if (i_valid && i_ready && !is_atom_req(i_write, i_user) &&
					!(o_valid && o_ready && o_write === i_write && o_line === i_line &&
					o_be === i_be && o_wdata === i_wdata && o_user === i_user && o_nc === i_nc))
				err("a plain request did not go through unchanged");

			/* requests going down */
			if (o_valid && o_ready) begin
				if (o_user === i_user && i_valid && i_ready && !is_atom_req(i_write, i_user)) begin
					n_plain = n_plain + 1;
					if (running)
						n_pass = n_pass + 1;
					q_write[q_tail % QD] = o_write;
					q_user[q_tail % QD] = o_user;
					q_err[q_tail % QD] = 1'b0;
					for (i = 0; i < WPL; i = i + 1)
						q_data[q_tail % QD][i*32 +: 32] = mem[o_line * WPL + i];
					if (o_write)
						for (i = 0; i < LINE_BYTES; i = i + 1)
							if (o_be[i])
								mem[o_line * WPL + i / 4][(i % 4) * 8 +: 8] = o_wdata[i*8 +: 8];
				end else begin
					if (!running || o_user !== a_user || o_line !== a_line)
						err("an unknown request");
					q_write[q_tail % QD] = o_write;
					q_user[q_tail % QD] = o_user;
					if (!o_write) begin
						if (a_read)
							err("a second read");
						a_read = 1'b1;
						a_rerr = $unsigned($random(seed)) % 12 == 0;
						q_err[q_tail % QD] = a_rerr;
						for (i = 0; i < WPL; i = i + 1)
							q_data[q_tail % QD][i*32 +: 32] = mem[o_line * WPL + i];
						a_old = mem[a_line * WPL + a_word];
						if (a_old !== shadow[a_line * WPL + a_word])
							err("memory differs from the shadow");
					end else begin
						if (!a_read || a_wrote || a_rerr)
							err("a write out of turn");
						a_wrote = 1'b1;
						a_werr = $unsigned($random(seed)) % 12 == 0;
						q_err[q_tail % QD] = a_werr;
						newv = atom_ref(a_op, a_old, a_a, a_b);
						if (o_be !== (({{(LINE_BYTES-4){1'b0}}, 4'hF}) << (a_word * 4)) ||
								o_wdata[a_word*32 +: 32] !== newv)
							err("the write's word");
						if (!a_werr) begin
							for (i = 0; i < LINE_BYTES; i = i + 1)
								if (o_be[i])
									mem[o_line * WPL + i / 4][(i % 4) * 8 +: 8] = o_wdata[i*8 +: 8];
							shadow[a_line * WPL + a_word] = newv;
							if (a_op == 4'd10 && a_old == a_b)
								n_cas = n_cas + 1;
						end
					end
				end
				q_due[q_tail % QD] = now + 1 + $unsigned($random(seed)) % 12;
				q_tail = q_tail + 1;
			end

			/* responses going up */
			if (r_valid) begin
				q_head = q_head + 1;
				if (running && r_user === a_user) begin
					if (!r_write && !r_error) begin
						if (p_valid !== 1'b0)
							err("the read's response went up");
					end else begin
						if (p_valid !== 1'b1)
							err("the atomic's response did not go up");
						if (r_write && p_rdata_lo !== a_old)
							err("old value");
						if (r_write && !a_wrote)
							err("a write response before the write");
						if (r_error) begin
							if (r_write)
								n_werr = n_werr + 1;
							else
								n_rerr = n_rerr + 1;
						end
						if (!live[a_user[31:16]])
							err("a second response");
						live[a_user[31:16]] = 1'b0;
						n_rsp = n_rsp + 1;
						running = 1'b0;
					end
				end else begin
					if (p_valid !== 1'b1 || p_rdata_lo !== r_rdata[31:0])
						err("a plain response");
					if (!live[r_user[31:16]])
						err("a response without a request");
					live[r_user[31:16]] = 1'b0;
					n_rsp = n_rsp + 1;
				end
			end else if (p_valid !== 1'b0) begin
				err("a response from nowhere");
			end

			/* requests taken from above */
			if (i_valid && i_ready) begin
				n_req = n_req + 1;
				if (live[i_user[31:16]])
					err("sequence number in use");
				live[i_user[31:16]] = 1'b1;
				if (is_atom_req(i_write, i_user)) begin
					if (o_valid)
						err("an atomic went down as it was taken");
					running = 1'b1;
					a_read = 1'b0;
					a_wrote = 1'b0;
					a_rerr = 1'b0;
					a_werr = 1'b0;
					a_user = i_user;
					a_line = i_line;
					a_word = d_word;
					a_op = d_op;
					a_a = d_a;
					a_b = d_bv;
					n_atom = n_atom + 1;
					n_op[d_op] = n_op[d_op] + 1;
				end
			end
		end
	end

	initial begin
		done = 1'b0;
		errs = 0;
		now = 0;
		seqno = 0;
		q_head = 0;
		q_tail = 0;
		running = 1'b0;
		p_hold = 1'b0;
		live = 0;
		n_req = 0;
		n_rsp = 0;
		n_atom = 0;
		n_plain = 0;
		n_rerr = 0;
		n_werr = 0;
		n_wait = 0;
		n_pass = 0;
		n_held = 0;
		n_cas = 0;
		for (i = 0; i < 16; i = i + 1)
			n_op[i] = 0;
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		seed = seed * 16 + SEED;
		sd = seed + 3;
		sm = seed + 5;
		for (i = 0; i < NLINES * WPL; i = i + 1)
			mem[i] = operand($random(seed), $random(seed));
		for (i = 0; i < NATOM_LINES * WPL; i = i + 1)
			shadow[i] = mem[i];
		repeat (4) @(posedge clk);
		@(negedge clk);
		rst_n = 1'b1;
		wait (n_req >= NREQ);
		stop = 1'b1;
		repeat (300) @(posedge clk);
		if (running || n_rsp != n_req)
			err("requests without a response");
		for (i = 0; i < NATOM_LINES * WPL; i = i + 1)
			if (mem[i] !== shadow[i])
				err("final memory differs from the shadow");
		for (b = 0; b < 16; b = b + 1)
			if (n_op[b] < 10) begin
				$display("operation %0d only %0d times", b, n_op[b]);
				err("an operation hardly used");
			end
		if (n_atom < 400 || n_plain < 1000 || n_rerr < 10 || n_werr < 10 || n_wait < 100 ||
				n_pass < 200 || n_held < 200 || n_cas < 5) begin
			$display("atomics %0d, plain %0d, read errors %0d, write errors %0d, second waiting %0d, passed %0d, held %0d, cas %0d",
				n_atom, n_plain, n_rerr, n_werr, n_wait, n_pass, n_held, n_cas);
			err("too little of some case");
		end
		done = 1'b1;
	end
endmodule

module atg_mc_atom_root_tb;
	reg clk = 1'b0;
	always #5 clk = !clk;

	wire done32, done64;
	wire [31:0] errs32, errs64;
	atg_mc_atom_root_chk #(.LINE_BYTES(32), .SEED(1)) l32 (
		.clk(clk), .done(done32), .errs(errs32)
	);
	atg_mc_atom_root_chk #(.LINE_BYTES(64), .SEED(2)) l64 (
		.clk(clk), .done(done64), .errs(errs64)
	);

	initial begin
		wait (done32 && done64);
		if (errs32 + errs64 == 0) $display("PASS atg_mc_atom_root");
		$finish;
	end

	initial begin
		#20000000;
		$display("FAIL atg_mc_atom_root timeout");
		$finish;
	end
endmodule

`default_nettype wire
