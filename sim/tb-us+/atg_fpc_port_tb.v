/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fpc_port_tb: a VF that only reads and a ROP that reads and writes
 * behind atg_fpc_port, and a memory that takes requests at random and
 * answers them out of order.  Checks that every accepted request comes
 * out once, in order for its requester, with its own fields (bit 6 of the
 * tag set on the ROP's); that the two take turns when both ask; that a
 * lone requester is taken every cycle; that two requests fill the port
 * when the memory takes none; and that each response reaches its
 * requester in the same cycle with bit 6 cleared.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_fpc_port_tb;
	localparam AW = 32;
	localparam LINE_BYTES = 64;
	localparam LINE_SHIFT = 6;
	localparam LA = AW - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam SW = 16;
	localparam NREQ = 6000;		/* requests of each requester */

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg v_valid = 1'b0;
	wire v_ready;
	reg [LA-1:0] v_line = 0;
	reg [7:0] v_tag = 0;
	reg [SW-1:0] v_side = 0;
	reg r_valid = 1'b0;
	wire r_ready;
	reg r_write = 1'b0;
	reg [LA-1:0] r_line = 0;
	reg [LINE_BYTES-1:0] r_be = 0;
	reg [LB-1:0] r_wdata = 0;
	reg [7:0] r_tag = 0;
	reg [SW-1:0] r_side = 0;
	wire v_rsp_valid, r_rsp_valid;
	wire [7:0] rsp_tag;
	wire busy;
	wire m_valid;
	reg m_ready = 1'b0;
	wire m_write;
	wire [LA-1:0] m_line;
	wire [LINE_BYTES-1:0] m_be;
	wire [LB-1:0] m_wdata;
	wire [7:0] m_tag;
	wire [SW-1:0] m_side;
	reg m_rsp_valid = 1'b0;
	reg [7:0] m_rsp_tag = 0;

	atg_fpc_port #(.ADDR_W(AW), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .SW(SW)) dut (
		.clk(clk), .rst_n(rst_n), .busy(busy),
		.v_req_valid(v_valid), .v_req_ready(v_ready), .v_req_line(v_line),
		.v_req_tag(v_tag), .v_req_side(v_side), .v_rsp_valid(v_rsp_valid),
		.r_req_valid(r_valid), .r_req_ready(r_ready), .r_req_write(r_write),
		.r_req_line(r_line), .r_req_be(r_be), .r_req_wdata(r_wdata), .r_req_tag(r_tag),
		.r_req_side(r_side), .r_rsp_valid(r_rsp_valid), .rsp_tag(rsp_tag),
		.m_req_valid(m_valid), .m_req_ready(m_ready), .m_req_write(m_write),
		.m_req_line(m_line), .m_req_be(m_be), .m_req_wdata(m_wdata), .m_req_tag(m_tag),
		.m_req_side(m_side), .m_rsp_valid(m_rsp_valid), .m_rsp_tag(m_rsp_tag)
	);

	integer errors = 0;
	integer seed = 11;

	/* What each requester offered, by its acceptance order. */
	reg [LA-1:0] e_vline [0:NREQ-1];
	reg [7:0] e_vtag [0:NREQ-1];
	reg [SW-1:0] e_vside [0:NREQ-1];
	reg e_rwrite [0:NREQ-1];
	reg [LA-1:0] e_rline [0:NREQ-1];
	reg [LINE_BYTES-1:0] e_rbe [0:NREQ-1];
	reg [LB-1:0] e_rwdata [0:NREQ-1];
	reg [7:0] e_rtag [0:NREQ-1];
	reg [SW-1:0] e_rside [0:NREQ-1];
	integer v_acc = 0, r_acc = 0;	/* accepted by the port */
	integer v_out = 0, r_out = 0;	/* seen on the memory side */

	/* The memory's outstanding tags (bit 6 as sent), answered in any order. */
	reg [7:0] q_tag [0:255];
	integer q_n = 0;

	/* Acceptances by source, in order, for the turns. */
	reg last_src_r = 1'b0;
	reg have_last = 1'b0;
	reg alt_check = 1'b0;

	task bad;
		input [8*64-1:0] what;
		begin
			errors = errors + 1;
			if (errors < 20)
				$display("FAIL atg_fpc_port: %0s (time %0t)", what, $time);
		end
	endtask

	task new_v;
		begin
			v_line = $random(seed);
			v_tag = $random(seed) & 8'hBF;	/* bit 6 is 0 */
			v_side = $random(seed);
			v_valid = 1'b1;
		end
	endtask

	task new_r;
		integer i;
		begin
			r_write = $random(seed);
			r_line = $random(seed);
			r_be = {$random(seed), $random(seed)};
			for (i = 0; i < LB / 32; i = i + 1)
				r_wdata[i*32 +: 32] = $random(seed);
			r_tag = $random(seed) & 8'hBF;
			r_side = $random(seed);
			r_valid = 1'b1;
		end
	endtask

	/* The port's side of a cycle, at the rising edge. */
	reg v_hs, r_hs, m_hs;
	always @(posedge clk) begin
		v_hs = rst_n && v_valid && v_ready;
		r_hs = rst_n && r_valid && r_ready;
		m_hs = rst_n && m_valid && m_ready;
		if (v_hs && r_hs)
			bad("both accepted in one cycle");
		if (v_hs) begin
			e_vline[v_acc] = v_line;
			e_vtag[v_acc] = v_tag;
			e_vside[v_acc] = v_side;
			v_acc = v_acc + 1;
		end
		if (r_hs) begin
			e_rwrite[r_acc] = r_write;
			e_rline[r_acc] = r_line;
			e_rbe[r_acc] = r_be;
			e_rwdata[r_acc] = r_wdata;
			e_rtag[r_acc] = r_tag;
			e_rside[r_acc] = r_side;
			r_acc = r_acc + 1;
		end
		if (alt_check && (v_hs || r_hs)) begin
			if (have_last && last_src_r == r_hs)
				bad("the same requester twice while both ask");
			have_last = 1'b1;
			last_src_r = r_hs;
		end
		if (m_hs) begin
			if (!m_tag[6]) begin
				if (v_out >= v_acc)
					bad("a VF request nobody offered");
				else if (m_write !== 1'b0 || m_line !== e_vline[v_out] || m_tag !== e_vtag[v_out] ||
				    m_side !== e_vside[v_out])
					bad("VF request fields");
				v_out = v_out + 1;
			end else begin
				if (r_out >= r_acc)
					bad("a ROP request nobody offered");
				else if (m_write !== e_rwrite[r_out] || m_line !== e_rline[r_out] ||
				    m_be !== e_rbe[r_out] || m_wdata !== e_rwdata[r_out] ||
				    m_tag !== (e_rtag[r_out] | 8'h40) || m_side !== e_rside[r_out])
					bad("ROP request fields");
				r_out = r_out + 1;
			end
			q_tag[q_n] = m_tag;
			q_n = q_n + 1;
		end
		if (m_rsp_valid) begin
			if (v_rsp_valid !== !m_rsp_tag[6] || r_rsp_valid !== m_rsp_tag[6])
				bad("response to the wrong requester");
			if (rsp_tag !== {m_rsp_tag[7], 1'b0, m_rsp_tag[5:0]})
				bad("response tag");
		end else if (v_rsp_valid || r_rsp_valid) begin
			bad("response without one from the memory");
		end
		if (rst_n && busy !== m_valid)
			bad("busy");
	end

	/*
	 * Drives the two requesters and the memory for n cycles.  A request that
	 * was not taken stays as it is.  pv, pr, pm, ps: the chance in 16 of a
	 * new VF request, a new ROP request, the memory taking and a response.
	 */
	task run;
		input integer n;
		input integer pv;
		input integer pr;
		input integer pm;
		input integer ps;
		integer c, k;
		begin
			for (c = 0; c < n; c = c + 1) begin
				@(negedge clk);
				if (v_hs)
					v_valid = 1'b0;
				if (r_hs)
					r_valid = 1'b0;
				if (!v_valid && v_acc < NREQ && ($unsigned($random(seed)) % 16) < pv)
					new_v;
				if (!r_valid && r_acc < NREQ && ($unsigned($random(seed)) % 16) < pr)
					new_r;
				m_ready = ($unsigned($random(seed)) % 16) < pm;
				m_rsp_valid = 1'b0;
				if (q_n != 0 && ($unsigned($random(seed)) % 16) < ps) begin
					k = $unsigned($random(seed)) % q_n;
					m_rsp_tag = q_tag[k];
					m_rsp_valid = 1'b1;
					q_tag[k] = q_tag[q_n-1];
					q_n = q_n - 1;
				end
			end
		end
	endtask

	integer v0, r0;
	initial begin
		repeat (3) @(posedge clk);
		@(negedge clk);
		rst_n = 1'b1;

		/* random traffic, mixed valid and ready, responses out of order */
		run(6000, 9, 9, 10, 10);
		run(1000, 16, 16, 4, 16);

		/* quiet down, then a lone requester is taken every cycle */
		run(20, 0, 0, 16, 16);
		v0 = v_acc;
		run(200, 16, 0, 16, 16);
		if (v_acc - v0 < 199)
			bad("a lone VF is not taken every cycle");
		run(20, 0, 0, 16, 16);
		r0 = r_acc;
		run(200, 0, 16, 16, 16);
		if (r_acc - r0 < 199)
			bad("a lone ROP is not taken every cycle");

		/* both ask all the time: they take turns */
		run(20, 16, 16, 16, 16);
		have_last = 1'b0;
		alt_check = 1'b1;
		run(500, 16, 16, 16, 16);
		run(500, 16, 16, 8, 16);
		alt_check = 1'b0;

		/* the memory takes nothing: two requests wait in here */
		run(20, 0, 0, 16, 16);
		v0 = v_acc + r_acc;
		run(20, 16, 16, 0, 0);
		if (v_acc + r_acc - v0 != 2)
			bad("not two requests held while the memory takes none");
		if (v_ready !== 1'b0 || r_ready !== 1'b0 || busy !== 1'b1)
			bad("ready or busy while full");

		/* every accepted request comes out */
		run(200, 0, 0, 16, 16);
		if (v_out != v_acc || r_out != r_acc)
			bad("an accepted request did not come out");
		if (busy !== 1'b0 || q_n != 0)
			bad("not drained");
		if (v_acc < 1000 || r_acc < 1000)
			bad("too few requests");

		if (errors == 0)
			$display("PASS atg_fpc_port: %0d VF and %0d ROP requests", v_acc, r_acc);
		else
			$display("FAIL atg_fpc_port: %0d errors", errors);
		$finish;
	end

	initial begin
		#5000000;
		$display("FAIL atg_fpc_port: timeout");
		$finish;
	end
endmodule

`default_nettype wire
