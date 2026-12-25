/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_xcku5p_host_wr_norm_tb: Verifies atg_xcku5p_host_wr_norm for both
 * NARROW_OK=0 and NARROW_OK=1 against all XDMA s_axib / PCIe MWr invariants:
 * zero-beat prohibition, interior zero-gap prohibition (multi-DW), no
 * multi-beat narrow bursts, zero-strobe silent OKAY, AW/W skew, random
 * downstream backpressure, outstanding B ordering/IDs, worst-case BRESP
 * reduction, and byte-exact memory equivalence across fence, full-line,
 * sub-word, sparse, and random strobe patterns.
 *
 * sim-sources: boards/atg1-pcie-dgpu-xcku5p/lib/atg_xcku5p_host_wr_norm.v
 */

`timescale 1ns / 1ps
`default_nettype none

module wr_norm_bench #(
	parameter NARROW_OK = 0,
	parameter SEED = 1
) (
	input wire clk,
	input wire rst_n
);
	reg [3:0] s_awid = 0;
	reg [63:0] s_awaddr = 0;
	reg [7:0] s_awlen = 0;
	reg [2:0] s_awsize = 3'd6;
	reg [1:0] s_awburst = 2'b01;
	reg s_awvalid = 0;
	wire s_awready;

	reg [511:0] s_wdata = 0;
	reg [63:0] s_wstrb = 0;
	reg s_wlast = 1'b1;
	reg s_wvalid = 0;
	wire s_wready;

	wire [3:0] s_bid;
	wire [1:0] s_bresp;
	wire s_bvalid;
	reg s_bready = 1'b1;

	wire [3:0] m_awid;
	wire [63:0] m_awaddr;
	wire [3:0] m_awregion;
	wire [7:0] m_awlen;
	wire [2:0] m_awsize;
	wire [1:0] m_awburst;
	wire m_awvalid;
	reg m_awready = 0;

	wire [127:0] m_wdata;
	wire [15:0] m_wstrb;
	wire m_wlast;
	wire m_wvalid;
	reg m_wready = 0;

	reg [3:0] m_bid = 0;
	reg [1:0] m_bresp = 0;
	reg m_bvalid = 0;
	wire m_bready;

	atg_xcku5p_host_wr_norm #(.NARROW_OK(NARROW_OK)) dut (
		.clk(clk), .rst_n(rst_n),
		.s_awid(s_awid), .s_awaddr(s_awaddr), .s_awlen(s_awlen),
		.s_awsize(s_awsize), .s_awburst(s_awburst),
		.s_awcache(4'b0011), .s_awprot(3'd0),
		.s_awvalid(s_awvalid), .s_awready(s_awready),
		.s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wlast(s_wlast),
		.s_wvalid(s_wvalid), .s_wready(s_wready),
		.s_bid(s_bid), .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
		.m_awid(m_awid), .m_awaddr(m_awaddr), .m_awregion(m_awregion),
		.m_awlen(m_awlen), .m_awsize(m_awsize), .m_awburst(m_awburst),
		.m_awvalid(m_awvalid), .m_awready(m_awready),
		.m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
		.m_wvalid(m_wvalid), .m_wready(m_wready),
		.m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready)
	);

	integer seed = SEED;
	integer errors = 0;
	integer m_tx_count = 0;
	reg done = 0;

	/* 4 KiB shadow/actual byte memory */
	reg [7:0] ref_mem [0:4095];
	reg [7:0] dut_mem [0:4095];

	/* Downstream AXI slave model with protocol invariant checks */
	reg aw_q_v [0:31];
	reg [63:0] aw_q_addr [0:31];
	reg [7:0] aw_q_len [0:31];
	reg [2:0] aw_q_size [0:31];
	integer aw_h = 0, aw_t = 0;

	reg w_q_v [0:63];
	reg [127:0] w_q_data [0:63];
	reg [15:0] w_q_strb [0:63];
	reg w_q_last [0:63];
	integer w_h = 0, w_t = 0;

	reg [1:0] b_q_resp [0:127];
	integer b_h = 0, b_t = 0;
	reg [1:0] inj_resp_line [0:63];

	/* Expected upstream B responses */
	reg [3:0] exp_bid [0:255];
	reg [1:0] exp_bresp [0:255];
	integer eb_h = 0, eb_t = 0;

	function [1:0] worst_resp;
		input [1:0] a;
		input [1:0] b;
		begin
			if (a[1] && !b[1]) worst_resp = a;
			else if (!a[1] && b[1]) worst_resp = b;
			else if (a > b) worst_resp = a;
			else worst_resp = b;
		end
	endfunction

	reg [63:0] cur_burst_be;
	reg [63:0] cur_burst_addr;
	reg [7:0] cur_burst_len;
	reg [2:0] cur_burst_size;
	reg [7:0] beat_idx;
	reg [63:0] total_mask;
	integer bi, first_1, last_1, gap_seen;

	always @(posedge clk) begin
		if (!rst_n) begin
			m_awready <= 1'b0;
			m_wready  <= 1'b0;
			m_bvalid  <= 1'b0;
			m_bresp   <= 2'b00;
			m_bid     <= 4'd0;
			s_bready  <= 1'b1;
			aw_h = 0; aw_t = 0;
			w_h = 0; w_t = 0;
			b_h = 0; b_t = 0;
		end else begin
			m_awready <= ($random(seed) & 3) != 0;
			m_wready  <= ($random(seed) & 3) != 0;
			s_bready  <= ($random(seed) & 3) != 0;

			if (m_awvalid && m_awready) begin
				if (m_awburst !== 2'b01) begin
					errors = errors + 1;
					$display("FAIL NARROW=%0d: bad awburst %b", NARROW_OK, m_awburst);
				end
				if (m_awlen > 8'd0 && m_awsize !== 3'd4) begin
					errors = errors + 1;
					$display("FAIL NARROW=%0d: multi-beat narrow burst len=%0d size=%0d",
						NARROW_OK, m_awlen, m_awsize);
				end
				if (NARROW_OK == 0 && (m_awsize !== 3'd4 || m_awaddr[3:0] !== 4'd0)) begin
					errors = errors + 1;
					$display("FAIL NARROW=0: size=%0d addr=%h", m_awsize, m_awaddr);
				end
				if (NARROW_OK != 0 && m_awsize == 3'd3 && m_awaddr[2:0] !== 3'd0) begin
					errors = errors + 1;
					$display("FAIL NARROW=1: 8B unaligned addr=%h", m_awaddr);
				end
				if (NARROW_OK != 0 && m_awsize == 3'd2 && m_awaddr[1:0] !== 2'd0) begin
					errors = errors + 1;
					$display("FAIL NARROW=1: 4B unaligned addr=%h", m_awaddr);
				end
				aw_q_addr[aw_t % 32] = m_awaddr;
				aw_q_len[aw_t % 32]  = m_awlen;
				aw_q_size[aw_t % 32] = m_awsize;
				aw_q_v[aw_t % 32]    = 1'b1;
				aw_t = aw_t + 1;
				m_tx_count = m_tx_count + 1;
			end

			if (m_wvalid && m_wready) begin
				if (m_wstrb == 16'd0) begin
					errors = errors + 1;
					$display("FAIL NARROW=%0d: emitted zero WSTRB beat", NARROW_OK);
				end
				w_q_data[w_t % 64] = m_wdata;
				w_q_strb[w_t % 64] = m_wstrb;
				w_q_last[w_t % 64] = m_wlast;
				w_q_v[w_t % 64]    = 1'b1;
				w_t = w_t + 1;
			end

			/* Retire matching AW + beats and validate contiguous strobes across the burst */
			if (aw_h < aw_t) begin
				cur_burst_addr = aw_q_addr[aw_h % 32];
				cur_burst_len  = aw_q_len[aw_h % 32];
				cur_burst_size = aw_q_size[aw_h % 32];
				if (w_t - w_h >= cur_burst_len + 1) begin
					total_mask = 64'd0;
					for (beat_idx = 0; beat_idx <= cur_burst_len; beat_idx = beat_idx + 1) begin
						if (w_q_last[(w_h + beat_idx) % 64] !== (beat_idx == cur_burst_len)) begin
							errors = errors + 1;
							$display("FAIL NARROW=%0d: wlast mismatch beat %0d/%0d",
								NARROW_OK, beat_idx, cur_burst_len);
						end
						for (bi = 0; bi < 16; bi = bi + 1) begin
							if (w_q_strb[(w_h + beat_idx) % 64][bi]) begin
								dut_mem[(({cur_burst_addr[11:4], 4'b0000}) + beat_idx * 16 + bi) & 12'hFFF] =
									w_q_data[(w_h + beat_idx) % 64][bi*8 +: 8];
							end
						end
						if (cur_burst_len > 8'd0 && w_q_strb[(w_h + beat_idx) % 64] !== 16'hFFFF) begin
							errors = errors + 1;
							$display("FAIL NARROW=%0d: multi-beat has non-FFFF beat %0d wstrb=%h addr=%h len=%0d",
								NARROW_OK, beat_idx, w_q_strb[(w_h + beat_idx) % 64], cur_burst_addr, cur_burst_len);
						end
						if (NARROW_OK != 0 && cur_burst_len == 8'd0 && cur_burst_size == 3'd3) begin
							if ((cur_burst_addr[3] == 1'b0 && |w_q_strb[(w_h + beat_idx) % 64][15:8]) ||
							    (cur_burst_addr[3] == 1'b1 && |w_q_strb[(w_h + beat_idx) % 64][7:0])) begin
								errors = errors + 1;
								$display("FAIL NARROW=1: 8B beat exceeds half window addr=%h wstrb=%h",
									cur_burst_addr, w_q_strb[(w_h + beat_idx) % 64]);
							end
						end
						if (NARROW_OK != 0 && cur_burst_len == 8'd0 && cur_burst_size == 3'd2) begin
							if ((w_q_strb[(w_h + beat_idx) % 64] & ~(16'h000F << (cur_burst_addr[3:2] * 4))) != 16'd0) begin
								errors = errors + 1;
								$display("FAIL NARROW=1: 4B beat exceeds DW window addr=%h wstrb=%h",
									cur_burst_addr, w_q_strb[(w_h + beat_idx) % 64]);
							end
						end
						total_mask[beat_idx*16 +: 16] = w_q_strb[(w_h + beat_idx) % 64];
					end
					/* Strict contiguous byte strobe invariant across ALL transactions (zero byte gaps) */
					first_1 = -1;
					last_1  = -1;
					gap_seen = 0;
					for (bi = 0; bi < 64; bi = bi + 1) begin
						if (total_mask[bi]) begin
							if (first_1 < 0) first_1 = bi;
							last_1 = bi;
						end
					end
					if (first_1 >= 0) begin
						for (bi = first_1; bi <= last_1; bi = bi + 1) begin
							if (!total_mask[bi]) gap_seen = 1;
						end
						if (gap_seen) begin
							errors = errors + 1;
							$display("FAIL NARROW=%0d: byte gap in mask=%h addr=%h len=%0d size=%0d",
								NARROW_OK, total_mask, cur_burst_addr, cur_burst_len, cur_burst_size);
						end
					end
					aw_h = aw_h + 1;
					w_h  = w_h + cur_burst_len + 1;
					b_q_resp[b_t % 128] = inj_resp_line[cur_burst_addr[11:6]];
					b_t = b_t + 1;
				end
			end

			if (m_bvalid && m_bready)
				m_bvalid <= 1'b0;
			if (!m_bvalid && b_h < b_t && (($random(seed) & 1) == 0)) begin
				m_bvalid <= 1'b1;
				m_bresp  <= b_q_resp[b_h % 128];
				m_bid    <= 4'd0;
				b_h = b_h + 1;
			end

			if (s_bvalid && s_bready) begin
				if (eb_h >= eb_t) begin
					errors = errors + 1;
					$display("FAIL NARROW=%0d: unexpected s_bvalid", NARROW_OK);
				end else begin
					if (s_bid !== exp_bid[eb_h % 256] || s_bresp !== exp_bresp[eb_h % 256]) begin
						errors = errors + 1;
						$display("FAIL NARROW=%0d: B id/resp %h/%b expected %h/%b",
							NARROW_OK, s_bid, s_bresp, exp_bid[eb_h % 256], exp_bresp[eb_h % 256]);
					end
					eb_h = eb_h + 1;
				end
			end
		end
	end

	task push_line;
		input [3:0] id;
		input [63:0] addr;
		input [511:0] data;
		input [63:0] strb;
		input [1:0] resp;
		input integer skew_mode; /* 0: together, 1: AW first, 2: W first */
		integer i;
		begin
			exp_bid[eb_t % 256]   = id;
			exp_bresp[eb_t % 256] = (strb == 64'd0) ? 2'b00 : resp;
			eb_t = eb_t + 1;

			for (i = 0; i < 64; i = i + 1) begin
				if (strb[i])
					ref_mem[(addr[11:0] + i) & 12'hFFF] = data[i*8 +: 8];
			end

			inj_resp_line[addr[11:6]] = resp;
			if (skew_mode == 1) begin
				@(negedge clk);
				s_awid    = id;
				s_awaddr  = addr;
				s_awvalid = 1'b1;
				@(posedge clk);
				while (!s_awready) @(posedge clk);
				@(negedge clk);
				s_awvalid = 1'b0;
				s_wdata   = data;
				s_wstrb   = strb;
				s_wvalid  = 1'b1;
				@(posedge clk);
				while (!s_wready) @(posedge clk);
				@(negedge clk);
				s_wvalid  = 1'b0;
			end else if (skew_mode == 2) begin
				@(negedge clk);
				s_wdata   = data;
				s_wstrb   = strb;
				s_wvalid  = 1'b1;
				@(posedge clk);
				while (!s_wready) @(posedge clk);
				@(negedge clk);
				s_wvalid  = 1'b0;
				s_awid    = id;
				s_awaddr  = addr;
				s_awvalid = 1'b1;
				@(posedge clk);
				while (!s_awready) @(posedge clk);
				@(negedge clk);
				s_awvalid = 1'b0;
			end else begin
				@(negedge clk);
				s_awid    = id;
				s_awaddr  = addr;
				s_awvalid = 1'b1;
				s_wdata   = data;
				s_wstrb   = strb;
				s_wvalid  = 1'b1;
				begin : blk_both
					reg aw_done_f, w_done_f;
					aw_done_f = 1'b0;
					w_done_f  = 1'b0;
					while (!aw_done_f || !w_done_f) begin
						@(posedge clk);
						if (s_awvalid && s_awready) aw_done_f = 1'b1;
						if (s_wvalid  && s_wready)  w_done_f  = 1'b1;
						@(negedge clk);
						if (aw_done_f) s_awvalid = 1'b0;
						if (w_done_f)  s_wvalid  = 1'b0;
					end
				end
			end
		end
	endtask

	task wait_drain;
		integer t;
		begin
			t = 0;
			while ((eb_h < eb_t || aw_h < aw_t || b_h < b_t) && t < 5000) begin
				@(posedge clk);
				t = t + 1;
			end
			if (eb_h != eb_t) begin
				errors = errors + 1;
				$display("FAIL NARROW=%0d: drain timeout eb %0d/%0d", NARROW_OK, eb_h, eb_t);
			end
		end
	endtask

	task verify_mem;
		integer i;
		begin
			for (i = 0; i < 4096; i = i + 1) begin
				if (dut_mem[i] !== ref_mem[i]) begin
					errors = errors + 1;
					$display("FAIL NARROW=%0d: mem[%0d]=%h expected %h",
						NARROW_OK, i, dut_mem[i], ref_mem[i]);
				end
			end
		end
	endtask

	integer idx, c0;
	reg [511:0] rdata;
	reg [63:0] rstrb;

	initial begin
		for (idx = 0; idx < 64; idx = idx + 1)
			inj_resp_line[idx] = 2'b00;
		for (idx = 0; idx < 4096; idx = idx + 1) begin
			ref_mem[idx] = 8'hA5;
			dut_mem[idx] = 8'hA5;
		end
		@(posedge rst_n);
		repeat (2) @(posedge clk);

		/* 1. All-zero strobe must emit zero downstream AW/W */
		c0 = m_tx_count;
		push_line(4'h3, 64'h0000_0000_4000_0000, {64{8'h11}}, 64'd0, 2'b00, 0);
		wait_drain();
		if (m_tx_count !== c0) begin
			errors = errors + 1;
			$display("FAIL NARROW=%0d: zero strobe emitted AW!", NARROW_OK);
		end

		/* 2. Fence 8B at +0x00 and +0x38: exactly 1 downstream AW each */
		c0 = m_tx_count;
		push_line(4'h1, 64'h0000_0000_0000_0040, {{56{8'h00}}, {8{8'h12}}}, 64'h0000_0000_0000_00FF, 2'b00, 1);
		push_line(4'h2, 64'h0000_0000_0000_0080, {{8{8'h77}}, {56{8'h00}}}, 64'hFF00_0000_0000_0000, 2'b00, 2);
		wait_drain();
		if (m_tx_count !== c0 + 2) begin
			errors = errors + 1;
			$display("FAIL NARROW=%0d: fence tx_count=%0d expected %0d", NARROW_OK, m_tx_count, c0 + 2);
		end

		/* 3. Full 64B line: exactly 1 downstream 4-beat burst */
		c0 = m_tx_count;
		push_line(4'h4, 64'h0000_0000_0000_0100, {16{32'hDEADBEEF}}, 64'hFFFF_FFFF_FFFF_FFFF, 2'b00, 0);
		wait_drain();
		if (m_tx_count !== c0 + 1) begin
			errors = errors + 1;
			$display("FAIL NARROW=%0d: full 64B emitted %0d AWs", NARROW_OK, m_tx_count - c0);
		end

		/* 4. 12B contiguous + 1-DW hole + unaligned 8B + error BRESP aggregation */
		push_line(4'h5, 64'h0000_0000_0000_0200, {16{32'h12345678}}, 64'h0000_0000_0000_0FFF, 2'b10, 0);
		push_line(4'h6, 64'h0000_0000_0000_0240, {16{32'hCAFEBABE}}, 64'h0000_0050_0000_05F0, 2'b11, 1);
		push_line(4'h7, 64'h0000_0000_0000_0280, {16{32'h0F1E2D3C}}, 64'h0000_0FF0_0000_0FF0, 2'b00, 2);
		wait_drain();

		/* 4a. Partial adjacent lanes DW1..DW6: must NOT emit multi-beat burst */
		c0 = m_tx_count;
		push_line(4'h8, 64'h0000_0000_0000_0300, {16{32'hA1B2C3D4}}, 64'h0000_0000_0FFF_FFF0, 2'b00, 0);
		wait_drain();
		if (NARROW_OK == 0 && m_tx_count !== c0 + 2) begin
			errors = errors + 1;
			$display("FAIL NARROW=0: DW1..DW6 tx_count=%0d expected %0d", m_tx_count - c0, 2);
		end
		if (NARROW_OK != 0 && m_tx_count !== c0 + 4) begin
			errors = errors + 1;
			$display("FAIL NARROW=1: DW1..DW6 tx_count=%0d expected %0d", m_tx_count - c0, 4);
		end

		/* 4b. Intra-DW sparse 4'b0101: must split into 2 contiguous single beats */
		c0 = m_tx_count;
		push_line(4'h9, 64'h0000_0000_0000_0340, {16{32'h55667788}}, 64'h0000_0000_0000_0005, 2'b00, 1);
		wait_drain();
		if (m_tx_count !== c0 + 2) begin
			errors = errors + 1;
			$display("FAIL NARROW=%0d: intra-DW 4'b0101 tx_count=%0d expected 2", NARROW_OK, m_tx_count - c0);
		end

		/* 4c. 3 full lanes + 1 partial tail lane: exactly 2 downstream AWs */
		c0 = m_tx_count;
		push_line(4'hA, 64'h0000_0000_0000_0380, {16{32'h99AABBCC}}, 64'h00FF_FFFF_FFFF_FFFF, 2'b00, 2);
		wait_drain();
		if (m_tx_count !== c0 + 2) begin
			errors = errors + 1;
			$display("FAIL NARROW=%0d: 3full+tail tx_count=%0d expected 2", NARROW_OK, m_tx_count - c0);
		end

		/* 4d. Worst-case 32-segment alternating byte mask (tests 6-bit q_issued/q_acked) */
		c0 = m_tx_count;
		push_line(4'hB, 64'h0000_0000_0000_03C0, {16{32'h13572468}}, 64'h5555_5555_5555_5555, 2'b10, 0);
		wait_drain();
		if (m_tx_count !== c0 + 32) begin
			errors = errors + 1;
			$display("FAIL NARROW=%0d: 32-seg checkerboard tx_count=%0d expected 32", NARROW_OK, m_tx_count - c0);
		end

		/* 5. Randomized sparse / contiguous / zero-strobe bursts with back-to-back outstanding */
		for (idx = 0; idx < 40; idx = idx + 1) begin
			rdata = {$random(seed), $random(seed), $random(seed), $random(seed),
			         $random(seed), $random(seed), $random(seed), $random(seed),
			         $random(seed), $random(seed), $random(seed), $random(seed),
			         $random(seed), $random(seed), $random(seed), $random(seed)};
			rstrb = {$random(seed), $random(seed)};
			if ((idx % 7) == 0) rstrb = 64'd0;
			push_line(idx[3:0], 64'h0000_0000_0000_0400 + ((idx % 12) * 64),
				rdata, rstrb, 2'b00, idx % 3);
		end
		wait_drain();
		verify_mem();
		done = 1;
	end
endmodule

module atg_xcku5p_host_wr_norm_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	wr_norm_bench #(.NARROW_OK(0), .SEED(101)) u_norm0 (.clk(clk), .rst_n(rst_n));
	wr_norm_bench #(.NARROW_OK(1), .SEED(202)) u_norm1 (.clk(clk), .rst_n(rst_n));

	initial begin
		repeat (3) @(posedge clk);
		rst_n = 1'b1;
		wait (u_norm0.done && u_norm1.done);
		if (u_norm0.errors == 0 && u_norm1.errors == 0)
			$display("PASS atg_xcku5p_host_wr_norm");
		else
			$display("FAIL atg_xcku5p_host_wr_norm: %0d + %0d errors",
				u_norm0.errors, u_norm1.errors);
		$finish;
	end

	initial begin
		#2000000;
		$display("FAIL atg_xcku5p_host_wr_norm: timeout");
		$finish;
	end
endmodule

`default_nettype wire
