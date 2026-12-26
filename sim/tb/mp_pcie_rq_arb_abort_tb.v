/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/pcierp/mp_pcie_rp_rq_arb.v
 */

`timescale 1ns / 1ps

module mp_pcie_rq_arb_abort_tb;
	reg clk = 0;
	always #5 clk = ~clk;
	reg rst_n = 0;

	reg  [127:0] s0_tdata = 128'hDEAD_BEEF;
	reg  [3:0]   s0_tkeep = 4'hF;
	reg  [61:0]  s0_tuser = 62'd0;
	reg          s0_tlast = 1'b1;
	reg          s0_tvalid = 1'b0;
	wire         s0_tready, s0_sop_tx_o;

	reg  [127:0] s1_tdata = 128'h1111_2222;
	reg  [3:0]   s1_tkeep = 4'hF;
	reg  [61:0]  s1_tuser = 62'd0;
	reg          s1_tlast = 1'b0;
	reg          s1_tvalid = 1'b0;
	wire         s1_tready, s1_sop_tx_o;
	reg          s1_cancel = 1'b0;
	reg          s1_abort_mid = 1'b0;

	wire         s2_tready, s2_sop_tx_o;
	wire [127:0] m_tdata;
	wire [3:0]   m_tkeep;
	wire [61:0]  m_tuser;
	wire         m_tlast;
	wire         m_tvalid;
	reg          m_tready = 1'b1;

	mp_pcie_rp_rq_arb dut (
		.clk(clk), .rst_n(rst_n),
		.s0_tdata(s0_tdata), .s0_tkeep(s0_tkeep), .s0_tuser(s0_tuser),
		.s0_tlast(s0_tlast), .s0_tvalid(s0_tvalid), .s0_tready(s0_tready),
		.s0_cancel(1'b0), .s0_abort_mid(1'b0), .s0_sop_tx_o(s0_sop_tx_o),
		.s1_tdata(s1_tdata), .s1_tkeep(s1_tkeep), .s1_tuser(s1_tuser),
		.s1_tlast(s1_tlast), .s1_tvalid(s1_tvalid), .s1_tready(s1_tready),
		.s1_cancel(s1_cancel), .s1_abort_mid(s1_abort_mid), .s1_sop_tx_o(s1_sop_tx_o),
		.s2_tdata(128'd0), .s2_tkeep(4'd0), .s2_tuser(62'd0),
		.s2_tlast(1'b0), .s2_tvalid(1'b0), .s2_tready(s2_tready),
		.s2_cancel(1'b0), .s2_sop_tx_o(s2_sop_tx_o),
		.m_tdata(m_tdata), .m_tkeep(m_tkeep), .m_tuser(m_tuser),
		.m_tlast(m_tlast), .m_tvalid(m_tvalid), .m_tready(m_tready)
	);

	integer disc_seen = 0, s0_accepted = 0, i;
	always @(posedge clk) begin
		if (!rst_n) begin
			disc_seen   <= 0;
			s0_accepted <= 0;
		end else begin
			if (m_tvalid && m_tready && m_tlast && m_tuser[11])
				disc_seen <= disc_seen + 1;
			if (s0_tvalid && s0_tready)
				s0_accepted <= s0_accepted + 1;
		end
	end

	initial begin
		repeat (4) @(negedge clk);
		rst_n = 1;
		repeat (2) @(negedge clk);

		/* Port 1 sends Beat 0 (tlast=0) */
		s1_tvalid = 1'b1;
		s1_tlast  = 1'b0;
		@(negedge clk);

		/* Beat 0 accepted; Port 1 pauses while downstream accepts Beat 0 (m_tready=1) */
		s1_tvalid = 1'b0;
		@(negedge clk);

		/* Beat 0 exited (m_tvalid=0, locked=1); Port 1 asserts s1_abort_mid */
		s1_abort_mid = 1'b1;
		@(negedge clk);
		s1_abort_mid = 1'b0;

		/* Port 0 issues a 1-beat request */
		s0_tvalid = 1'b1;
		for (i = 0; i < 10; i = i + 1) begin
			@(negedge clk);
			if (s0_accepted >= 1)
				s0_tvalid = 1'b0;
		end

		if (disc_seen != 1 || s0_accepted != 1) begin
			$display("FAIL mp_pcie_rq_arb_abort_tb: disc_seen=%0d (exp 1), s0_accepted=%0d (exp 1)",
			         disc_seen, s0_accepted);
			$fatal(1);
		end
		$display("PASS mp_pcie_rq_arb_abort_tb: Mid-packet abort emitted discontinue & unlocked arbiter (disc_seen=%0d, s0_accepted=%0d)",
		         disc_seen, s0_accepted);
		$finish;
	end

	initial begin
		#100000;
		$display("FAIL mp_pcie_rq_arb_abort_tb: WATCHDOG TIMEOUT");
		$fatal(1);
	end
endmodule
