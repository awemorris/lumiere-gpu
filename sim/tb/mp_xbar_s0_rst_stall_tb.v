/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/axi/mp_soc_xbar.v
 */

`timescale 1ns / 1ps

module mp_xbar_s0_rst_stall_tb;
	reg clk = 0;
	always #5 clk = ~clk;
	reg rst_n = 0;

	reg          s0_in_rst = 1'b0;

	/* S0 (GPU 512b) */
	reg          s0_awid    = 1'b0;
	reg  [35:0]  s0_awaddr  = 36'd0;
	reg  [7:0]   s0_awlen   = 8'd0;
	reg          s0_awvalid = 1'b0;
	wire         s0_awready;
	reg  [511:0] s0_wdata   = 512'd0;
	reg  [63:0]  s0_wstrb   = 64'd0;
	reg          s0_wlast   = 1'b0;
	reg          s0_wvalid  = 1'b0;
	wire         s0_wready;
	wire         s0_bid;
	wire [1:0]   s0_bresp;
	wire         s0_bvalid;
	reg          s0_bready  = 1'b1;

	reg          s0_arid    = 1'b0;
	reg  [35:0]  s0_araddr  = 36'd0;
	reg  [7:0]   s0_arlen   = 8'd0;
	reg          s0_arvalid = 1'b0;
	wire         s0_arready;
	wire         s0_rid;
	wire [511:0] s0_rdata;
	wire [1:0]   s0_rresp;
	wire         s0_rlast;
	wire         s0_rvalid;
	reg          s0_rready  = 1'b1;

	/* DDR4 Master (256b) */
	wire [3:0]   m_awid;
	wire [29:0]  m_awaddr;
	wire [7:0]   m_awlen;
	wire [2:0]   m_awsize;
	wire [1:0]   m_awburst;
	wire [3:0]   m_awcache;
	wire [2:0]   m_awprot;
	wire         m_awvalid;
	reg          m_awready = 1'b1;
	wire [255:0] m_wdata;
	wire [31:0]  m_wstrb;
	wire         m_wlast;
	wire         m_wvalid;
	reg          m_wready  = 1'b1;
	reg  [3:0]   m_bid     = 4'd0;
	reg  [1:0]   m_bresp   = 2'b00;
	reg          m_bvalid  = 1'b0;
	wire         m_bready;

	wire [3:0]   m_arid;
	wire [29:0]  m_araddr;
	wire [7:0]   m_arlen;
	wire [2:0]   m_arsize;
	wire [1:0]   m_arburst;
	wire [3:0]   m_arcache;
	wire [2:0]   m_arprot;
	wire         m_arvalid;
	reg          m_arready = 1'b1;
	reg  [3:0]   m_rid     = 4'd0;
	reg  [255:0] m_rdata   = 256'd0;
	reg  [1:0]   m_rresp   = 2'b00;
	reg          m_rlast   = 1'b0;
	reg          m_rvalid  = 1'b0;
	wire         m_rready;

	/* verilator lint_off PINMISSING */
	mp_mem_xbar_256 #(
		.A_W             (36),
		.W_BEAT_TIMEOUT  (16'd128),
		.HAS_SLAVE_RST_IN(1)
	) dut (
		.clk(clk), .rst_n(rst_n),
		.s0_in_rst_i(s0_in_rst), .s2_in_rst_i(1'b0), .s3_in_rst_i(1'b0),
		.s0_awid(s0_awid), .s0_awaddr(s0_awaddr), .s0_awlen(s0_awlen),
		.s0_awsize(3'd6), .s0_awburst(2'b01), .s0_awcache(4'd0), .s0_awprot(3'd0),
		.s0_awvalid(s0_awvalid), .s0_awready(s0_awready),
		.s0_wdata(s0_wdata), .s0_wstrb(s0_wstrb), .s0_wlast(s0_wlast),
		.s0_wvalid(s0_wvalid), .s0_wready(s0_wready),
		.s0_bid(s0_bid), .s0_bresp(s0_bresp), .s0_bvalid(s0_bvalid), .s0_bready(s0_bready),
		.s0_arid(s0_arid), .s0_araddr(s0_araddr), .s0_arlen(s0_arlen),
		.s0_arsize(3'd6), .s0_arburst(2'b01), .s0_arcache(4'd0), .s0_arprot(3'd0),
		.s0_arvalid(s0_arvalid), .s0_arready(s0_arready),
		.s0_rid(s0_rid), .s0_rdata(s0_rdata), .s0_rresp(s0_rresp),
		.s0_rlast(s0_rlast), .s0_rvalid(s0_rvalid), .s0_rready(s0_rready),
		.s1_awid(8'd0), .s1_awaddr(36'd0), .s1_awlen(8'd0), .s1_awsize(3'd4),
		.s1_awburst(2'b01), .s1_awcache(4'd0), .s1_awprot(3'd0), .s1_awvalid(1'b0),
		.s1_wdata(128'd0), .s1_wstrb(16'd0), .s1_wlast(1'b0), .s1_wvalid(1'b0), .s1_bready(1'b1),
		.s1_arid(8'd0), .s1_araddr(36'd0), .s1_arlen(8'd0), .s1_arsize(3'd4),
		.s1_arburst(2'b01), .s1_arcache(4'd0), .s1_arprot(3'd0), .s1_arvalid(1'b0), .s1_rready(1'b1),
		.s2_awid(4'd0), .s2_awaddr(36'd0), .s2_awlen(8'd0), .s2_awsize(3'd3),
		.s2_awburst(2'b01), .s2_awcache(4'd0), .s2_awprot(3'd0), .s2_awvalid(1'b0),
		.s2_wdata(64'd0), .s2_wstrb(8'd0), .s2_wlast(1'b0), .s2_wvalid(1'b0), .s2_bready(1'b1),
		.s2_arid(4'd0), .s2_araddr(36'd0), .s2_arlen(8'd0), .s2_arsize(3'd3),
		.s2_arburst(2'b01), .s2_arcache(4'd0), .s2_arprot(3'd0), .s2_arvalid(1'b0), .s2_rready(1'b1),
		.s3_awid(4'd0), .s3_awaddr(36'd0), .s3_awlen(8'd0), .s3_awsize(3'd4),
		.s3_awburst(2'b01), .s3_awcache(4'd0), .s3_awprot(3'd0), .s3_awvalid(1'b0),
		.s3_wdata(128'd0), .s3_wstrb(16'd0), .s3_wlast(1'b0), .s3_wvalid(1'b0), .s3_bready(1'b1),
		.s3_arid(4'd0), .s3_araddr(36'd0), .s3_arlen(8'd0), .s3_arsize(3'd4),
		.s3_arburst(2'b01), .s3_arcache(4'd0), .s3_arprot(3'd0), .s3_arvalid(1'b0), .s3_rready(1'b1),
		.m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen), .m_awsize(m_awsize),
		.m_awburst(m_awburst), .m_awcache(m_awcache), .m_awprot(m_awprot),
		.m_awvalid(m_awvalid), .m_awready(m_awready),
		.m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
		.m_wvalid(m_wvalid), .m_wready(m_wready),
		.m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
		.m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen), .m_arsize(m_arsize),
		.m_arburst(m_arburst), .m_arcache(m_arcache), .m_arprot(m_arprot),
		.m_arvalid(m_arvalid), .m_arready(m_arready),
		.m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp),
		.m_rlast(m_rlast), .m_rvalid(m_rvalid), .m_rready(m_rready)
	);
	/* verilator lint_on PINMISSING */

	integer errs = 0;
	integer seed = 1;

	/* Simple deterministic LCG PRNG */
	reg [31:0] rng_state;
	function [31:0] next_rng;
		input [31:0] s;
		begin
			next_rng = s * 32'd1664525 + 32'd1013904223;
		end
	endfunction

	task rng_range;
		input  integer lo;
		input  integer hi;
		output integer val;
		integer span;
		begin
			rng_state = next_rng(rng_state);
			span = hi - lo + 1;
			val = lo + (rng_state % span);
		end
	endtask

	/* Watchdog-guarded follow-up normal S0 write (1 beat = 2 DDR beats) */
	task check_followup_write;
		input integer tag;
		integer ddr_beats, wd;
		reg got_b;
		begin
			@(negedge clk);
			m_awready  = 1'b1;
			m_wready   = 1'b1;
			m_bvalid   = 1'b0;
			s0_awid    = 1'b1;
			s0_awaddr  = 36'h0_8000_1000;
			s0_awlen   = 8'd0;
			s0_awvalid = 1'b1;
			wd = 0;
			@(posedge clk);
			while (!s0_awready && wd < 50) begin @(posedge clk); wd = wd + 1; end
			if (!s0_awready) begin
				$display("FAIL tag=%0d followup_wr AW timeout", tag);
				errs = errs + 1;
			end
			@(negedge clk);
			s0_awvalid = 1'b0;
			s0_wdata   = {16{32'hA5A5_1234}};
			s0_wstrb   = 64'hFFFF_FFFF_FFFF_FFFF;
			s0_wlast   = 1'b1;
			s0_wvalid  = 1'b1;

			ddr_beats = 0;
			got_b     = 1'b0;
			wd        = 0;
			while (!got_b && wd < 100) begin
				@(posedge clk);
				wd = wd + 1;
				if (m_wvalid && m_wready) begin
					if (m_wstrb !== 32'hFFFF_FFFF) begin
						$display("FAIL tag=%0d followup_wr beat=%0d bad strb=%h", tag, ddr_beats, m_wstrb);
						errs = errs + 1;
					end
					ddr_beats = ddr_beats + 1;
				end
				if (s0_bvalid && s0_bready) begin
					if (s0_bresp !== 2'b00) begin
						$display("FAIL tag=%0d followup_wr bresp=%b", tag, s0_bresp);
						errs = errs + 1;
					end
					got_b = 1'b1;
				end
				if ((s0_wvalid && s0_wready) || (m_wvalid && m_wready && m_wlast) || (m_bvalid && m_bready)) begin
					if (s0_wvalid && s0_wready) begin
						@(negedge clk);
						s0_wvalid = 1'b0;
						s0_wlast  = 1'b0;
					end else if (m_wvalid && m_wready && m_wlast) begin
						@(negedge clk);
						m_bid    = m_awid;
						m_bresp  = 2'b00;
						m_bvalid = 1'b1;
					end else if (m_bvalid && m_bready) begin
						@(negedge clk);
						m_bvalid = 1'b0;
					end
				end
			end
			@(negedge clk);
			s0_wvalid = 1'b0;
			m_bvalid  = 1'b0;
			if (!got_b || ddr_beats != 2) begin
				$display("FAIL tag=%0d followup_wr got_b=%0d ddr_beats=%0d", tag, got_b, ddr_beats);
				errs = errs + 1;
			end
		end
	endtask

	/*
	 * Test S0 write where DDR stalls m_wready while FSM is in MW_S0_HI,
	 * and s0_in_rst pulses for rst_len cycles starting rst_delay cycles into the stall.
	 */
	task run_wr_hi_stall_case;
		input integer tag;
		input integer s0_len;     /* 0..7 (gives 2*(s0_len+1) DDR beats) */
		input integer stall_len;  /* 2..200 cycles of m_wready=0 */
		input integer rst_delay;  /* cycles into stall before s0_in_rst=1 */
		input integer rst_len;    /* 1..200 cycles of s0_in_rst=1 */
		integer exp_ddr_beats;
		integer ddr_beats;
		integer cyc, wd;
		reg     hi_saw_nonzero_strb;
		reg     stale_b;
		reg     b_done;
		begin
			exp_ddr_beats       = 2 * (s0_len + 1);
			ddr_beats           = 0;
			hi_saw_nonzero_strb = 1'b0;
			stale_b             = 1'b0;
			b_done              = 1'b0;

			/* 1. Issue S0 AW */
			@(negedge clk);
			m_awready  = 1'b1;
			m_wready   = 1'b1;
			m_bvalid   = 1'b0;
			s0_in_rst  = 1'b0;
			s0_awid    = 1'b0;
			s0_awaddr  = 36'h0_8000_0000;
			s0_awlen   = s0_len[7:0];
			s0_awvalid = 1'b1;
			wd = 0;
			@(posedge clk);
			while (!s0_awready && wd < 50) begin @(posedge clk); wd = wd + 1; end
			@(negedge clk);
			s0_awvalid = 1'b0;

			/* Wait for DDR AW handshake */
			wd = 0;
			while (!(m_awvalid && m_awready) && wd < 50) begin @(posedge clk); wd = wd + 1; end

			/* 2. Send S0 W beat 0 while m_wready=0 so LO loads into m_wvalid and FSM enters MW_S0_HI stalled */
			@(negedge clk);
			m_wready  = 1'b0;
			s0_wdata  = {16{32'hDEAD_C0DE}};
			s0_wstrb  = 64'hFFFF_FFFF_FFFF_FFFF;
			s0_wlast  = (s0_len == 0);
			s0_wvalid = 1'b1;

			/* Wait until S0 beat 0 is accepted (MW_S0_LO -> MW_S0_HI, m_wvalid=1, m_wready=0) */
			wd = 0;
			@(posedge clk);
			while (!(s0_wvalid && s0_wready) && wd < 50) begin @(posedge clk); wd = wd + 1; end
			@(negedge clk);
			s0_wvalid = 1'b0;
			s0_wlast  = 1'b0;

			/* Now FSM is in MW_S0_HI with m_wvalid=1 and m_wready=0 (DDR stalled!).
			 * Run stall for stall_len cycles, pulsing s0_in_rst during the stall. */
			for (cyc = 0; cyc < stall_len; cyc = cyc + 1) begin
				@(negedge clk);
				if (cyc >= rst_delay && cyc < (rst_delay + rst_len))
					s0_in_rst = 1'b1;
				else
					s0_in_rst = 1'b0;
				@(posedge clk);
				if (s0_bvalid) stale_b = 1'b1;
			end

			/* 3. Release DDR W stall (m_wready=1), finish any remaining s0_in_rst cycles,
			 * and monitor all DDR W beats + B response. */
			wd = 0;
			while (!b_done && wd < (exp_ddr_beats + rst_len + 80)) begin
				@(negedge clk);
				m_wready = 1'b1;
				if (cyc >= rst_delay && cyc < (rst_delay + rst_len))
					s0_in_rst = 1'b1;
				else
					s0_in_rst = 1'b0;
				cyc = cyc + 1;

				@(posedge clk);
				wd = wd + 1;
				if (s0_bvalid) stale_b = 1'b1;

				if (m_wvalid && m_wready) begin
					/* Beat 0 is the pre-reset LO beat; beats >= 1 (HI + pads) MUST have wstrb==0 */
					if (ddr_beats >= 1 && m_wstrb !== 32'd0)
						hi_saw_nonzero_strb = 1'b1;
					ddr_beats = ddr_beats + 1;
					if (m_wlast) begin
						if (ddr_beats != exp_ddr_beats) begin
							$display("FAIL wr tag=%0d early/late m_wlast at beat %0d != exp %0d",
							         tag, ddr_beats, exp_ddr_beats);
							errs = errs + 1;
						end
						@(negedge clk);
						m_bid    = m_awid;
						m_bresp  = 2'b00;
						m_bvalid = 1'b1;
					end
				end

				if (m_bvalid && m_bready) begin
					@(negedge clk);
					m_bvalid = 1'b0;
					b_done   = 1'b1;
				end
			end

			/* Ensure reset is deasserted and check a few extra cycles for any late stale s0_bvalid */
			@(negedge clk);
			s0_in_rst = 1'b0;
			m_bvalid  = 1'b0;
			repeat (6) begin
				@(posedge clk);
				if (s0_bvalid) stale_b = 1'b1;
			end

			if (!b_done || ddr_beats != exp_ddr_beats || hi_saw_nonzero_strb || stale_b) begin
				$display("FAIL wr tag=%0d len=%0d stall=%0d rdel=%0d rlen=%0d: b_done=%0d beats=%0d/%0d nz_strb=%0d stale_b=%0d",
				         tag, s0_len, stall_len, rst_delay, rst_len,
				         b_done, ddr_beats, exp_ddr_beats, hi_saw_nonzero_strb, stale_b);
				errs = errs + 1;
			end
		end
	endtask

	/* Watchdog-guarded follow-up normal S0 read (1 beat = 2 DDR beats) */
	task check_followup_read;
		input integer tag;
		integer wd;
		reg got_r;
		begin
			@(negedge clk);
			m_arready  = 1'b1;
			m_rvalid   = 1'b0;
			s0_rready  = 1'b1;
			s0_arid    = 1'b1;
			s0_araddr  = 36'h0_8000_2000;
			s0_arlen   = 8'd0;
			s0_arvalid = 1'b1;
			wd = 0;
			@(posedge clk);
			while (!s0_arready && wd < 50) begin @(posedge clk); wd = wd + 1; end
			@(negedge clk);
			s0_arvalid = 1'b0;

			wd = 0;
			while (!(m_arvalid && m_arready) && wd < 50) begin @(posedge clk); wd = wd + 1; end

			/* Send 2 DDR R beats (LO then HI) */
			@(negedge clk);
			m_rid    = m_arid;
			m_rdata  = {8{32'h1122_3344}};
			m_rresp  = 2'b00;
			m_rlast  = 1'b0;
			m_rvalid = 1'b1;
			@(posedge clk);
			while (!(m_rvalid && m_rready)) @(posedge clk);

			@(negedge clk);
			m_rdata  = {8{32'h5566_7788}};
			m_rlast  = 1'b1;
			m_rvalid = 1'b1;
			@(posedge clk);
			while (!(m_rvalid && m_rready)) @(posedge clk);

			@(negedge clk);
			m_rvalid = 1'b0;
			m_rlast  = 1'b0;

			got_r = 1'b0;
			wd = 0;
			while (!got_r && wd < 50) begin
				@(posedge clk);
				wd = wd + 1;
				if (s0_rvalid && s0_rready) begin
					if (s0_rdata !== {{8{32'h5566_7788}}, {8{32'h1122_3344}}} || !s0_rlast || s0_rresp !== 2'b00) begin
						$display("FAIL tag=%0d followup_rd bad rdata/rlast/rresp", tag);
						errs = errs + 1;
					end
					got_r = 1'b1;
				end
			end
			if (!got_r) begin
				$display("FAIL tag=%0d followup_rd timeout", tag);
				errs = errs + 1;
			end
		end
	endtask

	/*
	 * Audit S0 read where DDR stalls m_rvalid in MR_S0_HI (after LO beat),
	 * and s0_in_rst pulses for rst_len cycles during the stall.
	 */
	task run_rd_hi_stall_case;
		input integer tag;
		input integer s0_len;
		input integer stall_len;
		input integer rst_delay;
		input integer rst_len;
		integer exp_ddr_beats;
		integer ddr_beats;
		integer cyc, wd;
		reg     stale_r;
		begin
			exp_ddr_beats = 2 * (s0_len + 1);
			ddr_beats     = 0;
			stale_r       = 1'b0;

			@(negedge clk);
			m_arready  = 1'b1;
			m_rvalid   = 1'b0;
			s0_in_rst  = 1'b0;
			s0_rready  = 1'b0; /* Also stall s0_rready to stress MR_S0_HI */
			s0_arid    = 1'b0;
			s0_araddr  = 36'h0_8000_0000;
			s0_arlen   = s0_len[7:0];
			s0_arvalid = 1'b1;
			wd = 0;
			@(posedge clk);
			while (!s0_arready && wd < 50) begin @(posedge clk); wd = wd + 1; end
			@(negedge clk);
			s0_arvalid = 1'b0;

			wd = 0;
			while (!(m_arvalid && m_arready) && wd < 50) begin @(posedge clk); wd = wd + 1; end

			/* Send DDR beat 0 (LO) so FSM transitions MR_S0_LO -> MR_S0_HI */
			@(negedge clk);
			m_rid    = m_arid;
			m_rdata  = {8{32'hBEEF_0000}};
			m_rresp  = 2'b00;
			m_rlast  = 1'b0;
			m_rvalid = 1'b1;
			wd = 0;
			@(posedge clk);
			while (!(m_rvalid && m_rready) && wd < 50) begin @(posedge clk); wd = wd + 1; end
			ddr_beats = 1;

			/* Stall DDR m_rvalid=0 for stall_len cycles while pulsing s0_in_rst */
			@(negedge clk);
			m_rvalid = 1'b0;
			for (cyc = 0; cyc < stall_len; cyc = cyc + 1) begin
				@(negedge clk);
				if (cyc >= rst_delay && cyc < (rst_delay + rst_len))
					s0_in_rst = 1'b1;
				else
					s0_in_rst = 1'b0;
				@(posedge clk);
				if (s0_rvalid) stale_r = 1'b1;
			end

			/* Now deliver remaining DDR beats; crossbar must drain all of them without asserting s0_rvalid */
			@(negedge clk);
			s0_rready = 1'b1;
			wd = 0;
			while (ddr_beats < exp_ddr_beats && wd < (exp_ddr_beats + rst_len + 80)) begin
				@(negedge clk);
				if (cyc >= rst_delay && cyc < (rst_delay + rst_len))
					s0_in_rst = 1'b1;
				else
					s0_in_rst = 1'b0;
				cyc = cyc + 1;

				m_rdata  = {8{32'hBEEF_1111}};
				m_rlast  = (ddr_beats == (exp_ddr_beats - 1));
				m_rvalid = 1'b1;
				@(posedge clk);
				wd = wd + 1;
				if (s0_rvalid) stale_r = 1'b1;
				if (m_rvalid && m_rready)
					ddr_beats = ddr_beats + 1;
			end

			@(negedge clk);
			m_rvalid  = 1'b0;
			m_rlast   = 1'b0;
			s0_in_rst = 1'b0;
			repeat (6) begin
				@(posedge clk);
				if (s0_rvalid) stale_r = 1'b1;
			end

			if (ddr_beats != exp_ddr_beats || stale_r) begin
				$display("FAIL rd tag=%0d len=%0d stall=%0d rdel=%0d rlen=%0d: beats=%0d/%0d stale_r=%0d",
				         tag, s0_len, stall_len, rst_delay, rst_len,
				         ddr_beats, exp_ddr_beats, stale_r);
				errs = errs + 1;
			end
		end
	endtask

	integer i;
	integer r_len, r_stall, r_rst, r_delay;

	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		rng_state = seed ^ 32'h5A3C_96A5;

		rst_n = 0;
		repeat (4) @(posedge clk);
		rst_n = 1;
		repeat (2) @(posedge clk);

		/* Directed write cases: short reset pulse strictly inside DDR stall */
		run_wr_hi_stall_case(1, 3, 20, 4, 2);
		check_followup_write(1);

		run_wr_hi_stall_case(2, 0, 20, 5, 1);
		check_followup_write(2);

		run_wr_hi_stall_case(3, 7, 200, 10, 150);
		check_followup_write(3);

		/* Randomized write stress: reset lengths 1..200, DDR stalls up to 200 */
		for (i = 0; i < 40; i = i + 1) begin
			rng_range(0, 7, r_len);
			rng_range(3, 200, r_stall);
			if ((i % 2) == 0) begin
				/* Strictly inside stall */
				rng_range(1, (r_stall > 2) ? (r_stall - 2) : 1, r_rst);
				rng_range(1, r_stall - r_rst, r_delay);
			end else begin
				/* Arbitrary 1..200 reset length */
				rng_range(1, 200, r_rst);
				rng_range(0, r_stall - 1, r_delay);
			end
			run_wr_hi_stall_case(100 + i, r_len, r_stall, r_delay, r_rst);
			if ((i % 5) == 0)
				check_followup_write(100 + i);
		end

		/* Directed + randomized read audit cases: reset lengths 1..200, DDR stalls up to 200 */
		run_rd_hi_stall_case(200, 3, 20, 4, 2);
		check_followup_read(200);

		run_rd_hi_stall_case(201, 0, 200, 10, 1);
		check_followup_read(201);

		for (i = 0; i < 30; i = i + 1) begin
			rng_range(0, 7, r_len);
			rng_range(3, 200, r_stall);
			if ((i % 2) == 0) begin
				rng_range(1, (r_stall > 2) ? (r_stall - 2) : 1, r_rst);
				rng_range(1, r_stall - r_rst, r_delay);
			end else begin
				rng_range(1, 200, r_rst);
				rng_range(0, r_stall - 1, r_delay);
			end
			run_rd_hi_stall_case(300 + i, r_len, r_stall, r_delay, r_rst);
			if ((i % 5) == 0)
				check_followup_read(300 + i);
		end

		if (errs == 0)
			$display("PASS mp_xbar_s0_rst_stall");
		else
			$display("FAIL mp_xbar_s0_rst_stall (%0d errors)", errs);
		$finish;
	end
endmodule
