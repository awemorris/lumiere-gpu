/*
 * Moonphaser SoC v1 — Passive CPU DDR Error Recorder
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_ddr_err_rec:
 *   Passively observes the CPU AXI4 port (periph_clk domain, post-CDC) and
 *   records non-OKAY responses (SLVERR/DECERR) for cacheable L2 transactions
 *   (awcache/arcache == 4'b0011) targeting DDR (0x0_8000_0000 .. 0x0_BFFF_FFFF).
 *   Adds zero logic to valid/ready/data paths.
 *
 *   Lifetime:
 *     - MEMERR_* status/address registers reset on rst_n (periph_rst_n) only,
 *       so they survive JTAG CPU/bus reset-hold.
 *     - In-flight transaction tracking resets on (rst_n && bus_rst_n).
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_ddr_err_rec (
	input  wire        clk,
	input  wire        rst_n,
	input  wire        bus_rst_n,

	/* Passive CPU AXI4 write-channel monitor (periph_clk) */
	input  wire [35:0] awaddr_i,
	input  wire [3:0]  awcache_i,
	input  wire        awvalid_i,
	input  wire        awready_i,
	input  wire [1:0]  bresp_i,
	input  wire        bvalid_i,
	input  wire        bready_i,

	/* Passive CPU AXI4 read-channel monitor (periph_clk) */
	input  wire [35:0] araddr_i,
	input  wire [3:0]  arcache_i,
	input  wire        arvalid_i,
	input  wire        arready_i,
	input  wire [1:0]  rresp_i,
	input  wire        rlast_i,
	input  wire        rvalid_i,
	input  wire        rready_i,

	/* Clear pulses (periph_clk, single-cycle) */
	input  wire        cpu_clr_valid_i,
	input  wire        cpu_clr_more_i,
	input  wire        jtag_clr_i,

	/* Status & address outputs -> SysRegs & JTAG */
	output wire [31:0] memerr_stat_o,
	output wire [31:0] memerr_addr_lo_o,
	output wire [31:0] memerr_addr_hi_o
);
	wire bus_rst_eff_n = rst_n && bus_rst_n;

	/* Handshake detection (gated by bus_rst_eff_n) */
	wire aw_fire     = bus_rst_eff_n && awvalid_i && awready_i;
	wire b_fire      = bus_rst_eff_n && bvalid_i  && bready_i;
	wire ar_fire     = bus_rst_eff_n && arvalid_i && arready_i;
	wire r_fire      = bus_rst_eff_n && rvalid_i  && rready_i;
	wire r_last_fire = r_fire && rlast_i;

	/* DDR range: 0x0_8000_0000 .. 0x0_BFFF_FFFF (addr[35:30] == 6'b000010) */
	wire aw_is_ddr_l2 = (awcache_i == 4'b0011) && (awaddr_i[35:30] == 6'b000010);
	wire ar_is_ddr_l2 = (arcache_i == 4'b0011) && (araddr_i[35:30] == 6'b000010);

	/* In-flight transaction tracking (reset on bus_rst_eff_n) */
	reg        wr_inflight_q;
	reg        wr_match_q;
	reg [29:0] wr_addr_q;

	reg        rd_inflight_q;
	reg        rd_match_q;
	reg [29:0] rd_addr_q;
	reg        rd_err_seen_q;
	reg [1:0]  rd_err_resp_q;

	always @(posedge clk or negedge bus_rst_eff_n) begin
		if (!bus_rst_eff_n) begin
			wr_inflight_q <= 1'b0;
			wr_match_q    <= 1'b0;
			wr_addr_q     <= 30'd0;
			rd_inflight_q <= 1'b0;
			rd_match_q    <= 1'b0;
			rd_addr_q     <= 30'd0;
			rd_err_seen_q <= 1'b0;
			rd_err_resp_q <= 2'b00;
		end else begin
			/* Write channel tracking */
			if (aw_fire) begin
				wr_inflight_q <= 1'b1;
				wr_match_q    <= aw_is_ddr_l2;
				wr_addr_q     <= awaddr_i[35:6];
			end else if (b_fire) begin
				wr_inflight_q <= 1'b0;
			end

			/* Read channel tracking */
			if (ar_fire) begin
				rd_inflight_q <= 1'b1;
				rd_match_q    <= ar_is_ddr_l2;
				rd_addr_q     <= araddr_i[35:6];
				rd_err_seen_q <= 1'b0;
				rd_err_resp_q <= 2'b00;
			end else if (r_last_fire) begin
				rd_inflight_q <= 1'b0;
				rd_err_seen_q <= 1'b0;
				rd_err_resp_q <= 2'b00;
			end else if (r_fire && rd_inflight_q && !rd_err_seen_q && (rresp_i != 2'b00)) begin
				rd_err_seen_q <= 1'b1;
				rd_err_resp_q <= rresp_i;
			end
		end
	end

	/* Single-outstanding BIU invariant assertion */
`ifndef SYNTHESIS
	always @(posedge clk or negedge bus_rst_eff_n) begin
		if (!bus_rst_eff_n) begin
			/* No checks while bus is in reset */
		end else begin
			if (aw_fire && wr_inflight_q && !b_fire) begin
				$display("ERROR: mp_ddr_err_rec: overlapping AW while previous write is in flight");
				$fatal(1, "mp_ddr_err_rec single-outstanding write invariant violated");
			end
			if (ar_fire && rd_inflight_q && !r_last_fire) begin
				$display("ERROR: mp_ddr_err_rec: overlapping AR while previous read is in flight");
				$fatal(1, "mp_ddr_err_rec single-outstanding read invariant violated");
			end
		end
	end
`endif

	/* Error event qualification */
	wire        wr_err_ev     = b_fire && wr_inflight_q && wr_match_q && (bresp_i != 2'b00);
	wire [1:0]  wr_err_resp   = bresp_i;
	wire [29:0] wr_err_addr   = wr_addr_q;

	wire        rd_beat_err   = (rresp_i != 2'b00);
	wire        rd_any_err    = rd_err_seen_q || rd_beat_err;
	wire [1:0]  rd_first_resp = rd_err_seen_q ? rd_err_resp_q : rresp_i;
	wire        rd_err_ev     = r_last_fire && rd_inflight_q && rd_match_q && rd_any_err;
	wire [29:0] rd_err_addr   = rd_addr_q;

	/* Persistent MEMERR_* state (reset on periph_rst_n only) */
	reg        stat_valid_q;
	reg        stat_more_q;
	reg        stat_kind_q;
	reg [1:0]  stat_resp_q;
	reg [15:0] stat_count_q;
	reg [29:0] err_addr_q;

	/* Apply clears first, then new errors (W before R) */
	wire        v_after_clr   = jtag_clr_i ? 1'b0  : (cpu_clr_valid_i ? 1'b0 : stat_valid_q);
	wire        m_after_clr   = jtag_clr_i ? 1'b0  : (cpu_clr_more_i  ? 1'b0 : stat_more_q);
	wire [15:0] cnt_after_clr = jtag_clr_i ? 16'd0 : stat_count_q;

	wire [15:0] cnt_inc = (wr_err_ev && rd_err_ev) ? 16'd2 :
	                      ((wr_err_ev || rd_err_ev) ? 16'd1 : 16'd0);

	wire [15:0] cnt_sum;
	wire        cnt_co;
	am_add #(.W(16)) u_cnt_add (
		.a (cnt_after_clr),
		.b (cnt_inc),
		.ci(1'b0),
		.s (cnt_sum),
		.co(cnt_co)
	);
	wire [15:0] cnt_next = cnt_co ? 16'hFFFF : cnt_sum;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			stat_valid_q <= 1'b0;
			stat_more_q  <= 1'b0;
			stat_kind_q  <= 1'b0;
			stat_resp_q  <= 2'b00;
			stat_count_q <= 16'd0;
			err_addr_q   <= 30'd0;
		end else begin
			stat_count_q <= cnt_next;
			if (wr_err_ev && rd_err_ev) begin
				/* Simultaneous W + R: W first, R second */
				stat_valid_q <= 1'b1;
				stat_more_q  <= 1'b1;
				if (!v_after_clr) begin
					stat_kind_q <= 1'b0;
					stat_resp_q <= wr_err_resp;
					err_addr_q  <= wr_err_addr;
				end
			end else if (wr_err_ev) begin
				stat_valid_q <= 1'b1;
				if (!v_after_clr) begin
					stat_more_q <= m_after_clr;
					stat_kind_q <= 1'b0;
					stat_resp_q <= wr_err_resp;
					err_addr_q  <= wr_err_addr;
				end else begin
					stat_more_q <= 1'b1;
				end
			end else if (rd_err_ev) begin
				stat_valid_q <= 1'b1;
				if (!v_after_clr) begin
					stat_more_q <= m_after_clr;
					stat_kind_q <= 1'b1;
					stat_resp_q <= rd_first_resp;
					err_addr_q  <= rd_err_addr;
				end else begin
					stat_more_q <= 1'b1;
				end
			end else begin
				stat_valid_q <= v_after_clr;
				stat_more_q  <= m_after_clr;
				if (jtag_clr_i) begin
					stat_kind_q <= 1'b0;
					stat_resp_q <= 2'b00;
					err_addr_q  <= 30'd0;
				end
			end
		end
	end

	assign memerr_stat_o    = {stat_count_q, 6'd0, stat_resp_q, 3'd0, stat_kind_q, 2'd0, stat_more_q, stat_valid_q};
	assign memerr_addr_lo_o = {err_addr_q[25:0], 6'd0};
	assign memerr_addr_hi_o = {28'd0, err_addr_q[29:26]};

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, awaddr_i[5:0], araddr_i[5:0]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
