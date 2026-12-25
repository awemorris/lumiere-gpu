/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_disp_fixed_tb: the display CP with FIXED_VGA (one 640x480@60 mode,
 * pixel_clock_khz 25000 as on the XCKU5P; 64-byte lines, one plane, no I2C),
 * driven in the order the driver uses: 0x56 EVENT_SETUP, 0x53 QUERY_STATE,
 * 0x55 QUERY_MODES, 0x52 SET_MODE, 0x51 FLIP, 0x50 DISP_SET.  Checked: the
 * completions; QUERY_STATE before and after the mode (mode_id, the embedded
 * mode, ENABLE); the one mode of QUERY_MODES; SET_MODE's INVALID_DESC,
 * UNSUPPORTED (another mode, another pixel clock, a non-monotonic timing),
 * CHECK_ONLY, OK and ENABLED, its result words (+0x20/+0x24 before +0x1C);
 * no write to the DC's mode registers; the flip record written before the
 * completion of DISP_SET.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_disp_fixed_tb;
	`include "ghci_regs.vh"

	localparam ADDR_W = 32;
	localparam LINE_BYTES = 64;
	localparam LINE_SHIFT = 6;
	localparam [31:0] PCLK = 32'd25000;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg        disp_pkt_clr = 1'b0, disp_pay_we = 1'b0, disp_enq_valid = 1'b0;
	reg [3:0]  disp_pay_idx = 4'd0;
	reg [31:0] disp_pay_data = 32'd0, disp_hdr = 32'd0;
	wire       disp_enq_ready, disp_pkt_invalid, disp_pkt_absent;
	wire       disp_reset_busy, disp_wait, disp_takeover;

	wire       d_we, flip_valid, flip_plane;
	wire [5:0] d_idx, d_ridx;
	wire [31:0] d_wdata, d_wmask, flip_base;
	reg  [31:0] d_rdata = 32'd0;
	reg  [1:0] taken = 2'b00;
	reg        dc_idle = 1'b1;
	reg  [31:0] frame_count = 32'd10;
	wire [1:0] dc_err;
	reg  [2:0] dc_ev = 3'b000;

	wire       req_valid, req_write;
	wire [ADDR_W-LINE_SHIFT-1:0] req_line;
	wire [LINE_BYTES-1:0] req_be;
	wire [LINE_BYTES*8-1:0] req_wdata;
	wire [7:0] req_tag;
	reg        rsp_valid = 1'b0, rsp_write = 1'b0;
	reg  [7:0] rsp_tag = 8'd0;
	reg  [LINE_BYTES*8-1:0] rsp_rdata = {(LINE_BYTES*8){1'b0}};
	wire       ev_flip, disp_irq;

	atg_cp_disp #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.NPLANES(1), .HAS_CURSOR(0), .HAS_I2C(0), .HAS_BOOT_DISP(0),
		.HAS_FMT_SRGB(1), .HAS_FMT_RGB565(0), .DC_TEST_MODE(0),
		.FIXED_VGA(1), .VGA_PCLK_KHZ(PCLK)
	) dut (
		.clk(clk), .rst_n(rst_n), .prot_chk_ready(1'b1), .prot_chk_hit(1'b0),
		.lc_state(GHCI_LC_RUNNING), .cp_halted(1'b0), .cp_faulted(1'b0),
		.disp_reset_wait(1'b0), .disp_reset_pulse(1'b0),
		.disp_reset_busy(disp_reset_busy), .disp_wait(disp_wait),
		.disp_pkt_clr(disp_pkt_clr), .disp_pay_we(disp_pay_we),
		.disp_pay_idx(disp_pay_idx), .disp_pay_data(disp_pay_data),
		.disp_hdr(disp_hdr), .disp_enq_valid(disp_enq_valid),
		.disp_enq_ready(disp_enq_ready), .disp_pkt_invalid(disp_pkt_invalid),
		.disp_pkt_absent(disp_pkt_absent), .seq_tag(8'h11),
		.submit_epoch(32'd0), .done_epoch(32'd0),
		.aperture_base(32'd0), .aperture_limit(32'hFFFF_FFFF),
		.timestamp_lo(32'h1000), .timestamp_hi(32'h1),
		.disp_takeover(disp_takeover),
		.d_we(d_we), .d_idx(d_idx), .d_wdata(d_wdata), .d_wmask(d_wmask),
		.d_ridx(d_ridx), .d_rdata(d_rdata),
		.flip_valid(flip_valid), .flip_plane(flip_plane), .flip_base(flip_base),
		.taken(taken), .taken_cancel(2'b00), .dc_pending(2'b00),
		.dc_idle(dc_idle), .frame_count(frame_count), .dc_err(dc_err), .dc_ev(dc_ev),
		.req_valid(req_valid), .req_ready(1'b1), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(1'b0),
		.ev_flip(ev_flip), .disp_irq(disp_irq)
	);

	/* A mock DC: CTRL, STATUS (connected), FB_BASE; flips taken at once
	 * while disabled, else 4 cycles later.  The mode registers must not be
	 * written. */
	reg [31:0] dc_regs [0:63];
	integer di, mode_reg_writes = 0, flip_delay = 0;
	always @(posedge clk) begin
		if (!rst_n) begin
			for (di = 0; di < 64; di = di + 1)
				dc_regs[di] <= 32'd0;
			dc_regs[5] <= 32'h1000_0000;	/* STATUS: connected */
			taken <= 2'b00;
		end else begin
			taken <= 2'b00;
			d_rdata <= dc_regs[d_ridx];
			if (d_we) begin
				if ((d_idx >= 6'h0B && d_idx <= 6'h14) || d_idx == 6'h16)
					mode_reg_writes = mode_reg_writes + 1;
				if (d_idx == 6'h05)
					dc_regs[5] <= dc_regs[5] & ~(d_wdata & d_wmask);
				else
					dc_regs[d_idx] <= (dc_regs[d_idx] & ~d_wmask) | (d_wdata & d_wmask);
			end
			if (flip_valid && !flip_plane) begin
				dc_regs[8] <= flip_base;
				if (!dc_regs[4][0])
					taken[0] <= 1'b1;
				else
					flip_delay = 4;
			end else if (flip_delay > 0) begin
				flip_delay = flip_delay - 1;
				if (flip_delay == 0)
					taken[0] <= 1'b1;
			end
		end
	end

	/* 32 KiB of 64-byte lines; the order of the writes is recorded. */
	reg [511:0] mem_lines [0:511];
	integer wr_n = 0;
	integer wr_at [0:511];	/* the last write's number, by line */
	integer wr_st = 0, wr_pc = 0;	/* by dword: the mode's status (+0x1C), pclk (+0x20) */

	always @(posedge clk) begin
		if (!rst_n) begin
			rsp_valid <= 1'b0;
			rsp_write <= 1'b0;
		end else begin
			rsp_valid <= 1'b0;
			if (req_valid) begin : mem_blk
				integer bi;
				reg [511:0] cur_ln;
				rsp_valid <= 1'b1;
				rsp_write <= req_write;
				rsp_tag <= req_tag;
				if (req_write) begin
					cur_ln = mem_lines[req_line[8:0]];
					for (bi = 0; bi < 64; bi = bi + 1)
						if (req_be[bi])
							cur_ln[bi*8 +: 8] = req_wdata[bi*8 +: 8];
					mem_lines[req_line[8:0]] <= cur_ln;
					wr_n = wr_n + 1;
					wr_at[req_line[8:0]] = wr_n;
					if (req_line[8:0] == 9'h048) begin
						if (req_be[6'h1C])
							wr_st = wr_n;
						if (req_be[6'h20])
							wr_pc = wr_n;
					end
				end else begin
					rsp_rdata <= mem_lines[req_line[8:0]];
				end
			end
		end
	end

	integer errors = 0;
	integer k;
	reg [31:0] v32;

	task write_mem32;
		input [31:0] addr;
		input [31:0] val;
		reg [511:0] ln;
		begin
			ln = mem_lines[addr[14:6]];
			ln[addr[5:2]*32 +: 32] = val;
			mem_lines[addr[14:6]] = ln;
		end
	endtask

	function [31:0] read_mem32;
		input [31:0] addr;
		reg [511:0] ln;
		begin
			ln = mem_lines[addr[14:6]];
			read_mem32 = ln[addr[5:2]*32 +: 32];
		end
	endfunction

	function [63:0] read_mem64;
		input [31:0] addr;
		begin
			read_mem64 = {read_mem32(addr + 32'd4), read_mem32(addr)};
		end
	endfunction

	task check32;
		input [8*40-1:0] msg;
		input [31:0] got;
		input [31:0] exp;
		begin
			if (got !== exp) begin
				$display("FAIL atg_cp_disp_fixed.%0s: got=%08x exp=%08x", msg, got, exp);
				errors = errors + 1;
			end
		end
	endtask

	task check64;
		input [8*40-1:0] msg;
		input [63:0] got;
		input [63:0] exp;
		begin
			if (got !== exp) begin
				$display("FAIL atg_cp_disp_fixed.%0s: got=%016x exp=%016x", msg, got, exp);
				errors = errors + 1;
			end
		end
	endtask

	task send_pkt;
		input [31:0] h;
		input [31:0] d1, d2, d3, d4, d5, d6, d7, d8, d9;
		reg [7:0] ndw;
		integer t;
		begin
			ndw = h[15:8];
			@(negedge clk);
			disp_hdr = h;
			disp_pkt_clr = 1'b1;
			@(negedge clk);
			disp_pkt_clr = 1'b0;
			if (ndw >= 8'd2) begin disp_pay_we = 1; disp_pay_idx = 4'd0; disp_pay_data = d1; @(negedge clk); end
			if (ndw >= 8'd3) begin disp_pay_we = 1; disp_pay_idx = 4'd1; disp_pay_data = d2; @(negedge clk); end
			if (ndw >= 8'd4) begin disp_pay_we = 1; disp_pay_idx = 4'd2; disp_pay_data = d3; @(negedge clk); end
			if (ndw >= 8'd5) begin disp_pay_we = 1; disp_pay_idx = 4'd3; disp_pay_data = d4; @(negedge clk); end
			if (ndw >= 8'd6) begin disp_pay_we = 1; disp_pay_idx = 4'd4; disp_pay_data = d5; @(negedge clk); end
			if (ndw >= 8'd7) begin disp_pay_we = 1; disp_pay_idx = 4'd5; disp_pay_data = d6; @(negedge clk); end
			if (ndw >= 8'd8) begin disp_pay_we = 1; disp_pay_idx = 4'd6; disp_pay_data = d7; @(negedge clk); end
			if (ndw >= 8'd9) begin disp_pay_we = 1; disp_pay_idx = 4'd7; disp_pay_data = d8; @(negedge clk); end
			if (ndw >= 8'd10)begin disp_pay_we = 1; disp_pay_idx = 4'd8; disp_pay_data = d9; @(negedge clk); end
			disp_pay_we = 1'b0;
			repeat (5) @(negedge clk);
			#1;
			if (disp_pkt_invalid || disp_pkt_absent) begin
				$display("FAIL atg_cp_disp_fixed: decode fault op=%02x inv=%b abs=%b",
					h[7:0], disp_pkt_invalid, disp_pkt_absent);
				errors = errors + 1;
			end else begin
				t = 0;
				while (!disp_enq_ready && t < 500) begin
					@(negedge clk);
					t = t + 1;
				end
				disp_enq_valid = 1'b1;
				@(negedge clk);
				disp_enq_valid = 1'b0;
			end
		end
	endtask

	task wait_comp64;
		input [31:0] comp_pa;
		input [63:0] exp_val;
		input [8*40-1:0] msg;
		integer t;
		begin
			t = 0;
			while (read_mem64(comp_pa) === 64'd0 && t < 5000) begin
				@(posedge clk);
				t = t + 1;
			end
			check64(msg, read_mem64(comp_pa), exp_val);
		end
	endtask

	/* A GhciDisplayModeDesc at 0x1200: 64 bytes. */
	task put_desc;
		input [31:0] pclk;
		input [15:0] ha, hss, hse, ht, va, vss, vse, vt;
		input [31:0] flags;
		begin
			for (k = 0; k < 16; k = k + 1)
				write_mem32(32'h1200 + k * 4, 32'd0);
			write_mem32(32'h1200, 32'd64);
			write_mem32(32'h1204, pclk);
			write_mem32(32'h1208, {hss, ha});
			write_mem32(32'h120C, {ht, hse});
			write_mem32(32'h1210, {vss, va});
			write_mem32(32'h1214, {vt, vse});
			write_mem32(32'h1218, flags);
		end
	endtask

	/* 0x52 at 0x1200 with completion at comp; status, pclk, id expected. */
	task set_mode;
		input check_only;
		input [31:0] comp;
		input [7:0] cval;
		input [63:0] exp_comp;
		input [31:0] exp_st, exp_pclk, exp_id;
		input [8*40-1:0] msg;
		begin
			write_mem32(32'h121C, 32'hDEAD);
			write_mem32(32'h1220, 32'hDEAD);
			write_mem32(32'h1224, 32'hDEAD);
			send_pkt({8'h01, 7'd0, check_only, 8'd8, 8'h52}, 32'd0, 32'h1200, 0, comp, 0, {24'd0, cval}, 0, 0, 0);
			wait_comp64(comp, exp_comp, msg);
			check32(msg, read_mem32(32'h121C), exp_st);
			check32(msg, read_mem32(32'h1220), exp_pclk);
			check32(msg, read_mem32(32'h1224), exp_id);
		end
	endtask

	initial begin
		for (k = 0; k < 512; k = k + 1) begin
			mem_lines[k] = 512'd0;
			wr_at[k] = 0;
		end
		repeat (5) @(negedge clk);
		rst_n = 1'b1;
		repeat (3) @(negedge clk);

		/* 0x56 EVENT_SETUP: ring at 0x2000, 4 slots. */
		send_pkt({16'h0301, 8'd7, 8'h56}, 32'd0, 32'h2000, 0, 32'h001F_0004, 32'h1838, 0, 0, 0, 0);
		wait_comp64(32'h1838, 64'd1, "event_setup");

		/* 0x53 before a mode: no mode (mode_id ~0), disabled. */
		send_pkt({16'h0100, 8'd9, 8'h53}, 32'd0, 32'h1A00, 0, 32'd128, 32'h1840, 0, 32'hD0, 0, 0);
		wait_comp64(32'h1840, 64'hD0, "qstate0_comp");
		check32("qstate0_bytes", read_mem32(32'h1A00), 32'd128);
		check32("qstate0_enable", read_mem32(32'h1A04) & 32'h0001_0000, 32'd0);
		check32("qstate0_connected", read_mem32(32'h1A04) & 32'h0010_0000, 32'h0010_0000);
		check32("qstate0_ev_ring_en", read_mem32(32'h1A0C) & 32'h0001_0000, 32'h0001_0000);
		check32("qstate0_mode_bytes", read_mem32(32'h1A40), 32'd64);
		check32("qstate0_pclk", read_mem32(32'h1A44), 32'd0);
		check32("qstate0_hactive", read_mem32(32'h1A48), 32'd0);
		check32("qstate0_mode_id", read_mem32(32'h1A64), 32'hFFFF_FFFF);

		/* 0x55: one mode, 640x480 at the board's pixel clock. */
		send_pkt({16'h0300, 8'd9, 8'h55}, 32'd0, 32'h1000, 0, 32'd4, 32'h1800, 0, 32'hAA, 0, 0);
		wait_comp64(32'h1800, 64'hAA, "qmodes_comp");
		check32("qmodes_total", read_mem32(32'h1000), 32'd1);
		check32("qmodes_ret", read_mem32(32'h1004), 32'd1);
		check32("qmodes_m0_pclk", read_mem32(32'h1044), PCLK);
		check32("qmodes_m0_h", read_mem32(32'h1048), {16'd656, 16'd640});
		check32("qmodes_m0_ht", read_mem32(32'h104C), {16'd800, 16'd752});
		check32("qmodes_m0_v", read_mem32(32'h1050), {16'd490, 16'd480});
		check32("qmodes_m0_vt", read_mem32(32'h1054), {16'd525, 16'd492});
		check32("qmodes_m0_flags", read_mem32(32'h1058), 32'd0);
		check32("qmodes_m1_pclk", read_mem32(32'h1084), 32'd0);

		/* 0x52 INVALID_DESC: a reserved word, vactive 0, struct_bytes, flags. */
		put_desc(PCLK, 640, 656, 752, 800, 480, 490, 492, 525, 0);
		write_mem32(32'h123C, 32'h1);
		set_mode(1, 32'h1808, 8'hB0, 64'hB0, 32'd3, 32'd0, 32'hFFFF_FFFF, "inv_reserved");
		put_desc(PCLK, 640, 656, 752, 800, 0, 490, 492, 525, 0);
		set_mode(1, 32'h1810, 8'hB1, 64'hB1, 32'd3, 32'd0, 32'hFFFF_FFFF, "inv_vactive0");
		put_desc(PCLK, 640, 656, 752, 800, 480, 490, 492, 525, 32'h4);
		set_mode(1, 32'h1818, 8'hB2, 64'hB2, 32'd3, 32'd0, 32'hFFFF_FFFF, "inv_flags");
		put_desc(PCLK, 640, 656, 752, 800, 480, 490, 492, 525, 0);
		write_mem32(32'h1200, 32'd60);
		set_mode(1, 32'h1820, 8'hB3, 64'hB3, 32'd3, 32'd0, 32'hFFFF_FFFF, "inv_struct_bytes");
		/* UNSUPPORTED: another mode, another pixel clock, a non-monotonic
		 * timing (INVALID_DESC in the full CP: the simplification). */
		put_desc(32'd40000, 800, 840, 968, 1056, 600, 601, 605, 628, 0);
		set_mode(1, 32'h1828, 8'hB4, 64'hB4, 32'd1, 32'd0, 32'hFFFF_FFFF, "unsup_800x600");
		put_desc(32'd25200, 640, 656, 752, 800, 480, 490, 492, 525, 0);
		set_mode(1, 32'h1830, 8'hB5, 64'hB5, 32'd1, 32'd0, 32'hFFFF_FFFF, "unsup_pclk");
		put_desc(PCLK, 640, 656, 752, 800, 480, 490, 492, 480, 0);
		set_mode(1, 32'h1848, 8'hB6, 64'hB6, 32'd1, 32'd0, 32'hFFFF_FFFF, "unsup_nonmonotonic");
		/* CHECK_ONLY OK: no mode set. */
		put_desc(PCLK, 640, 656, 752, 800, 480, 490, 492, 525, 0);
		set_mode(1, 32'h1850, 8'hB7, 64'hB7, 32'd0, PCLK, 32'd0, "check_only_ok");
		send_pkt({16'h0100, 8'd9, 8'h53}, 32'd0, 32'h1A00, 0, 32'd128, 32'h1858, 0, 32'hD1, 0, 0);
		wait_comp64(32'h1858, 64'hD1, "qstate1_comp");
		check32("qstate1_mode_id", read_mem32(32'h1A64), 32'hFFFF_FFFF);
		/* OK: the mode is set; the DC's mode registers are not written. */
		set_mode(0, 32'h1860, 8'hB8, 64'hB8, 32'd0, PCLK, 32'd0, "set_mode_ok");
		check32("pclk_id_before_status", (wr_pc != 0 && wr_pc < wr_st) ? 32'd1 : 32'd0, 32'd1);

		/* 0x51 FLIP while disabled (taken at once), with a record. */
		send_pkt({16'h0000, 8'd10, 8'h51}, 32'd0, 32'h4000, 0, 32'd2560, 32'h20, 32'h28, 32'h111, 32'h1900, 0);
		repeat (20) @(negedge clk);
		check32("flip_base", dc_regs[8], 32'h4000);

		/* 0x50 DISP_SET ENABLE=1: the record before the completion. */
		send_pkt({16'h0301, 8'd6, 8'h50}, 32'd0, 32'h1868, 0, 32'hC0, 0, 0, 0, 0, 0);
		wait_comp64(32'h1868, 64'hC0, "disp_set_comp");
		check32("rec_val", read_mem32(32'h1900), 32'h111);
		check32("rec_fc", read_mem32(32'h1904), frame_count);
		check32("rec_before_comp", (wr_at[32'h1900 >> 6] != 0 && wr_at[32'h1900 >> 6] < wr_at[32'h1868 >> 6]) ?
			32'd1 : 32'd0, 32'd1);
		check32("dc_enable", dc_regs[4] & 32'h1, 32'h1);

		/* 0x53 after: enabled, the mode embedded, mode_id 0. */
		dc_idle = 1'b0;
		send_pkt({16'h0100, 8'd9, 8'h53}, 32'd0, 32'h1A00, 0, 32'd128, 32'h1870, 0, 32'hD2, 0, 0);
		wait_comp64(32'h1870, 64'hD2, "qstate2_comp");
		check32("qstate2_enable", read_mem32(32'h1A04) & 32'h0001_0000, 32'h0001_0000);
		check32("qstate2_fb", read_mem32(32'h1A20), 32'h4000);
		check32("qstate2_stride", read_mem32(32'h1A28), 32'd2560);
		check32("qstate2_pclk", read_mem32(32'h1A44), PCLK);
		check32("qstate2_h", read_mem32(32'h1A48), {16'd656, 16'd640});
		check32("qstate2_ht", read_mem32(32'h1A4C), {16'd800, 16'd752});
		check32("qstate2_v", read_mem32(32'h1A50), {16'd490, 16'd480});
		check32("qstate2_vt", read_mem32(32'h1A54), {16'd525, 16'd492});
		check32("qstate2_flags", read_mem32(32'h1A58), 32'd0);
		check32("qstate2_actual_pclk", read_mem32(32'h1A60), PCLK);
		check32("qstate2_mode_id", read_mem32(32'h1A64), 32'd0);

		/* 0x52 while enabled: ENABLED, completion status 1. */
		set_mode(0, 32'h1878, 8'hC1, 64'h0100_0000_0000_00C1, 32'd2, 32'd0, 32'hFFFF_FFFF, "set_mode_enabled");

		check32("mode_reg_writes", mode_reg_writes, 32'd0);
		if (errors == 0)
			$display("PASS atg_cp_disp_fixed");
		else
			$display("FAIL atg_cp_disp_fixed with %0d errors", errors);
		$finish;
	end
endmodule
