/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_multi_tb: Full-set DC & multi-DC (NUM_DC=2) verification testbench.
 * Covers:
 *   1. atg_cp_caps Word 21..25 (ARBITRARY_PCLK, TMDS_SCRAMBLE, HAS_SENSE, DISPLAY_COUNT=2, 4K limits)
 *   2. atg_cp_disp (NUM_DC=2, ARBITRARY_PCLK=1, TMDS_SCRAMBLE=1) + 2 real atg_dc instances:
 *      - display_id >= NUM_DC -> disp_pkt_invalid
 *      - Arbitrary 1080p@148.5 MHz on DC0 (scramble_en=0) and 4K@594 MHz on DC1 (scramble_en=1)
 *      - Out-of-range pclk -> UNSUPPORTED
 *      - Independent FLIP & QUERY_STATE routing for display_id=0 and display_id=1
 *   3. atg_dc_tmds #(.HAS_SCRAMBLE(1)) scramble/unscramble verification
 *   4. atg_dc_mode #(.HAS_SENSE(1)) external hpd_i sink sense & ev_hotplug
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_multi_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg pclk = 1'b0;
	reg prst_n = 1'b0;
	always #5 clk = !clk;
	always #10 pclk = !pclk;

	integer errors = 0;

	task check32;
		input [8*40-1:0] name;
		input [31:0] got;
		input [31:0] exp;
		begin
			if (got !== exp) begin
				$display("FAIL %0s: got=0x%08x exp=0x%08x", name, got, exp);
				errors = errors + 1;
			end
		end
	endtask

	/* 1. atg_cp_caps full-set + NUM_DC=2 */
	reg [8:0] cap_ridx = 9'd0;
	wire [31:0] cap_rdata;
	atg_cp_caps #(
		.HAS_DISP(1),
		.NUM_DC(2),
		.DC_HAS_CURSOR(1),
		.DC_HAS_I2C(1),
		.DC_FIXED_VGA(0),
		.DC_ARBITRARY_PCLK(1),
		.DC_TMDS_SCRAMBLE(1),
		.DC_HAS_SENSE(1),
		.DC_PCLK_MIN_KHZ(32'd25000),
		.DC_PCLK_MAX_KHZ(32'd600000),
		.DC_MAX_HACTIVE(16'd3840),
		.DC_MAX_HTOTAL(16'd4400),
		.DC_MAX_VACTIVE(16'd2160),
		.DC_MAX_VTOTAL(16'd2250)
	) u_caps (
		.clk(clk), .rst_n(rst_n),
		.r_idx(cap_ridx), .r_data(cap_rdata),
		.fmt_idx(8'd0), .fmt_val(),
		.device_caps(), .ext_cap_feature(), .ext_cap_fmt0(),
		.resident_warps(), .native_isa_id(), .gclk_hz(),
		.vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.boot_caps(), .extcap_present(), .fmt_limits()
	);

	/* 2. atg_cp_disp (NUM_DC=2) + 2 real atg_dc instances */
	reg        disp_pkt_clr = 1'b0;
	reg        disp_pay_we = 1'b0;
	reg [3:0]  disp_pay_idx = 4'd0;
	reg [31:0] disp_pay_data = 32'd0;
	reg [31:0] disp_hdr = 32'd0;
	reg        disp_enq_valid = 1'b0;
	wire       disp_enq_ready, disp_pkt_invalid, disp_pkt_absent;

	wire [1:0]  d_we;
	wire [5:0]  d_idx, d_ridx;
	wire [31:0] d_wdata, d_wmask;
	wire [63:0] d_rdata;
	wire [1:0]  flip_valid;
	wire        flip_plane;
	wire [31:0] flip_base;
	wire [3:0]  taken, taken_cancel, dc_pending;
	wire [1:0]  dc_idle;
	wire [63:0] frame_count;
	wire [3:0]  dc_err;
	wire [5:0]  dc_ev;

	wire        amb_req_valid, amb_req_write;
	wire [25:0] amb_req_line;
	wire [63:0] amb_req_be;
	wire [511:0] amb_req_wdata;
	wire [7:0]  amb_req_tag;
	reg         amb_rsp_valid = 1'b0;
	reg         amb_rsp_write = 1'b0;
	reg [7:0]   amb_rsp_tag = 8'd0;
	reg [511:0] amb_rsp_rdata = 512'd0;

	/* Simple 64-byte-line RAM (256 KB = 4096 lines) */
	reg [511:0] mem [0:4095];
	integer mi;

	always @(posedge clk) begin
		amb_rsp_valid <= 1'b0;
		if (amb_req_valid) begin
			amb_rsp_valid <= 1'b1;
			amb_rsp_write <= amb_req_write;
			amb_rsp_tag   <= amb_req_tag;
			if (amb_req_write) begin
				for (mi = 0; mi < 64; mi = mi + 1) begin
					if (amb_req_be[mi])
						mem[amb_req_line[11:0]][mi*8 +: 8] <= amb_req_wdata[mi*8 +: 8];
				end
			end else begin
				amb_rsp_rdata <= mem[amb_req_line[11:0]];
			end
		end
	end

	atg_cp_disp #(
		.ADDR_W(32), .LINE_BYTES(64), .LINE_SHIFT(6),
		.NUM_DC(2),
		.NPLANES(2), .HAS_CURSOR(1), .HAS_I2C(0),
		.FIXED_VGA(0),
		.ARBITRARY_PCLK(1),
		.TMDS_SCRAMBLE(1),
		.HAS_SENSE(1),
		.PCLK_MIN_KHZ(32'd25000),
		.PCLK_MAX_KHZ(32'd600000),
		.MAX_HACTIVE(16'd3840),
		.MAX_HTOTAL(16'd4400),
		.MAX_VACTIVE(16'd2160),
		.MAX_VTOTAL(16'd2250),
		.HOST_LIMIT(32'h00040000)
	) u_disp (
		.clk(clk), .rst_n(rst_n),
		.lc_state(3'd1), .cp_halted(1'b0), .cp_faulted(1'b0),
		.disp_reset_wait(1'b0), .disp_reset_pulse(1'b0),
		.disp_reset_busy(), .disp_wait(),
		.disp_pkt_clr(disp_pkt_clr), .disp_pay_we(disp_pay_we),
		.disp_pay_idx(disp_pay_idx), .disp_pay_data(disp_pay_data),
		.disp_hdr(disp_hdr), .disp_enq_valid(disp_enq_valid),
		.disp_enq_ready(disp_enq_ready),
		.disp_pkt_invalid(disp_pkt_invalid), .disp_pkt_absent(disp_pkt_absent),
		.seq_tag(8'd0),
		.submit_epoch(32'd0), .done_epoch(32'd0),
		.aperture_base(32'd0), .aperture_limit(32'h00040000),
		.timestamp_lo(32'h12345678), .timestamp_hi(32'd0),
		.disp_takeover(),
		.d_we(d_we), .d_idx(d_idx), .d_wdata(d_wdata), .d_wmask(d_wmask),
		.d_ridx(d_ridx), .d_rdata(d_rdata),
		.flip_valid(flip_valid), .flip_plane(flip_plane), .flip_base(flip_base),
		.taken(taken), .taken_cancel(taken_cancel), .dc_pending(dc_pending),
		.dc_idle(dc_idle), .frame_count(frame_count), .dc_err(dc_err), .dc_ev(dc_ev),
		.req_valid(amb_req_valid), .req_ready(1'b1), .req_write(amb_req_write),
		.req_line(amb_req_line), .req_be(amb_req_be), .req_wdata(amb_req_wdata),
		.req_tag(amb_req_tag), .rsp_valid(amb_rsp_valid), .rsp_write(amb_rsp_write),
		.rsp_tag(amb_rsp_tag), .rsp_rdata(amb_rsp_rdata), .rsp_error(1'b0),
		.ev_flip(), .disp_irq()
	);

	wire [31:0] dc0_pclk_khz, dc1_pclk_khz;
	wire [29:0] dc0_tmds, dc1_tmds;
	wire [1:0]  dc_vblank, dc_ev_err, dc_ev_hp;
	assign dc_ev = {dc_ev_hp[1], dc_ev_err[1], dc_vblank[1], dc_ev_hp[0], dc_ev_err[0], dc_vblank[0]};

	atg_dc #(
		.HAS_I2C(0), .HAS_CURSOR(1), .LINE_BYTES(64), .LINE_SHIFT(6),
		.ARBITRARY_PCLK(1), .TMDS_SCRAMBLE(1), .HAS_SENSE(1)
	) u_dc0 (
		.clk(clk), .rst_n(rst_n), .pclk(pclk), .prst_n(prst_n),
		.d_we(d_we[0]), .d_idx(d_idx), .d_wdata(d_wdata), .d_wmask(d_wmask),
		.d_ridx(d_ridx), .d_rdata(d_rdata[31:0]),
		.flip_valid(flip_valid[0]), .flip_plane(flip_plane), .flip_base(flip_base),
		.taken(taken[1:0]), .taken_cancel(taken_cancel[1:0]), .pending(dc_pending[1:0]),
		.dc_err(dc_err[1:0]), .idle(dc_idle[0]), .frame_count(frame_count[31:0]),
		.ev_vblank(dc_vblank[0]), .ev_error(dc_ev_err[0]), .ev_hotplug(dc_ev_hp[0]),
		.irq_display(), .pclk_sel(), .pclk_khz(dc0_pclk_khz),
		.dc_urgent(), .dc_panic(),
		.req_valid(), .req_ready(1'b1), .req_write(), .req_line(), .req_be(), .req_wdata(), .req_tag(),
		.rsp_valid(1'b0), .rsp_write(1'b0), .rsp_tag(8'd0), .rsp_rdata(512'd0), .rsp_error(1'b0),
		.tmds(dc0_tmds), .px_rgb(), .px_de(), .px_hs(), .px_vs(),
		.scl_t(), .scl_i(1'b1), .sda_t(), .sda_i(1'b1), .hpd_i(1'b1)
	);

	atg_dc #(
		.HAS_I2C(0), .HAS_CURSOR(1), .LINE_BYTES(64), .LINE_SHIFT(6),
		.ARBITRARY_PCLK(1), .TMDS_SCRAMBLE(1), .HAS_SENSE(1)
	) u_dc1 (
		.clk(clk), .rst_n(rst_n), .pclk(pclk), .prst_n(prst_n),
		.d_we(d_we[1]), .d_idx(d_idx), .d_wdata(d_wdata), .d_wmask(d_wmask),
		.d_ridx(d_ridx), .d_rdata(d_rdata[63:32]),
		.flip_valid(flip_valid[1]), .flip_plane(flip_plane), .flip_base(flip_base),
		.taken(taken[3:2]), .taken_cancel(taken_cancel[3:2]), .pending(dc_pending[3:2]),
		.dc_err(dc_err[3:2]), .idle(dc_idle[1]), .frame_count(frame_count[63:32]),
		.ev_vblank(dc_vblank[1]), .ev_error(dc_ev_err[1]), .ev_hotplug(dc_ev_hp[1]),
		.irq_display(), .pclk_sel(), .pclk_khz(dc1_pclk_khz),
		.dc_urgent(), .dc_panic(),
		.req_valid(), .req_ready(1'b1), .req_write(), .req_line(), .req_be(), .req_wdata(), .req_tag(),
		.rsp_valid(1'b0), .rsp_write(1'b0), .rsp_tag(8'd0), .rsp_rdata(512'd0), .rsp_error(1'b0),
		.tmds(dc1_tmds), .px_rgb(), .px_de(), .px_hs(), .px_vs(),
		.scl_t(), .scl_i(1'b1), .sda_t(), .sda_i(1'b1), .hpd_i(1'b1)
	);

	/* 3. TMDS scrambler check */
	reg [23:0] scr_rgb = 24'd0;
	reg scr_de = 1'b0;
	wire [29:0] scr_tmds, raw_tmds;
	atg_dc_tmds #(.HAS_SCRAMBLE(1)) u_tmds_scr (
		.clk(pclk), .rst_n(prst_n), .rgb(scr_rgb), .de(scr_de), .hs(1'b0), .vs(1'b0),
		.scramble_en(1'b1), .tmds(scr_tmds)
	);
	atg_dc_tmds #(.HAS_SCRAMBLE(1)) u_tmds_raw (
		.clk(pclk), .rst_n(prst_n), .rgb(scr_rgb), .de(scr_de), .hs(1'b0), .vs(1'b0),
		.scramble_en(1'b0), .tmds(raw_tmds)
	);

	/* 4. HPD sense check */
	reg hpd_drv = 1'b1;
	wire sense_conn, sense_hp;
	atg_dc_mode #(.HAS_SENSE(1)) u_mode_sense (
		.clk(clk), .rst_n(rst_n), .dc_reset(1'b0),
		.d_we(1'b0), .d_idx(6'd0), .d_wdata(32'd0), .d_wmask(32'd0), .d_ridx(6'd0),
		.d_rdata(), .hpd_i(hpd_drv), .connected(sense_conn), .ev_hotplug(sense_hp),
		.cur_pos(), .cur_show(), .cursor_base(32'd0)
	);

	task send_pkt;
		input [31:0] hdr;
		input [31:0] w1, w2, w3, w4, w5, w6, w7, w8, w9;
		reg [31:0] dw [1:9];
		integer k;
		begin
			dw[1]=w1; dw[2]=w2; dw[3]=w3; dw[4]=w4; dw[5]=w5;
			dw[6]=w6; dw[7]=w7; dw[8]=w8; dw[9]=w9;
			@(negedge clk);
			disp_hdr = hdr;
			disp_pkt_clr = 1'b1;
			@(negedge clk);
			disp_pkt_clr = 1'b0;
			for (k = 1; k < hdr[15:8]; k = k + 1) begin
				disp_pay_we = 1'b1;
				disp_pay_idx = k - 1;
				disp_pay_data = dw[k];
				@(negedge clk);
			end
			disp_pay_we = 1'b0;
			while (!disp_enq_ready) @(negedge clk);
			disp_enq_valid = 1'b1;
			@(negedge clk);
			disp_enq_valid = 1'b0;
		end
	endtask

	task write_mem32;
		input [31:0] addr;
		input [31:0] val;
		begin
			mem[addr[17:6]][addr[5:2]*32 +: 32] = val;
		end
	endtask

	function [31:0] read_mem32;
		input [31:0] addr;
		begin
			read_mem32 = mem[addr[17:6]][addr[5:2]*32 +: 32];
		end
	endfunction

	task wait_mem32;
		input [31:0] addr;
		input [31:0] exp;
		input [8*32-1:0] label;
		integer t;
		begin
			t = 0;
			while (read_mem32(addr) !== exp && t < 500) begin
				@(posedge clk);
				t = t + 1;
			end
			check32(label, read_mem32(addr), exp);
		end
	endtask

	integer hp_seen = 0;
	always @(posedge clk) begin
		if (sense_hp) hp_seen = hp_seen + 1;
	end

	initial begin
		for (mi = 0; mi < 4096; mi = mi + 1)
			mem[mi] = 512'd0;
		repeat (10) @(posedge clk);
		rst_n = 1'b1;
		prst_n = 1'b1;
		repeat (5) @(posedge clk);

		/* 1. Check Word 21..25 */
		cap_ridx = 9'd21; #1; check32("cap_w21_pclk_min", cap_rdata, 32'd25000);
		cap_ridx = 9'd22; #1; check32("cap_w22_pclk_max", cap_rdata, 32'd600000);
		cap_ridx = 9'd23; #1; check32("cap_w23_info", cap_rdata, 32'h025F03E8);
		cap_ridx = 9'd24; #1; check32("cap_w24_lim_h", cap_rdata, {16'd4400, 16'd3840});
		cap_ridx = 9'd25; #1; check32("cap_w25_lim_v", cap_rdata, {16'd2250, 16'd2160});

		/* 2a. Out-of-range display_id=2 -> disp_pkt_invalid */
		@(negedge clk);
		disp_hdr = {16'h0001, 8'd6, 8'h50};
		disp_pkt_clr = 1'b1; @(negedge clk); disp_pkt_clr = 1'b0;
		disp_pay_we = 1'b1; disp_pay_idx = 4'd0; disp_pay_data = 32'd2; @(negedge clk);
		disp_pay_we = 1'b0; repeat (5) @(negedge clk); #1;
		check32("disp_id_2_invalid", {31'd0, disp_pkt_invalid}, 32'd1);

		/* 2b. Arbitrary 1080p@148500 kHz on DC0 (mode_buf at 0x1000) */
		write_mem32(32'h1000, 32'd64);
		write_mem32(32'h1004, 32'd148500);
		write_mem32(32'h1008, {16'd2008, 16'd1920});
		write_mem32(32'h100C, {16'd2200, 16'd2052});
		write_mem32(32'h1010, {16'd1084, 16'd1080});
		write_mem32(32'h1014, {16'd1125, 16'd1089});
		write_mem32(32'h1018, 32'd3);
		send_pkt({16'h0100, 8'd8, 8'h52}, 32'd0, 32'h1000, 0, 32'h1800, 0, 32'h11, 0, 0, 0);
		wait_mem32(32'h1800, 32'h11, "dc0_set_mode_comp");
		check32("dc0_mode_st", read_mem32(32'h101C), 32'd0);
		check32("dc0_mode_id", read_mem32(32'h1024), 32'hFFFF_FFFF);
		check32("dc0_pclk_khz", dc0_pclk_khz, 32'd148500);
		check32("dc0_scramble_off", {31'd0, u_dc0.regs.scramble_en}, 32'd0);

		/* 2c. Arbitrary 4K@594000 kHz on DC1 (mode_buf at 0x1100) */
		write_mem32(32'h1100, 32'd64);
		write_mem32(32'h1104, 32'd594000);
		write_mem32(32'h1108, {16'd4016, 16'd3840});
		write_mem32(32'h110C, {16'd4400, 16'd4104});
		write_mem32(32'h1110, {16'd2168, 16'd2160});
		write_mem32(32'h1114, {16'd2250, 16'd2178});
		write_mem32(32'h1118, 32'd3);
		send_pkt({16'h0100, 8'd8, 8'h52}, 32'd1, 32'h1100, 0, 32'h1810, 0, 32'h22, 0, 0, 0);
		wait_mem32(32'h1810, 32'h22, "dc1_set_mode_comp");
		check32("dc1_mode_st", read_mem32(32'h111C), 32'd0);
		check32("dc1_mode_id", read_mem32(32'h1124), 32'hFFFF_FFFF);
		check32("dc1_pclk_khz", dc1_pclk_khz, 32'd594000);
		check32("dc1_scramble_on", {31'd0, u_dc1.regs.scramble_en}, 32'd1);

		/* 2d. Out-of-range 700000 kHz -> UNSUPPORTED (1) */
		write_mem32(32'h1200, 32'd64);
		write_mem32(32'h1204, 32'd700000);
		write_mem32(32'h1208, {16'd4016, 16'd3840});
		write_mem32(32'h120C, {16'd4400, 16'd4104});
		write_mem32(32'h1210, {16'd2168, 16'd2160});
		write_mem32(32'h1214, {16'd2250, 16'd2178});
		write_mem32(32'h1218, 32'd3);
		send_pkt({16'h0101, 8'd8, 8'h52}, 32'd0, 32'h1200, 0, 32'h1820, 0, 32'h33, 0, 0, 0);
		wait_mem32(32'h1820, 32'h33, "dc0_unsup_comp");
		check32("dc0_unsup_st", read_mem32(32'h121C), 32'd1);

		/* 2e. Enable DC1 & FLIP to FB1=0x20000 on display_id=1, then QUERY_STATE(1) */
		send_pkt({16'h0101, 8'd6, 8'h50}, 32'd1, 32'h1830, 0, 32'h44, 0, 0, 0, 0, 0);
		wait_mem32(32'h1830, 32'h44, "dc1_enable_comp");
		send_pkt({16'h0000, 8'd10, 8'h51}, 32'd1, 32'h20000, 0, 32'd15360, 32'h28, 32'h0A, 32'h77, 32'h1900, 0);
		wait_mem32(32'h1900, 32'h77, "dc1_flip_rec");
		send_pkt({16'h0100, 8'd9, 8'h53}, 32'd1, 32'h2000, 0, 32'd128, 32'h1840, 0, 32'h55, 0, 0);
		wait_mem32(32'h1840, 32'h55, "dc1_qstate_comp");
		check32("dc1_qstate_id", read_mem32(32'h2008), 32'd1);
		check32("dc1_qstate_fb", read_mem32(32'h2020), 32'h20000);
		check32("dc1_qstate_pclk", read_mem32(32'h2044), 32'd594000);

		/* 3. TMDS scrambler differs from unscrambled during DE */
		@(negedge pclk);
		scr_de = 1'b1; scr_rgb = 24'hA55A3C;
		repeat (6) @(posedge pclk); #1;
		if (scr_tmds === raw_tmds) begin
			$display("FAIL tmds_scramble: scr_tmds == raw_tmds (0x%08x)", scr_tmds);
			errors = errors + 1;
		end

		/* 4. External HPD sense */
		@(negedge clk); hpd_drv = 1'b0;
		repeat (6) @(posedge clk); #1;
		check32("hpd_low_conn", {31'd0, sense_conn}, 32'd0);
		@(negedge clk); hpd_drv = 1'b1;
		repeat (6) @(posedge clk); #1;
		check32("hpd_high_conn", {31'd0, sense_conn}, 32'd1);
		if (hp_seen < 2) begin
			$display("FAIL hpd_ev_hotplug: hp_seen=%0d", hp_seen);
			errors = errors + 1;
		end

		if (errors == 0)
			$display("PASS atg_dc_multi");
		else
			$display("FAIL atg_dc_multi (%0d errors)", errors);
		$finish;
	end
endmodule

`default_nettype wire
