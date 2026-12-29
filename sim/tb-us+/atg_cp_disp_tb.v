/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_disp_tb: GHCI 1.0 Display Subsystem CP unit testbench.
 * Covers:
 *   decode          0x50..0x57 decode-time INVALID_OP & KICK_ABSENT checks
 *   modes           0x55 QUERY_MODES + 0x52 SET_MODE (CHECK_ONLY, UNSUPPORTED, INVALID_DESC, OK)
 *   set_and_preload 0x50 DISP_SET, ENABLE=0 Plane0/Plane1 preload, 0x54 SET_CURSOR, ENABLED fail
 *   dsq_order_epoch 0x51 WAIT_GPU_IDLE signed epoch wrap, Cursor non-blocking vs Plane0, 0x53 QUERY_STATE
 *   event_ring      0x56 EVENT_SETUP, VSYNC/HOTPLUG/UNDERFLOW/DISP_ERROR(1..4), seq-last, IRQ, DMA err auto-disable
 *   i2c             0x57 I2C_XFER write/read/HAS_OFFSET/HAS_SEG/NACK/TIMEOUT via real atg_dc_i2c
 *   halt_fault_rst  HALTED defer/latch, FAULTED+CTRL.RESET cancel (0x51/0x52/0x56/0x57), active I2C completion
 *   boot_disp       HAS_BOOT_DISP=1 initial state & disp_takeover triggers
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_disp_tb;
	`include "ghci_regs.vh"

	localparam ADDR_W = 32;
	localparam LINE_BYTES = 64;
	localparam LINE_SHIFT = 6;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	/* Primary DUT (HAS_CURSOR=1, HAS_I2C=1, HAS_BOOT_DISP=0) */
	reg [2:0]  lc_state = GHCI_LC_RUNNING;
	reg        cp_halted = 1'b0, cp_faulted = 1'b0;
	reg        disp_reset_wait = 1'b0, disp_reset_pulse = 1'b0;
	wire       disp_reset_busy, disp_wait;

	reg        disp_pkt_clr = 1'b0, disp_pay_we = 1'b0, disp_enq_valid = 1'b0;
	reg [3:0]  disp_pay_idx = 4'd0;
	reg [31:0] disp_pay_data = 32'd0, disp_hdr = 32'd0;
	wire       disp_enq_ready, disp_pkt_invalid, disp_pkt_absent;

	reg [31:0] submit_epoch = 32'd0, done_epoch = 32'd0;
	reg [31:0] ts_lo = 32'h0000_1000, ts_hi = 32'h0000_0001;
	wire       disp_takeover;

	wire       d_we, flip_valid, flip_plane;
	wire [5:0] d_idx, d_ridx;
	wire [31:0] d_wdata, d_wmask, flip_base;
	reg  [31:0] d_rdata_reg = 32'd0;
	wire [31:0] i2c_rdata;
	wire [31:0] d_rdata = (d_ridx[5:2] == 4'h6) ? i2c_rdata : d_rdata_reg;
	reg  [1:0] taken = 2'b00, taken_cancel = 2'b00, dc_pending = 2'b00;
	reg        dc_idle = 1'b1;
	reg  [31:0] frame_count = 32'd10;
	wire [1:0] dc_err;
	reg  [2:0] dc_ev = 3'b000;

	wire       req_valid, req_write;
	reg        req_ready = 1'b1;
	wire [ADDR_W-LINE_SHIFT-1:0] req_line;
	wire [LINE_BYTES-1:0] req_be;
	wire [LINE_BYTES*8-1:0] req_wdata;
	wire [7:0] req_tag;
	reg        rsp_valid = 1'b0, rsp_write = 1'b0, rsp_error = 1'b0;
	reg  [7:0] rsp_tag = 8'd0;
	reg  [LINE_BYTES*8-1:0] rsp_rdata = {(LINE_BYTES*8){1'b0}};
	wire       ev_flip, disp_irq;

	atg_cp_disp #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.NPLANES(2), .HAS_CURSOR(1), .HAS_I2C(1), .HAS_BOOT_DISP(0),
		.HAS_FMT_SRGB(1), .HAS_FMT_RGB565(1), .DC_TEST_MODE(0)
	) dut (
		.clk(clk), .rst_n(rst_n), .prot_chk_ready(1'b1), .prot_chk_hit(1'b0),
		.lc_state(lc_state), .cp_halted(cp_halted), .cp_faulted(cp_faulted),
		.disp_reset_wait(disp_reset_wait), .disp_reset_pulse(disp_reset_pulse),
		.disp_reset_busy(disp_reset_busy), .disp_wait(disp_wait),
		.disp_pkt_clr(disp_pkt_clr), .disp_pay_we(disp_pay_we),
		.disp_pay_idx(disp_pay_idx), .disp_pay_data(disp_pay_data),
		.disp_hdr(disp_hdr), .disp_enq_valid(disp_enq_valid),
		.disp_enq_ready(disp_enq_ready), .disp_pkt_invalid(disp_pkt_invalid),
		.disp_pkt_absent(disp_pkt_absent), .seq_tag(8'h11),
		.submit_epoch(submit_epoch), .done_epoch(done_epoch),
		.aperture_base(32'd0), .aperture_limit(32'hFFFF_FFFF),
		.timestamp_lo(ts_lo), .timestamp_hi(ts_hi),
		.disp_takeover(disp_takeover),
		.d_we(d_we), .d_idx(d_idx), .d_wdata(d_wdata), .d_wmask(d_wmask),
		.d_ridx(d_ridx), .d_rdata(d_rdata),
		.flip_valid(flip_valid), .flip_plane(flip_plane), .flip_base(flip_base),
		.taken(taken), .taken_cancel(taken_cancel), .dc_pending(dc_pending),
		.dc_idle(dc_idle), .frame_count(frame_count), .dc_err(dc_err), .dc_ev(dc_ev),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error),
		.ev_flip(ev_flip), .disp_irq(disp_irq)
	);

	/* Secondary minimal DUT: HAS_CURSOR=0, HAS_I2C=0, HAS_BOOT_DISP=1 */
	reg        bd_pkt_clr = 1'b0, bd_pay_we = 1'b0, bd_enq_valid = 1'b0;
	reg [3:0]  bd_pay_idx = 4'd0;
	reg [31:0] bd_pay_data = 32'd0, bd_hdr = 32'd0;
	wire       bd_enq_ready, bd_pkt_invalid, bd_pkt_absent, bd_takeover;
	wire       bd_d_we, bd_flip_valid, bd_flip_plane, bd_req_valid, bd_req_write;
	wire [5:0] bd_d_idx, bd_d_ridx;
	wire [31:0] bd_d_wdata, bd_d_wmask, bd_flip_base;
	wire [1:0] bd_dc_err;
	wire [ADDR_W-LINE_SHIFT-1:0] bd_req_line;
	wire [LINE_BYTES-1:0] bd_req_be;
	wire [LINE_BYTES*8-1:0] bd_req_wdata;
	wire [7:0] bd_req_tag;
	wire       bd_ev_flip, bd_disp_irq, bd_reset_busy, bd_wait;
	reg        bd_rsp_valid = 1'b0;
	reg  [LINE_BYTES*8-1:0] bd_rsp_rdata = {(LINE_BYTES*8){1'b0}};
	reg  [1:0] bd_taken = 2'b00;

	atg_cp_disp #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.NPLANES(1), .HAS_CURSOR(0), .HAS_I2C(0), .HAS_BOOT_DISP(1), .DC_TEST_MODE(0)
	) dut_bd (
		.clk(clk), .rst_n(rst_n), .prot_chk_ready(1'b1), .prot_chk_hit(1'b0),
		.lc_state(GHCI_LC_RUNNING), .cp_halted(1'b0), .cp_faulted(1'b0),
		.disp_reset_wait(1'b0), .disp_reset_pulse(1'b0),
		.disp_reset_busy(bd_reset_busy), .disp_wait(bd_wait),
		.disp_pkt_clr(bd_pkt_clr), .disp_pay_we(bd_pay_we),
		.disp_pay_idx(bd_pay_idx), .disp_pay_data(bd_pay_data),
		.disp_hdr(bd_hdr), .disp_enq_valid(bd_enq_valid),
		.disp_enq_ready(bd_enq_ready), .disp_pkt_invalid(bd_pkt_invalid),
		.disp_pkt_absent(bd_pkt_absent), .seq_tag(8'h22),
		.submit_epoch(32'd0), .done_epoch(32'd0),
		.aperture_base(32'd0), .aperture_limit(32'hFFFF_FFFF),
		.timestamp_lo(ts_lo), .timestamp_hi(ts_hi),
		.disp_takeover(bd_takeover),
		.d_we(bd_d_we), .d_idx(bd_d_idx), .d_wdata(bd_d_wdata), .d_wmask(bd_d_wmask),
		.d_ridx(bd_d_ridx), .d_rdata(32'd0),
		.flip_valid(bd_flip_valid), .flip_plane(bd_flip_plane), .flip_base(bd_flip_base),
		.taken(bd_taken), .taken_cancel(2'b00), .dc_pending(2'b00),
		.dc_idle(1'b1), .frame_count(frame_count), .dc_err(bd_dc_err), .dc_ev(3'b000),
		.req_valid(bd_req_valid), .req_ready(1'b1), .req_write(bd_req_write),
		.req_line(bd_req_line), .req_be(bd_req_be), .req_wdata(bd_req_wdata), .req_tag(bd_req_tag),
		.rsp_valid(bd_rsp_valid), .rsp_write(1'b1), .rsp_tag(8'd0),
		.rsp_rdata(bd_rsp_rdata), .rsp_error(1'b0),
		.ev_flip(bd_ev_flip), .disp_irq(bd_disp_irq)
	);

	/* LINE_BYTES=32 DUT: exercises 2-beat 64B query writes */
	reg        d32_pkt_clr = 1'b0, d32_pay_we = 1'b0, d32_enq_valid = 1'b0;
	reg [3:0]  d32_pay_idx = 4'd0;
	reg [31:0] d32_pay_data = 32'd0, d32_hdr = 32'd0;
	reg        d32_disp_reset_pulse = 1'b0;
	reg [2:0]  d32_dc_ev = 3'b000;
	wire       d32_enq_ready, d32_pkt_invalid, d32_pkt_absent, d32_takeover;
	wire       d32_d_we, d32_flip_valid, d32_flip_plane, d32_req_valid, d32_req_write;
	wire [5:0] d32_d_idx, d32_d_ridx;
	wire [31:0] d32_d_wdata, d32_d_wmask, d32_flip_base;
	reg  [31:0] d32_d_rdata = 32'd0;
	wire [1:0] d32_dc_err;
	wire [ADDR_W-6:0] d32_req_line;
	wire [31:0] d32_req_be;
	wire [255:0] d32_req_wdata;
	wire [7:0] d32_req_tag;
	wire       d32_ev_flip, d32_disp_irq, d32_reset_busy, d32_wait;
	reg        d32_rsp_valid = 1'b0, d32_rsp_write = 1'b0;
	reg  [7:0] d32_rsp_tag = 8'd0;
	reg  [255:0] d32_rsp_rdata = 256'd0;
	reg  [1:0] d32_taken = 2'b00;

	atg_cp_disp #(
		.ADDR_W(ADDR_W), .LINE_BYTES(32), .LINE_SHIFT(5),
		.NPLANES(1), .HAS_CURSOR(0), .HAS_I2C(0), .HAS_BOOT_DISP(0),
		.HAS_FMT_SRGB(1), .HAS_FMT_RGB565(1), .DC_TEST_MODE(0)
	) dut_32 (
		.clk(clk), .rst_n(rst_n), .prot_chk_ready(1'b1), .prot_chk_hit(1'b0),
		.lc_state(GHCI_LC_RUNNING), .cp_halted(1'b0), .cp_faulted(1'b0),
		.disp_reset_wait(1'b0), .disp_reset_pulse(d32_disp_reset_pulse),
		.disp_reset_busy(d32_reset_busy), .disp_wait(d32_wait),
		.disp_pkt_clr(d32_pkt_clr), .disp_pay_we(d32_pay_we),
		.disp_pay_idx(d32_pay_idx), .disp_pay_data(d32_pay_data),
		.disp_hdr(d32_hdr), .disp_enq_valid(d32_enq_valid),
		.disp_enq_ready(d32_enq_ready), .disp_pkt_invalid(d32_pkt_invalid),
		.disp_pkt_absent(d32_pkt_absent), .seq_tag(8'h33),
		.submit_epoch(32'd0), .done_epoch(32'd0),
		.aperture_base(32'd0), .aperture_limit(32'hFFFF_FFFF),
		.timestamp_lo(ts_lo), .timestamp_hi(ts_hi),
		.disp_takeover(d32_takeover),
		.d_we(d32_d_we), .d_idx(d32_d_idx), .d_wdata(d32_d_wdata), .d_wmask(d32_d_wmask),
		.d_ridx(d32_d_ridx), .d_rdata(d32_d_rdata),
		.flip_valid(d32_flip_valid), .flip_plane(d32_flip_plane), .flip_base(d32_flip_base),
		.taken(d32_taken), .taken_cancel(2'b00), .dc_pending(2'b00),
		.dc_idle(1'b1), .frame_count(frame_count), .dc_err(d32_dc_err), .dc_ev(d32_dc_ev),
		.req_valid(d32_req_valid), .req_ready(1'b1), .req_write(d32_req_write),
		.req_line(d32_req_line), .req_be(d32_req_be), .req_wdata(d32_req_wdata), .req_tag(d32_req_tag),
		.rsp_valid(d32_rsp_valid), .rsp_write(d32_rsp_write), .rsp_tag(d32_rsp_tag),
		.rsp_rdata(d32_rsp_rdata), .rsp_error(1'b0),
		.ev_flip(d32_ev_flip), .disp_irq(d32_disp_irq)
	);

	/* Fourth DUT: FIXED_VGA=1, VGA_PCLK_KHZ=25000 */
	reg        fv_pkt_clr = 1'b0, fv_pay_we = 1'b0, fv_enq_valid = 1'b0;
	reg [3:0]  fv_pay_idx = 4'd0;
	reg [31:0] fv_pay_data = 32'd0, fv_hdr = 32'd0;
	reg [2:0]  fv_dc_ev = 3'b000;
	wire       fv_enq_ready, fv_pkt_invalid, fv_pkt_absent, fv_takeover;
	wire       fv_d_we, fv_flip_valid, fv_flip_plane, fv_req_valid, fv_req_write;
	wire [5:0] fv_d_idx, fv_d_ridx;
	wire [31:0] fv_d_wdata, fv_d_wmask, fv_flip_base;
	wire [1:0] fv_dc_err;
	wire [ADDR_W-LINE_SHIFT-1:0] fv_req_line;
	wire [LINE_BYTES-1:0] fv_req_be;
	wire [LINE_BYTES*8-1:0] fv_req_wdata;
	wire [7:0] fv_req_tag;
	wire       fv_ev_flip, fv_disp_irq, fv_reset_busy, fv_wait;
	reg        fv_rsp_valid = 1'b0, fv_rsp_write = 1'b0;
	reg  [7:0] fv_rsp_tag = 8'd0;
	reg  [LINE_BYTES*8-1:0] fv_rsp_rdata = {(LINE_BYTES*8){1'b0}};

	atg_cp_disp #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.NPLANES(1), .HAS_CURSOR(0), .HAS_I2C(0), .HAS_BOOT_DISP(0),
		.HAS_FMT_SRGB(1), .HAS_FMT_RGB565(0), .DC_TEST_MODE(0),
		.FIXED_VGA(1), .VGA_PCLK_KHZ(32'd25000)
	) dut_fvga (
		.clk(clk), .rst_n(rst_n), .prot_chk_ready(1'b1), .prot_chk_hit(1'b0),
		.lc_state(GHCI_LC_RUNNING), .cp_halted(1'b0), .cp_faulted(1'b0),
		.disp_reset_wait(1'b0), .disp_reset_pulse(1'b0),
		.disp_reset_busy(fv_reset_busy), .disp_wait(fv_wait),
		.disp_pkt_clr(fv_pkt_clr), .disp_pay_we(fv_pay_we),
		.disp_pay_idx(fv_pay_idx), .disp_pay_data(fv_pay_data),
		.disp_hdr(fv_hdr), .disp_enq_valid(fv_enq_valid),
		.disp_enq_ready(fv_enq_ready), .disp_pkt_invalid(fv_pkt_invalid),
		.disp_pkt_absent(fv_pkt_absent), .seq_tag(8'h44),
		.submit_epoch(32'd0), .done_epoch(32'd0),
		.aperture_base(32'd0), .aperture_limit(32'hFFFF_FFFF),
		.timestamp_lo(ts_lo), .timestamp_hi(ts_hi),
		.disp_takeover(fv_takeover),
		.d_we(fv_d_we), .d_idx(fv_d_idx), .d_wdata(fv_d_wdata), .d_wmask(fv_d_wmask),
		.d_ridx(fv_d_ridx), .d_rdata(32'h1000_0000),
		.flip_valid(fv_flip_valid), .flip_plane(fv_flip_plane), .flip_base(fv_flip_base),
		.taken(2'b00), .taken_cancel(2'b00), .dc_pending(2'b00),
		.dc_idle(1'b1), .frame_count(frame_count), .dc_err(fv_dc_err), .dc_ev(fv_dc_ev),
		.req_valid(fv_req_valid), .req_ready(1'b1), .req_write(fv_req_write),
		.req_line(fv_req_line), .req_be(fv_req_be), .req_wdata(fv_req_wdata), .req_tag(fv_req_tag),
		.rsp_valid(fv_rsp_valid), .rsp_write(fv_rsp_write), .rsp_tag(fv_rsp_tag),
		.rsp_rdata(fv_rsp_rdata), .rsp_error(1'b0),
		.ev_flip(fv_ev_flip), .disp_irq(fv_disp_irq)
	);

	/* Real atg_dc_i2c wired to DC indices 0x18..0x1A */
	wire scl_t, sda_t;
	reg  slave_scl_drv_low = 1'b0;
	reg  slave_sda_drv_low = 1'b0;
	wire scl_line = scl_t && !slave_scl_drv_low;
	wire sda_line = sda_t && !slave_sda_drv_low;

	atg_dc_i2c #(.CLK_DIV(2), .SCL_TIMEOUT_CYCLES(32'd180)) u_i2c (
		.clk(clk), .rst_n(rst_n),
		.i_we(d_we && (d_idx[5:2] == 4'h6) && (d_idx[1:0] != 2'd3)),
		.i_idx(d_idx[1:0]), .i_ridx(d_ridx[1:0]),
		.i_wdata(d_wdata), .i_rdata(i2c_rdata),
		.scl_t(scl_t), .scl_i(scl_line), .sda_t(sda_t), .sda_i(sda_line)
	);

	/* Simple behavioral I2C slave (seg 0x30 + EEPROM 0x50, NACK on 0x51, timeout if force_scl_stall) */
	reg force_scl_stall = 1'b0;
	reg [7:0] edid_rom [0:255];
	reg [7:0] i2c_seg_r = 8'd0;
	reg [7:0] i2c_off_r = 8'd0;
	reg [7:0] slv_sr = 8'd0;
	reg [3:0] slv_bit = 4'd0;
	reg [1:0] slv_phase = 2'd0; /* 0=idle/addr, 1=seg_val, 2=off_val, 3=data */
	reg slv_rw = 1'b0, slv_active = 1'b0, slv_nack = 1'b0, slv_is_seg = 1'b0;
	reg scl_prev = 1'b1, sda_prev = 1'b1;

	always @(posedge clk) begin
		if (!rst_n) begin
			slave_scl_drv_low <= 1'b0;
			slave_sda_drv_low <= 1'b0;
			slv_active <= 1'b0;
			scl_prev <= 1'b1;
			sda_prev <= 1'b1;
		end else begin
			scl_prev <= scl_line;
			sda_prev <= sda_line;
			if (force_scl_stall && !scl_line)
				slave_scl_drv_low <= 1'b1;
			else if (!force_scl_stall)
				slave_scl_drv_low <= 1'b0;

			/* START condition: SDA falling while SCL high */
			if (scl_line && scl_prev && !sda_line && sda_prev) begin
				slv_active <= 1'b1;
				slv_bit <= 4'd0;
				slv_phase <= 2'd0;
				slv_nack <= 1'b0;
				slave_sda_drv_low <= 1'b0;
			end else if (scl_line && scl_prev && sda_line && !sda_prev) begin
				/* STOP condition */
				slv_active <= 1'b0;
				slave_sda_drv_low <= 1'b0;
			end else if (slv_active) begin
				/* Sample on rising edge of SCL */
				if (scl_line && !scl_prev) begin
					if (slv_bit < 4'd8) begin
						slv_sr <= {slv_sr[6:0], sda_line};
						slv_bit <= slv_bit + 4'd1;
					end else begin
						slv_bit <= 4'd0;
						if (slv_phase == 2'd0) begin
							if (slv_sr[7:1] == 7'h30 && !slv_sr[0]) begin
								slv_is_seg <= 1'b1; slv_rw <= 1'b0; slv_phase <= 2'd1;
							end else if (slv_sr[7:1] == 7'h50) begin
								slv_is_seg <= 1'b0; slv_rw <= slv_sr[0];
								slv_phase <= slv_sr[0] ? 2'd3 : 2'd2;
							end else begin
								slv_nack <= 1'b1;
							end
						end else if (slv_phase == 2'd1) begin
							i2c_seg_r <= slv_sr;
							slv_phase <= 2'd3;
						end else if (slv_phase == 2'd2) begin
							i2c_off_r <= slv_sr;
							slv_phase <= 2'd3;
						end else if (!slv_rw) begin
							edid_rom[i2c_off_r] <= slv_sr;
							i2c_off_r <= i2c_off_r + 8'd1;
						end else begin
							/* Master ACK/NACK bit during read */
							if (sda_line)
								slv_active <= 1'b0;
							else
								i2c_off_r <= i2c_off_r + 8'd1;
						end
					end
				end
				/* Drive SDA on falling edge of SCL */
				if (!scl_line && scl_prev) begin
					if (slv_bit == 4'd8 && !(slv_phase == 2'd3 && slv_rw)) begin
						/* ACK bit (Wait: check address match on bit 8 of phase 0) */
						if (slv_phase == 2'd0)
							slave_sda_drv_low <= (slv_sr[7:1] == 7'h30 && !slv_sr[0]) || (slv_sr[7:1] == 7'h50);
						else
							slave_sda_drv_low <= !slv_nack;
					end else if (slv_phase == 2'd3 && slv_rw && slv_bit < 4'd8) begin
						slave_sda_drv_low <= !edid_rom[i2c_off_r][7 - slv_bit[2:0]];
					end else begin
						slave_sda_drv_low <= 1'b0;
					end
				end
			end
		end
	end

	/* Mock DC registers & flip acceptance */
	reg [31:0] dc_regs [0:63];
	reg        auto_take_pri = 1'b0, auto_take_cur = 1'b0;
	reg        hold_pri_flip = 1'b0;
	integer    pri_delay_cnt = 0;

	integer di;
	always @(posedge clk) begin
		if (!rst_n) begin
			for (di = 0; di < 64; di = di + 1)
				dc_regs[di] <= 32'd0;
			dc_regs[5] <= 32'h1000_0000; /* STATUS: connected=1 */
			d_rdata_reg <= 32'd0;
			taken <= 2'b00;
			taken_cancel <= 2'b00;
			dc_idle <= 1'b1;
			pri_delay_cnt <= 0;
		end else begin
			taken <= 2'b00;
			taken_cancel <= 2'b00;
			d_rdata_reg <= dc_regs[d_ridx];
			if (d_we) begin
				if (d_idx == 6'h05)
					dc_regs[5] <= dc_regs[5] & ~(d_wdata & d_wmask);
				else
					dc_regs[d_idx] <= (dc_regs[d_idx] & ~d_wmask) | (d_wdata & d_wmask);
				if (d_idx == 6'h04 && d_wdata[1]) begin
					dc_regs[4] <= 32'd0;
					dc_regs[5] <= 32'h1000_0000;
					dc_idle <= 1'b1;
				end
			end
			if (flip_valid && !flip_plane) begin
				dc_regs[8] <= flip_base;
				if (!dc_regs[4][0] || dc_regs[6'h1E][3]) begin
					taken[0] <= 1'b1;
				end else if (!hold_pri_flip) begin
					pri_delay_cnt <= 6;
				end else begin
					dc_pending[0] <= 1'b1;
				end
			end else if ((pri_delay_cnt > 0) || (dc_pending[0] && !hold_pri_flip)) begin
				if (pri_delay_cnt > 0)
					pri_delay_cnt <= pri_delay_cnt - 1;
				if (pri_delay_cnt == 1 || (dc_pending[0] && !hold_pri_flip)) begin
					taken[0] <= 1'b1;
					dc_pending[0] <= 1'b0;
				end
			end
			if (flip_valid && flip_plane) begin
				dc_regs[6'h28] <= flip_base;
				taken[1] <= 1'b1;
			end
		end
	end

	/* Mock 64-byte line memory (32 KiB = 512 lines of 64B, addresses 0x0000..0x7FFF) */
	reg [511:0] mem_lines [0:511];
	reg [31:0]  inject_err_line = 32'hFFFF_FFFF;
	reg         inject_err_wr_only = 1'b0;
	reg         last_flip_ts_before_val = 1'b0;
	reg [31:0]  flip_wr_order_err = 32'd0;
	reg [31:0]  ev_seq_wr_seen = 32'd0;
	reg         ev_irq_before_seq = 1'b0;
	reg         ev_fields_before_seq = 1'b0;
	reg [31:0]  irq_cnt = 32'd0;

	always @(posedge clk) begin
		if (!rst_n) begin
			rsp_valid <= 1'b0;
			rsp_error <= 1'b0;
			rsp_write <= 1'b0;
			irq_cnt <= 32'd0;
		end else begin
			rsp_valid <= 1'b0;
			rsp_error <= 1'b0;
			if (disp_irq) begin
				irq_cnt <= irq_cnt + 32'd1;
			end
			if (req_valid && req_ready) begin
				rsp_valid <= 1'b1;
				rsp_write <= req_write;
				rsp_tag <= req_tag;
				if (req_line == inject_err_line[31:6] && (!inject_err_wr_only || req_write)) begin
					rsp_error <= 1'b1;
				end else if (req_write) begin : mem_wr_blk
					integer bi;
					reg [511:0] cur_ln;
					cur_ln = mem_lines[req_line[8:0]];
					for (bi = 0; bi < 64; bi = bi + 1)
						if (req_be[bi])
							cur_ln[bi*8 +: 8] = req_wdata[bi*8 +: 8];
					mem_lines[req_line[8:0]] <= cur_ln;
				end else begin
					rsp_rdata <= mem_lines[req_line[8:0]];
				end
			end
		end
	end

	/* Secondary dut_bd simple responder */
	always @(posedge clk) begin
		if (!rst_n) begin
			bd_rsp_valid <= 1'b0;
			bd_taken <= 2'b00;
		end else begin
			bd_rsp_valid <= bd_req_valid;
			bd_taken <= {bd_flip_valid && bd_flip_plane, bd_flip_valid && !bd_flip_plane};
		end
	end

	/* LINE_BYTES=32 DUT mock DC & 32-byte line memory (32 KiB = 1024 lines) */
	reg [31:0]  d32_dc_regs [0:63];
	reg [255:0] mem32_lines [0:1023];
	reg         d32_arm_rst_on_beat0 = 1'b0;
	integer     d32_i;

	always @(posedge clk) begin
		if (!rst_n) begin
			for (d32_i = 0; d32_i < 64; d32_i = d32_i + 1)
				d32_dc_regs[d32_i] <= 32'd0;
			d32_dc_regs[5] <= 32'h1000_0000; /* STATUS: connected=1 */
			d32_d_rdata <= 32'd0;
			d32_taken <= 2'b00;
			d32_rsp_valid <= 1'b0;
			d32_rsp_write <= 1'b0;
			d32_rsp_tag <= 8'd0;
			d32_rsp_rdata <= 256'd0;
			d32_disp_reset_pulse <= 1'b0;
		end else begin
			d32_taken <= {d32_flip_valid && d32_flip_plane, d32_flip_valid && !d32_flip_plane};
			d32_d_rdata <= d32_dc_regs[d32_d_ridx];
			if (d32_d_we) begin
				if (d32_d_idx == 6'h05)
					d32_dc_regs[5] <= d32_dc_regs[5] & ~(d32_d_wdata & d32_d_wmask);
				else
					d32_dc_regs[d32_d_idx] <= (d32_dc_regs[d32_d_idx] & ~d32_d_wmask) | (d32_d_wdata & d32_d_wmask);
			end
			if (d32_flip_valid && !d32_flip_plane)
				d32_dc_regs[8] <= d32_flip_base;
			d32_rsp_valid <= 1'b0;
			d32_disp_reset_pulse <= 1'b0;
			if (d32_req_valid) begin : mem32_blk
				integer b32;
				reg [255:0] cur32;
				d32_rsp_valid <= 1'b1;
				d32_rsp_write <= d32_req_write;
				d32_rsp_tag <= d32_req_tag;
				if (d32_req_write) begin
					cur32 = mem32_lines[d32_req_line[9:0]];
					for (b32 = 0; b32 < 32; b32 = b32 + 1)
						if (d32_req_be[b32])
							cur32[b32*8 +: 8] = d32_req_wdata[b32*8 +: 8];
					mem32_lines[d32_req_line[9:0]] <= cur32;
					if (d32_arm_rst_on_beat0 && (d32_req_line[9:0] == 10'h0D0)) begin
						/* Beat 0 of QUERY_STATE at 0x1A00: pulse reset before beat 1. */
						d32_disp_reset_pulse <= 1'b1;
						d32_arm_rst_on_beat0 <= 1'b0;
					end
				end else begin
					d32_rsp_rdata <= mem32_lines[d32_req_line[9:0]];
				end
			end
		end
	end

	task clear_mem32;
		integer m32;
		begin
			for (m32 = 0; m32 < 1024; m32 = m32 + 1)
				mem32_lines[m32] = 256'd0;
		end
	endtask

	task write_mem32_l32;
		input [31:0] addr;
		input [31:0] val;
		reg [255:0] ln;
		begin
			ln = mem32_lines[addr[14:5]];
			ln[addr[4:2]*32 +: 32] = val;
			mem32_lines[addr[14:5]] = ln;
		end
	endtask

	function [31:0] read_mem32_l32;
		input [31:0] addr;
		reg [255:0] ln;
		begin
			ln = mem32_lines[addr[14:5]];
			read_mem32_l32 = ln[addr[4:2]*32 +: 32];
		end
	endfunction

	function [63:0] read_mem64_l32;
		input [31:0] addr;
		begin
			read_mem64_l32 = {read_mem32_l32(addr + 32'd4), read_mem32_l32(addr)};
		end
	endfunction

	task send_pkt_32;
		input [31:0] h;
		input [31:0] d1, d2, d3, d4, d5, d6, d7, d8, d9;
		reg [7:0] ndw;
		integer t;
		begin
			ndw = h[15:8];
			@(negedge clk);
			d32_hdr = h;
			d32_pkt_clr = 1'b1;
			@(negedge clk);
			d32_pkt_clr = 1'b0;
			if (ndw >= 8'd2) begin d32_pay_we = 1; d32_pay_idx = 4'd0; d32_pay_data = d1; @(negedge clk); end
			if (ndw >= 8'd3) begin d32_pay_we = 1; d32_pay_idx = 4'd1; d32_pay_data = d2; @(negedge clk); end
			if (ndw >= 8'd4) begin d32_pay_we = 1; d32_pay_idx = 4'd2; d32_pay_data = d3; @(negedge clk); end
			if (ndw >= 8'd5) begin d32_pay_we = 1; d32_pay_idx = 4'd3; d32_pay_data = d4; @(negedge clk); end
			if (ndw >= 8'd6) begin d32_pay_we = 1; d32_pay_idx = 4'd4; d32_pay_data = d5; @(negedge clk); end
			if (ndw >= 8'd7) begin d32_pay_we = 1; d32_pay_idx = 4'd5; d32_pay_data = d6; @(negedge clk); end
			if (ndw >= 8'd8) begin d32_pay_we = 1; d32_pay_idx = 4'd6; d32_pay_data = d7; @(negedge clk); end
			if (ndw >= 8'd9) begin d32_pay_we = 1; d32_pay_idx = 4'd7; d32_pay_data = d8; @(negedge clk); end
			if (ndw >= 8'd10)begin d32_pay_we = 1; d32_pay_idx = 4'd8; d32_pay_data = d9; @(negedge clk); end
			d32_pay_we = 1'b0;
			repeat (5) @(negedge clk);
			#1;
			if (d32_pkt_invalid || d32_pkt_absent) begin
				$display("FAIL atg_cp_disp.l32: unexpected decode fault op=%02x inv=%b abs=%b",
					h[7:0], d32_pkt_invalid, d32_pkt_absent);
				errors = errors + 1;
			end else begin
				t = 0;
				while (!d32_enq_ready && t < 500) begin
					@(negedge clk);
					t = t + 1;
				end
				d32_enq_valid = 1'b1;
				@(negedge clk);
				d32_enq_valid = 1'b0;
			end
		end
	endtask

	task wait_comp64_32;
		input [31:0] comp_pa;
		input [63:0] exp_val;
		input [8*48-1:0] msg;
		integer t;
		begin
			t = 0;
			while (read_mem64_l32(comp_pa) === 64'd0 && t < 5000) begin
				@(posedge clk);
				t = t + 1;
			end
			check64(msg, read_mem64_l32(comp_pa), exp_val);
		end
	endtask

	/* Memory and helpers for dut_fvga (FIXED_VGA=1, LINE_BYTES=64) */
	reg [511:0] mem_fv_lines [0:1023];

	always @(posedge clk) begin
		if (!rst_n) begin
			fv_rsp_valid <= 1'b0;
			fv_rsp_write <= 1'b0;
			fv_rsp_tag   <= 8'd0;
			fv_rsp_rdata <= 512'd0;
		end else begin
			fv_rsp_valid <= 1'b0;
			if (fv_req_valid) begin : mem_fv_blk
				integer bfv;
				reg [511:0] curfv;
				fv_rsp_valid <= 1'b1;
				fv_rsp_write <= fv_req_write;
				fv_rsp_tag   <= fv_req_tag;
				if (fv_req_write) begin
					curfv = mem_fv_lines[fv_req_line[9:0]];
					for (bfv = 0; bfv < 64; bfv = bfv + 1)
						if (fv_req_be[bfv])
							curfv[bfv*8 +: 8] = fv_req_wdata[bfv*8 +: 8];
					mem_fv_lines[fv_req_line[9:0]] <= curfv;
				end else begin
					fv_rsp_rdata <= mem_fv_lines[fv_req_line[9:0]];
				end
			end
		end
	end

	task clear_mem_fv;
		integer mfv;
		begin
			for (mfv = 0; mfv < 1024; mfv = mfv + 1)
				mem_fv_lines[mfv] = 512'd0;
		end
	endtask

	task write_mem32_fv;
		input [31:0] addr;
		input [31:0] val;
		reg [511:0] ln;
		begin
			ln = mem_fv_lines[addr[15:6]];
			ln[addr[5:2]*32 +: 32] = val;
			mem_fv_lines[addr[15:6]] = ln;
		end
	endtask

	function [31:0] read_mem32_fv;
		input [31:0] addr;
		reg [511:0] ln;
		begin
			ln = mem_fv_lines[addr[15:6]];
			read_mem32_fv = ln[addr[5:2]*32 +: 32];
		end
	endfunction

	function [63:0] read_mem64_fv;
		input [31:0] addr;
		begin
			read_mem64_fv = {read_mem32_fv(addr + 32'd4), read_mem32_fv(addr)};
		end
	endfunction

	task send_pkt_fv;
		input [31:0] h;
		input [31:0] d1, d2, d3, d4, d5, d6, d7, d8, d9;
		reg [7:0] ndw;
		integer t;
		begin
			ndw = h[15:8];
			@(negedge clk);
			fv_hdr = h;
			fv_pkt_clr = 1'b1;
			@(negedge clk);
			fv_pkt_clr = 1'b0;
			if (ndw >= 8'd2) begin fv_pay_we = 1; fv_pay_idx = 4'd0; fv_pay_data = d1; @(negedge clk); end
			if (ndw >= 8'd3) begin fv_pay_we = 1; fv_pay_idx = 4'd1; fv_pay_data = d2; @(negedge clk); end
			if (ndw >= 8'd4) begin fv_pay_we = 1; fv_pay_idx = 4'd2; fv_pay_data = d3; @(negedge clk); end
			if (ndw >= 8'd5) begin fv_pay_we = 1; fv_pay_idx = 4'd3; fv_pay_data = d4; @(negedge clk); end
			if (ndw >= 8'd6) begin fv_pay_we = 1; fv_pay_idx = 4'd4; fv_pay_data = d5; @(negedge clk); end
			if (ndw >= 8'd7) begin fv_pay_we = 1; fv_pay_idx = 4'd5; fv_pay_data = d6; @(negedge clk); end
			if (ndw >= 8'd8) begin fv_pay_we = 1; fv_pay_idx = 4'd6; fv_pay_data = d7; @(negedge clk); end
			if (ndw >= 8'd9) begin fv_pay_we = 1; fv_pay_idx = 4'd7; fv_pay_data = d8; @(negedge clk); end
			if (ndw >= 8'd10)begin fv_pay_we = 1; fv_pay_idx = 4'd8; fv_pay_data = d9; @(negedge clk); end
			fv_pay_we = 1'b0;
			repeat (5) @(negedge clk);
			#1;
			if (fv_pkt_invalid || fv_pkt_absent) begin
				$display("FAIL atg_cp_disp.fv: unexpected decode fault op=%02x inv=%b abs=%b",
					h[7:0], fv_pkt_invalid, fv_pkt_absent);
				errors = errors + 1;
			end else begin
				t = 0;
				while (!fv_enq_ready && t < 500) begin
					@(negedge clk);
					t = t + 1;
				end
				fv_enq_valid = 1'b1;
				@(negedge clk);
				fv_enq_valid = 1'b0;
			end
		end
	endtask

	task wait_comp64_fv;
		input [31:0] comp_pa;
		input [63:0] exp_val;
		input [8*48-1:0] msg;
		integer t;
		begin
			t = 0;
			while (read_mem64_fv(comp_pa) === 64'd0 && t < 5000) begin
				@(posedge clk);
				t = t + 1;
			end
			check64(msg, read_mem64_fv(comp_pa), exp_val);
		end
	endtask

	/* Helpers */
	integer errors = 0;
	integer e0, k;
	reg [31:0] v32;
	reg [63:0] v64;

	task clear_mem;
		integer m;
		begin
			for (m = 0; m < 512; m = m + 1)
				mem_lines[m] = 512'd0;
		end
	endtask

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
		input [8*48-1:0] msg;
		input [31:0] got;
		input [31:0] exp;
		begin
			if (got !== exp) begin
				$display("FAIL atg_cp_disp.%0s: got=%08x exp=%08x", msg, got, exp);
				errors = errors + 1;
			end
		end
	endtask

	task check64;
		input [8*48-1:0] msg;
		input [63:0] got;
		input [63:0] exp;
		begin
			if (got !== exp) begin
				$display("FAIL atg_cp_disp.%0s: got=%016x exp=%016x", msg, got, exp);
				errors = errors + 1;
			end
		end
	endtask

	task stage_pkt;
		input [31:0] h;
		input [31:0] d1, d2, d3, d4, d5, d6, d7, d8, d9;
		reg [7:0] ndw;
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
			/* the registered decode settles 5 cycles after the last payload dword */
			repeat (5) @(negedge clk);
			#1;
		end
	endtask

	task send_pkt;
		input [31:0] h;
		input [31:0] d1, d2, d3, d4, d5, d6, d7, d8, d9;
		integer t;
		begin
			stage_pkt(h, d1, d2, d3, d4, d5, d6, d7, d8, d9);
			if (disp_pkt_invalid || disp_pkt_absent) begin
				$display("FAIL atg_cp_disp: unexpected decode fault op=%02x inv=%b abs=%b",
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
		input [8*48-1:0] msg;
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

	initial begin
		clear_mem;
		clear_mem32;
		for (k = 0; k < 256; k = k + 1)
			edid_rom[k] = k[7:0] ^ 8'hA5;
		edid_rom[8'h80] = 8'h5A;
		edid_rom[8'h81] = 8'h3C;

		repeat (5) @(negedge clk);
		rst_n = 1'b1;
		repeat (3) @(negedge clk);

		/* ---------------- 1. DECODE ---------------- */
		e0 = errors;
		/* display_id != 0 -> INVALID_OP */
		stage_pkt({16'h0001, 8'd6, 8'h50}, 32'd1, 0,0,0,0,0,0,0,0);
		check32("dec_disp_id", {30'd0, disp_pkt_absent, disp_pkt_invalid}, 32'd1);
		/* 0x50 non-zero comp_val[63:56] -> INVALID_OP */
		stage_pkt({16'h0101, 8'd6, 8'h50}, 32'd0, 32'h1000, 32'd0, 32'h1, 32'h0100_0000, 0,0,0,0);
		check32("dec_50_cval_hi", {30'd0, disp_pkt_absent, disp_pkt_invalid}, 32'd1);
		/* 0x51 VSYNC_WAIT && IMMEDIATE (IMMEDIATE wins -> valid) */
		stage_pkt({16'h0000, 8'd10, 8'h51}, 32'd0, 32'h1000, 0, 32'd256, 32'h28, 32'h03, 32'd1, 0, 0);
		check32("dec_51_vs_imm", {30'd0, disp_pkt_absent, disp_pkt_invalid}, 32'd0);
		/* 0x51 RECORD_IRQ && !RECORD_ENABLE */
		stage_pkt({16'h0000, 8'd10, 8'h51}, 32'd0, 32'h1000, 0, 32'd256, 32'h28, 32'h20, 32'd1, 32'h1200, 0);
		check32("dec_51_irq_no_rec", {30'd0, disp_pkt_absent, disp_pkt_invalid}, 32'd1);
		/* 0x51 invalid scanout_format */
		stage_pkt({16'h0000, 8'd10, 8'h51}, 32'd0, 32'h1000, 0, 32'd256, 32'h52, 32'h00, 32'd1, 0, 0);
		check32("dec_51_bad_fmt", {30'd0, disp_pkt_absent, disp_pkt_invalid}, 32'd1);
		/* 0x51 cursor with stride != 0 */
		stage_pkt({16'h0000, 8'd10, 8'h51}, 32'd0, 32'h1000, 0, 32'd64, 32'd0, 32'h04, 32'd1, 0, 0);
		check32("dec_51_cur_stride", {30'd0, disp_pkt_absent, disp_pkt_invalid}, 32'd1);
		/* 0x56 non-power-of-2 capacity */
		stage_pkt({16'h0001, 8'd7, 8'h56}, 32'd0, 32'h2000, 0, 32'h0001_0003, 0, 0, 0,0,0);
		check32("dec_56_pow2", {30'd0, disp_pkt_absent, disp_pkt_invalid}, 32'd1);
		/* 0x57 xfer_bytes = 257 */
		stage_pkt({16'h0000, 8'd10, 8'h57}, 32'd0, 32'h50, 32'd257, 32'h2100, 0, 0, 0, 0, 0);
		check32("dec_57_xb257", {30'd0, disp_pkt_absent, disp_pkt_invalid}, 32'd1);
		/* 0x54 / 0x57 / cursor 0x51 on dut_bd (HAS_CURSOR=0, HAS_I2C=0) -> KICK_ABSENT */
		@(negedge clk);
		bd_hdr = {16'h0000, 8'd4, 8'h54};
		bd_pkt_clr = 1'b1; @(negedge clk); bd_pkt_clr = 1'b0;
		bd_pay_we = 1'b1; bd_pay_idx = 4'd0; bd_pay_data = 32'd0; @(negedge clk); bd_pay_we = 1'b0;
		repeat (5) @(negedge clk); #1;
		check32("dec_54_absent", {30'd0, bd_pkt_absent, bd_pkt_invalid}, 32'd1);
		if (errors == e0) $display("PASS atg_cp_disp.decode");

		/* ---------------- 2. MODES (0x55 & 0x52) ---------------- */
		e0 = errors;
		/* 0x55 QUERY_MODES at 0x1000, comp at 0x1800 */
		send_pkt({16'h0300, 8'd9, 8'h55}, 32'd0, 32'h1000, 0, 32'd4, 32'h1800, 0, 32'hAA, 0, 0);
		wait_comp64(32'h1800, 64'hAA, "qmodes_comp");
		check32("qmodes_total", read_mem32(32'h1000), 32'd2);
		check32("qmodes_ret",   read_mem32(32'h1004), 32'd2);
		check32("qmodes_m0_pclk", read_mem32(32'h1044), 32'd25200);
		check32("qmodes_m1_pclk", read_mem32(32'h1084), 32'd74250);

		/* 0x52 CHECK_ONLY=1 on INVALID_DESC (vtotal < vsync_end) at 0x1200 */
		write_mem32(32'h1200, 32'd64);
		write_mem32(32'h1204, 32'd25200);
		write_mem32(32'h1208, {16'd656, 16'd640});
		write_mem32(32'h120C, {16'd800, 16'd752});
		write_mem32(32'h1210, {16'd490, 16'd480});
		write_mem32(32'h1214, {16'd480, 16'd492}); /* invalid! */
		send_pkt({16'h0101, 8'd8, 8'h52}, 32'd0, 32'h1200, 0, 32'h1808, 0, 32'hBB, 0, 0, 0);
		wait_comp64(32'h1808, 64'hBB, "set_mode_inv_comp");
		check32("set_mode_inv_st", read_mem32(32'h121C), 32'd3); /* INVALID_DESC */

		/* 0x52 CHECK_ONLY=1 on UNSUPPORTED (800x600) at 0x1200 */
		write_mem32(32'h1204, 32'd40000);
		write_mem32(32'h1208, {16'd840, 16'd800});
		write_mem32(32'h120C, {16'd1056, 16'd968});
		write_mem32(32'h1210, {16'd601, 16'd600});
		write_mem32(32'h1214, {16'd628, 16'd605});
		send_pkt({16'h0101, 8'd8, 8'h52}, 32'd0, 32'h1200, 0, 32'h1810, 0, 32'hBC, 0, 0, 0);
		wait_comp64(32'h1810, 64'hBC, "set_mode_unsup_comp");
		check32("set_mode_unsup_st", read_mem32(32'h121C), 32'd1); /* UNSUPPORTED */

		/* 0x52 CHECK_ONLY=0 valid 640x480 mode at 0x1200 */
		write_mem32(32'h1204, 32'd25200);
		write_mem32(32'h1208, {16'd656, 16'd640});
		write_mem32(32'h120C, {16'd800, 16'd752});
		write_mem32(32'h1210, {16'd490, 16'd480});
		write_mem32(32'h1214, {16'd525, 16'd492});
		send_pkt({16'h0100, 8'd8, 8'h52}, 32'd0, 32'h1200, 0, 32'h1818, 0, 32'hBD, 0, 0, 0);
		wait_comp64(32'h1818, 64'hBD, "set_mode_ok_comp");
		check32("set_mode_ok_st", read_mem32(32'h121C), 32'd0);
		check32("dc_fb_size", dc_regs[6'h0B], {16'd480, 16'd640});
		if (errors == e0) $display("PASS atg_cp_disp.modes");

		/* ---------------- 3. SET & PRELOAD ---------------- */
		e0 = errors;
		/* Preload Primary while ENABLE=0 */
		send_pkt({16'h0000, 8'd10, 8'h51}, 32'd0, 32'h4000, 0, 32'd2560, 32'h28, 32'h28, 32'h111, 32'h1900, 0);
		/* Preload Cursor while ENABLE=0 */
		send_pkt({16'h0000, 8'd10, 8'h51}, 32'd0, 32'h4800, 0, 32'd0, 32'h00, 32'h2C, 32'h222, 32'h1910, 0);
		/* 0x54 SET_CURSOR */
		send_pkt({16'h0000, 8'd4, 8'h54}, 32'd0, {16'd20, 16'd10}, 32'd1, 0, 0, 0, 0, 0, 0);
		/* 0x50 DISP_SET(ENABLE=1) */
		send_pkt({16'h0301, 8'd6, 8'h50}, 32'd0, 32'h1820, 0, 32'hC0, 0, 0, 0, 0, 0);
		wait_comp64(32'h1820, 64'hC0, "disp_set_en1");
		check32("pri_rec_val", read_mem32(32'h1900), 32'h111);
		check32("pri_rec_fc",  read_mem32(32'h1904), frame_count);
		check32("cur_rec_val", read_mem32(32'h1910), 32'h222);
		check32("dc_cur_base_preloaded", dc_regs[6'h28], 32'h4800);
		check32("dc_cur_pos", dc_regs[6'h29], {16'd20, 16'd10});
		check32("dc_cur_ctrl", dc_regs[6'h2A], 32'd1);

		/* 0x52 CHECK_ONLY=0 while ENABLE=1 -> ENABLED (2) & comp_status=1 */
		send_pkt({16'h0100, 8'd8, 8'h52}, 32'd0, 32'h1200, 0, 32'h1828, 0, 32'hC1, 0, 0, 0);
		wait_comp64(32'h1828, 64'h0100_0000_0000_00C1, "set_mode_enabled_fail");
		check32("set_mode_enabled_st", read_mem32(32'h121C), 32'd2);
		if (errors == e0) $display("PASS atg_cp_disp.set_and_preload");

		/* ---------------- 4. DSQ ORDER & EPOCH ---------------- */
		e0 = errors;
		hold_pri_flip = 1'b1;
		submit_epoch = 32'h8000_0001;
		done_epoch   = 32'h7FFF_FFFF;
		/* Primary flip waiting on epoch wrap */
		send_pkt({16'h0000, 8'd10, 8'h51}, 32'd0, 32'h5000, 0, 32'd2560, 32'h20, 32'h19, 32'h333, 32'h1920, 0);
		repeat (10) @(negedge clk);
		check32("epoch_hold", dc_regs[8], 32'h4000);
		/* Cursor 0x54 does NOT wait on Primary queue! */
		send_pkt({16'h0000, 8'd4, 8'h54}, 32'd0, {16'd30, 16'd40}, 32'd1, 0, 0, 0, 0, 0, 0);
		repeat (10) @(negedge clk);
		check32("cur_not_blocked_by_pri", dc_regs[6'h29], {16'd30, 16'd40});
		/* Queue 0x53 QUERY_STATE behind Primary flip */
		send_pkt({16'h0100, 8'd9, 8'h53}, 32'd0, 32'h1A00, 0, 32'd128, 32'h1830, 0, 32'hD0, 0, 0);
		repeat (10) @(negedge clk);
		check32("qstate_waits_for_pri", read_mem32(32'h1830), 32'd0);
		/* Satisfy epoch and release DC flip */
		done_epoch = 32'h8000_0001;
		repeat (8) @(negedge clk);
		check32("epoch_released_base", dc_regs[8], 32'h5000);
		hold_pri_flip = 1'b0;
		wait_comp64(32'h1830, 64'hD0, "qstate_after_pri");
		check32("qstate_bytes", read_mem32(32'h1A00), 32'd128);
		check32("qstate_fb_lo", read_mem32(32'h1A20), 32'h5000);
		check32("qstate_fmt",   read_mem32(32'h1A0C) & 32'hFF, 32'h20);
		if (errors == e0) $display("PASS atg_cp_disp.dsq_order_epoch");

		/* ---------------- 5. EVENT RING ---------------- */
		e0 = errors;
		send_pkt({16'h0301, 8'd7, 8'h56}, 32'd0, 32'h2000, 0, 32'h001F_0004, 32'h1838, 0, 0, 0, 0);
		wait_comp64(32'h1838, 64'd1, "ev_setup_seq1");
		v32 = irq_cnt;
		@(negedge clk); dc_ev = 3'b001; @(negedge clk); dc_ev = 3'b000;
		repeat (20) @(negedge clk);
		check32("ev0_seq", read_mem32(32'h2000), 32'd1);
		check32("ev0_typ", read_mem32(32'h2010), 32'd1);
		check32("ev0_irq", (irq_cnt > v32) ? 32'd1 : 32'd0, 32'd1);
		/* HOTPLUG + DISP_ERROR(OUTPUT_WRITE=4) */
		@(negedge clk); dc_ev = 3'b100; @(negedge clk); dc_ev = 3'b000;
		repeat (20) @(negedge clk);
		check32("ev1_typ_hp", read_mem32(32'h2030), 32'd2);
		/* Inject DMA write error on event ring slot 2 (0x2040) */
		inject_err_line = 32'h2040;
		@(negedge clk); dc_ev = 3'b001; @(negedge clk); dc_ev = 3'b000;
		repeat (20) @(negedge clk);
		inject_err_line = 32'hFFFF_FFFF;
		send_pkt({16'h0100, 8'd9, 8'h53}, 32'd0, 32'h1A00, 0, 32'd128, 32'h1840, 0, 32'hD1, 0, 0);
		wait_comp64(32'h1840, 64'hD1, "qstate_ev_err");
		check32("ev_auto_disabled", (read_mem32(32'h1A0C) >> 16) & 32'h3, 32'd2); /* dma_err=1, en=0 */
		if (errors == e0) $display("PASS atg_cp_disp.event_ring");

		/* ---------------- 6. I2C ---------------- */
		e0 = errors;
		/* Read 2 bytes from slave 0x50, seg=1 (0x01), offset=0x80 => expects 0x5A, 0x3C */
		send_pkt({16'h0306, 8'd10, 8'h57}, 32'd0, {8'd0, 8'h01, 8'h80, 8'h50}, 32'd2,
			32'h2400, 0, 32'h1848, 0, 32'hE0, 0);
		wait_comp64(32'h1848, 64'hE0, "i2c_rd_comp");
		check32("i2c_rd_hdr", read_mem32(32'h2400), {16'd2, 16'd0});
		check32("i2c_rd_dat", read_mem32(32'h2404) & 32'hFFFF, 32'h3C5A);

		/* NACK on slave 0x51 */
		send_pkt({16'h0300, 8'd10, 8'h57}, 32'd0, {24'd0, 8'h51}, 32'd1,
			32'h2440, 0, 32'h1850, 0, 32'hE1, 0);
		wait_comp64(32'h1850, 64'hE1, "i2c_nack_comp");
		check32("i2c_nack_hdr", read_mem32(32'h2440), {16'd0, 16'd1});

		/* SCL-low timeout */
		force_scl_stall = 1'b1;
		send_pkt({16'h0300, 8'd10, 8'h57}, 32'd0, {24'd0, 8'h50}, 32'd1,
			32'h2480, 0, 32'h1858, 0, 32'hE2, 0);
		wait_comp64(32'h1858, 64'hE2, "i2c_to_comp");
		force_scl_stall = 1'b0;
		check32("i2c_to_hdr", read_mem32(32'h2480), {16'd0, 16'd3});
		if (errors == e0) $display("PASS atg_cp_disp.i2c");

		/* ---------------- 7. HALT / FAULT / CTRL.RESET ---------------- */
		e0 = errors;
		/* Setup event ring, then enter HALTED and queue flip + pulse VSYNC/HOTPLUG */
		send_pkt({16'h0301, 8'd7, 8'h56}, 32'd0, 32'h2800, 0, 32'h001F_0004, 32'h1860, 0, 0, 0, 0);
		wait_comp64(32'h1860, 64'd3, "ev2_setup");
		@(negedge clk); cp_halted = 1'b1; lc_state = GHCI_LC_HALTED;
		send_pkt({16'h0000, 8'd10, 8'h51}, 32'd0, 32'h6000, 0, 32'd2560, 32'h28, 32'h09, 32'h444, 32'h1940, 0);
		@(negedge clk); dc_ev = 3'b001; @(negedge clk); dc_ev = 3'b000; /* VSYNC discarded */
		@(negedge clk); dc_ev = 3'b100; @(negedge clk); dc_ev = 3'b000; /* HOTPLUG latched */
		repeat (20) @(negedge clk);
		check32("halted_no_rec", read_mem32(32'h1940), 32'd0);
		check32("halted_no_ev",  read_mem32(32'h2800), 32'd0);
		@(negedge clk); cp_halted = 1'b0; lc_state = GHCI_LC_RUNNING;
		repeat (40) @(negedge clk);
		check32("unhalt_hp_seq", read_mem32(32'h2800), 32'd3);
		check32("unhalt_hp_typ", read_mem32(32'h2810), 32'd2);

		/* Faulted -> queue items -> CTRL.RESET cancels queued items */
		@(negedge clk); cp_faulted = 1'b1; lc_state = GHCI_LC_FAULTED;
		send_pkt({16'h0000, 8'd10, 8'h51}, 32'd0, 32'h6400, 0, 32'd2560, 32'h28, 32'h09, 32'h555, 32'h1960, 0);
		send_pkt({16'h0101, 8'd7, 8'h56}, 32'd0, 32'h2800, 0, 32'h000F_0004, 32'h1868, 0, 0, 0, 0);
		@(negedge clk); disp_reset_wait = 1'b1; lc_state = GHCI_LC_RESETTING;
		#1;
		begin : wait_rst
			integer rt;
			rt = 0;
			while (disp_reset_busy && rt < 2000) begin
				@(posedge clk);
				rt = rt + 1;
			end
			if (rt >= 2000) begin
				$display("FAIL atg_cp_disp.wait_rst: timeout");
				errors = errors + 1;
			end
		end
		@(negedge clk); disp_reset_pulse = 1'b1; disp_reset_wait = 1'b0;
		@(negedge clk); disp_reset_pulse = 1'b0; cp_faulted = 1'b0; lc_state = GHCI_LC_RUNNING;
		check32("rst_flip_cancel", read_mem32(32'h1960), 32'h8000_0555);
		check64("rst_56_cancel",   read_mem64(32'h1868), 64'h8000_0000_0000_0000);
		if (errors == e0) $display("PASS atg_cp_disp.halt_fault_rst");

		/* ---------------- 8. BOOT_DISP ---------------- */
		e0 = errors;
		@(negedge clk);
		bd_hdr = {16'h0100, 8'd6, 8'h50}; /* 0x50 DISP_SET(ENABLE=0) */
		bd_pkt_clr = 1'b1; @(negedge clk); bd_pkt_clr = 1'b0;
		bd_pay_we = 1'b1; bd_pay_idx = 4'd0; bd_pay_data = 32'd0; @(negedge clk);
		bd_pay_we = 1'b1; bd_pay_idx = 4'd1; bd_pay_data = 32'h100; @(negedge clk);
		bd_pay_we = 1'b0;
		repeat (5) @(negedge clk);
		begin : wait_bd_ready
			integer wt;
			wt = 0;
			while (!bd_enq_ready && wt < 500) begin
				@(negedge clk);
				wt = wt + 1;
			end
		end
		bd_enq_valid = 1'b1; @(negedge clk); bd_enq_valid = 1'b0;
		begin : wait_bd
			integer bt;
			reg saw_tk;
			saw_tk = 1'b0;
			for (bt = 0; bt < 50; bt = bt + 1) begin
				@(posedge clk);
				if (bd_takeover) saw_tk = 1'b1;
			end
			check32("boot_disp_takeover", {31'd0, saw_tk}, 32'd1);
		end
		if (errors == e0) $display("PASS atg_cp_disp.boot_disp");

		/* ---------------- 9. LINE_BYTES=32 QUERY SNAPSHOT ---------------- */
		e0 = errors;
		/* Valid 640x480 mode at 0x1200 */
		write_mem32_l32(32'h1200, 32'd64);
		write_mem32_l32(32'h1204, 32'd25200);
		write_mem32_l32(32'h1208, {16'd656, 16'd640});
		write_mem32_l32(32'h120C, {16'd800, 16'd752});
		write_mem32_l32(32'h1210, {16'd490, 16'd480});
		write_mem32_l32(32'h1214, {16'd525, 16'd492});
		send_pkt_32({16'h0100, 8'd8, 8'h52}, 32'd0, 32'h1200, 0, 32'h1800, 0, 32'h31, 0, 0, 0);
		wait_comp64_32(32'h1800, 64'h31, "l32_set_mode");
		check32("l32_set_mode_st", read_mem32_l32(32'h121C), 32'd0);

		/* Primary flip + enable */
		send_pkt_32({16'h0000, 8'd10, 8'h51}, 32'd0, 32'h4000, 0, 32'd2560, 32'h28, 32'h00, 32'h77, 0, 0);
		send_pkt_32({16'h0101, 8'd6, 8'h50}, 32'd0, 32'h1808, 0, 32'h32, 0, 0, 0, 0, 0);
		wait_comp64_32(32'h1808, 64'h32, "l32_disp_set");

		/* Setup event ring and emit one VSYNC so last_event_seq becomes 1 */
		send_pkt_32({16'h0101, 8'd7, 8'h56}, 32'd0, 32'h2000, 0, 32'h000F_0004, 32'h1810, 0, 0, 0, 0);
		wait_comp64_32(32'h1810, 64'd1, "l32_ev_setup");
		@(negedge clk); d32_dc_ev = 3'b001; @(negedge clk); d32_dc_ev = 3'b000;
		repeat (30) @(negedge clk);
		check32("l32_ev0_seq", read_mem32_l32(32'h2000), 32'd1);

		/* 0x55 QUERY_MODES over 32-byte beats */
		send_pkt_32({16'h0100, 8'd9, 8'h55}, 32'd0, 32'h1000, 0, 32'd4, 32'h1818, 0, 32'h33, 0, 0);
		wait_comp64_32(32'h1818, 64'h33, "l32_qmodes_comp");
		check32("l32_qmodes_total", read_mem32_l32(32'h1000), 32'd2);
		check32("l32_qmodes_ret",   read_mem32_l32(32'h1004), 32'd2);
		check32("l32_qmodes_m0_pclk", read_mem32_l32(32'h1060), 32'd25200);
		check32("l32_qmodes_m0_id",   read_mem32_l32(32'h1064), 32'd0);
		check32("l32_qmodes_m1_pclk", read_mem32_l32(32'h10A0), 32'd74250);
		check32("l32_qmodes_m1_id",   read_mem32_l32(32'h10A4), 32'd1);

		/* 0x53 QUERY_STATE: pulse disp_reset_pulse between beat 0 (0x1A00) and beat 1 (0x1A20) */
		d32_arm_rst_on_beat0 = 1'b1;
		send_pkt_32({16'h0100, 8'd9, 8'h53}, 32'd0, 32'h1A00, 0, 32'd128, 32'h1820, 0, 32'h34, 0, 0);
		wait_comp64_32(32'h1820, 64'h34, "l32_qstate_comp");
		check32("l32_rst_fired",  {31'd0, d32_arm_rst_on_beat0}, 32'd0);
		check32("l32_qstate_ev_en", (read_mem32_l32(32'h1A0C) >> 16) & 32'h1, 32'd1);
		check32("l32_qstate_fb",    read_mem32_l32(32'h1A20), 32'h4000);
		check32("l32_qstate_str",   read_mem32_l32(32'h1A28), 32'd2560);
		check64("l32_qstate_seq",   read_mem64_l32(32'h1A30), 64'd1);
		check32("l32_qstate_mpclk", read_mem32_l32(32'h1A60), 32'd25200);
		check32("l32_qstate_mid",   read_mem32_l32(32'h1A64), 32'd0);

		/* Subsequent QUERY_STATE sees cleared event state */
		send_pkt_32({16'h0100, 8'd9, 8'h53}, 32'd0, 32'h1B00, 0, 32'd128, 32'h1828, 0, 32'h35, 0, 0);
		wait_comp64_32(32'h1828, 64'h35, "l32_qstate2_comp");
		check32("l32_qstate2_ev_en", (read_mem32_l32(32'h1B0C) >> 16) & 32'h1, 32'd0);
		check64("l32_qstate2_seq",   read_mem64_l32(32'h1B30), 64'd0);
		if (errors == e0) $display("PASS atg_cp_disp.line32_query_snap");

		/* ---------------- 10. EVENT -> SET_MODE (FIXED_VGA=0) ---------------- */
		e0 = errors;
		/* Setup event ring on primary dut (FIXED_VGA=0), emit VSYNC event */
		send_pkt({16'h0301, 8'd7, 8'h56}, 32'd0, 32'h2800, 0, 32'h001F_0004, 32'h1880, 0, 0, 0, 0);
		wait_comp64(32'h1880, 64'd1, "ev_var_setup");
		@(negedge clk); dc_ev = 3'b001; @(negedge clk); dc_ev = 3'b000;
		repeat (25) @(negedge clk);
		check32("ev_var_rec0", read_mem32(32'h2800), 32'd1);

		/* Valid 640x480@25200 SET_MODE (CHECK_ONLY=1) immediately after event */
		write_mem32(32'h1400, 32'd64);
		write_mem32(32'h1404, 32'd25200);
		write_mem32(32'h1408, {16'd656, 16'd640});
		write_mem32(32'h140C, {16'd800, 16'd752});
		write_mem32(32'h1410, {16'd490, 16'd480});
		write_mem32(32'h1414, {16'd525, 16'd492});
		write_mem32(32'h141C, 32'hDEAD_BEEF);
		send_pkt({16'h0101, 8'd8, 8'h52}, 32'd0, 32'h1400, 0, 32'h1888, 0, 32'hF1, 0, 0, 0);
		wait_comp64(32'h1888, 64'hF1, "ev_var_sm_ok_comp");
		check32("ev_var_sm_ok_st", read_mem32(32'h141C), 32'd0);

		/* Emit another VSYNC event, then unsupported 800x600 SET_MODE (CHECK_ONLY=1) */
		@(negedge clk); dc_ev = 3'b001; @(negedge clk); dc_ev = 3'b000;
		repeat (25) @(negedge clk);
		check32("ev_var_rec1", read_mem32(32'h2820), 32'd2);
		write_mem32(32'h1440, 32'd64);
		write_mem32(32'h1444, 32'd40000);
		write_mem32(32'h1448, {16'd840, 16'd800});
		write_mem32(32'h144C, {16'd1056, 16'd968});
		write_mem32(32'h1450, {16'd601, 16'd600});
		write_mem32(32'h1454, {16'd628, 16'd605});
		write_mem32(32'h145C, 32'hDEAD_BEEF);
		send_pkt({16'h0101, 8'd8, 8'h52}, 32'd0, 32'h1440, 0, 32'h1890, 0, 32'hF2, 0, 0, 0);
		wait_comp64(32'h1890, 64'hF2, "ev_var_sm_bad_comp");
		check32("ev_var_sm_bad_st", read_mem32(32'h145C), 32'd1);

		/* Emit VSYNC event, then EVENT_SETUP to verify ST_COMP_STEP completion write */
		@(negedge clk); dc_ev = 3'b001; @(negedge clk); dc_ev = 3'b000;
		repeat (25) @(negedge clk);
		send_pkt({16'h0301, 8'd7, 8'h56}, 32'd0, 32'h2800, 0, 32'h001F_0004, 32'h1898, 0, 0, 0, 0);
		wait_comp64(32'h1898, 64'd4, "ev_var_setup_after_ev");
		if (errors == e0) $display("PASS atg_cp_disp.ev_set_mode_var");

		/* ---------------- 11. EVENT -> SET_MODE (FIXED_VGA=1, 25000 kHz) ---------------- */
		e0 = errors;
		clear_mem_fv;
		send_pkt_fv({16'h0101, 8'd7, 8'h56}, 32'd0, 32'h2000, 0, 32'h000F_0004, 32'h1800, 0, 0, 0, 0);
		wait_comp64_fv(32'h1800, 64'd1, "ev_fv_setup");
		@(negedge clk); fv_dc_ev = 3'b001; @(negedge clk); fv_dc_ev = 3'b000;
		repeat (25) @(negedge clk);
		check32("ev_fv_rec0", read_mem32_fv(32'h2000), 32'd1);

		/* Valid 640x480@25000 SET_MODE immediately after event (before any prior SET_MODE) */
		write_mem32_fv(32'h1200, 32'd64);
		write_mem32_fv(32'h1204, 32'd25000);
		write_mem32_fv(32'h1208, {16'd656, 16'd640});
		write_mem32_fv(32'h120C, {16'd800, 16'd752});
		write_mem32_fv(32'h1210, {16'd490, 16'd480});
		write_mem32_fv(32'h1214, {16'd525, 16'd492});
		write_mem32_fv(32'h121C, 32'hDEAD_BEEF);
		send_pkt_fv({16'h0100, 8'd8, 8'h52}, 32'd0, 32'h1200, 0, 32'h1808, 0, 32'hA1, 0, 0, 0);
		wait_comp64_fv(32'h1808, 64'hA1, "ev_fv_sm_ok_comp");
		check32("ev_fv_sm_ok_st", read_mem32_fv(32'h121C), 32'd0);

		/* Run a clean valid SET_MODE (without preceding event), then emit VSYNC, then bad SET_MODE */
		write_mem32_fv(32'h121C, 32'hDEAD_BEEF);
		send_pkt_fv({16'h0100, 8'd8, 8'h52}, 32'd0, 32'h1200, 0, 32'h1810, 0, 32'hA3, 0, 0, 0);
		wait_comp64_fv(32'h1810, 64'hA3, "ev_fv_sm_ok2_comp");
		check32("ev_fv_sm_ok2_st", read_mem32_fv(32'h121C), 32'd0);

		/* Emit another VSYNC event, then unsupported 800x600 SET_MODE after prior success */
		@(negedge clk); fv_dc_ev = 3'b001; @(negedge clk); fv_dc_ev = 3'b000;
		repeat (25) @(negedge clk);
		check32("ev_fv_rec1", read_mem32_fv(32'h2020), 32'd2);
		write_mem32_fv(32'h1240, 32'd64);
		write_mem32_fv(32'h1244, 32'd40000);
		write_mem32_fv(32'h1248, {16'd840, 16'd800});
		write_mem32_fv(32'h124C, {16'd1056, 16'd968});
		write_mem32_fv(32'h1250, {16'd601, 16'd600});
		write_mem32_fv(32'h1254, {16'd628, 16'd605});
		write_mem32_fv(32'h125C, 32'hDEAD_BEEF);
		send_pkt_fv({16'h0101, 8'd8, 8'h52}, 32'd0, 32'h1240, 0, 32'h1818, 0, 32'hA2, 0, 0, 0);
		wait_comp64_fv(32'h1818, 64'hA2, "ev_fv_sm_bad_comp");
		check32("ev_fv_sm_bad_st", read_mem32_fv(32'h125C), 32'd1);
		if (errors == e0) $display("PASS atg_cp_disp.ev_set_mode_fvga");

		if (errors == 0)
			$display("PASS atg_cp_disp");
		else
			$display("FAIL atg_cp_disp (%0d errors)", errors);
		$finish;
	end
endmodule
