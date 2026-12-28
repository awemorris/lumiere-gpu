/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_fixed_tb: the DC with FIXED_VGA (640x480@60 only, 32 bpp, 64-byte
 * lines, no cursor, no I2C) beside the full DC programmed to the same mode,
 * each with its own amb_mem of the same image and latencies.  Their outputs
 * (RGB, DE, HS, VS) must be equal on every pixel clock; the FIXED one's
 * active pixels are also compared with the image (640x480 a frame).
 * Covered: the constant FB_SIZE/TIMING/SYNC_POL (writes ignored), a packed
 * framebuffer (stride 2560), a flip at a vsync to a padded one (stride
 * 4096, staged as atg_cp_disp stages it), a read error (black lines),
 * all usable FIXED_VGA formats (BGRA8, RGBA8, A2B10G10R10), and the test
 * pattern.
 * Five 640x480 frames of two DCs: tens of minutes under iverilog (not in
 * sim/run.sh -q); Verilator runs it in seconds:
 *   verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style -Iinclude
 *     -Isim/tb --top-module atg_dc_fixed_tb sim/tb/atg_dc_fixed_tb.v (rtl/,
 *     sim/models/) [-DSYNTH_KINTEX_ULTRASCALE]
 * +progress prints the time every 100000 gclk cycles.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_fixed_tb;
	localparam [7:0] GHCI_DC_CTRL = 8'h10;
	localparam [7:0] GHCI_DC_STATUS = 8'h14;
	localparam [7:0] GHCI_DC_FB_BASE = 8'h20;
	localparam [7:0] GHCI_DC_FB_STRIDE = 8'h28;
	localparam [7:0] GHCI_DC_FB_SIZE = 8'h2C;
	localparam [7:0] GHCI_DC_TIMING = 8'h30;
	localparam [7:0] GHCI_DC_SYNC_POL = 8'h50;
	localparam [7:0] GHCI_DC_FRAME_COUNT = 8'h54;
	localparam [7:0] GHCI_DC_STG_BASE_HI = 8'h0C;
	localparam [7:0] GHCI_DC_STG_STRIDE = 8'h5C;
	localparam [7:0] GHCI_DC_STG_META = 8'h78;
	localparam W = 640, H = 480;
	localparam [31:0] ERR_BASE = 32'h400000;
	/* Past ERR_BASE too, so an error response carries data (it must not be shown). */
	localparam [31:0] MEM_WORDS = 32'h140000;

	reg clk = 1'b0, pclk = 1'b0;
	reg rst_n = 1'b0, prst_n = 1'b0;
	/* gclk and pclk at the same rate (the DMA needs 1 line in 16 pixels), out of
	 * phase: fewer events for a 640x480 frame. */
	always #10 clk = !clk;
	initial begin
		#3;
		forever #10 pclk = !pclk;
	end

	reg d_we = 0, flip_valid = 0;
	reg [5:0] d_idx = 0, d_ridx = 0;
	reg [31:0] d_wdata = 0, flip_base = 0;
	reg fx_only = 0;	/* a write to the FIXED DC alone */

	wire [31:0] rdata_f, rdata_r, fc_f, fc_r;
	wire [1:0] taken_f, taken_r, tc_f, tc_r, pend_f, pend_r;
	wire idle_f, idle_r, vs_f, vs_r, everr_f, everr_r, hp_f, hp_r, ps_f, ps_r;
	wire urg_f, urg_r, pan_f, pan_r;
	wire [23:0] rgb_f, rgb_r;
	wire de_f, de_r, hs_f, hs_r, pvs_f, pvs_r;
	wire [29:0] tmds_f, tmds_r;
	wire scl_f, sda_f, scl_r, sda_r;

	wire rqv_f, rqr_f, rqw_f, rsv_f, rsw_f, rse_f;
	wire [25:0] rql_f;
	wire [63:0] rqbe_f;
	wire [511:0] rqwd_f, rsd_f;
	wire [7:0] rqt_f, rst_f;
	wire rqv_r, rqr_r, rqw_r, rsv_r, rsw_r, rse_r;
	wire [25:0] rql_r;
	wire [63:0] rqbe_r;
	wire [511:0] rqwd_r, rsd_r;
	wire [7:0] rqt_r, rst_r;

	atg_dc #(.FIXED_VGA(1), .HAS_CURSOR(0), .HAS_I2C(0), .LINE_BYTES(64), .LINE_SHIFT(6)) dut_f (
		.clk(clk), .rst_n(rst_n), .pclk(pclk), .prst_n(prst_n),
		.d_we(d_we), .d_idx(d_idx), .d_wdata(d_wdata), .d_wmask(32'hFFFFFFFF),
		.d_ridx(d_ridx), .d_rdata(rdata_f),
		.flip_valid(flip_valid), .flip_plane(1'b0), .flip_base(flip_base),
		.taken(taken_f), .taken_cancel(tc_f), .pending(pend_f), .dc_err(2'b00),
		.idle(idle_f), .frame_count(fc_f),
		.ev_vblank(vs_f), .ev_error(everr_f), .ev_hotplug(hp_f), .pclk_sel(ps_f),
		.dc_urgent(urg_f), .dc_panic(pan_f),
		.req_valid(rqv_f), .req_ready(rqr_f), .req_write(rqw_f),
		.req_line(rql_f), .req_be(rqbe_f), .req_wdata(rqwd_f), .req_tag(rqt_f),
		.rsp_valid(rsv_f), .rsp_write(rsw_f), .rsp_tag(rst_f),
		.rsp_rdata(rsd_f), .rsp_error(rse_f),
		.tmds(tmds_f), .px_rgb(rgb_f), .px_de(de_f), .px_hs(hs_f), .px_vs(pvs_f),
		.scl_t(scl_f), .scl_i(1'b1), .sda_t(sda_f), .sda_i(1'b1), .hpd_i(1'b1)
	);

	atg_dc #(.FIXED_VGA(0), .HAS_CURSOR(0), .HAS_I2C(0), .LINE_BYTES(64), .LINE_SHIFT(6)) dut_r (
		.clk(clk), .rst_n(rst_n), .pclk(pclk), .prst_n(prst_n),
		.d_we(d_we && !fx_only), .d_idx(d_idx), .d_wdata(d_wdata), .d_wmask(32'hFFFFFFFF),
		.d_ridx(d_ridx), .d_rdata(rdata_r),
		.flip_valid(flip_valid), .flip_plane(1'b0), .flip_base(flip_base),
		.taken(taken_r), .taken_cancel(tc_r), .pending(pend_r), .dc_err(2'b00),
		.idle(idle_r), .frame_count(fc_r),
		.ev_vblank(vs_r), .ev_error(everr_r), .ev_hotplug(hp_r), .pclk_sel(ps_r),
		.dc_urgent(urg_r), .dc_panic(pan_r),
		.req_valid(rqv_r), .req_ready(rqr_r), .req_write(rqw_r),
		.req_line(rql_r), .req_be(rqbe_r), .req_wdata(rqwd_r), .req_tag(rqt_r),
		.rsp_valid(rsv_r), .rsp_write(rsw_r), .rsp_tag(rst_r),
		.rsp_rdata(rsd_r), .rsp_error(rse_r),
		.tmds(tmds_r), .px_rgb(rgb_r), .px_de(de_r), .px_hs(hs_r), .px_vs(pvs_r),
		.scl_t(scl_r), .scl_i(1'b1), .sda_t(sda_r), .sda_i(1'b1), .hpd_i(1'b1)
	);

	amb_mem #(.LINE_BYTES(64), .LINE_SHIFT(6), .MEM_WORDS(MEM_WORDS), .ERR_BASE(ERR_BASE)) mem_f (
		.clk(clk), .rst_n(rst_n),
		.req_valid(rqv_f), .req_ready(rqr_f), .req_write(rqw_f),
		.req_line(rql_f), .req_be(rqbe_f), .req_wdata(rqwd_f), .req_tag(rqt_f),
		.rsp_valid(rsv_f), .rsp_write(rsw_f), .rsp_tag(rst_f),
		.rsp_rdata(rsd_f), .rsp_error(rse_f)
	);

	amb_mem #(.LINE_BYTES(64), .LINE_SHIFT(6), .MEM_WORDS(MEM_WORDS), .ERR_BASE(ERR_BASE)) mem_r (
		.clk(clk), .rst_n(rst_n),
		.req_valid(rqv_r), .req_ready(rqr_r), .req_write(rqw_r),
		.req_line(rql_r), .req_be(rqbe_r), .req_wdata(rqwd_r), .req_tag(rqt_r),
		.rsp_valid(rsv_r), .rsp_write(rsw_r), .rsp_tag(rst_r),
		.rsp_rdata(rsd_r), .rsp_error(rse_r)
	);

	integer errors = 0;
	integer i, seed, f0, b0;
	reg [31:0] v, w;

	task fail;
		input [8*40-1:0] what;
		input [31:0] got;
		input [31:0] want;
		begin
			errors = errors + 1;
			if (errors < 20)
				$display("FAIL atg_dc_fixed.%0s: %h, expected %h", what, got, want);
		end
	endtask

	task wr;
		input [7:0] addr;
		input [31:0] data;
		begin
			@(negedge clk);
			d_we = 1;
			d_idx = addr[7:2];
			d_wdata = data;
			@(negedge clk);
			d_we = 0;
			@(negedge clk);
		end
	endtask

	task rd;
		input [7:0] addr;
		output [31:0] df;
		output [31:0] dr;
		begin
			@(negedge clk);
			d_ridx = addr[7:2];
			@(posedge clk);	/* REG_RDATA builds register the data */
			#1;
			df = rdata_f;
			dr = rdata_r;
		end
	endtask

	task flip;
		input [31:0] base;
		begin
			@(negedge clk);
			flip_valid = 1;
			flip_base = base;
			@(negedge clk);
			flip_valid = 0;
			@(negedge clk);
		end
	endtask

	/* Progress, for a long run (+progress). */
	integer clk_n = 0;
	reg progress = 0;
	initial progress = $test$plusargs("progress");
	always @(posedge clk) begin
		clk_n = clk_n + 1;
		if (progress && clk_n % 100000 == 0) begin
			$display("note: %0t: de %b vs %b, frames %0d", $time, de_f, pvs_f, frames);
			$fflush;
		end
	end

	/* The two DCs' outputs, every pixel clock. */
	integer mism = 0;
	always @(posedge pclk) begin
		if (prst_n && {rgb_f, de_f, hs_f, pvs_f} !== {rgb_r, de_r, hs_r, pvs_r}) begin
			mism = mism + 1;
			if (mism < 4)
				$display("note: FIXED %h %b%b%b, full %h %b%b%b at %0t", rgb_f, de_f, hs_f, pvs_f,
					rgb_r, de_r, hs_r, pvs_r, $time);
		end
	end

	/* The FIXED DC's frames: 640x480 active pixels, compared with the image
	 * at cmp_base/cmp_stride in format cmp_fmt unless cmp_skip; a row at or
	 * above ERR_BASE is black. */
	integer px_n = 0, frames = 0, bad = 0, frames_bad = 0;
	reg [31:0] cmp_base = 0, cmp_stride = 2560, cmp_addr, cmp_px;
	reg [1:0] cmp_fmt = 2'd0;
	reg cmp_skip = 0;
	reg vs_q = 1;
	reg [23:0] want_rgb;

	always @(posedge pclk) begin
		vs_q <= pvs_f;
		if (!pvs_f && vs_q) begin	/* vsync (active low): a frame ended */
			if (px_n != 0) begin
				frames = frames + 1;
				$display("note: frame %0d: %0d pixels at %0t", frames, px_n, $time);
				$fflush;
				if (px_n != W * H || bad != 0) begin
					frames_bad = frames_bad + 1;
					$display("note: frame %0d: %0d pixels, %0d wrong", frames, px_n, bad);
				end
			end
			px_n = 0;
			bad = 0;
		end
		if (de_f) begin
			cmp_addr = cmp_base + (px_n / W) * cmp_stride + (px_n % W) * 4;
			if (cmp_addr >= ERR_BASE) begin
				/* The line of the error response: black. */
				want_rgb = 24'd0;
			end else begin
				cmp_px = mem_f.peek(cmp_addr);
				case (cmp_fmt)
				2'd1: want_rgb = {cmp_px[7:0], cmp_px[15:8], cmp_px[23:16]};
				2'd3: want_rgb = {cmp_px[9:2], cmp_px[19:12], cmp_px[29:22]};
				default: want_rgb = cmp_px[23:0];
				endcase
			end
			if (!cmp_skip && rgb_f !== want_rgb) begin
				bad = bad + 1;
				if (bad < 3)
					$display("note: frame %0d pixel %0d %h, expected %h", frames, px_n,
						rgb_f, want_rgb);
			end
			px_n = px_n + 1;
		end
	end

	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		for (i = 0; i < MEM_WORDS; i = i + 1) begin
			v = $random(seed);
			mem_f.poke(i * 4, v);
			mem_r.poke(i * 4, v);
		end
		$display("note: image written");
		$fflush;
		repeat (4) @(posedge pclk);
		rst_n = 1;
		prst_n = 1;

		/* The constant registers of the FIXED DC; a timing write to it is
		 * ignored. */
		fx_only = 1;
		wr(GHCI_DC_TIMING + 0, 123);
		wr(GHCI_DC_FB_SIZE, 32'h00100010);
		wr(GHCI_DC_SYNC_POL, 3);
		fx_only = 0;
		rd(GHCI_DC_FB_SIZE, v, w);
		if (v !== {16'd480, 16'd640}) fail("FB_SIZE", v, {16'd480, 16'd640});
		rd(GHCI_DC_TIMING + 0, v, w);
		if (v !== 640) fail("TIMING_0", v, 640);
		rd(GHCI_DC_TIMING + 4, v, w);
		if (v !== 16) fail("TIMING_1", v, 16);
		rd(GHCI_DC_TIMING + 8, v, w);
		if (v !== 96) fail("TIMING_2", v, 96);
		rd(GHCI_DC_TIMING + 12, v, w);
		if (v !== 48) fail("TIMING_3", v, 48);
		rd(GHCI_DC_TIMING + 16, v, w);
		if (v !== 480) fail("TIMING_4", v, 480);
		rd(GHCI_DC_TIMING + 20, v, w);
		if (v !== 10) fail("TIMING_5", v, 10);
		rd(GHCI_DC_TIMING + 24, v, w);
		if (v !== 2) fail("TIMING_6", v, 2);
		rd(GHCI_DC_TIMING + 28, v, w);
		if (v !== 33) fail("TIMING_7", v, 33);
		rd(GHCI_DC_SYNC_POL, v, w);
		if (v !== 0) fail("SYNC_POL", v, 0);
		if (ps_f !== 1'b0) fail("PCLK_SEL", ps_f, 0);
		if (hp_f !== 1'b0) fail("hotplug event", hp_f, 0);

		/* The same mode on the full DC (and on the FIXED one, ignored). */
		wr(GHCI_DC_TIMING + 0, 640);
		wr(GHCI_DC_TIMING + 4, 16);
		wr(GHCI_DC_TIMING + 8, 96);
		wr(GHCI_DC_TIMING + 12, 48);
		wr(GHCI_DC_TIMING + 16, 480);
		wr(GHCI_DC_TIMING + 20, 10);
		wr(GHCI_DC_TIMING + 24, 2);
		wr(GHCI_DC_TIMING + 28, 33);
		wr(GHCI_DC_SYNC_POL, 0);
		wr(GHCI_DC_FB_SIZE, {16'd480, 16'd640});
		flip(32'h0);	/* disabled: taken at once */
		wr(GHCI_DC_FB_STRIDE, 2560);
		cmp_base = 0;
		cmp_stride = 2560;
		/* Enabled at the vsync line: the first frame is whole. */
		wr(GHCI_DC_CTRL, 32'h1);
		f0 = frames;
		b0 = frames_bad;
		wait (px_n > W * H / 2);
		/* A flip at this frame's vsync to a padded framebuffer, its stride
		 * staged with it as atg_cp_disp does (STG_BASE_HI, STG_STRIDE,
		 * STG_META: meta valid, format 0). */
		wr(GHCI_DC_STG_BASE_HI, 0);
		wr(GHCI_DC_STG_STRIDE, 4096);
		wr(GHCI_DC_STG_META, 32'h4);
		flip(32'h200000);
		if (pend_f !== 2'b01) fail("pending", pend_f, 1);
		wait (frames >= f0 + 1);
		cmp_base = 32'h200000;
		cmp_stride = 4096;
		if (frames_bad != b0) fail("frame of fb 0 (stride 2560)", frames_bad - b0, 0);
		rd(GHCI_DC_STATUS, v, w);
		if (v[1] !== 1'b0) fail("no underflow", v, 0);
		rd(GHCI_DC_FRAME_COUNT, v, w);
		if (v !== w) fail("FRAME_COUNT", v, w);
		rd(GHCI_DC_FB_BASE, v, w);
		if (v !== 32'h200000) fail("FB_BASE after flip", v, 32'h200000);

		/* A read error: rows 240.. are at ERR_BASE and up. */
		f0 = frames;
		b0 = frames_bad;
		wait (px_n > W * H / 2);
		flip(ERR_BASE - 240 * 4096);
		wait (frames >= f0 + 1);
		cmp_base = ERR_BASE - 240 * 4096;
		if (frames_bad != b0) fail("frame of fb 0x200000 (stride 4096)", frames_bad - b0, 0);
		f0 = frames;
		b0 = frames_bad;
		wait (px_n > W * H / 2);
		/* Flip to RGBA8 (format 1) for the next frame. */
		wr(GHCI_DC_STG_BASE_HI, 0);
		wr(GHCI_DC_STG_STRIDE, 2560);
		wr(GHCI_DC_STG_META, 32'h5);
		flip(32'h0);
		wait (frames >= f0 + 1);
		if (frames_bad != b0) fail("frame with read errors", frames_bad - b0, 0);
		rd(GHCI_DC_STATUS, v, w);
		if (v[3] !== 1'b1) fail("STATUS.read error", v, 8);

		/* RGBA8 (format 1) frame, then flip to A2B10G10R10 (format 3). */
		cmp_base = 32'h0;
		cmp_stride = 2560;
		cmp_fmt = 2'd1;
		f0 = frames;
		b0 = frames_bad;
		wait (px_n > W * H / 2);
		wr(GHCI_DC_STG_BASE_HI, 0);
		wr(GHCI_DC_STG_STRIDE, 4096);
		wr(GHCI_DC_STG_META, 32'h7);
		flip(32'h200000);
		wait (frames >= f0 + 1);
		if (frames_bad != b0) fail("frame of RGBA8 (format 1)", frames_bad - b0, 0);

		/* A2B10G10R10 (format 3) frame, then switch to test pattern for the next frame. */
		cmp_base = 32'h200000;
		cmp_stride = 4096;
		cmp_fmt = 2'd3;
		f0 = frames;
		b0 = frames_bad;
		wait (px_n > W * H / 2);
		wr(GHCI_DC_CTRL, 32'h35);
		wait (frames >= f0 + 1);
		if (frames_bad != b0) fail("frame of A2B10G10R10 (format 3)", frames_bad - b0, 0);

		/* The test pattern frame (compared with the full DC only). */
		cmp_skip = 1;
		f0 = frames;
		wait (frames >= f0 + 1);
		rd(GHCI_DC_STATUS, v, w);
		if (v[1] !== 1'b0) fail("no underflow at the end", v, 0);

		if (mism != 0) fail("outputs equal to the full DC", mism, 0);
		if (errors == 0)
			$display("PASS atg_dc_fixed");
		else
			$display("FAIL atg_dc_fixed with %0d errors", errors);
		$finish;
	end
endmodule
