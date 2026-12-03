/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_top_disp_tb: GHCI 1.0 Display Subsystem integration testbench on atg_top.
 * Tests:
 *   unmapped_caps    0x200+ unmapped (reads 0, writes ignored), no XCAP_DISP2,
 *                    BOOT_DISP 0x140..0x15F = 0 when HAS_BOOT_DISP=0, CAPS valid
 *   modes_on         0x55 QUERY_MODES, 0x52 SET_MODE (UNSUPPORTED / OK / ENABLED),
 *                    0x51 FLIP preload while ENABLE=0 (16B GhciFlipRecord + IRQ_DISPLAY),
 *                    0x50 DISP_SET(ENABLE=1)
 *   flip_cursor      0x54 SET_CURSOR, 0x51 Plane 1 flip, BLT fill + 0x51 Plane 0
 *                    (WAIT_GPU_IDLE + VSYNC_WAIT), 0x53 QUERY_STATE (128B)
 *   event_i2c_err    0x56 EVENT_SETUP, VSYNC event record (seq-last + IRQ_DISPLAY),
 *                    0x57 I2C_XFER (NACK), scanout read error -> DISP_ERROR(1) without CP fault
 *   halt_reset       CTRL.HALT defers record writeback; CTRL.RESET cancels queued DSQ item,
 *                    disables event ring & resets seq=1, lets accepted DC flip complete
 *   fault_kinds      0x51 wrong dword length -> BAD_REG (3), 0x50 display_id=1 -> INVALID_OP (1)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_top_disp_tb;
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	localparam [16:0] GHCI_REG_EXTCAP_PTR = 17'h0000C;

	localparam [31:0] FB0      = 32'h00010000;
	localparam [31:0] FB1      = 32'h00020000;
	localparam [31:0] CUR_FB   = 32'h00030000;
	localparam [31:0] MODE_BUF = 32'h00040000;
	localparam [31:0] QMODES   = 32'h00041000;
	localparam [31:0] QSTATE   = 32'h00042000;
	localparam [31:0] EV_RING  = 32'h00043000;
	localparam [31:0] I2C_BUF  = 32'h00044000;
	localparam [31:0] REC      = 32'h00045000;
	localparam [31:0] COMP     = 32'h00046000;
	localparam [31:0] CAPS_BUF = 32'h00047000;
	localparam [31:0] FENCES   = 32'h00048000;
	localparam [31:0] RING     = 32'h00050000;
	localparam RING_N = 1024;
	localparam [31:0] STRIDE0  = 32'd256;	/* 64 * 4 (64B aligned) */

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg pclk = 1'b0;
	reg prst_n = 1'b0;
	always #5 clk = !clk;
	always #10 pclk = !pclk;	/* 50 MHz pixel clock (~3,040 gclk cycles per 64x16 frame in DC_TEST_MODE=2) */

	integer seed;
	reg [16:0] h_awaddr = 0;
	reg [11:0] h_awid = 0;
	reg h_awvalid = 1'b0;
	wire h_awready;
	reg [63:0] h_wdata = 0;
	reg [7:0] h_wstrb = 0;
	reg h_wlast = 1'b0;
	reg h_wvalid = 1'b0;
	wire h_wready;
	wire [11:0] h_bid;
	wire [1:0] h_bresp;
	wire h_bvalid;
	reg h_bready = 1'b0;
	reg [16:0] h_araddr = 0;
	reg [11:0] h_arid = 0;
	reg [3:0] h_arlen = 0;
	reg h_arvalid = 1'b0;
	wire h_arready;
	wire [63:0] h_rdata;
	wire [11:0] h_rid;
	wire [1:0] h_rresp;
	wire h_rlast;
	wire h_rvalid;
	reg h_rready = 1'b0;
	wire irq;
	wire [63:0] awaddr, araddr;
	wire [7:0] awlen, arlen;
	wire [2:0] awsize, arsize, awprot, arprot;
	wire [1:0] awburst, arburst, bresp, rresp;
	wire [3:0] awcache, arcache;
	wire awvalid, awready, wlast, wvalid, wready, bvalid, bready;
	wire arvalid, arready, rlast, rvalid, rready;
	wire [511:0] wdata, rdata;
	wire [63:0] wstrb;
	wire [23:0] px_rgb;
	wire [29:0] tmds;
	wire px_de, px_hs, px_vs, pclk_sel, scl_t, sda_t;

	atg_top #(
		.LINE_BYTES(64), .LINE_SHIFT(6), .DATA_W(512),
		.HAS_DISP(1), .DC_HAS_CURSOR(1), .DC_HAS_I2C(1), .DC_TEST_MODE(2),
		.HAS_BLT(1), .HAS_L2(0), .APERTURE_LIMIT_INIT(32'h00080000),
		.DC_FIFO_LOG2(11)
	) dut (
		.clk(clk), .rst_n(rst_n), .irq(irq), .mem_ready(1'b1),
		.s_awaddr(h_awaddr), .s_awid(h_awid), .s_awvalid(h_awvalid), .s_awready(h_awready),
		.s_wdata(h_wdata), .s_wstrb(h_wstrb), .s_wlast(h_wlast), .s_wvalid(h_wvalid),
		.s_wready(h_wready), .s_bid(h_bid), .s_bresp(h_bresp), .s_bvalid(h_bvalid),
		.s_bready(h_bready), .s_araddr(h_araddr), .s_arid(h_arid), .s_arlen(h_arlen),
		.s_arvalid(h_arvalid), .s_arready(h_arready), .s_rdata(h_rdata), .s_rid(h_rid),
		.s_rresp(h_rresp), .s_rlast(h_rlast), .s_rvalid(h_rvalid), .s_rready(h_rready),
		.m_awid(), .m_bid(1'b0), .m_arid(), .m_rid(1'b0),
		.m_awaddr(awaddr), .m_awlen(awlen), .m_awsize(awsize), .m_awburst(awburst),
		.m_awcache(awcache), .m_awprot(awprot), .m_awvalid(awvalid), .m_awready(awready),
		.m_wdata(wdata), .m_wstrb(wstrb), .m_wlast(wlast), .m_wvalid(wvalid),
		.m_wready(wready), .m_bresp(bresp), .m_bvalid(bvalid), .m_bready(bready),
		.m_araddr(araddr), .m_arlen(arlen), .m_arsize(arsize), .m_arburst(arburst),
		.m_arcache(arcache), .m_arprot(arprot), .m_arvalid(arvalid), .m_arready(arready),
		.m_rdata(rdata), .m_rresp(rresp), .m_rlast(rlast), .m_rvalid(rvalid),
		.m_rready(rready),
		.xr_wr(), .xr_waddr(), .xr_wdata(), .xr_wstrb(), .xr_rd(), .xr_raddr(),
		.xr_rdata(32'd0),
		.x_req_valid(1'b0), .x_req_ready(), .x_req_write(1'b0), .x_req_line(26'd0),
		.x_req_be(64'd0), .x_req_wdata(512'd0), .x_req_tag(8'd0),
		.x_rsp_valid(), .x_rsp_write(), .x_rsp_tag(), .x_rsp_rdata(), .x_rsp_error(),
		.x_vsync(1'b0),
		.j_wr(1'b0), .j_waddr(17'd0), .j_wdata(32'd0), .j_wstrb(4'd0), .j_rd(1'b0),
		.j_raddr(17'd0), .j_rdata(), .j_busy(),
		.pclk(pclk), .prst_n(prst_n), .pclk_sel(pclk_sel), .tmds(tmds), .px_rgb(px_rgb),
		.px_de(px_de), .px_hs(px_hs), .px_vs(px_vs), .scl_t(scl_t), .scl_i(1'b1),
		.sda_t(sda_t), .sda_i(1'b1)
	);

	axi_mem #(.DATA_W(512), .MEM_BYTES(1 << 20), .READ_EARLY(1), .SEED(7)) mem (
		.clk(clk), .rst_n(rst_n),
		.awaddr(awaddr[31:0]), .awlen(awlen), .awsize(awsize), .awburst(awburst),
		.awvalid(awvalid), .awready(awready), .wdata(wdata), .wstrb(wstrb),
		.wlast(wlast), .wvalid(wvalid), .wready(wready), .bresp(bresp),
		.bvalid(bvalid), .bready(bready), .araddr(araddr[31:0]), .arlen(arlen),
		.arsize(arsize), .arburst(arburst), .arvalid(arvalid), .arready(arready),
		.rdata(rdata), .rresp(rresp), .rlast(rlast), .rvalid(rvalid), .rready(rready)
	);

	`include "axi_host.vh"

	integer errors = 0, before = 0;
	reg [31:0] v, w, off;
	integer n, wp, fence_val;

	task check;
		input ok;
		input [8*48-1:0] what;
		begin
			if (!ok) begin
				errors = errors + 1;
				$display("FAIL atg_top_disp: %0s (v=%08x)", what, v);
			end
		end
	endtask

	task group;
		input [8*16-1:0] name;
		begin
			if (errors == before)
				$display("PASS atg_top_disp.%0s", name);
			else
				$display("FAIL atg_top_disp.%0s: %0d errors", name, errors - before);
			before = errors;
		end
	endtask

	task wait_reg;
		input [16:0] reg_off;
		input [31:0] want;
		input [31:0] mask;
		input integer polls;
		integer t;
		begin
			t = 0;
			host_read(reg_off, v);
			while ((v & mask) != (want & mask) && t < polls) begin
				host_read(reg_off, v);
				t = t + 1;
			end
			check((v & mask) == (want & mask), "wait_reg timeout");
		end
	endtask

	task wait_mem32;
		input [31:0] a;
		input [31:0] want;
		input integer cycles;
		integer t;
		begin
			t = 0;
			while (mem.peek32(a) != want && t < cycles) begin
				@(posedge clk);
				t = t + 1;
			end
			v = mem.peek32(a);
			check(v == want, "wait_mem32 mismatch");
		end
	endtask

	task wait_mem64_nz;
		input [31:0] a;
		input [63:0] want;
		input integer cycles;
		integer t;
		reg [63:0] got;
		begin
			t = 0;
			got = {mem.peek32(a + 32'd4), mem.peek32(a)};
			while (got == 64'd0 && t < cycles) begin
				@(posedge clk);
				t = t + 1;
				got = {mem.peek32(a + 32'd4), mem.peek32(a)};
			end
			v = got[31:0];
			check(got == want, "wait_mem64 mismatch");
		end
	endtask

	task ring_put;
		input [31:0] val;
		begin
			mem.poke32(RING + wp * 4, val);
			wp = (wp + 1) % RING_N;
		end
	endtask

	function [31:0] ghci_hdr;
		input [7:0] op;
		input [7:0] dwords;
		input [15:0] flags;
		ghci_hdr = {flags, dwords, op};
	endfunction

	task doorbell;
		begin
			host_write(GHCI_RING_WPTR, wp);
		end
	endtask

	task ring_fence;
		begin
			fence_val = fence_val + 1;
			ring_put(ghci_hdr(8'h33, 8'd6, 16'd0));	/* GHCI_CMD_FENCE */
			ring_put(FENCES);
			ring_put(32'd0);
			ring_put(fence_val);
			ring_put(32'd0);
			ring_put(32'd2);	/* GHCI_FENCE_FLAG_MEM_WRITE */
		end
	endtask

	task wait_fence;
		input integer cycles;
		begin
			wait_mem32(FENCES, fence_val, cycles);
		end
	endtask

	task ring_legacy_fill;
		input [31:0] dst;
		input [31:0] color;
		begin
			/* Legacy class-N SET (0x01) + KICK (0x02) for BLT fill */
			ring_put({2'b00, 6'd1, 8'h21, 8'd0, 8'd22});
			ring_put({23'd0, GHCI_S_BLT_OP}); ring_put({30'd0, GHCI_BLT_FILL});
			ring_put({23'd0, GHCI_S_BLT_DST_BASE}); ring_put(dst);
			ring_put({23'd0, GHCI_S_BLT_DST_STRIDE}); ring_put(STRIDE0);
			ring_put({23'd0, GHCI_S_BLT_SRC_BASE}); ring_put(32'd0);
			ring_put({23'd0, GHCI_S_BLT_SRC_STRIDE}); ring_put(32'd0);
			ring_put({23'd0, GHCI_S_BLT_DST_XY}); ring_put(32'd0);
			ring_put({23'd0, GHCI_S_BLT_SRC_XY}); ring_put(32'd0);
			ring_put({23'd0, GHCI_S_BLT_SIZE}); ring_put({16'd4, 16'd64});
			ring_put({23'd0, GHCI_S_BLT_COLOR}); ring_put(color);
			ring_put({23'd0, GHCI_S_BLT_CLIP_MIN}); ring_put(32'd0);
			ring_put({23'd0, GHCI_S_BLT_CLIP_MAX}); ring_put(32'd0);
			ring_put({2'b00, 6'd2, 8'h21, 8'd0, 8'd0});
		end
	endtask

	task reset_cp;
		begin
			host_write(GHCI_CTRL, 32'd1 << GHCI_CTRL_RESET);
			wait_reg(GHCI_CTRL, 32'd0, 32'd1 << GHCI_CTRL_RESET, 4000);
			wait_reg(GHCI_STATUS, 32'd0, 32'd1 << GHCI_STATUS_RUNNING, 4000);
			wp = 0;
			host_write(GHCI_RING_BASE, RING);
			host_write(GHCI_RING_BASE_HI, 32'd0);
			host_write(GHCI_RING_SIZE, 32'h0000_1000);
			host_write(GHCI_IRQ_STATUS, 32'hFFFF);
			host_write(GHCI_CTRL, (32'd1 << GHCI_CTRL_RUN) | (32'd1 << GHCI_CTRL_IRQ_GLOBAL));
			wait_reg(GHCI_STATUS, 32'd1 << GHCI_STATUS_RUNNING, 32'd1 << GHCI_STATUS_RUNNING, 2000);
		end
	endtask

	initial begin
		seed = 3;
		wp = 0;
		fence_val = 0;
		repeat (6) @(posedge clk);
		rst_n = 1'b1;
		prst_n = 1'b1;
		repeat (10) @(posedge clk);

		/* ---------------- 1. UNMAPPED 0x200+ & CAPS ---------------- */
		host_read(GHCI_REG_EXTCAP_PTR, off);
		n = 0;
		while (off != 32'd0 && n < 16) begin
			host_read(off[16:0], v);
			check(v[7:0] != 8'd11, "no XCAP_DISP2 (id=11) in list");
			off = (v[31:16] == 16'd0) ? 32'd0 : (off + {14'd0, v[31:16], 2'b00});
			n = n + 1;
		end
		host_write(17'h00200, 32'hDEAD_BEEF);
		host_write(17'h00228, 32'h0000_0100);
		host_read(17'h00200, v); check(v == 32'd0, "0x200 unmapped reads 0");
		host_read(17'h00228, v); check(v == 32'd0, "0x228 unmapped reads 0");
		host_read(17'h00300, v); check(v == 32'd0, "0x300 unmapped reads 0");
		host_read(GHCI_REG_BOOT_DISP_STATUS, v); check(v == 32'd0, "BOOT_DISP_STATUS=0 when HAS_BOOT_DISP=0");

		host_write(GHCI_RING_BASE, RING);
		host_write(GHCI_RING_BASE_HI, 32'd0);
		host_write(GHCI_RING_SIZE, 32'h0000_1000);
		host_write(GHCI_IRQ_STATUS, 32'hFFFF);
		host_write(GHCI_IRQ_ENABLE, 32'hFFFF);
		host_write(GHCI_CTRL, (32'd1 << GHCI_CTRL_RUN) | (32'd1 << GHCI_CTRL_IRQ_GLOBAL));

		/* 0x15 CMD_QUERY_CAPS (5 dwords) */
		ring_put(ghci_hdr(8'h15, 8'd5, 16'd0));
		ring_put(CAPS_BUF);
		ring_put(32'd0);
		ring_put(32'd1024);
		ring_put(32'd0);
		ring_fence;
		doorbell;
		wait_fence(4000);
		v = mem.peek32(CAPS_BUF + 2 * 4);
		check(v[30], "CAP_DISP == 1");
		v = mem.peek32(CAPS_BUF + 23 * 4);
		check(v[18] && v[20] && (v[23:21] == 3'd1) && (v[31:24] == 8'd1), "DISP_PCLK_INFO");
		group("unmapped_caps");

		/* ---------------- 2. MODES & ON ---------------- */
		/* 0x55 QUERY_MODES */
		mem.poke32(COMP, 32'd0); mem.poke32(COMP + 4, 32'd0);
		ring_put(ghci_hdr(8'h55, 8'd9, 16'h0300));
		ring_put(32'd0);
		ring_put(QMODES); ring_put(32'd0);
		ring_put(32'd4);
		ring_put(COMP); ring_put(32'd0);
		ring_put(32'h11); ring_put(32'd0);
		doorbell;
		wait_mem64_nz(COMP, 64'h11, 5000);
		v = mem.peek32(QMODES); check(v == 32'd1, "QUERY_MODES total=1");
		v = mem.peek32(QMODES + 4); check(v == 32'd1, "QUERY_MODES ret=1");
		v = mem.peek32(QMODES + 64 + 4); check(v == 32'd25000, "mode0 pclk=25000");

		/* 0x52 SET_MODE 64x16@25000 (CHECK_ONLY=0) */
		mem.poke32(MODE_BUF + 32'h00, 32'd64);
		mem.poke32(MODE_BUF + 32'h04, 32'd25000);
		mem.poke32(MODE_BUF + 32'h08, {16'd68, 16'd64});
		mem.poke32(MODE_BUF + 32'h0C, {16'd76, 16'd72});
		mem.poke32(MODE_BUF + 32'h10, {16'd17, 16'd16});
		mem.poke32(MODE_BUF + 32'h14, {16'd20, 16'd19});
		mem.poke32(MODE_BUF + 32'h18, 32'd0);
		mem.poke32(MODE_BUF + 32'h1C, 32'hDEAD);
		mem.poke32(COMP + 8, 32'd0); mem.poke32(COMP + 12, 32'd0);
		ring_put(ghci_hdr(8'h52, 8'd8, 16'h0100));
		ring_put(32'd0);
		ring_put(MODE_BUF); ring_put(32'd0);
		ring_put(COMP + 8); ring_put(32'd0);
		ring_put(32'h12); ring_put(32'd0);
		doorbell;
		wait_mem64_nz(COMP + 8, 64'h12, 5000);
		v = mem.peek32(MODE_BUF + 32'h1C); check(v == 32'd0, "SET_MODE status=OK");

		/* 0x51 FLIP preload while ENABLE=0 with RECORD_ENABLE + RECORD_IRQ */
		host_write(GHCI_IRQ_STATUS, 32'hFFFF);
		mem.poke32(REC, 32'd0); mem.poke32(REC + 4, 32'd0);
		ring_put(ghci_hdr(8'h51, 8'd10, 16'd0));
		ring_put(32'd0);
		ring_put(FB0); ring_put(32'd0);
		ring_put(STRIDE0);
		ring_put(32'h28);	/* B8G8R8A8_UNORM */
		ring_put(32'h28);	/* RECORD_ENABLE | RECORD_IRQ */
		ring_put(32'd1);
		ring_put(REC); ring_put(32'd0);
		doorbell;
		wait_mem32(REC, 32'd1, 5000);
		wait_reg(GHCI_IRQ_STATUS, 32'd1 << GHCI_IRQ_DISPLAY, 32'd1 << GHCI_IRQ_DISPLAY, 500);

		/* 0x50 DISP_SET ENABLE=1 */
		mem.poke32(COMP + 16, 32'd0); mem.poke32(COMP + 20, 32'd0);
		ring_put(ghci_hdr(8'h50, 8'd6, 16'h0301));
		ring_put(32'd0);
		ring_put(COMP + 16); ring_put(32'd0);
		ring_put(32'h13); ring_put(32'd0);
		doorbell;
		wait_mem64_nz(COMP + 16, 64'h13, 5000);

		/* 0x52 SET_MODE(CHECK_ONLY=0) while ENABLE=1 -> ENABLED (2) + comp_status=1 */
		mem.poke32(COMP + 24, 32'd0); mem.poke32(COMP + 28, 32'd0);
		ring_put(ghci_hdr(8'h52, 8'd8, 16'h0100));
		ring_put(32'd0);
		ring_put(MODE_BUF); ring_put(32'd0);
		ring_put(COMP + 24); ring_put(32'd0);
		ring_put(32'h14); ring_put(32'd0);
		doorbell;
		wait_mem64_nz(COMP + 24, 64'h0100_0000_0000_0014, 5000);
		v = mem.peek32(MODE_BUF + 32'h1C); check(v == 32'd2, "SET_MODE while ENABLED=2");
		group("modes_on");

		/* ---------------- 3. FLIP, CURSOR & QUERY_STATE ---------------- */
		/* 0x54 SET_CURSOR + 0x51 Cursor Flip */
		mem.poke32(REC + 16, 32'd0);
		ring_put(ghci_hdr(8'h54, 8'd4, 16'd0));
		ring_put(32'd0);
		ring_put({16'd12, 16'd24});
		ring_put(32'd1);
		ring_put(ghci_hdr(8'h51, 8'd10, 16'd0));
		ring_put(32'd0);
		ring_put(CUR_FB); ring_put(32'd0);
		ring_put(32'd0); ring_put(32'd0);
		ring_put(32'h0E);	/* PLANE_CURSOR | RECORD_ENABLE | IMMEDIATE */
		ring_put(32'd2);
		ring_put(REC + 16); ring_put(32'd0);
		doorbell;
		wait_mem32(REC + 16, 32'd2, 5000);

		/* BLT fill FB1 + 0x51 Primary (WAIT_GPU_IDLE | VSYNC_WAIT | RECORD_ENABLE) */
		mem.poke32(REC + 32, 32'd0);
		ring_legacy_fill(FB1, 32'h55667788);
		ring_put(ghci_hdr(8'h51, 8'd10, 16'd0));
		ring_put(32'd0);
		ring_put(FB1); ring_put(32'd0);
		ring_put(STRIDE0);
		ring_put(32'h20);	/* R8G8B8A8_UNORM */
		ring_put(32'h19);	/* WAIT_GPU_IDLE | RECORD_ENABLE | VSYNC_WAIT */
		ring_put(32'd3);
		ring_put(REC + 32); ring_put(32'd0);
		/* 0x53 QUERY_STATE queued behind flip */
		mem.poke32(COMP + 32, 32'd0); mem.poke32(COMP + 36, 32'd0);
		ring_put(ghci_hdr(8'h53, 8'd9, 16'h0100));
		ring_put(32'd0);
		ring_put(QSTATE); ring_put(32'd0);
		ring_put(32'd128);
		ring_put(COMP + 32); ring_put(32'd0);
		ring_put(32'h15); ring_put(32'd0);
		doorbell;
		wait_mem32(REC + 32, 32'd3, 20000);
		wait_mem64_nz(COMP + 32, 64'h15, 5000);
		v = mem.peek32(QSTATE + 32'h00); check(v == 32'd128, "QUERY_STATE struct_bytes");
		v = mem.peek32(QSTATE + 32'h04); check(v[16] && v[18] && v[19] && v[26] && v[27], "QUERY_STATE flags");
		v = mem.peek32(QSTATE + 32'h0C); check(v[7:0] == 8'h20, "QUERY_STATE fmt=0x20");
		v = mem.peek32(QSTATE + 32'h20); check(v == FB1, "QUERY_STATE active_fb_base");
		v = mem.peek32(QSTATE + 32'h18); check(v == 32'd3, "QUERY_STATE pri_cookie");
		v = mem.peek32(QSTATE + 32'h1C); check(v == 32'd2, "QUERY_STATE cur_cookie");
		group("flip_cursor");

		/* ---------------- 4. EVENT RING, I2C, SCANOUT READ ERR ---------------- */
		mem.poke32(COMP + 40, 32'd0); mem.poke32(COMP + 44, 32'd0);
		mem.poke32(EV_RING, 32'd0);
		host_write(GHCI_IRQ_STATUS, 32'hFFFF);
		ring_put(ghci_hdr(8'h56, 8'd7, 16'h0301));
		ring_put(32'd0);
		ring_put(EV_RING); ring_put(32'd0);
		ring_put(32'h001F_0004);
		ring_put(COMP + 40); ring_put(32'd0);
		doorbell;
		wait_mem64_nz(COMP + 40, 64'd1, 5000);
		wait_mem32(EV_RING, 32'd1, 20000);
		v = mem.peek32(EV_RING + 32'h10); check(v == 32'd1, "VSYNC event in ring");
		wait_reg(GHCI_IRQ_STATUS, 32'd1 << GHCI_IRQ_DISPLAY, 32'd1 << GHCI_IRQ_DISPLAY, 500);

		/* 0x57 I2C_XFER (no external slave -> NACK) */
		mem.poke32(COMP + 48, 32'd0); mem.poke32(COMP + 52, 32'd0);
		ring_put(ghci_hdr(8'h57, 8'd10, 16'h0100));
		ring_put(32'd0);
		ring_put(32'h50);
		ring_put(32'd1);
		ring_put(I2C_BUF); ring_put(32'd0);
		ring_put(COMP + 48); ring_put(32'd0);
		ring_put(32'h16); ring_put(32'd0);
		doorbell;
		wait_mem64_nz(COMP + 48, 64'h16, 200000);
		v = mem.peek32(I2C_BUF); check(v == {16'd0, 16'd1}, "I2C NACK status=1");

		/* Scanout outside aperture (0x90000) -> DISP_ERROR without CP fault */
		ring_put(ghci_hdr(8'h51, 8'd10, 16'd0));
		ring_put(32'd0);
		ring_put(32'h00090000); ring_put(32'd0);
		ring_put(STRIDE0); ring_put(32'h28);
		ring_put(32'h02);	/* IMMEDIATE */
		ring_put(32'd4);
		ring_put(32'd0); ring_put(32'd0);
		ring_fence;
		doorbell;
		wait_fence(10000);
		repeat (500) @(posedge clk);
		host_read(GHCI_STATUS, v); check(!v[GHCI_STATUS_FAULTED], "scanout read error does not fault CP");
		/* Restore FB0 */
		ring_put(ghci_hdr(8'h51, 8'd10, 16'd0));
		ring_put(32'd0); ring_put(FB0); ring_put(32'd0);
		ring_put(STRIDE0); ring_put(32'h28); ring_put(32'h02); ring_put(32'd5);
		ring_put(32'd0); ring_put(32'd0);
		ring_fence;
		doorbell;
		wait_fence(10000);
		group("event_i2c_err");

		/* ---------------- 5. HALT & CTRL.RESET ---------------- */
		mem.poke32(REC + 48, 32'd0);
		ring_put(ghci_hdr(8'h51, 8'd10, 16'd0));
		ring_put(32'd0); ring_put(FB1); ring_put(32'd0);
		ring_put(STRIDE0); ring_put(32'h28);
		ring_put(32'h09);	/* VSYNC_WAIT | RECORD_ENABLE */
		ring_put(32'd6);
		ring_put(REC + 48); ring_put(32'd0);
		doorbell;
		repeat (200) @(posedge clk);
		host_write(GHCI_CTRL, (32'd1 << GHCI_CTRL_RUN) | (32'd1 << GHCI_CTRL_HALT));
		wait_reg(GHCI_STATUS, 32'd1 << GHCI_STATUS_HALTED, 32'd1 << GHCI_STATUS_HALTED, 2000);
		repeat (8000) @(posedge clk);	/* >2 frames while HALTED: record deferred */
		v = mem.peek32(REC + 48); check(v == 32'd0, "record deferred while HALTED");
		host_write(GHCI_CTRL, 32'd1 << GHCI_CTRL_RUN);
		wait_mem32(REC + 48, 32'd6, 5000);

		/* Queue VSYNC_WAIT flip followed by 0x56 EVENT_SETUP, then hit CTRL.RESET */
		mem.poke32(REC + 64, 32'd0);
		mem.poke32(COMP + 56, 32'd0); mem.poke32(COMP + 60, 32'd0);
		ring_put(ghci_hdr(8'h51, 8'd10, 16'd0));
		ring_put(32'd0); ring_put(FB0); ring_put(32'd0);
		ring_put(STRIDE0); ring_put(32'h28); ring_put(32'h09); ring_put(32'd7);
		ring_put(REC + 64); ring_put(32'd0);
		ring_put(ghci_hdr(8'h56, 8'd7, 16'h0101));
		ring_put(32'd0); ring_put(EV_RING); ring_put(32'd0);
		ring_put(32'h000F_0004);
		ring_put(COMP + 56); ring_put(32'd0);
		doorbell;
		repeat (200) @(posedge clk);
		reset_cp;
		/* Queued 0x56 cancelled with 0x8000...; accepted DC flip 7 completes after reset */
		wait_mem64_nz(COMP + 56, 64'h8000_0000_0000_0000, 5000);
		wait_mem32(REC + 64, 32'd7, 20000);
		/* Verify event ring disabled after reset */
		mem.poke32(COMP + 64, 32'd0); mem.poke32(COMP + 68, 32'd0);
		ring_put(ghci_hdr(8'h53, 8'd9, 16'h0100));
		ring_put(32'd0); ring_put(QSTATE); ring_put(32'd0); ring_put(32'd128);
		ring_put(COMP + 64); ring_put(32'd0); ring_put(32'h17); ring_put(32'd0);
		doorbell;
		wait_mem64_nz(COMP + 64, 64'h17, 5000);
		v = mem.peek32(QSTATE + 32'h0C); check(!v[16], "event ring disabled on CTRL.RESET");
		group("halt_reset");

		/* ---------------- 6. DECODE FAULT KINDS ---------------- */
		/* 0x51 wrong dwords (9 instead of 10) -> BAD_REG (3) */
		ring_put(ghci_hdr(8'h51, 8'd9, 16'd0));
		repeat (8) ring_put(32'd0);
		doorbell;
		wait_reg(GHCI_STATUS, 32'd1 << GHCI_STATUS_FAULTED, 32'd1 << GHCI_STATUS_FAULTED, 4000);
		host_read(GHCI_FAULT_INFO, v);
		check(v[3:0] == GHCI_FAULT_KIND_BAD_REG, "0x51 length mismatch -> BAD_REG (3)");
		reset_cp;

		/* 0x50 display_id=1 -> INVALID_OP (1) */
		ring_put(ghci_hdr(8'h50, 8'd6, 16'd0));
		ring_put(32'd1);
		repeat (4) ring_put(32'd0);
		doorbell;
		wait_reg(GHCI_STATUS, 32'd1 << GHCI_STATUS_FAULTED, 32'd1 << GHCI_STATUS_FAULTED, 4000);
		host_read(GHCI_FAULT_INFO, v);
		check(v[3:0] == GHCI_FAULT_KIND_INVALID_OP, "0x50 bad display_id -> INVALID_OP (1)");
		group("fault_kinds");

		if (errors == 0)
			$display("PASS atg_top_disp");
		else
			$display("FAIL atg_top_disp (%0d errors)", errors);
		$finish;
	end

	initial begin
		#100000000;
		$display("FAIL atg_top_disp: timeout");
		$finish;
	end

	wire unused_ok = &{1'b0, irq, h_bid, h_bresp, h_rid, h_rresp, h_rlast, px_rgb, tmds, px_de,
		px_hs, px_vs, pclk_sel, scl_t, sda_t};
endmodule

`default_nettype wire
