/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_top: Self-checking Verilog-2005 full-chip smoke testbench for atg_top.
 *   1. MMIO REG_MAGIC (0x4748_4349) read
 *   2. CTRL.RUN + OP_NOP + OP_FILL_BUFFER -> atg_blt -> atg_mc -> AXI4 memory write
 *   3. DC scanout pixel output (with AXI4 read response responder)
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_top;

	localparam [16:0] REG_MAGIC      = 17'h000;
	localparam [16:0] REG_CTRL       = 17'h014;
	localparam [16:0] REG_IRQ_ENABLE = 17'h03C;
	localparam [31:0] GHCI_MAGIC     = 32'h4748_4349;

	localparam [31:0] OP_NOP         = 32'h0000_0000;
	localparam [31:0] OP_FILL_BUFFER = 32'h0000_0043;

	localparam [3:0]  CLIENT_BLT     = 4'd1;
	localparam [3:0]  CLIENT_DC      = 4'd9;

	reg          clk;
	reg          rst_n;

	reg          reg_req_valid;
	wire         reg_req_ready;
	reg          reg_req_write;
	reg  [16:0]  reg_req_addr;
	reg  [31:0]  reg_req_wdata;

	wire         reg_rdata_valid;
	reg          reg_rdata_ready;
	wire [31:0]  reg_rdata_data;

	reg          pkt_valid;
	wire         pkt_ready;
	reg  [31:0]  pkt_data;

	reg          mem_ready_valid;
	wire         mem_ready_ready;
	reg          mem_ready;

	wire         irq_valid;
	reg          irq_ready;
	wire         irq;

	wire         axi_req_valid;
	reg          axi_req_ready;
	wire         axi_req_id;
	wire         axi_req_write;
	wire [63:0]  axi_req_addr;
	wire [63:0]  axi_req_wstrb;
	wire [511:0] axi_req_wdata;
	wire [3:0]   axi_req_client_id;
	wire [7:0]   axi_req_tag;
	wire         axi_req_nocache;

	reg          axi_rsp_valid;
	wire         axi_rsp_ready;
	reg          axi_rsp_id;
	reg          axi_rsp_write;
	reg  [511:0] axi_rsp_rdata;
	reg          axi_rsp_error;
	reg  [3:0]   axi_rsp_client_id;
	reg  [7:0]   axi_rsp_tag;
	reg          axi_rsp_nocache;

	reg          dc_cfg_valid;
	wire         dc_cfg_ready;
	reg          dc_cfg_enable;
	reg  [39:0]  dc_cfg_fb_base;
	reg  [15:0]  dc_cfg_pitch_bytes;

	wire         dc_px_valid;
	reg          dc_px_ready;
	wire [23:0]  dc_px_rgb;
	wire         dc_px_de;
	wire         dc_px_hs;
	wire         dc_px_vs;
	wire [29:0]  dc_px_tmds;

	wire         cpu_win_out_valid;
	reg          cpu_win_out_ready;
	wire         cpu_win_out_fw_running;
	wire         cpu_win_out_wdt_hold;
	wire         cpu_win_out_uop_valid;
	wire [31:0]  cpu_win_out_uop_data;
	wire         cpu_win_out_dma_error;

	reg          cpu_mem_load_en;
	reg  [11:0]  cpu_mem_load_addr;
	reg  [31:0]  cpu_mem_load_wdata;

	atg_top dut (
		.clk                    (clk),
		.rst_n                  (rst_n),
		.reg_req_valid          (reg_req_valid),
		.reg_req_ready          (reg_req_ready),
		.reg_req_write          (reg_req_write),
		.reg_req_addr           (reg_req_addr),
		.reg_req_wdata          (reg_req_wdata),
		.reg_rdata_valid        (reg_rdata_valid),
		.reg_rdata_ready        (reg_rdata_ready),
		.reg_rdata_data         (reg_rdata_data),
		.pkt_valid              (pkt_valid),
		.pkt_ready              (pkt_ready),
		.pkt_data               (pkt_data),
		.mem_ready_valid        (mem_ready_valid),
		.mem_ready_ready        (mem_ready_ready),
		.mem_ready              (mem_ready),
		.irq_valid              (irq_valid),
		.irq_ready              (irq_ready),
		.irq                    (irq),
		.axi_req_valid          (axi_req_valid),
		.axi_req_ready          (axi_req_ready),
		.axi_req_id             (axi_req_id),
		.axi_req_write          (axi_req_write),
		.axi_req_addr           (axi_req_addr),
		.axi_req_wstrb          (axi_req_wstrb),
		.axi_req_wdata          (axi_req_wdata),
		.axi_req_client_id      (axi_req_client_id),
		.axi_req_tag            (axi_req_tag),
		.axi_req_nocache        (axi_req_nocache),
		.axi_rsp_valid          (axi_rsp_valid),
		.axi_rsp_ready          (axi_rsp_ready),
		.axi_rsp_id             (axi_rsp_id),
		.axi_rsp_write          (axi_rsp_write),
		.axi_rsp_rdata          (axi_rsp_rdata),
		.axi_rsp_error          (axi_rsp_error),
		.axi_rsp_client_id      (axi_rsp_client_id),
		.axi_rsp_tag            (axi_rsp_tag),
		.axi_rsp_nocache        (axi_rsp_nocache),
		.dc_cfg_valid           (dc_cfg_valid),
		.dc_cfg_ready           (dc_cfg_ready),
		.dc_cfg_enable          (dc_cfg_enable),
		.dc_cfg_fb_base         (dc_cfg_fb_base),
		.dc_cfg_pitch_bytes     (dc_cfg_pitch_bytes),
		.dc_px_valid            (dc_px_valid),
		.dc_px_ready            (dc_px_ready),
		.dc_px_rgb              (dc_px_rgb),
		.dc_px_de               (dc_px_de),
		.dc_px_hs               (dc_px_hs),
		.dc_px_vs               (dc_px_vs),
		.dc_px_tmds             (dc_px_tmds),
		.cpu_win_out_valid      (cpu_win_out_valid),
		.cpu_win_out_ready      (cpu_win_out_ready),
		.cpu_win_out_fw_running (cpu_win_out_fw_running),
		.cpu_win_out_wdt_hold   (cpu_win_out_wdt_hold),
		.cpu_win_out_uop_valid  (cpu_win_out_uop_valid),
		.cpu_win_out_uop_data   (cpu_win_out_uop_data),
		.cpu_win_out_dma_error  (cpu_win_out_dma_error),
		.cpu_mem_load_en        (cpu_mem_load_en),
		.cpu_mem_load_addr      (cpu_mem_load_addr),
		.cpu_mem_load_wdata     (cpu_mem_load_wdata)
	);

	initial clk = 1'b0;
	always #5 clk = ~clk;

	integer blt_write_seen;
	integer dc_read_seen;
	integer dc_px_seen;
	integer cycle_cnt;

	/* AXI4 Slave Responder (handles BLT writes and DC reads) */
	always @(posedge clk) begin
		if (!rst_n) begin
			axi_rsp_valid     <= 1'b0;
			axi_rsp_id        <= 1'b0;
			axi_rsp_write     <= 1'b0;
			axi_rsp_rdata     <= 512'd0;
			axi_rsp_error     <= 1'b0;
			axi_rsp_client_id <= 4'd0;
			axi_rsp_tag       <= 8'd0;
			axi_rsp_nocache   <= 1'b0;
			blt_write_seen    <= 0;
			dc_read_seen      <= 0;
		end else begin
			if (axi_rsp_valid && axi_rsp_ready) begin
				axi_rsp_valid <= 1'b0;
			end
			if (axi_req_valid && axi_req_ready) begin
				axi_rsp_valid     <= 1'b1;
				axi_rsp_id        <= axi_req_id;
				axi_rsp_write     <= axi_req_write;
				axi_rsp_error     <= 1'b0;
				axi_rsp_client_id <= axi_req_client_id;
				axi_rsp_tag       <= axi_req_tag;
				axi_rsp_nocache   <= axi_req_nocache;
				if (!axi_req_write) begin
					axi_rsp_rdata <= {16{32'h0011_2233}};
				end else begin
					axi_rsp_rdata <= 512'd0;
				end
				if (axi_req_write && (axi_req_client_id == CLIENT_BLT)) begin
					blt_write_seen <= blt_write_seen + 1;
				end
				if (!axi_req_write && (axi_req_client_id == CLIENT_DC)) begin
					dc_read_seen <= dc_read_seen + 1;
				end
			end
		end
	end

	always @(posedge clk) begin
		if (!rst_n) begin
			dc_px_seen <= 0;
		end else if (dc_px_valid && dc_px_ready) begin
			dc_px_seen <= dc_px_seen + 1;
		end
	end

	task send_reg_req;
		input        wr;
		input [16:0] addr;
		input [31:0] wdata;
		begin
			@(negedge clk);
			reg_req_valid = 1'b1;
			reg_req_write = wr;
			reg_req_addr  = addr;
			reg_req_wdata = wdata;
			@(posedge clk);
			while (!reg_req_ready) @(posedge clk);
			@(negedge clk);
			reg_req_valid = 1'b0;
		end
	endtask

	task read_reg;
		input  [16:0] addr;
		output [31:0] rdata;
		begin
			send_reg_req(1'b0, addr, 32'd0);
			@(posedge clk);
			while (!reg_rdata_valid) @(posedge clk);
			rdata = reg_rdata_data;
		end
	endtask

	task send_pkt;
		input [31:0] word;
		begin
			@(negedge clk);
			pkt_valid = 1'b1;
			pkt_data  = word;
			@(posedge clk);
			while (!pkt_ready) @(posedge clk);
			@(negedge clk);
			pkt_valid = 1'b0;
		end
	endtask

	reg [31:0] rd_val;

	initial begin
		rst_n              = 1'b0;
		reg_req_valid      = 1'b0;
		reg_req_write      = 1'b0;
		reg_req_addr       = 17'd0;
		reg_req_wdata      = 32'd0;
		reg_rdata_ready    = 1'b1;
		pkt_valid          = 1'b0;
		pkt_data           = 32'd0;
		mem_ready_valid    = 1'b1;
		mem_ready          = 1'b1;
		irq_ready          = 1'b1;
		axi_req_ready      = 1'b1;
		dc_cfg_valid       = 1'b0;
		dc_cfg_enable      = 1'b0;
		dc_cfg_fb_base     = 40'd0;
		dc_cfg_pitch_bytes = 16'd0;
		dc_px_ready        = 1'b1;
		cpu_win_out_ready  = 1'b1;
		cpu_mem_load_en    = 1'b0;
		cpu_mem_load_addr  = 12'd0;
		cpu_mem_load_wdata = 32'd0;

		repeat (5) @(posedge clk);
		@(negedge clk);
		rst_n = 1'b1;
		repeat (3) @(posedge clk);

		/* Test 1: MMIO REG_MAGIC read */
		read_reg(REG_MAGIC, rd_val);
		if (rd_val !== GHCI_MAGIC) begin
			$display("FAIL: REG_MAGIC expected 0x%08x, got 0x%08x", GHCI_MAGIC, rd_val);
			$finish;
		end
		$display("PASS: REG_MAGIC = 0x%08x", rd_val);

		/* Test 2: CTRL.RUN + OP_NOP + OP_FILL_BUFFER -> atg_blt -> atg_mc -> AXI4 write */
		send_reg_req(1'b1, REG_IRQ_ENABLE, 32'h0000_0001);
		send_reg_req(1'b1, REG_CTRL, 32'h0000_0042);
		send_pkt(OP_NOP);
		send_pkt(OP_FILL_BUFFER);

		cycle_cnt = 0;
		while ((blt_write_seen == 0) && (cycle_cnt < 500)) begin
			@(posedge clk);
			cycle_cnt = cycle_cnt + 1;
		end
		if (blt_write_seen == 0) begin
			$display("FAIL: OP_FILL_BUFFER did not produce BLT AXI4 write within 500 cycles");
			$finish;
		end
		$display("PASS: OP_FILL_BUFFER produced %0d BLT AXI4 write(s) in %0d cycles",
			blt_write_seen, cycle_cnt);

		/* Test 3: DC scanout pixel output */
		@(negedge clk);
		dc_cfg_valid       = 1'b1;
		dc_cfg_enable      = 1'b1;
		dc_cfg_fb_base     = 40'h00_8000_0000;
		dc_cfg_pitch_bytes = 16'd2560;
		@(posedge clk);
		while (!dc_cfg_ready) @(posedge clk);
		@(negedge clk);
		dc_cfg_valid = 1'b0;

		cycle_cnt = 0;
		while ((dc_px_seen < 4) && (cycle_cnt < 500)) begin
			@(posedge clk);
			cycle_cnt = cycle_cnt + 1;
		end
		if (dc_px_seen < 4) begin
			$display("FAIL: DC did not emit 4 pixels within 500 cycles (seen=%0d)", dc_px_seen);
			$finish;
		end
		$display("PASS: DC scanout emitted %0d pixels (dc_reads=%0d) in %0d cycles",
			dc_px_seen, dc_read_seen, cycle_cnt);

		$display("ALL TESTS PASSED");
		$finish;
	end

endmodule

`default_nettype wire
