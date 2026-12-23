/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_cp: Self-checking Verilog-2005 testbench for atg_cp.
 *   - Exercises Class E valid/ready handshakes with randomized backpressure
 *   - Covers cp.x unit tests: CAPS/MAGIC/VERSION/STATUS reads, CTRL.RESET/RUN/HALT,
 *     NOP/DRAW/DISPATCH/FILL_BUFFER/QUERY_CAPS/FENCE, IRQ RW1C, invalid-op & AMB faults,
 *     and 768-entry STATE[0..767] replay on CTRL.RESET.
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_cp;

	localparam [31:0] GHCI_MAGIC       = 32'h4748_4349;
	localparam [31:0] GHCI_VERSION_1_0 = 32'h0001_0000;
	localparam [31:0] BOOT_CAPS_VAL    = 32'h0000_0039;

	localparam [16:0] REG_MAGIC      = 17'h0_0000;
	localparam [16:0] REG_VERSION    = 17'h0_0004;
	localparam [16:0] REG_BOOT_CAPS  = 17'h0_0008;
	localparam [16:0] REG_STATUS     = 17'h0_0010;
	localparam [16:0] REG_CTRL       = 17'h0_0014;
	localparam [16:0] REG_FAULT_INFO = 17'h0_0018;
	localparam [16:0] REG_IRQ_STATUS = 17'h0_0038;
	localparam [16:0] REG_IRQ_ENABLE = 17'h0_003C;

	localparam [7:0] OP_NOP           = 8'h00;
	localparam [7:0] OP_QUERY_CAPS    = 8'h15;
	localparam [7:0] OP_DRAW          = 8'h27;
	localparam [7:0] OP_DISPATCH_BASE = 8'h2F;
	localparam [7:0] OP_DISPATCH      = 8'h30;
	localparam [7:0] OP_FENCE         = 8'h33;
	localparam [7:0] OP_FILL_BUFFER   = 8'h43;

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

	reg          mc_idle_valid;
	wire         mc_idle_ready;
	reg          mc_idle;

	wire         mc_quiesce_valid;
	reg          mc_quiesce_ready;
	wire         mc_quiesce;

	wire         st_pipe_valid;
	reg          st_pipe_ready;
	wire         st_pipe_we;
	wire [9:0]   st_pipe_idx;
	wire [31:0]  st_pipe_wdata;
	wire [7:0]   st_pipe_ctrl;
	wire         st_pipe_core_rst_n;

	wire         vf_kick_valid;
	reg          vf_kick_ready;
	wire [31:0]  vf_kick_index_count;
	wire [31:0]  vf_kick_instance_count;
	wire [31:0]  vf_kick_first_index;
	wire [31:0]  vf_kick_vertex_offset;
	wire [31:0]  vf_kick_first_instance;
	wire         vf_kick_indexed;
	wire [3:0]   vf_kick_topology;

	wire         su_kick_valid;
	reg          su_kick_ready;
	wire [31:0]  su_kick_base_x;
	wire [31:0]  su_kick_base_y;
	wire [31:0]  su_kick_base_z;
	wire [31:0]  su_kick_count_x;
	wire [31:0]  su_kick_count_y;
	wire [31:0]  su_kick_count_z;
	wire [9:0]   su_kick_wg_size_x;
	wire [9:0]   su_kick_wg_size_y;
	wire [9:0]   su_kick_wg_size_z;
	wire [31:0]  su_kick_pc;

	wire         blt_kick_valid;
	reg          blt_kick_ready;
	wire [2:0]   blt_kick_op;
	wire [31:0]  blt_kick_dst_addr;
	wire [31:0]  blt_kick_src_addr;
	wire [15:0]  blt_kick_dst_pitch;
	wire [15:0]  blt_kick_src_pitch;
	wire [15:0]  blt_kick_width;
	wire [15:0]  blt_kick_height;
	wire [127:0] blt_kick_color;
	wire [7:0]   blt_kick_fmt;

	wire         cpu_cmd_valid;
	reg          cpu_cmd_ready;
	wire         cpu_cmd_pkt_valid;
	wire [31:0]  cpu_cmd_pkt_word;
	wire [39:0]  cpu_cmd_dma_addr;
	wire         cpu_cmd_dma_go;

	wire         irq_valid;
	reg          irq_ready;
	wire         irq;

	wire         amb_req_valid;
	reg          amb_req_ready;
	wire         amb_req_write;
	wire [33:0]  amb_req_line;
	wire [63:0]  amb_req_be;
	wire [511:0] amb_req_wdata;
	wire [7:0]   amb_req_tag;
	wire         amb_req_nocache;

	reg          amb_rsp_valid;
	reg          amb_rsp_write;
	reg  [7:0]   amb_rsp_tag;
	reg  [511:0] amb_rsp_rdata;
	reg          amb_rsp_error;
	reg          amb_rsp_nocache;

	atg_cp dut (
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
		.mc_idle_valid          (mc_idle_valid),
		.mc_idle_ready          (mc_idle_ready),
		.mc_idle                (mc_idle),
		.mc_quiesce_valid       (mc_quiesce_valid),
		.mc_quiesce_ready       (mc_quiesce_ready),
		.mc_quiesce             (mc_quiesce),
		.st_pipe_valid          (st_pipe_valid),
		.st_pipe_ready          (st_pipe_ready),
		.st_pipe_we             (st_pipe_we),
		.st_pipe_idx            (st_pipe_idx),
		.st_pipe_wdata          (st_pipe_wdata),
		.st_pipe_ctrl           (st_pipe_ctrl),
		.st_pipe_core_rst_n     (st_pipe_core_rst_n),
		.vf_kick_valid          (vf_kick_valid),
		.vf_kick_ready          (vf_kick_ready),
		.vf_kick_index_count    (vf_kick_index_count),
		.vf_kick_instance_count (vf_kick_instance_count),
		.vf_kick_first_index    (vf_kick_first_index),
		.vf_kick_vertex_offset  (vf_kick_vertex_offset),
		.vf_kick_first_instance (vf_kick_first_instance),
		.vf_kick_indexed        (vf_kick_indexed),
		.vf_kick_topology       (vf_kick_topology),
		.su_kick_valid          (su_kick_valid),
		.su_kick_ready          (su_kick_ready),
		.su_kick_base_x         (su_kick_base_x),
		.su_kick_base_y         (su_kick_base_y),
		.su_kick_base_z         (su_kick_base_z),
		.su_kick_count_x        (su_kick_count_x),
		.su_kick_count_y        (su_kick_count_y),
		.su_kick_count_z        (su_kick_count_z),
		.su_kick_wg_size_x      (su_kick_wg_size_x),
		.su_kick_wg_size_y      (su_kick_wg_size_y),
		.su_kick_wg_size_z      (su_kick_wg_size_z),
		.su_kick_pc             (su_kick_pc),
		.blt_kick_valid         (blt_kick_valid),
		.blt_kick_ready         (blt_kick_ready),
		.blt_kick_op            (blt_kick_op),
		.blt_kick_dst_addr      (blt_kick_dst_addr),
		.blt_kick_src_addr      (blt_kick_src_addr),
		.blt_kick_dst_pitch     (blt_kick_dst_pitch),
		.blt_kick_src_pitch     (blt_kick_src_pitch),
		.blt_kick_width         (blt_kick_width),
		.blt_kick_height        (blt_kick_height),
		.blt_kick_color         (blt_kick_color),
		.blt_kick_fmt           (blt_kick_fmt),
		.cpu_cmd_valid          (cpu_cmd_valid),
		.cpu_cmd_ready          (cpu_cmd_ready),
		.cpu_cmd_pkt_valid      (cpu_cmd_pkt_valid),
		.cpu_cmd_pkt_word       (cpu_cmd_pkt_word),
		.cpu_cmd_dma_addr       (cpu_cmd_dma_addr),
		.cpu_cmd_dma_go         (cpu_cmd_dma_go),
		.irq_valid              (irq_valid),
		.irq_ready              (irq_ready),
		.irq                    (irq),
		.amb_req_valid          (amb_req_valid),
		.amb_req_ready          (amb_req_ready),
		.amb_req_write          (amb_req_write),
		.amb_req_line           (amb_req_line),
		.amb_req_be             (amb_req_be),
		.amb_req_wdata          (amb_req_wdata),
		.amb_req_tag            (amb_req_tag),
		.amb_req_nocache        (amb_req_nocache),
		.amb_rsp_valid          (amb_rsp_valid),
		.amb_rsp_write          (amb_rsp_write),
		.amb_rsp_tag            (amb_rsp_tag),
		.amb_rsp_rdata          (amb_rsp_rdata),
		.amb_rsp_error          (amb_rsp_error),
		.amb_rsp_nocache        (amb_rsp_nocache)
	);

	initial clk = 1'b0;
	always #5 clk = ~clk;

	/* ========================================================================
	 * Randomized Class E Backpressure & Scoreboard Monitors
	 * ======================================================================== */

	reg [31:0] prng;
	reg        bp_enable;
	reg        mem_auto_rsp;
	reg        mem_inject_err;

	integer vf_kick_cnt;
	integer su_kick_cnt;
	integer blt_kick_cnt;
	integer cpu_cmd_cnt;
	integer amb_req_cnt;
	integer st_pipe_rst_cnt;
	integer st_pipe_replay_cnt;
	integer mc_quiesce_hi_cnt;
	integer mc_quiesce_lo_cnt;
	reg     last_irq_val;
	integer irq_evt_cnt;

	reg        rsp_pend;
	reg [2:0]  rsp_delay;
	reg [7:0]  rsp_pend_tag;
	reg        rsp_pend_nocache;
	reg        rsp_pend_err;

	always @(posedge clk) begin
		if (!rst_n) begin
			prng               <= 32'hA5A5_1357;
			reg_rdata_ready    <= 1'b1;
			mc_quiesce_ready   <= 1'b1;
			st_pipe_ready      <= 1'b1;
			vf_kick_ready      <= 1'b1;
			su_kick_ready      <= 1'b1;
			blt_kick_ready     <= 1'b1;
			cpu_cmd_ready      <= 1'b1;
			irq_ready          <= 1'b1;
			amb_req_ready      <= 1'b1;
			amb_rsp_valid      <= 1'b0;
			amb_rsp_write      <= 1'b0;
			amb_rsp_tag        <= 8'd0;
			amb_rsp_rdata      <= 512'd0;
			amb_rsp_error      <= 1'b0;
			amb_rsp_nocache    <= 1'b0;
			rsp_pend           <= 1'b0;
			rsp_delay          <= 3'd0;
			rsp_pend_tag       <= 8'd0;
			rsp_pend_nocache   <= 1'b0;
			rsp_pend_err       <= 1'b0;
			vf_kick_cnt        <= 0;
			su_kick_cnt        <= 0;
			blt_kick_cnt       <= 0;
			cpu_cmd_cnt        <= 0;
			amb_req_cnt        <= 0;
			st_pipe_rst_cnt    <= 0;
			st_pipe_replay_cnt <= 0;
			mc_quiesce_hi_cnt  <= 0;
			mc_quiesce_lo_cnt  <= 0;
			last_irq_val       <= 1'b0;
			irq_evt_cnt        <= 0;
		end else begin
			prng <= {prng[30:0], prng[31] ^ prng[21] ^ prng[1] ^ prng[0]};
			if (bp_enable) begin
				reg_rdata_ready  <= prng[0] | prng[1];
				mc_quiesce_ready <= prng[2] | prng[3];
				st_pipe_ready    <= prng[4] | prng[5];
				vf_kick_ready    <= prng[6] | prng[7];
				su_kick_ready    <= prng[8] | prng[9];
				blt_kick_ready   <= prng[10] | prng[11];
				cpu_cmd_ready    <= prng[12] | prng[13];
				irq_ready        <= prng[14] | prng[15];
				amb_req_ready    <= prng[16] | prng[17];
			end else begin
				reg_rdata_ready  <= 1'b1;
				mc_quiesce_ready <= 1'b1;
				st_pipe_ready    <= 1'b1;
				vf_kick_ready    <= 1'b1;
				su_kick_ready    <= 1'b1;
				blt_kick_ready   <= 1'b1;
				cpu_cmd_ready    <= 1'b1;
				irq_ready        <= 1'b1;
				amb_req_ready    <= 1'b1;
			end

			if (vf_kick_valid && vf_kick_ready) begin
				vf_kick_cnt <= vf_kick_cnt + 1;
			end
			if (su_kick_valid && su_kick_ready) begin
				su_kick_cnt <= su_kick_cnt + 1;
			end
			if (blt_kick_valid && blt_kick_ready) begin
				blt_kick_cnt <= blt_kick_cnt + 1;
			end
			if (cpu_cmd_valid && cpu_cmd_ready) begin
				cpu_cmd_cnt <= cpu_cmd_cnt + 1;
			end
			if (mc_quiesce_valid && mc_quiesce_ready) begin
				if (mc_quiesce) begin
					mc_quiesce_hi_cnt <= mc_quiesce_hi_cnt + 1;
				end else begin
					mc_quiesce_lo_cnt <= mc_quiesce_lo_cnt + 1;
				end
			end
			if (st_pipe_valid && st_pipe_ready) begin
				if (!st_pipe_core_rst_n) begin
					st_pipe_rst_cnt <= st_pipe_rst_cnt + 1;
				end
				if (st_pipe_we) begin
					st_pipe_replay_cnt <= st_pipe_replay_cnt + 1;
				end
			end
			if (irq_valid && irq_ready) begin
				last_irq_val <= irq;
				irq_evt_cnt  <= irq_evt_cnt + 1;
			end

			amb_rsp_valid <= 1'b0;
			if (amb_req_valid && amb_req_ready) begin
				amb_req_cnt <= amb_req_cnt + 1;
				if (mem_auto_rsp) begin
					rsp_pend         <= 1'b1;
					rsp_delay        <= bp_enable ? {1'b0, prng[19:18]} : 3'd1;
					rsp_pend_tag     <= amb_req_tag;
					rsp_pend_nocache <= amb_req_nocache;
					rsp_pend_err     <= mem_inject_err;
				end
			end else if (rsp_pend) begin
				if (rsp_delay == 3'd0) begin
					amb_rsp_valid   <= 1'b1;
					amb_rsp_write   <= 1'b1;
					amb_rsp_tag     <= rsp_pend_tag;
					amb_rsp_rdata   <= 512'd0;
					amb_rsp_error   <= rsp_pend_err;
					amb_rsp_nocache <= rsp_pend_nocache;
					rsp_pend        <= 1'b0;
				end else begin
					rsp_delay <= rsp_delay - 3'd1;
				end
			end
		end
	end

	/* ========================================================================
	 * Helper Tasks
	 * ======================================================================== */

	task hcr_write;
		input [16:0] addr;
		input [31:0] data;
		integer cyc;
		begin
			@(negedge clk);
			reg_req_valid = 1'b1;
			reg_req_write = 1'b1;
			reg_req_addr  = addr;
			reg_req_wdata = data;
			cyc = 0;
			@(posedge clk);
			while (!reg_req_ready) begin
				cyc = cyc + 1;
				if (cyc > 200) begin
					$display("FAIL: hcr_write timeout addr=0x%05x", addr);
					$fatal(1);
				end
				@(posedge clk);
			end
			@(negedge clk);
			reg_req_valid = 1'b0;
		end
	endtask

	task hcr_read;
		input  [16:0] addr;
		output [31:0] rdata;
		integer cyc;
		begin
			@(negedge clk);
			reg_req_valid = 1'b1;
			reg_req_write = 1'b0;
			reg_req_addr  = addr;
			reg_req_wdata = 32'd0;
			cyc = 0;
			@(posedge clk);
			while (!reg_req_ready) begin
				cyc = cyc + 1;
				if (cyc > 200) begin
					$display("FAIL: hcr_read req timeout addr=0x%05x", addr);
					$fatal(1);
				end
				@(posedge clk);
			end
			@(negedge clk);
			reg_req_valid = 1'b0;
			cyc = 0;
			while (!(reg_rdata_valid && reg_rdata_ready)) begin
				cyc = cyc + 1;
				if (cyc > 200) begin
					$display("FAIL: hcr_read rsp timeout addr=0x%05x", addr);
					$fatal(1);
				end
				@(posedge clk);
			end
			rdata = reg_rdata_data;
		end
	endtask

	task send_pkt;
		input [31:0] pkt;
		integer cyc;
		begin
			@(negedge clk);
			pkt_valid = 1'b1;
			pkt_data  = pkt;
			cyc = 0;
			@(posedge clk);
			while (!pkt_ready) begin
				cyc = cyc + 1;
				if (cyc > 500) begin
					$display("FAIL: send_pkt timeout pkt=0x%08x", pkt);
					$fatal(1);
				end
				@(posedge clk);
			end
			@(negedge clk);
			pkt_valid = 1'b0;
		end
	endtask

	task send_mc_idle;
		input val;
		integer cyc;
		begin
			@(negedge clk);
			mc_idle_valid = 1'b1;
			mc_idle       = val;
			cyc = 0;
			@(posedge clk);
			while (!mc_idle_ready) begin
				cyc = cyc + 1;
				if (cyc > 200) begin
					$display("FAIL: send_mc_idle timeout");
					$fatal(1);
				end
				@(posedge clk);
			end
			@(negedge clk);
			mc_idle_valid = 1'b0;
		end
	endtask

	task check_eq32;
		input [31:0] got;
		input [31:0] exp;
		input [255:0] msg;
		begin
			if (got !== exp) begin
				$display("FAIL %0s: got=0x%08x exp=0x%08x", msg, got, exp);
				$fatal(1);
			end
		end
	endtask

	/* ========================================================================
	 * Test Suite
	 * ======================================================================== */

	reg [31:0] rval;
	integer    wait_cyc;
	integer    prev_irq_cnt;

	initial begin
		rst_n           = 1'b0;
		bp_enable       = 1'b0;
		mem_auto_rsp    = 1'b1;
		mem_inject_err  = 1'b0;
		reg_req_valid   = 1'b0;
		reg_req_write   = 1'b0;
		reg_req_addr    = 17'd0;
		reg_req_wdata   = 32'd0;
		pkt_valid       = 1'b0;
		pkt_data        = 32'd0;
		mem_ready_valid = 1'b0;
		mem_ready       = 1'b1;
		mc_idle_valid   = 1'b0;
		mc_idle         = 1'b1;

		repeat (5) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		/* 1. HCR Identification & Initial Status Reads */
		hcr_read(REG_MAGIC, rval);
		check_eq32(rval, GHCI_MAGIC, "REG_MAGIC");
		hcr_read(REG_VERSION, rval);
		check_eq32(rval, GHCI_VERSION_1_0, "REG_VERSION");
		hcr_read(REG_BOOT_CAPS, rval);
		check_eq32(rval, BOOT_CAPS_VAL, "REG_BOOT_CAPS");
		hcr_read(REG_STATUS, rval);
		check_eq32(rval, 32'h0000_1900, "REG_STATUS_IDLE");

		/* 2. Enable IRQ_ENABLE[1:0] + CTRL.RUN + IRQ_GLOBAL, run NOP & FENCE */
		hcr_write(REG_IRQ_ENABLE, 32'h0000_0043);
		hcr_write(REG_CTRL, 32'h0000_0042);
		hcr_read(REG_STATUS, rval);
		check_eq32(rval, 32'h0000_1901, "REG_STATUS_RUNNING");

		send_pkt({24'd0, OP_NOP});
		send_pkt({24'd0, OP_FENCE});

		wait_cyc = 0;
		while (irq_evt_cnt < 1) begin
			wait_cyc = wait_cyc + 1;
			if (wait_cyc > 200) begin
				$display("FAIL: timeout waiting for FENCE IRQ");
				$fatal(1);
			end
			@(posedge clk);
		end
		if (last_irq_val !== 1'b1 || amb_req_cnt !== 1) begin
			$display("FAIL: FENCE IRQ/AMB mismatch irq=%b cnt=%0d", last_irq_val, amb_req_cnt);
			$fatal(1);
		end

		/* RW1C clear IRQ_STATUS bit 0 -> irq drops to 0 */
		prev_irq_cnt = irq_evt_cnt;
		hcr_write(REG_IRQ_STATUS, 32'h0000_0001);
		wait_cyc = 0;
		while (irq_evt_cnt == prev_irq_cnt) begin
			wait_cyc = wait_cyc + 1;
			if (wait_cyc > 200) begin
				$display("FAIL: timeout waiting for IRQ drop after RW1C");
				$fatal(1);
			end
			@(posedge clk);
		end
		if (last_irq_val !== 1'b0) begin
			$display("FAIL: expected IRQ=0 after RW1C");
			$fatal(1);
		end

		/* 3. Ring Fetch with Randomized Class E Backpressure: DRAW, DISPATCH, FILL, QUERY_CAPS */
		bp_enable = 1'b1;
		send_pkt({24'd0, OP_DRAW});
		send_pkt({24'd0, OP_DISPATCH});
		send_pkt({24'd0, OP_FILL_BUFFER});
		send_pkt({24'h12_3456, OP_QUERY_CAPS});

		wait_cyc = 0;
		while (vf_kick_cnt < 1 || su_kick_cnt < 1 || blt_kick_cnt < 1 || cpu_cmd_cnt < 1) begin
			wait_cyc = wait_cyc + 1;
			if (wait_cyc > 500) begin
				$display("FAIL: timeout waiting for unit kicks vf=%0d su=%0d blt=%0d cpu=%0d",
					vf_kick_cnt, su_kick_cnt, blt_kick_cnt, cpu_cmd_cnt);
				$fatal(1);
			end
			@(posedge clk);
		end

		/* 4. CTRL.HALT -> HALTED + QUIESCE + IRQ[6] */
		prev_irq_cnt = irq_evt_cnt;
		hcr_write(REG_CTRL, 32'h0000_0044);
		wait_cyc = 0;
		while (irq_evt_cnt == prev_irq_cnt) begin
			wait_cyc = wait_cyc + 1;
			if (wait_cyc > 200) begin
				$display("FAIL: timeout waiting for HALT IRQ");
				$fatal(1);
			end
			@(posedge clk);
		end
		hcr_read(REG_STATUS, rval);
		check_eq32(rval, 32'h0000_5902, "REG_STATUS_HALTED");
		hcr_write(REG_IRQ_STATUS, 32'h0000_0040);

		/* 5. Resume RUN and test INVALID_OP fault (OP_DISPATCH_BASE under MINOR=0) */
		hcr_write(REG_CTRL, 32'h0000_0042);
		send_pkt({24'd0, OP_DISPATCH_BASE});
		wait_cyc = 0;
		while (last_irq_val !== 1'b1) begin
			wait_cyc = wait_cyc + 1;
			if (wait_cyc > 200) begin
				$display("FAIL: timeout waiting for INVALID_OP fault IRQ");
				$fatal(1);
			end
			@(posedge clk);
		end
		hcr_read(REG_FAULT_INFO, rval);
		check_eq32(rval, 32'h0000_0001, "FAULT_INVALID_OP");
		hcr_read(REG_STATUS, rval);
		check_eq32(rval, 32'h0000_5904, "REG_STATUS_FAULTED");

		/* 6. CTRL.RESET -> mc_quiesce handshake + 768-entry STATE[0..767] replay */
		bp_enable = 1'b0;
		send_mc_idle(1'b0);
		hcr_write(REG_CTRL, 32'h0000_0001);
		wait_cyc = 0;
		while (mc_quiesce_hi_cnt < 1) begin
			wait_cyc = wait_cyc + 1;
			if (wait_cyc > 200) begin
				$display("FAIL: timeout waiting for mc_quiesce=1");
				$fatal(1);
			end
			@(posedge clk);
		end
		send_mc_idle(1'b1);
		wait_cyc = 0;
		while (st_pipe_replay_cnt < 768) begin
			wait_cyc = wait_cyc + 1;
			if (wait_cyc > 2000) begin
				$display("FAIL: timeout waiting for 768 STATE replay entries (got %0d)",
					st_pipe_replay_cnt);
				$fatal(1);
			end
			@(posedge clk);
		end
		if (st_pipe_rst_cnt < 1 || mc_quiesce_lo_cnt < 1) begin
			$display("FAIL: missing reset pulse or mc_quiesce=0");
			$fatal(1);
		end
		repeat (4) @(posedge clk);
		hcr_read(REG_STATUS, rval);
		check_eq32(rval, 32'h0000_1900, "REG_STATUS_POST_RESET_IDLE");
		/* CTRL.RESET must preserve IRQ_ENABLE */
		hcr_read(REG_IRQ_ENABLE, rval);
		check_eq32(rval, 32'h0000_0043, "IRQ_ENABLE_PRESERVED");

		/* 7. AMB Error on FENCE -> FAULT_AXI_ERROR (5) */
		mem_inject_err = 1'b1;
		hcr_write(REG_CTRL, 32'h0000_0042);
		send_pkt({24'd0, OP_FENCE});
		wait_cyc = 0;
		while (last_irq_val !== 1'b1) begin
			wait_cyc = wait_cyc + 1;
			if (wait_cyc > 200) begin
				$display("FAIL: timeout waiting for AMB error fault IRQ");
				$fatal(1);
			end
			@(posedge clk);
		end
		hcr_read(REG_FAULT_INFO, rval);
		check_eq32(rval, 32'h0000_0005, "FAULT_AXI_ERROR");

		$display("PASS: tb_cp all tests passed (vf=%0d su=%0d blt=%0d cpu=%0d amb=%0d replay=%0d)",
			vf_kick_cnt, su_kick_cnt, blt_kick_cnt, cpu_cmd_cnt,
			amb_req_cnt, st_pipe_replay_cnt);
		$finish;
	end

endmodule

`default_nettype wire
