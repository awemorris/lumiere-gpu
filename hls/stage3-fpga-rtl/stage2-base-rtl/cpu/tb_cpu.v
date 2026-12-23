/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_cpu: Self-checking Verilog-2005 testbench for atg_cpu.
 *   - Exercises Class E valid/ready handshakes with randomized backpressure
 *   - Covers cpu.x unit tests: ALU/imm, negative-immediate ADDI, fetch/exec,
 *     LUI/AUIPC, RV32M MUL/MULH/MULHSU/MULHU/DIV/DIVU/REM/REMU,
 *     AMB DMA write (normal + error), and software reset (core_rst_n=0)
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_cpu;

	localparam integer LINE_BYTES = 64;
	localparam integer LINE_SHIFT = 6;
	localparam integer PA_BITS    = 40;
	localparam integer MEM_ADDR_W = 12;

	reg          clk;
	reg          rst_n;

	reg          core_rst_n_valid;
	wire         core_rst_n_ready;
	reg          core_rst_n;

	reg          mem_load_en;
	reg  [11:0]  mem_load_addr;
	reg  [31:0]  mem_load_wdata;

	reg          win_cmd_valid;
	wire         win_cmd_ready;
	reg          win_cmd_pkt_valid;
	reg  [31:0]  win_cmd_pkt_word;
	reg  [39:0]  win_cmd_dma_addr;
	reg          win_cmd_dma_go;

	wire         win_out_valid;
	reg          win_out_ready;
	wire         win_out_fw_running;
	wire         win_out_wdt_hold;
	wire         win_out_uop_valid;
	wire [31:0]  win_out_uop_data;
	wire         win_out_dma_error;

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

	atg_cpu dut (
		.clk                (clk),
		.rst_n              (rst_n),
		.core_rst_n_valid   (core_rst_n_valid),
		.core_rst_n_ready   (core_rst_n_ready),
		.core_rst_n         (core_rst_n),
		.mem_load_en        (mem_load_en),
		.mem_load_addr      (mem_load_addr),
		.mem_load_wdata     (mem_load_wdata),
		.win_cmd_valid      (win_cmd_valid),
		.win_cmd_ready      (win_cmd_ready),
		.win_cmd_pkt_valid  (win_cmd_pkt_valid),
		.win_cmd_pkt_word   (win_cmd_pkt_word),
		.win_cmd_dma_addr   (win_cmd_dma_addr),
		.win_cmd_dma_go     (win_cmd_dma_go),
		.win_out_valid      (win_out_valid),
		.win_out_ready      (win_out_ready),
		.win_out_fw_running (win_out_fw_running),
		.win_out_wdt_hold   (win_out_wdt_hold),
		.win_out_uop_valid  (win_out_uop_valid),
		.win_out_uop_data   (win_out_uop_data),
		.win_out_dma_error  (win_out_dma_error),
		.amb_req_valid      (amb_req_valid),
		.amb_req_ready      (amb_req_ready),
		.amb_req_write      (amb_req_write),
		.amb_req_line       (amb_req_line),
		.amb_req_be         (amb_req_be),
		.amb_req_wdata      (amb_req_wdata),
		.amb_req_tag        (amb_req_tag),
		.amb_req_nocache    (amb_req_nocache),
		.amb_rsp_valid      (amb_rsp_valid),
		.amb_rsp_write      (amb_rsp_write),
		.amb_rsp_tag        (amb_rsp_tag),
		.amb_rsp_rdata      (amb_rsp_rdata),
		.amb_rsp_error      (amb_rsp_error),
		.amb_rsp_nocache    (amb_rsp_nocache)
	);

	/* 100 MHz clock */
	initial clk = 1'b0;
	always #5 clk = ~clk;

	/* PRNG for randomized Class E backpressure */
	reg [31:0] prng;
	reg        rand_bp_en;

	always @(posedge clk) begin
		if (!rst_n) begin
			prng          <= 32'hACE1_1234;
			win_out_ready <= 1'b1;
			amb_req_ready <= 1'b1;
		end else begin
			prng <= {prng[30:0], prng[31] ^ prng[21] ^ prng[1] ^ prng[0]};
			if (rand_bp_en) begin
				win_out_ready <= prng[0] | prng[3];
				amb_req_ready <= prng[1] | prng[4];
			end else begin
				win_out_ready <= 1'b1;
				amb_req_ready <= 1'b1;
			end
		end
	end

	/* Simple AMB slave responder */
	reg        amb_pending;
	reg [7:0]  amb_pending_tag;
	reg        amb_pending_wr;
	reg        amb_pending_nc;
	reg [33:0] last_amb_line;
	reg [63:0] last_amb_be;
	reg [511:0] last_amb_wdata;
	reg        inject_amb_err;
	integer    amb_req_count;

	always @(posedge clk) begin
		if (!rst_n) begin
			amb_rsp_valid   <= 1'b0;
			amb_rsp_write   <= 1'b0;
			amb_rsp_tag     <= 8'd0;
			amb_rsp_rdata   <= 512'd0;
			amb_rsp_error   <= 1'b0;
			amb_rsp_nocache <= 1'b0;
			amb_pending     <= 1'b0;
			amb_pending_tag <= 8'd0;
			amb_pending_wr  <= 1'b0;
			amb_pending_nc  <= 1'b0;
			last_amb_line   <= 34'd0;
			last_amb_be     <= 64'd0;
			last_amb_wdata  <= 512'd0;
			amb_req_count   <= 0;
		end else begin
			amb_rsp_valid <= 1'b0;
			if (amb_pending) begin
				amb_rsp_valid   <= 1'b1;
				amb_rsp_write   <= amb_pending_wr;
				amb_rsp_tag     <= amb_pending_tag;
				amb_rsp_rdata   <= 512'd0;
				amb_rsp_error   <= inject_amb_err;
				amb_rsp_nocache <= amb_pending_nc;
				amb_pending     <= 1'b0;
			end
			if (amb_req_valid && amb_req_ready) begin
				amb_pending     <= 1'b1;
				amb_pending_tag <= amb_req_tag;
				amb_pending_wr  <= amb_req_write;
				amb_pending_nc  <= amb_req_nocache;
				last_amb_line   <= amb_req_line;
				last_amb_be     <= amb_req_be;
				last_amb_wdata  <= amb_req_wdata;
				amb_req_count   <= amb_req_count + 1;
			end
		end
	end

	integer err_cnt;
	integer test_cnt;

	task check_eq32;
		input [31:0] got;
		input [31:0] exp;
		input [255:0] label;
		begin
			test_cnt = test_cnt + 1;
			if (got !== exp) begin
				$display("FAIL [%0s]: got=0x%08x exp=0x%08x @ %0t",
				         label, got, exp, $time);
				err_cnt = err_cnt + 1;
			end
		end
	endtask

	task check_eq1;
		input got;
		input exp;
		input [255:0] label;
		begin
			test_cnt = test_cnt + 1;
			if (got !== exp) begin
				$display("FAIL [%0s]: got=%b exp=%b @ %0t",
				         label, got, exp, $time);
				err_cnt = err_cnt + 1;
			end
		end
	endtask

	task load_insn;
		input [11:0] word_addr;
		input [31:0] insn;
		begin
			@(negedge clk);
			mem_load_en    = 1'b1;
			mem_load_addr  = word_addr;
			mem_load_wdata = insn;
			@(posedge clk);
			@(negedge clk);
			mem_load_en    = 1'b0;
		end
	endtask

	task step_win_cmd;
		input [31:0] pkt_word;
		input [39:0] dma_addr;
		input        dma_go;
		input [31:0] exp_uop;
		input        exp_dma_err;
		input [255:0] label;
		integer timeout;
		begin
			@(negedge clk);
			win_cmd_valid     = 1'b1;
			win_cmd_pkt_valid = 1'b1;
			win_cmd_pkt_word  = pkt_word;
			win_cmd_dma_addr  = dma_addr;
			win_cmd_dma_go    = dma_go;
			@(posedge clk);
			timeout = 0;
			while (!win_cmd_ready && timeout < 200) begin
				@(posedge clk);
				timeout = timeout + 1;
			end
			@(negedge clk);
			win_cmd_valid     = 1'b0;
			win_cmd_pkt_valid = 1'b0;

			timeout = 0;
			while (!(win_out_valid && win_out_ready) && timeout < 200) begin
				@(posedge clk);
				timeout = timeout + 1;
			end
			if (timeout >= 200) begin
				$display("FAIL [%0s]: timeout waiting for win_out_valid @ %0t",
				         label, $time);
				err_cnt = err_cnt + 1;
			end else begin
				check_eq1(win_out_fw_running, 1'b1, label);
				check_eq1(win_out_wdt_hold, 1'b0, label);
				check_eq1(win_out_uop_valid, 1'b1, label);
				check_eq32(win_out_uop_data, exp_uop, label);
				check_eq1(win_out_dma_error, exp_dma_err, label);
			end
		end
	endtask

	task send_core_rst_n;
		input val;
		integer timeout;
		begin
			@(negedge clk);
			core_rst_n_valid = 1'b1;
			core_rst_n       = val;
			@(posedge clk);
			timeout = 0;
			while (!core_rst_n_ready && timeout < 50) begin
				@(posedge clk);
				timeout = timeout + 1;
			end
			@(negedge clk);
			core_rst_n_valid = 1'b0;
		end
	endtask

	/* RV32IM instruction encoders */
	function [31:0] enc_r;
		input [6:0] f7;
		input [4:0] rs2;
		input [4:0] rs1;
		input [2:0] f3;
		input [4:0] rd;
		begin
			enc_r = {f7, rs2, rs1, f3, rd, 7'h33};
		end
	endfunction

	function [31:0] enc_i;
		input [11:0] imm;
		input [4:0]  rs1;
		input [2:0]  f3;
		input [4:0]  rd;
		begin
			enc_i = {imm, rs1, f3, rd, 7'h13};
		end
	endfunction

	function [31:0] enc_u;
		input [19:0] imm20;
		input [4:0]  rd;
		input [6:0]  op;
		begin
			enc_u = {imm20, rd, op};
		end
	endfunction

	initial begin
		rst_n             = 1'b0;
		core_rst_n_valid  = 1'b0;
		core_rst_n        = 1'b1;
		mem_load_en       = 1'b0;
		mem_load_addr     = 12'd0;
		mem_load_wdata    = 32'd0;
		win_cmd_valid     = 1'b0;
		win_cmd_pkt_valid = 1'b0;
		win_cmd_pkt_word  = 32'd0;
		win_cmd_dma_addr  = 40'd0;
		win_cmd_dma_go    = 1'b0;
		rand_bp_en        = 1'b0;
		inject_amb_err    = 1'b0;
		err_cnt           = 0;
		test_cnt          = 0;

		repeat (5) @(posedge clk);
		@(negedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		/* Load RV32IM program into IMEM (word addresses 0..22) */
		load_insn(12'd0,  enc_i(12'd42,    5'd0,  3'd0, 5'd1));       /* ADDI x1, x0, 42 */
		load_insn(12'd1,  enc_r(7'h01, 5'd1, 5'd1, 3'd0, 5'd2));      /* MUL x2, x1, x1 -> 1764 */
		load_insn(12'd2,  enc_i(12'hFFF,   5'd0,  3'd0, 5'd3));       /* ADDI x3, x0, -1 */
		load_insn(12'd3,  enc_u(20'h12345, 5'd4,  7'h37));            /* LUI x4, 0x12345 */
		load_insn(12'd4,  enc_u(20'h00001, 5'd5,  7'h17));            /* AUIPC x5, 0x1 (pc=16) */
		load_insn(12'd5,  enc_r(7'h20, 5'd3, 5'd1, 3'd0, 5'd6));      /* SUB x6, x1, x3 -> 43 */
		load_insn(12'd6,  enc_r(7'h00, 5'd1, 5'd3, 3'd2, 5'd7));      /* SLT x7, x3, x1 -> 1 */
		load_insn(12'd7,  enc_r(7'h00, 5'd1, 5'd3, 3'd3, 5'd8));      /* SLTU x8, x3, x1 -> 0 */
		load_insn(12'd8,  enc_r(7'h00, 5'd7, 5'd1, 3'd1, 5'd9));      /* SLL x9, x1, x7 -> 84 */
		load_insn(12'd9,  enc_i(12'h401,   5'd3,  3'd5, 5'd10));      /* SRAI x10, x3, 1 -> -1 */
		load_insn(12'd10, enc_i(12'h001,   5'd3,  3'd5, 5'd11));      /* SRLI x11, x3, 1 -> 0x7FFF_FFFF */
		load_insn(12'd11, enc_i(12'hFFE,   5'd0,  3'd0, 5'd12));      /* ADDI x12, x0, -2 (0xFFFFFFFE) */
		load_insn(12'd12, enc_r(7'h01, 5'd1, 5'd3, 3'd1, 5'd13));     /* MULH x13, x3(-1), x1(42) -> -1 */
		load_insn(12'd13, enc_r(7'h01, 5'd11, 5'd3, 3'd2, 5'd14));    /* MULHSU x14, -1, 0x7FFF_FFFF -> -1 */
		load_insn(12'd14, enc_r(7'h01, 5'd12, 5'd12, 3'd3, 5'd15));   /* MULHU x15, -2, -2 -> 0xFFFFFFFC */
		load_insn(12'd15, enc_i(12'hFD6,   5'd0,  3'd0, 5'd16));      /* ADDI x16, x0, -42 */
		load_insn(12'd16, enc_i(12'd5,     5'd0,  3'd0, 5'd17));      /* ADDI x17, x0, 5 */
		load_insn(12'd17, enc_r(7'h01, 5'd17, 5'd16, 3'd4, 5'd18));   /* DIV x18, -42, 5 -> -8 */
		load_insn(12'd18, enc_r(7'h01, 5'd17, 5'd16, 3'd6, 5'd19));   /* REM x19, -42, 5 -> -2 */
		load_insn(12'd19, enc_i(12'd2,     5'd0,  3'd0, 5'd20));      /* ADDI x20, x0, 2 */
		load_insn(12'd20, enc_r(7'h01, 5'd20, 5'd12, 3'd5, 5'd21));   /* DIVU x21, -2, 2 -> 0x7FFF_FFFF */
		load_insn(12'd21, enc_i(12'd3,     5'd0,  3'd0, 5'd22));      /* ADDI x22, x0, 3 */
		load_insn(12'd22, enc_r(7'h01, 5'd22, 5'd12, 3'd7, 5'd23));   /* REMU x23, -2, 3 -> 1 */
		load_insn(12'd23, enc_r(7'h01, 5'd0,  5'd16, 3'd4, 5'd24));   /* DIV x24, -42, 0 -> -1 */

		/* Enable randomized Class E backpressure */
		rand_bp_en = 1'b1;

		/* Run cpu.x unit tests + RV32IM suite */
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'd42,        1'b0, "ADDI_42");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'd1764,      1'b0, "MUL_42x42");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'hFFFF_FFFF, 1'b0, "ADDI_NEG1");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'h1234_5000, 1'b0, "LUI");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'h0000_1010, 1'b0, "AUIPC");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'd43,        1'b0, "SUB");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'd1,         1'b0, "SLT");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'd0,         1'b0, "SLTU");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'd84,        1'b0, "SLL");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'hFFFF_FFFF, 1'b0, "SRAI");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'h7FFF_FFFF, 1'b0, "SRLI");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'hFFFF_FFFE, 1'b0, "ADDI_NEG2");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'hFFFF_FFFF, 1'b0, "MULH");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'hFFFF_FFFF, 1'b0, "MULHSU");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'hFFFF_FFFC, 1'b0, "MULHU");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'hFFFF_FFD6, 1'b0, "ADDI_NEG42");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'd5,         1'b0, "ADDI_5");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'hFFFF_FFF8, 1'b0, "DIV");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'hFFFF_FFFE, 1'b0, "REM");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'd2,         1'b0, "ADDI_2");
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'h7FFF_FFFF, 1'b0, "DIVU");

		/* Test AMB DMA write (normal, dma_addr=0x00_8000_0110 -> line=0x2000_004, off=16) */
		inject_amb_err = 1'b0;
		step_win_cmd(32'hDEAD_BEEF, 40'h00_8000_0110, 1'b1, 32'd3, 1'b0, "DMA_OK");
		check_eq32({last_amb_line[31:0]}, 32'h0200_0004, "DMA_LINE");
		check_eq32(last_amb_be[31:0], 32'h000F_0000, "DMA_BE");
		check_eq32(last_amb_wdata[159:128], 32'hDEAD_BEEF, "DMA_WDATA");

		/* Test AMB DMA write with error */
		inject_amb_err = 1'b1;
		step_win_cmd(32'hCAFE_BABE, 40'h00_8000_0204, 1'b1, 32'd2, 1'b1, "DMA_ERR");
		inject_amb_err = 1'b0;

		/* Continue DIV by zero */
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'hFFFF_FFFF, 1'b0, "DIV_BY_ZERO");

		/* Test software reset via core_rst_n=0 -> PC resets to 0 */
		send_core_rst_n(1'b0);
		send_core_rst_n(1'b1);
		step_win_cmd(32'd0, 40'd0, 1'b0, 32'd42, 1'b0, "SW_RST_REEXEC");

		if (err_cnt == 0)
			$display("PASS: tb_cpu (%0d checks passed, %0d AMB txns)", test_cnt, amb_req_count);
		else
			$display("FAIL: tb_cpu (%0d errors out of %0d checks)", err_cnt, test_cnt);

		$finish;
	end

endmodule

`default_nettype wire
