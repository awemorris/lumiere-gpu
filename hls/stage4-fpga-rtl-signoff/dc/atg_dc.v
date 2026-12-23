/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc: Display Controller top wrapper (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *   - Instantiates atg_dc_core + atg_amb_wrap + externalized 2048x512b pixel FIFO
 *   - Pixel FIFO uses hw_ram_block #(.W(512), .ADDR_W(11)) with hw_add pointers
 *     and supports DcFifoReq.clear synchronous flush + 1-cycle registered read
 *   - Exposes unpacked Class E valid/ready cfg and px ports + dc_urgent/dc_panic
 *   - Exposes Lumiere 64B AMB client port (amb_req_*, amb_rsp_* without rsp_ready)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer PA_BITS          = 40,
	parameter integer OUTSTANDING_LOG2 = 3
) (
	input  wire                          clk,
	input  wire                          rst_n,
	/* DcConfig control channel (Class E) */
	input  wire                          cfg_valid,
	output wire                          cfg_ready,
	input  wire                          cfg_enable,
	input  wire [PA_BITS-1:0]            cfg_fb_base,
	input  wire [15:0]                   cfg_pitch_bytes,
	/* DcPixelOut scanout channel (Class E) */
	output wire                          px_valid,
	input  wire                          px_ready,
	output wire [23:0]                   px_rgb,
	output wire                          px_de,
	output wire                          px_hs,
	output wire                          px_vs,
	output wire [29:0]                   px_tmds,
	output wire                          dc_urgent,
	output wire                          dc_panic,
	/* Lumiere 64B AMB Client Port (amb_rsp has NO ready) */
	output wire                          amb_req_valid,
	input  wire                          amb_req_ready,
	output wire                          amb_req_write,
	output wire [PA_BITS-LINE_SHIFT-1:0] amb_req_line,
	output wire [LINE_BYTES-1:0]         amb_req_be,
	output wire [LINE_BYTES*8-1:0]       amb_req_wdata,
	output wire [7:0]                    amb_req_tag,
	output wire                          amb_req_nocache,
	input  wire                          amb_rsp_valid,
	input  wire                          amb_rsp_write,
	input  wire [7:0]                    amb_rsp_tag,
	input  wire [LINE_BYTES*8-1:0]       amb_rsp_rdata,
	input  wire                          amb_rsp_error,
	input  wire                          amb_rsp_nocache
);

	/* MSB-first boundary struct pack/unpack */
	wire [56:0] cfg_packed = {
		cfg_enable,
		cfg_fb_base[39:0],
		cfg_pitch_bytes
	};

	wire [58:0] px_packed;
	assign px_rgb    = px_packed[58:35];
	assign px_de     = px_packed[34];
	assign px_hs     = px_packed[33];
	assign px_vs     = px_packed[32];
	assign px_tmds   = px_packed[31:2];
	assign dc_urgent = px_valid ? px_packed[1] : 1'b0;
	assign dc_panic  = px_valid ? px_packed[0] : 1'b0;

	wire [619:0] xls_amb_req_dat;
	wire         xls_amb_req_vld;
	wire         xls_amb_req_rdy;
	wire [522:0] xls_amb_rsp_dat;
	wire         xls_amb_rsp_vld;
	wire         xls_amb_rsp_rdy;

	wire [513:0] fifo_req_dat;
	wire         fifo_req_vld;
	wire         fifo_req_rdy;
	wire [511:0] fifo_rdata_dat;
	wire         fifo_rdata_vld;
	wire         fifo_rdata_rdy;

	atg_dc_core u_core (
		.clk               (clk),
		.rst_n             (rst_n),
		._cfg_r            (cfg_packed),
		._cfg_r_vld        (cfg_valid),
		._cfg_r_rdy        (cfg_ready),
		._amb_req_s        (xls_amb_req_dat),
		._amb_req_s_vld    (xls_amb_req_vld),
		._amb_req_s_rdy    (xls_amb_req_rdy),
		._amb_rsp_r        (xls_amb_rsp_dat),
		._amb_rsp_r_vld    (xls_amb_rsp_vld),
		._amb_rsp_r_rdy    (xls_amb_rsp_rdy),
		._fifo_req_s       (fifo_req_dat),
		._fifo_req_s_vld   (fifo_req_vld),
		._fifo_req_s_rdy   (fifo_req_rdy),
		._fifo_rdata_r     (fifo_rdata_dat),
		._fifo_rdata_r_vld (fifo_rdata_vld),
		._fifo_rdata_r_rdy (fifo_rdata_rdy),
		._px_s             (px_packed),
		._px_s_vld         (px_valid),
		._px_s_rdy         (px_ready)
	);

	atg_amb_wrap #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2)
	) u_amb_wrap (
		.clk             (clk),
		.rst_n           (rst_n),
		.xls_amb_req_dat (xls_amb_req_dat),
		.xls_amb_req_vld (xls_amb_req_vld),
		.xls_amb_req_rdy (xls_amb_req_rdy),
		.xls_amb_rsp_dat (xls_amb_rsp_dat),
		.xls_amb_rsp_vld (xls_amb_rsp_vld),
		.xls_amb_rsp_rdy (xls_amb_rsp_rdy),
		.amb_req_valid   (amb_req_valid),
		.amb_req_ready   (amb_req_ready),
		.amb_req_write   (amb_req_write),
		.amb_req_line    (amb_req_line),
		.amb_req_be      (amb_req_be),
		.amb_req_wdata   (amb_req_wdata),
		.amb_req_tag     (amb_req_tag),
		.amb_req_nocache (amb_req_nocache),
		.amb_rsp_valid   (amb_rsp_valid),
		.amb_rsp_write   (amb_rsp_write),
		.amb_rsp_tag     (amb_rsp_tag),
		.amb_rsp_rdata   (amb_rsp_rdata),
		.amb_rsp_error   (amb_rsp_error),
		.amb_rsp_nocache (amb_rsp_nocache)
	);

	/* Externalized 2048x512b Pixel FIFO (hw_ram_block + hw_add pointers) */
	wire         fifo_req_write = fifo_req_dat[513];
	wire         fifo_req_clear = fifo_req_dat[512];
	wire [511:0] fifo_req_wdata = fifo_req_dat[511:0];

	reg   [10:0] fifo_wr_ptr_q;
	reg   [10:0] fifo_rd_ptr_q;
	reg          fifo_rdata_vld_q;
	wire  [10:0] fifo_wr_ptr_inc;
	wire  [10:0] fifo_rd_ptr_inc;

	assign fifo_req_rdy   = !(fifo_rdata_vld_q && !fifo_rdata_rdy);
	assign fifo_rdata_vld = fifo_rdata_vld_q;

	wire fifo_req_fire = fifo_req_vld && fifo_req_rdy;
	wire fifo_ram_we   = fifo_req_fire && fifo_req_write;
	wire fifo_ram_re   = fifo_req_fire && !fifo_req_write && !fifo_req_clear;

	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(11)) u_fifo_wr_inc (
		.a(fifo_wr_ptr_q), .b(11'd1), .ci(1'b0), .s(fifo_wr_ptr_inc), .co()
	);
	hw_add #(.W(11)) u_fifo_rd_inc (
		.a(fifo_rd_ptr_q), .b(11'd1), .ci(1'b0), .s(fifo_rd_ptr_inc), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	hw_ram_block #(
		.W      (512),
		.ADDR_W (11)
	) u_px_fifo_ram (
		.clk   (clk),
		.ena   (fifo_ram_we),
		.wea   (fifo_ram_we),
		.addra (fifo_wr_ptr_q),
		.dina  (fifo_req_wdata),
		.enb   (fifo_ram_re),
		.addrb (fifo_rd_ptr_q),
		.doutb (fifo_rdata_dat)
	);

	always @(posedge clk) begin
		if (!rst_n) begin
			fifo_wr_ptr_q    <= 11'd0;
			fifo_rd_ptr_q    <= 11'd0;
			fifo_rdata_vld_q <= 1'b0;
		end else begin
			if (fifo_req_fire && fifo_req_clear) begin
				fifo_wr_ptr_q <= 11'd0;
				fifo_rd_ptr_q <= 11'd0;
			end else begin
				if (fifo_ram_we) fifo_wr_ptr_q <= fifo_wr_ptr_inc;
				if (fifo_ram_re) fifo_rd_ptr_q <= fifo_rd_ptr_inc;
			end

			if (fifo_ram_re) begin
				fifo_rdata_vld_q <= 1'b1;
			end else if (fifo_rdata_vld_q && fifo_rdata_rdy) begin
				fifo_rdata_vld_q <= 1'b0;
			end
		end
	end

endmodule

`default_nettype wire
