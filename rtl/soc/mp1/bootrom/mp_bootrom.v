/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_bootrom: 32 KiB synchronous Block RAM BootROM (0x0001_0000 - 0x0001_7FFF).
 * Initialized via $readmemh(INIT_FILE, rom) when INIT_FILE != "".
 * AXI4-Lite 32-bit slave: reads return BRAM data (OKAY); writes return SLVERR.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_bootrom #(
	parameter AW        = 13,  /* 2^13 = 8192 words = 32 KiB */
	parameter INIT_FILE = ""
) (
	input  wire        clk,
	input  wire        rst_n,
	input  wire        bus_rst_n,

	/* AXI4-Lite 32-bit Slave */
	input  wire [14:0] s_axi_awaddr,
	input  wire [2:0]  s_axi_awprot,
	input  wire        s_axi_awvalid,
	output wire        s_axi_awready,
	input  wire [31:0] s_axi_wdata,
	input  wire [3:0]  s_axi_wstrb,
	input  wire        s_axi_wvalid,
	output wire        s_axi_wready,
	output wire [1:0]  s_axi_bresp,
	output reg         s_axi_bvalid,
	input  wire        s_axi_bready,

	input  wire [14:0] s_axi_araddr,
	input  wire [2:0]  s_axi_arprot,
	input  wire        s_axi_arvalid,
	output wire        s_axi_arready,
	output wire [31:0] s_axi_rdata,
	output wire [1:0]  s_axi_rresp,
	output reg         s_axi_rvalid,
	input  wire        s_axi_rready
);
	localparam DEPTH = (1 << AW);

	(* ram_style = "block" *) reg [31:0] rom [0:DEPTH-1];
	reg [31:0] rdata_q;

	integer i;
	initial begin
		/* Default to RV64I self-jump (jal x0, 0) so a missing INIT_FILE halts
		 * safely at RESET_PC instead of executing NOPs past the end of ROM. */
		for (i = 0; i < DEPTH; i = i + 1)
			rom[i] = 32'h0000_006F;
		if (INIT_FILE != "") begin
			$readmemh(INIT_FILE, rom);
`ifndef SYNTHESIS
			if (rom[0] === 32'h0000_006F)
				$display("WARNING: mp_bootrom INIT_FILE '%s' appears unloaded (rom[0]=0x0000006f)", INIT_FILE);
`endif
		end
		rdata_q = 32'd0;
	end

	wire bus_rst_eff_n = rst_n && bus_rst_n;

	/* Read-only write responder: accept AW+W, return SLVERR (2'b10) */
	reg aw_held;
	reg w_held;

	assign s_axi_awready = bus_rst_eff_n && !aw_held && !s_axi_bvalid;
	assign s_axi_wready  = bus_rst_eff_n && !w_held  && !s_axi_bvalid;
	assign s_axi_bresp   = 2'b10; /* SLVERR: read-only ROM */

	wire aw_fire = s_axi_awvalid && s_axi_awready;
	wire w_fire  = s_axi_wvalid  && s_axi_wready;
	wire wr_do   = bus_rst_eff_n && (aw_held || aw_fire) && (w_held || w_fire) && !s_axi_bvalid;

	/* Read path: 1-cycle synchronous BRAM latency */
	assign s_axi_arready = bus_rst_eff_n && !s_axi_rvalid;
	assign s_axi_rresp   = 2'b00; /* OKAY */
	assign s_axi_rdata   = rdata_q;

	wire rd_fire = bus_rst_eff_n && s_axi_arvalid && s_axi_arready;

	always @(posedge clk) begin
		if (rd_fire)
			rdata_q <= rom[s_axi_araddr[AW+1:2]];
	end

	always @(posedge clk or negedge bus_rst_eff_n) begin
		if (!bus_rst_eff_n) begin
			aw_held      <= 1'b0;
			w_held       <= 1'b0;
			s_axi_bvalid <= 1'b0;
			s_axi_rvalid <= 1'b0;
		end else begin
			if (aw_fire && !wr_do) aw_held <= 1'b1;
			if (w_fire  && !wr_do) w_held  <= 1'b1;
			if (wr_do) begin
				aw_held      <= 1'b0;
				w_held       <= 1'b0;
				s_axi_bvalid <= 1'b1;
			end else if (s_axi_bvalid && s_axi_bready) begin
				s_axi_bvalid <= 1'b0;
			end

			if (rd_fire) begin
				s_axi_rvalid <= 1'b1;
			end else if (s_axi_rvalid && s_axi_rready) begin
				s_axi_rvalid <= 1'b0;
			end
		end
	end

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, s_axi_awaddr, s_axi_awprot, s_axi_wdata, s_axi_wstrb,
	                   s_axi_arprot, s_axi_araddr[1:0]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
