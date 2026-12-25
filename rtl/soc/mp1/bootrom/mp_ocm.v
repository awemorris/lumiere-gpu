/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_ocm: 32 KiB On-Chip SRAM (0x0002_0000 - 0x0002_7FFF), BootROM stack & scratchpad.
 * UltraScale+ RAMB36E2 byte-write-enabled Block RAM inference (UG901 template).
 * AXI4-Lite 32-bit slave.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_ocm #(
	parameter AW = 13 /* 2^13 = 8192 words = 32 KiB */
) (
	input  wire        clk,
	input  wire        rst_n,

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
	/* Top 32 bytes (8 words: 0x7FE0..0x7FFF) form the secondary-hart wakeup
	 * mailbox (0x7FE0=MPWK seal, 0x7FE8=reserved, 0x7FF0=entry PC, 0x7FF8=arg).
	 * Backed by flip-flops cleared on warm/cold reset (!rst_n) so Hart 1 can
	 * never observe a stale OCM entry address after a warm reset. */
	localparam [AW-1:0] MBOX_BASE_WORD = DEPTH - 8;

	(* ram_style = "block" *) reg [31:0] ram [0:DEPTH-1];
	reg [31:0] mbox_reg [0:7];
	reg [31:0] rdata_ram_q;
	reg [31:0] rdata_mbox_q;
	reg        rd_is_mbox_q;

	integer init_i;
	initial begin
		for (init_i = 0; init_i < DEPTH; init_i = init_i + 1)
			ram[init_i] = 32'd0;
		for (init_i = 0; init_i < 8; init_i = init_i + 1)
			mbox_reg[init_i] = 32'd0;
		rdata_ram_q  = 32'd0;
		rdata_mbox_q = 32'd0;
		rd_is_mbox_q = 1'b0;
	end

	/* AXI4-Lite write address/data capture */
	reg        aw_held;
	reg [14:0] aw_addr_q;
	reg        w_held;
	reg [31:0] w_data_q;
	reg [3:0]  w_strb_q;

	assign s_axi_awready = !aw_held && !s_axi_bvalid;
	assign s_axi_wready  = !w_held  && !s_axi_bvalid;
	assign s_axi_bresp   = 2'b00; /* OKAY */

	wire aw_fire = s_axi_awvalid && s_axi_awready;
	wire w_fire  = s_axi_wvalid  && s_axi_wready;

	wire        wr_do   = (aw_held || aw_fire) && (w_held || w_fire) && !s_axi_bvalid;
	wire [14:0] wr_addr = aw_held ? aw_addr_q : s_axi_awaddr;
	wire [31:0] wr_data = w_held  ? w_data_q  : s_axi_wdata;
	wire [3:0]  wr_strb = w_held  ? w_strb_q  : s_axi_wstrb;

	wire        wr_is_mbox = (wr_addr[AW+1:2] >= MBOX_BASE_WORD);
	wire        rd_is_mbox = (s_axi_araddr[AW+1:2] >= MBOX_BASE_WORD);
	wire [2:0]  wr_mbox_ix = wr_addr[4:2];
	wire [2:0]  rd_mbox_ix = s_axi_araddr[4:2];

	/* Serialize read after write when both arrive same cycle -> clean single-port BRAM */
	assign s_axi_arready = !s_axi_rvalid && !wr_do;
	assign s_axi_rresp   = 2'b00;
	assign s_axi_rdata   = rd_is_mbox_q ? rdata_mbox_q : rdata_ram_q;

	wire rd_fire = s_axi_arvalid && s_axi_arready;

	/* Single-port byte-WE BRAM process (non-mailbox address range) */
	integer bi;
	always @(posedge clk) begin
		if (wr_do && !wr_is_mbox) begin
			for (bi = 0; bi < 4; bi = bi + 1) begin
				if (wr_strb[bi])
					ram[wr_addr[AW+1:2]][bi*8 +: 8] <= wr_data[bi*8 +: 8];
			end
		end else if (rd_fire && !rd_is_mbox) begin
			rdata_ram_q <= ram[s_axi_araddr[AW+1:2]];
		end
	end

	/* Reset-cleared mailbox registers (0x7FE0..0x7FFF) + AXI4-Lite control */
	integer mi, mbi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			aw_held      <= 1'b0;
			aw_addr_q    <= 15'd0;
			w_held       <= 1'b0;
			w_data_q     <= 32'd0;
			w_strb_q     <= 4'd0;
			s_axi_bvalid <= 1'b0;
			s_axi_rvalid <= 1'b0;
			rd_is_mbox_q <= 1'b0;
			rdata_mbox_q <= 32'd0;
			for (mi = 0; mi < 8; mi = mi + 1)
				mbox_reg[mi] <= 32'd0;
		end else begin
			if (aw_fire && !wr_do) begin
				aw_held   <= 1'b1;
				aw_addr_q <= s_axi_awaddr;
			end
			if (w_fire && !wr_do) begin
				w_held   <= 1'b1;
				w_data_q <= s_axi_wdata;
				w_strb_q <= s_axi_wstrb;
			end

			if (wr_do) begin
				aw_held      <= 1'b0;
				w_held       <= 1'b0;
				s_axi_bvalid <= 1'b1;
				if (wr_is_mbox) begin
					for (mbi = 0; mbi < 4; mbi = mbi + 1) begin
						if (wr_strb[mbi])
							mbox_reg[wr_mbox_ix][mbi*8 +: 8] <= wr_data[mbi*8 +: 8];
					end
				end
			end else if (s_axi_bvalid && s_axi_bready) begin
				s_axi_bvalid <= 1'b0;
			end

			if (rd_fire) begin
				s_axi_rvalid <= 1'b1;
				rd_is_mbox_q <= rd_is_mbox;
				if (rd_is_mbox)
					rdata_mbox_q <= mbox_reg[rd_mbox_ix];
			end else if (s_axi_rvalid && s_axi_rready) begin
				s_axi_rvalid <= 1'b0;
			end
		end
	end

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, s_axi_awprot, s_axi_arprot, wr_addr[1:0], s_axi_araddr[1:0]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
