/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_eth_mdio: IEEE 802.3 Clause 22 Management Data I/O (MDC/MDIO) Master.
 *
 * Frame format (64 MDC cycles):
 *   - 32-bit Preamble (all 1s)
 *   - 2-bit Start of Frame (2'b01)
 *   - 2-bit Opcode (2'b01 = Write, 2'b10 = Read)
 *   - 5-bit PHYAD
 *   - 5-bit REGAD
 *   - 2-bit Turnaround (Write: 2'b10 driven; Read: Z, 0 driven by PHY)
 *   - 16-bit Data (MSB first)
 *
 * f_mdc = f_clk / (2 * (clkdiv_i + 1)). Default clkdiv=19 @ 100 MHz -> 2.5 MHz.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_eth_mdio (
	input  wire        clk,
	input  wire        rst_n,

	input  wire        start_i,
	input  wire        write_i,
	input  wire [4:0]  phyad_i,
	input  wire [4:0]  regad_i,
	input  wire [15:0] wdata_i,
	input  wire [7:0]  clkdiv_i,

	output wire        busy_o,
	output reg         done_o,
	output reg  [15:0] rdata_o,

	output reg         mdc_o,
	input  wire        mdio_i,
	output reg         mdio_o,
	output reg         mdio_oe
);
	localparam [1:0] ST_IDLE = 2'd0;
	localparam [1:0] ST_PRE  = 2'd1;
	localparam [1:0] ST_BODY = 2'd2;
	localparam [1:0] ST_END  = 2'd3;

	reg [1:0]  state_q;
	reg [7:0]  div_latched_q;
	reg [7:0]  div_cnt_q;
	reg [5:0]  bit_cnt_q;
	reg        wr_q;
	reg [31:0] tx_shift_q;
	reg [15:0] rx_shift_q;

	/* 2-FF synchronizer on asynchronous MDIO input */
	(* ASYNC_REG = "TRUE" *) reg mdio_s1;
	(* ASYNC_REG = "TRUE" *) reg mdio_s2;

	assign busy_o = (state_q != ST_IDLE);

	/* Clamp clkdiv == 0 to safe 2.5 MHz default (19 @ 100 MHz); latch on START */
	wire [7:0] div_init = (clkdiv_i == 8'd0) ? 8'd19 : clkdiv_i;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state_q       <= ST_IDLE;
			div_latched_q <= 8'd19;
			div_cnt_q     <= 8'd0;
			bit_cnt_q     <= 6'd0;
			wr_q          <= 1'b0;
			tx_shift_q    <= 32'hFFFF_FFFF;
			rx_shift_q    <= 16'd0;
			rdata_o       <= 16'd0;
			done_o        <= 1'b0;
			mdc_o         <= 1'b0;
			mdio_o        <= 1'b1;
			mdio_oe       <= 1'b0;
			mdio_s1       <= 1'b1;
			mdio_s2       <= 1'b1;
		end else begin
			done_o  <= 1'b0;
			mdio_s1 <= mdio_i;
			mdio_s2 <= mdio_s1;

			case (state_q)
				ST_IDLE: begin
					mdc_o   <= 1'b0;
					mdio_oe <= 1'b0;
					mdio_o  <= 1'b1;
					if (start_i) begin
						wr_q          <= write_i;
						div_latched_q <= div_init;
						tx_shift_q    <= {
							2'b01,
							write_i ? 2'b01 : 2'b10,
							phyad_i,
							regad_i,
							2'b10,
							wdata_i
						};
						bit_cnt_q     <= 6'd0;
						div_cnt_q     <= div_init;
						mdio_oe       <= 1'b1;
						mdio_o        <= 1'b1;
						state_q       <= ST_PRE;
					end
				end

				ST_PRE: begin
					if (div_cnt_q == 8'd0) begin
						div_cnt_q <= div_latched_q;
						if (!mdc_o) begin
							mdc_o <= 1'b1;
						end else begin
							mdc_o <= 1'b0;
							if (bit_cnt_q == 6'd31) begin
								bit_cnt_q  <= 6'd0;
								mdio_oe    <= 1'b1;
								mdio_o     <= tx_shift_q[31];
								tx_shift_q <= {tx_shift_q[30:0], 1'b1};
								state_q    <= ST_BODY;
							end else begin
								bit_cnt_q <= bit_cnt_q + 6'd1;
							end
						end
					end else begin
						div_cnt_q <= div_cnt_q - 8'd1;
					end
				end

				ST_BODY: begin
					if (div_cnt_q == 8'd0) begin
						div_cnt_q <= div_latched_q;
						if (!mdc_o) begin
							/* Rising edge of MDC: sample synchronized MDIO during read data phase */
							mdc_o <= 1'b1;
							if (!wr_q && (bit_cnt_q >= 6'd16)) begin
								rx_shift_q <= {rx_shift_q[14:0], mdio_s2};
							end
						end else begin
							/* Falling edge of MDC: advance bit and drive next output */
							mdc_o <= 1'b0;
							if (bit_cnt_q == 6'd31) begin
								mdio_oe <= 1'b0;
								mdio_o  <= 1'b1;
								if (!wr_q)
									rdata_o <= rx_shift_q;
								state_q <= ST_END;
							end else begin
								bit_cnt_q  <= bit_cnt_q + 6'd1;
								tx_shift_q <= {tx_shift_q[30:0], 1'b1};
								if (!wr_q && (bit_cnt_q >= 6'd13)) begin
									/* Release MDIO for TA (bits 14..15) and read data (bits 16..31) */
									mdio_oe <= 1'b0;
									mdio_o  <= 1'b1;
								end else begin
									mdio_oe <= 1'b1;
									mdio_o  <= tx_shift_q[31];
								end
							end
						end
					end else begin
						div_cnt_q <= div_cnt_q - 8'd1;
					end
				end

				ST_END: begin
					if (div_cnt_q == 8'd0) begin
						done_o  <= 1'b1;
						state_q <= ST_IDLE;
					end else begin
						div_cnt_q <= div_cnt_q - 8'd1;
					end
				end
			endcase
		end
	end
endmodule

`default_nettype wire
