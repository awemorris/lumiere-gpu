/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_uart16550: Lightweight NS16550A-compatible UART with AXI4-Lite slave.
 *
 * Register map (32-bit word-aligned, reg-shift = 2, OpenSBI/Linux ns16550a):
 *   0x00: RBR (RO, DLAB=0) / THR (WO, DLAB=0) / DLL (RW, DLAB=1)
 *   0x04: IER (RW, DLAB=0) / DLM (RW, DLAB=1)
 *   0x08: IIR (RO)         / FCR (WO: [0]=FIFO_EN, [1]=RX_CLR, [2]=TX_CLR)
 *   0x0C: LCR (RW: [1:0]=WLS, [7]=DLAB)
 *   0x10: MCR (RW: [4]=LOOP digital loopback)
 *   0x14: LSR (RO: [0]=DR, [1]=OE, [5]=THRE, [6]=TEMT)
 *   0x18: MSR (RO: 0xB0 DCD/DSR/CTS asserted)
 *   0x1C: SCR (RW: 8-bit scratchpad)
 *
 * Default baud divisor = 54 @ 100 MHz -> 100e6 / (16 * 54) = 115740 bps (+0.47%).
 * 16-byte TX FIFO and 16-byte RX FIFO, 16x oversampling RX with 2-FF sync.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_uart16550 #(
	parameter [15:0] DEFAULT_DIV = 16'd54,
	parameter FIFO_DEPTH_LOG2    = 4,
	parameter HAS_RX_INJ         = 0
) (
	input  wire        clk,
	input  wire        rst_n,
	input  wire        bus_rst_n,

	/* AXI4-Lite 32-bit Slave */
	input  wire [11:0] s_axi_awaddr,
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

	input  wire [11:0] s_axi_araddr,
	input  wire [2:0]  s_axi_arprot,
	input  wire        s_axi_arvalid,
	output wire        s_axi_arready,
	output reg  [31:0] s_axi_rdata,
	output wire [1:0]  s_axi_rresp,
	output reg         s_axi_rvalid,
	input  wire        s_axi_rready,

	/* UART pins & IRQ */
	output wire        uart_tx_o,
	input  wire        uart_rx_i,
	output wire        irq_o,

	/* Optional JTAG RX byte injection (active only when HAS_RX_INJ != 0) */
	input  wire        rx_inj_valid_i,
	input  wire [7:0]  rx_inj_data_i
);
	localparam FIFO_DEPTH = (1 << FIFO_DEPTH_LOG2);
	localparam PTR_W      = FIFO_DEPTH_LOG2 + 1;

	/* AXI4-Lite handshake: capture AW and W independently, respond once both arrive */
	reg        aw_held;
	reg [11:0] aw_addr_q;
	reg        w_held;
	reg [31:0] w_data_q;
	reg [3:0]  w_strb_q;

	wire bus_rst_eff_n = rst_n && bus_rst_n;

	assign s_axi_awready = bus_rst_eff_n && !aw_held && !s_axi_bvalid;
	assign s_axi_wready  = bus_rst_eff_n && !w_held  && !s_axi_bvalid;
	assign s_axi_bresp   = 2'b00; /* OKAY */

	wire aw_fire = s_axi_awvalid && s_axi_awready;
	wire w_fire  = s_axi_wvalid  && s_axi_wready;

	wire        wr_do   = bus_rst_eff_n && (aw_held || aw_fire) && (w_held || w_fire) && !s_axi_bvalid;
	wire [11:0] wr_addr = aw_held ? aw_addr_q : s_axi_awaddr;
	wire [31:0] wr_data = w_held  ? w_data_q  : s_axi_wdata;
	wire [3:0]  wr_strb = w_held  ? w_strb_q  : s_axi_wstrb;

	assign s_axi_arready = bus_rst_eff_n && !s_axi_rvalid;
	assign s_axi_rresp   = 2'b00; /* OKAY */
	wire   rd_do         = bus_rst_eff_n && s_axi_arvalid && s_axi_arready;

	/* UART registers */
	reg [7:0]  ier;
	reg [7:0]  lcr;
	reg [7:0]  mcr;
	reg [7:0]  scr;
	reg [15:0] div_q;
	reg        oe_flag;

	wire dlab = lcr[7];
	wire loop_en = mcr[4];

	/* 16x baud tick generator */
	reg [15:0] baud_cnt;
	wire [15:0] div_eff = (div_q == 16'd0) ? 16'd1 : div_q;
	wire tick_16x = (baud_cnt == 16'd0);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			baud_cnt <= DEFAULT_DIV - 16'd1;
		end else begin
			if (baud_cnt == 16'd0)
				baud_cnt <= div_eff - 16'd1;
			else
				baud_cnt <= baud_cnt - 16'd1;
		end
	end

	/* TX FIFO */
	reg [7:0]         tx_mem [0:FIFO_DEPTH-1];
	reg [PTR_W-1:0]   tx_wptr;
	reg [PTR_W-1:0]   tx_rptr;

	wire tx_empty = (tx_wptr == tx_rptr);
	wire tx_full  = (tx_wptr[PTR_W-1] != tx_rptr[PTR_W-1]) &&
	                (tx_wptr[FIFO_DEPTH_LOG2-1:0] == tx_rptr[FIFO_DEPTH_LOG2-1:0]);

	wire tx_push = wr_do && wr_strb[0] && (wr_addr[4:2] == 3'd0) && !dlab && !tx_full;
	wire tx_clr  = wr_do && wr_strb[0] && (wr_addr[4:2] == 3'd2) && wr_data[2];

	/* TX shift engine */
	reg       tx_busy;
	reg [3:0] tx_sub;     /* 0..15 sub-bit counter (16x) */
	reg [3:0] tx_bit_idx; /* 0=start, 1..8=data, 9=stop */
	reg [8:0] tx_shift;
	reg       tx_line;

	wire tx_pop = !tx_busy && !tx_empty && !tx_clr;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			tx_wptr    <= {PTR_W{1'b0}};
			tx_rptr    <= {PTR_W{1'b0}};
			tx_busy    <= 1'b0;
			tx_sub     <= 4'd0;
			tx_bit_idx <= 4'd0;
			tx_shift   <= 9'h1FF;
			tx_line    <= 1'b1;
		end else begin
			if (tx_clr) begin
				tx_wptr <= {PTR_W{1'b0}};
				tx_rptr <= {PTR_W{1'b0}};
			end else begin
				if (tx_push) begin
					tx_mem[tx_wptr[FIFO_DEPTH_LOG2-1:0]] <= wr_data[7:0];
					tx_wptr <= tx_wptr + {{(PTR_W-1){1'b0}}, 1'b1};
				end
				if (tx_pop) begin
					tx_rptr <= tx_rptr + {{(PTR_W-1){1'b0}}, 1'b1};
				end
			end

			if (!tx_busy) begin
				tx_line <= 1'b1;
				if (tx_pop) begin
					tx_busy    <= 1'b1;
					tx_sub     <= 4'd15;
					tx_bit_idx <= 4'd0;
					tx_shift   <= {1'b1, tx_mem[tx_rptr[FIFO_DEPTH_LOG2-1:0]]};
					tx_line    <= 1'b0; /* Start bit immediately */
				end
			end else if (tick_16x) begin
				if (tx_sub == 4'd0) begin
					if (tx_bit_idx == 4'd9) begin
						tx_busy <= 1'b0;
						tx_line <= 1'b1;
					end else begin
						tx_bit_idx <= tx_bit_idx + 4'd1;
						tx_line    <= tx_shift[0];
						tx_shift   <= {1'b1, tx_shift[8:1]};
						tx_sub     <= 4'd15;
					end
				end else begin
					tx_sub <= tx_sub - 4'd1;
				end
			end
		end
	end

	assign uart_tx_o = loop_en ? 1'b1 : tx_line;

	/* RX input 2-FF synchronizer + optional internal loopback */
	(* ASYNC_REG = "TRUE" *) reg rx_s1;
	(* ASYNC_REG = "TRUE" *) reg rx_s2;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rx_s1 <= 1'b1;
			rx_s2 <= 1'b1;
		end else begin
			rx_s1 <= uart_rx_i;
			rx_s2 <= rx_s1;
		end
	end

	wire rx_in = loop_en ? tx_line : rx_s2;

	/* RX FIFO */
	reg [7:0]         rx_mem [0:FIFO_DEPTH-1];
	reg [PTR_W-1:0]   rx_wptr;
	reg [PTR_W-1:0]   rx_rptr;

	wire rx_empty = (rx_wptr == rx_rptr);
	wire rx_full  = (rx_wptr[PTR_W-1] != rx_rptr[PTR_W-1]) &&
	                (rx_wptr[FIFO_DEPTH_LOG2-1:0] == rx_rptr[FIFO_DEPTH_LOG2-1:0]);

	wire rx_pop = rd_do && (s_axi_araddr[4:2] == 3'd0) && !dlab && !rx_empty;
	wire rx_clr = wr_do && wr_strb[0] && (wr_addr[4:2] == 3'd2) && wr_data[1];

	/* RX 16x oversampling FSM */
	localparam [1:0] RX_IDLE  = 2'd0;
	localparam [1:0] RX_START = 2'd1;
	localparam [1:0] RX_DATA  = 2'd2;
	localparam [1:0] RX_STOP  = 2'd3;

	reg [1:0] rx_state;
	reg [3:0] rx_sub;
	reg [2:0] rx_bit_idx;
	reg [7:0] rx_shift;

	wire lsr_read = rd_do && (s_axi_araddr[4:2] == 3'd5);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rx_wptr    <= {PTR_W{1'b0}};
			rx_rptr    <= {PTR_W{1'b0}};
			rx_state   <= RX_IDLE;
			rx_sub     <= 4'd0;
			rx_bit_idx <= 3'd0;
			rx_shift   <= 8'd0;
			oe_flag    <= 1'b0;
		end else begin
			if (lsr_read)
				oe_flag <= 1'b0;

			if (rx_clr) begin
				rx_wptr <= {PTR_W{1'b0}};
				rx_rptr <= {PTR_W{1'b0}};
				oe_flag <= 1'b0;
			end else begin
				if (rx_pop)
					rx_rptr <= rx_rptr + {{(PTR_W-1){1'b0}}, 1'b1};
				if ((HAS_RX_INJ != 0) && rx_inj_valid_i) begin
					if (!rx_full) begin
						rx_mem[rx_wptr[FIFO_DEPTH_LOG2-1:0]] <= rx_inj_data_i;
						rx_wptr <= rx_wptr + {{(PTR_W-1){1'b0}}, 1'b1};
					end else begin
						oe_flag <= 1'b1;
					end
				end
			end

			if (tick_16x) begin
				case (rx_state)
					RX_IDLE: begin
						if (!rx_in) begin
							rx_state <= RX_START;
							rx_sub   <= 4'd7; /* Sample mid-start bit */
						end
					end
					RX_START: begin
						if (rx_sub == 4'd0) begin
							if (!rx_in) begin
								rx_state   <= RX_DATA;
								rx_sub     <= 4'd15;
								rx_bit_idx <= 3'd0;
							end else begin
								rx_state <= RX_IDLE; /* False start glitch */
							end
						end else begin
							rx_sub <= rx_sub - 4'd1;
						end
					end
					RX_DATA: begin
						if (rx_sub == 4'd0) begin
							rx_shift <= {rx_in, rx_shift[7:1]};
							rx_sub   <= 4'd15;
							if (rx_bit_idx == 3'd7)
								rx_state <= RX_STOP;
							else
								rx_bit_idx <= rx_bit_idx + 3'd1;
						end else begin
							rx_sub <= rx_sub - 4'd1;
						end
					end
					RX_STOP: begin
						if (rx_sub == 4'd0) begin
							rx_state <= RX_IDLE;
							if (rx_in && !rx_clr) begin
								if (!rx_full) begin
									rx_mem[rx_wptr[FIFO_DEPTH_LOG2-1:0]] <= rx_shift;
									rx_wptr <= rx_wptr + {{(PTR_W-1){1'b0}}, 1'b1};
								end else begin
									oe_flag <= 1'b1;
								end
							end
						end else begin
							rx_sub <= rx_sub - 4'd1;
						end
					end
				endcase
			end
		end
	end

	/* Interrupt logic (NS16550A-compliant THRE: cleared by THR write or IIR read) */
	reg  tx_empty_d;
	reg  thre_ip;
	wire irq_rx   = ier[0] && !rx_empty;
	wire irq_thre = ier[1] && thre_ip;
	assign irq_o  = irq_rx || irq_thre;

	wire iir_read_thre = rd_do && (s_axi_araddr[4:2] == 3'd2) && !irq_rx && irq_thre;
	wire ier_wr_thre   = wr_do && wr_strb[0] && (wr_addr[4:2] == 3'd1) && !dlab;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			tx_empty_d <= 1'b1;
			thre_ip    <= 1'b0;
		end else begin
			tx_empty_d <= tx_empty;
			if (tx_push) begin
				thre_ip <= 1'b0;
			end else if (tx_empty && !tx_empty_d) begin
				thre_ip <= 1'b1;
			end else if (ier_wr_thre) begin
				if (wr_data[1] && tx_empty)
					thre_ip <= 1'b1;
				else if (!wr_data[1])
					thre_ip <= 1'b0;
			end else if (iir_read_thre) begin
				thre_ip <= 1'b0;
			end
		end
	end

	wire [7:0] iir_val = irq_rx   ? 8'hC4 :
	                     irq_thre ? 8'hC2 :
	                                8'hC1;

	wire [7:0] lsr_val = {1'b0, (tx_empty && !tx_busy), tx_empty, 3'b000, oe_flag, !rx_empty};
	wire [7:0] rx_head = rx_empty ? 8'h00 : rx_mem[rx_rptr[FIFO_DEPTH_LOG2-1:0]];

	/* AXI4-Lite bus interface state (reset on bus_rst_eff_n so mid-MMIO halt never strands RVALID/BVALID) */
	always @(posedge clk or negedge bus_rst_eff_n) begin
		if (!bus_rst_eff_n) begin
			aw_held      <= 1'b0;
			aw_addr_q    <= 12'd0;
			w_held       <= 1'b0;
			w_data_q     <= 32'd0;
			w_strb_q     <= 4'd0;
			s_axi_bvalid <= 1'b0;
			s_axi_rvalid <= 1'b0;
			s_axi_rdata  <= 32'd0;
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
			end else if (s_axi_bvalid && s_axi_bready) begin
				s_axi_bvalid <= 1'b0;
			end

			if (rd_do) begin
				s_axi_rvalid <= 1'b1;
				case (s_axi_araddr[4:2])
					3'd0: s_axi_rdata <= {24'd0, dlab ? div_q[7:0]  : rx_head};
					3'd1: s_axi_rdata <= {24'd0, dlab ? div_q[15:8] : ier};
					3'd2: s_axi_rdata <= {24'd0, iir_val};
					3'd3: s_axi_rdata <= {24'd0, lcr};
					3'd4: s_axi_rdata <= {24'd0, mcr};
					3'd5: s_axi_rdata <= {24'd0, lsr_val};
					3'd6: s_axi_rdata <= 32'h0000_00B0; /* MSR: DCD/DSR/CTS */
					3'd7: s_axi_rdata <= {24'd0, scr};
				endcase
			end else if (s_axi_rvalid && s_axi_rready) begin
				s_axi_rvalid <= 1'b0;
			end
		end
	end

	/* UART configuration registers (preserved across bus_rst_n; reset only on rst_n) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ier   <= 8'h00;
			lcr   <= 8'h03; /* 8N1 */
			mcr   <= 8'h00;
			scr   <= 8'h00;
			div_q <= DEFAULT_DIV;
		end else if (wr_do && wr_strb[0]) begin
			case (wr_addr[4:2])
				3'd0: if (dlab) div_q[7:0]  <= wr_data[7:0];
				3'd1: if (dlab) div_q[15:8] <= wr_data[7:0];
				      else      ier         <= {4'd0, wr_data[3:0]};
				3'd2: ; /* FCR handled above */
				3'd3: lcr <= wr_data[7:0];
				3'd4: mcr <= wr_data[7:0];
				3'd7: scr <= wr_data[7:0];
				default: ;
			endcase
		end
	end

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, s_axi_awprot, s_axi_arprot, wr_addr[11:5], wr_addr[1:0],
	                   s_axi_araddr[11:5], s_axi_araddr[1:0], wr_data[31:8], wr_strb[3:1],
	                   rx_inj_valid_i, rx_inj_data_i};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
