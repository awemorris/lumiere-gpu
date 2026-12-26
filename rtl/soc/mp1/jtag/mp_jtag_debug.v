/*
 * Moonphaser SoC v1 — JTAG Debug / DDR4 Loader / UART Capture & Inject Bridge
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_jtag_debug:
 *   BSCANE2 USER3 (JTAG_CHAIN=3, 6-bit UltraScale+ IR = 0x22) debug bridge.
 *
 *   Features:
 *     1. Command Mode (40-bit DR, LSB-first: [7:0] op, [39:8] arg):
 *          CAPTURE-DR loads {status_data[31:0], status_flags[7:0]}:
 *            flags[0] = busy (AXI/FIFO op in flight)
 *            flags[1] = ddr_cal_done
 *            flags[2] = cpu_hold_rst
 *            flags[3] = uart_nonempty
 *            flags[4] = stream_err (sticky STREAM_WR overrun / STREAM_RD underrun)
 *            flags[5] = axi_err (sticky non-OKAY BRESP/RRESP)
 *            flags[6] = uart_ovf (sticky UART TX capture FIFO overflow)
 *            flags[7] = 1'b1 (link signature bit; MAGIC_ID="MPJ1" in status_data)
 *          Opcodes (acted on UPDATE-DR):
 *            0x00 NOP / STATUS  : select magic 32'h4D50_4A31 ("MPJ1") for CAPTURE-DR
 *            0x01 SET_ADDR      : cur_addr <= arg (32-bit byte offset; DDR4 uses [29:0])
 *            0x02 SET_CTRL      : arg[0]=cpu_hold_rst (default 1),
 *                                 arg[1]=clear uart FIFO,
 *                                 arg[2]=clear sticky stream_err/axi_err/uart_ovf,
 *                                 arg[3]=boot_ddr trampoline enable (default 1)
 *            0x03 WRITE32       : 32-bit AXI4 write of arg to cur_addr; cur_addr += 4
 *            0x04 READ32        : 32-bit AXI4 read from cur_addr -> rdata32; cur_addr += 4
 *            0x05 GET_DATA      : select rdata32 for CAPTURE-DR
 *            0x06 UART_POP4     : pop up to 4 bytes from UART0 TX capture FIFO ->
 *                                 rdata32 = {b3, b2, b1, b0} (LSB = earliest byte)
 *            0x07 UART_RX_PUSH  : inject arg[7:0] into UART0 RX FIFO
 *            0x08 UART_STAT     : latch {20'd0, uart_count[11:0]} into rdata32
 *            0x09 ERR_STAT      : read error/status word selected by arg[2:0] into rdata32;
 *                                 word 2 with arg[31:16]=0x434C, arg[15:3]=0, !soc_rst_n_i
 *                                 clears MEMERR_* on the same edge (returns pre-clear STAT)
 *            0x10 STREAM_WR_ARM : arm continuous 256-bit streaming write from cur_addr
 *                                 (32-byte aligned); next SHIFT-DR streams TDI bits and
 *                                 issues one 256-bit AXI4 write every 256 TCK cycles
 *                                 (sets sticky stream_err on overrun); disarms on UPDATE-DR.
 *            0x11 STREAM_RD_ARM : arm continuous 256-bit streaming read from cur_addr
 *                                 (32-byte aligned); prefetches first 256-bit word, then
 *                                 next SHIFT-DR shifts continuous TDO bits with prefetch
 *                                 every 256 TCK cycles (sets sticky stream_err on underrun);
 *                                 disarms on UPDATE-DR.
 *     2. 256-bit full-width AXI4 master (awsize/arsize=3'b101, len=0) compatible with
 *        DDR4 MIG (C0.DDR4_AxiNarrowBurst = false).
 *     3. 2048-byte UART0 TX capture FIFO + 1-cycle UART0 RX byte injector.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_jtag_debug #(
	parameter UART_FIFO_LOG2 = 11
) (
	input  wire         clk,
	input  wire         rst_n,

	/* BSCANE2 TAP interface (tck domain) */
	input  wire         tck,
	input  wire         tdi,
	output wire         tdo,
	input  wire         sel,
	input  wire         capture,
	input  wire         shift,
	input  wire         update,

	/* SoC status & CPU-only reset-hold + boot_ddr trampoline (periph_clk domain) */
	input  wire         ddr_cal_done_i,
	input  wire         soc_rst_n_i,
	output reg          cpu_hold_rst_o,
	output reg          boot_ddr_o,

	/* Direct error register taps & clear pulse (periph_clk domain) */
	input  wire [31:0]  err_caps_i,
	input  wire [31:0]  err_mmio_fault_i,
	input  wire [31:0]  err_memerr_stat_i,
	input  wire [31:0]  err_memerr_addr_lo_i,
	input  wire [31:0]  err_memerr_addr_hi_i,
	output wire         err_memerr_clr_o,

	/* UART0 TX snoop input & RX inject output (periph_clk domain) */
	input  wire         uart_snoop_valid_i,
	input  wire [7:0]   uart_snoop_byte_i,
	output reg          uart_rx_inj_valid_o,
	output reg  [7:0]   uart_rx_inj_byte_o,

	/* 256-bit AXI4 Master -> DDR4 MIG mux (periph_clk domain) */
	output wire [3:0]   m_ddr_awid,
	output reg  [29:0]  m_ddr_awaddr,
	output wire [7:0]   m_ddr_awlen,
	output wire [2:0]   m_ddr_awsize,
	output wire [1:0]   m_ddr_awburst,
	output wire [3:0]   m_ddr_awcache,
	output wire [2:0]   m_ddr_awprot,
	output reg          m_ddr_awvalid,
	input  wire         m_ddr_awready,
	output reg  [255:0] m_ddr_wdata,
	output reg  [31:0]  m_ddr_wstrb,
	output wire         m_ddr_wlast,
	output reg          m_ddr_wvalid,
	input  wire         m_ddr_wready,
	input  wire [3:0]   m_ddr_bid,
	input  wire [1:0]   m_ddr_bresp,
	input  wire         m_ddr_bvalid,
	output reg          m_ddr_bready,

	output wire [3:0]   m_ddr_arid,
	output reg  [29:0]  m_ddr_araddr,
	output wire [7:0]   m_ddr_arlen,
	output wire [2:0]   m_ddr_arsize,
	output wire [1:0]   m_ddr_arburst,
	output wire [3:0]   m_ddr_arcache,
	output wire [2:0]   m_ddr_arprot,
	output reg          m_ddr_arvalid,
	input  wire         m_ddr_arready,
	input  wire [3:0]   m_ddr_rid,
	input  wire [255:0] m_ddr_rdata,
	input  wire [1:0]   m_ddr_rresp,
	input  wire         m_ddr_rlast,
	input  wire         m_ddr_rvalid,
	output reg          m_ddr_rready
);
	localparam [31:0] MAGIC_ID = 32'h4D50_4A31; /* "MPJ1" */

	localparam [7:0] CMD_NOP           = 8'h00;
	localparam [7:0] CMD_SET_ADDR      = 8'h01;
	localparam [7:0] CMD_SET_CTRL      = 8'h02;
	localparam [7:0] CMD_WRITE32       = 8'h03;
	localparam [7:0] CMD_READ32        = 8'h04;
	localparam [7:0] CMD_GET_DATA      = 8'h05;
	localparam [7:0] CMD_UART_POP4     = 8'h06;
	localparam [7:0] CMD_UART_RX_PUSH  = 8'h07;
	localparam [7:0] CMD_UART_STAT     = 8'h08;
	localparam [7:0] CMD_ERR_STAT      = 8'h09;
	localparam [7:0] CMD_STREAM_WR_ARM = 8'h10;
	localparam [7:0] CMD_STREAM_RD_ARM = 8'h11;

	localparam [1:0] MODE_CMD          = 2'd0;
	localparam [1:0] MODE_STREAM_WR    = 2'd1;
	localparam [1:0] MODE_STREAM_RD    = 2'd2;

	localparam [3:0] OP_WRITE32        = 4'd0;
	localparam [3:0] OP_READ32         = 4'd1;
	localparam [3:0] OP_WRITE256       = 4'd2;
	localparam [3:0] OP_READ256        = 4'd3;
	localparam [3:0] OP_UART_POP4      = 4'd4;
	localparam [3:0] OP_CTRL           = 4'd5;
	localparam [3:0] OP_UART_RX_PUSH   = 4'd6;
	localparam [3:0] OP_UART_STAT      = 4'd7;
	localparam [3:0] OP_ERR_STAT       = 4'd8;

	/* Constant AXI4 master attributes (full-width 256-bit single-beat) */
	assign m_ddr_awid    = 4'd0;
	assign m_ddr_awlen   = 8'd0;
	assign m_ddr_awsize  = 3'b101; /* 32 bytes */
	assign m_ddr_awburst = 2'b01;  /* INCR */
	assign m_ddr_awcache = 4'b0000;
	assign m_ddr_awprot  = 3'b000;
	assign m_ddr_wlast   = 1'b1;

	assign m_ddr_arid    = 4'd0;
	assign m_ddr_arlen   = 8'd0;
	assign m_ddr_arsize  = 3'b101; /* 32 bytes */
	assign m_ddr_arburst = 2'b01;  /* INCR */
	assign m_ddr_arcache = 4'b0000;
	assign m_ddr_arprot  = 3'b000;

	/* ====================================================================
	 * TCK Domain (no async reset; FPGA config initializes registers to 0)
	 * ==================================================================== */
	reg [1:0]   mode_t       = MODE_CMD;
	reg [39:0]  cmd_sr       = 40'd0;
	reg [255:0] stream_sr    = 256'd0;
	reg [7:0]   bit_cnt      = 8'd0;
	reg [31:0]  cur_addr_t   = 32'd0;
	reg         sel_rdata_t  = 1'b0;
	reg         stream_err_t = 1'b0;

	reg         req_t        = 1'b0;
	reg [3:0]   req_op_t     = 4'd0;
	reg [31:0]  req_addr_t   = 32'd0;
	reg [255:0] req_wdata_t  = 256'd0;

	/* Cross-domain response/status signals */
	reg         ack_p;
	reg [31:0]  rdata32_p;
	reg [255:0] rdata256_p;
	reg         axi_err_p;
	reg         uart_ovf_p;
	wire        uart_nonempty_p;

	wire        req_p;
	wire        ack_t;
	wire        ddr_cal_t;
	wire        cpu_hold_t;
	wire        uart_ne_t;
	wire        uart_ovf_t;
	wire        axi_err_t;

	am_sync sync_req      (.clk(clk), .rst_n(1'b1), .d(req_t),           .q(req_p));
	am_sync sync_ack      (.clk(tck), .rst_n(1'b1), .d(ack_p),           .q(ack_t));
	am_sync sync_cal      (.clk(tck), .rst_n(1'b1), .d(ddr_cal_done_i),  .q(ddr_cal_t));
	am_sync sync_hold     (.clk(tck), .rst_n(1'b1), .d(cpu_hold_rst_o),  .q(cpu_hold_t));
	am_sync sync_uart_ne  (.clk(tck), .rst_n(1'b1), .d(uart_nonempty_p), .q(uart_ne_t));
	am_sync sync_uart_ovf (.clk(tck), .rst_n(1'b1), .d(uart_ovf_p),      .q(uart_ovf_t));
	am_sync sync_axi_err  (.clk(tck), .rst_n(1'b1), .d(axi_err_p),       .q(axi_err_t));

	wire busy_t = (req_t != ack_t);
	wire [7:0]  status_flags_t = {1'b1, uart_ovf_t, axi_err_t, stream_err_t, uart_ne_t, cpu_hold_t, ddr_cal_t, busy_t};
	wire [31:0] status_data_t  = sel_rdata_t ? rdata32_p : MAGIC_ID;

	assign tdo = (mode_t == MODE_CMD) ? cmd_sr[0] : stream_sr[0];

	wire [7:0]  cmd_op_in  = cmd_sr[7:0];
	wire [31:0] cmd_arg_in = cmd_sr[39:8];

	always @(posedge tck) begin
		if (sel && capture) begin
			if (mode_t == MODE_CMD) begin
				cmd_sr <= {status_data_t, status_flags_t};
			end else if (mode_t == MODE_STREAM_RD) begin
				stream_sr <= rdata256_p;
				bit_cnt   <= 8'd0;
				/* Prefetch next 256-bit word; flag underrun if word 0 wasn't ready */
				if (busy_t) begin
					stream_err_t <= 1'b1;
				end else begin
					req_op_t   <= OP_READ256;
					req_addr_t <= cur_addr_t;
					cur_addr_t <= cur_addr_t + 32'd32;
					req_t      <= !req_t;
				end
			end else begin
				bit_cnt   <= 8'd0;
				stream_sr <= 256'd0;
			end
		end else if (sel && shift) begin
			if (mode_t == MODE_CMD) begin
				cmd_sr <= {tdi, cmd_sr[39:1]};
			end else if (mode_t == MODE_STREAM_WR) begin
				if (bit_cnt == 8'd255) begin
					bit_cnt   <= 8'd0;
					stream_sr <= 256'd0;
					if (busy_t) begin
						stream_err_t <= 1'b1;
					end else begin
						req_op_t    <= OP_WRITE256;
						req_addr_t  <= cur_addr_t;
						req_wdata_t <= {tdi, stream_sr[255:1]};
						cur_addr_t  <= cur_addr_t + 32'd32;
						req_t       <= !req_t;
					end
				end else begin
					stream_sr <= {tdi, stream_sr[255:1]};
					bit_cnt   <= bit_cnt + 8'd1;
				end
			end else begin
				/* MODE_STREAM_RD */
				if (bit_cnt == 8'd255) begin
					bit_cnt   <= 8'd0;
					stream_sr <= rdata256_p;
					if (busy_t) begin
						stream_err_t <= 1'b1;
					end else begin
						req_op_t   <= OP_READ256;
						req_addr_t <= cur_addr_t;
						cur_addr_t <= cur_addr_t + 32'd32;
						req_t      <= !req_t;
					end
				end else begin
					stream_sr <= {1'b0, stream_sr[255:1]};
					bit_cnt   <= bit_cnt + 8'd1;
				end
			end
		end

		if (sel && update) begin
			if (mode_t != MODE_CMD) begin
				/* End of streaming shift: disarm back to command mode */
				mode_t <= MODE_CMD;
			end else begin
				case (cmd_op_in)
				CMD_NOP: begin
					sel_rdata_t <= 1'b0;
				end
				CMD_SET_ADDR: begin
					cur_addr_t <= cmd_arg_in;
				end
				CMD_SET_CTRL: begin
					if (cmd_arg_in[2])
						stream_err_t <= 1'b0;
					if (!busy_t) begin
						req_op_t          <= OP_CTRL;
						req_wdata_t[31:0] <= cmd_arg_in;
						req_t             <= !req_t;
					end
				end
				CMD_WRITE32: begin
					if (!busy_t) begin
						req_op_t          <= OP_WRITE32;
						req_addr_t        <= cur_addr_t;
						req_wdata_t[31:0] <= cmd_arg_in;
						cur_addr_t        <= cur_addr_t + 32'd4;
						req_t             <= !req_t;
					end
				end
				CMD_READ32: begin
					if (!busy_t) begin
						req_op_t    <= OP_READ32;
						req_addr_t  <= cur_addr_t;
						cur_addr_t  <= cur_addr_t + 32'd4;
						sel_rdata_t <= 1'b1;
						req_t       <= !req_t;
					end
				end
				CMD_GET_DATA: begin
					sel_rdata_t <= 1'b1;
				end
				CMD_UART_POP4: begin
					if (!busy_t) begin
						req_op_t    <= OP_UART_POP4;
						sel_rdata_t <= 1'b1;
						req_t       <= !req_t;
					end
				end
				CMD_UART_RX_PUSH: begin
					if (!busy_t) begin
						req_op_t          <= OP_UART_RX_PUSH;
						req_wdata_t[31:0] <= cmd_arg_in;
						req_t             <= !req_t;
					end
				end
				CMD_UART_STAT: begin
					if (!busy_t) begin
						req_op_t    <= OP_UART_STAT;
						sel_rdata_t <= 1'b1;
						req_t       <= !req_t;
					end
				end
				CMD_ERR_STAT: begin
					if (!busy_t) begin
						req_op_t          <= OP_ERR_STAT;
						req_wdata_t[31:0] <= cmd_arg_in;
						sel_rdata_t       <= 1'b1;
						req_t             <= !req_t;
					end
				end
				CMD_STREAM_WR_ARM: begin
					mode_t      <= MODE_STREAM_WR;
					bit_cnt     <= 8'd0;
					sel_rdata_t <= 1'b0;
				end
				CMD_STREAM_RD_ARM: begin
					if (!busy_t) begin
						mode_t      <= MODE_STREAM_RD;
						bit_cnt     <= 8'd0;
						sel_rdata_t <= 1'b0;
						req_op_t    <= OP_READ256;
						req_addr_t  <= cur_addr_t;
						cur_addr_t  <= cur_addr_t + 32'd32;
						req_t       <= !req_t;
					end
				end
				default: begin
					/* Ignore unknown opcodes */
				end
				endcase
			end
		end
	end

	/* ====================================================================
	 * periph_clk Domain: UART0 TX Capture FIFO (2048 bytes)
	 * ==================================================================== */
	localparam UART_DEPTH = (1 << UART_FIFO_LOG2);
	localparam UART_PTR_W = UART_FIFO_LOG2 + 1;

	reg [7:0]            uart_mem [0:UART_DEPTH-1];
	reg [UART_PTR_W-1:0] uart_wptr;
	reg [UART_PTR_W-1:0] uart_wptr_d1;
	reg [UART_PTR_W-1:0] uart_rptr;
	reg                  uart_clr_en;

	/*
	 * Write-side full uses uart_wptr; read-side empty/count use the 1-cycle
	 * delayed write pointer so a newly written byte is present in the
	 * registered BRAM read output before it becomes visible to readers.
	 */
	wire [UART_PTR_W-1:0] uart_wr_count = uart_wptr - uart_rptr;
	wire [UART_PTR_W-1:0] uart_count    = uart_wptr_d1 - uart_rptr;
	wire                  uart_empty    = (uart_wptr_d1 == uart_rptr);
	wire                  uart_full     = (uart_wr_count == UART_DEPTH[UART_PTR_W-1:0]);
	assign uart_nonempty_p = !uart_empty;

	/* Registered read for BRAM inference (reads uart_rptr_next on pop) */
	wire [UART_PTR_W-1:0] uart_rptr_inc = uart_rptr + {{(UART_PTR_W-1){1'b0}}, 1'b1};
	reg                   uart_pop_step;
	wire [UART_FIFO_LOG2-1:0] uart_rd_addr = uart_pop_step ? uart_rptr_inc[UART_FIFO_LOG2-1:0]
	                                                       : uart_rptr[UART_FIFO_LOG2-1:0];
	reg [7:0] uart_rd_byte;

	always @(posedge clk) begin
		if (uart_snoop_valid_i && !uart_full && !uart_clr_en)
			uart_mem[uart_wptr[UART_FIFO_LOG2-1:0]] <= uart_snoop_byte_i;
		uart_rd_byte <= uart_mem[uart_rd_addr];
	end

	/* ====================================================================
	 * periph_clk Domain: AXI4 256-bit Master & Command FSM
	 * ==================================================================== */
	localparam [2:0] P_IDLE      = 3'd0;
	localparam [2:0] P_WR_ISSUE  = 3'd1;
	localparam [2:0] P_WR_RESP   = 3'd2;
	localparam [2:0] P_RD_ADDR   = 3'd3;
	localparam [2:0] P_RD_DATA   = 3'd4;
	localparam [2:0] P_UART_POP4 = 3'd5;
	localparam [2:0] P_DONE      = 3'd6;

	reg [2:0]  p_state;
	reg        req_seen;
	reg        rst_sync_q;
	reg [3:0]  cur_op_p;
	reg [2:0]  cur_lane_p;
	reg [1:0]  pop_idx_p;

	/* Combinational same-edge MEMERR clear pulse (active only while SoC is in reset) */
	assign err_memerr_clr_o = (p_state == P_IDLE) &&
	                          !rst_sync_q &&
	                          (req_p != req_seen) &&
	                          (req_op_t == OP_ERR_STAT) &&
	                          (req_wdata_t[2:0] == 3'd2) &&
	                          (req_wdata_t[31:16] == 16'h434C) &&
	                          (req_wdata_t[15:3] == 13'd0) &&
	                          !soc_rst_n_i;

	/* Helper for 32-bit lane shift */
	wire [255:0] wdata32_shifted = {224'd0, req_wdata_t[31:0]} << {req_addr_t[4:2], 5'd0};
	wire [31:0]  wstrb32_shifted = 32'h0000_000F << {req_addr_t[4:2], 2'd0};
	wire [31:0]  rdata32_lane    = m_ddr_rdata[{cur_lane_p, 5'd0} +: 32];
	wire [11:0]  uart_cnt_12     = {{(12-UART_PTR_W){1'b0}}, uart_count};

	/* Combinational pop-step signal for zero-bubble 4-byte UART read */
	always @(*) begin
		uart_pop_step = (p_state == P_UART_POP4) && !uart_empty;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			p_state             <= P_IDLE;
			req_seen            <= 1'b0;
			rst_sync_q          <= 1'b1;
			ack_p               <= 1'b0;
			cur_op_p            <= 4'd0;
			cur_lane_p          <= 3'd0;
			pop_idx_p           <= 2'd0;
			cpu_hold_rst_o      <= 1'b1;
			boot_ddr_o          <= 1'b1;
			axi_err_p           <= 1'b0;
			uart_ovf_p          <= 1'b0;
			rdata32_p           <= 32'd0;
			rdata256_p          <= 256'd0;
			uart_wptr           <= {UART_PTR_W{1'b0}};
			uart_wptr_d1        <= {UART_PTR_W{1'b0}};
			uart_rptr           <= {UART_PTR_W{1'b0}};
			uart_clr_en         <= 1'b0;
			uart_rx_inj_valid_o <= 1'b0;
			uart_rx_inj_byte_o  <= 8'd0;
			m_ddr_awaddr        <= 30'd0;
			m_ddr_awvalid       <= 1'b0;
			m_ddr_wdata         <= 256'd0;
			m_ddr_wstrb         <= 32'd0;
			m_ddr_wvalid        <= 1'b0;
			m_ddr_bready        <= 1'b0;
			m_ddr_araddr        <= 30'd0;
			m_ddr_arvalid       <= 1'b0;
			m_ddr_rready        <= 1'b0;
		end else begin
			uart_clr_en         <= 1'b0;
			uart_rx_inj_valid_o <= 1'b0;

			/* UART FIFO pointer updates */
			if (uart_clr_en) begin
				uart_wptr    <= {UART_PTR_W{1'b0}};
				uart_wptr_d1 <= {UART_PTR_W{1'b0}};
				uart_rptr    <= {UART_PTR_W{1'b0}};
			end else begin
				uart_wptr_d1 <= uart_wptr;
				if (uart_snoop_valid_i) begin
					if (!uart_full)
						uart_wptr <= uart_wptr + {{(UART_PTR_W-1){1'b0}}, 1'b1};
					else
						uart_ovf_p <= 1'b1;
				end
				if (uart_pop_step)
					uart_rptr <= uart_rptr_inc;
			end

			case (p_state)
			P_IDLE: begin
				if (rst_sync_q) begin
					rst_sync_q <= 1'b0;
					req_seen   <= req_p;
					ack_p      <= req_p;
				end else if (req_p != req_seen) begin
					req_seen   <= req_p;
					cur_op_p   <= req_op_t;
					cur_lane_p <= req_addr_t[4:2];
					case (req_op_t)
					OP_WRITE32: begin
						m_ddr_awaddr  <= {req_addr_t[29:5], 5'd0};
						m_ddr_awvalid <= 1'b1;
						m_ddr_wdata   <= wdata32_shifted;
						m_ddr_wstrb   <= wstrb32_shifted;
						m_ddr_wvalid  <= 1'b1;
						m_ddr_bready  <= 1'b1;
						p_state       <= P_WR_ISSUE;
					end
					OP_WRITE256: begin
						m_ddr_awaddr  <= {req_addr_t[29:5], 5'd0};
						m_ddr_awvalid <= 1'b1;
						m_ddr_wdata   <= req_wdata_t;
						m_ddr_wstrb   <= 32'hFFFF_FFFF;
						m_ddr_wvalid  <= 1'b1;
						m_ddr_bready  <= 1'b1;
						p_state       <= P_WR_ISSUE;
					end
					OP_READ32, OP_READ256: begin
						m_ddr_araddr  <= {req_addr_t[29:5], 5'd0};
						m_ddr_arvalid <= 1'b1;
						m_ddr_rready  <= 1'b1;
						p_state       <= P_RD_ADDR;
					end
					OP_UART_POP4: begin
						rdata32_p <= 32'd0;
						pop_idx_p <= 2'd0;
						p_state   <= P_UART_POP4;
					end
					OP_UART_RX_PUSH: begin
						uart_rx_inj_valid_o <= 1'b1;
						uart_rx_inj_byte_o  <= req_wdata_t[7:0];
						p_state             <= P_DONE;
					end
					OP_UART_STAT: begin
						rdata32_p <= {20'd0, uart_cnt_12};
						p_state   <= P_DONE;
					end
					OP_ERR_STAT: begin
						case (req_wdata_t[2:0])
							3'd0: rdata32_p <= err_caps_i;
							3'd1: rdata32_p <= err_mmio_fault_i;
							3'd2: rdata32_p <= err_memerr_stat_i;
							3'd3: rdata32_p <= err_memerr_addr_lo_i;
							3'd4: rdata32_p <= err_memerr_addr_hi_i;
							3'd5: rdata32_p <= {30'd0, cpu_hold_rst_o, !soc_rst_n_i};
							default: rdata32_p <= 32'd0;
						endcase
						p_state <= P_DONE;
					end
					OP_CTRL: begin
						cpu_hold_rst_o <= req_wdata_t[0];
						boot_ddr_o     <= req_wdata_t[3];
						if (req_wdata_t[1])
							uart_clr_en <= 1'b1;
						if (req_wdata_t[2]) begin
							axi_err_p  <= 1'b0;
							uart_ovf_p <= 1'b0;
						end
						p_state <= P_DONE;
					end
					default: begin
						p_state <= P_DONE;
					end
					endcase
				end
			end

			P_WR_ISSUE: begin
				if (m_ddr_awvalid && m_ddr_awready)
					m_ddr_awvalid <= 1'b0;
				if (m_ddr_wvalid && m_ddr_wready)
					m_ddr_wvalid <= 1'b0;
				if ((!m_ddr_awvalid || m_ddr_awready) && (!m_ddr_wvalid || m_ddr_wready))
					p_state <= P_WR_RESP;
			end

			P_WR_RESP: begin
				if (m_ddr_bvalid && m_ddr_bready) begin
					m_ddr_bready <= 1'b0;
					if (m_ddr_bresp != 2'b00)
						axi_err_p <= 1'b1;
					p_state <= P_DONE;
				end
			end

			P_RD_ADDR: begin
				if (m_ddr_arvalid && m_ddr_arready) begin
					m_ddr_arvalid <= 1'b0;
					p_state       <= P_RD_DATA;
				end
			end

			P_RD_DATA: begin
				if (m_ddr_rvalid && m_ddr_rready) begin
					if (m_ddr_rresp != 2'b00)
						axi_err_p <= 1'b1;
					if (cur_op_p == OP_READ32)
						rdata32_p <= rdata32_lane;
					else
						rdata256_p <= m_ddr_rdata;
					if (m_ddr_rlast) begin
						m_ddr_rready <= 1'b0;
						p_state      <= P_DONE;
					end
				end
			end

			P_UART_POP4: begin
				if (!uart_empty)
					rdata32_p[{pop_idx_p, 3'd0} +: 8] <= uart_rd_byte;
				if (pop_idx_p == 2'd3 || uart_empty)
					p_state <= P_DONE;
				else
					pop_idx_p <= pop_idx_p + 2'd1;
			end

			default: begin
				/* P_DONE: toggle ack_p after response registers are stable */
				ack_p   <= req_seen;
				p_state <= P_IDLE;
			end
			endcase
		end
	end

	wire _unused_ok = &{1'b0, req_addr_t[31:30], req_addr_t[1:0], m_ddr_bid, m_ddr_rid};
endmodule

`default_nettype wire
