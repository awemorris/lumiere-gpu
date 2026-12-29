/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_axi_regs: an AXI slave (AXI3 or AXI4, 64-bit data) that turns host
 * accesses into a simple 32-bit register bus.
 *
 * The register bus:
 *   reg_wr     one cycle per written 32-bit beat; reg_waddr is the byte
 *              offset, reg_wdata and reg_wstrb the beat.
 *   reg_rd     one cycle per read 32-bit beat with reg_raddr; the target drives
 *              reg_rdata two cycles later (registered, never waits).
 *
 * Write behaviour (64-bit AXI):
 *   - Lower 32-bit only (wstrb[3:0] != 0, wstrb[7:4] == 0): 1 cycle write
 *     to address {aw_addr[ADDR_BITS-1:3], 3'b000}.
 *   - Upper 32-bit only (wstrb[3:0] == 0, wstrb[7:4] != 0): 1 cycle write
 *     to address {aw_addr[ADDR_BITS-1:3], 3'b100}.
 *   - Both halves (wstrb[3:0] != 0, wstrb[7:4] != 0): 2 cycle write.
 *     Cycle 0 writes lower 32-bit.
 *     Cycle 1 writes upper 32-bit.
 *   - No strobe (wstrb == 8'h00): 1 cycle completion without reg_wr.
 *
 * Read behaviour:
 *   - Read with araddr[2] == 1: 1 cycle fetch from {araddr[ADDR_BITS-1:3], 3'b100},
 *     duplicated on both lanes {reg_rdata, reg_rdata}.
 *   - Read with araddr[2] == 0: 2 cycle fetch:
 *     Cycle 0 fetches {araddr[ADDR_BITS-1:3], 3'b000} (lower word).
 *     Cycle 1 fetches {araddr[ADDR_BITS-1:3], 3'b100} (upper word).
 *     Result presented as {upper_word, lower_word}.
 *
 * A burst does not stall the bus: every beat reads or writes the burst's
 * first address. Every access is answered OKAY. One write and one read
 * are in progress at a time.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_axi_regs #(
	parameter ADDR_BITS = 17,
	parameter ID_W = 12,
	parameter LEN_W = 4,
	parameter DIRECT_RDATA_LO = 0
) (
	input wire clk,
	input wire rst_n,

	input wire [ADDR_BITS-1:0] s_awaddr,
	input wire [ID_W-1:0] s_awid,
	input wire s_awvalid,
	output wire s_awready,
	input wire [63:0] s_wdata,
	input wire [7:0] s_wstrb,
	input wire s_wlast,
	input wire s_wvalid,
	output wire s_wready,
	output wire [ID_W-1:0] s_bid,
	output wire [1:0] s_bresp,
	output wire s_bvalid,
	input wire s_bready,
	input wire [ADDR_BITS-1:0] s_araddr,
	input wire [ID_W-1:0] s_arid,
	input wire [LEN_W-1:0] s_arlen,
	input wire s_arvalid,
	output wire s_arready,
	output wire [63:0] s_rdata,
	output wire [ID_W-1:0] s_rid,
	output wire [1:0] s_rresp,
	output wire s_rlast,
	output wire s_rvalid,
	input wire s_rready,

	output wire reg_wr,
	output wire [ADDR_BITS-1:0] reg_waddr,
	output wire [31:0] reg_wdata,
	output wire [3:0] reg_wstrb,
	output wire reg_rd,
	output wire [ADDR_BITS-1:0] reg_raddr,
	input wire [31:0] reg_rdata
);
	/* Write channel: fully registered input buffer and output registers (Rule 3 compliant). */
	localparam W_IDLE = 1'b0;
	localparam W_UPPER = 1'b1;

	reg w_state;
	reg aw_full;
	reg [ADDR_BITS-1:0] aw_addr;
	reg [ID_W-1:0] aw_id;
	reg b_valid;
	reg [ID_W-1:0] b_id;

	reg w_buf_valid;
	reg [63:0] w_data_q;
	reg [7:0] w_strb_q;
	reg w_last_q;
	reg s_awready_q;
	reg s_wready_q;

	reg r_reg_wr;
	reg [ADDR_BITS-1:0] r_reg_waddr;
	reg [31:0] r_reg_wdata;
	reg [3:0] r_reg_wstrb;

	wire w_both = (w_strb_q[3:0] != 4'b0000) && (w_strb_q[7:4] != 4'b0000);
	wire w_hi_only = (w_strb_q[3:0] == 4'b0000) && (w_strb_q[7:4] != 4'b0000);
	wire w_has_strb = (w_strb_q != 8'h00);

	assign s_awready = s_awready_q;
	assign s_wready = s_wready_q;
	assign s_bvalid = b_valid;
	assign s_bid = b_id;
	assign s_bresp = 2'b00;

	assign reg_wr = r_reg_wr;
	assign reg_waddr = r_reg_waddr;
	assign reg_wdata = r_reg_wdata;
	assign reg_wstrb = r_reg_wstrb;

	wire aw_fire = s_awvalid && s_awready_q;
	wire w_fire = s_wvalid && s_wready_q;
	wire w_step_lo = (w_state == W_IDLE) && aw_full && w_buf_valid;
	wire w_step_hi = (w_state == W_UPPER);
	wire w_step_any = w_step_lo || w_step_hi;
	wire w_sel_upper = w_step_hi || (w_step_lo && w_hi_only);

	always @(posedge clk) begin
		if (aw_fire) begin
			aw_addr <= s_awaddr;
			aw_id   <= s_awid;
		end

		if (w_fire) begin
			w_data_q <= s_wdata;
			w_strb_q <= s_wstrb;
			w_last_q <= s_wlast;
		end

		case (w_state)
		W_IDLE: begin
			if (aw_full && w_buf_valid) begin
				r_reg_waddr <= {aw_addr[ADDR_BITS-1:3], w_hi_only ? 3'b100 : 3'b000};
				if (!w_both && w_last_q)
					b_id <= aw_id;
			end
		end
		W_UPPER: begin
			r_reg_waddr <= {aw_addr[ADDR_BITS-1:3], 3'b100};
			if (w_last_q)
				b_id <= aw_id;
		end
		endcase

		if (w_step_any) begin
			r_reg_wdata <= w_sel_upper ? w_data_q[63:32] : w_data_q[31:0];
			r_reg_wstrb <= w_sel_upper ? w_strb_q[7:4]   : w_strb_q[3:0];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			aw_full <= 1'b0;
			b_valid <= 1'b0;
			w_state <= W_IDLE;
			w_buf_valid <= 1'b0;
			s_awready_q <= 1'b0;
			s_wready_q <= 1'b0;
			r_reg_wr <= 1'b0;
		end else begin
			if (aw_fire)
				aw_full <= 1'b1;

			if (w_fire) begin
				w_buf_valid <= 1'b1;
				s_wready_q <= 1'b0;
			end

			case (w_state)
			W_IDLE: begin
				if (aw_full && w_buf_valid) begin
					r_reg_wr <= w_has_strb;
					if (w_both) begin
						w_state <= W_UPPER;
					end else begin
						w_buf_valid <= 1'b0;
						if (w_last_q) begin
							aw_full <= 1'b0;
							b_valid <= 1'b1;
						end else begin
							s_wready_q <= 1'b1;
						end
					end
				end else begin
					r_reg_wr <= 1'b0;
				end
			end
			W_UPPER: begin
				r_reg_wr <= 1'b1;
				w_state <= W_IDLE;
				w_buf_valid <= 1'b0;
				if (w_last_q) begin
					aw_full <= 1'b0;
					b_valid <= 1'b1;
				end else begin
					s_wready_q <= 1'b1;
				end
			end
			endcase

			if (b_valid && s_bready)
				b_valid <= 1'b0;

			/* Ready updates for next cycle */
			if (aw_fire) begin
				s_awready_q <= 1'b0;
				if (!w_buf_valid && !w_fire)
					s_wready_q <= 1'b1;
			end else if (!aw_full && (!b_valid || s_bready) && (w_state == W_IDLE)) begin
				s_awready_q <= 1'b1;
			end
		end
	end

	/* Read channel: fully registered reg_rd and reg_raddr outputs (Rule 3 & Rule 4 compliant).
	 * 2-cycle read latency (reg_rd at cycle T -> reg_rdata valid at cycle T+2):
	 *   - R_WAIT_HI -> R_WAIT_HI2 -> R_FETCH_HI latches reg_rdata on both lanes.
	 *   - R_WAIT_LO (reg_rd at +0) -> R_WAIT_LO2 (reg_rd at +4) ->
	 *     R_FETCH_LO (latches lower reg_rdata) -> R_FETCH_LO_HI (latches upper reg_rdata).
	 */
	localparam [2:0] R_IDLE        = 3'd0;
	localparam [2:0] R_WAIT_HI     = 3'd1;
	localparam [2:0] R_FETCH_HI    = 3'd2;
	localparam [2:0] R_WAIT_LO     = 3'd3;
	localparam [2:0] R_FETCH_LO    = 3'd4;
	localparam [2:0] R_FETCH_LO_HI = 3'd5;
	localparam [2:0] R_WAIT_HI2    = 3'd6;
	localparam [2:0] R_WAIT_LO2    = 3'd7;

	reg [2:0] r_state;
	reg r_valid;
	reg s_arready_q;
	reg [ADDR_BITS-1:0] r_addr;
	reg [ID_W-1:0] r_id;
	reg [LEN_W-1:0] r_left;
	reg r_last_q;
	reg [63:0] r_data;
	reg r_reg_rd;
	reg [ADDR_BITS-1:0] r_reg_raddr;

	wire ar_fire = s_arvalid && s_arready_q;
	wire r_is_fh = (r_state == R_FETCH_HI);
	wire r_is_fl = (r_state == R_FETCH_LO);
	wire r_is_fd = (r_state == R_FETCH_HI) || (r_state == R_FETCH_LO_HI);

	assign s_arready = s_arready_q;
	assign s_rvalid = r_valid;
	assign s_rdata = r_data;
	assign s_rid = r_id;
	assign s_rresp = 2'b00;
	assign s_rlast = r_last_q;

	assign reg_rd = r_reg_rd;
	assign reg_raddr = r_reg_raddr;

	wire [LEN_W-1:0] r_left_n, r_left_nb;
	wire unused_rl_bo, unused_rlb_bo;
	am_sub #(.W(LEN_W)) u_r_left (
		.a(r_left), .b({LEN_W{1'b0}}), .bi(1'b1), .d(r_left_n), .bo(unused_rl_bo)
	);
	assign r_left_nb = r_left_n;
	assign unused_rlb_bo = 1'b0;

	generate
	if (DIRECT_RDATA_LO != 0) begin : g_rdata_direct
		/* Write lower lane directly into r_data while s_rvalid is low. */
		always @(posedge clk) begin
			if (r_is_fl || r_is_fh)
				r_data[31:0] <= reg_rdata;
			if (r_is_fd)
				r_data[63:32] <= reg_rdata;
		end
	end else begin : g_rdata_buf
		reg [31:0] r_data_lo;
		always @(posedge clk) begin
			if (r_is_fl)
				r_data_lo <= reg_rdata;
			if (r_is_fd) begin
				r_data[31:0]  <= r_is_fh ? reg_rdata : r_data_lo;
				r_data[63:32] <= reg_rdata;
			end
		end
	end
	endgenerate

	always @(posedge clk) begin
		case (r_state)
		R_IDLE: begin
			if (ar_fire) begin
				r_reg_raddr <= {s_araddr[ADDR_BITS-1:3], s_araddr[2] ? 3'b100 : 3'b000};
				r_addr <= s_araddr;
				r_id <= s_arid;
				r_left <= s_arlen;
				r_last_q <= (s_arlen == {LEN_W{1'b0}});
			end
		end
		R_WAIT_LO: begin
			r_reg_raddr <= {r_addr[ADDR_BITS-1:3], 3'b100};
		end
		default: ;
		endcase

		if (r_valid && s_rready && !r_last_q) begin
			r_left <= r_left_n;
			r_last_q <= (r_left_n == {LEN_W{1'b0}});
			r_reg_raddr <= {r_addr[ADDR_BITS-1:3], r_addr[2] ? 3'b100 : 3'b000};
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_state <= R_IDLE;
			r_valid <= 1'b0;
			s_arready_q <= 1'b0;
			r_reg_rd <= 1'b0;
		end else begin
			case (r_state)
			R_IDLE: begin
				if (ar_fire) begin
					r_reg_rd <= 1'b1;
					r_state <= s_araddr[2] ? R_WAIT_HI : R_WAIT_LO;
					s_arready_q <= 1'b0;
				end else if (!r_valid) begin
					r_reg_rd <= 1'b0;
					s_arready_q <= 1'b1;
				end else begin
					r_reg_rd <= 1'b0;
				end
			end
			R_WAIT_HI: begin
				r_reg_rd <= 1'b0;
				r_state <= R_WAIT_HI2;
			end
			R_WAIT_HI2: begin
				r_reg_rd <= 1'b0;
				r_state <= R_FETCH_HI;
			end
			R_FETCH_HI: begin
				r_reg_rd <= 1'b0;
				r_state <= R_IDLE;
				r_valid <= 1'b1;
			end
			R_WAIT_LO: begin
				r_reg_rd <= 1'b1;
				r_state <= R_WAIT_LO2;
			end
			R_WAIT_LO2: begin
				r_reg_rd <= 1'b0;
				r_state <= R_FETCH_LO;
			end
			R_FETCH_LO: begin
				r_reg_rd <= 1'b0;
				r_state <= R_FETCH_LO_HI;
			end
			R_FETCH_LO_HI: begin
				r_reg_rd <= 1'b0;
				r_state <= R_IDLE;
				r_valid <= 1'b1;
			end
			default: begin
				r_reg_rd <= 1'b0;
				r_state <= R_IDLE;
			end
			endcase

			if (r_valid && s_rready) begin
				if (r_last_q) begin
					r_valid <= 1'b0;
					s_arready_q <= 1'b1;
				end else begin
					r_valid <= 1'b0;
					r_reg_rd <= 1'b1;
					r_state <= r_addr[2] ? R_WAIT_HI : R_WAIT_LO;
				end
			end
		end
	end

	wire unused_ok = &{1'b0, aw_addr[2:0], r_addr[1:0]};
endmodule

`default_nettype wire
