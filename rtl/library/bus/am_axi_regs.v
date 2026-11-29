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
 *              reg_rdata in the next cycle (registered, never waits).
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
	parameter LEN_W = 4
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
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire rst_axi_regs_high;
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_rst_axi_regs (.I0(rst_n), .O(rst_axi_regs_high));
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) wire rst_axi_regs_high;
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_rst_axi_regs (.I0(rst_n), .O(rst_axi_regs_high));
`else
	wire rst_axi_regs_high = !rst_n;
`endif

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

	(* dont_touch = "true" *) reg r_reg_wr;
	(* dont_touch = "true" *) reg [ADDR_BITS-1:0] r_reg_waddr;
	(* dont_touch = "true" *) reg [31:0] r_reg_wdata;
	(* dont_touch = "true" *) reg [3:0] r_reg_wstrb;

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

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire [4:0] w_fire_b;
	(* keep = "true", dont_touch = "true" *) wire [1:0] aw_fire_b;
	(* keep = "true", dont_touch = "true" *) wire [1:0] w_sel_up_b;
	(* keep = "true", dont_touch = "true" *) wire [2:0] w_step_b;
	genvar gi;
	generate
		for (gi = 0; gi < 5; gi = gi + 1) begin : g_wf_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wfb (.I0(w_fire), .O(w_fire_b[gi]));
		end
		for (gi = 0; gi < 2; gi = gi + 1) begin : g_awf_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_awfb (.I0(aw_fire), .O(aw_fire_b[gi]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wsub (.I0(w_sel_upper), .O(w_sel_up_b[gi]));
		end
		for (gi = 0; gi < 3; gi = gi + 1) begin : g_wst_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wstb (.I0(w_step_any), .O(w_step_b[gi]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) wire [4:0] w_fire_b;
	(* keep = "true", dont_touch = "true" *) wire [1:0] aw_fire_b;
	(* keep = "true", dont_touch = "true" *) wire [1:0] w_sel_up_b;
	(* keep = "true", dont_touch = "true" *) wire [2:0] w_step_b;
	genvar gi;
	generate
		for (gi = 0; gi < 5; gi = gi + 1) begin : g_wf_buf
			assign w_fire_b[gi] = w_fire;
		end
		for (gi = 0; gi < 2; gi = gi + 1) begin : g_awf_buf
			assign aw_fire_b[gi] = aw_fire;
			assign w_sel_up_b[gi] = w_sel_upper;
		end
		for (gi = 0; gi < 3; gi = gi + 1) begin : g_wst_buf
			assign w_step_b[gi] = w_step_any;
		end
	endgenerate
`elsif SYNTH_ASIC
	(* keep = "true", dont_touch = "true" *) reg [11:0] s_wready_q_sl;
	(* keep = "true", dont_touch = "true" *) reg [5:0] s_awready_q_b;
	(* keep = "true", dont_touch = "true" *) reg [10:0] w_state_c;
	(* keep = "true", dont_touch = "true" *) reg [2:0] w_last_q_c;
	(* keep = "true", dont_touch = "true" *) reg [4:0] w_state_d;
	(* keep = "true", dont_touch = "true" *) reg [4:0] aw_full_d;
	(* keep = "true", dont_touch = "true" *) reg [4:0] w_buf_valid_d;
	(* keep = "true", dont_touch = "true" *) reg [4:0] w_hi_only_d;
	(* keep = "true", dont_touch = "true" *) reg [4:0] w_last_q_d;
	(* keep = "true", dont_touch = "true" *) reg aw_full_ctl, aw_full_b, aw_full_rdy;
	(* keep = "true", dont_touch = "true" *) reg w_buf_valid_ctl, w_buf_valid_b;
	wire [11:0] w_fire_b;
	wire [5:0] aw_fire_b;
	wire [4:0] w_sel_up_b;
	wire [4:0] w_step_b;
	genvar gi;
	generate
		for (gi = 0; gi < 12; gi = gi + 1) begin : g_wf_buf
			assign w_fire_b[gi] = s_wvalid && s_wready_q_sl[gi];
		end
		for (gi = 0; gi < 6; gi = gi + 1) begin : g_awf_buf
			assign aw_fire_b[gi] = s_awvalid && s_awready_q_b[gi];
		end
		for (gi = 0; gi < 5; gi = gi + 1) begin : g_wst_buf
			wire ws_lo = (w_state_d[gi] == W_IDLE) && aw_full_d[gi] && w_buf_valid_d[gi];
			wire ws_hi = (w_state_d[gi] == W_UPPER);
			assign w_step_b[gi]   = ws_lo || ws_hi;
			assign w_sel_up_b[gi] = ws_hi || (ws_lo && w_hi_only_d[gi]);
		end
	endgenerate
`else
	wire [4:0] w_fire_b = {5{w_fire}};
	wire [1:0] aw_fire_b = {2{aw_fire}};
	wire [1:0] w_sel_up_b = {2{w_sel_upper}};
	wire [2:0] w_step_b = {3{w_step_any}};
`endif

	always @(posedge clk or posedge rst_axi_regs_high) begin
		if (rst_axi_regs_high) begin
			aw_full <= 1'b0;
			aw_addr <= {ADDR_BITS{1'b0}};
			aw_id <= {ID_W{1'b0}};
			b_valid <= 1'b0;
			b_id <= {ID_W{1'b0}};
			w_state <= W_IDLE;
			w_buf_valid <= 1'b0;
			w_data_q <= 64'd0;
			w_strb_q <= 8'd0;
			w_last_q <= 1'b0;
			s_awready_q <= 1'b0;
			s_wready_q <= 1'b0;
			r_reg_wr <= 1'b0;
			r_reg_waddr <= {ADDR_BITS{1'b0}};
			r_reg_wdata <= 32'd0;
			r_reg_wstrb <= 4'd0;
`ifdef SYNTH_ASIC
			s_wready_q_sl <= 12'd0;
			s_awready_q_b <= 6'd0;
			w_state_c <= 11'd0;
			w_last_q_c <= 3'd0;
			w_state_d <= 5'd0;
			aw_full_d <= 5'd0;
			w_buf_valid_d <= 5'd0;
			w_hi_only_d <= 5'd0;
			w_last_q_d <= 5'd0;
			aw_full_ctl <= 1'b0;
			aw_full_b <= 1'b0;
			aw_full_rdy <= 1'b0;
			w_buf_valid_ctl <= 1'b0;
			w_buf_valid_b <= 1'b0;
`endif
		end else begin
`ifdef SYNTH_ASIC
			if (aw_fire_b[0])
				aw_addr[7:0] <= s_awaddr[7:0];
			if (aw_fire_b[1])
				aw_addr[ADDR_BITS-1:8] <= s_awaddr[ADDR_BITS-1:8];
			if (aw_fire_b[2]) begin
				aw_full <= 1'b1;
				aw_full_ctl <= 1'b1;
				aw_full_b <= 1'b1;
				aw_full_rdy <= 1'b1;
			end
			if (aw_fire_b[4])
				aw_id <= s_awid;
			if (aw_fire_b[3])
				aw_full_d <= 5'h1F;
`else
			if (aw_fire_b[0])
				aw_addr <= s_awaddr;
			if (aw_fire_b[1]) begin
				aw_full <= 1'b1;
				aw_id <= s_awid;
			end
`endif

`ifdef SYNTH_ASIC
			if (w_fire_b[0]) w_data_q[7:0]   <= s_wdata[7:0];
			if (w_fire_b[1]) w_data_q[15:8]  <= s_wdata[15:8];
			if (w_fire_b[2]) w_data_q[23:16] <= s_wdata[23:16];
			if (w_fire_b[3]) w_data_q[31:24] <= s_wdata[31:24];
			if (w_fire_b[4]) w_data_q[39:32] <= s_wdata[39:32];
			if (w_fire_b[5]) w_data_q[47:40] <= s_wdata[47:40];
			if (w_fire_b[6]) w_data_q[55:48] <= s_wdata[55:48];
			if (w_fire_b[7]) w_data_q[63:56] <= s_wdata[63:56];
			if (w_fire_b[8]) begin
				w_strb_q <= s_wstrb;
				w_last_q <= s_wlast;
				w_buf_valid <= 1'b1;
				s_wready_q <= 1'b0;
			end
			if (w_fire_b[9]) begin
				w_last_q_d <= {5{s_wlast}};
				w_hi_only_d <= {5{(s_wstrb[3:0] == 4'b0000) && (s_wstrb[7:4] != 4'b0000)}};
				w_last_q_c <= {3{s_wlast}};
			end
			if (w_fire_b[10]) begin
				w_buf_valid_d <= 5'h1F;
				w_buf_valid_ctl <= 1'b1;
				w_buf_valid_b <= 1'b1;
				s_wready_q_sl[5:0] <= 6'd0;
			end
			if (w_fire_b[11])
				s_wready_q_sl[11:6] <= 6'd0;
`else
			if (w_fire_b[0]) w_data_q[15:0]  <= s_wdata[15:0];
			if (w_fire_b[1]) w_data_q[31:16] <= s_wdata[31:16];
			if (w_fire_b[2]) w_data_q[47:32] <= s_wdata[47:32];
			if (w_fire_b[3]) w_data_q[63:48] <= s_wdata[63:48];
			if (w_fire_b[4]) begin
				w_strb_q <= s_wstrb;
				w_last_q <= s_wlast;
				w_buf_valid <= 1'b1;
				s_wready_q <= 1'b0;
			end
`endif

`ifdef SYNTH_ASIC
			case (w_state_c[0])
			W_IDLE: begin
				if (aw_full && w_buf_valid) begin
					r_reg_wr <= w_has_strb;
					r_reg_waddr[7:0] <= {aw_addr[7:3], w_hi_only ? 3'b100 : 3'b000};
				end else begin
					r_reg_wr <= 1'b0;
				end
			end
			W_UPPER: begin
				r_reg_wr <= 1'b1;
				r_reg_waddr[7:0] <= {aw_addr[7:3], 3'b100};
			end
			endcase

			case (w_state_c[7])
			W_IDLE: begin
				if (aw_full_ctl && w_buf_valid_ctl)
					r_reg_waddr[ADDR_BITS-1:8] <= aw_addr[ADDR_BITS-1:8];
			end
			W_UPPER: begin
				r_reg_waddr[ADDR_BITS-1:8] <= aw_addr[ADDR_BITS-1:8];
			end
			endcase

			case (w_state_c[1])
			W_IDLE: begin
				if (aw_full && w_buf_valid) begin
					if (w_both)
						w_state <= W_UPPER;
				end
			end
			W_UPPER: begin
				w_state <= W_IDLE;
			end
			endcase

			case (w_state_c[9])
			W_IDLE: begin
				if (aw_full_ctl && w_buf_valid_ctl && w_both) begin
					w_state_d <= 5'h1F;
					w_state_c[4:0] <= 5'h1F;
				end
			end
			W_UPPER: begin
				w_state_d <= 5'd0;
				w_state_c[4:0] <= 5'd0;
			end
			endcase

			case (w_state_c[10])
			W_IDLE: begin
				if (aw_full_b && w_buf_valid_b && w_both)
					w_state_c[10:5] <= 6'h3F;
			end
			W_UPPER: begin
				w_state_c[10:5] <= 6'd0;
			end
			endcase

			case (w_state_c[6])
			W_IDLE: begin
				if (aw_full && w_buf_valid && !w_both) begin
					w_buf_valid <= 1'b0;
					w_buf_valid_d <= 5'd0;
					w_buf_valid_ctl <= 1'b0;
					w_buf_valid_b <= 1'b0;
				end
			end
			W_UPPER: begin
				w_buf_valid <= 1'b0;
				w_buf_valid_d <= 5'd0;
				w_buf_valid_ctl <= 1'b0;
				w_buf_valid_b <= 1'b0;
			end
			endcase

			case (w_state_c[2])
			W_IDLE: begin
				if (aw_full_ctl && w_buf_valid_ctl && !w_both && w_last_q_c[0]) begin
					aw_full <= 1'b0;
					aw_full_d <= 5'd0;
					aw_full_ctl <= 1'b0;
					aw_full_rdy <= 1'b0;
				end
			end
			W_UPPER: begin
				if (w_last_q_c[0]) begin
					aw_full <= 1'b0;
					aw_full_d <= 5'd0;
					aw_full_ctl <= 1'b0;
					aw_full_rdy <= 1'b0;
				end
			end
			endcase

			case (w_state_c[4])
			W_IDLE: begin
				if (aw_full_b && w_buf_valid_b && !w_both && w_last_q_c[2]) begin
					aw_full_b <= 1'b0;
					b_valid <= 1'b1;
				end
			end
			W_UPPER: begin
				if (w_last_q_c[2]) begin
					aw_full_b <= 1'b0;
					b_valid <= 1'b1;
				end
			end
			endcase

			case (w_state_c[5])
			W_IDLE: begin
				if (aw_full_b && w_buf_valid_b && !w_both && w_last_q_c[2])
					b_id[ID_W-1:ID_W/2] <= aw_id[ID_W-1:ID_W/2];
			end
			W_UPPER: begin
				if (w_last_q_c[2])
					b_id[ID_W-1:ID_W/2] <= aw_id[ID_W-1:ID_W/2];
			end
			endcase

			case (w_state_c[8])
			W_IDLE: begin
				if (aw_full_ctl && w_buf_valid_b && !w_both && w_last_q_c[2])
					b_id[(ID_W/2)-1:0] <= aw_id[(ID_W/2)-1:0];
			end
			W_UPPER: begin
				if (w_last_q_c[2])
					b_id[(ID_W/2)-1:0] <= aw_id[(ID_W/2)-1:0];
			end
			endcase

			case (w_state_c[3])
			W_IDLE: begin
				if (aw_full_rdy && w_buf_valid && !w_both && !w_last_q_c[1]) begin
					s_wready_q <= 1'b1;
					s_wready_q_sl <= 12'hFFF;
				end
			end
			W_UPPER: begin
				if (!w_last_q_c[1]) begin
					s_wready_q <= 1'b1;
					s_wready_q_sl <= 12'hFFF;
				end
			end
			endcase
`else
			case (w_state)
			W_IDLE: begin
				if (aw_full && w_buf_valid) begin
					r_reg_wr <= w_has_strb;
					r_reg_waddr <= {aw_addr[ADDR_BITS-1:3], w_hi_only ? 3'b100 : 3'b000};
					if (w_both) begin
						w_state <= W_UPPER;
					end else begin
						w_buf_valid <= 1'b0;
						if (w_last_q) begin
							aw_full <= 1'b0;
							b_valid <= 1'b1;
							b_id <= aw_id;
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
				r_reg_waddr <= {aw_addr[ADDR_BITS-1:3], 3'b100};
				w_state <= W_IDLE;
				w_buf_valid <= 1'b0;
				if (w_last_q) begin
					aw_full <= 1'b0;
					b_valid <= 1'b1;
					b_id <= aw_id;
				end else begin
					s_wready_q <= 1'b1;
				end
			end
			endcase
`endif

`ifdef SYNTH_ASIC
			if (w_step_b[0]) r_reg_wdata[7:0]   <= w_sel_up_b[0] ? w_data_q[39:32] : w_data_q[7:0];
			else             r_reg_wdata[7:0]   <= 8'd0;
			if (w_step_b[1]) r_reg_wdata[15:8]  <= w_sel_up_b[1] ? w_data_q[47:40] : w_data_q[15:8];
			else             r_reg_wdata[15:8]  <= 8'd0;
			if (w_step_b[2]) r_reg_wdata[23:16] <= w_sel_up_b[2] ? w_data_q[55:48] : w_data_q[23:16];
			else             r_reg_wdata[23:16] <= 8'd0;
			if (w_step_b[3]) r_reg_wdata[31:24] <= w_sel_up_b[3] ? w_data_q[63:56] : w_data_q[31:24];
			else             r_reg_wdata[31:24] <= 8'd0;
			if (w_step_b[4]) r_reg_wstrb        <= w_sel_up_b[4] ? w_strb_q[7:4]   : w_strb_q[3:0];
			else             r_reg_wstrb        <= 4'd0;
`else
			if (w_step_b[0]) r_reg_wdata[15:0]  <= w_sel_up_b[0] ? w_data_q[47:32] : w_data_q[15:0];
			else             r_reg_wdata[15:0]  <= 16'd0;
			if (w_step_b[1]) r_reg_wdata[31:16] <= w_sel_up_b[1] ? w_data_q[63:48] : w_data_q[31:16];
			else             r_reg_wdata[31:16] <= 16'd0;
			if (w_step_b[2]) r_reg_wstrb        <= w_sel_up_b[0] ? w_strb_q[7:4]   : w_strb_q[3:0];
			else             r_reg_wstrb        <= 4'd0;
`endif

			if (b_valid && s_bready)
				b_valid <= 1'b0;

			/* Ready updates for next cycle */
`ifdef SYNTH_ASIC
			if (aw_fire_b[2]) begin
`else
			if (aw_fire_b[0]) begin
`endif
				s_awready_q <= 1'b0;
`ifdef SYNTH_ASIC
				s_awready_q_b <= 6'd0;
`endif
			end else if (!aw_full && (!b_valid || s_bready) && (w_state == W_IDLE)) begin
				s_awready_q <= 1'b1;
`ifdef SYNTH_ASIC
				s_awready_q_b <= 6'h3F;
`endif
			end
`ifdef SYNTH_ASIC
			if (aw_fire_b[5]) begin
				if (!w_buf_valid_ctl && !w_fire_b[11]) begin
					s_wready_q <= 1'b1;
					s_wready_q_sl <= 12'hFFF;
				end
			end
`else
			if (aw_fire_b[0]) begin
				if (!w_buf_valid && !w_fire_b[4])
					s_wready_q <= 1'b1;
			end
`endif
		end
	end

	/* Read channel: fully registered reg_rd and reg_raddr outputs (Rule 3 & Rule 4 compliant).
	 *   - R_WAIT_HI: reg_rd_q == 1 at +4; next cycle R_FETCH_HI latches reg_rdata on both lanes.
	 *   - R_WAIT_LO: reg_rd_q == 1 at +0 and sets reg_rd_q <= 1 at +4;
	 *     next cycle R_FETCH_LO latches lower reg_rdata, then R_FETCH_LO_HI latches upper reg_rdata.
	 */
	localparam [2:0] R_IDLE        = 3'd0;
	localparam [2:0] R_WAIT_HI     = 3'd1;
	localparam [2:0] R_FETCH_HI    = 3'd2;
	localparam [2:0] R_WAIT_LO     = 3'd3;
	localparam [2:0] R_FETCH_LO    = 3'd4;
	localparam [2:0] R_FETCH_LO_HI = 3'd5;

	(* max_fanout = 16 *) reg [2:0] r_state;
	reg r_valid;
	reg s_arready_q;
	reg [ADDR_BITS-1:0] r_addr;
	reg [ID_W-1:0] r_id;
	reg [LEN_W-1:0] r_left;
	reg r_last_q;
	reg [63:0] r_data;
	reg [31:0] r_data_lo;
	(* dont_touch = "true" *) reg r_reg_rd;
	(* dont_touch = "true" *) reg [ADDR_BITS-1:0] r_reg_raddr;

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
`ifdef SYNTH_ASIC
	(* keep = "true", dont_touch = "true" *) reg [LEN_W-1:0] r_left_b;
	am_sub #(.W(LEN_W)) u_r_left_b (
		.a(r_left_b), .b({LEN_W{1'b0}}), .bi(1'b1), .d(r_left_nb), .bo(unused_rlb_bo)
	);
`else
	assign r_left_nb = r_left_n;
	assign unused_rlb_bo = 1'b0;
`endif

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire [1:0] ar_fire_b;
	(* keep = "true", dont_touch = "true" *) wire [1:0] r_dlo_we_b;
	(* keep = "true", dont_touch = "true" *) wire [3:0] r_data_we_b;
	(* keep = "true", dont_touch = "true" *) wire [1:0] r_fh_sel_b;
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_arfb0 (.I0(ar_fire), .O(ar_fire_b[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_arfb1 (.I0(ar_fire), .O(ar_fire_b[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dlob0 (.I0(r_is_fl), .O(r_dlo_we_b[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dlob1 (.I0(r_is_fl), .O(r_dlo_we_b[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rdwb0 (.I0(r_is_fd), .O(r_data_we_b[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rdwb1 (.I0(r_is_fd), .O(r_data_we_b[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rdwb2 (.I0(r_is_fd), .O(r_data_we_b[2]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rdwb3 (.I0(r_is_fd), .O(r_data_we_b[3]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfhb0 (.I0(r_is_fh), .O(r_fh_sel_b[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rfhb1 (.I0(r_is_fh), .O(r_fh_sel_b[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) wire [1:0] ar_fire_b;
	(* keep = "true", dont_touch = "true" *) wire [1:0] r_dlo_we_b;
	(* keep = "true", dont_touch = "true" *) wire [3:0] r_data_we_b;
	(* keep = "true", dont_touch = "true" *) wire [1:0] r_fh_sel_b;
	assign ar_fire_b[0] = ar_fire;
	assign ar_fire_b[1] = ar_fire;
	assign r_dlo_we_b[0] = r_is_fl;
	assign r_dlo_we_b[1] = r_is_fl;
	assign r_data_we_b[0] = r_is_fd;
	assign r_data_we_b[1] = r_is_fd;
	assign r_data_we_b[2] = r_is_fd;
	assign r_data_we_b[3] = r_is_fd;
	assign r_fh_sel_b[0] = r_is_fh;
	assign r_fh_sel_b[1] = r_is_fh;
`elsif SYNTH_ASIC
	(* keep = "true", dont_touch = "true" *) reg [2:0] r_state_d [0:9];
	(* keep = "true", dont_touch = "true" *) reg [2:0] r_state_l [0:3];
	(* keep = "true", dont_touch = "true" *) reg s_arready_q_b0, s_arready_q_b1, s_arready_q_b2, s_arready_q_b3, s_arready_q_b4, s_arready_q_b5, s_arready_q_b6, s_arready_q_b7, s_arready_q_b8;
	(* keep = "true", dont_touch = "true" *) reg [6:0] r_valid_sl, r_last_q_sl;
	(* keep = "true", dont_touch = "true" *) reg [2:0] r_state_ctl, r_state_al0, r_state_al1, r_state_al2, r_state_ah0, r_state_ah1, r_state_id, r_state_lb;
	wire [8:0] ar_fire_b;
	wire [3:0] r_dlo_we_b;
	wire [7:0] r_data_we_b;
	wire [3:0] r_fh_sel_b;
	assign ar_fire_b[0] = s_arvalid && s_arready_q_b0;
	assign ar_fire_b[1] = s_arvalid && s_arready_q_b1;
	assign ar_fire_b[2] = s_arvalid && s_arready_q_b2;
	assign ar_fire_b[3] = s_arvalid && s_arready_q_b3;
	assign ar_fire_b[4] = s_arvalid && s_arready_q_b4;
	assign ar_fire_b[5] = s_arvalid && s_arready_q_b5;
	assign ar_fire_b[6] = s_arvalid && s_arready_q_b6;
	assign ar_fire_b[7] = s_arvalid && s_arready_q_b7;
	assign ar_fire_b[8] = s_arvalid && s_arready_q_b8;
	genvar gri;
	generate
		for (gri = 0; gri < 4; gri = gri + 1) begin : g_rdlo
			assign r_dlo_we_b[gri] = (r_state_l[gri] == R_FETCH_LO);
			assign r_fh_sel_b[gri] = (r_state_d[gri] == R_FETCH_HI);
		end
		for (gri = 0; gri < 8; gri = gri + 1) begin : g_rdata_we
			assign r_data_we_b[gri] = (r_state_d[gri] == R_FETCH_HI) || (r_state_d[gri] == R_FETCH_LO_HI);
		end
	endgenerate
`else
	wire [1:0] ar_fire_b   = {2{ar_fire}};
	wire [1:0] r_dlo_we_b  = {2{r_is_fl}};
	wire [3:0] r_data_we_b = {4{r_is_fd}};
	wire [1:0] r_fh_sel_b  = {2{r_is_fh}};
`endif

	always @(posedge clk or posedge rst_axi_regs_high) begin
		if (rst_axi_regs_high) begin
			r_state <= R_IDLE;
			r_valid <= 1'b0;
			s_arready_q <= 1'b0;
			r_addr <= {ADDR_BITS{1'b0}};
			r_id <= {ID_W{1'b0}};
			r_left <= {LEN_W{1'b0}};
			r_last_q <= 1'b0;
			r_data <= 64'd0;
			r_data_lo <= 32'd0;
			r_reg_rd <= 1'b0;
			r_reg_raddr <= {ADDR_BITS{1'b0}};
`ifdef SYNTH_ASIC
			s_arready_q_b0 <= 1'b0;
			s_arready_q_b1 <= 1'b0;
			s_arready_q_b2 <= 1'b0;
			s_arready_q_b3 <= 1'b0;
			s_arready_q_b4 <= 1'b0;
			s_arready_q_b5 <= 1'b0;
			s_arready_q_b6 <= 1'b0;
			s_arready_q_b7 <= 1'b0;
			s_arready_q_b8 <= 1'b0;
			r_left_b    <= {LEN_W{1'b0}};
			r_valid_sl  <= 7'd0;
			r_last_q_sl <= 7'd0;
			r_state_ctl <= R_IDLE;
			r_state_al0 <= R_IDLE;
			r_state_al1 <= R_IDLE;
			r_state_al2 <= R_IDLE;
			r_state_ah0 <= R_IDLE;
			r_state_ah1 <= R_IDLE;
			r_state_id  <= R_IDLE;
			r_state_lb  <= R_IDLE;
			r_state_d[0] <= R_IDLE; r_state_d[1] <= R_IDLE; r_state_d[2] <= R_IDLE; r_state_d[3] <= R_IDLE;
			r_state_d[4] <= R_IDLE; r_state_d[5] <= R_IDLE; r_state_d[6] <= R_IDLE; r_state_d[7] <= R_IDLE;
			r_state_d[8] <= R_IDLE; r_state_d[9] <= R_IDLE;
			r_state_l[0] <= R_IDLE; r_state_l[1] <= R_IDLE; r_state_l[2] <= R_IDLE; r_state_l[3] <= R_IDLE;
`endif
		end else begin
`ifdef SYNTH_ASIC
			if (r_dlo_we_b[0]) r_data_lo[7:0]   <= reg_rdata[7:0];
			if (r_dlo_we_b[1]) r_data_lo[15:8]  <= reg_rdata[15:8];
			if (r_dlo_we_b[2]) r_data_lo[23:16] <= reg_rdata[23:16];
			if (r_dlo_we_b[3]) r_data_lo[31:24] <= reg_rdata[31:24];
			if (r_data_we_b[0]) r_data[7:0]   <= r_fh_sel_b[0] ? reg_rdata[7:0]   : r_data_lo[7:0];
			if (r_data_we_b[1]) r_data[15:8]  <= r_fh_sel_b[1] ? reg_rdata[15:8]  : r_data_lo[15:8];
			if (r_data_we_b[2]) r_data[23:16] <= r_fh_sel_b[2] ? reg_rdata[23:16] : r_data_lo[23:16];
			if (r_data_we_b[3]) r_data[31:24] <= r_fh_sel_b[3] ? reg_rdata[31:24] : r_data_lo[31:24];
			if (r_data_we_b[4]) r_data[39:32] <= reg_rdata[7:0];
			if (r_data_we_b[5]) r_data[47:40] <= reg_rdata[15:8];
			if (r_data_we_b[6]) r_data[55:48] <= reg_rdata[23:16];
			if (r_data_we_b[7]) r_data[63:56] <= reg_rdata[31:24];
`else
			if (r_dlo_we_b[0]) r_data_lo[15:0]  <= reg_rdata[15:0];
			if (r_dlo_we_b[1]) r_data_lo[31:16] <= reg_rdata[31:16];
			if (r_data_we_b[0]) r_data[15:0]  <= r_fh_sel_b[0] ? reg_rdata[15:0]  : r_data_lo[15:0];
			if (r_data_we_b[1]) r_data[31:16] <= r_fh_sel_b[1] ? reg_rdata[31:16] : r_data_lo[31:16];
			if (r_data_we_b[2]) r_data[47:32] <= reg_rdata[15:0];
			if (r_data_we_b[3]) r_data[63:48] <= reg_rdata[31:16];
`endif

			case (r_state)
			R_IDLE: begin
`ifdef SYNTH_ASIC
				if (ar_fire_b[5]) begin
`else
				if (ar_fire_b[0]) begin
`endif
`ifndef SYNTH_ASIC
					r_reg_raddr <= {s_araddr[ADDR_BITS-1:3], s_araddr[2] ? 3'b100 : 3'b000};
					r_addr <= s_araddr;
					r_id <= s_arid;
					r_left <= s_arlen;
					r_last_q <= (s_arlen == {LEN_W{1'b0}});
`endif
					r_reg_rd <= 1'b1;
					r_state <= s_araddr[2] ? R_WAIT_HI : R_WAIT_LO;
					s_arready_q <= 1'b0;
`ifdef SYNTH_ASIC
					s_arready_q_b0 <= 1'b0;
					s_arready_q_b1 <= 1'b0;
					s_arready_q_b2 <= 1'b0;
					s_arready_q_b3 <= 1'b0;
					s_arready_q_b4 <= 1'b0;
					s_arready_q_b5 <= 1'b0;
					s_arready_q_b6 <= 1'b0;
					s_arready_q_b7 <= 1'b0;
					s_arready_q_b8 <= 1'b0;
`endif
				end else if (!r_valid) begin
					r_reg_rd <= 1'b0;
					s_arready_q <= 1'b1;
`ifdef SYNTH_ASIC
					s_arready_q_b0 <= 1'b1;
					s_arready_q_b1 <= 1'b1;
					s_arready_q_b2 <= 1'b1;
					s_arready_q_b3 <= 1'b1;
					s_arready_q_b4 <= 1'b1;
					s_arready_q_b5 <= 1'b1;
					s_arready_q_b6 <= 1'b1;
					s_arready_q_b7 <= 1'b1;
					s_arready_q_b8 <= 1'b1;
`endif
				end else begin
					r_reg_rd <= 1'b0;
				end
			end
			R_WAIT_HI: begin
				r_reg_rd <= 1'b0;
				r_state <= R_FETCH_HI;
			end
			R_FETCH_HI: begin
				r_reg_rd <= 1'b0;
				r_state <= R_IDLE;
				r_valid <= 1'b1;
`ifdef SYNTH_ASIC
				r_valid_sl <= 7'h7F;
`endif
			end
			R_WAIT_LO: begin
				r_reg_rd <= 1'b1;
`ifndef SYNTH_ASIC
				r_reg_raddr <= {r_addr[ADDR_BITS-1:3], 3'b100};
`endif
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
`ifdef SYNTH_ASIC
				r_valid_sl <= 7'h7F;
`endif
			end
			default: begin
				r_reg_rd <= 1'b0;
				r_state <= R_IDLE;
			end
			endcase

`ifdef SYNTH_ASIC
			if (r_valid_sl[0] && s_rready) begin
				if (r_last_q_sl[0]) begin
					r_valid <= 1'b0;
					s_arready_q <= 1'b1;
					s_arready_q_b0 <= 1'b1;
					s_arready_q_b1 <= 1'b1;
				end else begin
					r_valid <= 1'b0;
					r_reg_rd <= 1'b1;
					r_state <= r_addr[2] ? R_WAIT_HI : R_WAIT_LO;
				end
			end
			if (r_valid_sl[1] && s_rready && !r_last_q_sl[1])
				r_left <= r_left_n;
			if (r_valid_sl[5] && s_rready && !r_last_q_sl[5])
				r_left_b <= r_left_nb;
			if (r_valid_sl[2] && s_rready) begin
				r_valid_sl <= 7'd0;
				if (!r_last_q_sl[2]) begin
					r_last_q <= (r_left_nb == {LEN_W{1'b0}});
					r_last_q_sl[2:0] <= {3{(r_left_nb == {LEN_W{1'b0}})}};
				end
			end
			if (r_valid_sl[3] && s_rready && !r_last_q_sl[3])
				r_last_q_sl[6:3] <= {4{(r_left_nb == {LEN_W{1'b0}})}};
`else
			if (r_valid && s_rready) begin
				if (r_last_q) begin
					r_valid <= 1'b0;
					s_arready_q <= 1'b1;
				end else begin
					r_left <= r_left_n;
					r_last_q <= (r_left_n == {LEN_W{1'b0}});
					r_valid <= 1'b0;
					r_reg_rd <= 1'b1;
					r_reg_raddr <= {r_addr[ADDR_BITS-1:3], r_addr[2] ? 3'b100 : 3'b000};
					r_state <= r_addr[2] ? R_WAIT_HI : R_WAIT_LO;
				end
			end
`endif
`ifdef SYNTH_ASIC
			if (r_valid_sl[4] && s_rready && r_last_q_sl[4]) begin
				s_arready_q_b2 <= 1'b1;
				s_arready_q_b3 <= 1'b1;
				s_arready_q_b4 <= 1'b1;
				s_arready_q_b5 <= 1'b1;
				s_arready_q_b6 <= 1'b1;
				s_arready_q_b7 <= 1'b1;
				s_arready_q_b8 <= 1'b1;
			end
			if (r_state_id == R_IDLE && ar_fire_b[2]) begin
				r_id <= s_arid;
				r_left <= s_arlen;
			end
			if (r_state_lb == R_IDLE && ar_fire_b[6]) begin
				r_left_b <= s_arlen;
				r_last_q <= (s_arlen == {LEN_W{1'b0}});
				r_last_q_sl <= {7{(s_arlen == {LEN_W{1'b0}})}};
			end
			case (r_state_al0)
			R_IDLE:    if (ar_fire_b[0]) begin r_addr[7:0] <= s_araddr[7:0]; r_reg_raddr[3:0] <= {s_araddr[3], s_araddr[2] ? 3'b100 : 3'b000}; end
			R_WAIT_LO: r_reg_raddr[3:0] <= {r_addr[3], 3'b100};
			default: ;
			endcase
			if (r_valid_sl[0] && s_rready && !r_last_q_sl[0])
				r_reg_raddr[3:0] <= {r_addr[3], r_addr[2] ? 3'b100 : 3'b000};

			case (r_state_al1)
			R_IDLE:    if (ar_fire_b[7]) r_addr[ADDR_BITS-1:8] <= s_araddr[ADDR_BITS-1:8];
			default: ;
			endcase
			case (r_state_al2)
			R_IDLE:    if (ar_fire_b[8]) r_reg_raddr[7:4] <= s_araddr[7:4];
			R_WAIT_LO: r_reg_raddr[7:4] <= r_addr[7:4];
			default: ;
			endcase
			if (r_valid_sl[1] && s_rready && !r_last_q_sl[1])
				r_reg_raddr[7:4] <= r_addr[7:4];

			case (r_state_ah0)
			R_IDLE:    if (ar_fire_b[3]) r_reg_raddr[11:8] <= s_araddr[11:8];
			R_WAIT_LO: r_reg_raddr[11:8] <= r_addr[11:8];
			default: ;
			endcase
			if (r_valid_sl[2] && s_rready && !r_last_q_sl[2])
				r_reg_raddr[11:8] <= r_addr[11:8];

			case (r_state_ah1)
			R_IDLE:    if (ar_fire_b[4]) r_reg_raddr[ADDR_BITS-1:12] <= s_araddr[ADDR_BITS-1:12];
			R_WAIT_LO: r_reg_raddr[ADDR_BITS-1:12] <= r_addr[ADDR_BITS-1:12];
			default: ;
			endcase
			if (r_valid_sl[3] && s_rready && !r_last_q_sl[3])
				r_reg_raddr[ADDR_BITS-1:12] <= r_addr[ADDR_BITS-1:12];

			begin : b_rstate_rep
				integer k;
				reg [2:0] nxt_rstate_a, nxt_rstate_a2, nxt_rstate_b, nxt_rstate_b2, nxt_rstate_c;
				case (r_state_ctl)
				R_IDLE:        nxt_rstate_a = ar_fire_b[5] ? (s_araddr[2] ? R_WAIT_HI : R_WAIT_LO) : R_IDLE;
				R_WAIT_HI:     nxt_rstate_a = R_FETCH_HI;
				R_FETCH_HI:    nxt_rstate_a = R_IDLE;
				R_WAIT_LO:     nxt_rstate_a = R_FETCH_LO;
				R_FETCH_LO:    nxt_rstate_a = R_FETCH_LO_HI;
				R_FETCH_LO_HI: nxt_rstate_a = R_IDLE;
				default:       nxt_rstate_a = R_IDLE;
				endcase
				if (r_valid_sl[4] && s_rready && !r_last_q_sl[4])
					nxt_rstate_a = r_addr[2] ? R_WAIT_HI : R_WAIT_LO;
				case (r_state_id)
				R_IDLE:        nxt_rstate_a2 = ar_fire_b[2] ? (s_araddr[2] ? R_WAIT_HI : R_WAIT_LO) : R_IDLE;
				R_WAIT_HI:     nxt_rstate_a2 = R_FETCH_HI;
				R_FETCH_HI:    nxt_rstate_a2 = R_IDLE;
				R_WAIT_LO:     nxt_rstate_a2 = R_FETCH_LO;
				R_FETCH_LO:    nxt_rstate_a2 = R_FETCH_LO_HI;
				R_FETCH_LO_HI: nxt_rstate_a2 = R_IDLE;
				default:       nxt_rstate_a2 = R_IDLE;
				endcase
				if (r_valid_sl[5] && s_rready && !r_last_q_sl[5])
					nxt_rstate_a2 = r_addr[2] ? R_WAIT_HI : R_WAIT_LO;
				case (r_state_d[8])
				R_IDLE:        nxt_rstate_b = ar_fire_b[0] ? (s_araddr[2] ? R_WAIT_HI : R_WAIT_LO) : R_IDLE;
				R_WAIT_HI:     nxt_rstate_b = R_FETCH_HI;
				R_FETCH_HI:    nxt_rstate_b = R_IDLE;
				R_WAIT_LO:     nxt_rstate_b = R_FETCH_LO;
				R_FETCH_LO:    nxt_rstate_b = R_FETCH_LO_HI;
				R_FETCH_LO_HI: nxt_rstate_b = R_IDLE;
				default:       nxt_rstate_b = R_IDLE;
				endcase
				if (r_valid_sl[2] && s_rready && !r_last_q_sl[2])
					nxt_rstate_b = r_addr[2] ? R_WAIT_HI : R_WAIT_LO;
				case (r_state_d[9])
				R_IDLE:        nxt_rstate_b2 = ar_fire_b[3] ? (s_araddr[2] ? R_WAIT_HI : R_WAIT_LO) : R_IDLE;
				R_WAIT_HI:     nxt_rstate_b2 = R_FETCH_HI;
				R_FETCH_HI:    nxt_rstate_b2 = R_IDLE;
				R_WAIT_LO:     nxt_rstate_b2 = R_FETCH_LO;
				R_FETCH_LO:    nxt_rstate_b2 = R_FETCH_LO_HI;
				R_FETCH_LO_HI: nxt_rstate_b2 = R_IDLE;
				default:       nxt_rstate_b2 = R_IDLE;
				endcase
				if (r_valid_sl[6] && s_rready && !r_last_q_sl[6])
					nxt_rstate_b2 = r_addr[2] ? R_WAIT_HI : R_WAIT_LO;
				case (r_state_l[0])
				R_IDLE:        nxt_rstate_c = ar_fire_b[1] ? (s_araddr[2] ? R_WAIT_HI : R_WAIT_LO) : R_IDLE;
				R_WAIT_HI:     nxt_rstate_c = R_FETCH_HI;
				R_FETCH_HI:    nxt_rstate_c = R_IDLE;
				R_WAIT_LO:     nxt_rstate_c = R_FETCH_LO;
				R_FETCH_LO:    nxt_rstate_c = R_FETCH_LO_HI;
				R_FETCH_LO_HI: nxt_rstate_c = R_IDLE;
				default:       nxt_rstate_c = R_IDLE;
				endcase
				if (r_valid_sl[3] && s_rready && !r_last_q_sl[3])
					nxt_rstate_c = r_addr[2] ? R_WAIT_HI : R_WAIT_LO;
				r_state_ctl <= nxt_rstate_a;
				r_state_al0 <= nxt_rstate_a;
				r_state_al1 <= nxt_rstate_a;
				r_state_al2 <= nxt_rstate_a;
				r_state_ah0 <= nxt_rstate_a2;
				r_state_ah1 <= nxt_rstate_a2;
				r_state_id  <= nxt_rstate_a2;
				r_state_lb  <= nxt_rstate_a2;
				for (k = 0; k < 4; k = k + 1) r_state_d[k] <= nxt_rstate_b;
				r_state_d[8] <= nxt_rstate_b;
				for (k = 4; k < 8; k = k + 1) r_state_d[k] <= nxt_rstate_b2;
				r_state_d[9] <= nxt_rstate_b2;
				for (k = 0; k < 4; k = k + 1) r_state_l[k] <= nxt_rstate_c;
			end
`endif
		end
	end

	wire unused_ok = &{1'b0, aw_addr[2:0], r_addr[1:0]};
endmodule

`default_nettype wire
