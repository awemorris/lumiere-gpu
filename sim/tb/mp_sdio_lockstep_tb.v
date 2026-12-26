/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * sim-sources: rtl/soc/mp1/sdio/mp_sdio_crc.v rtl/soc/mp1/sdio/mp_sdio.v sim/tb/mp_sdio_ref.v
 *
 * Cycle-exact lockstep testbench comparing modified mp_sdio (1-stage input FFs
 * + delayed sample strobe) against unmodified reference mp_sdio_ref across
 * CLKDIV 1..3 x RX_SAMPLE_FALL 0/1.
 *
 * Allowed pin deltas (strictly checked; any other 1-cycle pin difference fails):
 *   (a) CLKDIV=1, RX_SAMPLE_FALL=0 write: N_wr extends from 2 to 3 SD clocks
 *       (+4 host clocks shift starting at write data start bit).
 *   (b) RX_SAMPLE_FALL=1 RX FIFO-full clock-stretch resume: sd_clk resume may
 *       shift by 1 host clock.
 *
 * Covers:
 *   - CLKDIV=0 write -> readback 1, byte-wise CLKDIV write preservation,
 *     and effective sd_clk period == CLKDIV=1
 *   - 1-bit and 4-bit Read/Write (48-bit R1 & 136-bit R2 responses, CRC7, CRC16)
 *   - RX FIFO-full stall & resume (2x 512B multi-block read)
 *   - CMD response timeout, DAT read timeout, write CRC status timeout
 *   - CMD CRC7 error, DAT read CRC16 error
 *   - Write CRC NAK (3'b101) + card busy wait + R1b busy wait
 *   - Mid-operation SW_RESET (while sd_clk HIGH) + clean retry
 */

`timescale 1ns / 1ps

module mp_sdio_card_model (
	input  wire       sd_clk,
	input  wire       sd_cmd_o,
	input  wire       sd_cmd_oe,
	output reg        sd_cmd_i,
	input  wire [3:0] sd_dat_o,
	input  wire       sd_dat_oe,
	output reg  [3:0] sd_dat_i,

	/* Test configuration (sampled before command start) */
	input  wire       cfg_bus4,
	input  wire [2:0] cfg_resp_mode, /* 0=none, 1=R1_48, 2=R2_136, 3=R1_bad_crc, 4=no_resp(timeout) */
	input  wire [31:0] cfg_resp_payload,
	input  wire       cfg_r1b_busy,
	input  wire [2:0] cfg_dat_mode,  /* 0=none, 1=RD_OK, 2=RD_BAD_CRC, 3=RD_TIMEOUT, 4=WR_OK, 5=WR_NAK, 6=WR_NO_TOKEN */
	input  wire [11:0] cfg_blksize,
	input  wire [15:0] cfg_blkcnt,
	input  wire [31:0] cfg_seed,
	input  wire       cfg_reset,

	/* Captured write verification */
	output reg        wr_crc_ok,
	output reg [31:0] wr_checksum,
	output reg [15:0] wr_blk_seen
);
	function [6:0] crc7_step;
		input [6:0] c;
		input       b;
		reg         fb;
		begin
			fb = c[6] ^ b;
			crc7_step = {c[5:3], c[2] ^ fb, c[1:0], fb};
		end
	endfunction

	function [15:0] crc16_step;
		input [15:0] c;
		input        b;
		reg          fb;
		begin
			fb = c[15] ^ b;
			crc16_step = {c[14:12], c[11] ^ fb, c[10:5], c[4] ^ fb, c[3:0], fb};
		end
	endfunction

	function [7:0] pat_byte;
		input [31:0] seed;
		input [15:0] blk;
		input [11:0] bidx;
		begin
			pat_byte = (seed[7:0] ^ {blk[3:0], 4'h5}) + bidx[7:0] + {4'd0, bidx[11:8]};
		end
	endfunction

	/* CMD receiver & responder */
	localparam [2:0] CS_IDLE   = 3'd0;
	localparam [2:0] CS_RX_CMD = 3'd1;
	localparam [2:0] CS_NCR    = 3'd2;
	localparam [2:0] CS_TX_RSP = 3'd3;
	localparam [2:0] CS_R1B    = 3'd4;

	reg [2:0]   c_st;
	reg [7:0]   c_cnt;
	reg [135:0] c_rsp;
	reg [7:0]   c_rsp_len;
	reg [5:0]   c_idx;
	reg [47:0]  c_rx;
	reg         cmd_done_trig;

	/* DAT responder */
	localparam [3:0] DS_IDLE     = 4'd0;
	localparam [3:0] DS_RD_WAIT  = 4'd1;
	localparam [3:0] DS_RD_START = 4'd2;
	localparam [3:0] DS_RD_DATA  = 4'd3;
	localparam [3:0] DS_RD_CRC   = 4'd4;
	localparam [3:0] DS_RD_STOP  = 4'd5;
	localparam [3:0] DS_WR_WAIT  = 4'd6;
	localparam [3:0] DS_WR_DATA  = 4'd7;
	localparam [3:0] DS_WR_CRC   = 4'd8;
	localparam [3:0] DS_WR_STOP  = 4'd9;
	localparam [3:0] DS_WR_TOK   = 4'd10;
	localparam [3:0] DS_WR_BUSY  = 4'd11;

	reg [3:0]  d_st;
	reg [15:0] d_blk;
	reg [11:0] d_bidx;
	reg [2:0]  d_step;
	reg [7:0]  d_cnt;
	reg [7:0]  d_cur_byte;
	reg [15:0] d_c0, d_c1, d_c2, d_c3;
	reg [15:0] d_r0, d_r1, d_r2, d_r3;
	reg [7:0]  d_wr_byte;
	reg [4:0]  d_tok;
	reg        d_start_seen;

	integer k;
	reg [6:0] tmp_c7;
	reg [3:0] nib;
	reg       bit0;

	always @(posedge cfg_reset) begin
		sd_cmd_i      <= 1'b1;
		sd_dat_i      <= 4'hF;
		c_st          <= CS_IDLE;
		c_cnt         <= 8'd0;
		cmd_done_trig <= 1'b0;
		d_st          <= DS_IDLE;
		d_blk         <= 16'd0;
		wr_crc_ok     <= 1'b1;
		wr_checksum   <= 32'd0;
		wr_blk_seen   <= 16'd0;
		d_start_seen  <= 1'b0;
	end

	/* Sample host CMD/DAT on rising edge of sd_clk */
	always @(posedge sd_clk) begin
		if (!cfg_reset) begin
			case (c_st)
				CS_IDLE: begin
					if (sd_cmd_oe && !sd_cmd_o) begin
						c_rx  <= {47'd0, 1'b0};
						c_cnt <= 8'd1;
						c_st  <= CS_RX_CMD;
					end
				end
				CS_RX_CMD: begin
					c_rx <= {c_rx[46:0], sd_cmd_o};
					if (c_cnt == 8'd47) begin
						c_idx         <= c_rx[44:39];
						cmd_done_trig <= 1'b1;
						if (cfg_resp_mode == 3'd0 || cfg_resp_mode == 3'd4) begin
							c_st <= CS_IDLE;
						end else begin
							/* Build response with valid (or corrupted) CRC7 */
							if (cfg_resp_mode == 3'd2) begin
								c_rsp[135:128] = 8'b0011_1111;
								c_rsp[127:8]   = {cfg_resp_payload, ~cfg_resp_payload,
								                  cfg_resp_payload ^ 32'hA5A5_5A5A,
								                  cfg_resp_payload[23:0]};
								tmp_c7 = 7'd0;
								for (k = 127; k >= 8; k = k - 1)
									tmp_c7 = crc7_step(tmp_c7, c_rsp[k]);
								c_rsp[7:0] = {tmp_c7, 1'b1};
								c_rsp_len  = 8'd136;
							end else begin
								c_rsp = 136'd0;
								c_rsp[135:128] = {2'b00, c_rx[44:39]};
								c_rsp[127:96]  = cfg_resp_payload;
								tmp_c7 = 7'd0;
								for (k = 135; k >= 96; k = k - 1)
									tmp_c7 = crc7_step(tmp_c7, c_rsp[k]);
								if (cfg_resp_mode == 3'd3)
									tmp_c7 = tmp_c7 ^ 7'h55;
								c_rsp[95:88] = {tmp_c7, 1'b1};
								c_rsp_len    = 8'd48;
							end
							c_cnt <= 8'd2; /* Ncr = 2 SD clocks */
							c_st  <= CS_NCR;
						end
					end else begin
						c_cnt <= c_cnt + 8'd1;
					end
				end
				default: ;
			endcase

			/* Write data capture on rising edge of sd_clk */
			case (d_st)
				DS_WR_WAIT: begin
					if (sd_dat_oe && (cfg_bus4 ? (sd_dat_o == 4'h0) : (sd_dat_o[0] == 1'b0))) begin
						d_bidx    <= 12'd0;
						d_step    <= 3'd0;
						d_c0      <= 16'd0;
						d_c1      <= 16'd0;
						d_c2      <= 16'd0;
						d_c3      <= 16'd0;
						d_wr_byte <= 8'd0;
						d_st      <= DS_WR_DATA;
					end
				end
				DS_WR_DATA: begin
					if (cfg_bus4) begin
						d_c0 <= crc16_step(d_c0, sd_dat_o[0]);
						d_c1 <= crc16_step(d_c1, sd_dat_o[1]);
						d_c2 <= crc16_step(d_c2, sd_dat_o[2]);
						d_c3 <= crc16_step(d_c3, sd_dat_o[3]);
						if (d_step == 3'd0) begin
							d_wr_byte[7:4] <= sd_dat_o;
							d_step         <= 3'd1;
						end else begin
							wr_checksum <= wr_checksum + {24'd0, d_wr_byte[7:4], sd_dat_o};
							d_step      <= 3'd0;
							if (d_bidx + 12'd1 >= cfg_blksize) begin
								d_cnt <= 8'd0;
								d_r0  <= 16'd0; d_r1 <= 16'd0; d_r2 <= 16'd0; d_r3 <= 16'd0;
								d_st  <= DS_WR_CRC;
							end else begin
								d_bidx <= d_bidx + 12'd1;
							end
						end
					end else begin
						d_c0      <= crc16_step(d_c0, sd_dat_o[0]);
						d_wr_byte <= {d_wr_byte[6:0], sd_dat_o[0]};
						if (d_step == 3'd7) begin
							wr_checksum <= wr_checksum + {24'd0, d_wr_byte[6:0], sd_dat_o[0]};
							d_step      <= 3'd0;
							if (d_bidx + 12'd1 >= cfg_blksize) begin
								d_cnt <= 8'd0;
								d_r0  <= 16'd0; d_r1 <= 16'd0; d_r2 <= 16'd0; d_r3 <= 16'd0;
								d_st  <= DS_WR_CRC;
							end else begin
								d_bidx <= d_bidx + 12'd1;
							end
						end else begin
							d_step <= d_step + 3'd1;
						end
					end
				end
				DS_WR_CRC: begin
					d_r0 <= {d_r0[14:0], sd_dat_o[0]};
					d_r1 <= {d_r1[14:0], sd_dat_o[1]};
					d_r2 <= {d_r2[14:0], sd_dat_o[2]};
					d_r3 <= {d_r3[14:0], sd_dat_o[3]};
					if (d_cnt == 8'd15) begin
						d_st <= DS_WR_STOP;
					end else begin
						d_cnt <= d_cnt + 8'd1;
					end
				end
				DS_WR_STOP: begin
					if (cfg_bus4) begin
						if (d_r0 != d_c0 || d_r1 != d_c1 || d_r2 != d_c2 || d_r3 != d_c3 || sd_dat_o != 4'hF)
							wr_crc_ok <= 1'b0;
					end else begin
						if (d_r0 != d_c0 || !sd_dat_o[0])
							wr_crc_ok <= 1'b0;
					end
					wr_blk_seen <= wr_blk_seen + 16'd1;
					if (cfg_dat_mode == 3'd6) begin
						d_st <= DS_IDLE; /* no status token -> trigger timeout */
					end else begin
						/* Token {start=0, status[2:0], end=1}: 0_010_1 (OK) or 0_101_1 (NAK) */
						d_tok <= (cfg_dat_mode == 3'd5) ? 5'b01011 : 5'b00101;
						d_cnt <= 8'd0;
						d_st  <= DS_WR_TOK;
					end
				end
				default: ;
			endcase
		end
	end

	/* Drive card outputs on falling edge of sd_clk (SD Default Speed spec) */
	always @(negedge sd_clk) begin
		if (!cfg_reset) begin
			/* Arm DAT sub-FSM when CMD finishes */
			if (cmd_done_trig) begin
				cmd_done_trig <= 1'b0;
				if (cfg_dat_mode == 3'd1 || cfg_dat_mode == 3'd2) begin
					d_blk <= 16'd0;
					d_cnt <= 8'd3; /* Nac = 3 SD clocks */
					d_st  <= DS_RD_WAIT;
				end else if (cfg_dat_mode == 3'd4 || cfg_dat_mode == 3'd5 || cfg_dat_mode == 3'd6) begin
					d_blk <= 16'd0;
					d_st  <= DS_WR_WAIT;
				end
			end

			/* CMD response driving */
			case (c_st)
				CS_NCR: begin
					sd_cmd_i <= 1'b1;
					if (c_cnt <= 8'd1) begin
						c_cnt <= 8'd0;
						c_st  <= CS_TX_RSP;
					end else begin
						c_cnt <= c_cnt - 8'd1;
					end
				end
				CS_TX_RSP: begin
					sd_cmd_i <= c_rsp[135 - c_cnt];
					if (c_cnt + 8'd1 >= c_rsp_len) begin
						if (cfg_r1b_busy) begin
							c_cnt <= 8'd4; /* 4 SD clocks of DAT0 busy */
							c_st  <= CS_R1B;
						end else begin
							c_st <= CS_IDLE;
						end
					end else begin
						c_cnt <= c_cnt + 8'd1;
					end
				end
				CS_R1B: begin
					sd_cmd_i <= 1'b1;
					if (c_cnt > 8'd0) begin
						sd_dat_i <= 4'b1110;
						c_cnt    <= c_cnt - 8'd1;
					end else begin
						sd_dat_i <= 4'hF;
						c_st     <= CS_IDLE;
					end
				end
				default: sd_cmd_i <= 1'b1;
			endcase

			/* DAT read / write-token driving */
			case (d_st)
				DS_RD_WAIT: begin
					sd_dat_i <= 4'hF;
					if (d_cnt <= 8'd1)
						d_st <= DS_RD_START;
					else
						d_cnt <= d_cnt - 8'd1;
				end
				DS_RD_START: begin
					sd_dat_i   <= cfg_bus4 ? 4'h0 : 4'b1110;
					d_bidx     <= 12'd0;
					d_step     <= 3'd0;
					d_cur_byte <= pat_byte(cfg_seed, d_blk, 12'd0);
					d_c0       <= 16'd0; d_c1 <= 16'd0; d_c2 <= 16'd0; d_c3 <= 16'd0;
					d_st       <= DS_RD_DATA;
				end
				DS_RD_DATA: begin
					if (cfg_bus4) begin
						nib      = (d_step == 3'd0) ? d_cur_byte[7:4] : d_cur_byte[3:0];
						sd_dat_i <= nib;
						d_c0     <= crc16_step(d_c0, nib[0]);
						d_c1     <= crc16_step(d_c1, nib[1]);
						d_c2     <= crc16_step(d_c2, nib[2]);
						d_c3     <= crc16_step(d_c3, nib[3]);
						if (d_step == 3'd0) begin
							d_step <= 3'd1;
						end else begin
							d_step <= 3'd0;
							if (d_bidx + 12'd1 >= cfg_blksize) begin
								d_cnt <= 8'd15;
								d_st  <= DS_RD_CRC;
							end else begin
								d_bidx     <= d_bidx + 12'd1;
								d_cur_byte <= pat_byte(cfg_seed, d_blk, d_bidx + 12'd1);
							end
						end
					end else begin
						bit0     = d_cur_byte[7 - d_step];
						sd_dat_i <= {3'b111, bit0};
						d_c0     <= crc16_step(d_c0, bit0);
						if (d_step == 3'd7) begin
							d_step <= 3'd0;
							if (d_bidx + 12'd1 >= cfg_blksize) begin
								d_cnt <= 8'd15;
								d_st  <= DS_RD_CRC;
							end else begin
								d_bidx     <= d_bidx + 12'd1;
								d_cur_byte <= pat_byte(cfg_seed, d_blk, d_bidx + 12'd1);
							end
						end else begin
							d_step <= d_step + 3'd1;
						end
					end
				end
				DS_RD_CRC: begin
					if (cfg_bus4) begin
						sd_dat_i <= {d_c3[d_cnt], d_c2[d_cnt], d_c1[d_cnt],
						             d_c0[d_cnt] ^ ((cfg_dat_mode == 3'd2 && d_cnt == 8'd0) ? 1'b1 : 1'b0)};
					end else begin
						sd_dat_i <= {3'b111, d_c0[d_cnt] ^ ((cfg_dat_mode == 3'd2 && d_cnt == 8'd0) ? 1'b1 : 1'b0)};
					end
					if (d_cnt == 8'd0)
						d_st <= DS_RD_STOP;
					else
						d_cnt <= d_cnt - 8'd1;
				end
				DS_RD_STOP: begin
					sd_dat_i <= 4'hF;
					if (d_blk + 16'd1 < cfg_blkcnt) begin
						d_blk <= d_blk + 16'd1;
						d_cnt <= 8'd3;
						d_st  <= DS_RD_WAIT;
					end else begin
						d_st <= DS_IDLE;
					end
				end
				DS_WR_TOK: begin
					if (!sd_dat_oe) begin
						sd_dat_i <= {3'b111, d_tok[4 - d_cnt]};
						if (d_cnt == 8'd4) begin
							d_cnt <= 8'd4; /* 4 SD clocks busy */
							d_st  <= DS_WR_BUSY;
						end else begin
							d_cnt <= d_cnt + 8'd1;
						end
					end else begin
						sd_dat_i <= 4'hF;
					end
				end
				DS_WR_BUSY: begin
					if (d_cnt > 8'd0) begin
						sd_dat_i <= 4'b1110;
						d_cnt    <= d_cnt - 8'd1;
					end else begin
						sd_dat_i <= 4'hF;
						if (cfg_dat_mode == 3'd4 && (d_blk + 16'd1 < cfg_blkcnt)) begin
							d_blk <= d_blk + 16'd1;
							d_st  <= DS_WR_WAIT;
						end else begin
							d_st <= DS_IDLE;
						end
					end
				end
				default: begin
					if (c_st != CS_R1B)
						sd_dat_i <= 4'hF;
				end
			endcase
		end
	end
endmodule

module mp_sdio_lockstep_tb;
	reg clk = 1'b0;
	always #5 clk = ~clk; /* 100 MHz periph_clk */

	reg         rst_n = 1'b0;
	reg  [15:0] awaddr  = 16'd0;
	reg         awvalid = 1'b0;
	reg  [31:0] wdata   = 32'd0;
	reg  [3:0]  wstrb   = 4'hF;
	reg         wvalid  = 1'b0;
	reg         bready  = 1'b1;
	reg  [15:0] araddr  = 16'd0;
	reg         arvalid = 1'b0;
	reg         rready  = 1'b1;

	wire        dut_awready, dut_wready, dut_bvalid, dut_arready, dut_rvalid;
	wire [1:0]  dut_bresp, dut_rresp;
	wire [31:0] dut_rdata;
	wire        dut_sd_clk, dut_sd_cmd_o, dut_sd_cmd_oe, dut_sd_dat_oe, dut_irq;
	wire [3:0]  dut_sd_dat_o;
	wire        dut_sd_cmd_i;
	wire [3:0]  dut_sd_dat_i_card;
	reg         busy_ovr_en  = 1'b0;
	reg         busy_ovr_val = 1'b1;
	wire [3:0]  dut_sd_dat_i = busy_ovr_en ? {3'b111, busy_ovr_val} : dut_sd_dat_i_card;

	wire        ref_awready, ref_wready, ref_bvalid, ref_arready, ref_rvalid;
	wire [1:0]  ref_bresp, ref_rresp;
	wire [31:0] ref_rdata;
	wire        ref_sd_clk, ref_sd_cmd_o, ref_sd_cmd_oe, ref_sd_dat_oe, ref_irq;
	wire [3:0]  ref_sd_dat_o;
	wire        ref_sd_cmd_i;
	wire [3:0]  ref_sd_dat_i_card;
	wire [3:0]  ref_sd_dat_i = busy_ovr_en ? {3'b111, busy_ovr_val} : ref_sd_dat_i_card;

	mp_sdio #(
		.DEFAULT_CLKDIV (16'd1),
		.DEFAULT_TIMEOUT(32'd2000)
	) u_dut (
		.clk          (clk),
		.rst_n        (rst_n),
		.s_axi_awaddr (awaddr),
		.s_axi_awprot (3'd0),
		.s_axi_awvalid(awvalid),
		.s_axi_awready(dut_awready),
		.s_axi_wdata  (wdata),
		.s_axi_wstrb  (wstrb),
		.s_axi_wvalid (wvalid),
		.s_axi_wready (dut_wready),
		.s_axi_bresp  (dut_bresp),
		.s_axi_bvalid (dut_bvalid),
		.s_axi_bready (bready),
		.s_axi_araddr (araddr),
		.s_axi_arprot (3'd0),
		.s_axi_arvalid(arvalid),
		.s_axi_arready(dut_arready),
		.s_axi_rdata  (dut_rdata),
		.s_axi_rresp  (dut_rresp),
		.s_axi_rvalid (dut_rvalid),
		.s_axi_rready (rready),
		.sd_clk_o     (dut_sd_clk),
		.sd_cmd_i     (dut_sd_cmd_i),
		.sd_cmd_o     (dut_sd_cmd_o),
		.sd_cmd_oe    (dut_sd_cmd_oe),
		.sd_dat_i     (dut_sd_dat_i),
		.sd_dat_o     (dut_sd_dat_o),
		.sd_dat_oe    (dut_sd_dat_oe),
		.irq_o        (dut_irq)
	);

	mp_sdio_ref #(
		.DEFAULT_CLKDIV (16'd1),
		.DEFAULT_TIMEOUT(32'd2000)
	) u_ref (
		.clk          (clk),
		.rst_n        (rst_n),
		.s_axi_awaddr (awaddr),
		.s_axi_awprot (3'd0),
		.s_axi_awvalid(awvalid),
		.s_axi_awready(ref_awready),
		.s_axi_wdata  (wdata),
		.s_axi_wstrb  (wstrb),
		.s_axi_wvalid (wvalid),
		.s_axi_wready (ref_wready),
		.s_axi_bresp  (ref_bresp),
		.s_axi_bvalid (ref_bvalid),
		.s_axi_bready (bready),
		.s_axi_araddr (araddr),
		.s_axi_arprot (3'd0),
		.s_axi_arvalid(arvalid),
		.s_axi_arready(ref_arready),
		.s_axi_rdata  (ref_rdata),
		.s_axi_rresp  (ref_rresp),
		.s_axi_rvalid (ref_rvalid),
		.s_axi_rready (rready),
		.sd_clk_o     (ref_sd_clk),
		.sd_cmd_i     (ref_sd_cmd_i),
		.sd_cmd_o     (ref_sd_cmd_o),
		.sd_cmd_oe    (ref_sd_cmd_oe),
		.sd_dat_i     (ref_sd_dat_i),
		.sd_dat_o     (ref_sd_dat_o),
		.sd_dat_oe    (ref_sd_dat_oe),
		.irq_o        (ref_irq)
	);

	reg        cfg_bus4         = 1'b1;
	reg [2:0]  cfg_resp_mode    = 3'd0;
	reg [31:0] cfg_resp_payload = 32'd0;
	reg        cfg_r1b_busy     = 1'b0;
	reg [2:0]  cfg_dat_mode     = 3'd0;
	reg [11:0] cfg_blksize      = 12'd64;
	reg [15:0] cfg_blkcnt       = 16'd1;
	reg [31:0] cfg_seed         = 32'h1234_5678;
	reg        cfg_reset        = 1'b1;

	wire        dut_wr_crc_ok, ref_wr_crc_ok;
	wire [31:0] dut_wr_csum, ref_wr_csum;
	wire [15:0] dut_wr_blks, ref_wr_blks;

	mp_sdio_card_model u_card_dut (
		.sd_clk          (dut_sd_clk),
		.sd_cmd_o        (dut_sd_cmd_o),
		.sd_cmd_oe       (dut_sd_cmd_oe),
		.sd_cmd_i        (dut_sd_cmd_i),
		.sd_dat_o        (dut_sd_dat_o),
		.sd_dat_oe       (dut_sd_dat_oe),
		.sd_dat_i        (dut_sd_dat_i_card),
		.cfg_bus4        (cfg_bus4),
		.cfg_resp_mode   (cfg_resp_mode),
		.cfg_resp_payload(cfg_resp_payload),
		.cfg_r1b_busy    (cfg_r1b_busy),
		.cfg_dat_mode    (cfg_dat_mode),
		.cfg_blksize     (cfg_blksize),
		.cfg_blkcnt      (cfg_blkcnt),
		.cfg_seed        (cfg_seed),
		.cfg_reset       (cfg_reset),
		.wr_crc_ok       (dut_wr_crc_ok),
		.wr_checksum     (dut_wr_csum),
		.wr_blk_seen     (dut_wr_blks)
	);

	mp_sdio_card_model u_card_ref (
		.sd_clk          (ref_sd_clk),
		.sd_cmd_o        (ref_sd_cmd_o),
		.sd_cmd_oe       (ref_sd_cmd_oe),
		.sd_cmd_i        (ref_sd_cmd_i),
		.sd_dat_o        (ref_sd_dat_o),
		.sd_dat_oe       (ref_sd_dat_oe),
		.sd_dat_i        (ref_sd_dat_i_card),
		.cfg_bus4        (cfg_bus4),
		.cfg_resp_mode   (cfg_resp_mode),
		.cfg_resp_payload(cfg_resp_payload),
		.cfg_r1b_busy    (cfg_r1b_busy),
		.cfg_dat_mode    (cfg_dat_mode),
		.cfg_blksize     (cfg_blksize),
		.cfg_blkcnt      (cfg_blkcnt),
		.cfg_seed        (cfg_seed),
		.cfg_reset       (cfg_reset),
		.wr_crc_ok       (ref_wr_crc_ok),
		.wr_checksum     (ref_wr_csum),
		.wr_blk_seen     (ref_wr_blks)
	);

	localparam [15:0] REG_CTRL     = 16'h0000;
	localparam [15:0] REG_CLKDIV   = 16'h0004;
	localparam [15:0] REG_CMD      = 16'h0008;
	localparam [15:0] REG_ARG      = 16'h000C;
	localparam [15:0] REG_BLKSIZE  = 16'h0010;
	localparam [15:0] REG_BLKCNT   = 16'h0014;
	localparam [15:0] REG_STATUS   = 16'h0018;
	localparam [15:0] REG_IRQ_STAT = 16'h001C;
	localparam [15:0] REG_IRQ_EN   = 16'h0020;
	localparam [15:0] REG_RESP0    = 16'h0024;
	localparam [15:0] REG_RESP1    = 16'h0028;
	localparam [15:0] REG_RESP2    = 16'h002C;
	localparam [15:0] REG_RESP3    = 16'h0030;
	localparam [15:0] REG_DATA     = 16'h0034;
	localparam [15:0] REG_TIMEOUT  = 16'h0038;

	/* Pin trace buffer (up to 65536 host cycles per test):
	 *   bits [11:1] = SD physical pins {sd_clk_o, sd_cmd_o, sd_cmd_oe, sd_dat_o[3:0], sd_dat_oe}
	 *   bit  [0]    = irq_o (asserts exactly +1 host clock after ref due to sd_sample_d1) */
	localparam integer TR_MAX = 65536;
	reg [11:0] tr_dut [0:TR_MAX-1];
	reg [11:0] tr_ref [0:TR_MAX-1];
	reg        tr_en  = 1'b0;
	integer    tr_len = 0;
	integer    errors = 0;

	wire [11:0] pin_dut = {dut_sd_clk, dut_sd_cmd_o, dut_sd_cmd_oe, dut_sd_dat_o, dut_sd_dat_oe, dut_irq};
	wire [11:0] pin_ref = {ref_sd_clk, ref_sd_cmd_o, ref_sd_cmd_oe, ref_sd_dat_o, ref_sd_dat_oe, ref_irq};

	always @(posedge clk) begin
		if (tr_en && tr_len < TR_MAX) begin
			tr_dut[tr_len] <= pin_dut;
			tr_ref[tr_len] <= pin_ref;
			tr_len         <= tr_len + 1;
		end
	end

	initial begin
		#80_000_000;
		$display("FAIL mp_sdio_lockstep: watchdog timeout");
		$finish;
	end

	task axi_wr_strb;
		input [15:0] addr;
		input [31:0] data;
		input [3:0]  strb;
		begin
			@(negedge clk);
			awaddr  = addr;
			awvalid = 1'b1;
			wdata   = data;
			wstrb   = strb;
			wvalid  = 1'b1;
			while (!(dut_awready && dut_wready && ref_awready && ref_wready)) @(negedge clk);
			@(posedge clk);
			@(negedge clk);
			awvalid = 1'b0;
			wvalid  = 1'b0;
			while (!(dut_bvalid && ref_bvalid)) @(negedge clk);
			@(posedge clk);
		end
	endtask

	task axi_wr;
		input [15:0] addr;
		input [31:0] data;
		begin
			axi_wr_strb(addr, data, 4'hF);
		end
	endtask

	task axi_rd_both;
		input  [15:0] addr;
		output [31:0] d_out;
		output [31:0] r_out;
		begin
			@(negedge clk);
			araddr  = addr;
			arvalid = 1'b1;
			while (!(dut_arready && ref_arready)) @(negedge clk);
			@(posedge clk);
			@(negedge clk);
			arvalid = 1'b0;
			while (!(dut_rvalid && ref_rvalid)) @(negedge clk);
			d_out = dut_rdata;
			r_out = ref_rdata;
			@(posedge clk);
		end
	endtask

	task reset_cards;
		begin
			cfg_reset = 1'b1;
			repeat (2) @(posedge clk);
			cfg_reset = 1'b0;
		end
	endtask

	task wait_both_idle;
		reg [31:0] ds, rs;
		integer g;
		begin
			g = 0;
			axi_rd_both(REG_STATUS, ds, rs);
			while (((ds[0] || ds[1] || ds[14]) || (rs[0] || rs[1] || rs[14])) && g < 30000) begin
				axi_rd_both(REG_STATUS, ds, rs);
				g = g + 1;
			end
			if (g >= 30000) begin
				$display("FAIL mp_sdio_lockstep: wait_both_idle timeout dut_st=%08h ref_st=%08h", ds, rs);
				errors = errors + 1;
			end
		end
	endtask

	/* Trace verifier:
	 *   mode 0: strict 0-cycle lockstep on ALL 11 SD pins [11:1] for every cycle,
	 *           and irq_o [0] matches with exact +1 host clock latency (sd_sample_d1).
	 *   mode 1: Delta (a) CLKDIV=1 & FALL=0 write: each write block's N_wr extends
	 *           from 2 to 3 SD clocks (+4 host clocks per sd_dat_oe rising edge).
	 *           Strict 0-cycle lockstep before block 0; exact +4*k shift on SD pins
	 *           for block k (k=1,2,...).
	 *   mode 2: Delta (b) FALL=1 RX FIFO-full resume: 0-cycle lockstep on SD pins
	 *           until resume, then constant shift of 0 or +1 host clock on SD pins.
	 */
	task check_trace;
		input integer mode;
		input [127:0] tag;
		integer i, split_idx, shift, bad, blk_shift, ref_rise, dut_rise;
		integer ref_irq_rise, dut_irq_rise;
		begin
			repeat (4) @(posedge clk);
			tr_en = 1'b0;
			bad = 0;
			if (mode == 0) begin
				for (i = 0; i < tr_len; i = i + 1) begin
					if (tr_dut[i][11:1] !== tr_ref[i][11:1]) begin
						if (bad < 5)
							$display("FAIL [%0s] SD-pin cyc=%0d dut=%03h ref=%03h",
								tag, i, tr_dut[i][11:1], tr_ref[i][11:1]);
						bad = bad + 1;
					end
				end
				/* Verify irq_o rising edge is at exact +1 host clock (or neither rose) */
				ref_irq_rise = -1;
				dut_irq_rise = -1;
				for (i = 1; i < tr_len; i = i + 1) begin
					if (ref_irq_rise < 0 && !tr_ref[i-1][0] && tr_ref[i][0]) ref_irq_rise = i;
					if (dut_irq_rise < 0 && !tr_dut[i-1][0] && tr_dut[i][0]) dut_irq_rise = i;
				end
				if ((ref_irq_rise < 0) != (dut_irq_rise < 0) ||
				    (ref_irq_rise >= 0 && dut_irq_rise != ref_irq_rise + 1)) begin
					$display("FAIL [%0s] irq_o edge mismatch: dut=%0d ref=%0d (exp ref+1)",
						tag, dut_irq_rise, ref_irq_rise);
					bad = bad + 1;
				end
			end else if (mode == 1) begin
				/* Track cumulative +4 host-clock shift on each sd_dat_oe rising edge */
				blk_shift = 0;
				for (i = 0; i + blk_shift < tr_len; i = i + 1) begin
					ref_rise = (i > 0) && !tr_ref[i-1][1] && tr_ref[i][1];
					if (ref_rise) begin
						/* Confirm dut's sd_dat_oe rises at exact +4 host clocks from ref */
						dut_rise = (i + blk_shift + 4 < tr_len) &&
						           !tr_dut[i + blk_shift + 3][1] && tr_dut[i + blk_shift + 4][1];
						if (!dut_rise) begin
							$display("FAIL [%0s] Delta(a) N_wr +4 edge missing at ref_cyc=%0d (cur_shift=%0d)",
								tag, i, blk_shift);
							bad = bad + 1;
						end
						blk_shift = blk_shift + 4;
					end
					if (i + blk_shift < tr_len) begin
						if (tr_dut[i + blk_shift][11:1] !== tr_ref[i][11:1]) begin
							if (bad < 5)
								$display("FAIL [%0s] wr(+%0d) cyc=%0d dut=%03h ref=%03h",
									tag, blk_shift, i, tr_dut[i + blk_shift][11:1], tr_ref[i][11:1]);
							bad = bad + 1;
						end
					end
				end
				if (blk_shift == 0) begin
					$display("FAIL [%0s] Delta(a) expected >=1 write block, saw 0", tag);
					bad = bad + 1;
				end
			end else if (mode == 2) begin
				/* Find first SD-pin divergence; allow constant shift of 0 or +1 host clock */
				split_idx = -1;
				for (i = 0; i < tr_len; i = i + 1) begin
					if (split_idx < 0 && tr_dut[i][11:1] !== tr_ref[i][11:1])
						split_idx = i;
				end
				if (split_idx >= 0) begin
					shift = 1;
					for (i = split_idx; i + shift < tr_len; i = i + 1) begin
						if (tr_dut[i + shift][11:1] !== tr_ref[i][11:1]) begin
							if (bad < 5)
								$display("FAIL [%0s] post-stall(+1) cyc=%0d dut=%03h ref=%03h",
									tag, i, tr_dut[i + shift][11:1], tr_ref[i][11:1]);
							bad = bad + 1;
						end
					end
				end
			end

			if (bad > 0) begin
				$display("FAIL [%0s]: %0d pin mismatches in %0d cycles (mode=%0d)", tag, bad, tr_len, mode);
				errors = errors + 1;
			end
		end
	endtask

	/* Helper to start clean recording */
	task start_trace;
		begin
			@(posedge clk);
			tr_len = 0;
			tr_en  = 1'b1;
		end
	endtask

	integer div_i, fall_i, bw_i, w_i, cyc_i, clk_hi_cnt;
	reg [31:0] d_val, r_val, d_st, r_st, ctrl_base;
	integer expected_wr_mode;

	initial begin
		rst_n = 1'b0;
		repeat (10) @(posedge clk);
		rst_n = 1'b1;
		repeat (4) @(posedge clk);

		/* ============================================================ */
		/* Part 1: CLKDIV=0 clamp & byte-wise write preservation        */
		/* ============================================================ */
		axi_wr(REG_CLKDIV, 32'd0);
		axi_rd_both(REG_CLKDIV, d_val, r_val);
		if (d_val !== 32'd1) begin
			$display("FAIL [clkdiv_0_rd]: dut readback=%0d expected 1", d_val);
			errors = errors + 1;
		end

		/* Byte-wise write: start from 0x0001, write low byte 0x00, then high byte 0x01 -> 0x0100 */
		axi_wr(REG_CLKDIV, 32'h0000_0001);
		axi_wr_strb(REG_CLKDIV, 32'h0000_0000, 4'b0001); /* raw=0x0000, eff=0x0001 */
		axi_rd_both(REG_CLKDIV, d_val, r_val);
		if (d_val !== 32'd1) begin
			$display("FAIL [clkdiv_byte0]: dut readback=%0d expected 1", d_val);
			errors = errors + 1;
		end
		axi_wr_strb(REG_CLKDIV, 32'h0000_0100, 4'b0010); /* raw=0x0100, NOT 0x0101! */
		axi_rd_both(REG_CLKDIV, d_val, r_val);
		if (d_val !== 32'h0000_0100) begin
			$display("FAIL [clkdiv_byte1]: dut readback=0x%04h expected 0x0100", d_val);
			errors = errors + 1;
		end

		/* Verify CLKDIV=0 actually generates CLKDIV=1 sd_clk period (2 host clks HIGH, 2 LOW) */
		axi_wr(REG_CLKDIV, 32'd0);
		axi_wr(REG_CTRL, 32'h0000_0001); /* CLK_EN=1 */
		while (!dut_sd_clk) @(posedge clk);
		clk_hi_cnt = 0;
		while (dut_sd_clk) begin
			clk_hi_cnt = clk_hi_cnt + 1;
			@(posedge clk);
		end
		if (clk_hi_cnt !== 2) begin
			$display("FAIL [clkdiv_0_period]: sd_clk HIGH width=%0d host clks (expected 2 = CLKDIV=1)", clk_hi_cnt);
			errors = errors + 1;
		end
		axi_wr(REG_CTRL, 32'h0000_0004); /* SW_RESET */
		wait_both_idle();

		/* ============================================================ */
		/* Part 1b: STATUS[2] (CARD_BUSY) polarity & post-FF latency    */
		/* ============================================================ */
		/* Must reflect !sd_dat_in_q[0] (1-cycle registered after pad):
		 *   - Idle (DAT0=1): STATUS[2] == 0 (catches inverted busy)
		 *   - Same-edge 1->0 transition: ref sees 1 immediately, dut MUST
		 *     still read 0 on that edge (catches pre-FF bypass!) and 1
		 *     on the following cycle.
		 *   - Same-edge 0->1 release: ref sees 0 immediately, dut MUST
		 *     still read 1 on that edge and 0 on the following cycle. */
		busy_ovr_en  = 1'b1;
		busy_ovr_val = 1'b1;
		repeat (3) @(posedge clk);
		axi_rd_both(REG_STATUS, d_st, r_st);
		if (d_st[2] !== 1'b0 || r_st[2] !== 1'b0) begin
			$display("FAIL [card_busy_idle]: dut_busy=%b ref_busy=%b (exp 0/0)", d_st[2], r_st[2]);
			errors = errors + 1;
		end

		/* Drive DAT0=0 at negedge clk and read STATUS on the exact next posedge clk */
		@(negedge clk);
		busy_ovr_val = 1'b0;
		araddr       = REG_STATUS;
		arvalid      = 1'b1;
		@(posedge clk);
		@(negedge clk);
		arvalid = 1'b0;
		while (!(dut_rvalid && ref_rvalid)) @(negedge clk);
		if (dut_rdata[2] !== 1'b0 || ref_rdata[2] !== 1'b1) begin
			$display("FAIL [card_busy_fall_edge]: dut_busy=%b (exp 0 post-FF) ref_busy=%b (exp 1 pre-FF)",
				dut_rdata[2], ref_rdata[2]);
			errors = errors + 1;
		end
		@(posedge clk);

		/* Next cycle: dut must now read 1 (registered in sd_dat_in_q[0]) */
		axi_rd_both(REG_STATUS, d_st, r_st);
		if (d_st[2] !== 1'b1 || r_st[2] !== 1'b1) begin
			$display("FAIL [card_busy_asserted]: dut_busy=%b ref_busy=%b (exp 1/1)", d_st[2], r_st[2]);
			errors = errors + 1;
		end

		/* Drive DAT0=1 at negedge clk and read STATUS on the exact next posedge clk */
		@(negedge clk);
		busy_ovr_val = 1'b1;
		araddr       = REG_STATUS;
		arvalid      = 1'b1;
		@(posedge clk);
		@(negedge clk);
		arvalid = 1'b0;
		while (!(dut_rvalid && ref_rvalid)) @(negedge clk);
		if (dut_rdata[2] !== 1'b1 || ref_rdata[2] !== 1'b0) begin
			$display("FAIL [card_busy_rise_edge]: dut_busy=%b (exp 1 post-FF) ref_busy=%b (exp 0 pre-FF)",
				dut_rdata[2], ref_rdata[2]);
			errors = errors + 1;
		end
		@(posedge clk);

		/* Next cycle: dut must now read 0 */
		axi_rd_both(REG_STATUS, d_st, r_st);
		if (d_st[2] !== 1'b0 || r_st[2] !== 1'b0) begin
			$display("FAIL [card_busy_released]: dut_busy=%b ref_busy=%b (exp 0/0)", d_st[2], r_st[2]);
			errors = errors + 1;
		end
		busy_ovr_en = 1'b0;

		/* ============================================================ */
		/* Part 2: Lockstep matrix CLKDIV 1..3 x RX_SAMPLE_FALL 0/1     */
		/* ============================================================ */
		for (div_i = 1; div_i <= 3; div_i = div_i + 1) begin
			for (fall_i = 0; fall_i <= 1; fall_i = fall_i + 1) begin
				/* Re-sync both DUT and REF via hard reset for clean phase */
				rst_n = 1'b0;
				repeat (6) @(posedge clk);
				rst_n = 1'b1;
				repeat (4) @(posedge clk);

				axi_wr(REG_CLKDIV, div_i[31:0]);
				axi_wr(REG_IRQ_EN, 32'h0000_0007);
				axi_wr(REG_TIMEOUT, 32'd2000);
				ctrl_base = (fall_i ? 32'h0000_0040 : 32'h0000_0000) | 32'h0000_0001;

				/* ---- (A) 48-bit R1 & 136-bit R2 + R1b busy ---- */
				axi_wr(REG_CTRL, ctrl_base | 32'h0000_0002);
				cfg_bus4         = 1'b1;
				cfg_resp_mode    = 3'd1; /* R1 48b */
				cfg_resp_payload = 32'hA1B2_C3D4 ^ div_i[31:0];
				cfg_r1b_busy     = 1'b1;
				cfg_dat_mode     = 3'd0;
				reset_cards();
				start_trace();
				/* CMD7 R1b: idx=7, resp=1(48b), check_crc=1, check_busy=1, START=1 -> 0x8347 */
				axi_wr(REG_CMD, 32'h0000_8347);
				wait_both_idle();
				check_trace(0, "R1b_busy");
				axi_rd_both(REG_RESP0, d_val, r_val);
				if (d_val !== r_val || d_val !== cfg_resp_payload) begin
					$display("FAIL [R1b resp0] div=%0d fall=%0d dut=%08h ref=%08h", div_i, fall_i, d_val, r_val);
					errors = errors + 1;
				end
				axi_wr(REG_IRQ_STAT, 32'h7);

				/* 136-bit R2 response (CRC7 checked) */
				cfg_resp_mode    = 3'd2;
				cfg_resp_payload = 32'h1357_9BDF;
				cfg_r1b_busy     = 1'b0;
				reset_cards();
				start_trace();
				/* CMD2 R2: idx=2, resp=2(136b), check_crc=1, START=1 -> 0x8182 */
				axi_wr(REG_CMD, 32'h0000_8182);
				wait_both_idle();
				check_trace(0, "R2_136b");
				axi_rd_both(REG_RESP3, d_val, r_val);
				if (d_val !== r_val) begin
					$display("FAIL [R2 resp3] div=%0d fall=%0d dut=%08h ref=%08h", div_i, fall_i, d_val, r_val);
					errors = errors + 1;
				end
				axi_rd_both(REG_STATUS, d_st, r_st);
				if (d_st[6] || r_st[6]) begin
					$display("FAIL [R2 crc] div=%0d fall=%0d dut_st=%08h ref_st=%08h", div_i, fall_i, d_st, r_st);
					errors = errors + 1;
				end
				axi_wr(REG_IRQ_STAT, 32'h7);

				/* ---- (B) CMD response timeout (exact count; catches missing Item #3 guard!) ---- */
				axi_wr(REG_TIMEOUT, 32'd12);
				cfg_resp_mode = 3'd4; /* no response */
				cfg_dat_mode  = 3'd0;
				reset_cards();
				start_trace();
				axi_wr(REG_CMD, 32'h0000_814D); /* CMD13 R1 */
				wait_both_idle();
				check_trace(0, "CMD_TIMEOUT");
				axi_rd_both(REG_STATUS, d_st, r_st);
				if (!d_st[5] || d_st[9:3] !== r_st[9:3]) begin
					$display("FAIL [CMD_TO st] div=%0d fall=%0d dut=%08h ref=%08h", div_i, fall_i, d_st, r_st);
					errors = errors + 1;
				end
				axi_wr(REG_IRQ_STAT, 32'h7);
				axi_wr(REG_TIMEOUT, 32'd2000);

				/* ---- (C) CMD CRC7 error ---- */
				cfg_resp_mode    = 3'd3; /* bad CRC7 */
				cfg_resp_payload = 32'hDEAD_BEEF;
				reset_cards();
				start_trace();
				axi_wr(REG_CMD, 32'h0000_814D);
				wait_both_idle();
				check_trace(0, "CMD_CRC_ERR");
				axi_rd_both(REG_STATUS, d_st, r_st);
				if (!d_st[6] || d_st[9:3] !== r_st[9:3]) begin
					$display("FAIL [CMD_CRC st] div=%0d fall=%0d dut=%08h ref=%08h", div_i, fall_i, d_st, r_st);
					errors = errors + 1;
				end
				axi_wr(REG_IRQ_STAT, 32'h7);

				/* ---- (D) 1-bit & 4-bit Read + Write ---- */
				for (bw_i = 0; bw_i <= 1; bw_i = bw_i + 1) begin
					axi_wr(REG_CTRL, ctrl_base | (bw_i ? 32'h0000_0002 : 32'h0000_0000) | 32'h0000_0018);
					axi_wr(REG_BLKSIZE, 32'd32); /* 8 words */
					axi_wr(REG_BLKCNT, 32'd2);   /* 2-block multi */
					cfg_bus4         = bw_i[0];
					cfg_resp_mode    = 3'd1;
					cfg_resp_payload = 32'h0000_0900;
					cfg_r1b_busy     = 1'b0;
					cfg_blksize      = 12'd32;
					cfg_blkcnt       = 16'd2;
					cfg_seed         = 32'h33 + div_i[31:0] + bw_i[31:0];

					/* Read (CMD18) */
					cfg_dat_mode = 3'd1;
					reset_cards();
					start_trace();
					axi_wr(REG_CMD, 32'h0000_8552); /* CMD18 R1 + CHECK_CRC + DATA_EN */
					wait_both_idle();
					check_trace(0, bw_i ? "RD4_2BLK" : "RD1_2BLK");
					axi_rd_both(REG_STATUS, d_st, r_st);
					if (!d_st[4] || d_st[8] || d_st[9:3] !== r_st[9:3]) begin
						$display("FAIL [RD st] div=%0d fall=%0d bw=%0d dut=%08h ref=%08h", div_i, fall_i, bw_i, d_st, r_st);
						errors = errors + 1;
					end
					for (w_i = 0; w_i < 16; w_i = w_i + 1) begin
						axi_rd_both(REG_DATA, d_val, r_val);
						if (d_val !== r_val) begin
							$display("FAIL [RD data] div=%0d fall=%0d bw=%0d w=%0d dut=%08h ref=%08h",
								div_i, fall_i, bw_i, w_i, d_val, r_val);
							errors = errors + 1;
						end
					end
					axi_wr(REG_IRQ_STAT, 32'h7);

					/* Write (CMD25) */
					axi_wr(REG_CTRL, ctrl_base | (bw_i ? 32'h0000_0002 : 32'h0000_0000) | 32'h0000_0018);
					for (w_i = 0; w_i < 16; w_i = w_i + 1)
						axi_wr(REG_DATA, 32'hC000_0000 | (div_i[31:0] << 16) | (bw_i[31:0] << 8) | w_i[31:0]);
					cfg_dat_mode = 3'd4; /* WR_OK */
					reset_cards();
					start_trace();
					axi_wr(REG_CMD, 32'h0000_8D59); /* CMD25 R1 + CHECK_CRC + DATA_EN + DATA_WRITE */
					wait_both_idle();
					/* Delta (a): ONLY CLKDIV=1 & FALL=0 extends N_wr 2->3 SD clks (+4 host clks) */
					expected_wr_mode = (div_i == 1 && fall_i == 0) ? 1 : 0;
					check_trace(expected_wr_mode, bw_i ? "WR4_2BLK" : "WR1_2BLK");
					axi_rd_both(REG_STATUS, d_st, r_st);
					if (!d_st[4] || d_st[9] || d_st[9:3] !== r_st[9:3] ||
					    !dut_wr_crc_ok || dut_wr_csum !== ref_wr_csum || dut_wr_blks !== 16'd2) begin
						$display("FAIL [WR] div=%0d fall=%0d bw=%0d dut_st=%08h ref_st=%08h crc=%b csum=%08h/%08h blks=%0d",
							div_i, fall_i, bw_i, d_st, r_st, dut_wr_crc_ok, dut_wr_csum, ref_wr_csum, dut_wr_blks);
						errors = errors + 1;
					end
					axi_wr(REG_IRQ_STAT, 32'h7);
				end

				/* ---- (E) DAT Read CRC16 error & DAT Read Timeout ---- */
				axi_wr(REG_CTRL, ctrl_base | 32'h0000_001A);
				axi_wr(REG_BLKSIZE, 32'd32);
				axi_wr(REG_BLKCNT, 32'd1);
				cfg_bus4      = 1'b1;
				cfg_blksize   = 12'd32;
				cfg_blkcnt    = 16'd1;
				cfg_resp_mode = 3'd1;
				cfg_dat_mode  = 3'd2; /* RD_BAD_CRC */
				reset_cards();
				start_trace();
				axi_wr(REG_CMD, 32'h0000_8551);
				wait_both_idle();
				check_trace(0, "DAT_CRC_ERR");
				axi_rd_both(REG_STATUS, d_st, r_st);
				if (!d_st[8] || d_st[9:3] !== r_st[9:3]) begin
					$display("FAIL [DAT_CRC] div=%0d fall=%0d dut=%08h ref=%08h", div_i, fall_i, d_st, r_st);
					errors = errors + 1;
				end
				axi_wr(REG_IRQ_STAT, 32'h7);

				/* DAT Read Timeout */
				axi_wr(REG_CTRL, ctrl_base | 32'h0000_001A);
				axi_wr(REG_TIMEOUT, 32'd80);
				cfg_dat_mode = 3'd3; /* RD_TIMEOUT */
				reset_cards();
				start_trace();
				axi_wr(REG_CMD, 32'h0000_8551);
				wait_both_idle();
				check_trace(0, "DAT_RD_TO");
				axi_rd_both(REG_STATUS, d_st, r_st);
				if (!d_st[7] || d_st[9:3] !== r_st[9:3]) begin
					$display("FAIL [DAT_RD_TO] div=%0d fall=%0d dut=%08h ref=%08h", div_i, fall_i, d_st, r_st);
					errors = errors + 1;
				end
				axi_wr(REG_IRQ_STAT, 32'h7);
				axi_wr(REG_TIMEOUT, 32'd2000);

				/* ---- (F) Write CRC NAK + busy & Write CRC status timeout (Item #3 guard!) ---- */
				axi_wr(REG_CTRL, ctrl_base | 32'h0000_001A);
				axi_wr(REG_BLKSIZE, 32'd16);
				axi_wr(REG_BLKCNT, 32'd2);
				cfg_blksize = 12'd16;
				cfg_blkcnt  = 16'd2;
				for (w_i = 0; w_i < 8; w_i = w_i + 1)
					axi_wr(REG_DATA, 32'h55AA_0000 | w_i[31:0]);
				cfg_dat_mode = 3'd5; /* WR_NAK */
				reset_cards();
				start_trace();
				axi_wr(REG_CMD, 32'h0000_8D59);
				wait_both_idle();
				expected_wr_mode = (div_i == 1 && fall_i == 0) ? 1 : 0;
				check_trace(expected_wr_mode, "WR_CRC_NAK");
				axi_rd_both(REG_STATUS, d_st, r_st);
				if (!d_st[9] || !d_st[4] || d_st[9:3] !== r_st[9:3]) begin
					$display("FAIL [WR_NAK] div=%0d fall=%0d dut=%08h ref=%08h", div_i, fall_i, d_st, r_st);
					errors = errors + 1;
				end
				axi_wr(REG_IRQ_STAT, 32'h7);

				/* Write CRC status token timeout (catches missing Item #3 guard on ST_DAT_TX_CRC!) */
				axi_wr(REG_CTRL, ctrl_base | 32'h0000_001A);
				axi_wr(REG_IRQ_EN, 32'h0000_0006); /* DAT_DONE | ERR only so irq_o marks exact timeout */
				axi_wr(REG_BLKSIZE, 32'd16);
				axi_wr(REG_BLKCNT, 32'd1);
				axi_wr(REG_TIMEOUT, 32'd12);
				cfg_blksize   = 12'd16;
				cfg_blkcnt    = 16'd1;
				cfg_resp_mode = 3'd0; /* no CMD resp -> no Delta(a) N_wr shift! */
				cfg_dat_mode  = 3'd6; /* WR_NO_TOKEN */
				for (w_i = 0; w_i < 4; w_i = w_i + 1)
					axi_wr(REG_DATA, 32'h7777_0000 | w_i[31:0]);
				reset_cards();
				start_trace();
				axi_wr(REG_CMD, 32'h0000_8C18); /* no resp, DATA_EN, DATA_WRITE */
				wait_both_idle();
				check_trace(0, "WR_TOK_TO");
				axi_rd_both(REG_STATUS, d_st, r_st);
				if (!d_st[7] || d_st[9:3] !== r_st[9:3]) begin
					$display("FAIL [WR_TOK_TO] div=%0d fall=%0d dut=%08h ref=%08h", div_i, fall_i, d_st, r_st);
					errors = errors + 1;
				end
				axi_wr(REG_IRQ_STAT, 32'h7);
				axi_wr(REG_IRQ_EN, 32'h0000_0007);
				axi_wr(REG_TIMEOUT, 32'd2000);

				/* ---- (G) RX FIFO-full stall & resume (2 x 512B read = 256 words > 128 FIFO) ---- */
				axi_wr(REG_CTRL, ctrl_base | 32'h0000_001A);
				axi_wr(REG_BLKSIZE, 32'd512);
				axi_wr(REG_BLKCNT, 32'd2);
				cfg_bus4      = 1'b1;
				cfg_blksize   = 12'd512;
				cfg_blkcnt    = 16'd2;
				cfg_resp_mode = 3'd1;
				cfg_dat_mode  = 3'd1;
				cfg_seed      = 32'hAA + div_i[31:0];
				reset_cards();
				start_trace();
				axi_wr(REG_CMD, 32'h0000_8552);
				/* Wait until BOTH reach RX_FULL (128 words) and stall */
				axi_rd_both(REG_STATUS, d_st, r_st);
				cyc_i = 0;
				while ((!d_st[13] || !r_st[13]) && cyc_i < 20000) begin
					axi_rd_both(REG_STATUS, d_st, r_st);
					cyc_i = cyc_i + 1;
				end
				if (!d_st[13] || !r_st[13]) begin
					$display("FAIL [RX_STALL wait] div=%0d fall=%0d dut_st=%08h ref_st=%08h", div_i, fall_i, d_st, r_st);
					errors = errors + 1;
				end
				/* Hold stalled for 30 host cycles, then drain first 128 words */
				repeat (30) @(posedge clk);
				for (w_i = 0; w_i < 128; w_i = w_i + 1) begin
					axi_rd_both(REG_DATA, d_val, r_val);
					if (d_val !== r_val) begin
						$display("FAIL [RX_STALL b0] div=%0d fall=%0d w=%0d dut=%08h ref=%08h",
							div_i, fall_i, w_i, d_val, r_val);
						errors = errors + 1;
					end
				end
				wait_both_idle();
				/* Delta (b): FALL=1 allows 0 or +1 host clk shift on resume; FALL=0 MUST be 0! */
				check_trace(fall_i ? 2 : 0, "RX_FIFO_STALL");
				for (w_i = 0; w_i < 128; w_i = w_i + 1) begin
					axi_rd_both(REG_DATA, d_val, r_val);
					if (d_val !== r_val) begin
						$display("FAIL [RX_STALL b1] div=%0d fall=%0d w=%0d dut=%08h ref=%08h",
							div_i, fall_i, w_i, d_val, r_val);
						errors = errors + 1;
					end
				end
				axi_wr(REG_IRQ_STAT, 32'h7);

				/* ---- (H) Mid-operation SW_RESET (while sd_clk HIGH) + clean retry ---- */
				axi_wr(REG_CTRL, ctrl_base | 32'h0000_001A);
				axi_wr(REG_BLKSIZE, 32'd64);
				axi_wr(REG_BLKCNT, 32'd1);
				cfg_blksize   = 12'd64;
				cfg_blkcnt    = 16'd1;
				cfg_resp_mode = 3'd1;
				cfg_dat_mode  = 3'd1;
				reset_cards();
				start_trace();
				axi_wr(REG_CMD, 32'h0000_8551);
				/* Wait until sd_clk is HIGH mid-transfer, then assert SW_RESET */
				repeat (80) @(posedge clk);
				while (!dut_sd_clk) @(posedge clk);
				axi_wr(REG_CTRL, ctrl_base | 32'h0000_0006); /* SW_RESET + BUS_WIDTH_4 */
				wait_both_idle();
				check_trace(0, "SW_RESET_MID");

				/* Clean retry after SW_RESET */
				reset_cards();
				start_trace();
				axi_wr(REG_CMD, 32'h0000_8551);
				wait_both_idle();
				check_trace(0, "SW_RESET_RETRY");
				axi_rd_both(REG_STATUS, d_st, r_st);
				if (!d_st[4] || d_st[8] || d_st[9:3] !== r_st[9:3]) begin
					$display("FAIL [SW_RST_RETRY] div=%0d fall=%0d dut=%08h ref=%08h", div_i, fall_i, d_st, r_st);
					errors = errors + 1;
				end
				for (w_i = 0; w_i < 16; w_i = w_i + 1) begin
					axi_rd_both(REG_DATA, d_val, r_val);
					if (d_val !== r_val) begin
						$display("FAIL [SW_RST_RETRY data] div=%0d fall=%0d w=%0d dut=%08h ref=%08h",
							div_i, fall_i, w_i, d_val, r_val);
						errors = errors + 1;
					end
				end
				axi_wr(REG_IRQ_STAT, 32'h7);
			end
		end

		if (errors == 0)
			$display("PASS mp_sdio_lockstep");
		else
			$display("FAIL mp_sdio_lockstep (%0d errors)", errors);
		$finish;
	end
endmodule
