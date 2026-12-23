/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu: RV32IM CP Firmware Processor top wrapper (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *   - Instantiates atg_cpu_core + atg_amb_wrap + hw_ram_block + hw_mul + hw_div
 *   - Exposes unpacked Class E valid/ready control/window ports
 *   - Exposes external IMEM/DMEM loader write port (mem_load_*)
 *   - Exposes Lumiere 64B AMB client port (amb_req_*, amb_rsp_* without rsp_ready)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer PA_BITS          = 40,
	parameter integer OUTSTANDING_LOG2 = 3,
	parameter integer MEM_ADDR_W       = 12
) (
	input  wire                          clk,
	input  wire                          rst_n,
	/* Core software reset channel (Class E) */
	input  wire                          core_rst_n_valid,
	output wire                          core_rst_n_ready,
	input  wire                          core_rst_n,
	/* External IMEM/DMEM loader write port */
	input  wire                          mem_load_en,
	input  wire [MEM_ADDR_W-1:0]         mem_load_addr,
	input  wire [31:0]                   mem_load_wdata,
	/* CP Firmware Control Window Command channel (Class E) */
	input  wire                          win_cmd_valid,
	output wire                          win_cmd_ready,
	input  wire                          win_cmd_pkt_valid,
	input  wire [31:0]                   win_cmd_pkt_word,
	input  wire [39:0]                   win_cmd_dma_addr,
	input  wire                          win_cmd_dma_go,
	/* CP Firmware Control Window Output channel (Class E) */
	output wire                          win_out_valid,
	input  wire                          win_out_ready,
	output wire                          win_out_fw_running,
	output wire                          win_out_wdt_hold,
	output wire                          win_out_uop_valid,
	output wire [31:0]                   win_out_uop_data,
	output wire                          win_out_dma_error,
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

	/* ========================================================================
	 * Boundary Struct Pack/Unpack (MSB-first)
	 * ======================================================================== */

	wire [73:0] win_cmd_packed = {
		win_cmd_pkt_valid,
		win_cmd_pkt_word,
		win_cmd_dma_addr,
		win_cmd_dma_go
	};

	wire [35:0] win_out_packed;
	assign win_out_fw_running = win_out_packed[35];
	assign win_out_wdt_hold   = win_out_packed[34];
	assign win_out_uop_valid  = win_out_packed[33];
	assign win_out_uop_data   = win_out_packed[32:1];
	assign win_out_dma_error  = win_out_packed[0];

	wire [52:0] mem_req_dat;
	wire        mem_req_vld;
	wire        mem_req_rdy;
	wire [31:0] mem_rdata_dat;
	reg         mem_rdata_vld_q;
	wire        mem_rdata_rdy;

	wire [66:0] muldiv_req_dat;
	wire        muldiv_req_vld;
	wire        muldiv_req_rdy;
	reg  [31:0] muldiv_rsp_dat_q;
	wire        muldiv_rsp_vld;
	wire        muldiv_rsp_rdy;

	wire [619:0] xls_amb_req_dat;
	wire         xls_amb_req_vld;
	wire         xls_amb_req_rdy;
	wire [522:0] xls_amb_rsp_dat;
	wire         xls_amb_rsp_vld;
	wire         xls_amb_rsp_rdy;

	/* ========================================================================
	 * RV32IM Core Instance
	 * ======================================================================== */

	atg_cpu_core u_core (
		.clk               (clk),
		.rst_n             (rst_n),
		._rst_n_r          (core_rst_n),
		._rst_n_r_vld      (core_rst_n_valid),
		._rst_n_r_rdy      (core_rst_n_ready),
		._mem_req_s        (mem_req_dat),
		._mem_req_s_vld    (mem_req_vld),
		._mem_req_s_rdy    (mem_req_rdy),
		._mem_rdata_r      (mem_rdata_dat),
		._mem_rdata_r_vld  (mem_rdata_vld_q),
		._mem_rdata_r_rdy  (mem_rdata_rdy),
		._muldiv_req_s     (muldiv_req_dat),
		._muldiv_req_s_vld (muldiv_req_vld),
		._muldiv_req_s_rdy (muldiv_req_rdy),
		._muldiv_rsp_r     (muldiv_rsp_dat_q),
		._muldiv_rsp_r_vld (muldiv_rsp_vld),
		._muldiv_rsp_r_rdy (muldiv_rsp_rdy),
		._win_cmd_r        (win_cmd_packed),
		._win_cmd_r_vld    (win_cmd_valid),
		._win_cmd_r_rdy    (win_cmd_ready),
		._win_out_s        (win_out_packed),
		._win_out_s_vld    (win_out_valid),
		._win_out_s_rdy    (win_out_ready),
		._amb_req_s        (xls_amb_req_dat),
		._amb_req_s_vld    (xls_amb_req_vld),
		._amb_req_s_rdy    (xls_amb_req_rdy),
		._amb_rsp_r        (xls_amb_rsp_dat),
		._amb_rsp_r_vld    (xls_amb_rsp_vld),
		._amb_rsp_r_rdy    (xls_amb_rsp_rdy)
	);

	/* ========================================================================
	 * Externalized IMEM/DMEM BRAM (hw_ram_block, Class E valid/ready)
	 * ======================================================================== */

	wire        mem_req_is_dmem   = mem_req_dat[52];
	wire        mem_req_write     = mem_req_dat[51];
	wire [14:0] mem_req_word_addr = mem_req_dat[50:36];
	wire [31:0] mem_req_wdata     = mem_req_dat[35:4];
	wire  [3:0] mem_req_wstrb     = mem_req_dat[3:0];

	reg         mem_rd_inflight_q;

	assign mem_req_rdy = ~mem_load_en & ~mem_rd_inflight_q & (~mem_rdata_vld_q | mem_rdata_rdy);
	wire mem_req_hs    = mem_req_vld & mem_req_rdy;
	wire mem_rd_req_hs = mem_req_hs & ~mem_req_write;
	wire mem_wr_req_hs = mem_req_hs & mem_req_write;

	wire                  ram_wea   = mem_load_en | mem_wr_req_hs;
	wire [MEM_ADDR_W-1:0] ram_addra = mem_load_en ? mem_load_addr :
	                                                mem_req_word_addr[MEM_ADDR_W-1:0];
	wire [31:0]           ram_dina  = mem_load_en ? mem_load_wdata : mem_req_wdata;

	always @(posedge clk) begin
		if (!rst_n) begin
			mem_rd_inflight_q <= 1'b0;
			mem_rdata_vld_q   <= 1'b0;
		end else begin
			mem_rd_inflight_q <= mem_rd_req_hs;
			if (mem_rd_inflight_q)
				mem_rdata_vld_q <= 1'b1;
			else if (mem_rdata_rdy)
				mem_rdata_vld_q <= 1'b0;
		end
	end

	hw_ram_block #(
		.W      (32),
		.ADDR_W (MEM_ADDR_W)
	) u_mem (
		.clk   (clk),
		.ena   (ram_wea),
		.wea   (ram_wea),
		.addra (ram_addra),
		.dina  (ram_dina),
		.enb   (mem_rd_req_hs),
		.addrb (mem_req_word_addr[MEM_ADDR_W-1:0]),
		.doutb (mem_rdata_dat)
	);

	/* ========================================================================
	 * Externalized RV32M Multiplier & Divider (hw_mul LAT=2, hw_div W=32)
	 * ======================================================================== */

	localparam [1:0] MD_IDLE     = 2'd0;
	localparam [1:0] MD_MUL_WAIT = 2'd1;
	localparam [1:0] MD_DIV_WAIT = 2'd2;
	localparam [1:0] MD_RSP      = 2'd3;

	wire  [2:0] md_funct3 = muldiv_req_dat[66:64];
	wire [31:0] md_a      = muldiv_req_dat[63:32];
	wire [31:0] md_b      = muldiv_req_dat[31:0];

	reg   [1:0] md_state_q;
	reg   [2:0] md_funct3_q;
	reg  [31:0] md_a_q;
	reg  [31:0] md_b_q;
	reg         md_mul_cnt_q;

	assign muldiv_req_rdy = (md_state_q == MD_IDLE);
	assign muldiv_rsp_vld = (md_state_q == MD_RSP);

	wire muldiv_req_hs  = muldiv_req_vld & muldiv_req_rdy;
	wire mul_req_hs     = muldiv_req_hs & ~md_funct3[2];
	wire div_req_hs     = muldiv_req_hs & md_funct3[2];
	wire mul_en         = mul_req_hs | (md_state_q == MD_MUL_WAIT);

	wire [63:0] mul_p;
	hw_mul #(
		.AW     (32),
		.BW     (32),
		.SIGNED (1),
		.LAT    (2)
	) u_mul (
		.clk (clk),
		.en  (mul_en),
		.a   (md_a),
		.b   (md_b),
		.p   (mul_p)
	);

	/* Signed-by-unsigned / unsigned-by-unsigned upper-32 correction for MULHSU/MULHU */
	wire [31:0] mul_hi_corr_b;
	wire [31:0] mul_hi_corr_ab;

	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(32)) u_mul_corr_b (
		.a  (mul_p[63:32]),
		.b  (md_b_q[31] ? md_a_q : 32'd0),
		.ci (1'b0),
		.s  (mul_hi_corr_b),
		.co ()
	);
	hw_add #(.W(32)) u_mul_corr_ab (
		.a  (mul_hi_corr_b),
		.b  (md_a_q[31] ? md_b_q : 32'd0),
		.ci (1'b0),
		.s  (mul_hi_corr_ab),
		.co ()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	reg [31:0] mul_res;
	always @(*) begin
		case (md_funct3_q[1:0])
			2'd0:    mul_res = mul_p[31:0];
			2'd1:    mul_res = mul_p[63:32];
			2'd2:    mul_res = mul_hi_corr_b;
			default: mul_res = mul_hi_corr_ab;
		endcase
	end

	/* Unsigned divider with signed-operand magnitude/sign wrapper for DIV/REM */
	wire        div_req_signed = (md_funct3 == 3'd4) | (md_funct3 == 3'd6);
	wire [31:0] div_a_neg_in;
	wire [31:0] div_b_neg_in;

	/* verilator lint_off PINCONNECTEMPTY */
	hw_sub #(.W(32)) u_div_neg_a (
		.a(32'd0), .b(md_a), .bi(1'b0), .d(div_a_neg_in), .bo()
	);
	hw_sub #(.W(32)) u_div_neg_b (
		.a(32'd0), .b(md_b), .bi(1'b0), .d(div_b_neg_in), .bo()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	wire [31:0] div_a_mag = (div_req_signed & md_a[31]) ? div_a_neg_in : md_a;
	wire [31:0] div_b_mag = (div_req_signed & md_b[31]) ? div_b_neg_in : md_b;

	wire        div_busy;
	wire        div_done;
	wire [31:0] div_q;
	wire [31:0] div_r;

	hw_div #(.W(32)) u_div (
		.clk   (clk),
		.rst_n (rst_n),
		.start (div_req_hs),
		.a     (div_a_mag),
		.b     (div_b_mag),
		.busy  (div_busy),
		.done  (div_done),
		.q     (div_q),
		.r     (div_r)
	);

	wire [31:0] div_q_neg;
	wire [31:0] div_r_neg;

	/* verilator lint_off PINCONNECTEMPTY */
	hw_sub #(.W(32)) u_div_neg_q (
		.a(32'd0), .b(div_q), .bi(1'b0), .d(div_q_neg), .bo()
	);
	hw_sub #(.W(32)) u_div_neg_r (
		.a(32'd0), .b(div_r), .bi(1'b0), .d(div_r_neg), .bo()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	wire        md_signed      = (md_funct3_q == 3'd4) | (md_funct3_q == 3'd6);
	wire        md_is_rem      = md_funct3_q[1];
	wire        div_by_zero    = (md_b_q == 32'd0);
	wire        div_signed_ovf = (md_a_q == 32'h8000_0000) & (md_b_q == 32'hffff_ffff);
	wire [31:0] div_q_signed   = div_by_zero    ? 32'hffff_ffff :
	                             div_signed_ovf ? 32'h8000_0000 :
	                             (md_a_q[31] ^ md_b_q[31]) ? div_q_neg : div_q;
	wire [31:0] div_r_signed   = div_by_zero    ? md_a_q :
	                             div_signed_ovf ? 32'd0 :
	                             md_a_q[31]     ? div_r_neg : div_r;
	wire [31:0] div_q_final    = md_signed ? div_q_signed : div_q;
	wire [31:0] div_r_final    = md_signed ? div_r_signed : div_r;
	wire [31:0] div_res        = md_is_rem ? div_r_final : div_q_final;

	always @(posedge clk) begin
		if (!rst_n) begin
			md_state_q       <= MD_IDLE;
			md_funct3_q      <= 3'd0;
			md_a_q           <= 32'd0;
			md_b_q           <= 32'd0;
			md_mul_cnt_q     <= 1'b0;
			muldiv_rsp_dat_q <= 32'd0;
		end else begin
			case (md_state_q)
				MD_IDLE: begin
					if (mul_req_hs) begin
						md_funct3_q  <= md_funct3;
						md_a_q       <= md_a;
						md_b_q       <= md_b;
						md_mul_cnt_q <= 1'b0;
						md_state_q   <= MD_MUL_WAIT;
					end else if (div_req_hs) begin
						md_funct3_q <= md_funct3;
						md_a_q      <= md_a;
						md_b_q      <= md_b;
						md_state_q  <= MD_DIV_WAIT;
					end
				end
				MD_MUL_WAIT: begin
					if (!md_mul_cnt_q) begin
						md_mul_cnt_q <= 1'b1;
					end else begin
						muldiv_rsp_dat_q <= mul_res;
						md_state_q       <= MD_RSP;
					end
				end
				MD_DIV_WAIT: begin
					if (div_done) begin
						muldiv_rsp_dat_q <= div_res;
						md_state_q       <= MD_RSP;
					end
				end
				MD_RSP: begin
					if (muldiv_rsp_rdy)
						md_state_q <= MD_IDLE;
				end
				default: begin
					md_state_q <= MD_IDLE;
				end
			endcase
		end
	end

	/* ========================================================================
	 * 64B AMB Client Port Bridge (atg_amb_wrap)
	 * ======================================================================== */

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

	wire unused_ok = &{1'b0, mem_req_is_dmem, mem_req_word_addr[14:12], mem_req_wstrb, div_busy};

endmodule

`default_nettype wire
