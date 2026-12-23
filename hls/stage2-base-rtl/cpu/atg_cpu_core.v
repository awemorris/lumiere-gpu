/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_core: RV32IM CP Firmware Processor core (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *
 * Interface Contract: Class E (valid/ready on all channels, 1-deep skid buffers).
 *
 * Boundary Struct Bit-Maps (MSB-first):
 *   _rst_n_r      [0:0]   bool         : {rst_n[0]}
 *   _mem_req_s    [52:0]  CpuMemReq    : {is_dmem[52], write[51], word_addr[50:36],
 *                                         wdata[35:4], wstrb[3:0]}
 *   _mem_rdata_r  [31:0]  u32          : {rdata[31:0]}
 *   _muldiv_req_s [66:0]  CpuMulDivReq : {funct3[66:64], a[63:32], b[31:0]}
 *   _muldiv_rsp_r [31:0]  u32          : {rsp[31:0]}
 *   _win_cmd_r    [73:0]  CpuWinCmd    : {pkt_valid[73], pkt_word[72:41],
 *                                         dma_addr[40:1], dma_go[0]}
 *   _win_out_s    [35:0]  CpuWinOut    : {fw_running[35], wdt_hold[34], uop_valid[33],
 *                                         uop_data[32:1], dma_error[0]}
 *   _amb_req_s    [619:0] AmbReq       : {write[619], line[618:585], be[584:521],
 *                                         wdata[520:9], tag[8:1], nocache[0]}
 *   _amb_rsp_r    [522:0] AmbRsp       : {write[522], tag[521:514], rdata[513:2],
 *                                         error[1], nocache[0]}
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire         _rst_n_r,
	input  wire         _rst_n_r_vld,
	output wire         _rst_n_r_rdy,
	output wire [52:0]  _mem_req_s,
	output wire         _mem_req_s_vld,
	input  wire         _mem_req_s_rdy,
	input  wire [31:0]  _mem_rdata_r,
	input  wire         _mem_rdata_r_vld,
	output wire         _mem_rdata_r_rdy,
	output wire [66:0]  _muldiv_req_s,
	output wire         _muldiv_req_s_vld,
	input  wire         _muldiv_req_s_rdy,
	input  wire [31:0]  _muldiv_rsp_r,
	input  wire         _muldiv_rsp_r_vld,
	output wire         _muldiv_rsp_r_rdy,
	input  wire [73:0]  _win_cmd_r,
	input  wire         _win_cmd_r_vld,
	output wire         _win_cmd_r_rdy,
	output wire [35:0]  _win_out_s,
	output wire         _win_out_s_vld,
	input  wire         _win_out_s_rdy,
	output wire [619:0] _amb_req_s,
	output wire         _amb_req_s_vld,
	input  wire         _amb_req_s_rdy,
	input  wire [522:0] _amb_rsp_r,
	input  wire         _amb_rsp_r_vld,
	output wire         _amb_rsp_r_rdy
);

	/* ========================================================================
	 * Localparams
	 * ======================================================================== */

	localparam [2:0] ST_IDLE       = 3'd0;
	localparam [2:0] ST_FETCH_REQ  = 3'd1;
	localparam [2:0] ST_FETCH_RSP  = 3'd2;
	localparam [2:0] ST_MULDIV_RSP = 3'd3;
	localparam [2:0] ST_DMA_REQ    = 3'd4;
	localparam [2:0] ST_DMA_RSP    = 3'd5;

	localparam [6:0] OPCODE_OP_IMM = 7'h13;
	localparam [6:0] OPCODE_AUIPC  = 7'h17;
	localparam [6:0] OPCODE_OP     = 7'h33;
	localparam [6:0] OPCODE_LUI    = 7'h37;

	/* ========================================================================
	 * Pipeline & Skid Buffer Registers
	 * ======================================================================== */

	reg         p1_inputs_vld_q;
	reg  [31:0] p0_insn_q;
	reg   [4:0] p0_rs2_q;
	reg         p0_is_op_q;
	reg         p0_is_m_ext_q;
	reg         p0_is_lui_q;
	reg         p0_is_auipc_q;
	reg         p0_is_op_imm_q;
	reg         p0_st_muldiv_rsp_q;
	reg  [31:0] p0_md_res_q;
	reg         p0_md_vld_q;
	reg         p0_do_dma_rsp_q;
	reg         p0_no_insn_q;
	reg         p0_sw_rst_q;
	reg         p0_do_fetch_req_q;
	reg         p0_st_fetch_rsp_q;
	reg         p0_do_exec_win_out_q;
	reg         p0_do_muldiv_win_out_q;
	reg         p0_do_fetch_rsp_q;
	reg         p0_do_exec_q;
	reg         p0_do_muldiv_req_q;
	reg         p0_do_muldiv_rsp_q;
	reg         p0_hold_regs_q;
	reg         p0_dma_err_q;

	reg         rst_n_not_latched_q;
	reg         mem_rdata_not_latched_q;
	reg         muldiv_rsp_not_latched_q;
	reg         win_cmd_not_latched_q;
	reg         amb_rsp_not_latched_q;

	reg         rst_n_dat_q;
	reg         rst_n_vld_q;
	reg         rst_n_skid_dat_q;
	reg         rst_n_skid_vld_q;

	reg  [31:0] mem_rdata_dat_q;
	reg         mem_rdata_vld_q;
	reg  [31:0] mem_rdata_skid_dat_q;
	reg         mem_rdata_skid_vld_q;

	reg  [31:0] muldiv_rsp_dat_q;
	reg         muldiv_rsp_vld_q;
	reg  [31:0] muldiv_rsp_skid_dat_q;
	reg         muldiv_rsp_skid_vld_q;

	reg  [73:0] win_cmd_dat_q;
	reg         win_cmd_vld_q;
	reg  [73:0] win_cmd_skid_dat_q;
	reg         win_cmd_skid_vld_q;

	reg [522:0] amb_rsp_dat_q;
	reg         amb_rsp_vld_q;
	reg [522:0] amb_rsp_skid_dat_q;
	reg         amb_rsp_skid_vld_q;

	reg  [52:0] mem_req_dat_q;
	reg         mem_req_vld_q;
	reg  [52:0] mem_req_skid_dat_q;
	reg         mem_req_skid_vld_q;
	reg         mem_req_already_done_q;

	reg  [66:0] muldiv_req_dat_q;
	reg         muldiv_req_vld_q;
	reg  [66:0] muldiv_req_skid_dat_q;
	reg         muldiv_req_skid_vld_q;
	reg         muldiv_req_already_done_q;

	reg  [35:0] win_out_dat_q;
	reg         win_out_vld_q;
	reg  [35:0] win_out_skid_dat_q;
	reg         win_out_skid_vld_q;
	reg         win_out_already_done_q;

	reg [619:0] amb_req_dat_q;
	reg         amb_req_vld_q;
	reg [619:0] amb_req_skid_dat_q;
	reg         amb_req_skid_vld_q;
	reg         amb_req_already_done_q;

	/* ========================================================================
	 * Architectural FSM State Registers
	 * ======================================================================== */

	reg   [2:0] fsm_q;
	reg  [29:0] pc_word_q;
	reg  [31:0] wcmd_pkt_word_q;
	reg  [39:0] wcmd_dma_addr_q;
	reg         wcmd_dma_go_q;
	reg   [4:0] rd_latched_q;
	reg  [31:0] alu_res_q;
	reg  [31:0] regs_q [0:31];

	/* ========================================================================
	 * Skid Buffer & Handshake Control
	 * ======================================================================== */

	wire rst_n_vld_any      = rst_n_vld_q | rst_n_skid_vld_q;
	wire rst_n_rx_vld       = rst_n_vld_any & rst_n_not_latched_q;
	wire rst_n_rx_sel       = rst_n_skid_vld_q ? rst_n_skid_dat_q : rst_n_dat_q;
	wire rst_n_rx_val       = rst_n_rx_vld ? rst_n_rx_sel : 1'b0;
	wire sw_rst             = rst_n_rx_vld & ~rst_n_rx_val;
	wire active_run         = ~sw_rst;

	wire        mem_rdata_vld_any  = mem_rdata_vld_q | mem_rdata_skid_vld_q;
	wire [31:0] mem_rdata_rx_sel   = mem_rdata_skid_vld_q ? mem_rdata_skid_dat_q : mem_rdata_dat_q;

	wire        muldiv_rsp_vld_any = muldiv_rsp_vld_q | muldiv_rsp_skid_vld_q;
	wire [31:0] muldiv_rsp_rx_sel  = muldiv_rsp_skid_vld_q ? muldiv_rsp_skid_dat_q : muldiv_rsp_dat_q;

	wire        win_cmd_vld_any    = win_cmd_vld_q | win_cmd_skid_vld_q;
	wire [73:0] win_cmd_rx_sel     = win_cmd_skid_vld_q ? win_cmd_skid_dat_q : win_cmd_dat_q;

	wire        amb_rsp_vld_any    = amb_rsp_vld_q | amb_rsp_skid_vld_q;
	wire [522:0] amb_rsp_rx_sel    = amb_rsp_skid_vld_q ? amb_rsp_skid_dat_q : amb_rsp_dat_q;

	wire st_idle            = (fsm_q == ST_IDLE);
	wire st_fetch_req       = (fsm_q == ST_FETCH_REQ);
	wire st_fetch_rsp       = (fsm_q == ST_FETCH_RSP);
	wire st_muldiv_rsp      = (fsm_q == ST_MULDIV_RSP);
	wire st_dma_req         = (fsm_q == ST_DMA_REQ);
	wire st_dma_rsp         = (fsm_q == ST_DMA_RSP);

	wire poll_win_cmd       = active_run & st_idle & win_cmd_not_latched_q;
	wire poll_mem_rdata     = active_run & st_fetch_rsp & mem_rdata_not_latched_q;
	wire poll_muldiv_rsp    = active_run & st_muldiv_rsp & muldiv_rsp_not_latched_q;
	wire poll_amb_rsp       = active_run & st_dma_rsp & amb_rsp_not_latched_q;

	wire wcmd_vld           = win_cmd_vld_any & poll_win_cmd;
	wire insn_vld           = mem_rdata_vld_any & poll_mem_rdata;
	wire md_vld             = muldiv_rsp_vld_any & poll_muldiv_rsp;
	wire amb_rsp_vld        = amb_rsp_vld_any & poll_amb_rsp;

	/* Boundary struct unpack (MSB-first) */
	wire [73:0] wcmd_dat    = wcmd_vld ? win_cmd_rx_sel : 74'd0;
	wire        wcmd_pkt_vld  = wcmd_dat[73];
	wire [31:0] wcmd_pkt_word = wcmd_dat[72:41];
	wire [39:0] wcmd_dma_addr = wcmd_dat[40:1];
	wire        wcmd_dma_go   = wcmd_dat[0];

	wire [522:0] amb_rsp_dat   = amb_rsp_vld ? amb_rsp_rx_sel : 523'd0;
	wire         amb_rsp_error = amb_rsp_dat[1];

	wire [31:0] insn_dat    = insn_vld ? mem_rdata_rx_sel : 32'd0;
	wire [31:0] md_res_dat  = md_vld ? muldiv_rsp_rx_sel : 32'd0;

	/* Instruction decode (stage p0) */
	wire  [6:0] dec_op      = insn_dat[6:0];
	wire  [4:0] dec_rd      = p0_insn_q[11:7];
	wire  [2:0] dec_funct3  = p0_insn_q[14:12];
	wire  [4:0] dec_rs1     = p0_insn_q[19:15];
	wire  [4:0] dec_rs2     = insn_dat[24:20];
	wire  [6:0] dec_funct7  = insn_dat[31:25];

	wire        dec_is_op     = (dec_op == OPCODE_OP);
	wire        dec_is_lui    = (dec_op == OPCODE_LUI);
	wire        dec_is_auipc  = (dec_op == OPCODE_AUIPC);
	wire        dec_is_op_imm = (dec_op == OPCODE_OP_IMM);
	wire        dec_is_m_ext  = dec_is_op & (dec_funct7 == 7'h01);

	/* Stage p0 action flags */
	wire do_fetch_req       = active_run & st_fetch_req;
	wire do_fetch_rsp       = active_run & st_fetch_rsp & insn_vld;
	wire do_muldiv_req      = do_fetch_rsp & dec_is_m_ext;
	wire do_exec            = do_fetch_rsp & ~dec_is_m_ext;
	wire do_exec_win_out    = do_exec & ~wcmd_dma_go_q;
	wire do_muldiv_rsp      = active_run & st_muldiv_rsp & md_vld;
	wire do_muldiv_win_out  = do_muldiv_rsp & ~wcmd_dma_go_q;
	wire do_dma_req         = active_run & st_dma_req;
	wire do_dma_rsp         = active_run & st_dma_rsp & amb_rsp_vld;
	wire do_dma_err         = amb_rsp_error & do_dma_rsp;
	wire do_hold_regs       = active_run & (fsm_q[1] | fsm_q[2]) & ~st_fetch_rsp;
	wire do_wcmd_latch      = active_run & st_idle & wcmd_vld & wcmd_pkt_vld;

	/* Output skid readiness */
	wire mem_req_flop_rdy    = ~mem_req_skid_vld_q | ~mem_req_vld_q;
	wire muldiv_req_flop_rdy = ~muldiv_req_skid_vld_q | ~muldiv_req_vld_q;
	wire win_out_flop_rdy    = ~win_out_skid_vld_q | ~win_out_vld_q;
	wire amb_req_flop_rdy    = ~amb_req_skid_vld_q | ~amb_req_vld_q;

	wire p0_do_win_out       = p0_do_exec_win_out_q | p0_do_muldiv_win_out_q | p0_do_dma_rsp_q;

	wire p1_outputs_rdy =
		(mem_req_flop_rdy | mem_req_already_done_q | ~p0_do_fetch_req_q) &
		(muldiv_req_flop_rdy | muldiv_req_already_done_q | ~p0_do_muldiv_req_q) &
		(win_out_flop_rdy | win_out_already_done_q | ~p0_do_win_out);
	wire p1_stage_done = p1_inputs_vld_q & p1_outputs_rdy;

	wire p0_outputs_rdy = ~p1_inputs_vld_q | p1_stage_done;
	wire p0_active_rdy  = amb_req_flop_rdy | amb_req_already_done_q | ~do_dma_req;
	wire p0_stage_done  = p0_outputs_rdy & p0_active_rdy;

	/* ========================================================================
	 * Stage p0 FSM Next-State Decode
	 * ======================================================================== */

	reg [2:0] fsm_d;

	always @(*) begin
		fsm_d = fsm_q;
		if (sw_rst) begin
			fsm_d = ST_IDLE;
		end else begin
			case (fsm_q)
				ST_IDLE: begin
					if (wcmd_vld && wcmd_pkt_vld)
						fsm_d = ST_FETCH_REQ;
				end
				ST_FETCH_REQ: begin
					fsm_d = ST_FETCH_RSP;
				end
				ST_FETCH_RSP: begin
					if (insn_vld) begin
						if (dec_is_m_ext)
							fsm_d = ST_MULDIV_RSP;
						else if (wcmd_dma_go_q)
							fsm_d = ST_DMA_REQ;
						else
							fsm_d = ST_IDLE;
					end
				end
				ST_MULDIV_RSP: begin
					if (md_vld) begin
						if (wcmd_dma_go_q)
							fsm_d = ST_DMA_REQ;
						else
							fsm_d = ST_IDLE;
					end
				end
				ST_DMA_REQ: begin
					fsm_d = ST_DMA_RSP;
				end
				ST_DMA_RSP: begin
					if (amb_rsp_vld)
						fsm_d = ST_IDLE;
				end
				default: begin
					fsm_d = ST_IDLE;
				end
			endcase
		end
	end

	/* ========================================================================
	 * Stage p1 RV32I ALU & Arithmetic Hardware Instances
	 * ======================================================================== */

	wire [31:0] rs1_val    = regs_q[dec_rs1];
	wire [31:0] rs2_val    = regs_q[p0_rs2_q];
	wire [31:0] rd_val     = regs_q[dec_rd];
	wire  [4:0] shamt_r    = rs2_val[4:0];
	wire [11:0] imm12      = p0_insn_q[31:20];
	wire [31:0] imm_i_val  = {{20{imm12[11]}}, imm12};

	wire [31:0] op_add_res;
	wire [31:0] op_sub_res;
	wire [31:0] op_srl_res;
	wire [31:0] op_sra_res;
	wire [31:0] op_sll_res;
	wire [31:0] imm_add_res;
	wire [31:0] imm_srl_res;
	wire [31:0] imm_sra_res;
	wire [31:0] imm_sll_res;
	wire [19:0] auipc_hi_res;
	wire [29:0] pc_next_word;
	wire [63:0] dma_be_mask;
	wire [511:0] dma_wdata_shifted;

	wire  [5:0] dma_off    = wcmd_dma_addr_q[5:0];
	wire  [8:0] dma_shift  = {dma_off, 3'd0};

	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(32)) u_op_add (
		.a(rs1_val), .b(rs2_val), .ci(1'b0), .s(op_add_res), .co()
	);
	hw_sub #(.W(32)) u_op_sub (
		.a(rs1_val), .b(rs2_val), .bi(1'b0), .d(op_sub_res), .bo()
	);
	hw_add #(.W(32)) u_imm_add (
		.a(rs1_val), .b(imm_i_val), .ci(1'b0), .s(imm_add_res), .co()
	);
	hw_add #(.W(20)) u_auipc_add (
		.a(pc_word_q[29:10]), .b(p0_insn_q[31:12]), .ci(1'b0), .s(auipc_hi_res), .co()
	);
	hw_add #(.W(30)) u_pc_inc (
		.a(pc_word_q), .b(30'd1), .ci(1'b0), .s(pc_next_word), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	hw_shift #(.W(32), .SW(5), .DIR(1)) u_op_srl (
		.a(rs1_val), .amt(shamt_r), .left(1'b0), .arith(1'b0), .y(op_srl_res)
	);
	hw_shift #(.W(32), .SW(5), .DIR(1)) u_op_sra (
		.a(rs1_val), .amt(shamt_r), .left(1'b0), .arith(1'b1), .y(op_sra_res)
	);
	hw_shift #(.W(32), .SW(5), .DIR(2)) u_op_sll (
		.a(rs1_val), .amt(shamt_r), .left(1'b1), .arith(1'b0), .y(op_sll_res)
	);
	hw_shift #(.W(32), .SW(5), .DIR(1)) u_imm_srl (
		.a(rs1_val), .amt(p0_rs2_q), .left(1'b0), .arith(1'b0), .y(imm_srl_res)
	);
	hw_shift #(.W(32), .SW(5), .DIR(1)) u_imm_sra (
		.a(rs1_val), .amt(p0_rs2_q), .left(1'b0), .arith(1'b1), .y(imm_sra_res)
	);
	hw_shift #(.W(32), .SW(5), .DIR(2)) u_imm_sll (
		.a(rs1_val), .amt(p0_rs2_q), .left(1'b1), .arith(1'b0), .y(imm_sll_res)
	);
	hw_shift #(.W(64), .SW(6), .DIR(2)) u_dma_be_shl (
		.a(64'h0000_0000_0000_000f), .amt(dma_off), .left(1'b1), .arith(1'b0),
		.y(dma_be_mask)
	);
	hw_shift #(.W(512), .SW(9), .DIR(2)) u_dma_wdata_shl (
		.a({480'd0, wcmd_pkt_word_q}), .amt(dma_shift), .left(1'b1), .arith(1'b0),
		.y(dma_wdata_shifted)
	);

	wire        op_slt_lt   = ($signed(rs1_val) < $signed(rs2_val));
	wire        op_ult_lt   = (rs1_val < rs2_val);
	wire        imm_slt_lt  = ($signed(rs1_val) < $signed(imm_i_val));
	wire        imm_ult_lt  = (rs1_val < imm_i_val);

	reg [31:0] alu_op_res;
	reg [31:0] alu_imm_res;

	always @(*) begin
		case (dec_funct3)
			3'd0:    alu_op_res = p0_insn_q[30] ? op_sub_res : op_add_res;
			3'd1:    alu_op_res = op_sll_res;
			3'd2:    alu_op_res = {31'd0, op_slt_lt};
			3'd3:    alu_op_res = {31'd0, op_ult_lt};
			3'd4:    alu_op_res = rs1_val ^ rs2_val;
			3'd5:    alu_op_res = p0_insn_q[30] ? op_sra_res : op_srl_res;
			3'd6:    alu_op_res = rs1_val | rs2_val;
			default: alu_op_res = rs1_val & rs2_val;
		endcase

		case (dec_funct3)
			3'd0:    alu_imm_res = imm_add_res;
			3'd1:    alu_imm_res = imm_sll_res;
			3'd2:    alu_imm_res = {31'd0, imm_slt_lt};
			3'd3:    alu_imm_res = {31'd0, imm_ult_lt};
			3'd4:    alu_imm_res = rs1_val ^ imm_i_val;
			3'd5:    alu_imm_res = p0_insn_q[30] ? imm_sra_res : imm_srl_res;
			3'd6:    alu_imm_res = rs1_val | imm_i_val;
			default: alu_imm_res = rs1_val & imm_i_val;
		endcase
	end

	wire [31:0] lui_res   = {p0_insn_q[31:12], 12'h000};
	wire [31:0] auipc_res = {auipc_hi_res, pc_word_q[9:0], 2'b00};
	wire [31:0] exec_res  = p0_is_lui_q    ? lui_res :
	                        p0_is_auipc_q  ? auipc_res :
	                        p0_is_op_imm_q ? alu_imm_res :
	                        p0_is_op_q     ? alu_op_res : rd_val;

	/* ========================================================================
	 * Architectural State Next-Value Logic
	 * ======================================================================== */

	wire        pc_en = p1_stage_done & (p0_sw_rst_q | p0_do_muldiv_rsp_q | p0_do_exec_q);
	wire [29:0] pc_d  = p0_sw_rst_q ? 30'd0 : pc_next_word;

	wire        rd_latched_en = p1_stage_done & (p0_sw_rst_q | p0_do_muldiv_req_q);
	wire  [4:0] rd_latched_d  = p0_sw_rst_q ? 5'd0 : dec_rd;

	wire        alu_res_en = p1_stage_done & (p0_sw_rst_q | p0_do_muldiv_rsp_q | p0_do_exec_q);
	wire [31:0] alu_res_d  = p0_sw_rst_q ? 32'd0 :
	                         p0_do_muldiv_rsp_q ? p0_md_res_q : exec_res;

	wire        wcmd_en = p0_stage_done & (sw_rst | do_wcmd_latch);
	wire [31:0] wcmd_pkt_word_d = sw_rst ? 32'd0 : wcmd_pkt_word;
	wire [39:0] wcmd_dma_addr_d = sw_rst ? 40'd0 : wcmd_dma_addr;
	wire        wcmd_dma_go_d   = active_run & (do_wcmd_latch ? wcmd_dma_go : wcmd_dma_go_q);

	wire exec_rd_we   = ~p0_no_insn_q & ~p0_is_m_ext_q & (dec_rd != 5'd0) &
	                    (p0_is_lui_q | p0_is_auipc_q | p0_is_op_imm_q | p0_is_op_q);
	wire muldiv_rd_we = p0_st_muldiv_rsp_q & p0_md_vld_q & (rd_latched_q != 5'd0);

	wire [31:0] regs_exec_wr_val   = exec_rd_we ? exec_res : rd_val;
	wire [31:0] regs_muldiv_wr_val = muldiv_rd_we ? p0_md_res_q : regs_q[rd_latched_q];

	wire        regs_en = p1_stage_done & (p0_sw_rst_q | p0_hold_regs_q | p0_st_fetch_rsp_q);
	wire [31:0] regs_d [0:31];

	genvar gi;
	generate
		for (gi = 0; gi < 32; gi = gi + 1) begin : g_regs_next
			wire [31:0] regs_exec_elem = (dec_rd == gi[4:0]) ? regs_exec_wr_val : regs_q[gi];
			wire [31:0] regs_md_elem   = (rd_latched_q == gi[4:0]) ? regs_muldiv_wr_val :
			                                                         regs_q[gi];
			assign regs_d[gi] = p0_sw_rst_q    ? 32'd0 :
			                    p0_hold_regs_q ? regs_md_elem : regs_exec_elem;
		end
	endgenerate

	/* ========================================================================
	 * Output Channel Payloads & Handshake Controls
	 * ======================================================================== */

	/* CpuMemReq [52:0] = {is_dmem=0, write=0, word_addr=pc_word_q[14:0], wdata=0, wstrb=0} */
	wire [52:0] mem_req_payload = {1'b0, 1'b0, pc_word_q[14:0], 32'd0, 4'd0};
	wire        mem_req_vld_buf = p1_inputs_vld_q & p0_do_fetch_req_q & ~mem_req_already_done_q;
	wire        mem_req_load_en = mem_req_vld_buf & mem_req_flop_rdy;
	wire        mem_req_sent    = p0_do_fetch_req_q & p1_stage_done;

	/* CpuMulDivReq [66:0] = {funct3, rs1_val, rs2_val} */
	wire [66:0] muldiv_req_payload = {dec_funct3, rs1_val, rs2_val};
	wire        muldiv_req_vld_buf = p1_inputs_vld_q & p0_do_muldiv_req_q &
	                                 ~muldiv_req_already_done_q;
	wire        muldiv_req_load_en = muldiv_req_vld_buf & muldiv_req_flop_rdy;
	wire        muldiv_req_sent    = p0_do_muldiv_req_q & p1_stage_done;

	/* CpuWinOut [35:0] = {fw_running, wdt_hold=0, uop_valid, uop_data, dma_error} */
	wire [31:0] win_uop_data = p0_do_exec_win_out_q   ? exec_res :
	                           p0_do_muldiv_win_out_q ? p0_md_res_q : alu_res_q;
	wire [35:0] win_out_payload = {p0_do_win_out, 1'b0, p0_do_win_out, win_uop_data, p0_dma_err_q};
	wire        win_out_vld_buf = p1_inputs_vld_q & p0_do_win_out & ~win_out_already_done_q;
	wire        win_out_load_en = win_out_vld_buf & win_out_flop_rdy;
	wire        win_out_sent    = p0_do_win_out & p1_stage_done;

	/* AmbReq [619:0] = {write=1, line, be, wdata, tag=0, nocache=1} */
	wire [619:0] amb_req_payload = {
		1'b1, wcmd_dma_addr_q[39:6], dma_be_mask, dma_wdata_shifted, 8'h00, 1'b1
	};
	wire        amb_req_vld_buf = do_dma_req & ~amb_req_already_done_q;
	wire        amb_req_load_en = amb_req_vld_buf & amb_req_flop_rdy;
	wire        amb_req_sent    = do_dma_req & p0_stage_done;

	/* Input skid handshake */
	wire rst_n_flop_rdy        = ~rst_n_skid_vld_q | ~rst_n_vld_q;
	wire rst_n_load_en         = _rst_n_r_vld & rst_n_flop_rdy;
	wire rst_n_skid_data_en    = rst_n_vld_q & ~rst_n_skid_vld_q & ~p0_stage_done;
	wire rst_n_skid_vld_clr    = rst_n_skid_vld_q & p0_stage_done;
	wire rst_n_skid_vld_en     = rst_n_skid_data_en | rst_n_skid_vld_clr;

	wire mem_rdata_consume     = p0_stage_done & poll_mem_rdata;
	wire mem_rdata_flop_rdy    = ~mem_rdata_skid_vld_q | ~mem_rdata_vld_q;
	wire mem_rdata_load_en     = _mem_rdata_r_vld & mem_rdata_flop_rdy;
	wire mem_rdata_skid_data_en = mem_rdata_vld_q & ~mem_rdata_skid_vld_q & ~mem_rdata_consume;
	wire mem_rdata_skid_vld_clr = mem_rdata_skid_vld_q & mem_rdata_consume;
	wire mem_rdata_skid_vld_en = mem_rdata_skid_data_en | mem_rdata_skid_vld_clr;

	wire muldiv_rsp_consume     = p0_stage_done & poll_muldiv_rsp;
	wire muldiv_rsp_flop_rdy    = ~muldiv_rsp_skid_vld_q | ~muldiv_rsp_vld_q;
	wire muldiv_rsp_load_en     = _muldiv_rsp_r_vld & muldiv_rsp_flop_rdy;
	wire muldiv_rsp_skid_data_en = muldiv_rsp_vld_q & ~muldiv_rsp_skid_vld_q & ~muldiv_rsp_consume;
	wire muldiv_rsp_skid_vld_clr = muldiv_rsp_skid_vld_q & muldiv_rsp_consume;
	wire muldiv_rsp_skid_vld_en = muldiv_rsp_skid_data_en | muldiv_rsp_skid_vld_clr;

	wire win_cmd_consume       = p0_stage_done & poll_win_cmd;
	wire win_cmd_flop_rdy      = ~win_cmd_skid_vld_q | ~win_cmd_vld_q;
	wire win_cmd_load_en       = _win_cmd_r_vld & win_cmd_flop_rdy;
	wire win_cmd_skid_data_en  = win_cmd_vld_q & ~win_cmd_skid_vld_q & ~win_cmd_consume;
	wire win_cmd_skid_vld_clr  = win_cmd_skid_vld_q & win_cmd_consume;
	wire win_cmd_skid_vld_en   = win_cmd_skid_data_en | win_cmd_skid_vld_clr;

	wire amb_rsp_consume       = p0_stage_done & poll_amb_rsp;
	wire amb_rsp_flop_rdy      = ~amb_rsp_skid_vld_q | ~amb_rsp_vld_q;
	wire amb_rsp_load_en       = _amb_rsp_r_vld & amb_rsp_flop_rdy;
	wire amb_rsp_skid_data_en  = amb_rsp_vld_q & ~amb_rsp_skid_vld_q & ~amb_rsp_consume;
	wire amb_rsp_skid_vld_clr  = amb_rsp_skid_vld_q & amb_rsp_consume;
	wire amb_rsp_skid_vld_en   = amb_rsp_skid_data_en | amb_rsp_skid_vld_clr;

	/* Output skid handshake */
	wire mem_req_skid_data_en    = mem_req_vld_q & ~mem_req_skid_vld_q & ~_mem_req_s_rdy;
	wire mem_req_skid_vld_clr    = mem_req_skid_vld_q & _mem_req_s_rdy;
	wire mem_req_skid_vld_en     = mem_req_skid_data_en | mem_req_skid_vld_clr;

	wire muldiv_req_skid_data_en = muldiv_req_vld_q & ~muldiv_req_skid_vld_q & ~_muldiv_req_s_rdy;
	wire muldiv_req_skid_vld_clr = muldiv_req_skid_vld_q & _muldiv_req_s_rdy;
	wire muldiv_req_skid_vld_en  = muldiv_req_skid_data_en | muldiv_req_skid_vld_clr;

	wire win_out_skid_data_en    = win_out_vld_q & ~win_out_skid_vld_q & ~_win_out_s_rdy;
	wire win_out_skid_vld_clr    = win_out_skid_vld_q & _win_out_s_rdy;
	wire win_out_skid_vld_en     = win_out_skid_data_en | win_out_skid_vld_clr;

	wire amb_req_skid_data_en    = amb_req_vld_q & ~amb_req_skid_vld_q & ~_amb_req_s_rdy;
	wire amb_req_skid_vld_clr    = amb_req_skid_vld_q & _amb_req_s_rdy;
	wire amb_req_skid_vld_en     = amb_req_skid_data_en | amb_req_skid_vld_clr;

	/* ========================================================================
	 * Sequential Registers
	 * ======================================================================== */

	integer idx;

	always @(posedge clk) begin
		if (p0_stage_done) begin
			p0_insn_q              <= insn_dat;
			p0_rs2_q               <= dec_rs2;
			p0_is_op_q             <= dec_is_op;
			p0_is_m_ext_q          <= dec_is_m_ext;
			p0_is_lui_q            <= dec_is_lui;
			p0_is_auipc_q          <= dec_is_auipc;
			p0_is_op_imm_q         <= dec_is_op_imm;
			p0_st_muldiv_rsp_q     <= st_muldiv_rsp;
			p0_md_res_q            <= md_res_dat;
			p0_md_vld_q            <= md_vld;
			p0_do_dma_rsp_q        <= do_dma_rsp;
			p0_no_insn_q           <= ~insn_vld;
			p0_sw_rst_q            <= sw_rst;
			p0_do_fetch_req_q      <= do_fetch_req;
			p0_st_fetch_rsp_q      <= active_run & st_fetch_rsp;
			p0_do_exec_win_out_q   <= do_exec_win_out;
			p0_do_muldiv_win_out_q <= do_muldiv_win_out;
			p0_do_fetch_rsp_q      <= do_fetch_rsp;
			p0_do_exec_q           <= do_exec;
			p0_do_muldiv_req_q     <= do_muldiv_req;
			p0_do_muldiv_rsp_q     <= do_muldiv_rsp;
			p0_hold_regs_q         <= do_hold_regs;
			p0_dma_err_q           <= do_dma_err;
		end

		if (rst_n_skid_data_en)    rst_n_skid_dat_q      <= rst_n_dat_q;
		if (rst_n_load_en)         rst_n_dat_q           <= _rst_n_r;
		if (mem_rdata_skid_data_en) mem_rdata_skid_dat_q <= mem_rdata_dat_q;
		if (mem_rdata_load_en)     mem_rdata_dat_q       <= _mem_rdata_r;
		if (muldiv_rsp_skid_data_en) muldiv_rsp_skid_dat_q <= muldiv_rsp_dat_q;
		if (muldiv_rsp_load_en)    muldiv_rsp_dat_q      <= _muldiv_rsp_r;
		if (win_cmd_skid_data_en)  win_cmd_skid_dat_q    <= win_cmd_dat_q;
		if (win_cmd_load_en)       win_cmd_dat_q         <= _win_cmd_r;
		if (amb_rsp_skid_data_en)  amb_rsp_skid_dat_q    <= amb_rsp_dat_q;
		if (amb_rsp_load_en)       amb_rsp_dat_q         <= _amb_rsp_r;

		if (mem_req_skid_data_en)  mem_req_skid_dat_q    <= mem_req_dat_q;
		if (mem_req_load_en)       mem_req_dat_q         <= mem_req_payload;
		if (muldiv_req_skid_data_en) muldiv_req_skid_dat_q <= muldiv_req_dat_q;
		if (muldiv_req_load_en)    muldiv_req_dat_q      <= muldiv_req_payload;
		if (win_out_skid_data_en)  win_out_skid_dat_q    <= win_out_dat_q;
		if (win_out_load_en)       win_out_dat_q         <= win_out_payload;
		if (amb_req_skid_data_en)  amb_req_skid_dat_q    <= amb_req_dat_q;
		if (amb_req_load_en)       amb_req_dat_q         <= amb_req_payload;
	end

	always @(posedge clk) begin
		if (!rst_n) begin
			p1_inputs_vld_q           <= 1'b0;
			fsm_q                     <= ST_IDLE;
			pc_word_q                 <= 30'd0;
			wcmd_pkt_word_q           <= 32'd0;
			wcmd_dma_addr_q           <= 40'd0;
			wcmd_dma_go_q             <= 1'b0;
			rd_latched_q              <= 5'd0;
			alu_res_q                 <= 32'd0;
			for (idx = 0; idx < 32; idx = idx + 1)
				regs_q[idx] <= 32'd0;

			rst_n_not_latched_q       <= 1'b1;
			mem_rdata_not_latched_q   <= 1'b1;
			muldiv_rsp_not_latched_q  <= 1'b1;
			win_cmd_not_latched_q     <= 1'b1;
			amb_rsp_not_latched_q     <= 1'b1;

			rst_n_vld_q               <= 1'b0;
			rst_n_skid_vld_q          <= 1'b0;
			mem_rdata_vld_q           <= 1'b0;
			mem_rdata_skid_vld_q      <= 1'b0;
			muldiv_rsp_vld_q          <= 1'b0;
			muldiv_rsp_skid_vld_q     <= 1'b0;
			win_cmd_vld_q             <= 1'b0;
			win_cmd_skid_vld_q        <= 1'b0;
			amb_rsp_vld_q             <= 1'b0;
			amb_rsp_skid_vld_q        <= 1'b0;

			mem_req_vld_q             <= 1'b0;
			mem_req_skid_vld_q        <= 1'b0;
			mem_req_already_done_q    <= 1'b0;
			muldiv_req_vld_q          <= 1'b0;
			muldiv_req_skid_vld_q     <= 1'b0;
			muldiv_req_already_done_q <= 1'b0;
			win_out_vld_q             <= 1'b0;
			win_out_skid_vld_q        <= 1'b0;
			win_out_already_done_q    <= 1'b0;
			amb_req_vld_q             <= 1'b0;
			amb_req_skid_vld_q        <= 1'b0;
			amb_req_already_done_q    <= 1'b0;
		end else begin
			if (p0_stage_done | p1_stage_done)
				p1_inputs_vld_q <= p0_stage_done;

			if (p0_stage_done)
				fsm_q <= fsm_d;
			if (pc_en)
				pc_word_q <= pc_d;
			if (wcmd_en) begin
				wcmd_pkt_word_q <= wcmd_pkt_word_d;
				wcmd_dma_addr_q <= wcmd_dma_addr_d;
			end
			if (p0_stage_done)
				wcmd_dma_go_q <= wcmd_dma_go_d;
			if (rd_latched_en)
				rd_latched_q <= rd_latched_d;
			if (alu_res_en)
				alu_res_q <= alu_res_d;
			if (regs_en) begin
				for (idx = 0; idx < 32; idx = idx + 1)
					regs_q[idx] <= regs_d[idx];
			end

			if (~rst_n_vld_any | p0_stage_done)
				rst_n_not_latched_q <= p0_stage_done;
			if ((~mem_rdata_vld_any & active_run & st_fetch_rsp) | p0_stage_done)
				mem_rdata_not_latched_q <= p0_stage_done;
			if ((~muldiv_rsp_vld_any & active_run & st_muldiv_rsp) | p0_stage_done)
				muldiv_rsp_not_latched_q <= p0_stage_done;
			if ((~win_cmd_vld_any & active_run & st_idle) | p0_stage_done)
				win_cmd_not_latched_q <= p0_stage_done;
			if ((~amb_rsp_vld_any & active_run & st_dma_rsp) | p0_stage_done)
				amb_rsp_not_latched_q <= p0_stage_done;

			if (rst_n_skid_vld_en)      rst_n_skid_vld_q      <= ~rst_n_skid_vld_q;
			if (rst_n_flop_rdy)         rst_n_vld_q           <= _rst_n_r_vld;
			if (mem_rdata_skid_vld_en)  mem_rdata_skid_vld_q  <= ~mem_rdata_skid_vld_q;
			if (mem_rdata_flop_rdy)     mem_rdata_vld_q       <= _mem_rdata_r_vld;
			if (muldiv_rsp_skid_vld_en) muldiv_rsp_skid_vld_q <= ~muldiv_rsp_skid_vld_q;
			if (muldiv_rsp_flop_rdy)    muldiv_rsp_vld_q      <= _muldiv_rsp_r_vld;
			if (win_cmd_skid_vld_en)    win_cmd_skid_vld_q    <= ~win_cmd_skid_vld_q;
			if (win_cmd_flop_rdy)       win_cmd_vld_q         <= _win_cmd_r_vld;
			if (amb_rsp_skid_vld_en)    amb_rsp_skid_vld_q    <= ~amb_rsp_skid_vld_q;
			if (amb_rsp_flop_rdy)       amb_rsp_vld_q         <= _amb_rsp_r_vld;

			if (mem_req_skid_vld_en)    mem_req_skid_vld_q    <= ~mem_req_skid_vld_q;
			if (mem_req_flop_rdy)       mem_req_vld_q         <= mem_req_vld_buf;
			if (mem_req_load_en | mem_req_sent)
				mem_req_already_done_q <= mem_req_load_en & ~mem_req_sent;

			if (muldiv_req_skid_vld_en) muldiv_req_skid_vld_q <= ~muldiv_req_skid_vld_q;
			if (muldiv_req_flop_rdy)    muldiv_req_vld_q      <= muldiv_req_vld_buf;
			if (muldiv_req_load_en | muldiv_req_sent)
				muldiv_req_already_done_q <= muldiv_req_load_en & ~muldiv_req_sent;

			if (win_out_skid_vld_en)    win_out_skid_vld_q    <= ~win_out_skid_vld_q;
			if (win_out_flop_rdy)       win_out_vld_q         <= win_out_vld_buf;
			if (win_out_load_en | win_out_sent)
				win_out_already_done_q <= win_out_load_en & ~win_out_sent;

			if (amb_req_skid_vld_en)    amb_req_skid_vld_q    <= ~amb_req_skid_vld_q;
			if (amb_req_flop_rdy)       amb_req_vld_q         <= amb_req_vld_buf;
			if (amb_req_load_en | amb_req_sent)
				amb_req_already_done_q <= amb_req_load_en & ~amb_req_sent;
		end
	end

	/* ========================================================================
	 * Boundary Channel Assignments
	 * ======================================================================== */

	assign _rst_n_r_rdy      = rst_n_flop_rdy;
	assign _mem_req_s        = mem_req_skid_vld_q ? mem_req_skid_dat_q : mem_req_dat_q;
	assign _mem_req_s_vld    = mem_req_vld_q | mem_req_skid_vld_q;
	assign _mem_rdata_r_rdy  = mem_rdata_flop_rdy;
	assign _muldiv_req_s     = muldiv_req_skid_vld_q ? muldiv_req_skid_dat_q : muldiv_req_dat_q;
	assign _muldiv_req_s_vld = muldiv_req_vld_q | muldiv_req_skid_vld_q;
	assign _muldiv_rsp_r_rdy = muldiv_rsp_flop_rdy;
	assign _win_cmd_r_rdy    = win_cmd_flop_rdy;
	assign _win_out_s        = win_out_skid_vld_q ? win_out_skid_dat_q : win_out_dat_q;
	assign _win_out_s_vld    = win_out_vld_q | win_out_skid_vld_q;
	assign _amb_req_s        = amb_req_skid_vld_q ? amb_req_skid_dat_q : amb_req_dat_q;
	assign _amb_req_s_vld    = amb_req_vld_q | amb_req_skid_vld_q;
	assign _amb_rsp_r_rdy    = amb_rsp_flop_rdy;

	wire unused_ok = &{
		1'b0, p0_do_fetch_rsp_q, p0_insn_q[6:0], wcmd_dat[73:0], amb_rsp_dat[522:0]
	};

endmodule

`default_nettype wire
