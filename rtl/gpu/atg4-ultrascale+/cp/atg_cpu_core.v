/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_core: 7-stage (F1, F2, D, X, M1, M2, W) RV32IM pipeline for the CP's
 * control processor, Machine mode only, single interrupt line, no CSRs.
 *
 * F1/F2 (atg_cpu_fetch): 2-cycle IMEM fetch with a 4-entry instruction queue.
 * D: combinational decode (atg_cpu_dec), 2R1W distributed-RAM register file,
 * X/M1/M2/W forwarding, load-use and MUL/DIV stalls, JAL redirect, and
 * pipeline drain for FENCE, MRET, WFI, and interrupts.
 * X: ALU/compare (atg_cpu_alu), branch/JALR resolution, address addition,
 * store-data alignment (including W-to-X late store data), and MUL/DIV start.
 * M1: registered DMEM request, alignment/range check, window wq issue, and
 * fault latching.
 * M2/W: 2-cycle DMEM read return, window read return, load shift/extension,
 * and register file writeback.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_core #(
	parameter HAS_RUN_REP = 0
) (
	input  wire        clk,
	input  wire        rst_n,
	input  wire        run,
	input  wire [4:0]  run_rep,
	output wire        stopped,
	input  wire        irq,
	/* Instruction port (IMEM, 2-cycle synchronous read) */
	output wire        i_en,
	output wire [31:0] i_addr,
	input  wire [31:0] i_rdata,
	/* DMEM data port (atg_cpu_mem, 2-cycle synchronous read) */
	output wire        m_en,
	output wire [3:0]  m_we,
	output wire [31:0] m_addr,
	output wire [31:0] m_wdata,
	input  wire [31:0] m_rdata,
	/* Control window port (atg_cpu_win wq) */
	output wire        w_req,
	output wire        w_write,
	output wire [5:0]  w_idx,
	output wire [31:0] w_wdata,
	input  wire [31:0] w_rdata,
	input  wire        wq_valid,
	input  wire        wq_uop,
	input  wire        uop_full,
	input  wire        wq_ld_s1,
	input  wire        wq_ld_s2,
	/* Faults (to atg_cpu_fw) */
	output reg         fault,
	output reg  [31:0] fault_pc,
	/* Diagnostics */
	output wire [31:0] curr_pc,
	output wire [3:0]  curr_mcause,
	output wire [31:0] curr_mepc,
	output wire        curr_in_irq,
	output wire        curr_faulted
);
	localparam [31:0] IRQ_VECTOR = 32'h0000_0010;
	localparam [3:0]  A_PASS_B   = 4'd10;

	/* Architectural state. */
	reg        irq_r;
	reg        in_irq;
	reg [31:0] mepc;
	reg [3:0]  mcause_q;
	reg        faulted;
	reg        fault_done;
	reg        pipe_empty_d1;

	/* Register file (2R1W distributed RAM; x0 reads as zero). */
	(* ram_style = "distributed" *) reg [31:0] rf [0:31];
	integer rf_init_i;
	initial begin
		for (rf_init_i = 0; rf_init_i < 32; rf_init_i = rf_init_i + 1)
			rf[rf_init_i] = 32'd0;
	end

	/* X stage registers. */
	reg        x_valid;
	reg [31:0] x_pc;
	reg [4:0]  x_rd;
	reg        x_use_rd;
	reg [3:0]  x_alu_op;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *)
`endif
	reg [31:0] x_op1;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *)
`endif
	reg [31:0] x_op2;
	reg [31:0] x_imm;
	reg [31:0] x_br_tgt;
	reg        x_br_mis;
	reg        x_is_load;
	reg        x_is_store;
	reg        x_is_branch;
	reg        x_is_jalr;
	reg        x_is_muldiv;
	reg [1:0]  x_mem_size;
	reg        x_mem_unsigned;
	reg [2:0]  x_br_op;
	reg [2:0]  x_muldiv_op;
	reg        x_pc_out;
	reg        x_illegal;
	reg        x_mis_jump;
	reg        x_st_late_w;
	reg        x_redir_done;

	/* M1 stage registers. */
	reg        m1_valid;
	reg [31:0] m1_pc;
	reg [4:0]  m1_rd;
	reg        m1_use_rd;
	reg [31:0] m1_res;
	reg        m1_is_load;
	reg        m1_is_store;
	reg        m1_is_win;
	reg        m1_is_win_op;
	reg        m1_is_win_ld;
	reg        m1_is_dmem_op;
	reg        m1_is_dmem_st;
	reg [1:0]  m1_mem_size;
	reg        m1_mem_unsigned;
	reg [31:0] m1_addr;
	reg [31:0] m1_wdata;
	reg [3:0]  m1_be;
	reg        m1_pc_out;
	reg        m1_illegal;
	reg        m1_mis_jump;

	/* M2 stage registers. */
	reg        m2_valid;
	reg [4:0]  m2_rd;
	reg        m2_use_rd;
	reg [31:0] m2_res;
	reg        m2_is_load;
	reg        m2_is_win;
	reg [1:0]  m2_mem_size;
	reg        m2_mem_unsigned;
	reg [1:0]  m2_addr_lo;
	reg        m2_fault;

	/* W stage registers. */
	reg        w_valid;
	reg [4:0]  w_rd;
	reg        w_use_rd;
	reg [31:0] w_res;
	reg        w_is_load;
	reg        w_is_win;
	reg [1:0]  w_mem_size;
	reg        w_mem_unsigned;
	reg [1:0]  w_addr_lo;
	reg        w_fault;

	/* MUL/DIV tracking registers. */
	reg [4:0]  md_rd;
	reg        md_use_rd;
	reg        md_killed;

	/* F1/F2: Instruction fetch and 4-entry queue. */
	wire        d_valid;
	wire        d_ready;
	wire [31:0] d_inst;
	wire [31:0] d_pc;
	wire        redir_valid;
	wire [31:0] redir_pc;

	wire        d_pc_out_pre;
	wire [31:0] d_pc4;
	wire        d_q_vld;
	wire [23:0] d_q_flags;
	atg_cpu_fetch u_fetch (
		.clk(clk),
		.rst_n(rst_n),
		.fetch_en(!faulted),
		.redir_valid(redir_valid),
		.redir_pc(redir_pc),
		.i_en(i_en),
		.i_addr(i_addr),
		.i_rdata(i_rdata),
		.d_valid(d_valid),
		.d_ready(d_ready),
		.d_inst(d_inst),
		.d_pc(d_pc),
		.d_pc4(d_pc4),
		.d_pc_out(d_pc_out_pre),
		.d_q_vld(d_q_vld),
		.d_q_flags(d_q_flags)
	);

	/* D: Combinational decode. */
	wire [4:0]  d_rs1, d_rs2, d_rd;
	wire        d_use_rs1, d_use_rs2, d_use_rd;
	wire [31:0] d_imm;
	wire [3:0]  d_alu_op;
	wire        d_alu_a_pc, d_alu_b_imm;
	wire        d_is_alu, d_is_load, d_is_store, d_is_branch;
	wire        d_is_jal, d_is_jalr, d_is_muldiv, d_is_fence;
	wire        d_is_mret, d_is_wfi, d_is_csr, d_illegal;
	wire [1:0]  d_mem_size;
	wire        d_mem_unsigned;
	wire [2:0]  d_br_op, d_muldiv_op;
	wire        d_is_div;

	atg_cpu_dec u_dec (
		.inst(d_inst),
		.rs1(d_rs1), .rs2(d_rs2), .rd(d_rd),
		.use_rs1(), .use_rs2(), .use_rd(),
		.imm(d_imm),
		.alu_op(), .alu_a_pc(), .alu_b_imm(),
		.is_alu(), .is_load(), .is_store(),
		.is_branch(), .is_jal(), .is_jalr(),
		.is_muldiv(), .is_fence(), .is_mret(),
		.is_wfi(), .is_csr(), .illegal(),
		.mem_size(d_mem_size), .mem_unsigned(d_mem_unsigned),
		.br_op(d_br_op), .muldiv_op(d_muldiv_op), .is_div()
	);

	assign {
		d_use_rd, d_alu_op, d_alu_a_pc, d_alu_b_imm,
		d_is_alu, d_is_load, d_is_branch, d_is_jal, d_is_jalr,
		d_is_muldiv, d_is_fence, d_is_mret, d_is_wfi, d_is_csr, d_illegal, d_is_div,
		d_use_rs1, d_use_rs2, d_is_store
	} = d_q_flags[22:1];

	wire [31:0] d_pc_imm;
	wire        d_pci_co;
	am_add #(.W(32)) u_d_pc_imm (
		.a(d_pc), .b(d_imm), .ci(1'b0), .s(d_pc_imm), .co(d_pci_co)
	);

	wire [31:0] d_imm_j = {{12{d_inst[31]}}, d_inst[19:12], d_inst[20], d_inst[30:21], 1'b0};
	wire [31:0] d_jal_tgt;
	wire        d_jalt_co;
	am_add #(.W(32)) u_d_jal_tgt (
		.a(d_pc), .b(d_imm_j), .ci(1'b0), .s(d_jal_tgt), .co(d_jalt_co)
	);

	/* Mask decoded attributes when PC is outside IMEM range. */
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire d_pc_out      = d_pc_out_pre;
	wire d_is_load_e   = d_is_load   && !d_pc_out;
	wire d_is_store_e  = d_is_store  && !d_pc_out;
	wire d_is_branch_e = d_is_branch && !d_pc_out;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire d_is_jal_e    = d_is_jal    && !d_pc_out;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire d_is_jalr_e   = d_is_jalr   && !d_pc_out;
	wire d_is_muldiv_e = d_is_muldiv && !d_pc_out;
	wire d_is_fence_e  = d_is_fence  && !d_pc_out;
	wire d_is_mret_e   = d_is_mret   && !d_pc_out;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire d_is_wfi_e    = d_is_wfi    && !d_pc_out;
	wire d_illegal_e   = d_illegal   && !d_pc_out;
	wire d_use_rs1_fast  = d_q_flags[3];
	wire d_use_rs2_fast  = d_q_flags[2];
	wire d_is_store_fast = d_q_flags[1];
	wire d_is_drain_fast = d_q_flags[0];
	wire d_use_rs2_nost_fast = d_q_flags[23];
	wire d_mis_jal     = d_is_jal_e  && (d_pc[0] || (d_pc[1] ^ d_inst[21]));
	wire d_br_mis      = d_pc[0] || (d_pc[1] ^ d_inst[8]);
	wire d_mis_mret    = d_is_mret_e && (mepc[1:0] != 2'b00);
	wire d_use_rd_e    = d_use_rd    && !d_pc_out && !d_mis_jal;

	/* M1: Stall, DMEM port, range/alignment checks, and window issue. */
	wire m1_win_ld_stall  = m1_is_win_ld && !wq_ld_s2;
	wire m1_win_uop_stall = m1_is_win_op && wq_uop && uop_full;
	wire m1_stall         = m1_win_ld_stall || m1_win_uop_stall;

	assign m_en    = m1_is_dmem_op && !faulted;
	assign m_we    = {4{m1_is_dmem_st && !faulted}} & m1_be;
	assign m_addr  = m1_addr;
	assign m_wdata = m1_wdata;

	wire m1_is_mem    = m1_is_load || m1_is_store;
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg  m1_in_dmem_r, m1_in_win_r, m1_mis_mem_r;
	wire m1_mis_mem   = m1_mis_mem_r;
	wire m1_in_dmem   = m1_in_dmem_r;
	wire m1_in_win    = m1_in_win_r;
`else
	wire m1_mis_mem   = m1_is_mem && (
		((m1_mem_size == 2'd1) && m1_addr[0]) ||
		((m1_mem_size == 2'd2) && (m1_addr[1:0] != 2'b00)));
	wire m1_in_dmem   = (m1_addr[31:16] == 16'h0002);
	wire m1_in_win    = (m1_addr[31:8]  == 24'hF00000);
`endif
	wire m1_unmapped  = m1_is_mem && (m1_is_win ? !m1_in_win : !m1_in_dmem);
	wire m1_fault_any = m1_pc_out || m1_illegal || m1_mis_jump || m1_mis_mem || m1_unmapped;
	wire [3:0] m1_fault_cause =
		m1_pc_out   ? 4'd1 :
		m1_illegal  ? 4'd2 :
		m1_mis_jump ? 4'd0 :
		m1_mis_mem  ? (m1_is_load ? 4'd4 : 4'd6) :
		              (m1_is_load ? 4'd5 : 4'd7);
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire m1_do_fault  = m1_valid && m1_fault_any && !faulted;

	assign w_req   = m1_is_win_op && !m1_fault_any && !faulted && !wq_ld_s1 && !wq_ld_s2;
	assign w_write = m1_is_store;
	assign w_idx   = m1_addr[7:2];
	assign w_wdata = m1_wdata;

	/* W: Load alignment/extension and MUL/DIV writeback selection. */
	wire        md_busy, md_done;
	wire [31:0] md_y;
	wire        md_wb = md_done && !md_killed;

	wire [31:0] w_raw_rdata = w_is_win ? w_rdata : m_rdata;
	wire [31:0] w_ld_sh =
		(w_addr_lo == 2'd0) ? w_raw_rdata :
		(w_addr_lo == 2'd1) ? {8'd0,  w_raw_rdata[31:8]}  :
		(w_addr_lo == 2'd2) ? {16'd0, w_raw_rdata[31:16]} :
		                      {24'd0, w_raw_rdata[31:24]};
	reg [31:0] w_ld_val;
	always @(*) begin
		case ({w_mem_unsigned, w_mem_size})
		3'b000:  w_ld_val = {{24{w_ld_sh[7]}},  w_ld_sh[7:0]};
		3'b001:  w_ld_val = {{16{w_ld_sh[15]}}, w_ld_sh[15:0]};
		3'b100:  w_ld_val = {24'd0, w_ld_sh[7:0]};
		3'b101:  w_ld_val = {16'd0, w_ld_sh[15:0]};
		default: w_ld_val = w_ld_sh;
		endcase
	end

	wire        w_use_rd_eff = md_wb ? md_use_rd : (w_valid && w_use_rd);
	wire [4:0]  w_rd_eff     = md_wb ? md_rd : w_rd;
	wire [31:0] w_val        = md_wb ? md_y : (w_is_load ? w_ld_val : w_res);

	always @(posedge clk) begin
		if (w_use_rd_eff)
			rf[w_rd_eff] <= w_val;
	end

	/* X: ALU, branch/JALR resolution, address addition, store align, MUL/DIV start. */
	wire [31:0] x_alu_y;
	wire        alu_eq, alu_lt, alu_ltu;
	atg_cpu_alu #(.NO_SHIFT(0), .SHARED_ADDSUB(0)) u_alu (
		.op(x_alu_op), .a(x_op1), .b(x_op2),
		.y(x_alu_y), .eq(alu_eq), .lt(alu_lt), .ltu(alu_ltu)
	);

	wire [31:0] x_ea;
	wire        x_ea_co;
	am_add #(.W(32)) u_x_ea (
		.a(x_op1), .b(x_imm), .ci(1'b0), .s(x_ea), .co(x_ea_co)
	);

	reg x_br_cond;
	always @(*) begin
		case (x_br_op)
		3'd0:    x_br_cond = alu_eq;
		3'd1:    x_br_cond = !alu_eq;
		3'd4:    x_br_cond = alu_lt;
		3'd5:    x_br_cond = !alu_lt;
		3'd6:    x_br_cond = alu_ltu;
		3'd7:    x_br_cond = !alu_ltu;
		default: x_br_cond = 1'b0;
		endcase
	end

	wire        x_br_taken     = x_valid && !faulted && x_is_branch && x_br_cond;
	wire        x_jalr_taken   = x_valid && !faulted && x_is_jalr;
	wire        x_jump_taken   = x_br_taken || x_jalr_taken;
	wire [31:0] x_jump_tgt     = x_is_jalr ? {x_ea[31:1], 1'b0} : x_br_tgt;
	wire        x_mis_jump_now = (x_br_taken && x_br_mis) || (x_jalr_taken && x_ea[1]);
	wire        x_br_use_ltu   = x_br_op[2] && (x_br_op[1] || (x_op1[31] == x_op2[31]));
	wire        x_br_cond_nolt = (x_br_op[2:1] == 2'b00) ? (alu_eq ^ x_br_op[0]) :
		(x_br_op[2] ? (x_op1[31] ^ x_br_op[0]) : 1'b0);
	wire        x_br_cond_fast = x_br_use_ltu ? (alu_ltu ^ x_br_op[0]) : x_br_cond_nolt;
	wire        x_br_redir_en  = x_valid && !faulted && x_is_branch && !x_br_mis && !x_redir_done;
	wire        x_jalr_redir_en = x_jalr_taken && !x_ea[1] && !x_redir_done;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire        x_take_redir   = (x_br_redir_en && x_br_cond_fast) || x_jalr_redir_en;
	wire        x_flush_d      = (x_jump_taken && !x_redir_done) || (x_valid && !faulted && x_mis_jump);

	/* Store data alignment (selecting late W load data when x_st_late_w is set). */
	wire [31:0] x_st_src = x_st_late_w ? w_val : x_op2;
	reg  [31:0] x_st_wdata;
	reg  [3:0]  x_st_be;
	always @(*) begin
		case (x_mem_size)
		2'd0: begin
			x_st_wdata = {4{x_st_src[7:0]}};
			x_st_be    = (x_ea[1:0] == 2'd0) ? 4'b0001 :
			             (x_ea[1:0] == 2'd1) ? 4'b0010 :
			             (x_ea[1:0] == 2'd2) ? 4'b0100 : 4'b1000;
		end
		2'd1: begin
			x_st_wdata = {2{x_st_src[15:0]}};
			x_st_be    = x_ea[1] ? 4'b1100 : 4'b0011;
		end
		default: begin
			x_st_wdata = x_st_src;
			x_st_be    = 4'b1111;
		end
		endcase
	end

	/* MUL/DIV unit: started once when X is not stalled. */
	wire md_start = x_valid && x_is_muldiv && !m1_stall && !faulted;
	atg_cpu_muldiv u_muldiv (
		.clk(clk), .rst_n(rst_n),
		.start(md_start), .op(x_muldiv_op), .a(x_op1), .b(x_op2),
		.busy(md_busy), .done(md_done), .y(md_y)
	);

	/* D: Register file read, forwarding, load-use hazard, and control. */
	wire [31:0] rf_rs1 = (d_rs1 == 5'd0) ? 32'd0 : rf[d_rs1];
	wire [31:0] rf_rs2 = (d_rs2 == 5'd0) ? 32'd0 : rf[d_rs2];

`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire hit_x_1  = x_valid  && x_use_rd  && (d_rs1 == x_rd);
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire hit_m1_1 = m1_valid && m1_use_rd && (d_rs1 == m1_rd);
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire hit_m2_1 = m2_valid && m2_use_rd && (d_rs1 == m2_rd);
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire hit_w_1  = w_use_rd_eff && (d_rs1 == w_rd_eff);

`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire hit_x_2  = x_valid  && x_use_rd  && (d_rs2 == x_rd);
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire hit_m1_2 = m1_valid && m1_use_rd && (d_rs2 == m1_rd);
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire hit_m2_2 = m2_valid && m2_use_rd && (d_rs2 == m2_rd);
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire hit_w_2  = w_use_rd_eff && (d_rs2 == w_rd_eff);

	wire match_x_1  = hit_x_1;
	wire match_m1_1 = !hit_x_1 && hit_m1_1;
	wire match_m2_1 = !hit_x_1 && !hit_m1_1 && hit_m2_1;

	wire match_x_2  = hit_x_2;
	wire match_m1_2 = !hit_x_2 && hit_m1_2;
	wire match_m2_2 = !hit_x_2 && !hit_m1_2 && hit_m2_2;

	wire [31:0] fwd_rs1 =
		hit_x_1  ? x_alu_y :
		hit_m1_1 ? m1_res  :
		hit_m2_1 ? m2_res  :
		hit_w_1  ? w_val   : rf_rs1;
	wire [31:0] fwd_rs2 =
		hit_x_2  ? x_alu_y :
		hit_m1_2 ? m1_res  :
		hit_m2_2 ? m2_res  :
		hit_w_2  ? w_val   : rf_rs2;

	wire [31:0] d_op1      = d_alu_a_pc ? d_pc : fwd_rs1;
	wire [31:0] d_op2      = d_alu_b_imm ? d_imm : ((d_is_jal_e || d_is_jalr_e) ? d_pc4 : fwd_rs2);
	wire [3:0]  d_alu_op_e = (d_is_jal_e || d_is_jalr_e) ? A_PASS_B : d_alu_op;

	wire x_is_win_op   = x_valid && (x_is_load || x_is_store) && x_op1[31];
	wire ld_any_1      = (match_x_1 && x_is_load) || (match_m1_1 && m1_is_load) || (match_m2_1 && m2_is_load);
	wire ld_xm1_2      = (match_x_2 && x_is_load) || (match_m1_2 && m1_is_load);
	wire ld_m2_2       = match_m2_2 && m2_is_load;
	wire ld_m2_2_win   = ld_m2_2 && x_is_win_op;
	wire d_ld_stall    = !d_pc_out && (
		(d_use_rs1_fast && ld_any_1) ||
		(d_use_rs2_fast && ld_xm1_2) ||
		(d_use_rs2_nost_fast && ld_m2_2) ||
		(d_is_store_fast && ld_m2_2_win));
	wire d_st_late_w   = (d_is_store_fast && !d_pc_out) && match_m2_2 && m2_is_load;

	wire run_b         = (HAS_RUN_REP != 0) ? run_rep[0] : run;
	wire pipe_empty    = !x_valid && !m1_valid && !m2_valid && !w_valid &&
		!wq_valid && !md_busy && !md_done;
	wire drained       = pipe_empty && pipe_empty_d1;
	wire d_irq_want    = irq_r && !in_irq;
	wire d_is_drain_op = d_is_drain_fast && !d_pc_out;
	wire d_need_drain  = d_irq_want || d_is_drain_op;
	wire d_md_stall    = (x_valid && x_is_muldiv) || md_busy;

	wire d_can_act_raw = d_valid && run_b && !faulted && !m1_stall;
	wire d_can_act     = d_can_act_raw && !x_flush_d;
	wire d_take_irq    = d_can_act_raw && d_irq_want && drained;
	wire d_do_fence    = d_can_act && !d_irq_want && d_is_fence_e && drained;
	wire d_do_mret     = d_can_act && !d_irq_want && d_is_mret_e && !d_mis_mret && drained;
	wire d_do_mis_mret = d_can_act && !d_irq_want && d_is_mret_e && d_mis_mret && drained;
	wire d_do_wfi_nop  = d_can_act && !d_irq_want && d_is_wfi_e && irq_r && drained;
	wire d_issue       = d_can_act && !d_need_drain && !d_md_stall && !d_ld_stall;
	wire d_jal_redir   = d_can_act && !d_irq_want && !d_md_stall && d_is_jal_e && !d_mis_jal;

	assign d_ready     = d_can_act_raw && (
		(!d_need_drain && !d_md_stall && !d_ld_stall) ||
		(!d_irq_want && (d_is_fence_e || (d_is_mret_e && d_mis_mret) || (d_is_wfi_e && irq_r)) && drained));
	assign redir_valid = x_take_redir || d_take_irq || d_do_mret || d_jal_redir;
	assign redir_pc    =
		x_take_redir ? x_jump_tgt :
		d_take_irq   ? IRQ_VECTOR :
		d_do_mret    ? mepc :
		               d_jal_tgt;

	assign stopped      = fault_done || (!run_b && pipe_empty);
	assign curr_pc      = faulted ? fault_pc : (m1_valid ? m1_pc : (x_valid ? x_pc : d_pc));
	assign curr_mcause  = mcause_q;
	assign curr_mepc    = mepc;
	assign curr_in_irq  = in_irq;
	assign curr_faulted = faulted;

	/* Pipeline registers. */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			irq_r           <= 1'b0;
			in_irq          <= 1'b0;
			mepc            <= 32'd0;
			mcause_q        <= 4'd0;
			faulted         <= 1'b0;
			fault_done      <= 1'b0;
			fault           <= 1'b0;
			fault_pc        <= 32'd0;
			pipe_empty_d1   <= 1'b0;

			x_valid         <= 1'b0;
			x_pc            <= 32'd0;
			x_rd            <= 5'd0;
			x_use_rd        <= 1'b0;
			x_alu_op        <= 4'd0;
			x_op1           <= 32'd0;
			x_op2           <= 32'd0;
			x_imm           <= 32'd0;
			x_br_tgt        <= 32'd0;
			x_br_mis        <= 1'b0;
			x_is_load       <= 1'b0;
			x_is_store      <= 1'b0;
			x_is_branch     <= 1'b0;
			x_is_jalr       <= 1'b0;
			x_is_muldiv     <= 1'b0;
			x_mem_size      <= 2'd0;
			x_mem_unsigned  <= 1'b0;
			x_br_op         <= 3'd0;
			x_muldiv_op     <= 3'd0;
			x_pc_out        <= 1'b0;
			x_illegal       <= 1'b0;
			x_mis_jump      <= 1'b0;
			x_st_late_w     <= 1'b0;
			x_redir_done    <= 1'b0;

			m1_valid        <= 1'b0;
			m1_pc           <= 32'd0;
			m1_rd           <= 5'd0;
			m1_use_rd       <= 1'b0;
			m1_res          <= 32'd0;
			m1_is_load      <= 1'b0;
			m1_is_store     <= 1'b0;
			m1_is_win       <= 1'b0;
			m1_is_win_op    <= 1'b0;
			m1_is_win_ld    <= 1'b0;
			m1_is_dmem_op   <= 1'b0;
			m1_is_dmem_st   <= 1'b0;
			m1_mem_size     <= 2'd0;
			m1_mem_unsigned <= 1'b0;
			m1_addr         <= 32'd0;
			m1_wdata        <= 32'd0;
			m1_be           <= 4'd0;
			m1_pc_out       <= 1'b0;
			m1_illegal      <= 1'b0;
			m1_mis_jump     <= 1'b0;
`ifdef SYNTH_KINTEX_ULTRASCALE
			m1_in_dmem_r    <= 1'b0;
			m1_in_win_r     <= 1'b0;
			m1_mis_mem_r    <= 1'b0;
`endif

			m2_valid        <= 1'b0;
			m2_rd           <= 5'd0;
			m2_use_rd       <= 1'b0;
			m2_res          <= 32'd0;
			m2_is_load      <= 1'b0;
			m2_is_win       <= 1'b0;
			m2_mem_size     <= 2'd0;
			m2_mem_unsigned <= 1'b0;
			m2_addr_lo      <= 2'd0;
			m2_fault        <= 1'b0;

			w_valid         <= 1'b0;
			w_rd            <= 5'd0;
			w_use_rd        <= 1'b0;
			w_res           <= 32'd0;
			w_is_load       <= 1'b0;
			w_is_win        <= 1'b0;
			w_mem_size      <= 2'd0;
			w_mem_unsigned  <= 1'b0;
			w_addr_lo       <= 2'd0;
			w_fault         <= 1'b0;

			md_rd           <= 5'd0;
			md_use_rd       <= 1'b0;
			md_killed       <= 1'b0;
		end else begin
			irq_r         <= irq;
			pipe_empty_d1 <= pipe_empty;
			fault         <= 1'b0;

			/* Interrupt and fault state. */
			if (m1_do_fault) begin
				faulted  <= 1'b1;
				fault_pc <= m1_pc;
				mcause_q <= m1_fault_cause;
			end else if (d_take_irq) begin
				mepc     <= d_is_wfi_e ? d_pc4 : d_pc;
				in_irq   <= 1'b1;
				mcause_q <= 4'd11;
			end else if (d_do_mret) begin
				in_irq   <= 1'b0;
			end

			if (w_fault) begin
				fault      <= 1'b1;
				fault_done <= 1'b1;
			end

			/* MUL/DIV metadata latch on start. */
			if (md_start) begin
				md_rd     <= x_rd;
				md_use_rd <= x_use_rd;
				md_killed <= m1_do_fault;
			end

			/* W stage (never stalls). */
			w_fault <= m2_fault;
			w_valid <= m2_valid;
			if (m2_valid) begin
				w_rd           <= m2_rd;
				w_use_rd       <= m2_use_rd;
				w_res          <= m2_res;
				w_is_load      <= m2_is_load;
				w_is_win       <= m2_is_win;
				w_mem_size     <= m2_mem_size;
				w_mem_unsigned <= m2_mem_unsigned;
				w_addr_lo      <= m2_addr_lo;
			end else begin
				w_use_rd       <= 1'b0;
				w_is_load      <= 1'b0;
			end

			/* M2 stage (never stalls; bubble on M1 stall or fault). */
			m2_fault <= m1_do_fault;
			if (m1_valid && !m1_stall && !m1_do_fault && !faulted) begin
				m2_valid        <= 1'b1;
				m2_rd           <= m1_rd;
				m2_use_rd       <= m1_use_rd;
				m2_res          <= m1_res;
				m2_is_load      <= m1_is_load;
				m2_is_win       <= m1_is_win;
				m2_mem_size     <= m1_mem_size;
				m2_mem_unsigned <= m1_mem_unsigned;
				m2_addr_lo      <= m1_addr[1:0];
			end else begin
				m2_valid        <= 1'b0;
				m2_use_rd       <= 1'b0;
				m2_is_load      <= 1'b0;
			end

			/* M1 stage (stalls on window load or full UOP FIFO; cleared on fault). */
			if (faulted || m1_do_fault) begin
				m1_valid      <= 1'b0;
				m1_use_rd     <= 1'b0;
				m1_is_load    <= 1'b0;
				m1_is_store   <= 1'b0;
				m1_is_win_op  <= 1'b0;
				m1_is_win_ld  <= 1'b0;
				m1_is_dmem_op <= 1'b0;
				m1_is_dmem_st <= 1'b0;
			end else if (!m1_stall) begin
				if (x_valid && !x_is_muldiv) begin
					m1_valid        <= 1'b1;
					m1_pc           <= x_pc;
					m1_rd           <= x_rd;
					m1_use_rd       <= x_use_rd && !x_mis_jump_now && !x_mis_jump;
					m1_res          <= x_alu_y;
					m1_is_load      <= x_is_load;
					m1_is_store     <= x_is_store;
					m1_is_win       <= x_op1[31];
					m1_is_win_op    <= (x_is_load || x_is_store) && x_op1[31];
					m1_is_win_ld    <= x_is_load && x_op1[31];
					m1_is_dmem_op   <= (x_is_load || x_is_store) && !x_op1[31];
					m1_is_dmem_st   <= x_is_store && !x_op1[31];
					m1_mem_size     <= x_mem_size;
					m1_mem_unsigned <= x_mem_unsigned;
					m1_addr         <= x_ea;
`ifdef SYNTH_KINTEX_ULTRASCALE
					m1_in_dmem_r    <= (x_ea[31:16] == 16'h0002);
					m1_in_win_r     <= (x_ea[31:8]  == 24'hF00000);
					m1_mis_mem_r    <= (x_is_load || x_is_store) && (((x_mem_size == 2'd1) && x_ea[0]) || ((x_mem_size == 2'd2) && (x_ea[1:0] != 2'b00)));
`endif
					m1_wdata        <= x_st_wdata;
					m1_be           <= x_st_be;
					m1_pc_out       <= x_pc_out;
					m1_illegal      <= x_illegal;
					m1_mis_jump     <= x_mis_jump || x_mis_jump_now;
				end else begin
					m1_valid        <= 1'b0;
					m1_use_rd       <= 1'b0;
					m1_is_load      <= 1'b0;
					m1_is_store     <= 1'b0;
					m1_is_win_op    <= 1'b0;
					m1_is_win_ld    <= 1'b0;
					m1_is_dmem_op   <= 1'b0;
					m1_is_dmem_st   <= 1'b0;
				end
			end

			/* X stage data registers (updated whenever X is not stalled). */
			if (!m1_stall) begin
				x_pc           <= d_pc;
				x_rd           <= d_rd;
				x_alu_op       <= d_alu_op_e;
				x_op1          <= d_op1;
				x_op2          <= d_op2;
				x_imm          <= d_imm;
				x_br_tgt       <= d_pc_imm;
				x_br_mis       <= d_br_mis;
				x_mem_size     <= d_mem_size;
				x_mem_unsigned <= d_mem_unsigned;
				x_br_op        <= d_br_op;
				x_muldiv_op    <= d_muldiv_op;
				x_pc_out       <= d_pc_out;
				x_illegal      <= d_illegal_e;
			end

			/* X stage control registers (stalls with M1; retains redirect-done while stalled). */
			if (faulted || m1_do_fault) begin
				x_valid      <= 1'b0;
				x_use_rd     <= 1'b0;
				x_is_load    <= 1'b0;
				x_is_store   <= 1'b0;
				x_is_branch  <= 1'b0;
				x_is_jalr    <= 1'b0;
				x_is_muldiv  <= 1'b0;
				x_mis_jump   <= 1'b0;
				x_st_late_w  <= 1'b0;
				x_redir_done <= 1'b0;
			end else if (!m1_stall) begin
				if (d_issue) begin
					x_valid      <= 1'b1;
					x_use_rd     <= d_use_rd_e;
					x_is_load    <= d_is_load_e;
					x_is_store   <= d_is_store_e;
					x_is_branch  <= d_is_branch_e;
					x_is_jalr    <= d_is_jalr_e;
					x_is_muldiv  <= d_is_muldiv_e;
					x_mis_jump   <= d_mis_jal;
					x_st_late_w  <= d_st_late_w;
					x_redir_done <= 1'b0;
				end else if (d_do_mis_mret) begin
					x_valid      <= 1'b1;
					x_use_rd     <= 1'b0;
					x_is_load    <= 1'b0;
					x_is_store   <= 1'b0;
					x_is_branch  <= 1'b0;
					x_is_jalr    <= 1'b0;
					x_is_muldiv  <= 1'b0;
					x_mis_jump   <= 1'b1;
					x_st_late_w  <= 1'b0;
					x_redir_done <= 1'b0;
				end else begin
					x_valid      <= 1'b0;
					x_use_rd     <= 1'b0;
					x_is_load    <= 1'b0;
					x_is_store   <= 1'b0;
					x_is_branch  <= 1'b0;
					x_is_jalr    <= 1'b0;
					x_is_muldiv  <= 1'b0;
					x_mis_jump   <= 1'b0;
					x_st_late_w  <= 1'b0;
					x_redir_done <= 1'b0;
				end
			end else if (x_take_redir) begin
				x_redir_done <= 1'b1;
			end
		end
	end

	wire unused_ok = &{1'b0, run, run_rep, d_is_alu, d_is_csr, d_is_div,
		d_do_fence, d_do_wfi_nop,
		d_pci_co, d_jalt_co, x_ea_co};
endmodule

`default_nettype wire
