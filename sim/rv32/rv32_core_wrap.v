/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * rv32_core_wrap: testbench wrapper connecting the existing atg_cpu_core,
 * atg_cpu_mem (32K IMEM / 16K DMEM), atg_cpu_win, and atg_cpu_dma to a
 * stage-agnostic retired-instruction trace interface for ISS lockstep checking.
 */

`timescale 1ns / 1ps
`default_nettype none

module rv32_core_wrap (
	input  wire        clk,
	input  wire        rst_n,
	input  wire        mem_rst_n,
	input  wire        run,
	/* Testbench memory loader (active while tb_ld_en == 1 and core in reset) */
	input  wire        tb_ld_en,
	input  wire        tb_ld_we,
	input  wire        tb_ld_imem,
	input  wire [31:0] tb_ld_addr,
	input  wire [31:0] tb_ld_wdata,
	/* Window / CP environment inputs */
	input  wire        v_valid,
	input  wire [31:0] v_addr,
	input  wire [15:0] v_dwords,
	input  wire [7:0]  v_tag,
	input  wire [31:0] v_hdr,
	input  wire [31:0] bind_epoch,
	output wire        v_done,
	input  wire        fw_ready,
	output wire        fw_valid,
	output wire [31:0] fw_data,
	output wire        fw_last,
	output wire        fw_active,
	input  wire [31:0] fence_last,
	input  wire        fence_ev,
	input  wire        halt_req,
	output wire        ev_result,
	output wire        win_stall,
	output wire        dma_wait,
	/* AMB client port (for atg_cpu_dma) */
	output wire        req_valid,
	input  wire        req_ready,
	output wire        req_write,
	output wire [26:0] req_line,
	output wire [31:0] req_be,
	output wire [255:0] req_wdata,
	output wire [7:0]  req_tag,
	input  wire        rsp_valid,
	input  wire        rsp_write,
	input  wire [7:0]  rsp_tag,
	input  wire [255:0] rsp_rdata,
	input  wire        rsp_error,
	/* Core status pins */
	output wire        core_stopped,
	output wire        core_fault,
	output wire [31:0] core_fault_pc,
	output wire [3:0]  core_mcause,
	output wire        core_in_irq,
	output wire        core_irq_line,
	output wire        core_i_en,
	output wire        core_d_valid,
	/* Stage-agnostic retired-instruction trace interface */
	output wire        ret_valid,
	output wire        ret_irq,
	output wire [31:0] ret_pc,
	output wire [31:0] ret_inst,
	output wire        ret_rd_we,
	output wire [4:0]  ret_rd,
	output wire [31:0] ret_rd_val,
	output wire        ret_mem_v,
	output wire        ret_mem_wr,
	output wire [31:0] ret_mem_addr,
	output wire [31:0] ret_mem_wdata,
	output wire [3:0]  ret_mem_be,
	output wire [1:0]  ret_mem_size,
	output wire [31:0] ret_mem_rdata,
	output wire        ret_fault,
	output wire [3:0]  ret_fault_cause,
	/* Window bus chronological snoop */
	output wire        win_bus_v,
	output wire        win_bus_wr,
	output wire [31:0] win_bus_addr,
	output wire [31:0] win_bus_wdata,
	output wire [3:0]  win_bus_be,
	output wire [31:0] win_bus_rdata,
	/* DMA DMEM write snoop (keeps ISS DMEM synchronized during concurrent DMA) */
	output wire        dma_dmem_wr_v,
	output wire [31:0] dma_dmem_wr_addr,
	output wire [31:0] dma_dmem_wr_data,
	output wire        dma_is_read,
	output wire        dma_is_write
);
	wire i_en;
	wire [31:0] i_addr, i_rdata;
	wire d_valid, d_write, d_ready;
	wire [31:0] d_addr, d_wdata, d_rdata;
	wire [3:0] d_be;
	wire m_en;
	wire [3:0] m_we;
	wire [31:0] m_addr, m_wdata, m_rdata;
	wire sb_we, sb_re;
	wire [5:0] sb_idx;
	wire [35:0] sb_idx_rep;
	wire [31:0] sb_wdata, sb_wdata_fw, dma_rdata;
	wire [5:0] pkt_slot;
	wire [9:0] st_ridx;
	wire core_irq;
	wire dma_x_en, dma_x_we, dma_x_imem;
	wire [31:0] dma_x_addr, dma_x_wdata, x_rdata;

	/* Deterministic STATE model (data registered 1 cycle after st_ridx). */
	reg [31:0] st_rdata_r;
	always @(posedge clk or negedge mem_rst_n) begin
		if (!mem_rst_n)
			st_rdata_r <= 32'd0;
		else
			st_rdata_r <= {22'h2ABCD1, st_ridx};
	end

	wire x_en_m    = tb_ld_en ? 1'b1        : dma_x_en;
	wire x_we_m    = tb_ld_en ? tb_ld_we    : dma_x_we;
	wire x_imem_m  = tb_ld_en ? tb_ld_imem  : dma_x_imem;
	wire [31:0] x_addr_m  = tb_ld_en ? tb_ld_addr  : dma_x_addr;
	wire [31:0] x_wdata_m = tb_ld_en ? tb_ld_wdata : dma_x_wdata;

	atg_cpu_core u_core (
		.clk(clk), .rst_n(rst_n), .run(run), .run_rep({5{run}}),
		.stopped(core_stopped), .irq(core_irq),
		.i_en(i_en), .i_addr(i_addr), .i_rdata(i_rdata),
		.d_valid(d_valid), .d_write(d_write), .d_addr(d_addr),
		.d_wdata(d_wdata), .d_be(d_be), .d_ready(d_ready), .d_rdata(d_rdata),
		.fault(core_fault), .fault_pc(core_fault_pc),
		.curr_pc(), .curr_mcause(core_mcause), .curr_mepc(),
		.curr_in_irq(core_in_irq), .curr_faulted()
	);

	atg_cpu_mem #(
		.IMEM_WORDS(32768),
		.DMEM_WORDS(16384)
	) u_mem (
		.clk(clk), .rst_n(mem_rst_n),
		.i_en(i_en), .i_addr(i_addr), .i_rdata(i_rdata),
		.d_en(m_en), .d_we(m_we), .d_addr(m_addr), .d_wdata(m_wdata), .d_rdata(m_rdata),
		.x_en(x_en_m), .x_we(x_we_m), .x_imem(x_imem_m),
		.x_addr(x_addr_m), .x_wdata(x_wdata_m), .x_rdata(x_rdata)
	);

	atg_cpu_win u_win (
		.clk(clk), .rst_n(rst_n),
		.d_valid(d_valid), .d_write(d_write), .d_addr(d_addr),
		.d_wdata(d_wdata), .d_be(d_be), .d_ready(d_ready), .d_rdata(d_rdata),
		.m_en(m_en), .m_we(m_we), .m_addr(m_addr), .m_wdata(m_wdata), .m_rdata(m_rdata),
		.sb_we(sb_we), .sb_re(sb_re), .sb_idx(sb_idx), .sb_idx_rep(sb_idx_rep),
		.sb_wdata(sb_wdata), .sb_wdata_fw(sb_wdata_fw),
		.dma_rdata(dma_rdata), .fw_rdata(32'd0),
		.v_valid(v_valid), .v_addr(v_addr), .v_addr_hi(32'd0),
		.v_dwords(v_dwords), .v_tag(v_tag), .v_hdr(v_hdr), .bind_epoch(bind_epoch),
		.v_done(v_done),
		.fw_valid(fw_valid), .fw_ready(fw_ready), .fw_data(fw_data),
		.fw_last(fw_last), .fw_active(fw_active), .fw_side(),
		.v_slot(6'd0), .pkt_slot(pkt_slot),
		.st_ridx(st_ridx), .st_rdata(st_rdata_r),
		.fence_last(fence_last), .fence_ev(fence_ev), .halt_req(halt_req),
		.irq(core_irq), .ev_result(ev_result), .stall(win_stall),
		.wdt_hold_fw(), .fw_prot_zero_done()
	);

	atg_cpu_dma #(.ADDR_W(32), .LINE_BYTES(32), .LINE_SHIFT(5)) u_dma (
		.clk(clk), .rst_n(rst_n),
		.sb_we(sb_we), .sb_re(sb_re), .sb_idx(sb_idx), .sb_idx_rep(36'd0),
		.sb_wdata(sb_wdata), .sb_rdata(dma_rdata),
		.ld_start(1'b0), .ld_imem(1'b0), .ld_addr(32'd0), .ld_words(32'd0),
		.ld_done(), .ld_error(),
		.x_en(dma_x_en), .x_we(dma_x_we), .x_imem(dma_x_imem),
		.x_addr(dma_x_addr), .x_wdata(dma_x_wdata), .x_rdata(x_rdata),
		.wait_amb(dma_wait),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.req_chk(), .req_tbl(), .req_slot(), .req_nocache(), .req_prot(),
		.dma_slot(pkt_slot),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error)
	);

	/* Monitor raw 32-bit instruction in E stage and last data-bus read word. */
	reg [31:0] inst_e_mon;
	reg [31:0] last_d_rdata_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			inst_e_mon     <= 32'd0;
			last_d_rdata_r <= 32'd0;
		end else begin
			if (u_core.d_adv)
				inst_e_mon <= u_core.d_inst;
			if (d_valid && d_ready)
				last_d_rdata_r <= d_rdata;
		end
	end

	wire ev_norm  = u_core.e_done && !u_core.bad && !u_core.faulted;
	wire ev_fault = u_core.do_fault;
	wire ev_irq   = u_core.take_irq;

	assign core_irq_line = core_irq;
	assign core_i_en     = i_en;
	assign core_d_valid  = d_valid;

	assign ret_valid       = ev_norm || ev_fault || ev_irq;
	assign ret_irq         = ev_irq;
	assign ret_pc          = u_core.pc_e;
	assign ret_inst        = inst_e_mon;
	assign ret_rd_we       = ev_norm && u_core.has_rd_e && u_core.rd_nz_e;
	assign ret_rd          = u_core.rd_e;
	assign ret_rd_val      = u_core.alu_s2_r ? u_core.alu_y_r : u_core.other_wb;
	assign ret_mem_v       = ev_norm && u_core.is_mem_e;
	assign ret_mem_wr      = u_core.is_st_e;
	assign ret_mem_addr    = u_core.d_addr_r;
	assign ret_mem_wdata   = u_core.d_wdata;
	assign ret_mem_be      = u_core.d_be;
	assign ret_mem_size    = u_core.f3_e[1:0];
	assign ret_mem_rdata   = last_d_rdata_r;
	assign ret_fault       = ev_fault;
	assign ret_fault_cause = u_core.do_fault_cause;

	assign win_bus_v       = d_valid && d_ready && (d_addr[31:8] == 24'hF00000);
	assign win_bus_wr      = d_write;
	assign win_bus_addr    = d_addr;
	assign win_bus_wdata   = d_wdata;
	assign win_bus_be      = d_be;
	assign win_bus_rdata   = d_rdata;

	assign dma_dmem_wr_v    = !tb_ld_en && dma_x_en && !dma_x_imem && dma_x_we;
	assign dma_dmem_wr_addr = dma_x_addr;
	assign dma_dmem_wr_data = dma_x_wdata;
	assign dma_is_read      = u_dma.is_read_r;
	assign dma_is_write     = u_dma.is_gather_r || u_dma.is_write_r;
endmodule

`default_nettype wire
