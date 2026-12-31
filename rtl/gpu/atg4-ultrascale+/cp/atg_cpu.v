/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu: The CP's control processor (design §2.4.7): RV32IM core,
 * IMEM/DMEM, control window, line DMA and the CPFW capability; the
 * firmware decodes class V packets into µops.
 *
 * Wiring of its children; see spec/gpu/cp/atg_cpu.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter IMEM_WORDS = 8192,	/* IMEM size in 32-bit words (32 KiB) */
	parameter DMEM_WORDS = 4096,	/* DMEM size in words (16 KiB) */
	parameter IMEM_INIT = "",	/* IMEM image file */
	parameter DMEM_INIT = "",	/* DMEM image file (32-bit words) */
	parameter DMEM_INIT_B0 = "",	/* DMEM image of byte column 0 (bits 7:0), one byte per line */
	parameter DMEM_INIT_B1 = "",	/* byte column 1 (bits 15:8) */
	parameter DMEM_INIT_B2 = "",	/* byte column 2 (bits 23:16) */
	parameter DMEM_INIT_B3 = ""	/* byte column 3 (bits 31:24) */
) (
	input wire clk,
	input wire rst_n,
	input wire por_n,
	/* HCR register snoop (from atg_cp_regs) */
	input wire hcr_we,
	input wire [9:0] hcr_widx,
	input wire [31:0] hcr_wdata,
	input wire [31:0] hcr_wmask,
	input wire [9:0] hcr_ridx,
	output wire [31:0] hcr_rdata,
	/* Class V packet (atg_cp_ring) */
	input wire v_valid,
	input wire [31:0] v_addr,
	input wire [31:0] v_addr_hi,
	input wire [15:0] v_dwords,
	input wire [7:0] v_tag,
	input wire [31:0] v_hdr,
	input wire [31:0] bind_epoch,
	output wire v_done,
	/* µops (atg_cp_seq) */
	output wire fw_valid,
	input wire fw_ready,
	output wire [31:0] fw_data,
	output wire fw_last,
	output wire fw_active,
	output wire [6:0] fw_side,	/* the µop's {SELF, slot} (session protection) */
	/* Session protection (atg_cp_prot): its window registers and SLOT_MAP */
	output wire sb_we,
	output wire sb_re,
	output wire [5:0] sb_idx,
	output wire [31:0] sb_wdata,
	input wire [31:0] prot_rdata,
	input wire [5:0] v_slot,
	/* CP state */
	output wire [9:0] st_ridx,
	input wire [31:0] st_rdata,
	input wire [31:0] fence_last,
	input wire fence_ev,
	input wire halt_req,
	input wire open,
	output wire ev_result,
	output wire stall,
	output wire fault,
	output wire [31:0] fault_addr,
	/* AMB client port (design §4.1) */
	output wire req_valid,
	input wire req_ready,
	output wire req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	output wire req_chk,
	output wire req_tbl,
	output wire [5:0] req_slot,
	output wire req_nocache,
	output wire req_prot,
	output wire req_virt,
	output wire [3:0] req_session,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error,
	/* Firmware WDT / protected-zeroing control */
	output wire wdt_hold_fw,
	output wire fw_prot_zero_done,
	/* Diagnostics */
	output wire [31:0] diag_cp_pc,
	output wire [31:0] diag_cp_status
);
	/* Diagnostics wires */
	wire [31:0] core_curr_pc, core_curr_mepc;
	wire [3:0] core_curr_mcause;
	wire core_curr_in_irq, core_curr_faulted;
	wire [7:0] fw_curr_state;
	/* Core. */
	wire fw_core_rst_n, core_run, core_stopped, core_irq;
	wire [4:0] fw_core_run_rep;
	wire core_fault;
	wire [31:0] core_fault_pc;
	wire i_en;
	wire [31:0] i_addr, i_rdata;
	/* DMEM data port (core -> mem). */
	wire m_en;
	wire [3:0] m_we;
	wire [31:0] m_addr, m_wdata, m_rdata;
	/* Control window port (core <-> win). */
	wire w_req, w_write;
	wire [5:0] w_idx;
	wire [31:0] w_wdata, w_rdata;
	wire wq_valid, wq_uop, uop_full, wq_ld_s1, wq_ld_s2;
	/* Window sub-bus. */
	wire [31:0] dma_rdata, fw_rdata;
	wire [35:0] win_sb_idx_rep;
	wire [31:0] win_sb_wdata_fw;
	wire [5:0] pkt_slot;
	/* Image load and DMA memory port. */
	wire ld_start, ld_imem, ld_done, ld_error;
	wire [31:0] ld_addr, ld_words;
	wire x_en, x_we, x_imem;
	wire [31:0] x_addr, x_wdata, x_rdata;
	wire dma_wait;
	wire stall_win;

	reg core_rst_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			core_rst_r <= 1'b0;
		else
			core_rst_r <= fw_core_rst_n;
	end
	wire core_rst = core_rst_r;

`ifdef SYNTH_ASIC
	atg_cpu_core #(.HAS_RUN_REP(1)) core (
		.clk(clk), .rst_n(core_rst), .run(core_run), .run_rep(fw_core_run_rep), .stopped(core_stopped), .irq(core_irq),
`else
	atg_cpu_core core (
		.clk(clk), .rst_n(core_rst), .run(core_run), .run_rep(5'd0), .stopped(core_stopped), .irq(core_irq),
`endif
		.i_en(i_en), .i_addr(i_addr), .i_rdata(i_rdata),
		.m_en(m_en), .m_we(m_we), .m_addr(m_addr), .m_wdata(m_wdata), .m_rdata(m_rdata),
		.w_req(w_req), .w_write(w_write), .w_idx(w_idx), .w_wdata(w_wdata), .w_rdata(w_rdata),
		.wq_valid(wq_valid), .wq_uop(wq_uop), .uop_full(uop_full),
		.wq_ld_s1(wq_ld_s1), .wq_ld_s2(wq_ld_s2),
		.fault(core_fault), .fault_pc(core_fault_pc),
		.curr_pc(core_curr_pc), .curr_mcause(core_curr_mcause), .curr_mepc(core_curr_mepc),
		.curr_in_irq(core_curr_in_irq), .curr_faulted(core_curr_faulted)
	);

	atg_cpu_mem #(
		.IMEM_WORDS(IMEM_WORDS), .DMEM_WORDS(DMEM_WORDS),
		.IMEM_INIT(IMEM_INIT), .DMEM_INIT(DMEM_INIT),
		.DMEM_INIT_B0(DMEM_INIT_B0), .DMEM_INIT_B1(DMEM_INIT_B1),
		.DMEM_INIT_B2(DMEM_INIT_B2), .DMEM_INIT_B3(DMEM_INIT_B3)
	) mem (
		.clk(clk), .rst_n(rst_n),
		.i_en(i_en), .i_addr(i_addr), .i_rdata(i_rdata),
		.d_en(m_en), .d_we(m_we), .d_addr(m_addr), .d_wdata(m_wdata), .d_rdata(m_rdata),
		.x_en(x_en), .x_we(x_we), .x_imem(x_imem), .x_addr(x_addr), .x_wdata(x_wdata),
		.x_rdata(x_rdata)
	);

	atg_cpu_win win (
		.clk(clk), .rst_n(rst_n),
		.w_req(w_req), .w_write(w_write), .w_idx(w_idx), .w_wdata(w_wdata), .w_rdata(w_rdata),
		.wq_valid(wq_valid), .wq_uop(wq_uop), .uop_full(uop_full),
		.wq_ld_s1(wq_ld_s1), .wq_ld_s2(wq_ld_s2),
		.sb_we(sb_we), .sb_re(sb_re), .sb_idx(sb_idx), .sb_idx_rep(win_sb_idx_rep),
		.sb_wdata(sb_wdata), .sb_wdata_fw(win_sb_wdata_fw),
		.dma_rdata(dma_rdata), .fw_rdata(fw_rdata | prot_rdata),
		.v_valid(v_valid), .v_addr(v_addr), .v_addr_hi(v_addr_hi), .v_dwords(v_dwords), .v_tag(v_tag), .v_hdr(v_hdr), .bind_epoch(bind_epoch), .v_done(v_done),
		.fw_valid(fw_valid), .fw_ready(fw_ready), .fw_data(fw_data), .fw_last(fw_last),
		.fw_active(fw_active), .fw_side(fw_side), .v_slot(v_slot), .pkt_slot(pkt_slot),
		.st_ridx(st_ridx), .st_rdata(st_rdata), .fence_last(fence_last), .fence_ev(fence_ev),
		.halt_req(halt_req), .irq(core_irq), .ev_result(ev_result), .stall(stall_win),
		.wdt_hold_fw(wdt_hold_fw), .fw_prot_zero_done(fw_prot_zero_done)
	);

	assign stall = stall_win || dma_wait;

`ifdef SYNTH_ASIC
	atg_cpu_dma #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .HAS_SB_REP(1)) dma (
		.clk(clk), .rst_n(rst_n),
		.sb_we(sb_we), .sb_re(sb_re), .sb_idx(sb_idx), .sb_idx_rep(win_sb_idx_rep),
		.sb_wdata(sb_wdata), .sb_rdata(dma_rdata),
`else
	atg_cpu_dma #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) dma (
		.clk(clk), .rst_n(rst_n),
		.sb_we(sb_we), .sb_re(sb_re), .sb_idx(sb_idx), .sb_idx_rep(36'd0),
		.sb_wdata(sb_wdata), .sb_rdata(dma_rdata),
`endif
		.ld_start(ld_start), .ld_imem(ld_imem), .ld_addr(ld_addr), .ld_words(ld_words),
		.ld_done(ld_done), .ld_error(ld_error),
		.x_en(x_en), .x_we(x_we), .x_imem(x_imem), .x_addr(x_addr), .x_wdata(x_wdata),
		.x_rdata(x_rdata), .wait_amb(dma_wait),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write), .req_line(req_line),
		.req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.req_chk(req_chk), .req_tbl(req_tbl), .req_slot(req_slot),
		.req_nocache(req_nocache), .req_prot(req_prot), .req_virt(req_virt), .req_session(req_session), .dma_slot(pkt_slot),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag), .rsp_rdata(rsp_rdata),
		.rsp_error(rsp_error)
	);

	atg_cpu_fw fw (
		.clk(clk), .rst_n(rst_n), .por_n(por_n),
		.hcr_we(hcr_we), .hcr_widx(hcr_widx), .hcr_wdata(hcr_wdata), .hcr_wmask(hcr_wmask),
		.hcr_ridx(hcr_ridx), .hcr_rdata(hcr_rdata),
		.sb_we(sb_we), .sb_re(sb_re), .sb_idx(sb_idx),
		.sb_wdata(win_sb_wdata_fw), .sb_rdata(fw_rdata),
		.ld_start(ld_start), .ld_imem(ld_imem), .ld_addr(ld_addr), .ld_words(ld_words),
		.ld_done(ld_done), .ld_error(ld_error),
		.core_rst_n(fw_core_rst_n), .core_run(core_run), .core_run_rep(fw_core_run_rep), .core_stopped(core_stopped),
		.core_fault(core_fault), .core_fault_pc(core_fault_pc),
		.halt_req(halt_req), .open(open), .fault(fault), .fault_addr(fault_addr),
		.fw_curr_state(fw_curr_state)
	);

	assign diag_cp_pc = core_curr_pc;
	assign diag_cp_status = {core_curr_mepc[17:2], fw_curr_state, core_run, core_curr_in_irq, core_stopped, core_curr_faulted, core_curr_mcause};
	wire _unused_mepc = &{1'b0, core_curr_mepc[31:18], core_curr_mepc[1:0]};
endmodule

`default_nettype wire
