/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * rv32_core_wrap: testbench wrapper connecting the 7-stage atg_cpu_core,
 * atg_cpu_mem (32K IMEM / 16K DMEM), atg_cpu_win, atg_cpu_dma, and real
 * atg_cp_state to a stage-agnostic retired-instruction trace interface and
 * hardware invariant monitors for ISS lockstep checking.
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
	/* Testbench STATE preloader (writes real atg_cp_state via host alias port) */
	input  wire        tb_st_we,
	input  wire [9:0]  tb_st_idx,
	input  wire [31:0] tb_st_wdata,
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
	output wire        dma_is_write,
	/* Pipeline invariant assertion monitors and hit indicators */
	output wire        assert_st_late_stall,
	output wire        assert_w_overlap,
	output wire        assert_md_start_multi,
	output wire        assert_wq_dbl_enter,
	output wire        assert_m2_state_col,
	output wire        hit_st_late_w,
	output wire        hit_md_start,
	output wire        hit_win_ld_stall,
	output wire        hit_proviso_stall
);
	wire i_en;
	wire [31:0] i_addr, i_rdata;
	wire m_en;
	wire [3:0] m_we;
	wire [31:0] m_addr, m_wdata, m_rdata;
	wire w_req, w_write;
	wire [5:0] w_idx;
	wire [31:0] w_wdata, w_rdata;
	wire wq_valid, wq_uop, uop_full, wq_ld_s1, wq_ld_s2;
	wire sb_we, sb_re;
	wire [5:0] sb_idx;
	wire [35:0] sb_idx_rep;
	wire [31:0] sb_wdata, sb_wdata_fw, dma_rdata;
	wire [5:0] pkt_slot;
	wire [9:0] st_ridx;
	wire [31:0] st_rdata;
	wire core_irq;
	wire dma_x_en, dma_x_we, dma_x_imem;
	wire [31:0] dma_x_addr, dma_x_wdata, x_rdata;

	/* Real atg_cp_state (3-cycle latency under SYNTH_KINTEX_ULTRASCALE). */
	atg_cp_state #(.HAS_ALIAS_RD(0)) u_state (
		.clk(clk), .rst_n(mem_rst_n),
		.alias_we(tb_st_we), .alias_idx(tb_st_idx), .alias_wdata(tb_st_wdata),
		.alias_ridx(10'd0), .alias_rdata(),
		.uop_we(1'b0), .uop_we_rep(12'd0), .uop_idx(10'd0), .uop_wdata(32'd0),
		.open(1'b1), .blt_busy(1'b0), .lock_fault(),
		.st_we(), .st_idx(), .st_wdata(),
		.cpu_ridx(st_ridx), .cpu_rdata(st_rdata),
		.replay(1'b0), .replay_rep(3'd0), .replay_busy()
	);

	wire x_en_m    = tb_ld_en ? 1'b1        : dma_x_en;
	wire x_we_m    = tb_ld_en ? tb_ld_we    : dma_x_we;
	wire x_imem_m  = tb_ld_en ? tb_ld_imem  : dma_x_imem;
	wire [31:0] x_addr_m  = tb_ld_en ? tb_ld_addr  : dma_x_addr;
	wire [31:0] x_wdata_m = tb_ld_en ? tb_ld_wdata : dma_x_wdata;

	atg_cpu_core u_core (
		.clk(clk), .rst_n(rst_n), .run(run), .run_rep({5{run}}),
		.stopped(core_stopped), .irq(core_irq),
		.i_en(i_en), .i_addr(i_addr), .i_rdata(i_rdata),
		.m_en(m_en), .m_we(m_we), .m_addr(m_addr), .m_wdata(m_wdata), .m_rdata(m_rdata),
		.w_req(w_req), .w_write(w_write), .w_idx(w_idx), .w_wdata(w_wdata),
		.w_rdata(w_rdata), .wq_valid(wq_valid), .wq_uop(wq_uop),
		.uop_full(uop_full), .wq_ld_s1(wq_ld_s1), .wq_ld_s2(wq_ld_s2),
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
		.w_req(w_req), .w_write(w_write), .w_idx(w_idx), .w_wdata(w_wdata),
		.w_rdata(w_rdata), .wq_valid(wq_valid), .wq_uop(wq_uop),
		.uop_full(uop_full), .wq_ld_s1(wq_ld_s1), .wq_ld_s2(wq_ld_s2),
		.sb_we(sb_we), .sb_re(sb_re), .sb_idx(sb_idx), .sb_idx_rep(sb_idx_rep),
		.sb_wdata(sb_wdata), .sb_wdata_fw(sb_wdata_fw),
		.dma_rdata(dma_rdata), .fw_rdata(32'd0),
		.v_valid(v_valid), .v_addr(v_addr), .v_addr_hi(32'd0),
		.v_dwords(v_dwords), .v_tag(v_tag), .v_hdr(v_hdr), .bind_epoch(bind_epoch),
		.v_done(v_done),
		.fw_valid(fw_valid), .fw_ready(fw_ready), .fw_data(fw_data),
		.fw_last(fw_last), .fw_active(fw_active), .fw_side(),
		.v_slot(6'd0), .pkt_slot(pkt_slot),
		.st_ridx(st_ridx), .st_rdata(st_rdata),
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

	/* Shadow trace metadata across X -> M1 -> M2 -> W and MUL/DIV for lockstep. */
	reg [31:0] s_x_pc, s_x_inst;
	reg [31:0] s_m1_pc, s_m1_inst;
	reg        s_m1_win_entered;
	reg [31:0] s_m2_pc, s_m2_inst, s_m2_addr, s_m2_wdata;
	reg [3:0]  s_m2_be;
	reg        s_m2_is_store, s_m2_win_exec;
	reg [31:0] s_w_pc, s_w_inst, s_w_addr, s_w_wdata;
	reg [3:0]  s_w_be;
	reg        s_w_is_store, s_w_win_exec;
	reg [31:0] s_md_pc, s_md_inst;
	reg [31:0] s_flt_pc, s_flt_inst;
	reg        s_md_active;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s_x_pc           <= 32'd0;
			s_x_inst         <= 32'd0;
			s_m1_pc          <= 32'd0;
			s_m1_inst        <= 32'd0;
			s_m1_win_entered <= 1'b0;
			s_m2_pc          <= 32'd0;
			s_m2_inst        <= 32'd0;
			s_m2_addr        <= 32'd0;
			s_m2_wdata       <= 32'd0;
			s_m2_be          <= 4'd0;
			s_m2_is_store    <= 1'b0;
			s_m2_win_exec    <= 1'b0;
			s_w_pc           <= 32'd0;
			s_w_inst         <= 32'd0;
			s_w_addr         <= 32'd0;
			s_w_wdata        <= 32'd0;
			s_w_be           <= 4'd0;
			s_w_is_store     <= 1'b0;
			s_w_win_exec     <= 1'b0;
			s_md_pc          <= 32'd0;
			s_md_inst        <= 32'd0;
			s_flt_pc         <= 32'd0;
			s_flt_inst       <= 32'd0;
			s_md_active      <= 1'b0;
		end else begin
			/* X shadow */
			if (!u_core.faulted && !u_core.m1_do_fault && !u_core.m1_stall &&
			    (u_core.d_issue || u_core.d_do_mis_mret)) begin
				s_x_pc   <= u_core.d_pc;
				s_x_inst <= u_core.d_inst;
			end

			/* MUL/DIV shadow and single-start monitor */
			if (u_core.md_start) begin
				s_md_pc     <= s_x_pc;
				s_md_inst   <= s_x_inst;
				s_md_active <= 1'b1;
			end else if (u_core.md_done) begin
				s_md_active <= 1'b0;
			end

			/* M1 shadow and wq single-entry monitor */
			if (u_core.faulted || u_core.m1_do_fault) begin
				s_m1_win_entered <= 1'b0;
			end else if (!u_core.m1_stall) begin
				s_m1_win_entered <= 1'b0;
				if (u_core.x_valid && !u_core.x_is_muldiv) begin
					s_m1_pc   <= s_x_pc;
					s_m1_inst <= s_x_inst;
				end
			end else if (u_win.wq_enter) begin
				s_m1_win_entered <= 1'b1;
			end

			/* Fault shadow */
			if (u_core.m1_do_fault) begin
				s_flt_pc   <= u_core.m1_pc;
				s_flt_inst <= s_m1_inst;
			end

			/* M2 shadow */
			if (u_core.m1_valid && !u_core.m1_stall && !u_core.m1_do_fault && !u_core.faulted) begin
				s_m2_pc       <= s_m1_pc;
				s_m2_inst     <= s_m1_inst;
				s_m2_is_store <= u_core.m1_is_store;
				s_m2_addr     <= u_core.m1_addr;
				s_m2_wdata    <= u_core.m1_wdata;
				s_m2_be       <= u_core.m1_be;
				s_m2_win_exec <= s_m1_win_entered || u_win.wq_enter;
			end else begin
				s_m2_is_store <= 1'b0;
				s_m2_win_exec <= 1'b0;
			end

			/* W shadow */
			s_w_pc       <= s_m2_pc;
			s_w_inst     <= s_m2_inst;
			s_w_is_store <= s_m2_is_store;
			s_w_addr     <= s_m2_addr;
			s_w_wdata    <= s_m2_wdata;
			s_w_be       <= s_m2_be;
			s_w_win_exec <= s_m2_win_exec;
		end
	end

	wire ev_d_ret = u_core.d_do_fence || u_core.d_do_mret || u_core.d_do_wfi_nop;
	wire ev_irq   = u_core.d_take_irq;
	wire ev_fault = u_core.w_fault;
	wire ev_w     = u_core.w_valid;
	wire ev_md    = u_core.md_wb;

	assign core_irq_line = core_irq;
	assign core_i_en     = i_en;
	assign core_d_valid  = m_en || w_req;

	assign ret_valid       = ev_w || ev_md || ev_d_ret || ev_fault || ev_irq;
	assign ret_irq         = ev_irq;
	assign ret_pc          = (ev_d_ret || ev_irq) ? u_core.d_pc :
	                         ev_fault ? s_flt_pc :
	                         ev_md    ? s_md_pc  : s_w_pc;
	assign ret_inst        = (ev_d_ret || ev_irq) ? u_core.d_inst :
	                         ev_fault ? s_flt_inst :
	                         ev_md    ? s_md_inst  : s_w_inst;
	assign ret_rd_we       = u_core.w_use_rd_eff;
	assign ret_rd          = u_core.w_rd_eff;
	assign ret_rd_val      = u_core.w_val;
	assign ret_mem_v       = ev_w && (u_core.w_is_load || s_w_is_store);
	assign ret_mem_wr      = s_w_is_store;
	assign ret_mem_addr    = s_w_addr;
	assign ret_mem_wdata   = s_w_wdata;
	assign ret_mem_be      = s_w_be;
	assign ret_mem_size    = u_core.w_mem_size;
	assign ret_mem_rdata   = u_core.w_raw_rdata;
	assign ret_fault       = ev_fault;
	assign ret_fault_cause = core_mcause;

	assign win_bus_v       = ev_w && (u_core.w_is_load || s_w_is_store) && u_core.w_is_win && s_w_win_exec;
	assign win_bus_wr      = s_w_is_store;
	assign win_bus_addr    = s_w_addr;
	assign win_bus_wdata   = s_w_wdata;
	assign win_bus_be      = s_w_be;
	assign win_bus_rdata   = w_rdata;

	assign dma_dmem_wr_v    = !tb_ld_en && dma_x_en && !dma_x_imem && dma_x_we;
	assign dma_dmem_wr_addr = dma_x_addr;
	assign dma_dmem_wr_data = dma_x_wdata;
	assign dma_is_read      = u_dma.is_read_r;
	assign dma_is_write     = u_dma.is_gather_r || u_dma.is_write_r;

	/* Hardware invariant assertions and coverage hits. */
	assign assert_st_late_stall  = u_core.x_valid && u_core.x_st_late_w && u_core.m1_stall;
	assign assert_w_overlap      = u_core.w_valid && u_core.md_wb;
	assign assert_md_start_multi = u_core.md_start && (s_md_active || u_core.m1_stall);
	assign assert_wq_dbl_enter   = u_win.wq_enter && s_m1_win_entered;
	assign assert_m2_state_col   = u_win.wq_ld_s2_r && u_win.ld_m2_state_r;

	assign hit_st_late_w         = u_core.x_valid && u_core.x_st_late_w;
	assign hit_md_start          = u_core.md_start;
	assign hit_win_ld_stall      = u_core.m1_win_ld_stall;
	assign hit_proviso_stall     = u_core.d_can_act && u_core.d_is_store_e &&
	                               u_core.match_m2_2 && u_core.m2_is_load && u_core.x_is_win_op;
endmodule

`default_nettype wire
