/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * rv32_directed_wrap: full atg_cpu integration wrapper with real atg_cp_state
 * (3-cycle KU latency), real atg_cp_caps + 2-cycle CAPS_IDX/CAPS_DATA lookup,
 * real atg_cp_prot + 2-cycle INV_PENDING, and sub-bus slaves covering
 * window latency contracts, bubble counts, directed pipeline sequences,
 * and hardware pipeline assertions.
 */

`timescale 1ns / 1ps
`default_nettype none

module rv32_directed_wrap (
	input  wire        clk,
	input  wire        rst_n,
	input  wire        por_n,
	/* HCR port to atg_cpu (CPFW) */
	input  wire        hcr_we,
	input  wire [9:0]  hcr_widx,
	input  wire [31:0] hcr_wdata,
	input  wire [31:0] hcr_wmask,
	input  wire [9:0]  hcr_ridx,
	output wire [31:0] hcr_rdata,
	/* STATE preloader */
	input  wire        tb_st_we,
	input  wire [9:0]  tb_st_idx,
	input  wire [31:0] tb_st_wdata,
	/* Packet / sequencer / sideband */
	input  wire        v_valid,
	input  wire [31:0] v_addr,
	input  wire [31:0] v_addr_hi,
	input  wire [15:0] v_dwords,
	input  wire [7:0]  v_tag,
	input  wire [31:0] v_hdr,
	input  wire [31:0] bind_epoch,
	input  wire [5:0]  tb_v_slot,
	output wire        v_done,
	output wire        fw_valid,
	input  wire        fw_ready,
	output wire [31:0] fw_data,
	output wire        fw_last,
	output wire        fw_active,
	output wire [6:0]  fw_side,
	input  wire [31:0] fence_last,
	input  wire        fence_ev,
	input  wire        halt_req,
	input  wire        open,
	output wire        ev_result,
	output wire        stall,
	output wire        fault,
	output wire [31:0] fault_addr,
	/* AMB client port */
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
	/* Diagnostics & pipeline observation */
	output wire [31:0] diag_cp_pc,
	output wire [31:0] diag_cp_status,
	output wire        mon_core_rst,
	output wire        mon_core_run,
	output wire        mon_core_stopped,
	output wire        mon_core_in_irq,
	output wire        mon_core_irq,
	output wire [31:0] mon_core_mepc,
	output wire [3:0]  mon_core_mcause,
	output wire        mon_d_valid,
	output wire [31:0] mon_d_pc,
	output wire [31:0] mon_d_inst,
	output wire        mon_d_issue,
	output wire        mon_d_take_irq,
	output wire        mon_d_do_fence,
	output wire        mon_d_do_mret,
	output wire        mon_d_do_wfi_nop,
	output wire        mon_x_valid,
	output wire        mon_x_br_taken,
	output wire        mon_x_take_redir,
	output wire        mon_x_redir_done,
	output wire        mon_x_st_late_w,
	output wire        mon_m1_valid,
	output wire        mon_m1_stall,
	output wire        mon_m1_win_ld_stall,
	output wire        mon_m1_win_uop_stall,
	output wire        mon_fetch_r_v,
	output wire        mon_w_valid,
	output wire        mon_w_use_rd,
	output wire [4:0]  mon_w_rd,
	output wire [31:0] mon_w_val,
	output wire        mon_md_start,
	output wire        mon_md_wb,
	output wire        mon_win_stall,
	output wire        mon_win_wq_enter,
	output wire        mon_proviso_stall,
	output wire [31:0] mon_reg_x1,
	output wire [31:0] mon_reg_x2,
	output wire [31:0] mon_reg_x3,
	output wire [31:0] mon_reg_x4,
	output wire [31:0] mon_reg_x5,
	output wire [31:0] mon_reg_x6,
	output wire [31:0] mon_reg_x7,
	output wire [31:0] mon_reg_x8,
	output wire [31:0] mon_reg_x9,
	output wire [31:0] mon_reg_x10,
	output wire [31:0] mon_reg_x11,
	output wire [31:0] mon_reg_x12,
	output wire [31:0] mon_reg_x20,
	output wire [31:0] mon_reg_x21,
	output wire [31:0] mon_reg_x22,
	output wire [31:0] mon_reg_x26,
	output wire [31:0] mon_reg_x27,
	/* Hardware invariant assertions */
	output wire        assert_st_late_stall,
	output wire        assert_w_overlap,
	output wire        assert_md_start_multi,
	output wire        assert_wq_dbl_enter,
	output wire        assert_m2_state_col
);
	wire sb_we, sb_re;
	wire [5:0] sb_idx;
	wire [31:0] sb_wdata;
	wire [9:0] st_ridx;
	wire [31:0] st_rdata;

	/* Real atg_cp_state (3-cycle KU latency). */
	atg_cp_state #(.HAS_ALIAS_RD(0)) u_state (
		.clk(clk), .rst_n(rst_n),
		.alias_we(tb_st_we), .alias_idx(tb_st_idx), .alias_wdata(tb_st_wdata),
		.alias_ridx(10'd0), .alias_rdata(),
		.uop_we(1'b0), .uop_we_rep(12'd0), .uop_idx(10'd0), .uop_wdata(32'd0),
		.open(1'b1), .blt_busy(1'b0), .lock_fault(),
		.st_we(), .st_idx(), .st_wdata(),
		.cpu_ridx(st_ridx), .cpu_rdata(st_rdata),
		.replay(1'b0), .replay_rep(3'd0), .replay_busy()
	);

	/* Real atg_cp_caps + exact KU 2-cycle CAPS_IDX -> CAPS_DATA lookup (atg_cp.v:1049-1082). */
	reg [9:0]  caps_index;
	reg [31:0] caps_data;
	reg        caps_fw_stall;
	wire [31:0] s_caps_r_data;
	wire [31:0] s_boot_caps, s_dev_caps;
	atg_cp_caps #(
		.GCLK_HZ(32'd200000000),
		.RESIDENT_WARPS(16'd64),
		.NREGS(8'd64),
		.MRT_COUNT(4'd4),
		.HAS_CPU(1),
		.HAS_PROT(1)
	) u_caps (
		.clk(clk), .rst_n(rst_n),
		.r_idx(caps_index), .r_data(s_caps_r_data), .cap_dwords_out(),
		.boot_caps(s_boot_caps), .device_caps(s_dev_caps),
		.ext_cap_feature(), .ext_cap_fmt0(), .resident_warps(),
		.native_isa_id(), .gclk_hz(), .vendor_id(), .device_id(),
		.subsystem(), .device_version(), .mem_cache_cfg(),
		.prot_caps(), .fmt_limits(), .extcap_present()
	);

	/* Real atg_cp_prot + 2-cycle inv_pending (matching atg_mc_prot). */
	wire        prot_inv_valid;
	wire [19:0] prot_inv_g;
	wire [31:0] prot_inv_n;
	wire [31:0] prot_sb_rdata;
	reg         mc_inv_pending;
	reg  [3:0]  mc_inv_cnt;

	atg_cp_prot #(.ADDR_W(32)) u_prot (
		.clk(clk), .rst_n(rst_n), .por_rst_n(por_n),
		.cp_idle(1'b1), .any_sess_open(),
		.hcr_we(1'b0), .hcr_widx(10'd0), .hcr_wdata(32'd0), .hcr_wmask(32'd0),
		.hcr_ridx(10'd0), .hcr_rdata(),
		.aperture_base(32'd0), .aperture_limit(32'hFFFF_F000),
		.sb_we(sb_we), .sb_idx(sb_idx), .sb_wdata(sb_wdata), .sb_rdata(prot_sb_rdata),
		.v_tag(v_tag), .v_slot(),
		.u_tag(8'd0), .u_fw(1'b0), .u_side(7'd0), .u_req(2'd0),
		.u_ok(), .u_active(), .f_chk(), .f_slot(),
		.drain_ok(1'b1), .sw_inv(), .scrub(), .scrub_busy(1'b0), .prot_unit(),
		.tbase(), .inv_valid(prot_inv_valid), .inv_g(prot_inv_g), .inv_n(prot_inv_n),
		.inv_pending(mc_inv_pending), .gw_valid(), .gw_idx(), .gw_data()
	);

	/* Sub-bus slaves for CAPS, fault/MMU/timestamp (<= 2 cycle contract). */
	reg [31:0] ts_lo, ts_hi;
	reg [31:0] mmu_inflight;
	reg        mmu_fault_v, cli_fault_v;
	reg [31:0] cli_fault_addr_r;
	reg [1:0]  mmu_flush_cnt;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			caps_index       <= 10'd0;
			caps_data        <= 32'd0;
			caps_fw_stall    <= 1'b0;
			mc_inv_pending   <= 1'b0;
			mc_inv_cnt       <= 4'd0;
			ts_lo            <= 32'h0000_1000;
			ts_hi            <= 32'h0000_0001;
			mmu_inflight     <= 32'd0;
			mmu_fault_v      <= 1'b0;
			cli_fault_v      <= 1'b0;
			cli_fault_addr_r <= 32'd0;
			mmu_flush_cnt    <= 2'd0;
		end else begin
			ts_lo <= ts_lo + 32'd1;

			/* Exact 2-cycle KU CAPS_IDX -> CAPS_DATA path. */
			caps_fw_stall <= 1'b0;
			if (sb_we && (sb_idx == 6'h34)) begin
				caps_index    <= sb_wdata[9:0];
				caps_fw_stall <= 1'b1;
			end
			if (caps_fw_stall)
				caps_data <= s_caps_r_data;

			/* Exact 2-cycle sb_we(INV_N) -> prot_inv_valid -> mc_inv_pending path. */
			if (prot_inv_valid) begin
				mc_inv_pending <= 1'b1;
				mc_inv_cnt     <= 4'd8;
			end else if (mc_inv_cnt != 4'd0) begin
				mc_inv_cnt <= mc_inv_cnt - 4'd1;
				if (mc_inv_cnt == 4'd1)
					mc_inv_pending <= 1'b0;
			end

			/* MMU flush / fault / CLI fault 1-2 cycle sub-bus models. */
			if (sb_we && (sb_idx == 6'h3A) && sb_wdata[0]) begin
				mmu_inflight  <= 32'd1;
				mmu_flush_cnt <= 2'd3;
			end else if (mmu_flush_cnt != 2'd0) begin
				mmu_flush_cnt <= mmu_flush_cnt - 2'd1;
				if (mmu_flush_cnt == 2'd1)
					mmu_inflight <= 32'd0;
			end
			if (sb_we && (sb_idx == 6'h17)) begin
				cli_fault_v      <= 1'b1;
				cli_fault_addr_r <= {28'h0000_FA0, sb_wdata[3:0]};
			end else if (sb_we && (sb_idx == 6'h16) && sb_wdata[0]) begin
				cli_fault_v <= 1'b0;
			end
			if (sb_we && (sb_idx == 6'h38))
				mmu_fault_v <= sb_wdata[8];
			else if (sb_we && (sb_idx == 6'h3C) && sb_wdata[0])
				mmu_fault_v <= 1'b0;
		end
	end

	reg [31:0] aux_sb_rdata;
	always @(*) begin
		aux_sb_rdata = 32'd0;
		if (sb_re) begin
			case (sb_idx)
			6'h16: aux_sb_rdata = {31'd0, cli_fault_v};
			6'h17: aux_sb_rdata = cli_fault_addr_r;
			6'h19: aux_sb_rdata = ts_hi;
			6'h27: aux_sb_rdata = ts_lo;
			6'h2E, 6'h2F, 6'h30, 6'h31, 6'h32: aux_sb_rdata = prot_sb_rdata;
			6'h34: aux_sb_rdata = {22'd0, caps_index};
			6'h35: aux_sb_rdata = caps_data;
			6'h36: aux_sb_rdata = s_boot_caps;
			6'h3B: aux_sb_rdata = mmu_inflight;
			6'h3C: aux_sb_rdata = {31'd0, mmu_fault_v};
			6'h3E: aux_sb_rdata = s_dev_caps;
			default: aux_sb_rdata = 32'd0;
			endcase
		end
	end

	atg_cpu #(
		.ADDR_W(32),
		.LINE_BYTES(32),
		.LINE_SHIFT(5),
		.IMEM_WORDS(32768),
		.DMEM_WORDS(16384)
	) u_cpu (
		.clk(clk), .rst_n(rst_n), .por_n(por_n),
		.hcr_we(hcr_we), .hcr_widx(hcr_widx), .hcr_wdata(hcr_wdata), .hcr_wmask(hcr_wmask),
		.hcr_ridx(hcr_ridx), .hcr_rdata(hcr_rdata),
		.v_valid(v_valid), .v_addr(v_addr), .v_addr_hi(v_addr_hi),
		.v_dwords(v_dwords), .v_tag(v_tag), .v_hdr(v_hdr), .bind_epoch(bind_epoch),
		.v_done(v_done),
		.fw_valid(fw_valid), .fw_ready(fw_ready), .fw_data(fw_data),
		.fw_last(fw_last), .fw_active(fw_active), .fw_side(fw_side),
		.sb_we(sb_we), .sb_re(sb_re), .sb_idx(sb_idx), .sb_wdata(sb_wdata),
		.prot_rdata(aux_sb_rdata), .v_slot(tb_v_slot),
		.st_ridx(st_ridx), .st_rdata(st_rdata),
		.fence_last(fence_last), .fence_ev(fence_ev),
		.halt_req(halt_req), .open(open),
		.ev_result(ev_result), .stall(stall),
		.fault(fault), .fault_addr(fault_addr),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.req_chk(), .req_tbl(), .req_slot(), .req_nocache(), .req_prot(),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error),
		.wdt_hold_fw(), .fw_prot_zero_done(),
		.diag_cp_pc(diag_cp_pc), .diag_cp_status(diag_cp_status)
	);

	/* Hardware invariant trackers. */
	reg s_md_active, s_m1_win_entered;
	always @(posedge clk or negedge u_cpu.core_rst) begin
		if (!u_cpu.core_rst) begin
			s_md_active      <= 1'b0;
			s_m1_win_entered <= 1'b0;
		end else begin
			if (u_cpu.core.md_start)
				s_md_active <= 1'b1;
			else if (u_cpu.core.md_done)
				s_md_active <= 1'b0;

			if (u_cpu.core.faulted || u_cpu.core.m1_do_fault || !u_cpu.core.m1_stall)
				s_m1_win_entered <= 1'b0;
			else if (u_cpu.win.wq_enter)
				s_m1_win_entered <= 1'b1;
		end
	end

	assign mon_core_rst         = u_cpu.core_rst;
	assign mon_core_run         = u_cpu.core_run;
	assign mon_core_stopped     = u_cpu.core_stopped;
	assign mon_core_in_irq      = u_cpu.core.in_irq;
	assign mon_core_irq         = u_cpu.core_irq;
	assign mon_core_mepc        = u_cpu.core.mepc;
	assign mon_core_mcause      = u_cpu.core.mcause_q;
	assign mon_d_valid          = u_cpu.core.d_valid;
	assign mon_d_pc             = u_cpu.core.d_pc;
	assign mon_d_inst           = u_cpu.core.d_inst;
	assign mon_d_issue          = u_cpu.core.d_issue;
	assign mon_d_take_irq       = u_cpu.core.d_take_irq;
	assign mon_d_do_fence       = u_cpu.core.d_do_fence;
	assign mon_d_do_mret        = u_cpu.core.d_do_mret;
	assign mon_d_do_wfi_nop     = u_cpu.core.d_do_wfi_nop;
	assign mon_x_valid          = u_cpu.core.x_valid;
	assign mon_x_br_taken       = u_cpu.core.x_br_taken;
	assign mon_x_take_redir     = u_cpu.core.x_take_redir;
	assign mon_x_redir_done     = u_cpu.core.x_redir_done;
	assign mon_x_st_late_w      = u_cpu.core.x_valid && u_cpu.core.x_st_late_w;
	assign mon_m1_valid         = u_cpu.core.m1_valid;
	assign mon_m1_stall         = u_cpu.core.m1_stall;
	assign mon_m1_win_ld_stall  = u_cpu.core.m1_win_ld_stall;
	assign mon_m1_win_uop_stall = u_cpu.core.m1_win_uop_stall;
	assign mon_fetch_r_v        = u_cpu.core.u_fetch.r_v;
	assign mon_w_valid          = u_cpu.core.w_valid;
	assign mon_w_use_rd         = u_cpu.core.w_use_rd_eff;
	assign mon_w_rd             = u_cpu.core.w_rd_eff;
	assign mon_w_val            = u_cpu.core.w_val;
	assign mon_md_start         = u_cpu.core.md_start;
	assign mon_md_wb            = u_cpu.core.md_wb;
	assign mon_win_stall        = u_cpu.stall_win;
	assign mon_win_wq_enter     = u_cpu.win.wq_enter;
	assign mon_proviso_stall    = u_cpu.core.d_can_act && u_cpu.core.d_is_store_e &&
	                              u_cpu.core.match_m2_2 && u_cpu.core.m2_is_load &&
	                              u_cpu.core.x_is_win_op;

	assign mon_reg_x1  = u_cpu.core.rf[1];
	assign mon_reg_x2  = u_cpu.core.rf[2];
	assign mon_reg_x3  = u_cpu.core.rf[3];
	assign mon_reg_x4  = u_cpu.core.rf[4];
	assign mon_reg_x5  = u_cpu.core.rf[5];
	assign mon_reg_x6  = u_cpu.core.rf[6];
	assign mon_reg_x7  = u_cpu.core.rf[7];
	assign mon_reg_x8  = u_cpu.core.rf[8];
	assign mon_reg_x9  = u_cpu.core.rf[9];
	assign mon_reg_x10 = u_cpu.core.rf[10];
	assign mon_reg_x11 = u_cpu.core.rf[11];
	assign mon_reg_x12 = u_cpu.core.rf[12];
	assign mon_reg_x20 = u_cpu.core.rf[20];
	assign mon_reg_x21 = u_cpu.core.rf[21];
	assign mon_reg_x22 = u_cpu.core.rf[22];
	assign mon_reg_x26 = u_cpu.core.rf[26];
	assign mon_reg_x27 = u_cpu.core.rf[27];

	assign assert_st_late_stall  = u_cpu.core.x_valid && u_cpu.core.x_st_late_w && u_cpu.core.m1_stall;
	assign assert_w_overlap      = u_cpu.core.w_valid && u_cpu.core.md_wb;
	assign assert_md_start_multi = u_cpu.core.md_start && (s_md_active || u_cpu.core.m1_stall);
	assign assert_wq_dbl_enter   = u_cpu.win.wq_enter && s_m1_win_entered;
	assign assert_m2_state_col   = u_cpu.win.wq_ld_s2_r && u_cpu.win.ld_m2_state_r;
endmodule

`default_nettype wire
