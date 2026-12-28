/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_regs: the GHCI register bus decoder of the CP: identification,
 * DEVICE_CAPS, extended capabilities, SCRATCH, TIMESTAMP and diagnostics,
 * plus the HCR snoop bus for other CP modules (and atg_cpu).
 *
 * Writes to valid GHCI register addresses go out on hcr_* in the cycle
 * of reg_wr. Reads: the answer is due the cycle after reg_rd; the address
 * is registered and decoded combinationally, this module ORs them with its own,
 * returning 0 elsewhere.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_cp_regs #(
	parameter [63:0] TIMESTAMP_INIT = 64'd0,
	parameter GHCI_MINOR = 0,
	parameter GCLK_HZ = 32'd0,	/* GCLK_HZ register */
	parameter VENDOR_ID = 32'h414D4154,	/* "AMAT" */
	parameter DEVICE_ID = 32'h41544731,	/* "ATG1" */
	parameter DEVICE_VERSION = 32'h00000002,	/* Implementation version */
	parameter ISA_ID = 32'h47534931,	/* "GSI1"; 0 when there is no SU */
	parameter NATIVE_ISA_ID = 32'h47534931,	/* NATIVE_ISA_ID (0x048) */
	parameter [15:0] RESIDENT_WARPS = 16'd0,	/* RESIDENT_WARPS (0x04C) [15:0]: warps run at once over the SUs */
	parameter [7:0] NREGS = 8'd0,	/* RESIDENT_WARPS [23:16]: general registers per lane (0: no SU) */
	parameter [31:0] LOCAL_BASE = 32'd0,	/* MEM: GPU address of local memory */
	parameter [31:0] LOCAL_BYTES = 32'd0,	/* MEM: bytes of local memory */
	parameter [31:0] WINDOW_BYTES = 32'd0,	/* MEM: bytes the local window shows */
	parameter [31:0] HOST_LIMIT = 32'd0,	/* MEM: host addresses below it (0: all) */
	parameter [15:0] SUBSYSTEM_VENDOR = 16'h0000,
	parameter [15:0] SUBSYSTEM_DEVICE = 16'h0000,
	parameter [31:0] MEM_CACHE_CFG = 32'd0,
	parameter [3:0] MRT_COUNT = 4'd1,
	parameter VA_BITS = 32,
	parameter PA_BITS = 40,
	parameter NSU = 0,
`ifdef CFG_SU_NPHYS
	parameter SU_NPHYS = `CFG_SU_NPHYS,
`else
	parameter SU_NPHYS = 8,
`endif
	parameter SU_PACKED = 0,
	parameter SU_SUBGROUP = 0,
	parameter SU_LDS_KB = 0,
	parameter HAS_BLT = 0,
	parameter HAS_DISP = 0,
	parameter HAS_TU = 0,
	parameter TU_BILINEAR = 0,
	parameter HAS_FFILT = 0,
	parameter HAS_ROP = 0,
	parameter HAS_ROP_PACK = 0,
	parameter HAS_MESH = 0,
	parameter HAS_ETC = 0,
	parameter HAS_BC = 0,
	parameter HAS_BC6H = 0,
	parameter HAS_BC7 = 0,
	parameter MS4 = 0,
	parameter HAS_PROT = 0,
	parameter HAS_INDIRECT_DRAW = 0,
	parameter HAS_SECONDARY_RING = 0,
	parameter HAS_HW_WALKER = 0,
	parameter HAS_VF = 0,
	parameter HAS_TEX_ARRAY = 1,
	parameter HAS_TEX_3D_CUBE = 1,
	parameter HAS_TEX_TRILINEAR = 1,
	parameter HAS_FMT_SRGB = 1,
	parameter HAS_FMT_RGB565 = 1,
	parameter HAS_D16 = 0,
	parameter HAS_D24S8 = 0,
	parameter HAS_D32F = 0,
	parameter HAS_STENCIL = 0,
	parameter HAS_FBLEND = 0,
	parameter VEND = 256'd0,	/* The 8 VEND words (0x0C0-0x0DF), word 0 in bits 31:0 */
	parameter [10:0] XCAP_MASK = 11'h00C,	/* Which extended capabilities are listed: bit id-1 (DISP 1, DBG 2, PERF 3, VEND 4, CPFW 6, reserved 7, MEM 8, PROT 9, FMT 10, DISP2 11) */
	parameter DISP_OFFSET = 32'h00010000,	/* Where the DISP entry points (KC705 +0x10000) */
	parameter PERF_SRC = 32'hFFFFFFFF,	/* PERF_SRC0..3 (byte n = PERF_SRCn) */
	parameter [7:0] PROT_SLOTS = 8'd31,
	parameter [15:0] PROT_GRANTS = 16'd8,
	parameter HAS_BOOT_DISP = 0,
	parameter [31:0] BOOT_DISP_FORMAT = 32'd0,
	parameter [31:0] BOOT_DISP_WIDTH = 32'd0,
	parameter [31:0] BOOT_DISP_HEIGHT = 32'd0,
	parameter [31:0] BOOT_DISP_STRIDE = 32'd0,
	parameter [31:0] BOOT_DISP_FB_OFFSET_LO = 32'd0,
	parameter [31:0] BOOT_DISP_FB_OFFSET_HI = 32'd0,
	parameter ENABLE_PROTECTED_MEMORY = 0
) (
	input wire clk,
	input wire rst_n,
	/* Register bus (from am_axi_regs or am_jtag_regs) */
	input wire reg_wr,
	input wire [16:0] reg_waddr,
	input wire [31:0] reg_wdata,
	input wire [3:0] reg_wstrb,
	input wire reg_rd,
	input wire [16:0] reg_raddr,
	output wire [31:0] reg_rdata,
	/* HCR snoop bus (to the other CP modules and atg_cpu) */
	output wire hcr_we,
	output wire [9:0] hcr_widx,
	output wire [31:0] hcr_wdata,
	output wire [31:0] hcr_wmask,
	output wire [9:0] hcr_ridx,
	output wire [9:0] hcr_ridx_ctl,
	output wire [29:0] hcr_ridx_ctl_rep,
	output wire [9:0] hcr_ridx_ring,
	output wire [59:0] hcr_ridx_ring_rep,
	output wire [9:0] hcr_ridx_fence,
	output wire [29:0] hcr_ridx_fence_rep,
	output wire [9:0] hcr_ridx_irq,
	output wire [9:0] hcr_ridx_dbg,
	output wire [9:0] hcr_ridx_disp,
	/* STATE alias (0x1000-0x1BFC, to atg_cp_state) */
	output wire alias_we,
	output wire [9:0] alias_idx,
	output wire [9:0] alias_ridx,
	/* Read data of the other modules (0 outside their registers) */
	input wire [31:0] ctl_rdata,
	input wire [31:0] irq_rdata,
	input wire [31:0] ring_rdata,
	input wire [31:0] fence_rdata,
	input wire [31:0] dbg_rdata,
	input wire [31:0] state_rdata,
	input wire [31:0] x_rdata,
	/* PERF */
	input wire [3:0] perf_busy,
	input wire perf_reset,
	/* MEM: WINDOW_CTRL.ENABLE, the local window is open (to the board's window path) */
	output wire win_en,
	/*
	 * Diagnostics: DIAG_CP_PC (0x074) and DIAG_CP_STATUS (0x078) are retired
	 * (read 0).  diag_pipe_fsm is read at 0x07C and, latched when diag_snap
	 * pulses, at 0x088: GHCI reserved offsets used for a temporary debug
	 * word (not part of the GHCI specification; a later revision may remove
	 * or move it).  The K7 shape has no such word (reads 0).
	 */
	input wire [31:0] diag_cp_pc,
	input wire [31:0] diag_cp_status,
	input wire [31:0] diag_pipe_fsm,
	input wire diag_snap,
	/* Capability input from atg_cp_caps */
	input wire [31:0] cap_boot_caps,
	/* Display handover and timestamp (to atg_cp_disp) */
	input wire disp_takeover,
	output wire [31:0] timestamp_lo,
	output wire [31:0] timestamp_hi
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	/*
	 * Legacy host registers, MEM/DISP2 window offsets: no longer in the GHCI 1.0 include/ghci_regs.vh (875e54b3
	 * restore).  Module-local copies with the previous values keep the
	 * current behavior until the follow-up GHCI 1.0 alignment steps.
	 */
	/* verilator lint_off UNUSEDPARAM */
	localparam [16:0] GHCI_REG_EXTCAP_PTR     = 17'h0000C;
	localparam [16:0] GHCI_REG_IRQ_SET        = 17'h00040;
	localparam [16:0] GHCI_REG_SCRATCH        = 17'h00044;
	localparam [16:0] GHCI_REG_TIMESTAMP_HI   = 17'h00060;
	localparam [16:0] GHCI_LEGACY_FENCE_LAST  = 17'h00070;
	localparam [16:0] GHCI_REG_DIAG_CP_PC     = 17'h00074;
	localparam [16:0] GHCI_REG_DIAG_CP_STATUS = 17'h00078;
	localparam [9:0] HCR_IDX_EXTCAP_PTR     = GHCI_REG_EXTCAP_PTR[11:2];     /* 3  (0x00C) */
	localparam [9:0] HCR_IDX_IRQ_SET        = GHCI_REG_IRQ_SET[11:2];        /* 16 (0x040) */
	localparam [9:0] HCR_IDX_SCRATCH        = GHCI_REG_SCRATCH[11:2];        /* 17 (0x044) */
	localparam [9:0] HCR_IDX_TIMESTAMP_HI   = GHCI_REG_TIMESTAMP_HI[11:2];   /* 24 (0x060) */
	localparam [9:0] HCR_IDX_FENCE_LAST     = GHCI_LEGACY_FENCE_LAST[11:2];  /* 28 (0x070) */
	localparam [9:0] HCR_IDX_DIAG_CP_PC     = GHCI_REG_DIAG_CP_PC[11:2];     /* 29 (0x074) */
	localparam [9:0] HCR_IDX_DIAG_CP_STATUS = GHCI_REG_DIAG_CP_STATUS[11:2]; /* 30 (0x078) */
	localparam [16:0] GHCI_MEM_WINDOW_CTRL  = 17'h00010;	/* from the MEM capability's register offset */
	/* verilator lint_on UNUSEDPARAM */

	localparam [11:0] MEM_OFF = 12'h100;	/* the MEM capability's registers (GHCI 1.0: 0x100-0x130) */
	localparam [11:0] A_WINDOW_CTRL = GHCI_REG_MEM_WINDOW_CTRL[11:0];
	localparam [9:0] I_WINDOW_CTRL = A_WINDOW_CTRL[11:2];
	localparam [0:0] HAS_WINDOW = XCAP_MASK[7] && WINDOW_BYTES != 32'd0;
	localparam [63:0] PMEM_LOCAL_BASE_64  = {32'd0, LOCAL_BASE};
	localparam [63:0] PMEM_LOCAL_BYTES_64 = {32'd0, LOCAL_BYTES};
	localparam [63:0] PMEM_TBYTES_RAW     = ((((PMEM_LOCAL_BYTES_64 >> 12) + 64'd7) >> 3) + 64'd4095) & ~64'd4095;
	localparam [0:0]  HAS_FW_VRAM         = XCAP_MASK[7] && (ENABLE_PROTECTED_MEMORY != 0) && (LOCAL_BYTES != 32'd0) &&
	                                        (PMEM_TBYTES_RAW != 64'd0) && (PMEM_TBYTES_RAW <= PMEM_LOCAL_BYTES_64);
	localparam [63:0] FW_VRAM_SIZE_64     = HAS_FW_VRAM ? PMEM_TBYTES_RAW : 64'd0;
	localparam [63:0] FW_VRAM_BASE_64     = HAS_FW_VRAM ? (PMEM_LOCAL_BASE_64 + PMEM_LOCAL_BYTES_64 - PMEM_TBYTES_RAW) : 64'd0;

	wire waddr_page0 = (reg_waddr[16:10] == 7'd0);
	wire waddr_in_win = waddr_page0 && !reg_waddr[9] && reg_waddr[8];

	/* Shallow parallel case on reg_waddr[9:2] (<= 9 cmos3). */
	wire wa_lo0 = (reg_waddr[1:0] == 2'b00);
	wire waddr_page0_lo = waddr_page0 && wa_lo0;
	reg [11:0] wdec_p0;
	always @(*) begin
		case (reg_waddr[9:2])
		GHCI_REG_CTRL[9:2]:          wdec_p0 = {2'b11, HCR_IDX_CTRL};
		GHCI_REG_FAULT_INFO[9:2]:    wdec_p0 = {2'b11, HCR_IDX_FAULT_INFO};
		GHCI_REG_RING_BASE_LO[9:2]:  wdec_p0 = {2'b11, HCR_IDX_RING_BASE_LO};
		GHCI_REG_RING_BASE_HI[9:2]:  wdec_p0 = {2'b11, HCR_IDX_RING_BASE_HI};
		GHCI_REG_RING_SIZE[9:2]:     wdec_p0 = {2'b11, HCR_IDX_RING_SIZE};
		GHCI_REG_RING_WPTR[9:2]:     wdec_p0 = {2'b11, HCR_IDX_RING_WPTR};
		GHCI_REG_IRQ_STATUS[9:2]:    wdec_p0 = {2'b11, HCR_IDX_IRQ_STATUS};
		GHCI_REG_IRQ_ENABLE[9:2]:    wdec_p0 = {2'b11, HCR_IDX_IRQ_ENABLE};
		GHCI_REG_WDT_CYCLES[9:2]:    wdec_p0 = {2'b11, HCR_IDX_WDT_CYCLES};
		default:                     wdec_p0 = {2'b00, HCR_IDX_INVALID};
		endcase
	end
	wire widx_named_ok    = waddr_page0_lo && wdec_p0[11];
	wire widx_named_sel   = waddr_page0_lo && wdec_p0[10];
	wire hcr_we_ok = waddr_in_win || widx_named_ok;

	/* Writes. */
	assign hcr_we = reg_wr && hcr_we_ok;
	wire hcr_widx_valid = waddr_in_win || widx_named_sel;
	assign hcr_widx[9:8] = hcr_widx_valid ? 2'b00 : 2'b11;
	assign hcr_widx[7:0] = hcr_widx_valid ? reg_waddr[9:2] : 8'hFF;
	assign hcr_wdata = reg_wdata;
	assign hcr_wmask = {{8{reg_wstrb[3]}}, {8{reg_wstrb[2]}}, {8{reg_wstrb[1]}}, {8{reg_wstrb[0]}}};
	/* 0x1000-0x1BFC: STATE[0..0x2FF]. Eliminated in GHCI 1.0. */
	assign alias_we = 1'b0;
	assign alias_idx = 10'd0;
	assign alias_ridx = 10'd0;

	wire is_scratch_wr = 1'b0;

	reg [31:0] scratch;
	reg win_q;
	reg boot_disp_active_r;
	reg [31:0] counter;
	reg [31:0] counter_hi;
	reg [127:0] perf;	/* PERF0..3, PERFn in bits 32n+31:32n */
	wire perf_clear_raw = perf_reset;
	wire [3:0] is_scr_wr_b = {4{is_scratch_wr}} & reg_wstrb;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] perf_rst_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			perf_rst_q <= 8'hFF;
		else
			perf_rst_q <= {8{perf_reset}};
	end
	wire perf_clear = perf_clear_raw;
	integer i;

	/* COUNTER + 1, COUNTER_HI + 1, PERFn + busy via pure-Boolean parallel prefix incrementers (no +). */
	function [32:0] fn_inc32_co;
		input [31:0] a;
		reg [31:0] p1, p2, p3, p4, c_in;
		reg co;
		begin
			p1 = a & {a[30:0], 1'b1};
			p2 = p1 & {p1[29:0], 2'b11};
			p3 = p2 & {p2[27:0], 4'hF};
			p4 = p3 & {p3[23:0], 8'hFF};
			c_in[0] = 1'b1;
			c_in[7:1]   = p4[6:0];
			c_in[15:8]  = p4[14:7];
			c_in[23:16] = p4[22:15] & {8{p4[15]}};
			c_in[31:24] = p4[30:23] & {8{p4[23] & p4[15]}};
			co = p4[31] & p4[15];
			fn_inc32_co = {co, a ^ c_in};
		end
	endfunction

	wire [31:0] counter_n;
	wire [31:0] counter_hi_n;
	wire counter_hi_co;
	wire [127:0] perf_n;
	wire [4:0] inc_co;

	wire [32:0] cnt_res = fn_inc32_co(counter);
	assign inc_co[4] = cnt_res[32];
	assign counter_n = cnt_res[31:0];
	wire [32:0] cth_res = fn_inc32_co(counter_hi);
	assign counter_hi_co = cth_res[32];
	assign counter_hi_n  = cth_res[31:0];
	(* keep = "true", equivalent_register_removal = "no" *) reg counter_co_r0a, counter_co_r0b, counter_co_r1a, counter_co_r1b;

	genvar g;
	generate
		for (g = 0; g < 4; g = g + 1) begin : perf_inc
			wire [32:0] pf_res = fn_inc32_co(perf[g*32 +: 32]);
			wire [31:0] pf_p1 = pf_res[31:0];
			wire pf_co = pf_res[32];
			assign perf_n[g*32 +: 32] = perf_busy[g] ? pf_p1 : perf[g*32 +: 32];
			assign inc_co[g] = perf_busy[g] ? pf_co : 1'b0;
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			scratch <= 32'd0;
			win_q <= HAS_WINDOW;
			boot_disp_active_r <= (HAS_BOOT_DISP != 0) ? 1'b1 : 1'b0;
		end else begin
			if (is_scr_wr_b[0]) scratch[7:0]   <= reg_wdata[7:0];
			if (is_scr_wr_b[1]) scratch[15:8]  <= reg_wdata[15:8];
			if (is_scr_wr_b[2]) scratch[23:16] <= reg_wdata[23:16];
			if (is_scr_wr_b[3]) scratch[31:24] <= reg_wdata[31:24];
			if (HAS_WINDOW && hcr_we && hcr_widx == I_WINDOW_CTRL && reg_wstrb[0])
				win_q <= hcr_wdata[0];
			if (disp_takeover)
				boot_disp_active_r <= 1'b0;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			counter <= TIMESTAMP_INIT[31:0];
			counter_co_r0a <= (TIMESTAMP_INIT[31:0] == 32'hFFFF_FFFF);
			counter_co_r0b <= (TIMESTAMP_INIT[31:0] == 32'hFFFF_FFFF);
			counter_co_r1a <= (TIMESTAMP_INIT[31:0] == 32'hFFFF_FFFF);
			counter_co_r1b <= (TIMESTAMP_INIT[31:0] == 32'hFFFF_FFFF);
		end else begin
			counter <= counter_n;
			counter_co_r0a <= (counter == 32'hFFFF_FFFE);
			counter_co_r0b <= (counter == 32'hFFFF_FFFE);
			counter_co_r1a <= (counter == 32'hFFFF_FFFE);
			counter_co_r1b <= (counter == 32'hFFFF_FFFE);
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			counter_hi[15:0] <= TIMESTAMP_INIT[47:32];
		end else begin
			if (counter_co_r0a) counter_hi[7:0]  <= counter_hi_n[7:0];
			if (counter_co_r0b) counter_hi[15:8] <= counter_hi_n[15:8];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			counter_hi[31:16] <= TIMESTAMP_INIT[63:48];
		end else begin
			if (counter_co_r1a) counter_hi[23:16] <= counter_hi_n[23:16];
			if (counter_co_r1b) counter_hi[31:24] <= counter_hi_n[31:24];
		end
	end

	genvar gp;
	generate
		for (gp = 0; gp < 8; gp = gp + 1) begin : g_perf_ff
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					perf[gp * 16 +: 16] <= 16'd0;
				else if (perf_rst_q[gp])
					perf[gp * 16 +: 16] <= 16'd0;
				else
					perf[gp * 16 +: 16] <= perf_n[gp * 16 +: 16];
			end
		end
	endgenerate

	/*
	 * Debug word (see diag_pipe_fsm above): two pipeline stages for the
	 * long route from atg_top, then the copy latched by diag_snap.  The
	 * latch is cleared only by rst_n, not by CTRL.RESET.  Not built for
	 * the K7 shape.
	 */
	reg [31:0] diag_pfsm_p, diag_pfsm_q, diag_pfsm_wdt_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			diag_pfsm_p <= 32'd0;
			diag_pfsm_q <= 32'd0;
		end else begin
			diag_pfsm_p <= diag_pipe_fsm;
			diag_pfsm_q <= diag_pfsm_p;
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			diag_pfsm_wdt_q[15:0] <= 16'd0;
		end else if (diag_snap) begin
			diag_pfsm_wdt_q[15:0] <= diag_pfsm_q[15:0];
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			diag_pfsm_wdt_q[31:16] <= 16'd0;
		end else if (diag_snap) begin
			diag_pfsm_wdt_q[31:16] <= diag_pfsm_q[31:16];
		end
	end

	/* {is_valid, ridx[9:0]} in parallel: factor addr[16:10]==0 && addr[1:0]==0 so case checks 8b only (<= 9 cmos3). */
	function [10:0] hcr_reg_rdec;
		input [16:0] addr;
		reg p0_ok;
		reg [10:0] cdec;
		begin
			p0_ok = (addr[16:9] == 8'd0) && (addr[1:0] == 2'b00);
			case (addr[7:2])
			GHCI_REG_MAGIC[7:2]:          cdec = {1'b1, HCR_IDX_MAGIC};
			GHCI_REG_VERSION[7:2]:        cdec = {1'b1, HCR_IDX_VERSION};
			GHCI_REG_BOOT_CAPS[7:2]:      cdec = {1'b1, HCR_IDX_BOOT_CAPS};
			GHCI_REG_STATUS[7:2]:         cdec = {1'b1, HCR_IDX_STATUS};
			GHCI_REG_CTRL[7:2]:           cdec = {1'b1, HCR_IDX_CTRL};
			GHCI_REG_FAULT_INFO[7:2]:     cdec = {1'b1, HCR_IDX_FAULT_INFO};
			GHCI_REG_FAULT_ADDR_LO[7:2]:  cdec = {1'b1, HCR_IDX_FAULT_ADDR_LO};
			GHCI_REG_FAULT_ADDR_HI[7:2]:  cdec = {1'b1, HCR_IDX_FAULT_ADDR_HI};
			GHCI_REG_RING_BASE_LO[7:2]:   cdec = {1'b1, HCR_IDX_RING_BASE_LO};
			GHCI_REG_RING_BASE_HI[7:2]:   cdec = {1'b1, HCR_IDX_RING_BASE_HI};
			GHCI_REG_RING_SIZE[7:2]:      cdec = {1'b1, HCR_IDX_RING_SIZE};
			GHCI_REG_RING_WPTR[7:2]:      cdec = {1'b1, HCR_IDX_RING_WPTR};
			GHCI_REG_RING_RPTR[7:2]:      cdec = {1'b1, HCR_IDX_RING_RPTR};
			GHCI_REG_IRQ_STATUS[7:2]:     cdec = {1'b1, HCR_IDX_IRQ_STATUS};
			GHCI_REG_IRQ_ENABLE[7:2]:     cdec = {1'b1, HCR_IDX_IRQ_ENABLE};
			GHCI_REG_WDT_CYCLES[7:2]:     cdec = {1'b1, HCR_IDX_WDT_CYCLES};
			GHCI_REG_SESSION_ACTIVE[7:2]: cdec = {1'b1, HCR_IDX_SESSION_ACTIVE};
			GHCI_REG_FAULT_SESSION[7:2]:  cdec = {1'b1, HCR_IDX_FAULT_SESSION};
			default:                      cdec = {1'b0, HCR_IDX_INVALID};
			endcase
			hcr_reg_rdec = p0_ok ? (addr[8] ? {1'b1, addr[11:2]} : cdec) : {1'b0, HCR_IDX_INVALID};
		end
	endfunction

	function [9:0] hcr_reg_ridx;
		input [16:0] addr;
		reg [10:0] dec;
		begin
			dec = hcr_reg_rdec(addr);
			hcr_reg_ridx = dec[9:0];
		end
	endfunction

	/* Reads: the registered index, answered the next cycle. */
	wire [9:0] ridx_q = 10'd0;
	(* max_fanout = 16, keep = "true", equivalent_register_removal = "no" *) reg [9:0] ridx_q_ext;
	(* max_fanout = 16, keep = "true", equivalent_register_removal = "no" *) reg [9:0] ridx_q_ctl, ridx_q_ctl_1, ridx_q_ctl_2;
	(* max_fanout = 16, keep = "true", equivalent_register_removal = "no" *) reg [9:0] ridx_q_ring, ridx_q_ring_1, ridx_q_ring_2, ridx_q_ring_3, ridx_q_ring_4, ridx_q_ring_5;
	(* max_fanout = 16, keep = "true", equivalent_register_removal = "no" *) reg [9:0] ridx_q_fence, ridx_q_fence_1, ridx_q_fence_2;
	(* max_fanout = 16, keep = "true", equivalent_register_removal = "no" *) reg [9:0] ridx_q_irq;
	(* max_fanout = 16, keep = "true", equivalent_register_removal = "no" *) reg [9:0] ridx_q_dbg;
	(* max_fanout = 16, keep = "true", equivalent_register_removal = "no" *) reg [9:0] ridx_q_disp;
	wire [16:0] raddr_q = 17'd0;
	reg rd_hcr_q;
	reg rd_hcr_lo_q, rd_hcr_hi_q;
	reg rd_state_q;

	function [9:0] hcr_reg_ridx_lo;
		input [16:0] addr;
		reg p0_ok;
		reg [5:0] idx_lo;
		begin
			p0_ok = (addr[16:10] == 7'd0) && (addr[1:0] == 2'b00);
			case (addr[7:2])
			GHCI_REG_MAGIC[7:2]:          idx_lo = HCR_IDX_MAGIC[5:0];
			GHCI_REG_VERSION[7:2]:        idx_lo = HCR_IDX_VERSION[5:0];
			GHCI_REG_BOOT_CAPS[7:2]:      idx_lo = HCR_IDX_BOOT_CAPS[5:0];
			GHCI_REG_STATUS[7:2]:         idx_lo = HCR_IDX_STATUS[5:0];
			GHCI_REG_CTRL[7:2]:           idx_lo = HCR_IDX_CTRL[5:0];
			GHCI_REG_FAULT_INFO[7:2]:     idx_lo = HCR_IDX_FAULT_INFO[5:0];
			GHCI_REG_FAULT_ADDR_LO[7:2]:  idx_lo = HCR_IDX_FAULT_ADDR_LO[5:0];
			GHCI_REG_FAULT_ADDR_HI[7:2]:  idx_lo = HCR_IDX_FAULT_ADDR_HI[5:0];
			GHCI_REG_RING_BASE_LO[7:2]:   idx_lo = HCR_IDX_RING_BASE_LO[5:0];
			GHCI_REG_RING_BASE_HI[7:2]:   idx_lo = HCR_IDX_RING_BASE_HI[5:0];
			GHCI_REG_RING_SIZE[7:2]:      idx_lo = HCR_IDX_RING_SIZE[5:0];
			GHCI_REG_RING_WPTR[7:2]:      idx_lo = HCR_IDX_RING_WPTR[5:0];
			GHCI_REG_RING_RPTR[7:2]:      idx_lo = HCR_IDX_RING_RPTR[5:0];
			GHCI_REG_IRQ_STATUS[7:2]:     idx_lo = HCR_IDX_IRQ_STATUS[5:0];
			GHCI_REG_IRQ_ENABLE[7:2]:     idx_lo = HCR_IDX_IRQ_ENABLE[5:0];
			GHCI_REG_WDT_CYCLES[7:2]:     idx_lo = HCR_IDX_WDT_CYCLES[5:0];
			GHCI_REG_SESSION_ACTIVE[7:2]: idx_lo = HCR_IDX_SESSION_ACTIVE[5:0];
			GHCI_REG_FAULT_SESSION[7:2]:  idx_lo = HCR_IDX_FAULT_SESSION[5:0];
			default:                      idx_lo = HCR_IDX_INVALID[5:0];
			endcase
			hcr_reg_ridx_lo = {!p0_ok, 1'b0, addr[9:8], idx_lo};
		end
	endfunction
	wire [10:0] rdec_c = hcr_reg_rdec(reg_raddr);
	wire [9:0] ridx_c = rdec_c[9:0];
	wire [9:0] ridx_lo_c = hcr_reg_ridx_lo(reg_raddr);
	wire rd_hcr_c = rdec_c[10];
	wire p0_ok_c = (reg_raddr[16:10] == 7'd0) && (reg_raddr[1:0] == 2'b00);
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_p0_ok_q_r, rd_state_q_r, rd_hcr_ring_q_r, rd_hcr_ctl_q_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] rd_hcr_lo_q_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] rd_hcr_hi_q_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] sel_scr_q, sel_cnt_q, sel_pc_q, sel_st_q, sel_cnthi_q, sel_dgl_q, sel_dgs_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ridx_q_ext <= 10'd0;
			rd_hcr_q <= 1'b0;
		end else begin
			ridx_q_ext <= ridx_c;
			if (reg_rd) rd_hcr_q <= 1'b0;
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ridx_q_ctl <= 10'd0;
			ridx_q_ctl_1 <= 10'd0;
			ridx_q_ctl_2 <= 10'd0;
		end else begin
			ridx_q_ctl <= ridx_lo_c;
			ridx_q_ctl_1 <= ridx_lo_c;
			ridx_q_ctl_2 <= ridx_lo_c;
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ridx_q_ring <= 10'd0;
			ridx_q_ring_1 <= 10'd0;
			ridx_q_ring_2 <= 10'd0;
		end else begin
			ridx_q_ring <= ridx_lo_c;
			ridx_q_ring_1 <= ridx_lo_c;
			ridx_q_ring_2 <= ridx_lo_c;
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ridx_q_ring_3 <= 10'd0;
			ridx_q_ring_4 <= 10'd0;
			ridx_q_ring_5 <= 10'd0;
		end else begin
			ridx_q_ring_3 <= ridx_lo_c;
			ridx_q_ring_4 <= ridx_lo_c;
			ridx_q_ring_5 <= ridx_lo_c;
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ridx_q_fence <= 10'd0;
			ridx_q_fence_1 <= 10'd0;
			ridx_q_fence_2 <= 10'd0;
		end else begin
			ridx_q_fence <= ridx_lo_c;
			ridx_q_fence_1 <= ridx_lo_c;
			ridx_q_fence_2 <= ridx_lo_c;
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ridx_q_irq <= 10'd0;
			ridx_q_dbg <= 10'd0;
			ridx_q_disp <= 10'd0;
		end else begin
			ridx_q_irq <= ridx_lo_c;
			ridx_q_dbg <= ridx_lo_c;
			ridx_q_disp <= {!p0_ok_c, reg_raddr[10:2]};
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rd_hcr_lo_q <= 1'b0;
			rd_hcr_hi_q <= 1'b0;
			rd_state_q <= 1'b0;
			r_p0_ok_q_r <= 4'd0;
			rd_hcr_lo_q_r <= 8'd0;
			rd_hcr_ring_q_r <= 4'd0;
			rd_hcr_ctl_q_r <= 4'd0;
			rd_hcr_hi_q_r <= 2'd0;
			rd_state_q_r <= 4'd0;
		end else if (reg_rd) begin
			rd_hcr_lo_q <= 1'b0;
			rd_hcr_hi_q <= 1'b0;
			rd_state_q <= 1'b0;
			r_p0_ok_q_r <= {4{p0_ok_c}};
			rd_hcr_lo_q_r <= {8{rd_hcr_c && (ridx_c[9:6] == 4'd0)}};
			rd_hcr_ring_q_r <= {4{rd_hcr_c && (ridx_c[9:6] == 4'd0)}};
			rd_hcr_ctl_q_r <= {4{rd_hcr_c && (ridx_c[9:6] == 4'd0)}};
			rd_hcr_hi_q_r <= {2{rd_hcr_c && ((ridx_c[9:6] != 4'd0) || (ridx_c == HCR_IDX_SESSION_ACTIVE))}};
			rd_state_q_r <= 4'd0;
		end
	end

	assign hcr_ridx = ridx_q_ext;
	assign hcr_ridx_ctl = ridx_q_ctl;
	assign hcr_ridx_ctl_rep = {ridx_q_ctl_2, ridx_q_ctl_1, ridx_q_ctl};
	assign hcr_ridx_ring = ridx_q_ring;
	assign hcr_ridx_ring_rep = {ridx_q_ring_5, ridx_q_ring_4, ridx_q_ring_3, ridx_q_ring_2, ridx_q_ring_1, ridx_q_ring};
	assign hcr_ridx_fence = ridx_q_fence;
	assign hcr_ridx_fence_rep = {ridx_q_fence_2, ridx_q_fence_1, ridx_q_fence};
	assign hcr_ridx_irq = ridx_q_irq;
	assign hcr_ridx_dbg = ridx_q_dbg;
	assign hcr_ridx_disp = ridx_q_disp;
	assign win_en = win_q;
	assign timestamp_lo = counter;
	assign timestamp_hi = counter_hi;

	/* The extended capability list: entry k's byte offset. */
	function integer xcap_off;
		input integer k;
		xcap_off = 256 + k * 8;
	endfunction

	function [31:0] xcap_ptr;
		input integer id;
		case (id)
		1: xcap_ptr = DISP_OFFSET;
		2: xcap_ptr = 32'd0;
		3: xcap_ptr = 32'h00000160;
		4: xcap_ptr = 32'h00000180;
		6: xcap_ptr = 32'h00000170;
		7: xcap_ptr = 32'h00000140;
		8: xcap_ptr = {20'd0, MEM_OFF};
		9: xcap_ptr = 32'h000001D0;	/* PROT: atg_cp_prot answers its registers */
		10: xcap_ptr = 32'h00000140;
		11: xcap_ptr = 32'd0;
		default: xcap_ptr = 32'd0;
		endcase
	endfunction

	/* The list word at byte offset off (0 if none). */
	function [31:0] xcap_word;
		input [11:0] off;
		integer id, id2, k, k2, o;
		reg [15:0] nxt;
		begin
			xcap_word = 32'd0;
			o = {20'd0, off};
			k = 0;
			for (id = 1; id <= 11; id = id + 1)
				if (XCAP_MASK[id - 1]) begin
					/* The next entry, in dwords from this one. */
					nxt = 16'd0;
					k2 = k + 1;
					for (id2 = 11; id2 > id; id2 = id2 - 1)
						if (XCAP_MASK[id2 - 1])
							/* verilator lint_off WIDTHTRUNC */
							nxt = (xcap_off(k2) - xcap_off(k)) / 4;	/* < 2^16 */
							/* verilator lint_on WIDTHTRUNC */
					if (o == xcap_off(k))
						xcap_word = {nxt, 8'd1, id[7:0]};
					if (o == xcap_off(k) + 4)
						xcap_word = xcap_ptr(id);
					k = k + 1;
				end
		end
	endfunction

	reg [31:0] own;
	wire [11:0] roff = {ridx_q, 2'b00};

	always @(*) begin
		own = 32'd0;
		case (raddr_q)
		GHCI_REG_MAGIC: own = GHCI_MAGIC_VALUE;
		GHCI_REG_VERSION: own = {16'd1, GHCI_MINOR[15:0]};
		GHCI_REG_BOOT_CAPS: own = cap_boot_caps;
		GHCI_REG_FAULT_ADDR_HI: own = 32'd0;
		GHCI_REG_RING_BASE_HI: own = 32'd0;
		GHCI_REG_MEM_VRAM_BASE_LO: own = XCAP_MASK[7] ? LOCAL_BASE : 32'd0;
		GHCI_REG_MEM_VRAM_BASE_HI: own = 32'd0;
		GHCI_REG_MEM_VRAM_SIZE_LO: own = XCAP_MASK[7] ? LOCAL_BYTES : 32'd0;
		GHCI_REG_MEM_VRAM_SIZE_HI: own = 32'd0;
		GHCI_REG_MEM_FW_VRAM_BASE_LO: own = FW_VRAM_BASE_64[31:0];
		GHCI_REG_MEM_FW_VRAM_BASE_HI: own = FW_VRAM_BASE_64[63:32];
		GHCI_REG_MEM_FW_VRAM_SIZE_LO: own = FW_VRAM_SIZE_64[31:0];
		GHCI_REG_MEM_FW_VRAM_SIZE_HI: own = FW_VRAM_SIZE_64[63:32];
		GHCI_REG_MEM_HOST_LIMIT_LO: own = XCAP_MASK[7] ? HOST_LIMIT : 32'd0;
		GHCI_REG_MEM_HOST_LIMIT_HI: own = 32'd0;
		GHCI_REG_MEM_WINDOW_SIZE_LO: own = XCAP_MASK[7] ? WINDOW_BYTES : 32'd0;
		GHCI_REG_MEM_WINDOW_SIZE_HI: own = 32'd0;
		GHCI_REG_MEM_WINDOW_CTRL: own = XCAP_MASK[7] ? {31'd0, win_q} : 32'd0;
		GHCI_REG_BOOT_DISP_STATUS: own = (HAS_BOOT_DISP != 0) ? {30'd0, 1'b1, boot_disp_active_r} : 32'd0;
		GHCI_REG_BOOT_DISP_FORMAT: own = (HAS_BOOT_DISP != 0) ? (boot_disp_active_r ? BOOT_DISP_FORMAT : 32'd0) : 32'd0;
		GHCI_REG_BOOT_DISP_WIDTH: own = (HAS_BOOT_DISP != 0) ? (boot_disp_active_r ? BOOT_DISP_WIDTH : 32'd0) : 32'd0;
		GHCI_REG_BOOT_DISP_HEIGHT: own = (HAS_BOOT_DISP != 0) ? (boot_disp_active_r ? BOOT_DISP_HEIGHT : 32'd0) : 32'd0;
		GHCI_REG_BOOT_DISP_STRIDE: own = (HAS_BOOT_DISP != 0) ? (boot_disp_active_r ? BOOT_DISP_STRIDE : 32'd0) : 32'd0;
		17'h00154: own = 32'd0;
		GHCI_REG_BOOT_DISP_FB_OFFSET_LO: own = (HAS_BOOT_DISP != 0) ? (boot_disp_active_r ? BOOT_DISP_FB_OFFSET_LO : 32'd0) : 32'd0;
		GHCI_REG_BOOT_DISP_FB_OFFSET_HI: own = (HAS_BOOT_DISP != 0) ? (boot_disp_active_r ? BOOT_DISP_FB_OFFSET_HI : 32'd0) : 32'd0;
		default: own = 32'd0;
		endcase
	end

	function [31:0] calc_own_reg;
		input [11:0] roff_in;
		input win_in;
		input bd_act_in;
		reg [31:0] v;
		begin
			v = 32'd0;
			case ({5'd0, roff_in})
			GHCI_REG_MAGIC: v = GHCI_MAGIC_VALUE;
			GHCI_REG_VERSION: v = {16'd1, GHCI_MINOR[15:0]};
			GHCI_REG_BOOT_CAPS: v = cap_boot_caps;
			GHCI_REG_EXTCAP_PTR: v = 32'd0;
			GHCI_REG_MEM_VRAM_BASE_LO: v = XCAP_MASK[7] ? LOCAL_BASE : 32'd0;
			GHCI_REG_MEM_VRAM_SIZE_LO: v = XCAP_MASK[7] ? LOCAL_BYTES : 32'd0;
			GHCI_REG_MEM_FW_VRAM_BASE_LO: v = FW_VRAM_BASE_64[31:0];
			GHCI_REG_MEM_FW_VRAM_BASE_HI: v = FW_VRAM_BASE_64[63:32];
			GHCI_REG_MEM_FW_VRAM_SIZE_LO: v = FW_VRAM_SIZE_64[31:0];
			GHCI_REG_MEM_FW_VRAM_SIZE_HI: v = FW_VRAM_SIZE_64[63:32];
			GHCI_REG_MEM_HOST_LIMIT_LO: v = XCAP_MASK[7] ? HOST_LIMIT : 32'd0;
			GHCI_REG_MEM_WINDOW_SIZE_LO: v = XCAP_MASK[7] ? WINDOW_BYTES : 32'd0;
			GHCI_REG_MEM_WINDOW_CTRL: v = XCAP_MASK[7] ? {31'd0, win_in} : 32'd0;
			GHCI_REG_BOOT_DISP_STATUS: if (HAS_BOOT_DISP != 0) v = {30'd0, 1'b1, bd_act_in};
			GHCI_REG_BOOT_DISP_FORMAT: if (HAS_BOOT_DISP != 0) v = bd_act_in ? BOOT_DISP_FORMAT : 32'd0;
			GHCI_REG_BOOT_DISP_WIDTH: if (HAS_BOOT_DISP != 0) v = bd_act_in ? BOOT_DISP_WIDTH : 32'd0;
			GHCI_REG_BOOT_DISP_HEIGHT: if (HAS_BOOT_DISP != 0) v = bd_act_in ? BOOT_DISP_HEIGHT : 32'd0;
			GHCI_REG_BOOT_DISP_STRIDE: if (HAS_BOOT_DISP != 0) v = bd_act_in ? BOOT_DISP_STRIDE : 32'd0;
			17'h00154: if (HAS_BOOT_DISP != 0) v = 32'd0;
			GHCI_REG_BOOT_DISP_FB_OFFSET_LO: if (HAS_BOOT_DISP != 0) v = bd_act_in ? BOOT_DISP_FB_OFFSET_LO : 32'd0;
			GHCI_REG_BOOT_DISP_FB_OFFSET_HI: if (HAS_BOOT_DISP != 0) v = bd_act_in ? BOOT_DISP_FB_OFFSET_HI : 32'd0;
			default: ;
			endcase
			calc_own_reg = v;
		end
	endfunction

	wire [7:0] roff_pre_lo = {reg_raddr[7:2], 2'b00};
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] r_off_q0, r_off_q1, r_off_q2, r_off_q3, r_off_q4, r_off_q5, r_off_q6, r_off_q7;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sel_scr_q   <= 2'd0;
			sel_cnt_q   <= 2'd0;
			sel_pc_q    <= 2'd0;
			sel_st_q    <= 2'd0;
			sel_cnthi_q <= 2'd0;
			sel_dgl_q   <= 2'd0;
			sel_dgs_q   <= 2'd0;
		end else if (reg_rd) begin
			sel_scr_q   <= {2{(roff_pre_lo == GHCI_REG_SCRATCH[7:0])}};
			sel_cnt_q   <= 2'd0;
			sel_pc_q    <= 2'd0;
			sel_st_q    <= 2'd0;
			sel_cnthi_q <= {2{(roff_pre_lo == GHCI_REG_TIMESTAMP_HI[7:0])}};
			sel_dgl_q   <= {2{p0_ok_c && (reg_raddr[9:2] == ATG1_DBG_PIPE_FSM[9:2])}};
			sel_dgs_q   <= {2{p0_ok_c && (reg_raddr[9:2] == ATG1_DBG_PIPE_FSM_WDT[9:2])}};
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_off_q0 <= 10'd0;
		else        r_off_q0 <= reg_raddr[11:2];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_off_q1 <= 10'd0;
		else        r_off_q1 <= reg_raddr[11:2];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_off_q2 <= 10'd0;
		else        r_off_q2 <= reg_raddr[11:2];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_off_q3 <= 10'd0;
		else        r_off_q3 <= reg_raddr[11:2];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_off_q4 <= 10'd0;
		else        r_off_q4 <= reg_raddr[11:2];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_off_q5 <= 10'd0;
		else        r_off_q5 <= reg_raddr[11:2];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_off_q6 <= 10'd0;
		else        r_off_q6 <= reg_raddr[11:2];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_off_q7 <= 10'd0;
		else        r_off_q7 <= reg_raddr[11:2];
	end

	wire [31:0] own_c_s0 = calc_own_reg({r_off_q0, 2'b00}, win_q, boot_disp_active_r);
	wire [31:0] own_c_s1 = calc_own_reg({r_off_q1, 2'b00}, win_q, boot_disp_active_r);
	wire [31:0] own_c_s2 = calc_own_reg({r_off_q2, 2'b00}, win_q, boot_disp_active_r);
	wire [31:0] own_c_s3 = calc_own_reg({r_off_q3, 2'b00}, win_q, boot_disp_active_r);
	wire [31:0] own_c_s4 = calc_own_reg({r_off_q4, 2'b00}, win_q, boot_disp_active_r);
	wire [31:0] own_c_s5 = calc_own_reg({r_off_q5, 2'b00}, win_q, boot_disp_active_r);
	wire [31:0] own_c_s6 = calc_own_reg({r_off_q6, 2'b00}, win_q, boot_disp_active_r);
	wire [31:0] own_c_s7 = calc_own_reg({r_off_q7, 2'b00}, win_q, boot_disp_active_r);
	wire [31:0] own_c_w  = {
		own_c_s7[31:28], own_c_s6[27:24], own_c_s5[23:20], own_c_s4[19:16],
		own_c_s3[15:12], own_c_s2[11:8],  own_c_s1[7:4],   own_c_s0[3:0]
	};

	genvar gi_rb;
	generate
		for (gi_rb = 0; gi_rb < 4; gi_rb = gi_rb + 1) begin : g_rb_rd
			localparam integer RLO = gi_rb * 8;
			wire [7:0] own_sel_b = rd_hcr_lo_q_r[4 + gi_rb] ? (
				(sel_scr_q[gi_rb >> 1]   ? scratch[RLO +: 8]        : 8'd0) |
				(sel_cnt_q[gi_rb >> 1]   ? counter[RLO +: 8]        : 8'd0) |
				(sel_pc_q[gi_rb >> 1]    ? diag_cp_pc[RLO +: 8]     : 8'd0) |
				(sel_st_q[gi_rb >> 1]    ? diag_cp_status[RLO +: 8] : 8'd0) |
				(sel_cnthi_q[gi_rb >> 1] ? counter_hi[RLO +: 8]     : 8'd0)) : 8'd0;
			wire [7:0] hcr_other_lo_b = rd_hcr_lo_q_r[gi_rb] ?
				(irq_rdata[RLO +: 8] | fence_rdata[RLO +: 8] | dbg_rdata[RLO +: 8]) : 8'd0;
			wire [7:0] hix_b = rd_hcr_hi_q_r[gi_rb >> 1] ? x_rdata[RLO +: 8] : 8'd0;
			wire [7:0] dg_b = (sel_dgl_q[gi_rb >> 1] ? diag_pfsm_q[RLO +: 8] : 8'd0) |
				(sel_dgs_q[gi_rb >> 1] ? diag_pfsm_wdt_q[RLO +: 8] : 8'd0);
			wire [7:0] non_cr_b = rd_state_q_r[gi_rb] ? state_rdata[RLO +: 8] : (hcr_other_lo_b | own_sel_b | hix_b | dg_b);
			wire [7:0] cr_ctl_n  = ~({8{rd_hcr_ctl_q_r[gi_rb]}}  & ctl_rdata[RLO +: 8]);
			wire [7:0] cr_ring_n = ~({8{rd_hcr_ring_q_r[gi_rb]}} & ring_rdata[RLO +: 8]);
			wire [7:0] cr_own_n  = ~({8{r_p0_ok_q_r[gi_rb]}}     & own_c_w[RLO +: 8]);
			assign reg_rdata[RLO +: 8] = ~((~non_cr_b) & cr_ctl_n & cr_ring_n & cr_own_n);
		end
	endgenerate
	wire unused_asic_rd = &{1'b0, rd_hcr_q, rd_hcr_lo_q, rd_hcr_hi_q, rd_state_q};

	wire unused_ok = &{1'b0, reg_waddr[1:0], reg_raddr[1:0], inc_co, raddr_q[1:0],
		diag_pipe_fsm, diag_snap, counter, counter_hi_co, DEVICE_VERSION, ISA_ID, NATIVE_ISA_ID, VEND,
		HAS_WINDOW, I_WINDOW_CTRL};

endmodule

`default_nettype wire
