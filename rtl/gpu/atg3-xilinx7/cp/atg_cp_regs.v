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
output wire [9:0] hcr_ridx_ring,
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
wire [9:0] widx_named = wdec_p0[9:0];
wire hcr_we_ok = waddr_in_win || widx_named_ok;

	/* Writes. */
assign hcr_we = reg_wr && hcr_we_ok;
assign hcr_widx = widx_named_sel ? widx_named :
		(waddr_in_win ? {2'b00, reg_waddr[9:2]} : HCR_IDX_INVALID);
assign hcr_wdata = reg_wdata;
	wire regs_rst_high;
	assign regs_rst_high = ~(rst_n);

wire [3:0] reg_wstrb_m;
wire [31:0] hcr_wmask_b;
	genvar g_sb, g_sbit;
	generate
		for (g_sb = 0; g_sb < 4; g_sb = g_sb + 1) begin : g_sb_gen
			assign reg_wstrb_m[g_sb] = reg_wstrb[g_sb];
			for (g_sbit = 0; g_sbit < 8; g_sbit = g_sbit + 1) begin : g_sbit_gen
				assign hcr_wmask_b[g_sb*8 + g_sbit] = reg_wstrb_m[g_sb];
			end
		end
	endgenerate
assign hcr_wmask = hcr_wmask_b;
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
wire [1:0] scratch_we_b;
	assign scratch_we_b[0] = is_scratch_wr;
	assign scratch_we_b[1] = is_scratch_wr;

	wire [7:0] perf_rst_b;
	genvar g_pc;
	generate
		for (g_pc = 0; g_pc < 8; g_pc = g_pc + 1) begin : g_perf_clr
			LUT2 #(.INIT(4'hE)) u_pc (.I0(regs_rst_high), .I1(perf_clear_raw), .O(perf_rst_b[g_pc]));
		end
	endgenerate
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
	reg counter_co_r0, counter_co_r1;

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

	always @(posedge clk or posedge regs_rst_high) begin
		if (regs_rst_high) begin
			scratch <= 32'd0;
			counter <= TIMESTAMP_INIT[31:0];
			counter_hi <= TIMESTAMP_INIT[63:32];
			counter_co_r0 <= (TIMESTAMP_INIT[31:0] == 32'hFFFF_FFFF);
			counter_co_r1 <= (TIMESTAMP_INIT[31:0] == 32'hFFFF_FFFF);
			win_q <= HAS_WINDOW;
			boot_disp_active_r <= (HAS_BOOT_DISP != 0) ? 1'b1 : 1'b0;
			perf <= 128'd0;
		end else begin
			counter <= counter_n;
			counter_co_r0 <= (counter == 32'hFFFF_FFFE);
			counter_co_r1 <= (counter == 32'hFFFF_FFFE);
			if (counter_co_r0)
				counter_hi[15:0] <= counter_hi_n[15:0];
			if (counter_co_r1)
				counter_hi[31:16] <= counter_hi_n[31:16];
			if (scratch_we_b[0])
				scratch[15:0] <= (scratch[15:0] & ~hcr_wmask[15:0]) | (hcr_wdata[15:0] & hcr_wmask[15:0]);
			if (scratch_we_b[1])
				scratch[31:16] <= (scratch[31:16] & ~hcr_wmask[31:16]) | (hcr_wdata[31:16] & hcr_wmask[31:16]);
			if (HAS_WINDOW && hcr_we && hcr_widx == I_WINDOW_CTRL && reg_wstrb[0])
				win_q <= hcr_wdata[0];
			if (disp_takeover)
				boot_disp_active_r <= 1'b0;
			for (i = 0; i < 8; i = i + 1)
				if (perf_rst_b[i])
					perf[i * 16 +: 16] <= 16'd0;
				else
					perf[i * 16 +: 16] <= perf_n[i * 16 +: 16];
		end
	end

	/*
	 * Debug word (see diag_pipe_fsm above): two pipeline stages for the
	 * long route from atg_top, then the copy latched by diag_snap.  The
	 * latch is cleared only by rst_n, not by CTRL.RESET.  Not built for
	 * the K7 shape.
	 */

	/* {is_valid, ridx[9:0]} in parallel: factor addr[16:10]==0 && addr[1:0]==0 so case checks 8b only (<= 9 cmos3). */
	function [10:0] hcr_reg_rdec;
	input [16:0] addr;
	reg p0_ok;
		begin
			p0_ok = (addr[16:9] == 8'd0) && (addr[1:0] == 2'b00);
			if (!p0_ok) begin
				hcr_reg_rdec = {1'b0, HCR_IDX_INVALID};
			end else if (addr[8]) begin
				hcr_reg_rdec = {1'b1, addr[11:2]};
			end else begin
				case (addr[7:2])
				GHCI_REG_MAGIC[7:2]:          hcr_reg_rdec = {1'b1, HCR_IDX_MAGIC};
				GHCI_REG_VERSION[7:2]:        hcr_reg_rdec = {1'b1, HCR_IDX_VERSION};
				GHCI_REG_BOOT_CAPS[7:2]:      hcr_reg_rdec = {1'b1, HCR_IDX_BOOT_CAPS};
				GHCI_REG_STATUS[7:2]:         hcr_reg_rdec = {1'b1, HCR_IDX_STATUS};
				GHCI_REG_CTRL[7:2]:           hcr_reg_rdec = {1'b1, HCR_IDX_CTRL};
				GHCI_REG_FAULT_INFO[7:2]:     hcr_reg_rdec = {1'b1, HCR_IDX_FAULT_INFO};
				GHCI_REG_FAULT_ADDR_LO[7:2]:  hcr_reg_rdec = {1'b1, HCR_IDX_FAULT_ADDR_LO};
				GHCI_REG_FAULT_ADDR_HI[7:2]:  hcr_reg_rdec = {1'b1, HCR_IDX_FAULT_ADDR_HI};
				GHCI_REG_RING_BASE_LO[7:2]:   hcr_reg_rdec = {1'b1, HCR_IDX_RING_BASE_LO};
				GHCI_REG_RING_BASE_HI[7:2]:   hcr_reg_rdec = {1'b1, HCR_IDX_RING_BASE_HI};
				GHCI_REG_RING_SIZE[7:2]:      hcr_reg_rdec = {1'b1, HCR_IDX_RING_SIZE};
				GHCI_REG_RING_WPTR[7:2]:      hcr_reg_rdec = {1'b1, HCR_IDX_RING_WPTR};
				GHCI_REG_RING_RPTR[7:2]:      hcr_reg_rdec = {1'b1, HCR_IDX_RING_RPTR};
				GHCI_REG_IRQ_STATUS[7:2]:     hcr_reg_rdec = {1'b1, HCR_IDX_IRQ_STATUS};
				GHCI_REG_IRQ_ENABLE[7:2]:     hcr_reg_rdec = {1'b1, HCR_IDX_IRQ_ENABLE};
				GHCI_REG_WDT_CYCLES[7:2]:     hcr_reg_rdec = {1'b1, HCR_IDX_WDT_CYCLES};
				GHCI_REG_SESSION_ACTIVE[7:2]: hcr_reg_rdec = {1'b1, HCR_IDX_SESSION_ACTIVE};
				GHCI_REG_FAULT_SESSION[7:2]:  hcr_reg_rdec = {1'b1, HCR_IDX_FAULT_SESSION};
				default:                      hcr_reg_rdec = {1'b0, HCR_IDX_INVALID};
				endcase
			end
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
	reg [9:0] ridx_q;
	reg [9:0] ridx_q_ext;
	reg [9:0] ridx_q_ctl;
	reg [9:0] ridx_q_ring;
reg [16:0] raddr_q;
reg rd_hcr_q;
reg rd_hcr_lo_q, rd_hcr_hi_q;
reg rd_state_q;

wire [6:0] reg_rd_b;
	assign reg_rd_b[0] = reg_rd;
	assign reg_rd_b[1] = reg_rd;
	assign reg_rd_b[2] = reg_rd;
	assign reg_rd_b[3] = reg_rd;
	assign reg_rd_b[4] = reg_rd;
	assign reg_rd_b[5] = reg_rd;
	assign reg_rd_b[6] = reg_rd;

wire [16:0] raddr_b0, raddr_case;
wire [11:2] raddr_b1_lo, raddr_b1_hi;
	genvar g_ra;
	generate
		for (g_ra = 0; g_ra < 17; g_ra = g_ra + 1) begin : g_raddr_buf
			assign raddr_b0[g_ra] = reg_raddr[g_ra];
			assign raddr_case[g_ra] = reg_raddr[g_ra];
		end
		for (g_ra = 2; g_ra < 12; g_ra = g_ra + 1) begin : g_raddr_b1_buf
			assign raddr_b1_lo[g_ra] = reg_raddr[g_ra];
			assign raddr_b1_hi[g_ra] = reg_raddr[g_ra];
		end
	endgenerate

wire [9:0] ridx_next = hcr_reg_ridx(raddr_case);
wire rd_hcr_next = (ridx_next != HCR_IDX_INVALID);

	always @(posedge clk or posedge regs_rst_high) begin
		if (regs_rst_high) begin
			ridx_q <= 10'd0;
			ridx_q_ext <= 10'd0;
			ridx_q_ctl <= 10'd0;
			ridx_q_ring <= 10'd0;
			raddr_q <= 17'd0;
			rd_hcr_q <= 1'b0;
			rd_hcr_lo_q <= 1'b0;
			rd_hcr_hi_q <= 1'b0;
			rd_state_q <= 1'b0;
		end else begin
			if (reg_rd_b[0]) raddr_q <= raddr_b0;
			if (reg_rd_b[1]) ridx_q <= ridx_next;
			if (reg_rd_b[4]) ridx_q_ext <= ridx_next;
			if (reg_rd_b[5]) ridx_q_ctl <= ridx_next;
			if (reg_rd_b[6]) ridx_q_ring <= ridx_next;
			if (reg_rd_b[2]) begin
				rd_hcr_q <= rd_hcr_next;
				rd_hcr_lo_q <= rd_hcr_next && (ridx_next[9:6] == 4'd0);
				rd_hcr_hi_q <= rd_hcr_next && ((ridx_next[9:6] != 4'd0) || (ridx_next == HCR_IDX_SESSION_ACTIVE));
			end
			if (reg_rd_b[3]) rd_state_q <= 1'b0;
		end
	end

assign hcr_ridx = ridx_q_ext;
assign hcr_ridx_ctl = ridx_q_ctl;
assign hcr_ridx_ring = ridx_q_ring;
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

wire [11:0] roff_pre_lo = {raddr_b1_lo[11:2], 2'b00};
wire [11:0] roff_pre_hi = {raddr_b1_hi[11:2], 2'b00};
wire [11:0] roff_sel_in = {reg_raddr[11:2], 2'b00};
wire sel_scr_raw = (roff_sel_in == GHCI_REG_SCRATCH[11:0]);
wire sel_cnt_raw = 1'b0;
wire sel_prf_raw = 1'b0;
wire sel_pc_raw  = 1'b0;
wire sel_st_raw  = 1'b0;
wire sel_cnthi_raw = (roff_sel_in == GHCI_REG_TIMESTAMP_HI[11:0]);

wire [1:0] sel_scr_b, sel_cnt_b, sel_prf_b, sel_pc_b, sel_st_b, sel_cnthi_b;
	genvar g_os;
	generate
		for (g_os = 0; g_os < 2; g_os = g_os + 1) begin : g_own_sel_buf
			assign sel_scr_b[g_os] = sel_scr_raw;
			assign sel_cnt_b[g_os] = sel_cnt_raw;
			assign sel_prf_b[g_os] = sel_prf_raw;
			assign sel_pc_b[g_os] = sel_pc_raw;
			assign sel_st_b[g_os] = sel_st_raw;
			assign sel_cnthi_b[g_os] = sel_cnthi_raw;
		end
	endgenerate
wire [1:0] prf_idx_lo, prf_idx_hi;
	assign prf_idx_lo[0] = reg_raddr[2];
	assign prf_idx_lo[1] = reg_raddr[3];
	assign prf_idx_hi[0] = reg_raddr[2];
	assign prf_idx_hi[1] = reg_raddr[3];

	function [31:0] calc_own_const;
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
			calc_own_const = v;
		end
	endfunction

wire [31:0] own_const_lo_w = calc_own_const(roff_pre_lo, win_q, boot_disp_active_r);
wire [31:0] own_const_hi_w = calc_own_const(roff_pre_hi, win_q, boot_disp_active_r);

wire [31:0] prf_word_all = {
		perf[{prf_idx_hi, 5'd0} + 16 +: 16],
		perf[{prf_idx_lo, 5'd0} +: 16]
	};

wire [31:0] own_a_pre, own_b_pre, own_c_pre;
	genvar g_ob;
	generate
		for (g_ob = 0; g_ob < 32; g_ob = g_ob + 1) begin : g_own_ab_lut
			LUT6 #(.INIT(64'hFFFFF888F888F888)) u_oa (
				.I0(scratch[g_ob]),       .I1(sel_scr_b[g_ob >> 4]),
				.I2(counter[g_ob]),       .I3(sel_cnt_b[g_ob >> 4]),
				.I4(prf_word_all[g_ob]),  .I5(sel_prf_b[g_ob >> 4]),
				.O(own_a_pre[g_ob])
			);
			LUT6 #(.INIT(64'hFFFFF888F888F888)) u_ob (
				.I0(diag_cp_pc[g_ob]),     .I1(sel_pc_b[g_ob >> 4]),
				.I2(diag_cp_status[g_ob]), .I3(sel_st_b[g_ob >> 4]),
				.I4(counter_hi[g_ob]),     .I5(sel_cnthi_b[g_ob >> 4]),
				.O(own_b_pre[g_ob])
			);
		end
	endgenerate
assign own_c_pre = {own_const_hi_w[31:16], own_const_lo_w[15:0]};

	reg [31:0] own_abc_q;
	always @(posedge clk or posedge regs_rst_high) begin
		if (regs_rst_high) begin
			own_abc_q <= 32'd0;
		end else if (reg_rd_b[3]) begin
			own_abc_q <= own_a_pre | own_b_pre | own_c_pre;
		end
	end

wire [3:0] rd_st_b, rd_hcr_b, rd_hcr_lo_b, rd_hcr_hi_b;
	genvar g_rb;
	generate
		for (g_rb = 0; g_rb < 4; g_rb = g_rb + 1) begin : g_rd_sel_buf
			assign rd_st_b[g_rb] = rd_state_q;
			assign rd_hcr_b[g_rb] = rd_hcr_q;
			assign rd_hcr_lo_b[g_rb] = rd_hcr_lo_q;
			assign rd_hcr_hi_b[g_rb] = rd_hcr_hi_q;
		end
	endgenerate

wire [31:0] hcr_hi_x_own;
wire [31:0] lo_sub_rdata = 32'd0;
	genvar g_rd;
	generate
		for (g_rd = 0; g_rd < 32; g_rd = g_rd + 1) begin : g_rdata_mux
			LUT4 #(.INIT(16'hF888)) u_ox (
				.I0(rd_hcr_b[g_rd >> 3]),
				.I1(own_abc_q[g_rd]),
				.I2(rd_hcr_hi_b[g_rd >> 3]),
				.I3(x_rdata[g_rd]),
				.O(hcr_hi_x_own[g_rd])
			);
			LUT6 #(.INIT(64'hFFFFFFFFFFFFFFFE)) u_ohcr (
				.I0(fence_rdata[g_rd]),
				.I1(dbg_rdata[g_rd]),
				.I2(irq_rdata[g_rd]),
				.I3(ring_rdata[g_rd]),
				.I4(ctl_rdata[g_rd]),
				.I5(hcr_hi_x_own[g_rd]),
				.O(reg_rdata[g_rd])
			);
		end
	endgenerate
wire [31:0] unused_lo_sub = lo_sub_rdata;
wire [3:0] unused_rd_b = rd_st_b | rd_hcr_lo_b;

wire unused_ok = &{1'b0, reg_waddr[1:0], reg_raddr[1:0], inc_co, raddr_q[1:0],
		diag_pipe_fsm, diag_snap, counter, counter_hi_co, DEVICE_VERSION, ISA_ID, NATIVE_ISA_ID, VEND,
		HAS_WINDOW, I_WINDOW_CTRL};

endmodule

`default_nettype wire
