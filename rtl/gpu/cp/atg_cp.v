/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp: the command processor, wiring only: its children
 * hold the GHCI host control registers and the work (spec/gpu/cp/).
 *
 *   atg_cp_regs   the register bus: identification, CAPS, the extended
 *                 capability list, PERF; the HCR snoop bus and STATE alias
 *   atg_cp_state  STATE[0..511], the broadcast to the blocks, the replay
 *                 after RESET
 *   atg_cp_ctl    CTRL/STATUS, the CP states, KICK, quiesce, the RESET
 *                 order, the watchdog, the aperture, FAULT_ADDR/INFO
 *   atg_cp_ring   the command ring and the packet envelope (design §2.4.2)
 *   atg_cp_seq    the class N µop sequencer
 *   atg_cp_fence  FENCE/RESULT writes, WAIT_FENCE polls, FENCE_LAST
 *   atg_cp_irq    IRQ_STATUS/ENABLE/SET and the line
 *   atg_cp_dbg    the asynchronous debug port
 *   atg_cp_disp   (HAS_DISP) the DISP2 display controller's side: DISP_SET,
 *                 FLIP, the host's gate to the DC's registers (window at
 *                 0x200), the plane slots and the flip records
 *
 * The ring, the fence unit, the debug port and atg_cp_disp's record
 * writer share MC client 0 through am_amb_mux (priority ring, fence,
 * debug, records; the requester in tag bits [7:6]).  The MC's quiesce does not hold client 0 (atg_top sets the MC's
 * QUIESCE_EXEMPT), so the CP's own accesses (the debug port in HALTED and
 * FAULTED, a ring line or fence already requested) go on while the blocks
 * are held.
 * Session protection (atg_cp_prot, outside): the sequencer shows its µop
 * (u_*) and waits for u_ok before it starts a unit; the fence unit's
 * requests carry f_chk and f_slot (req_chk, req_slot when the mux picked
 * the fence unit; the ring's and the debug port's are not checked); an MC
 * refusal for protection is a device fault with mc_fault_tag.
 * rst_n is the board reset; core_rst_n (CTRL.RESET's pulse) resets the
 * ring's pointers, the sequencer, the fence unit, the debug port,
 * IRQ_STATUS and the blocks outside.  atg_cp_disp is on rst_n (its slots
 * and records survive CTRL.RESET).  The sequencer's kicks come as one
 * pulse with a code, split here.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp #(
	parameter [63:0] TIMESTAMP_INIT = 64'd0,
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter [31:0] GCLK_HZ = 32'd0,
	parameter [31:0] VENDOR_ID = 32'h414D4154,	/* "AMAT" */
	parameter [31:0] DEVICE_ID = 32'h41544731,	/* "ATG1" */
	parameter [31:0] DEVICE_VERSION = 32'h00000003,	/* 0.3: CP with the ring */
	parameter [7:0] UNITS = 8'h03,	/* present blocks, STATUS busy-bit order (CP, BLT) */
	parameter HAS_CPU = 0,	/* atg_cpu takes class V packets */
	parameter HAS_VSYNC = 0,	/* vsync is connected (CAPS[10], WAIT_VSYNC) */
	parameter HAS_DISP = 0,	/* a DISP2 display controller (atg_dc in atg_top): CAPS[3], the DISP2 capability, atg_cp_disp */
	parameter DISP_PLANES = 2,	/* its planes: 2 with the cursor plane */
	parameter DC_HAS_I2C = 0,	/* ADV7511 I2C master present (atg_dc) */
	parameter DC_TEST_MODE = 0,	/* 1: simulation test mode (1 fixed mode) */
	parameter [7:0] DC_CLIENT = 8'hFF,	/* its MC client (refusals are not device faults) */
	parameter HAS_DBG = 0,	/* a debug bridge outside the host bus (JTAG; the DBG capability) */
	parameter PACKED = 0,	/* the SU has the packed arithmetic (CAPS[28]) */
	parameter SUBGROUP = 0,	/* the SU has shfl/vote/ballot (CAPS[24]) */
	parameter MS4 = 0,	/* 4x multisampling in the RX, ROP, TU, SU and BLT (CAPS[29]) */
	parameter CORE1 = 0,	/* Vulkan 1.0 core rendering (CAPS[30], CAPS[9]) */
	parameter HAS_ETC = 0,	/* the TU's ETC2/EAC decoder (FMT reports those formats) */
	parameter HAS_BC = 0,	/* the TU's BC1..BC7 decoder (FMT reports those formats) */
	parameter [3:0] MRT_COUNT = 4'd1,	/* colour attachments */
	parameter [15:0] RESIDENT_WARPS = 16'd0,	/* RESIDENT_WARPS: NSU x NWARPS (0: no shader unit) */
	parameter [7:0] NREGS = 8'd0,	/* RESIDENT_WARPS[23:16]: general registers per lane (0: no SU) */
	parameter [31:0] LOCAL_BASE = 32'd0,	/* the MEM capability (listed when LOCAL_BYTES is not 0) */
	parameter [31:0] LOCAL_BYTES = 32'd0,
	parameter [31:0] WINDOW_BYTES = 32'd0,
	parameter [31:0] HOST_LIMIT = 32'd0,
	parameter [15:0] SUBSYSTEM_VENDOR = 16'h0000,
	parameter [15:0] SUBSYSTEM_DEVICE = 16'h0000,
	parameter [31:0] MEM_CACHE_CFG = 32'd0,
`ifdef CFG_TU_ENABLE_BILINEAR
	parameter TU_BILINEAR = `CFG_TU_ENABLE_BILINEAR,
`else
	parameter TU_BILINEAR = 0,
`endif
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
	parameter HAS_TU = 0,
	parameter HAS_FFILT = 0,
	parameter HAS_ROP = 0,
	parameter HAS_ROP_PACK = 0,
	parameter HAS_D16 = 0,
	parameter HAS_D24S8 = 0,
	parameter HAS_D32F = 0,
	parameter HAS_STENCIL = 0,
	parameter HAS_FBLEND = 0,
	parameter HAS_MESH = 0,
	parameter HAS_INDIRECT_DRAW = 0,
	parameter HAS_SECONDARY_RING = 0,
	parameter HAS_HW_WALKER = 0,
	parameter HAS_VF = 0,
	parameter HAS_TEX_ARRAY = 1,
	parameter HAS_TEX_3D_CUBE = 1,
	parameter HAS_SEAMLESS_CUBE = 1,
	parameter HAS_TEX_TRILINEAR = 1,
	parameter HAS_FMT_SRGB = 1,
	parameter HAS_FMT_RGB565 = 1,
	parameter HAS_PROT = 0,	/* session protection: the PROT capability is listed (atg_cp_prot) */
	parameter [7:0] PROT_SLOTS = 8'd31,
	parameter [15:0] PROT_GRANTS = 16'd8,
	parameter [31:0] APERTURE_BASE_INIT = 32'd0,
	parameter [31:0] APERTURE_LIMIT_INIT = 32'hFFFFFFFF,
	parameter C_CPU = 2,
	parameter C_VF = 3,
	parameter C_TU = 4,
	parameter C_ROP = 5,
	parameter C_ATOM = 6,
	parameter C_SA = 7,
	parameter C_DC = 8'hFF,
	parameter C_SU = 8,
	parameter BLT_SCALE = 0,
	parameter BLT_BLEND = 0,
	parameter BLT_TILE = 0,
	parameter RX_ENABLE_CPOLY = 0,
	parameter RX_ENABLE_EARLY_Z = 0,
	parameter RX_COARSE_SCAN = 0,
	parameter ROP_FAST_CLEAR = 0,
	parameter ROP_ENABLE_LOGICOP = 0,
	parameter ROP_DUAL_SOURCE = 0,
	parameter HAS_BOOT_DISP = 0,
	parameter [31:0] BOOT_DISP_FORMAT = 32'd0,
	parameter [31:0] BOOT_DISP_WIDTH = 32'd0,
	parameter [31:0] BOOT_DISP_HEIGHT = 32'd0,
	parameter [31:0] BOOT_DISP_STRIDE = 32'd0,
	parameter [31:0] BOOT_DISP_FB_OFFSET_LO = 32'd0,
	parameter [31:0] BOOT_DISP_FB_OFFSET_HI = 32'd0
) (
	input wire clk,
	input wire rst_n,

	input wire reg_wr,
	input wire [16:0] reg_waddr,
	input wire [31:0] reg_wdata,
	input wire [3:0] reg_wstrb,
	input wire reg_rd,
	input wire [16:0] reg_raddr,
	output wire [31:0] reg_rdata,

	/* Diagnostics (0x074, 0x078, 0x07C) */
	input wire [31:0] diag_cp_pc,
	input wire [31:0] diag_cp_status,
	input wire [31:0] diag_pipe_fsm,

	output wire irq,
	input wire mem_ready,

	output wire core_rst_n,
	output wire win_en,	/* MEM WINDOW_CTRL.ENABLE: the local window is open (rst_n only) */

	output wire mc_quiesce,
	output wire mc_flush,
	output wire [3:0] mc_flush_rep,
	output wire l2_flush,
	input wire l2_flush_done,
	input wire l2_idle,
	output wire [ADDR_W-1:0] aperture_base,
	output wire [ADDR_W-1:0] aperture_limit,
	input wire mc_idle,
	input wire mc_fault,
	input wire [7:0] mc_fault_client,
	input wire [ADDR_W-1:0] mc_fault_addr,
	input wire mc_fault_write,
	input wire mc_fault_prot,	/* the refusal was for session protection (FAULT_INFO[9]) */
	input wire mc_fault_mem,	/* a protection table read failed (kind 5) */
	input wire [7:0] mc_fault_tag,	/* the job tag of the refused request's slot */
	input wire [7:0] mc_fault_req_tag,
	input wire mmu_fault,
	input wire mmu_fault_write,
	input wire [3:0] mmu_fault_kind,
	input wire [7:0] mmu_fault_client,
	input wire [3:0] mmu_fault_session,
	input wire [VA_BITS-1:0] mmu_fault_addr,

	output reg st_we,
	output reg [9:0] st_idx,
	output reg [31:0] st_wdata,

	output wire blt_kick,
	input wire blt_busy,
	input wire blt_error,
	input wire [3:0] blt_error_kind,

	output wire req_valid,
	input wire req_ready,
	output wire req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	output wire req_chk,
	output wire [5:0] req_slot,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error,

	/* The other blocks of design §7.6 and the CPU (atg_cpu). */
	output wire draw_kick,
	output wire cs_kick,
	output wire cs_mesh,
	output wire lc_kick,
	output wire raw_kick,
	output wire [3:0] inv,
	input wire [7:0] busy_ext,	/* STATUS[7:2] bits of VF, RX, ROP, TU, SU, SA; [0] the units'
					 * memory requests not yet answered (atg_mc's !unit_idle) */
	input wire vsync,
	input wire [1:0] x_fault,	/* fault sources: 0 the SUs (ISA), 1 the other blocks */
	input wire [7:0] x_fault_kind,
	input wire [63:0] x_fault_addr,
	input wire [63:0] x_fault_addr1,
	input wire [15:0] x_fault_tag,
	input wire [3:0] su_fault_stage,
	input wire [1:0] x_fault_wr,

	output wire hcr_we,	/* the HCR snoop bus for atg_cpu */
	output wire [9:0] hcr_widx,
	output wire [31:0] hcr_wdata,
	output wire [31:0] hcr_wmask,
	output wire [9:0] hcr_ridx,
	input wire [31:0] x_rdata,
	output wire v_valid,	/* class V packets to atg_cpu */
	output wire [31:0] v_addr,
	output wire [31:0] v_addr_hi,
	output wire [15:0] v_dwords,
	output wire [7:0] v_tag,
	output wire [31:0] v_hdr,
	output wire [31:0] bind_epoch,
	input wire v_done,
	input wire fw_valid,	/* µops from atg_cpu */
	output wire fw_ready,
	input wire [31:0] fw_data,
	input wire fw_last,
	input wire fw_active,
	input wire [6:0] fw_side,
	output wire u_fw,	/* the sequencer's µop (session protection) */
	output wire [6:0] u_side,
	output wire [1:0] u_req,
	output wire [7:0] u_tag,
	input wire u_ok,
	input wire u_active,
	output wire fault_session_clear,
	output wire [7:0] fault_session_tag,
	input wire [7:0] wdt_tag,	/* the job tag of a watchdog fault (the drained session's) */
	input wire f_chk,
	input wire [5:0] f_slot,
	input wire [9:0] cpu_st_ridx,
	output wire [31:0] cpu_st_rdata,
	output wire [31:0] cp_fence_last,
	output wire cp_fence_ev,
	output wire cp_halt,
	output wire cp_open,
	output wire cp_idle,
	input wire prot_sess_open,
	input wire cpu_fault,
	input wire [31:0] cpu_fault_addr,
	input wire cpu_stall,
	input wire cpu_result,
	input wire [39:0] occ_count,	/* the occlusion counter (atg_rop, QUERY) */
	output wire occ_clear,
	output wire desc_bind_valid,
	output wire desc_bind_cs,
	output wire desc_bind_kind,
	output wire [2:0] desc_bind_set,
	output wire [63:0] desc_bind_va,
	output wire [15:0] desc_bind_size,
	output wire desc_inval,

	/* The DISP2 display controller (atg_dc; HAS_DISP), through atg_cp_disp. */
	output wire d_we,
	output wire [5:0] d_idx,
	output wire [31:0] d_wdata,
	output wire [31:0] d_wmask,
	output wire [5:0] d_ridx,
	input wire [31:0] d_rdata,
	output wire flip_valid,
	output wire flip_plane,
	output wire [31:0] flip_base,
	input wire [1:0] taken,
	input wire [1:0] taken_cancel,
	input wire [1:0] dc_pending,
	input wire dc_idle,
	input wire [31:0] frame_count,
	output wire [1:0] dc_err,
	input wire [2:0] dc_ev,	/* one-cycle pulses: [0] VBLANK, [1] DISP_ERROR, [2] HOTPLUG */
	input wire dc_irq_display,
	/* Firmware sub-bus (for CAPS read interface) */
	input wire sb_we,
	input wire sb_re,
	input wire [5:0] sb_idx,
	input wire [31:0] sb_wdata,
	output reg [31:0] sb_rdata,
	output wire [3:0] active_session,
	output wire [15:0] active_sess_id,
	input wire [15:0] mc_fault_sess_id,
	input wire [15:0] mmu_fault_sess_id,
	input wire [15:0] active_sess_id_ext,
	output wire [31:0] submit_epoch,
	output wire [31:0] done_epoch,
	output wire [31:0] boot_caps
);
	`include "ghci_regs.vh"
	localparam SLA_W = ADDR_W - LINE_SHIFT;
	localparam SLB = LINE_BYTES * 8;
	/* verilator lint_off WIDTHTRUNC */
	localparam [3:0] LS4 = LINE_SHIFT;
	/* verilator lint_on WIDTHTRUNC */
	localparam [31:0] ISA = UNITS[6] ? 32'h47534931 : 32'd0;	/* "GSI1" */
	/* Host extended capability list (MEM 0x080, PROT 0x100, CPFW 0x020; legacy DISP2 0x400 removed in GHCI 1.0) */
	localparam [10:0] XCAP_HOST = (HAS_CPU != 0 ? 11'h020 : 11'h000) |
		(LOCAL_BYTES != 32'd0 ? 11'h080 : 11'h000) |
		(HAS_PROT != 0 ? 11'h100 : 11'h000);

	/* Capability block dw18 EXTCAP_PRESENT (DBG, PERF, VEND, CPFW, MEM, PROT, FMT) */
	localparam [10:0] XCAP_BLOCK = 11'h004 | 11'h008 | (HAS_CPU != 0 ? 11'h020 : 11'h000) |
		(HAS_DBG != 0 ? 11'h002 : 11'h000) |
		(LOCAL_BYTES != 32'd0 ? 11'h080 : 11'h000) | 11'h200 |
		(HAS_PROT != 0 ? 11'h100 : 11'h000);

	/*
	 * The STATE broadcast to the blocks, one register stage after
	 * atg_cp_state (the path ring → sequencer → index decode → the
	 * blocks' shadow enables did not meet 100 MHz with the CPU in a
	 * Zynq-7010).  A kick comes at least two cycles after the last STATE write
	 * of its µops (the header after the payload, the kick a cycle after
	 * the header), so the blocks still see their state before the kick.
	 */
	wire s_st_we;
	wire [9:0] s_st_idx;
	wire [31:0] s_st_wdata;

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire cp_rst_high;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h1)) u_cp_rst (.I0(rst_n), .O(cp_rst_high));
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) wire cp_rst_high;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h1)) u_cp_rst (.I0(rst_n), .O(cp_rst_high));
`else
	wire cp_rst_high = ~rst_n;
`endif

`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			st_we <= 1'b0;
			st_idx <= 10'd0;
			st_wdata <= 32'd0;
		end else begin
			st_we <= s_st_we;
			st_idx <= s_st_idx;
			st_wdata <= s_st_wdata;
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			st_we <= 1'b0;
			st_idx <= 10'd0;
			st_wdata <= 32'd0;
		end else begin
			st_we <= s_st_we;
			st_idx <= s_st_idx;
			st_wdata <= s_st_wdata;
		end
	end
`else
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			st_we <= 1'b0;
			st_idx <= 10'd0;
			st_wdata <= 32'd0;
		end else begin
			st_we <= s_st_we;
			st_idx <= s_st_idx;
			st_wdata <= s_st_wdata;
		end
	end
`endif

	/* The HCR snoop bus. */
	wire s_hcr_we;
	wire [9:0] s_hcr_widx, s_hcr_ridx;
	wire [31:0] s_hcr_wdata, s_hcr_wmask;
	wire s_alias_we;
	wire [9:0] s_alias_idx, s_alias_ridx;
	wire [31:0] s_ctl_rdata, s_irq_rdata, s_ring_rdata, s_fence_rdata, s_dbg_rdata;
	wire [31:0] s_state_rdata;
	wire s_perf_reset;

`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) reg hcr_we_ctl, hcr_we_fence, hcr_we_dbg, hcr_we_disp, hcr_we_irq;
	wire hcr_we_ring = s_hcr_we;

	wire [9:0] s_hcr_ridx_ctl, s_hcr_ridx_ring;
	wire [9:0] hcr_ridx_ctl   = s_hcr_ridx_ctl;
	wire [9:0] hcr_ridx_ring  = s_hcr_ridx_ring;
	wire [9:0] hcr_ridx_fence = s_hcr_ridx;
	wire [9:0] hcr_ridx_dbg   = s_hcr_ridx;
	wire [9:0] hcr_ridx_disp  = s_hcr_ridx;
	wire [9:0] hcr_ridx_irq   = s_hcr_ridx;
	(* dont_touch = "true" *) reg [9:0] hcr_widx_ctl, hcr_widx_fence, hcr_widx_dbg, hcr_widx_disp, hcr_widx_irq;
	wire [9:0] hcr_widx_ring = s_hcr_widx;

	(* dont_touch = "true" *) reg [31:0] hcr_wmask_ctl, hcr_wmask_fence, hcr_wmask_dbg, hcr_wmask_irq, hcr_wmask_disp;
	wire [31:0] hcr_wmask_ring = s_hcr_wmask;

	wire [31:0] reg_wdata_regs = reg_wdata;
	wire [31:0] reg_wdata_ring = s_hcr_wdata;
`ifdef SYNTH_KINTEX7
	wire [31:0] s_hcr_wdata_b;
	genvar g_hwdb;
	generate
		for (g_hwdb = 0; g_hwdb < 32; g_hwdb = g_hwdb + 1) begin : gen_hwdb
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_hwdb (.I0(s_hcr_wdata[g_hwdb]), .O(s_hcr_wdata_b[g_hwdb]));
		end
	endgenerate
`else
	wire [31:0] s_hcr_wdata_b = s_hcr_wdata;
`endif
	(* dont_touch = "true" *) reg [31:0] reg_wdata_ctl, reg_wdata_fence, reg_wdata_dbg, reg_wdata_irq, reg_wdata_state, reg_wdata_disp;

	wire [3:0] reg_wstrb_regs = reg_wstrb;
	wire [16:0] reg_waddr_regs = reg_waddr;

	(* dont_touch = "true" *) reg alias_we_state;
	(* dont_touch = "true" *) reg [9:0] alias_idx_state;

	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			hcr_we_ctl      <= 1'b0;
			hcr_we_fence    <= 1'b0;
			hcr_we_dbg      <= 1'b0;
			hcr_we_disp     <= 1'b0;
			hcr_we_irq      <= 1'b0;
			hcr_widx_ctl    <= 10'd0;
			hcr_widx_fence  <= 10'd0;
			hcr_widx_dbg    <= 10'd0;
			hcr_widx_disp   <= 10'd0;
			hcr_widx_irq    <= 10'd0;
			hcr_wmask_ctl   <= 32'd0;
			hcr_wmask_fence <= 32'd0;
			hcr_wmask_dbg   <= 32'd0;
			hcr_wmask_irq   <= 32'd0;
			hcr_wmask_disp  <= 32'd0;
			reg_wdata_ctl   <= 32'd0;
			reg_wdata_fence <= 32'd0;
			reg_wdata_dbg   <= 32'd0;
			reg_wdata_irq   <= 32'd0;
			reg_wdata_state <= 32'd0;
			reg_wdata_disp  <= 32'd0;
			alias_we_state  <= 1'b0;
			alias_idx_state <= 10'd0;
		end else begin
			hcr_we_ctl      <= s_hcr_we && ((s_hcr_widx[9:6] == 4'd0) || (s_hcr_widx == 10'd118) || (s_hcr_widx == 10'd119));
			hcr_we_fence    <= s_hcr_we && (s_hcr_widx == 10'd28);
			hcr_we_dbg      <= s_hcr_we;
			hcr_we_disp     <= s_hcr_we;
			hcr_we_irq      <= s_hcr_we;
			hcr_widx_ctl    <= s_hcr_widx;
			hcr_widx_fence  <= (s_hcr_widx == 10'd28) ? 10'd28 : 10'd0;
			hcr_widx_dbg    <= s_hcr_widx;
			hcr_widx_disp   <= s_hcr_widx;
			hcr_widx_irq    <= s_hcr_widx;
			hcr_wmask_ctl   <= s_hcr_wmask;
			hcr_wmask_fence <= s_hcr_wmask;
			hcr_wmask_dbg   <= s_hcr_wmask;
			hcr_wmask_irq   <= s_hcr_wmask;
			hcr_wmask_disp  <= s_hcr_wmask;
			reg_wdata_ctl   <= s_hcr_wdata;
			reg_wdata_fence <= s_hcr_wdata;
			reg_wdata_dbg   <= s_hcr_wdata;
			reg_wdata_irq   <= s_hcr_wdata_b;
			reg_wdata_state <= s_hcr_wdata_b;
			reg_wdata_disp  <= s_hcr_wdata_b;
			alias_we_state  <= s_alias_we;
			alias_idx_state <= s_alias_idx;
		end
	end

	wire [1:0] blt_err_b, cpu_fault_b;
	wire [2:0] rsp_err_b;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_be0 (.I0(blt_error), .O(blt_err_b[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_be1 (.I0(blt_error), .O(blt_err_b[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_cf0 (.I0(cpu_fault), .O(cpu_fault_b[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_cf1 (.I0(cpu_fault), .O(cpu_fault_b[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_re0 (.I0(s_i_rsp_error), .O(rsp_err_b[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_re1 (.I0(s_i_rsp_error), .O(rsp_err_b[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_re2 (.I0(s_i_rsp_error), .O(rsp_err_b[2]));

	wire [1:0] x_fault_b0, x_fault_b1;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_xf0_0 (.I0(x_fault[0]), .O(x_fault_b0[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_xf0_1 (.I0(x_fault[0]), .O(x_fault_b0[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_xf1_0 (.I0(x_fault[1]), .O(x_fault_b1[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_xf1_1 (.I0(x_fault[1]), .O(x_fault_b1[1]));

	wire [1:0] fw_act_b;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fa0 (.I0(fw_active), .O(fw_act_b[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fa1 (.I0(fw_active), .O(fw_act_b[1]));

	wire [1:0] ring_fault_b, seq_fault_b;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_rf0 (.I0(s_ring_fault), .O(ring_fault_b[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_rf1 (.I0(s_ring_fault), .O(ring_fault_b[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_sf0 (.I0(s_seq_fault), .O(seq_fault_b[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_sf1 (.I0(s_seq_fault), .O(seq_fault_b[1]));
	wire [1:0] fence_fault_b;

	wire mc_flush_state;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_mcf (.I0(s_mc_flush), .O(mc_flush_state));

	wire open_ring, open_state, open_out;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_op_r (.I0(s_open), .O(open_ring));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_op_s (.I0(s_open), .O(open_state));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_op_o (.I0(s_open), .O(open_out));
`elsif SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true" *) reg hcr_we_ctl, hcr_we_fence, hcr_we_dbg, hcr_we_disp, hcr_we_irq;
	wire hcr_we_ring = s_hcr_we;

	wire [9:0] s_hcr_ridx_ctl, s_hcr_ridx_ring;
	wire [9:0] hcr_ridx_ctl   = s_hcr_ridx_ctl;
	wire [9:0] hcr_ridx_ring  = s_hcr_ridx_ring;
	wire [9:0] hcr_ridx_fence = s_hcr_ridx;
	wire [9:0] hcr_ridx_dbg   = s_hcr_ridx;
	wire [9:0] hcr_ridx_disp  = s_hcr_ridx;
	wire [9:0] hcr_ridx_irq   = s_hcr_ridx;
	(* dont_touch = "true" *) reg [9:0] hcr_widx_ctl, hcr_widx_fence, hcr_widx_dbg, hcr_widx_disp, hcr_widx_irq;
	wire [9:0] hcr_widx_ring = s_hcr_widx;

	(* dont_touch = "true" *) reg [31:0] hcr_wmask_ctl, hcr_wmask_fence, hcr_wmask_dbg, hcr_wmask_irq, hcr_wmask_disp;
	wire [31:0] hcr_wmask_ring = s_hcr_wmask;

	wire [31:0] reg_wdata_regs = reg_wdata;
	wire [31:0] reg_wdata_ring = s_hcr_wdata;
`ifdef SYNTH_KINTEX7
	wire [31:0] s_hcr_wdata_b;
	genvar g_hwdb;
	generate
		for (g_hwdb = 0; g_hwdb < 32; g_hwdb = g_hwdb + 1) begin : gen_hwdb
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_hwdb (.I0(s_hcr_wdata[g_hwdb]), .O(s_hcr_wdata_b[g_hwdb]));
		end
	endgenerate
`else
	wire [31:0] s_hcr_wdata_b = s_hcr_wdata;
`endif
	(* dont_touch = "true" *) reg [31:0] reg_wdata_ctl, reg_wdata_fence, reg_wdata_dbg, reg_wdata_irq, reg_wdata_state, reg_wdata_disp;

	wire [3:0] reg_wstrb_regs = reg_wstrb;
	wire [16:0] reg_waddr_regs = reg_waddr;

	(* dont_touch = "true" *) reg alias_we_state;
	(* dont_touch = "true" *) reg [9:0] alias_idx_state;

	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			hcr_we_ctl      <= 1'b0;
			hcr_we_fence    <= 1'b0;
			hcr_we_dbg      <= 1'b0;
			hcr_we_disp     <= 1'b0;
			hcr_we_irq      <= 1'b0;
			hcr_widx_ctl    <= 10'd0;
			hcr_widx_fence  <= 10'd0;
			hcr_widx_dbg    <= 10'd0;
			hcr_widx_disp   <= 10'd0;
			hcr_widx_irq    <= 10'd0;
			hcr_wmask_ctl   <= 32'd0;
			hcr_wmask_fence <= 32'd0;
			hcr_wmask_dbg   <= 32'd0;
			hcr_wmask_irq   <= 32'd0;
			hcr_wmask_disp  <= 32'd0;
			reg_wdata_ctl   <= 32'd0;
			reg_wdata_fence <= 32'd0;
			reg_wdata_dbg   <= 32'd0;
			reg_wdata_irq   <= 32'd0;
			reg_wdata_state <= 32'd0;
			reg_wdata_disp  <= 32'd0;
			alias_we_state  <= 1'b0;
			alias_idx_state <= 10'd0;
		end else begin
			hcr_we_ctl      <= s_hcr_we && ((s_hcr_widx[9:6] == 4'd0) || (s_hcr_widx == 10'd118) || (s_hcr_widx == 10'd119));
			hcr_we_fence    <= s_hcr_we && (s_hcr_widx == 10'd28);
			hcr_we_dbg      <= s_hcr_we;
			hcr_we_disp     <= s_hcr_we;
			hcr_we_irq      <= s_hcr_we;
			hcr_widx_ctl    <= s_hcr_widx;
			hcr_widx_fence  <= (s_hcr_widx == 10'd28) ? 10'd28 : 10'd0;
			hcr_widx_dbg    <= s_hcr_widx;
			hcr_widx_disp   <= s_hcr_widx;
			hcr_widx_irq    <= s_hcr_widx;
			hcr_wmask_ctl   <= s_hcr_wmask;
			hcr_wmask_fence <= s_hcr_wmask;
			hcr_wmask_dbg   <= s_hcr_wmask;
			hcr_wmask_irq   <= s_hcr_wmask;
			hcr_wmask_disp  <= s_hcr_wmask;
			reg_wdata_ctl   <= s_hcr_wdata;
			reg_wdata_fence <= s_hcr_wdata;
			reg_wdata_dbg   <= s_hcr_wdata;
			reg_wdata_irq   <= s_hcr_wdata_b;
			reg_wdata_state <= s_hcr_wdata_b;
			reg_wdata_disp  <= s_hcr_wdata_b;
			alias_we_state  <= s_alias_we;
			alias_idx_state <= s_alias_idx;
		end
	end

	wire [1:0] blt_err_b, cpu_fault_b;
	wire [2:0] rsp_err_b;
	assign blt_err_b[0] = blt_error;
	assign blt_err_b[1] = blt_error;
	assign cpu_fault_b[0] = cpu_fault;
	assign cpu_fault_b[1] = cpu_fault;
	assign rsp_err_b[0] = s_i_rsp_error;
	assign rsp_err_b[1] = s_i_rsp_error;
	assign rsp_err_b[2] = s_i_rsp_error;

	wire [1:0] x_fault_b0, x_fault_b1;
	assign x_fault_b0[0] = x_fault[0];
	assign x_fault_b0[1] = x_fault[0];
	assign x_fault_b1[0] = x_fault[1];
	assign x_fault_b1[1] = x_fault[1];

	wire [1:0] fw_act_b;
	assign fw_act_b[0] = fw_active;
	assign fw_act_b[1] = fw_active;

	wire [1:0] ring_fault_b, seq_fault_b;
	assign ring_fault_b[0] = s_ring_fault;
	assign ring_fault_b[1] = s_ring_fault;
	assign seq_fault_b[0] = s_seq_fault;
	assign seq_fault_b[1] = s_seq_fault;
	wire [1:0] fence_fault_b;

	wire mc_flush_state;
	assign mc_flush_state = s_mc_flush;

	wire open_ring, open_state, open_out;
	assign open_ring = s_open;
	assign open_state = s_open;
	assign open_out = s_open;
`elsif SYNTH_ASIC
	wire [1:0] blt_err_b = {2{blt_error}};
	wire [1:0] cpu_fault_b = {2{cpu_fault}};
	wire [2:0] rsp_err_b = {3{s_i_rsp_error}};
	wire [1:0] x_fault_b0 = {2{x_fault[0]}};
	wire [1:0] x_fault_b1 = {2{x_fault[1]}};
	wire [1:0] fw_act_b = {2{fw_active}};
	wire [1:0] ring_fault_b = {2{s_ring_fault}};
	wire [1:0] seq_fault_b = {2{s_seq_fault}};
	wire [1:0] fence_fault_b;
	wire mc_flush_state = s_mc_flush_rep[0];
	wire open_ring = s_open;
	wire open_state = s_open;
	wire open_out = s_open;
	(* keep = "true" *) reg hcr_we_ctl, hcr_we_fence, hcr_we_dbg, hcr_we_disp, hcr_we_irq;
	wire hcr_we_ring = s_hcr_we;
	wire [9:0] s_hcr_ridx_ctl, s_hcr_ridx_ring, s_hcr_ridx_fence, s_hcr_ridx_irq, s_hcr_ridx_dbg, s_hcr_ridx_disp;
	wire [29:0] s_hcr_ridx_ctl_rep, s_hcr_ridx_fence_rep;
	wire [59:0] s_hcr_ridx_ring_rep;
	wire [9:0] hcr_ridx_ctl = s_hcr_ridx_ctl;
	wire [9:0] hcr_ridx_ring = s_hcr_ridx_ring;
	wire [9:0] hcr_ridx_fence = s_hcr_ridx_fence;
	wire [9:0] hcr_ridx_dbg = s_hcr_ridx_dbg;
	wire [9:0] hcr_ridx_disp = s_hcr_ridx_disp;
	wire [9:0] hcr_ridx_irq = s_hcr_ridx_irq;
	(* keep = "true" *) reg [9:0] hcr_widx_ctl, hcr_widx_fence, hcr_widx_dbg, hcr_widx_disp, hcr_widx_irq;
	wire [9:0] hcr_widx_ring = s_hcr_widx;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] hcr_wstrb_ctl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] hcr_wstrb_fence, hcr_wstrb_dbg, hcr_wstrb_irq, hcr_wstrb_disp;
	wire [31:0] hcr_wmask_ctl   = {
		{2{hcr_wstrb_ctl[15]}}, {2{hcr_wstrb_ctl[14]}}, {2{hcr_wstrb_ctl[13]}}, {2{hcr_wstrb_ctl[12]}},
		{2{hcr_wstrb_ctl[11]}}, {2{hcr_wstrb_ctl[10]}}, {2{hcr_wstrb_ctl[9]}},  {2{hcr_wstrb_ctl[8]}},
		{2{hcr_wstrb_ctl[7]}},  {2{hcr_wstrb_ctl[6]}},  {2{hcr_wstrb_ctl[5]}},  {2{hcr_wstrb_ctl[4]}},
		{2{hcr_wstrb_ctl[3]}},  {2{hcr_wstrb_ctl[2]}},  {2{hcr_wstrb_ctl[1]}},  {2{hcr_wstrb_ctl[0]}}
	};
	wire [31:0] hcr_wmask_fence = {{4{hcr_wstrb_fence[7]}}, {4{hcr_wstrb_fence[6]}}, {4{hcr_wstrb_fence[5]}}, {4{hcr_wstrb_fence[4]}}, {4{hcr_wstrb_fence[3]}}, {4{hcr_wstrb_fence[2]}}, {4{hcr_wstrb_fence[1]}}, {4{hcr_wstrb_fence[0]}}};
	wire [31:0] hcr_wmask_dbg   = {{4{hcr_wstrb_dbg[7]}},   {4{hcr_wstrb_dbg[6]}},   {4{hcr_wstrb_dbg[5]}},   {4{hcr_wstrb_dbg[4]}},   {4{hcr_wstrb_dbg[3]}},   {4{hcr_wstrb_dbg[2]}},   {4{hcr_wstrb_dbg[1]}},   {4{hcr_wstrb_dbg[0]}}};
	wire [31:0] hcr_wmask_irq   = {{4{hcr_wstrb_irq[7]}},   {4{hcr_wstrb_irq[6]}},   {4{hcr_wstrb_irq[5]}},   {4{hcr_wstrb_irq[4]}},   {4{hcr_wstrb_irq[3]}},   {4{hcr_wstrb_irq[2]}},   {4{hcr_wstrb_irq[1]}},   {4{hcr_wstrb_irq[0]}}};
	wire [31:0] hcr_wmask_disp  = {{4{hcr_wstrb_disp[7]}},  {4{hcr_wstrb_disp[6]}},  {4{hcr_wstrb_disp[5]}},  {4{hcr_wstrb_disp[4]}},  {4{hcr_wstrb_disp[3]}},  {4{hcr_wstrb_disp[2]}},  {4{hcr_wstrb_disp[1]}},  {4{hcr_wstrb_disp[0]}}};
	wire [31:0] hcr_wmask_ring  = s_hcr_wmask;
	wire [31:0] reg_wdata_regs  = reg_wdata;
	wire [31:0] reg_wdata_ring  = s_hcr_wdata;
	(* keep = "true" *) reg [31:0] reg_wdata_ctl, reg_wdata_fence, reg_wdata_dbg, reg_wdata_irq, reg_wdata_state, reg_wdata_disp;
	wire [3:0] reg_wstrb_regs   = reg_wstrb;
	wire [16:0] reg_waddr_regs  = reg_waddr;
	(* keep = "true" *) reg alias_we_state;
	(* keep = "true" *) reg [9:0] alias_idx_state;
	wire [7:0] reg_wstrb_rep2 = {
		reg_wstrb[3], reg_wstrb[3],
		reg_wstrb[2], reg_wstrb[2],
		reg_wstrb[1], reg_wstrb[1],
		reg_wstrb[0], reg_wstrb[0]
	};
	wire [15:0] reg_wstrb_rep4 = {
		{4{reg_wstrb[3]}},
		{4{reg_wstrb[2]}},
		{4{reg_wstrb[1]}},
		{4{reg_wstrb[0]}}
	};
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			hcr_we_ctl      <= 1'b0;
			hcr_we_fence    <= 1'b0;
			hcr_we_dbg      <= 1'b0;
			hcr_we_disp     <= 1'b0;
			hcr_we_irq      <= 1'b0;
			hcr_widx_ctl    <= 10'd0;
			hcr_widx_fence  <= 10'd0;
			hcr_widx_dbg    <= 10'd0;
			hcr_widx_disp   <= 10'd0;
			hcr_widx_irq    <= 10'd0;
			hcr_wstrb_ctl   <= 16'd0;
			hcr_wstrb_fence <= 8'd0;
			hcr_wstrb_dbg   <= 8'd0;
			hcr_wstrb_irq   <= 8'd0;
			hcr_wstrb_disp  <= 8'd0;
			reg_wdata_ctl   <= 32'd0;
			reg_wdata_fence <= 32'd0;
			reg_wdata_dbg   <= 32'd0;
			reg_wdata_irq   <= 32'd0;
			reg_wdata_state <= 32'd0;
			reg_wdata_disp  <= 32'd0;
			alias_we_state  <= 1'b0;
			alias_idx_state <= 10'd0;
		end else begin
			hcr_we_ctl      <= s_hcr_we && ((s_hcr_widx[9:6] == 4'd0) || (s_hcr_widx == 10'd118) || (s_hcr_widx == 10'd119));
			hcr_we_fence    <= s_hcr_we && (s_hcr_widx == 10'd28);
			hcr_we_dbg      <= s_hcr_we;
			hcr_we_disp     <= s_hcr_we;
			hcr_we_irq      <= s_hcr_we;
			hcr_widx_ctl    <= s_hcr_widx;
			hcr_widx_fence  <= (s_hcr_widx == 10'd28) ? 10'd28 : 10'd0;
			hcr_widx_dbg    <= s_hcr_widx;
			hcr_widx_disp   <= s_hcr_widx;
			hcr_widx_irq    <= s_hcr_widx;
			hcr_wstrb_ctl   <= reg_wstrb_rep4;
			hcr_wstrb_fence <= reg_wstrb_rep2;
			hcr_wstrb_dbg   <= reg_wstrb_rep2;
			hcr_wstrb_irq   <= reg_wstrb_rep2;
			hcr_wstrb_disp  <= reg_wstrb_rep2;
			reg_wdata_ctl   <= s_hcr_wdata;
			reg_wdata_fence <= s_hcr_wdata;
			reg_wdata_dbg   <= s_hcr_wdata;
			reg_wdata_irq   <= s_hcr_wdata_b;
			reg_wdata_state <= s_hcr_wdata_b;
			reg_wdata_disp  <= s_hcr_wdata_b;
			alias_we_state  <= s_alias_we;
			alias_idx_state <= s_alias_idx;
		end
	end
`else
	wire [1:0] blt_err_b = {2{blt_error}};
	wire [1:0] cpu_fault_b = {2{cpu_fault}};
	wire [2:0] rsp_err_b = {3{s_i_rsp_error}};
	wire [1:0] x_fault_b0 = {2{x_fault[0]}};
	wire [1:0] x_fault_b1 = {2{x_fault[1]}};
	wire [1:0] fw_act_b = {2{fw_active}};
	wire [1:0] ring_fault_b = {2{s_ring_fault}};
	wire [1:0] seq_fault_b = {2{s_seq_fault}};
	wire [1:0] fence_fault_b;
	wire mc_flush_state = s_mc_flush;
	wire open_ring = s_open;
	wire open_state = s_open;
	wire open_out = s_open;
	(* keep = "true" *) reg hcr_we_ctl, hcr_we_fence, hcr_we_dbg, hcr_we_disp, hcr_we_irq;
	wire hcr_we_ring = s_hcr_we;
	wire [9:0] hcr_ridx_ctl = s_hcr_ridx;
	wire [9:0] hcr_ridx_ring = s_hcr_ridx;
	wire [9:0] hcr_ridx_fence = s_hcr_ridx;
	wire [9:0] hcr_ridx_dbg = s_hcr_ridx;
	wire [9:0] hcr_ridx_disp = s_hcr_ridx;
	wire [9:0] hcr_ridx_irq = s_hcr_ridx;
	(* keep = "true" *) reg [9:0] hcr_widx_ctl, hcr_widx_fence, hcr_widx_dbg, hcr_widx_disp, hcr_widx_irq;
	wire [9:0] hcr_widx_ring = s_hcr_widx;
	(* keep = "true" *) reg [31:0] hcr_wmask_ctl, hcr_wmask_fence, hcr_wmask_dbg, hcr_wmask_irq, hcr_wmask_disp;
	wire [31:0] hcr_wmask_ring = s_hcr_wmask;
	wire [31:0] reg_wdata_regs = reg_wdata;
	wire [31:0] reg_wdata_ring = s_hcr_wdata;
	wire [31:0] s_hcr_wdata_b = s_hcr_wdata;
	(* keep = "true" *) reg [31:0] reg_wdata_ctl, reg_wdata_fence, reg_wdata_dbg, reg_wdata_irq, reg_wdata_state, reg_wdata_disp;
	wire [3:0] reg_wstrb_regs = reg_wstrb;
	wire [16:0] reg_waddr_regs = reg_waddr;
	(* keep = "true" *) reg alias_we_state;
	(* keep = "true" *) reg [9:0] alias_idx_state;
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			hcr_we_ctl      <= 1'b0;
			hcr_we_fence    <= 1'b0;
			hcr_we_dbg      <= 1'b0;
			hcr_we_disp     <= 1'b0;
			hcr_we_irq      <= 1'b0;
			hcr_widx_ctl    <= 10'd0;
			hcr_widx_fence  <= 10'd0;
			hcr_widx_dbg    <= 10'd0;
			hcr_widx_disp   <= 10'd0;
			hcr_widx_irq    <= 10'd0;
			hcr_wmask_ctl   <= 32'd0;
			hcr_wmask_fence <= 32'd0;
			hcr_wmask_dbg   <= 32'd0;
			hcr_wmask_irq   <= 32'd0;
			hcr_wmask_disp  <= 32'd0;
			reg_wdata_ctl   <= 32'd0;
			reg_wdata_fence <= 32'd0;
			reg_wdata_dbg   <= 32'd0;
			reg_wdata_irq   <= 32'd0;
			reg_wdata_state <= 32'd0;
			reg_wdata_disp  <= 32'd0;
			alias_we_state  <= 1'b0;
			alias_idx_state <= 10'd0;
		end else begin
			hcr_we_ctl      <= s_hcr_we && ((s_hcr_widx[9:6] == 4'd0) || (s_hcr_widx == 10'd118) || (s_hcr_widx == 10'd119));
			hcr_we_fence    <= s_hcr_we && (s_hcr_widx == 10'd28);
			hcr_we_dbg      <= s_hcr_we;
			hcr_we_disp     <= s_hcr_we;
			hcr_we_irq      <= s_hcr_we;
			hcr_widx_ctl    <= s_hcr_widx;
			hcr_widx_fence  <= (s_hcr_widx == 10'd28) ? 10'd28 : 10'd0;
			hcr_widx_dbg    <= s_hcr_widx;
			hcr_widx_disp   <= s_hcr_widx;
			hcr_widx_irq    <= s_hcr_widx;
			hcr_wmask_ctl   <= s_hcr_wmask;
			hcr_wmask_fence <= s_hcr_wmask;
			hcr_wmask_dbg   <= s_hcr_wmask;
			hcr_wmask_irq   <= s_hcr_wmask;
			hcr_wmask_disp  <= s_hcr_wmask;
			reg_wdata_ctl   <= s_hcr_wdata;
			reg_wdata_fence <= s_hcr_wdata;
			reg_wdata_dbg   <= s_hcr_wdata;
			reg_wdata_irq   <= s_hcr_wdata_b;
			reg_wdata_state <= s_hcr_wdata_b;
			reg_wdata_disp  <= s_hcr_wdata_b;
			alias_we_state  <= s_alias_we;
			alias_idx_state <= s_alias_idx;
		end
	end
`endif

`ifdef SYNTH_KINTEX7
	wire [31:0] reg_rdata_raw;
	assign reg_rdata = reg_rdata_raw;

	reg hcr_we_r;
	reg [9:0] hcr_widx_r;
	reg [31:0] hcr_wdata_r;
	reg [31:0] hcr_wmask_r;
	reg [9:0] hcr_ridx_r;
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			hcr_we_r    <= 1'b0;
			hcr_widx_r  <= 10'd0;
			hcr_wdata_r <= 32'd0;
			hcr_wmask_r <= 32'd0;
			hcr_ridx_r  <= 10'd0;
		end else begin
			hcr_we_r    <= s_hcr_we;
			hcr_widx_r  <= s_hcr_widx;
			hcr_wdata_r <= s_hcr_wdata;
			hcr_wmask_r <= s_hcr_wmask;
			hcr_ridx_r  <= s_hcr_ridx;
		end
	end
	assign hcr_we = hcr_we_r;
	assign hcr_widx = hcr_widx_r;
	assign hcr_wdata = hcr_wdata_r;
	assign hcr_wmask = hcr_wmask_r;
	assign hcr_ridx = s_hcr_ridx;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [31:0] reg_rdata_raw;
	assign reg_rdata = reg_rdata_raw;

	reg hcr_we_r;
	reg [9:0] hcr_widx_r;
	reg [31:0] hcr_wdata_r;
	reg [31:0] hcr_wmask_r;
	reg [9:0] hcr_ridx_r;
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			hcr_we_r    <= 1'b0;
			hcr_widx_r  <= 10'd0;
			hcr_wdata_r <= 32'd0;
			hcr_wmask_r <= 32'd0;
			hcr_ridx_r  <= 10'd0;
		end else begin
			hcr_we_r    <= s_hcr_we;
			hcr_widx_r  <= s_hcr_widx;
			hcr_wdata_r <= s_hcr_wdata;
			hcr_wmask_r <= s_hcr_wmask;
			hcr_ridx_r  <= s_hcr_ridx;
		end
	end
	assign hcr_we = hcr_we_r;
	assign hcr_widx = hcr_widx_r;
	assign hcr_wdata = hcr_wdata_r;
	assign hcr_wmask = hcr_wmask_r;
	assign hcr_ridx = s_hcr_ridx;
`else
	wire [31:0] reg_rdata_raw;
	assign reg_rdata = reg_rdata_raw;

	reg hcr_we_r;
	reg [9:0] hcr_widx_r;
	reg [31:0] hcr_wdata_r;
	reg [31:0] hcr_wmask_r;
	reg [9:0] hcr_ridx_r;
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			hcr_we_r    <= 1'b0;
			hcr_widx_r  <= 10'd0;
			hcr_wdata_r <= 32'd0;
			hcr_wmask_r <= 32'd0;
			hcr_ridx_r  <= 10'd0;
		end else begin
			hcr_we_r    <= s_hcr_we;
			hcr_widx_r  <= s_hcr_widx;
			hcr_wdata_r <= s_hcr_wdata;
			hcr_wmask_r <= s_hcr_wmask;
			hcr_ridx_r  <= s_hcr_ridx;
		end
	end
	assign hcr_we = hcr_we_r;
	assign hcr_widx = hcr_widx_r;
	assign hcr_wdata = hcr_wdata_r;
	assign hcr_wmask = hcr_wmask_r;
	assign hcr_ridx = s_hcr_ridx;
`endif

	/* Authoritative capabilities block: single instance in atg_cp */
	wire [31:0] s_cap_dev_caps;
	wire [31:0] s_boot_caps;

	/* CAPS internal read arbitration (Firmware sub-bus vs Sequencer CMD_QUERY_CAPS) */
	reg [8:0] caps_index;
	reg [31:0] caps_data;
	(* keep = "true", equivalent_register_removal = "no" *) reg caps_fw_stall;
`ifdef SYNTH_KINTEX7
	(* keep = "true", equivalent_register_removal = "no" *) reg caps_fw_stall_d0, caps_fw_stall_d1, caps_fw_stall_idx_lo, caps_fw_stall_idx_hi, caps_fw_stall_seq;
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", equivalent_register_removal = "no" *) reg caps_fw_stall_d0, caps_fw_stall_d1, caps_fw_stall_idx_lo, caps_fw_stall_idx_hi, caps_fw_stall_seq;
`else
	wire caps_fw_stall_d0 = caps_fw_stall;
	wire caps_fw_stall_d1 = caps_fw_stall;
	wire caps_fw_stall_idx_lo = caps_fw_stall;
	wire caps_fw_stall_idx_hi = caps_fw_stall;
	wire caps_fw_stall_seq = caps_fw_stall;
`endif
	wire [8:0] s_seq_caps_r_idx;
	wire [31:0] s_caps_r_data;

`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			caps_index <= 9'd0;
			caps_data <= 32'd0;
			caps_fw_stall <= 1'b0;
			caps_fw_stall_d0 <= 1'b0;
			caps_fw_stall_d1 <= 1'b0;
			caps_fw_stall_idx_lo <= 1'b0;
			caps_fw_stall_idx_hi <= 1'b0;
			caps_fw_stall_seq <= 1'b0;
		end else begin
			caps_fw_stall <= 1'b0;
			caps_fw_stall_d0 <= 1'b0;
			caps_fw_stall_d1 <= 1'b0;
			caps_fw_stall_idx_lo <= 1'b0;
			caps_fw_stall_idx_hi <= 1'b0;
			caps_fw_stall_seq <= 1'b0;
			if (sb_we && (sb_idx == 6'h34)) begin
				caps_index <= sb_wdata[8:0];
				caps_fw_stall <= 1'b1;
				caps_fw_stall_d0 <= 1'b1;
				caps_fw_stall_d1 <= 1'b1;
				caps_fw_stall_idx_lo <= 1'b1;
				caps_fw_stall_idx_hi <= 1'b1;
				caps_fw_stall_seq <= 1'b1;
			end
			if (caps_fw_stall_d0) begin
				caps_data[15:0] <= s_caps_r_data[15:0];
			end
			if (caps_fw_stall_d1) begin
				caps_data[31:16] <= s_caps_r_data[31:16];
			end
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			caps_index <= 9'd0;
			caps_data <= 32'd0;
			caps_fw_stall <= 1'b0;
			caps_fw_stall_d0 <= 1'b0;
			caps_fw_stall_d1 <= 1'b0;
			caps_fw_stall_idx_lo <= 1'b0;
			caps_fw_stall_idx_hi <= 1'b0;
			caps_fw_stall_seq <= 1'b0;
		end else begin
			caps_fw_stall <= 1'b0;
			caps_fw_stall_d0 <= 1'b0;
			caps_fw_stall_d1 <= 1'b0;
			caps_fw_stall_idx_lo <= 1'b0;
			caps_fw_stall_idx_hi <= 1'b0;
			caps_fw_stall_seq <= 1'b0;
			if (sb_we && (sb_idx == 6'h34)) begin
				caps_index <= sb_wdata[8:0];
				caps_fw_stall <= 1'b1;
				caps_fw_stall_d0 <= 1'b1;
				caps_fw_stall_d1 <= 1'b1;
				caps_fw_stall_idx_lo <= 1'b1;
				caps_fw_stall_idx_hi <= 1'b1;
				caps_fw_stall_seq <= 1'b1;
			end
			if (caps_fw_stall_d0) begin
				caps_data[15:0] <= s_caps_r_data[15:0];
			end
			if (caps_fw_stall_d1) begin
				caps_data[31:16] <= s_caps_r_data[31:16];
			end
		end
	end
`elsif SYNTH_ASIC
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] caps_fw_stall_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg caps_fw_stall_ridx_lo, caps_fw_stall_ridx_hi;
	reg [8:0] s_caps_r_idx_r;
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			caps_index <= 9'd0;
			caps_data <= 32'd0;
			caps_fw_stall <= 1'b0;
			caps_fw_stall_ridx_lo <= 1'b0;
			caps_fw_stall_ridx_hi <= 1'b0;
			caps_fw_stall_b <= 3'd0;
			s_caps_r_idx_r <= 9'd0;
		end else begin
			caps_fw_stall <= 1'b0;
			caps_fw_stall_ridx_lo <= 1'b0;
			caps_fw_stall_ridx_hi <= 1'b0;
			caps_fw_stall_b <= 3'd0;
			if (sb_we && (sb_idx == 6'h34)) begin
				caps_index <= sb_wdata[8:0];
				caps_fw_stall <= 1'b1;
				caps_fw_stall_ridx_lo <= 1'b1;
				caps_fw_stall_ridx_hi <= 1'b1;
				caps_fw_stall_b <= 3'h7;
			end
			s_caps_r_idx_r <= s_seq_caps_r_idx;
			if (caps_fw_stall_b[0]) caps_data[10:0]  <= s_caps_r_data[10:0];
			if (caps_fw_stall_b[1]) caps_data[21:11] <= s_caps_r_data[21:11];
			if (caps_fw_stall_b[2]) caps_data[31:22] <= s_caps_r_data[31:22];
		end
	end
`else
	reg [8:0] s_caps_r_idx_r;
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			caps_index <= 9'd0;
			caps_data <= 32'd0;
			caps_fw_stall <= 1'b0;
			s_caps_r_idx_r <= 9'd0;
		end else begin
			caps_fw_stall <= 1'b0;
			if (sb_we && (sb_idx == 6'h34)) begin
				caps_index <= sb_wdata[8:0];
				caps_fw_stall <= 1'b1;
				s_caps_r_idx_r <= sb_wdata[8:0];
			end else begin
				s_caps_r_idx_r <= s_seq_caps_r_idx;
			end
			if (caps_fw_stall) begin
				caps_data <= s_caps_r_data;
			end
		end
	end
`endif

`ifdef SYNTH_KINTEX7
	wire [8:0] s_caps_r_idx;
	genvar gi_cr;
	generate
		for (gi_cr = 0; gi_cr < 9; gi_cr = gi_cr + 1) begin : g_caps_ridx_mux
			(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'hCA)) u_crim (
				.I0(s_seq_caps_r_idx[gi_cr]), .I1(caps_index[gi_cr]),
				.I2(gi_cr < 5 ? caps_fw_stall_idx_lo : caps_fw_stall_idx_hi),
				.O(s_caps_r_idx[gi_cr])
			);
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [8:0] s_caps_r_idx;
	genvar gi_cr;
	generate
		for (gi_cr = 0; gi_cr < 9; gi_cr = gi_cr + 1) begin : g_caps_ridx_mux
			(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'hCA)) u_crim (
				.I0(s_seq_caps_r_idx[gi_cr]), .I1(caps_index[gi_cr]),
				.I2(gi_cr < 5 ? caps_fw_stall_idx_lo : caps_fw_stall_idx_hi),
				.O(s_caps_r_idx[gi_cr])
			);
		end
	endgenerate
`elsif SYNTH_ASIC
	wire [8:0] s_caps_r_idx = {
		caps_fw_stall_ridx_hi ? caps_index[8:5] : s_caps_r_idx_r[8:5],
		caps_fw_stall_ridx_lo ? caps_index[4:0] : s_caps_r_idx_r[4:0]
	};
`else
	wire [8:0] s_caps_r_idx = s_caps_r_idx_r;
`endif

	reg fault_log_en_r, fault_log_irq_pulse_r, cli_fault_clr_r, fw_fault_addr_ovr_v_r;
	reg fw_async_fault_r;
	reg [3:0] fw_async_fault_kind_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] fw_fault_syndrome_r;
	wire ovr_lo_ce_raw = sb_we && (sb_idx == 6'h1E);
	wire ovr_hi_ce_raw = sb_we && (sb_idx == 6'h1F);
`ifdef SYNTH_KINTEX7
	wire ovr_lo_ce0, ovr_lo_ce1, ovr_hi_ce0, ovr_hi_ce1;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_ovrl0 (.I0(ovr_lo_ce_raw), .O(ovr_lo_ce0));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_ovrl1 (.I0(ovr_lo_ce_raw), .O(ovr_lo_ce1));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_ovrh0 (.I0(ovr_hi_ce_raw), .O(ovr_hi_ce0));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_ovrh1 (.I0(ovr_hi_ce_raw), .O(ovr_hi_ce1));
`else
	wire ovr_lo_ce0 = ovr_lo_ce_raw;
	wire ovr_lo_ce1 = ovr_lo_ce_raw;
	wire ovr_hi_ce0 = ovr_hi_ce_raw;
	wire ovr_hi_ce1 = ovr_hi_ce_raw;
`endif
	reg [63:0] fw_fault_addr_ovr_r;
	wire [31:0] cli_fault_info, cli_fault_sess;
	wire [63:0] cli_fault_addr;

`ifdef SYNTH_KINTEX7
	wire [3:0] s_core_rst_n_f;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_scrnf0 (.I0(s_core_rst_n), .O(s_core_rst_n_f[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_scrnf1 (.I0(s_core_rst_n), .O(s_core_rst_n_f[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_scrnf2 (.I0(s_core_rst_n), .O(s_core_rst_n_f[2]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_scrnf3 (.I0(s_core_rst_n), .O(s_core_rst_n_f[3]));
`else
	wire [3:0] s_core_rst_n_f = {4{s_core_rst_n}};
`endif
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			fault_log_en_r <= 1'b0;
			fault_log_irq_pulse_r <= 1'b0;
			cli_fault_clr_r <= 1'b0;
			fw_async_fault_r <= 1'b0;
			fw_async_fault_kind_r <= 4'd0;
			fw_fault_syndrome_r <= 16'd0;
			fw_fault_addr_ovr_v_r <= 1'b0;
			fw_fault_addr_ovr_r <= 64'd0;
		end else begin
			fault_log_irq_pulse_r <= 1'b0;
			cli_fault_clr_r <= 1'b0;
			fw_async_fault_r <= 1'b0;
			if (!s_core_rst_n_f[0]) begin
				fault_log_en_r <= 1'b0;
				fw_async_fault_kind_r <= 4'd0;
			end else begin
				if (sb_we && (sb_idx == 6'h15)) begin
					fault_log_en_r <= sb_wdata[0];
					fault_log_irq_pulse_r <= sb_wdata[1];
				end
				if (sb_we && (sb_idx == 6'h16) && sb_wdata[0])
					cli_fault_clr_r <= 1'b1;
				if (sb_we && (sb_idx == 6'h17)) begin
					fw_async_fault_r <= 1'b1;
					fw_async_fault_kind_r <= sb_wdata[3:0];
				end
			end
			if (!s_core_rst_n_f[1]) begin
				fw_fault_syndrome_r <= 16'd0;
			end else begin
				if (sb_we && (sb_idx == 6'h19))
					fw_fault_syndrome_r <= sb_wdata[15:0];
				else if (s_ev_fault || fault_session_clear)
					fw_fault_syndrome_r <= 16'd0;
			end
			if (!s_core_rst_n_f[2]) begin
				fw_fault_addr_ovr_v_r <= 1'b0;
			end else begin
				if (ovr_lo_ce0) fw_fault_addr_ovr_r[15:0]  <= sb_wdata[15:0];
				if (ovr_lo_ce1) fw_fault_addr_ovr_r[31:16] <= sb_wdata[31:16];
				if (ovr_lo_ce_raw || ovr_hi_ce_raw) begin
					fw_fault_addr_ovr_v_r <= 1'b1;
				end else if (s_ev_fault || fault_session_clear) begin
					fw_fault_addr_ovr_v_r <= 1'b0;
				end
			end
			if (s_core_rst_n_f[3]) begin
				if (ovr_hi_ce0) fw_fault_addr_ovr_r[47:32] <= sb_wdata[15:0];
				if (ovr_hi_ce1) fw_fault_addr_ovr_r[63:48] <= sb_wdata[31:16];
			end
		end
	end

`ifdef SYNTH_KINTEX7
	wire [3:0] sb_re_b;
	wire [23:0] sb_idx_b;
	genvar gi_sbr, gi_sbi;
	generate
		for (gi_sbr = 0; gi_sbr < 4; gi_sbr = gi_sbr + 1) begin : g_sbr_b
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_sbr_b (.I0(sb_re), .O(sb_re_b[gi_sbr]));
			for (gi_sbi = 0; gi_sbi < 6; gi_sbi = gi_sbi + 1) begin : g_sbi_b
				(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_sbi_b (.I0(sb_idx[gi_sbi]), .O(sb_idx_b[gi_sbr*6 + gi_sbi]));
			end
			always @(*) begin
				sb_rdata[gi_sbr*8 +: 8] = 8'd0;
				if (sb_re_b[gi_sbr]) begin
					case (sb_idx_b[gi_sbr*6 +: 6])
					6'h16: sb_rdata[gi_sbr*8 +: 8] = cli_fault_info[gi_sbr*8 +: 8];
					6'h17: sb_rdata[gi_sbr*8 +: 8] = cli_fault_addr[gi_sbr*8 +: 8];
					6'h18: sb_rdata[gi_sbr*8 +: 8] = cli_fault_addr[32 + gi_sbr*8 +: 8];
					6'h19: sb_rdata[gi_sbr*8 +: 8] = s_ts_hi[gi_sbr*8 +: 8];
					6'h1A: sb_rdata[gi_sbr*8 +: 8] = LOCAL_BASE[gi_sbr*8 +: 8];
					6'h1B: sb_rdata[gi_sbr*8 +: 8] = LOCAL_BYTES[gi_sbr*8 +: 8];
					6'h1C: sb_rdata[gi_sbr*8 +: 8] = HOST_LIMIT[gi_sbr*8 +: 8];
					6'h1D: sb_rdata[gi_sbr*8 +: 8] = cli_fault_sess[gi_sbr*8 +: 8];
					6'h26: sb_rdata[gi_sbr*8 +: 8] = (gi_sbr == 0) ? RESIDENT_WARPS : ((gi_sbr == 1) ? NREGS : 8'd0);
					6'h27: sb_rdata[gi_sbr*8 +: 8] = s_ts_lo[gi_sbr*8 +: 8];
					6'h34: sb_rdata[gi_sbr*8 +: 8] = (gi_sbr == 0) ? caps_index[7:0] : ((gi_sbr == 1) ? {7'd0, caps_index[8]} : 8'd0);
					6'h35: sb_rdata[gi_sbr*8 +: 8] = caps_data[gi_sbr*8 +: 8];
					6'h36: sb_rdata[gi_sbr*8 +: 8] = s_boot_caps[gi_sbr*8 +: 8];
					6'h3E: sb_rdata[gi_sbr*8 +: 8] = s_cap_dev_caps[gi_sbr*8 +: 8];
					6'h3F: sb_rdata[gi_sbr*8 +: 8] = (gi_sbr == 0) ? UNITS : 8'd0;
					default: sb_rdata[gi_sbr*8 +: 8] = 8'd0;
					endcase
				end
			end
		end
	endgenerate
`else
	always @(*) begin
		sb_rdata = 32'd0;
		if (sb_re) begin
			case (sb_idx)
			6'h16: sb_rdata = cli_fault_info;
			6'h17: sb_rdata = cli_fault_addr[31:0];
			6'h18: sb_rdata = cli_fault_addr[63:32];
			6'h19: sb_rdata = s_ts_hi;
			6'h1A: sb_rdata = LOCAL_BASE;
			6'h1B: sb_rdata = LOCAL_BYTES;
			6'h1C: sb_rdata = HOST_LIMIT;
			6'h1D: sb_rdata = cli_fault_sess;
			6'h26: sb_rdata = {8'd0, NREGS, RESIDENT_WARPS};
			6'h27: sb_rdata = s_ts_lo;
			6'h34: sb_rdata = {23'd0, caps_index};
			6'h35: sb_rdata = caps_data;
			6'h36: sb_rdata = s_boot_caps;
			6'h3E: sb_rdata = s_cap_dev_caps;
			6'h3F: sb_rdata = {24'd0, UNITS};
			default: sb_rdata = 32'd0;
			endcase
		end
	end
`endif

	atg_cp_caps #(
		.GCLK_HZ(GCLK_HZ),
		.VENDOR_ID(VENDOR_ID),
		.DEVICE_ID(DEVICE_ID),
		.SUBSYSTEM_VENDOR(SUBSYSTEM_VENDOR),
		.SUBSYSTEM_DEVICE(SUBSYSTEM_DEVICE),
		.DEVICE_VERSION(DEVICE_VERSION),
		.NATIVE_ISA_ID(ISA),
		.RESIDENT_WARPS(RESIDENT_WARPS),
		.NREGS(NREGS),
		.LOCAL_BASE(LOCAL_BASE),
		.LOCAL_BYTES(LOCAL_BYTES),
		.WINDOW_BYTES(WINDOW_BYTES),
		.HOST_LIMIT(HOST_LIMIT),
		.MEM_CACHE_CFG(MEM_CACHE_CFG),
		.MRT_COUNT(MRT_COUNT),
		.VA_BITS(VA_BITS),
		.PA_BITS(PA_BITS),
		.NSU(NSU),
		.SU_NPHYS(SU_NPHYS),
		.SU_PACKED(SU_PACKED),
		.SU_SUBGROUP(SU_SUBGROUP),
		.SU_LDS_KB(SU_LDS_KB),
		.HAS_BLT(HAS_BLT),
		.BLT_SCALE(BLT_SCALE),
		.BLT_BLEND(BLT_BLEND),
		.BLT_TILE(BLT_TILE),
		.HAS_DISP(HAS_DISP),
		.DC_HAS_CURSOR(DISP_PLANES > 1),
		.DC_HAS_I2C(DC_HAS_I2C),
		.DC_TEST_MODE(DC_TEST_MODE),
		.HAS_TU(HAS_TU),
		.TU_BILINEAR(TU_BILINEAR),
		.HAS_FFILT(HAS_FFILT),
		.HAS_ROP(HAS_ROP),
		.HAS_ROP_PACK(HAS_ROP_PACK),
		.HAS_D16(HAS_D16),
		.HAS_D24S8(HAS_D24S8),
		.HAS_D32F(HAS_D32F),
		.HAS_STENCIL(HAS_STENCIL),
		.HAS_FBLEND(HAS_FBLEND),
		.HAS_VF(HAS_VF),
		.HAS_TEX_ARRAY(HAS_TEX_ARRAY),
		.HAS_TEX_3D_CUBE(HAS_TEX_3D_CUBE),
		.HAS_SEAMLESS_CUBE(HAS_SEAMLESS_CUBE),
		.HAS_TEX_TRILINEAR(HAS_TEX_TRILINEAR),
		.HAS_FMT_SRGB(HAS_FMT_SRGB),
		.HAS_FMT_RGB565(HAS_FMT_RGB565),
		.HAS_MESH(HAS_MESH),
		.HAS_ETC(HAS_ETC),
		.HAS_BC(HAS_BC),
		.MS4(MS4),
		.HAS_PROT(HAS_PROT),
		.PROT_SLOTS(PROT_SLOTS),
		.PROT_GRANTS(PROT_GRANTS),
		.HAS_INDIRECT_DRAW(HAS_INDIRECT_DRAW),
		.HAS_SECONDARY_RING(HAS_SECONDARY_RING),
		.HAS_HW_WALKER(HAS_HW_WALKER),
		.HAS_CPU(HAS_CPU),
		.HAS_DBG(HAS_DBG),
		.HAS_BOOT_DISP(HAS_BOOT_DISP),
		.HAS_SA(UNITS[7]),
		.XCAP_MASK(XCAP_BLOCK),
		.PERF_SRC(32'hFFFF0801),
		.RX_ENABLE_CPOLY(RX_ENABLE_CPOLY),
		.RX_ENABLE_EARLY_Z(RX_ENABLE_EARLY_Z),
		.RX_COARSE_SCAN(RX_COARSE_SCAN),
		.ROP_FAST_CLEAR(ROP_FAST_CLEAR),
		.ROP_ENABLE_LOGICOP(ROP_ENABLE_LOGICOP),
		.ROP_DUAL_SOURCE(ROP_DUAL_SOURCE)
	) u_caps (
		.clk(clk),
		.rst_n(rst_n),
		.r_idx(s_caps_r_idx),
		.r_data(s_caps_r_data),
		.boot_caps(s_boot_caps),
		.device_caps(s_cap_dev_caps),
		.ext_cap_feature(),
		.ext_cap_fmt0(),
		.resident_warps(),
		.native_isa_id(),
		.gclk_hz(),
		.vendor_id(),
		.device_id(),
		.subsystem(),
		.device_version(),
		.mem_cache_cfg(),
		.prot_caps(),
		.fmt_limits(),
		.extcap_present(),
		.fmt_idx(8'd0),
		.fmt_val()
	);
	assign boot_caps = s_boot_caps;

	wire s_disp_takeover;
	wire [31:0] s_ts_lo, s_ts_hi;
	atg_cp_regs #(
		.GCLK_HZ(GCLK_HZ), .VENDOR_ID(VENDOR_ID), .DEVICE_ID(DEVICE_ID),
		.DEVICE_VERSION(DEVICE_VERSION), .ISA_ID(ISA), .NATIVE_ISA_ID(ISA),
		.XCAP_MASK(XCAP_HOST), .PERF_SRC(32'hFFFF0801), .RESIDENT_WARPS(RESIDENT_WARPS),
		.NREGS(NREGS), .LOCAL_BASE(LOCAL_BASE), .LOCAL_BYTES(LOCAL_BYTES),
		.WINDOW_BYTES(WINDOW_BYTES),
		.HOST_LIMIT(HOST_LIMIT),
		.SUBSYSTEM_VENDOR(SUBSYSTEM_VENDOR),
		.SUBSYSTEM_DEVICE(SUBSYSTEM_DEVICE),
		.MEM_CACHE_CFG(MEM_CACHE_CFG),
		.VA_BITS(VA_BITS),
		.PA_BITS(PA_BITS),
		.NSU(NSU),
		.SU_NPHYS(SU_NPHYS),
		.SU_PACKED(SU_PACKED),
		.SU_SUBGROUP(SU_SUBGROUP),
		.SU_LDS_KB(SU_LDS_KB),
		.HAS_BLT(HAS_BLT),
		.HAS_DISP(HAS_DISP),
		.HAS_BOOT_DISP(HAS_BOOT_DISP),
		.BOOT_DISP_FORMAT(BOOT_DISP_FORMAT),
		.BOOT_DISP_WIDTH(BOOT_DISP_WIDTH),
		.BOOT_DISP_HEIGHT(BOOT_DISP_HEIGHT),
		.BOOT_DISP_STRIDE(BOOT_DISP_STRIDE),
		.BOOT_DISP_FB_OFFSET_LO(BOOT_DISP_FB_OFFSET_LO),
		.BOOT_DISP_FB_OFFSET_HI(BOOT_DISP_FB_OFFSET_HI),
		.HAS_TU(HAS_TU),
		.TU_BILINEAR(TU_BILINEAR),
		.HAS_FFILT(HAS_FFILT),
		.HAS_ROP(HAS_ROP),
		.HAS_ROP_PACK(HAS_ROP_PACK),
		.HAS_MESH(HAS_MESH),
		.HAS_ETC(HAS_ETC),
		.HAS_BC(HAS_BC),
		.MS4(MS4),
		.HAS_PROT(HAS_PROT),
		.PROT_SLOTS(PROT_SLOTS),
		.PROT_GRANTS(PROT_GRANTS),
		.HAS_INDIRECT_DRAW(HAS_INDIRECT_DRAW),
		.HAS_SECONDARY_RING(HAS_SECONDARY_RING),
		.HAS_HW_WALKER(HAS_HW_WALKER),
		.HAS_VF(HAS_VF),
		.HAS_TEX_ARRAY(HAS_TEX_ARRAY),
		.HAS_TEX_3D_CUBE(HAS_TEX_3D_CUBE),
		.HAS_TEX_TRILINEAR(HAS_TEX_TRILINEAR),
		.HAS_FMT_SRGB(HAS_FMT_SRGB),
		.HAS_FMT_RGB565(HAS_FMT_RGB565),
		.HAS_D16(HAS_D16),
		.HAS_D24S8(HAS_D24S8),
		.HAS_D32F(HAS_D32F),
		.HAS_STENCIL(HAS_STENCIL),
		.HAS_FBLEND(HAS_FBLEND),
		.TIMESTAMP_INIT(TIMESTAMP_INIT),
		.MRT_COUNT(MRT_COUNT)
	) u_regs (
		.clk(clk), .rst_n(rst_n),
		.reg_wr(reg_wr), .reg_waddr(reg_waddr_regs), .reg_wdata(reg_wdata_regs), .reg_wstrb(reg_wstrb_regs),
		.reg_rd(reg_rd), .reg_raddr(reg_raddr), .reg_rdata(reg_rdata_raw),
		.hcr_we(s_hcr_we), .hcr_widx(s_hcr_widx), .hcr_wdata(s_hcr_wdata),
		.hcr_wmask(s_hcr_wmask), .hcr_ridx(s_hcr_ridx),
`ifdef SYNTH_KINTEX7
		.hcr_ridx_ctl(s_hcr_ridx_ctl), .hcr_ridx_ring(s_hcr_ridx_ring),
`elsif SYNTH_KINTEX_ULTRASCALE
		.hcr_ridx_ctl(s_hcr_ridx_ctl), .hcr_ridx_ring(s_hcr_ridx_ring),
`elsif SYNTH_ASIC
		.hcr_ridx_ctl(s_hcr_ridx_ctl), .hcr_ridx_ctl_rep(s_hcr_ridx_ctl_rep),
		.hcr_ridx_ring(s_hcr_ridx_ring), .hcr_ridx_ring_rep(s_hcr_ridx_ring_rep),
		.hcr_ridx_fence(s_hcr_ridx_fence), .hcr_ridx_fence_rep(s_hcr_ridx_fence_rep),
		.hcr_ridx_irq(s_hcr_ridx_irq),
		.hcr_ridx_dbg(s_hcr_ridx_dbg), .hcr_ridx_disp(s_hcr_ridx_disp),
`endif
		.alias_we(s_alias_we), .alias_idx(s_alias_idx), .alias_ridx(s_alias_ridx),
		.ctl_rdata(s_ctl_rdata), .irq_rdata(s_irq_rdata), .ring_rdata(s_ring_rdata),
		.fence_rdata(s_fence_rdata), .dbg_rdata(s_dbg_rdata), .state_rdata(s_state_rdata),
		.x_rdata(x_rdata), .perf_busy({2'd0, !mc_idle, blt_busy}),
		.perf_reset(s_perf_reset), .win_en(win_en),
		.diag_cp_pc(diag_cp_pc), .diag_cp_status(diag_cp_status), .diag_pipe_fsm(diag_pipe_fsm),
		.cap_boot_caps(s_boot_caps),
		.disp_takeover(s_disp_takeover),
		.timestamp_lo(s_ts_lo), .timestamp_hi(s_ts_hi)
	);

	/* Control: state machine, RESET order, watchdog, faults. */
	wire s_run, s_halt, s_step, s_open, s_quiesce, s_mc_flush, s_ctrl_irq_global;
	wire [3:0] s_mc_flush_rep;
	wire [2:0] s_mc_flush_state_rep;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire s_core_rst_n;
`else
	wire s_core_rst_n;
`endif
	wire [3:0] s_cp_state;
	wire [2:0] s_lc_state;
	wire [2:0] s_host_kick;
	wire s_ev_halted, s_ev_fault, s_ev_wdt;
	wire s_replay_busy;
	wire s_ring_empty, s_retire, s_ring_busy, s_seq_busy, s_cmd_active;
	wire [3:0] s_seq_st;
	wire s_lock_fault;
	wire s_dbg_done, s_dbg_busy;
	wire s_ring_fault, s_seq_fault, s_fence_fault, s_disp_fault;
	wire [6:0] s_ring_fault_rep, s_seq_fault_rep, s_fence_fault_rep;
	wire s_fence_fault_raw;
	wire [6:0] s_fence_fault_rep_raw;
	wire [3:0] s_fence_fault_kind_raw;
	wire [31:0] s_fence_fault_addr_raw, s_fence_fault_addr_hi_raw;
	wire [7:0] s_fence_fault_tag_raw;
	wire [62:0] s_src_fault_rep;
	genvar g_sfr;
	generate
		for (g_sfr = 0; g_sfr < 7; g_sfr = g_sfr + 1) begin : g_sf_rep_pack
			assign s_src_fault_rep[g_sfr*9 +: 9] = {
				s_disp_fault, x_fault_b1[0], blt_err_b[0], (cpu_fault_b[0] || fw_async_fault_r), x_fault_b0[0],
				s_fence_fault_rep[g_sfr], s_lock_fault, s_seq_fault_rep[g_sfr], s_ring_fault_rep[g_sfr]
			};
		end
	endgenerate
	assign fence_fault_b = {2{s_fence_fault}};
	wire [3:0] s_ring_fault_kind, s_seq_fault_kind, s_fence_fault_kind, s_disp_fault_kind;
	wire [31:0] s_ring_fault_addr, s_seq_fault_addr, s_fence_fault_addr, s_disp_fault_addr;
	wire [31:0] s_fence_fault_addr_hi, s_ring_fault_addr_hi;
	wire [7:0] s_ring_fault_tag, s_seq_fault_tag, s_fence_fault_tag, s_disp_fault_tag;
	wire s_seq_fault_tag_nz;

`ifdef SYNTH_KINTEX7
	wire s_core_rst_high;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h1)) u_scr_h (.I0(s_core_rst_n), .O(s_core_rst_high));
	wire [4:0] s_core_rst_m;
	wire [30:1] s_core_rst_b;
	wire [15:0] s_core_rst_misc_b;
	genvar gi_scr;
	generate
		for (gi_scr = 0; gi_scr < 5; gi_scr = gi_scr + 1) begin : g_scr_mid
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_scrm (.I0(s_core_rst_high), .O(s_core_rst_m[gi_scr]));
		end
		for (gi_scr = 1; gi_scr <= 30; gi_scr = gi_scr + 1) begin : g_scr_leaf
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_scrl (.I0(s_core_rst_m[(gi_scr - 1) >> 3]), .O(s_core_rst_b[gi_scr]));
		end
		for (gi_scr = 0; gi_scr < 16; gi_scr = gi_scr + 1) begin : g_scr_misc
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_scrmisc (.I0(s_core_rst_m[4]), .O(s_core_rst_misc_b[gi_scr]));
		end
	endgenerate
`else
	wire [30:1] s_core_rst_b = {30{!s_core_rst_n}};
	wire [15:0] s_core_rst_misc_b = {16{!s_core_rst_n}};
`endif

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire s_core_rst_inv;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h1)) u_top_rst_inv (.I0(s_core_rst_n), .O(s_core_rst_inv));

	reg r_ring_busy;
	reg r_cp_busy0;
	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv) begin
			r_ring_busy <= 1'b0;
			r_cp_busy0 <= 1'b0;
		end else begin
			r_ring_busy <= s_ring_busy;
			r_cp_busy0 <= s_seq_busy || s_ring_busy || s_dbg_busy;
		end
	end
	wire ring_busy_ctl = r_ring_busy;
	wire cp_busy0_ctl = r_cp_busy0;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire s_core_rst_inv = ~s_core_rst_n;
	reg r_ring_busy;
	reg r_cp_busy0;
	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv) begin
			r_ring_busy <= 1'b0;
			r_cp_busy0 <= 1'b0;
		end else begin
			r_ring_busy <= s_ring_busy;
			r_cp_busy0 <= s_seq_busy || s_ring_busy || s_dbg_busy;
		end
	end
	wire ring_busy_ctl = r_ring_busy;
	wire cp_busy0_ctl = r_cp_busy0;
`else
	reg r_ring_busy;
	reg r_cp_busy0;
	always @(posedge clk or posedge s_core_rst_misc_b[0]) begin
		if (s_core_rst_misc_b[0]) begin
			r_ring_busy <= 1'b0;
			r_cp_busy0 <= 1'b0;
		end else begin
			r_ring_busy <= s_ring_busy;
			r_cp_busy0 <= s_seq_busy || s_ring_busy || s_dbg_busy;
		end
	end
	wire ring_busy_ctl = r_ring_busy;
	wire cp_busy0_ctl = r_cp_busy0;
`endif

	/* Fault sources: 0 ring, 1 seq, 2 state, 3 fence, 4 SU, 5 CPU, 6 BLT, 7 other blocks, 8 DISP. */
	wire [3:0] su_effective_stage = su_fault_stage;
	wire [3:0] su_fault_kind = (x_fault_kind[3:0] == 4'd8) ? GHCI_FAULT_KIND_INVALID_OP : x_fault_kind[3:0];

	wire [15:0] s_seq_bound_sess_16, s_seq_bound_sess_cam0, s_seq_bound_sess_cam1;
	wire s_seq_sess_open_p, s_seq_sess_close_p, s_seq_bsess_p;
	wire [15:0] s_seq_sess_op_id;
	reg [31:0] bind_epoch_r;
	wire [31:0] bind_epoch_next;
	am_add #(.W(32)) u_bind_epoch_add (.a(bind_epoch_r), .b(32'd1), .ci(1'b0), .s(bind_epoch_next), .co());
	assign bind_epoch = bind_epoch_r;
	reg s_seq_bsess_r;
	wire bind_epoch_ce_raw = s_seq_bsess_r || (s_uop_we && (s_uop_idx == 10'h1FC));
`ifdef SYNTH_KINTEX7
	wire be_ce_lo, be_ce_hi;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_be_ce_lo (.I0(bind_epoch_ce_raw), .O(be_ce_lo));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_be_ce_hi (.I0(bind_epoch_ce_raw), .O(be_ce_hi));
`else
	wire be_ce_lo = bind_epoch_ce_raw, be_ce_hi = bind_epoch_ce_raw;
`endif
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			bind_epoch_r <= 32'd0;
			s_seq_bsess_r <= 1'b0;
		end else begin
			s_seq_bsess_r <= s_seq_bsess_p;
			if (be_ce_lo)
				bind_epoch_r[15:0] <= bind_epoch_next[15:0];
			if (be_ce_hi)
				bind_epoch_r[31:16] <= bind_epoch_next[31:16];
		end
	end
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] fw_bound_sess_r, fw_bound_sess_cam0_r, fw_bound_sess_cam1_r;
	wire fw_bs_ce_raw = s_uop_we && (s_uop_idx == 10'h1FC);
	wire [2:0] fw_bs_ce;
`ifdef SYNTH_KINTEX7
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fwbs0 (.I0(fw_bs_ce_raw), .O(fw_bs_ce[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fwbs1 (.I0(fw_bs_ce_raw), .O(fw_bs_ce[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fwbs2 (.I0(fw_bs_ce_raw), .O(fw_bs_ce[2]));
`else
	assign fw_bs_ce = {3{fw_bs_ce_raw}};
`endif
	always @(posedge clk or posedge s_core_rst_misc_b[1]) begin
		if (s_core_rst_misc_b[1]) begin
			fw_bound_sess_r <= 16'd0;
			fw_bound_sess_cam0_r <= 16'd0;
			fw_bound_sess_cam1_r <= 16'd0;
		end else begin
			if (fw_bs_ce[0]) fw_bound_sess_r <= s_uop_wdata[15:0];
			if (fw_bs_ce[1]) fw_bound_sess_cam0_r <= s_uop_wdata[15:0];
			if (fw_bs_ce[2]) fw_bound_sess_cam1_r <= s_uop_wdata[15:0];
		end
	end
	wire [15:0] eff_bound_sess_16 = (HAS_CPU != 0) ? fw_bound_sess_r : s_seq_bound_sess_16;
	wire [15:0] eff_bound_sess_cam0 = (HAS_CPU != 0) ? fw_bound_sess_cam0_r : s_seq_bound_sess_cam0;
	wire [15:0] eff_bound_sess_cam1 = (HAS_CPU != 0) ? fw_bound_sess_cam1_r : s_seq_bound_sess_cam1;
	(* keep = "true", dont_touch = "true" *) reg sclose_p_r, s_uop_1fd_r, s_uop_1fd_r2, s_uop_1fe_r, s_uop_1fe_r_lo, s_uop_1fe_r_lo2, s_uop_1fe_r_hi, s_uop_1fe_r_hi2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] uop_1fd_go_q;
	wire uop_1fd_go_w = s_uop_we && (s_uop_idx == 10'h1FD) && (|s_uop_wdata[20:16]) && (!(&s_uop_wdata[20:16])) && (|s_uop_wdata[15:0]);
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] sclose_id_r, sclose_id_r2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] s_uop_wslot_0, s_uop_wslot_1, s_uop_wslot_2, s_uop_wslot_3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] s_uop_wdata_q0_r, s_uop_wdata_q1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] s_uop_wdata_r, s_uop_wdata_r2;
	always @(posedge clk or posedge s_core_rst_misc_b[2]) begin
		if (s_core_rst_misc_b[2]) begin
			sclose_p_r    <= 1'b0;
			sclose_id_r   <= 16'd0;
			sclose_id_r2  <= 16'd0;
			s_uop_1fd_r   <= 1'b0;
			s_uop_1fd_r2  <= 1'b0;
			uop_1fd_go_q  <= 4'd0;
			s_uop_1fe_r    <= 1'b0;
			s_uop_1fe_r_lo <= 1'b0;
			s_uop_1fe_r_lo2 <= 1'b0;
			s_uop_1fe_r_hi <= 1'b0;
			s_uop_1fe_r_hi2 <= 1'b0;
			s_uop_wdata_r  <= 16'd0;
			s_uop_wdata_r2 <= 16'd0;
			s_uop_wdata_q0_r <= 16'd0;
			s_uop_wdata_q1_r <= 16'd0;
			s_uop_wslot_0  <= 5'd0;
			s_uop_wslot_1  <= 5'd0;
			s_uop_wslot_2  <= 5'd0;
			s_uop_wslot_3  <= 5'd0;
		end else begin
			sclose_p_r     <= s_seq_sess_close_p;
			sclose_id_r    <= s_seq_sess_op_id;
			sclose_id_r2   <= s_seq_sess_op_id;
			s_uop_1fd_r    <= s_uop_we && (s_uop_idx == 10'h1FD);
			s_uop_1fd_r2   <= s_uop_we && (s_uop_idx == 10'h1FD);
			uop_1fd_go_q   <= {4{uop_1fd_go_w}};
			s_uop_1fe_r    <= s_uop_we && (s_uop_idx == 10'h1FE);
			s_uop_1fe_r_lo <= s_uop_we && (s_uop_idx == 10'h1FE);
			s_uop_1fe_r_lo2 <= s_uop_we && (s_uop_idx == 10'h1FE);
			s_uop_1fe_r_hi <= s_uop_we && (s_uop_idx == 10'h1FE);
			s_uop_1fe_r_hi2 <= s_uop_we && (s_uop_idx == 10'h1FE);
			s_uop_wdata_r  <= s_uop_wdata[15:0];
			s_uop_wdata_r2 <= s_uop_wdata[15:0];
			s_uop_wdata_q0_r <= s_uop_wdata[15:0];
			s_uop_wdata_q1_r <= s_uop_wdata[15:0];
			s_uop_wslot_0  <= s_uop_wdata[20:16];
			s_uop_wslot_1  <= s_uop_wdata[20:16];
			s_uop_wslot_2  <= s_uop_wdata[20:16];
			s_uop_wslot_3  <= s_uop_wdata[20:16];
		end
	end
	wire u_sess_open_p  = s_seq_sess_open_p  || s_uop_1fd_r;
	wire u_sess_close_p = sclose_p_r         || s_uop_1fe_r;
`ifdef SYNTH_KINTEX7
	wire [3:0] u_sess_close_p_b;
	wire u_sess_close_p_b3_v, u_sess_close_p_b3_v2, u_sess_close_p_b3_f;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_scp_b0 (.I0(u_sess_close_p), .O(u_sess_close_p_b[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_scp_b1 (.I0(u_sess_close_p), .O(u_sess_close_p_b[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_scp_b2 (.I0(u_sess_close_p), .O(u_sess_close_p_b[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_scp_b3 (.I0(u_sess_close_p), .O(u_sess_close_p_b[3]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_scp_b3_v  (.I0(u_sess_close_p), .O(u_sess_close_p_b3_v));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_scp_b3_v2 (.I0(u_sess_close_p), .O(u_sess_close_p_b3_v2));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_scp_b3_f (.I0(u_sess_close_p), .O(u_sess_close_p_b3_f));
`else
	wire [3:0] u_sess_close_p_b = {4{u_sess_close_p}};
	wire u_sess_close_p_b3_v = u_sess_close_p, u_sess_close_p_b3_v2 = u_sess_close_p, u_sess_close_p_b3_f = u_sess_close_p;
`endif
	wire [15:0] u_sess_op_id, u_sess_op_id2;
	assign u_sess_op_id[7:0]   = s_uop_1fe_r_lo  ? s_uop_wdata_r[7:0]  : sclose_id_r[7:0];
	assign u_sess_op_id[15:8]  = s_uop_1fe_r_hi  ? s_uop_wdata_r[15:8] : sclose_id_r[15:8];
	assign u_sess_op_id2[7:0]  = s_uop_1fe_r_lo2 ? s_uop_wdata_r2[7:0]  : sclose_id_r2[7:0];
	assign u_sess_op_id2[15:8] = s_uop_1fe_r_hi2 ? s_uop_wdata_r2[15:8] : sclose_id_r2[15:8];

	/* verilator lint_off MULTIDRIVEN */
	reg [30:1] sess_cam_v;
	reg [30:1] sess_faulted;
	reg [15:0] sess_cam_id [1:30];
	/* verilator lint_on MULTIDRIVEN */
	reg [4:0] sess_slot_hit, sess_slot_free;
	reg sess_cam_found, sess_cam_full;
	reg [4:0] sess_slot_hit_r;
	reg sess_cam_found_r;
	reg sess_faulted_hit_r;
	integer sc_i;
	wire [30:1] sess_cam_match;
	genvar sc_g;
	generate
		for (sc_g = 1; sc_g <= 30; sc_g = sc_g + 1) begin : g_sc_match
			wire [15:0] sc_ebs = (sc_g <= 15) ? eff_bound_sess_cam0 : eff_bound_sess_cam1;
			wire [4:0] sc_eq_c3 = {
				(sess_cam_id[sc_g][15:12] == sc_ebs[15:12]),
				(sess_cam_id[sc_g][11:9]  == sc_ebs[11:9]),
				(sess_cam_id[sc_g][8:6]   == sc_ebs[8:6]),
				(sess_cam_id[sc_g][5:3]   == sc_ebs[5:3]),
				(sess_cam_id[sc_g][2:0]   == sc_ebs[2:0])
			};
			/* Split [15:12] into [15]+valid and [14:12] so sess_cam_match fits in 1 LUT6 */
			wire sc_eq_hi = (sess_cam_id[sc_g][14:12] == sc_ebs[14:12]);
			wire sc_eq_top_v = sess_cam_v[sc_g] && (sess_cam_id[sc_g][15] == sc_ebs[15]);
`ifdef SYNTH_KINTEX7
			(* DONT_TOUCH = "TRUE" *) LUT6 #(.INIT(64'h8000000000000000)) u_sc_match (
				.I0(sc_eq_c3[0]), .I1(sc_eq_c3[1]), .I2(sc_eq_c3[2]),
				.I3(sc_eq_c3[3]), .I4(sc_eq_hi), .I5(sc_eq_top_v),
				.O(sess_cam_match[sc_g])
			);
`else
			assign sess_cam_match[sc_g] = sc_eq_top_v && sc_eq_hi && (&sc_eq_c3[3:0]);
`endif
		end
	endgenerate
	wire [5:0] sess_grp_match = {
		|sess_cam_match[30:26], |sess_cam_match[25:21], |sess_cam_match[20:16],
		|sess_cam_match[15:11], |sess_cam_match[10:6],  |sess_cam_match[5:1]
	};
	/* Explicit 1-hot bit ORs (<= 15 bits per bit -> 2 LUTs after sess_cam_match) */
	wire [30:1] m_b = sess_cam_match;
	wire [4:0] sess_slot_hit_w;
`ifdef SYNTH_KINTEX7
	wire [2:0] sh0_g, sh1_g, sh2_g, sh3_g, sh4_g;
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh0_0 (.I0(m_b[1]),  .I1(m_b[3]),  .I2(m_b[5]),  .I3(m_b[7]),  .I4(m_b[9]),  .O(sh0_g[0]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh0_1 (.I0(m_b[11]), .I1(m_b[13]), .I2(m_b[15]), .I3(m_b[17]), .I4(m_b[19]), .O(sh0_g[1]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh0_2 (.I0(m_b[21]), .I1(m_b[23]), .I2(m_b[25]), .I3(m_b[27]), .I4(m_b[29]), .O(sh0_g[2]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh1_0 (.I0(m_b[2]),  .I1(m_b[3]),  .I2(m_b[6]),  .I3(m_b[7]),  .I4(m_b[10]), .O(sh1_g[0]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh1_1 (.I0(m_b[11]), .I1(m_b[14]), .I2(m_b[15]), .I3(m_b[18]), .I4(m_b[19]), .O(sh1_g[1]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh1_2 (.I0(m_b[22]), .I1(m_b[23]), .I2(m_b[26]), .I3(m_b[27]), .I4(m_b[30]), .O(sh1_g[2]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh2_0 (.I0(m_b[4]),  .I1(m_b[5]),  .I2(m_b[6]),  .I3(m_b[7]),  .I4(m_b[12]), .O(sh2_g[0]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh2_1 (.I0(m_b[13]), .I1(m_b[14]), .I2(m_b[15]), .I3(m_b[20]), .I4(m_b[21]), .O(sh2_g[1]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh2_2 (.I0(m_b[22]), .I1(m_b[23]), .I2(m_b[28]), .I3(m_b[29]), .I4(m_b[30]), .O(sh2_g[2]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh3_0 (.I0(m_b[8]),  .I1(m_b[9]),  .I2(m_b[10]), .I3(m_b[11]), .I4(m_b[12]), .O(sh3_g[0]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh3_1 (.I0(m_b[13]), .I1(m_b[14]), .I2(m_b[15]), .I3(m_b[24]), .I4(m_b[25]), .O(sh3_g[1]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh3_2 (.I0(m_b[26]), .I1(m_b[27]), .I2(m_b[28]), .I3(m_b[29]), .I4(m_b[30]), .O(sh3_g[2]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh4_0 (.I0(m_b[16]), .I1(m_b[17]), .I2(m_b[18]), .I3(m_b[19]), .I4(m_b[20]), .O(sh4_g[0]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh4_1 (.I0(m_b[21]), .I1(m_b[22]), .I2(m_b[23]), .I3(m_b[24]), .I4(m_b[25]), .O(sh4_g[1]));
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFFFFFE)) u_sh4_2 (.I0(m_b[26]), .I1(m_b[27]), .I2(m_b[28]), .I3(m_b[29]), .I4(m_b[30]), .O(sh4_g[2]));
	(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'hFE)) u_sh_o0 (.I0(sh0_g[0]), .I1(sh0_g[1]), .I2(sh0_g[2]), .O(sess_slot_hit_w[0]));
	(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'hFE)) u_sh_o1 (.I0(sh1_g[0]), .I1(sh1_g[1]), .I2(sh1_g[2]), .O(sess_slot_hit_w[1]));
	(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'hFE)) u_sh_o2 (.I0(sh2_g[0]), .I1(sh2_g[1]), .I2(sh2_g[2]), .O(sess_slot_hit_w[2]));
	(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'hFE)) u_sh_o3 (.I0(sh3_g[0]), .I1(sh3_g[1]), .I2(sh3_g[2]), .O(sess_slot_hit_w[3]));
	(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'hFE)) u_sh_o4 (.I0(sh4_g[0]), .I1(sh4_g[1]), .I2(sh4_g[2]), .O(sess_slot_hit_w[4]));
`else
	(* keep = "true" *) wire [2:0] sh0_g = {m_b[29]|m_b[27]|m_b[25]|m_b[23]|m_b[21], m_b[19]|m_b[17]|m_b[15]|m_b[13]|m_b[11], m_b[9]|m_b[7]|m_b[5]|m_b[3]|m_b[1]};
	(* keep = "true" *) wire [2:0] sh1_g = {m_b[30]|m_b[27]|m_b[26]|m_b[23]|m_b[22], m_b[19]|m_b[18]|m_b[15]|m_b[14]|m_b[11], m_b[10]|m_b[7]|m_b[6]|m_b[3]|m_b[2]};
	(* keep = "true" *) wire [2:0] sh2_g = {m_b[30]|m_b[29]|m_b[28]|m_b[23]|m_b[22], m_b[21]|m_b[20]|m_b[15]|m_b[14]|m_b[13], m_b[12]|m_b[7]|m_b[6]|m_b[5]|m_b[4]};
	(* keep = "true" *) wire [2:0] sh3_g = {m_b[30]|m_b[29]|m_b[28]|m_b[27]|m_b[26], m_b[25]|m_b[24]|m_b[15]|m_b[14]|m_b[13], m_b[12]|m_b[11]|m_b[10]|m_b[9]|m_b[8]};
	(* keep = "true" *) wire [2:0] sh4_g = {m_b[30]|m_b[29]|m_b[28]|m_b[27]|m_b[26], m_b[25]|m_b[24]|m_b[23]|m_b[22]|m_b[21], m_b[20]|m_b[19]|m_b[18]|m_b[17]|m_b[16]};
	assign sess_slot_hit_w = {|sh4_g, |sh3_g, |sh2_g, |sh1_g, |sh0_g};
`endif
	always @(*) begin : g_sc_enc
		sess_cam_found = |sess_grp_match;
		sess_cam_full = 1'b1;
		sess_slot_hit = sess_slot_hit_w;
		sess_slot_free = 5'd0;
		for (sc_i = 30; sc_i >= 1; sc_i = sc_i - 1) begin
			if (!sess_cam_v[sc_i]) begin
				sess_slot_free = sc_i[4:0];
				sess_cam_full = 1'b0;
			end
		end
	end
	wire [30:1] sopen_slot_match;
	generate
		for (sc_g = 1; sc_g <= 30; sc_g = sc_g + 1) begin : g_sopen_match
			wire [3:0] so_nib = {
				(sess_cam_id[sc_g][15:12] == s_seq_sess_op_id[15:12]),
				(sess_cam_id[sc_g][11:8]  == s_seq_sess_op_id[11:8]),
				(sess_cam_id[sc_g][7:4]   == s_seq_sess_op_id[7:4]),
				(sess_cam_id[sc_g][3:0]   == s_seq_sess_op_id[3:0])
			};
			assign sopen_slot_match[sc_g] = sess_cam_v[sc_g] && (&so_nib);
		end
	endgenerate
	reg sopen_hit_r, sopen_nz_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] sopen_p_r_g;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] sopen_id_q0_r, sopen_id_q1_r;
	reg [30:1] open_free_slot_r;
	reg [30:1] open_free_slot_c;
	always @(*) begin : g_open_free_c
		reg [30:1] open_free_oh;
		reg [5:0] grp_has_free;
		reg [5:0] grp_prior_free;
		reg [5:0] open_go_grp;
		integer og_i, og_j;
		for (og_i = 0; og_i < 6; og_i = og_i + 1) begin
			grp_has_free[og_i] = 1'b0;
			for (og_j = 1; og_j <= 5; og_j = og_j + 1) begin
				if ((og_i * 5 + og_j <= ((HAS_HW_WALKER != 0) ? 15 : 30)) && !sess_cam_v[og_i * 5 + og_j])
					grp_has_free[og_i] = 1'b1;
			end
		end
		grp_prior_free[0] = 1'b0;
		for (og_i = 1; og_i < 6; og_i = og_i + 1)
			grp_prior_free[og_i] = grp_prior_free[og_i - 1] | grp_has_free[og_i - 1];
		for (og_i = 0; og_i < 6; og_i = og_i + 1) begin
			open_go_grp[og_i] = grp_has_free[og_i] && !grp_prior_free[og_i];
			for (og_j = 1; og_j <= 5; og_j = og_j + 1) begin
				open_free_oh[og_i * 5 + og_j] = !sess_cam_v[og_i * 5 + og_j] &&
					((og_j == 1) || sess_cam_v[og_i * 5 + 1]) &&
					((og_j <= 2) || sess_cam_v[og_i * 5 + 2]) &&
					((og_j <= 3) || sess_cam_v[og_i * 5 + 3]) &&
					((og_j <= 4) || sess_cam_v[og_i * 5 + 4]);
				open_free_slot_c[og_i * 5 + og_j] = open_go_grp[og_i] && open_free_oh[og_i * 5 + og_j] && (og_i * 5 + og_j <= ((HAS_HW_WALKER != 0) ? 15 : 30));
			end
		end
	end
	always @(posedge clk or posedge s_core_rst_misc_b[3]) begin
		if (s_core_rst_misc_b[3]) begin
			sess_slot_hit_r    <= 5'd0;
			sess_cam_found_r   <= 1'b0;
			sess_faulted_hit_r <= 1'b0;
			sopen_hit_r        <= 1'b0;
			sopen_nz_r         <= 1'b0;
			sopen_p_r_g        <= 4'd0;
			sopen_id_q0_r      <= 16'd0;
			sopen_id_q1_r      <= 16'd0;
			open_free_slot_r   <= 30'd0;
		end else begin
			sess_slot_hit_r    <= sess_slot_hit;
			sess_cam_found_r   <= sess_cam_found;
			sess_faulted_hit_r <= sess_faulted[sess_slot_hit];
			sopen_hit_r        <= |sopen_slot_match;
			sopen_nz_r         <= |s_seq_sess_op_id;
			sopen_p_r_g        <= {4{s_seq_sess_open_p && sopen_nz_r && !sopen_hit_r}};
			sopen_id_q0_r      <= s_seq_sess_op_id;
			sopen_id_q1_r      <= s_seq_sess_op_id;
			open_free_slot_r   <= open_free_slot_c;
		end
	end

	generate
		for (sc_g = 1; sc_g <= 30; sc_g = sc_g + 1) begin : g_cam_slot
			localparam integer SC_Q = (sc_g - 1) >> 3;
			wire [4:0] sc_wslot = (SC_Q == 0) ? s_uop_wslot_0 :
			                      (SC_Q == 1) ? s_uop_wslot_1 :
			                      (SC_Q == 2) ? s_uop_wslot_2 : s_uop_wslot_3;
			wire [15:0] sc_op_id = (sc_g <= 15) ? u_sess_op_id : u_sess_op_id2;
			wire sc_1fd_go = uop_1fd_go_q[SC_Q];
			wire sc_uop_hit = sc_1fd_go && (sc_wslot == sc_g[4:0]);
`ifdef SYNTH_KINTEX7
			wire sc_uop_hit_lo, sc_uop_hit_hi, sc_1fd_go_b, sc_sopen_lo, sc_sopen_hi;
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_sc_hit_lo (.I0(sc_uop_hit), .O(sc_uop_hit_lo));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_sc_hit_hi (.I0(sc_uop_hit), .O(sc_uop_hit_hi));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_sc_go_b   (.I0(sc_1fd_go),  .O(sc_1fd_go_b));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_sc_sop_lo (.I0(sopen_p_r_g[SC_Q]), .O(sc_sopen_lo));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_sc_sop_hi (.I0(sopen_p_r_g[SC_Q]), .O(sc_sopen_hi));
`else
			wire sc_uop_hit_lo = sc_uop_hit;
			wire sc_uop_hit_hi = sc_uop_hit;
			wire sc_1fd_go_b   = sc_1fd_go;
			wire sc_sopen_lo   = sopen_p_r_g[SC_Q];
			wire sc_sopen_hi   = sopen_p_r_g[SC_Q];
`endif
			wire sc_close_hit = u_sess_close_p_b[SC_Q] && sess_cam_v[sc_g] &&
				(sess_cam_id[sc_g][15]    == sc_op_id[15]) &&
				(sess_cam_id[sc_g][14:12] == sc_op_id[14:12]) &&
				(sess_cam_id[sc_g][11:9]  == sc_op_id[11:9]) &&
				(sess_cam_id[sc_g][8:6]   == sc_op_id[8:6]) &&
				(sess_cam_id[sc_g][5:3]   == sc_op_id[5:3]) &&
				(sess_cam_id[sc_g][2:0]   == sc_op_id[2:0]);
			always @(posedge clk or posedge s_core_rst_b[sc_g]) begin
				if (s_core_rst_b[sc_g]) begin
					sess_cam_v[sc_g]   <= 1'b0;
					sess_faulted[sc_g] <= 1'b0;
					sess_cam_id[sc_g]  <= 16'd0;
				end else begin
					if (fault_session_clear && (fault_session_tag[4:0] == sc_g[4:0]))
						sess_faulted[sc_g] <= 1'b1;
					if (sc_close_hit) begin
						sess_cam_v[sc_g]   <= 1'b0;
						sess_faulted[sc_g] <= 1'b0;
					end
					if (sc_uop_hit_lo) begin
						if (!((sc_g <= 15) ? u_sess_close_p_b3_v : u_sess_close_p_b3_v2))
							sess_cam_v[sc_g] <= 1'b1;
						if (!u_sess_close_p_b3_f)
							sess_faulted[sc_g] <= 1'b0;
						sess_cam_id[sc_g][7:0] <= (sc_g <= 15) ? s_uop_wdata_q0_r[7:0] : s_uop_wdata_q1_r[7:0];
					end else if (!sc_1fd_go_b && sc_sopen_lo && open_free_slot_r[sc_g]) begin
						sess_cam_v[sc_g]   <= 1'b1;
						sess_faulted[sc_g] <= 1'b0;
						sess_cam_id[sc_g][7:0] <= (sc_g <= 15) ? sopen_id_q0_r[7:0] : sopen_id_q1_r[7:0];
					end
					if (sc_uop_hit_hi) begin
						sess_cam_id[sc_g][15:8] <= (sc_g <= 15) ? s_uop_wdata_q0_r[15:8] : s_uop_wdata_q1_r[15:8];
					end else if (!sc_1fd_go_b && sc_sopen_hi && open_free_slot_r[sc_g]) begin
						sess_cam_id[sc_g][15:8] <= (sc_g <= 15) ? sopen_id_q0_r[15:8] : sopen_id_q1_r[15:8];
					end
				end
			end
		end
	endgenerate
	wire eff_bound_g0_w = |eff_bound_sess_16[5:0];
	wire eff_bound_g1_w = |eff_bound_sess_16[11:6];
	wire eff_bound_g2_w = |eff_bound_sess_16[15:12];
	wire eff_bound_and_cam_w = (eff_bound_g0_w || eff_bound_g1_w || eff_bound_g2_w) && sess_cam_found_r;
	wire [4:0] active_slot_5 = eff_bound_and_cam_w ? sess_slot_hit_r : 5'd0;
	wire bound_sess_closed_w = ((HAS_HW_WALKER != 0) || (HAS_PROT != 0)) && (|eff_bound_sess_16) && (!sess_cam_found_r || sess_faulted_hit_r || ((HAS_HW_WALKER != 0) && sess_slot_hit_r[4]));
	assign active_session = active_slot_5[3:0];
	assign active_sess_id = eff_bound_sess_16;

	wire s_disp_reset_busy, s_disp_reset_wait, s_disp_reset_pulse, s_cp_halted, s_cp_faulted;
	assign s_disp_fault = 1'b0;
	assign s_disp_fault_kind = 4'd0;
	assign s_disp_fault_addr = 32'd0;
	assign s_disp_fault_tag = 8'd0;
	reg eff_bound_nz_r;
	reg [4:0] active_slot_r;
	always @(posedge clk or posedge s_core_rst_misc_b[4]) begin
		if (s_core_rst_misc_b[4]) begin
			eff_bound_nz_r <= 1'b0;
			active_slot_r  <= 5'd0;
		end else begin
			eff_bound_nz_r <= |eff_bound_sess_16;
			active_slot_r  <= (|eff_bound_sess_16 && sess_cam_found_r) ? sess_slot_hit_r : 5'd0;
		end
	end
	wire [7:0] seq_fault_slot_tag = s_seq_fault_tag_nz ?
		(eff_bound_nz_r ? {3'd0, active_slot_r} : s_seq_fault_tag) : 8'd0;

	atg_cp_ctl #(
		.ADDR_W(ADDR_W),
		.LINE_SHIFT(LINE_SHIFT), .UNITS(UNITS), .NSRC(9),
		.SRC_BLOCK(72'h00_04_06_00_02_00_00_00_00), .SRC_CLIENT(72'h00_00_00_00_00_00_00_00_00),
		.DC_CLIENT(HAS_DISP != 0 ? DC_CLIENT : 8'hFF),
		.APERTURE_BASE_INIT(APERTURE_BASE_INIT),
		.APERTURE_LIMIT_INIT(APERTURE_LIMIT_INIT),
		.C_CPU(C_CPU),
		.C_VF(C_VF),
		.C_TU(C_TU),
		.C_ROP(C_ROP),
		.C_ATOM(C_ATOM),
		.C_SA(C_SA),
		.C_DC(C_DC),
		.C_SU(C_SU),
		.HAS_PROT(HAS_PROT),
		.HAS_HW_WALKER(HAS_HW_WALKER),
		.VA_BITS(VA_BITS),
`ifdef SYNTH_ASIC
		.HAS_HCR_REP(1),
		.HAS_SF_REP(1)
`else
		.HAS_HCR_REP(0),
		.HAS_SF_REP(0)
`endif
	) u_ctl (
		.clk(clk), .rst_n(rst_n),
		.hcr_we(hcr_we_ctl), .hcr_widx(hcr_widx_ctl), .hcr_wdata(reg_wdata_ctl),
		.hcr_wmask(hcr_wmask_ctl), .hcr_ridx(hcr_ridx_ctl),
`ifdef SYNTH_ASIC
		.hcr_ridx_rep(s_hcr_ridx_ctl_rep),
`else
		.hcr_ridx_rep(30'd0),
`endif
		.hcr_rdata(s_ctl_rdata),
		.mc_idle(mc_idle), .mem_ready(mem_ready),
		.busy_in({busy_ext[7:2], blt_busy, cp_busy0_ctl}),
		.ring_empty(s_ring_empty), .ring_busy(ring_busy_ctl), .cmd_active(s_cmd_active || v_valid),
		.wdt_hold((!s_cmd_active && cpu_stall) || s_disp_wait),
		.replay_busy(s_replay_busy),
		.seq_st(s_seq_st), .f_busy(s_f_busy_ctl),
		.mc_fault(mc_fault), .mc_fault_client(mc_fault_client), .mc_fault_addr(mc_fault_addr),
		.mc_fault_write(mc_fault_write), .mc_fault_prot(mc_fault_prot),
		.mc_fault_mem(mc_fault_mem), .mc_fault_tag(mc_fault_tag),
		.mc_fault_req_tag(mc_fault_req_tag),
		.mc_fault_sess_id(mc_fault_sess_id),
		.mmu_fault(mmu_fault), .mmu_fault_write(mmu_fault_write), .mmu_fault_kind(mmu_fault_kind),
		.mmu_fault_client(mmu_fault_client), .mmu_fault_session(mmu_fault_session),
		.mmu_fault_sess_id(mmu_fault_sess_id),
		.mmu_fault_addr(mmu_fault_addr),
		.prot_sess_open(prot_sess_open),
		.wdt_tag(((HAS_PROT != 0) && (|wdt_tag)) ? wdt_tag : {3'd0, active_slot_5}),
		.active_sess_id((|active_sess_id_ext) ? active_sess_id_ext : eff_bound_sess_16),
		.submit_pulse(blt_kick_r || draw_kick_r || cs_kick_r || raw_kick_r),
		.src_fault({s_disp_fault, x_fault_b1[0], blt_err_b[0], (cpu_fault_b[0] || fw_async_fault_r), x_fault_b0[0], fence_fault_b[0],
			s_lock_fault, seq_fault_b[0], ring_fault_b[0]}),
`ifdef SYNTH_ASIC
		.src_fault_rep(s_src_fault_rep),
`else
		.src_fault_rep(63'd0),
`endif
		.src_kind({s_disp_fault_kind, x_fault_kind[7:4], blt_error_kind, (fw_async_fault_r ? fw_async_fault_kind_r : GHCI_FAULT_KIND_INVALID_OP),
			su_fault_kind, s_fence_fault_kind, GHCI_FAULT_KIND_LOCKED_REG, s_seq_fault_kind,
			s_ring_fault_kind}),
		.src_addr({s_disp_fault_addr, x_fault_addr1[31:0], 32'd0, cpu_fault_addr,
			x_fault_addr[31:0], s_fence_fault_addr, 32'd0, s_seq_fault_addr, s_ring_fault_addr}),
		.src_addr_hi({32'd0, x_fault_addr1[63:32], 32'd0, 32'd0,
			x_fault_addr[63:32], s_fence_fault_addr_hi, 32'd0, 32'd0, s_ring_fault_addr_hi}),
		.src_tag({s_disp_fault_tag, x_fault_tag[15:8], seq_fault_slot_tag, 8'd0, x_fault_tag[7:0],
			s_fence_fault_tag, 8'd0, seq_fault_slot_tag, s_ring_fault_tag}),
		.src_stage({4'd0, 4'd0, 4'd0, 4'd0, su_effective_stage, 4'd0, 4'd0, 4'd0, 4'd0}),
		.src_wr({1'b0, x_fault_wr[1], 1'b0, 1'b0, x_fault_wr[0], 1'b0, 1'b0, 1'b0, 1'b0}),
		.seq_fault_is_fw(u_fw && seq_fault_b[0] && !ring_fault_b[0]),
		.fault_log_en(fault_log_en_r),
		.fault_log_irq_pulse(fault_log_irq_pulse_r),
		.fw_fault_syndrome({4'd0, fw_fault_syndrome_r[11:0]}),
		.cli_fault_clr(cli_fault_clr_r),
		.fw_fault_addr_ovr_v(fw_fault_addr_ovr_v_r),
		.fw_fault_addr_ovr(fw_fault_addr_ovr_r),
		.cli_fault_info(cli_fault_info),
		.cli_fault_sess(cli_fault_sess),
		.cli_fault_addr(cli_fault_addr),
		.run(s_run), .halt(s_halt), .ctrl_irq_global(s_ctrl_irq_global), .quiesce(s_quiesce), .mc_flush(s_mc_flush), .mc_flush_rep(s_mc_flush_rep), .mc_flush_state_rep(s_mc_flush_state_rep),
		.core_rst_n(s_core_rst_n), .open(s_open), .cp_state(s_cp_state), .lc_state(s_lc_state),
		.lc_halting_o(lc_halting), .lc_halted_o(lc_halted), .lc_abort_o(s_seq_abort), .lc_abort_seq_o(s_seq_abort_seq),
		.host_kick(s_host_kick), .step(s_step),
		.ev_halted(s_ev_halted), .ev_fault(s_ev_fault), .ev_wdt(s_ev_wdt),
		.fault_session_clear(fault_session_clear), .fault_session_tag(fault_session_tag),
		.submit_epoch(submit_epoch), .done_epoch(done_epoch),
		.aperture_base(aperture_base), .aperture_limit(aperture_limit),
		.disp_reset_busy(s_disp_reset_busy),
		.disp_reset_wait(s_disp_reset_wait),
		.disp_reset_pulse(s_disp_reset_pulse),
		.cp_halted(s_cp_halted),
		.cp_faulted(s_cp_faulted)
	);

	assign core_rst_n = s_core_rst_n;
	assign mc_flush = s_mc_flush;
	assign mc_flush_rep = s_mc_flush_rep;
	assign l2_flush = s_f_flush;
	assign cp_halt = s_halt;
	assign cp_open = open_out;
	assign cp_idle = (s_lc_state == 3'd0) && (s_cp_state == 4'd0);

	/* The state register file. */
	wire s_uop_we;
	wire [11:0] s_uop_we_state_rep;
	wire [9:0] s_uop_idx;
	wire [31:0] s_uop_wdata;

	atg_cp_state #(
`ifdef SYNTH_ASIC
		.HAS_WE_REP(1),
		.HAS_REPLAY_REP(1)
`else
		.HAS_WE_REP(0),
		.HAS_REPLAY_REP(0)
`endif
	) u_state (
		.clk(clk), .rst_n(rst_n),
		.alias_we(alias_we_state), .alias_idx(alias_idx_state), .alias_wdata(reg_wdata_state),
		.alias_ridx(s_alias_ridx), .alias_rdata(s_state_rdata),
`ifdef SYNTH_ASIC
		.uop_we(s_uop_we && s_uop_idx[9:8] != 2'b11), .uop_we_rep(s_uop_we_state_rep), .uop_idx(s_uop_idx),
`else
		.uop_we(s_uop_we && s_uop_idx[9:8] != 2'b11), .uop_we_rep(12'd0), .uop_idx(s_uop_idx),
`endif
		.uop_wdata(s_uop_wdata), .open(open_state), .blt_busy(blt_busy), .lock_fault(s_lock_fault),
		.st_we(s_st_we), .st_idx(s_st_idx), .st_wdata(s_st_wdata),
		.cpu_ridx(cpu_st_ridx), .cpu_rdata(cpu_st_rdata),
`ifdef SYNTH_ASIC
		.replay(mc_flush_state), .replay_rep(s_mc_flush_state_rep), .replay_busy(s_replay_busy)
`else
		.replay(mc_flush_state), .replay_rep(3'd0), .replay_busy(s_replay_busy)
`endif
	);

	/* The CP's memory users behind MC client 0: ring, fence, dbg, the records (DISP2). */
	wire [3:0] s_i_req_valid, s_i_req_ready, s_i_req_write, s_i_rsp_valid;
	wire [4*SLA_W-1:0] s_i_req_line;
	wire [4*LINE_BYTES-1:0] s_i_req_be;
	wire [4*SLB-1:0] s_i_req_wdata;
	wire [31:0] s_i_req_tag;
	wire s_i_rsp_write, s_i_rsp_error;
	wire [7:0] s_i_rsp_tag;
	wire [SLB-1:0] s_i_rsp_rdata;

`ifdef SYNTH_KINTEX7
	reg amb_lock;
	reg [1:0] amb_lock_k;
	wire [1:0] amb_pick = s_i_req_valid[0] ? 2'd0 :
		s_i_req_valid[1] ? 2'd1 :
		s_i_req_valid[2] ? 2'd2 : 2'd3;
	wire [1:0] amb_k;
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFF00_4545)) u_amb_k0 (
		.I0(s_i_req_valid[0]), .I1(s_i_req_valid[1]), .I2(s_i_req_valid[2]),
		.I3(amb_lock_k[0]), .I4(amb_lock), .O(amb_k[0])
	);
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'hF011)) u_amb_k1 (
		.I0(s_i_req_valid[0]), .I1(s_i_req_valid[1]),
		.I2(amb_lock_k[1]), .I3(amb_lock), .O(amb_k[1])
	);
	wire [2:0] amb_can_m;
	wire [23:0] amb_can_b;
	genvar gi_ac;
	generate
		for (gi_ac = 0; gi_ac < 3; gi_ac = gi_ac + 1) begin : g_ac_mid
			(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'hD)) u_ac_m (.I0(req_valid_r), .I1(req_ready), .O(amb_can_m[gi_ac]));
		end
		for (gi_ac = 0; gi_ac < 24; gi_ac = gi_ac + 1) begin : g_ac_buf
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_ac_b (.I0(amb_can_m[gi_ac >> 3]), .O(amb_can_b[gi_ac]));
		end
	endgenerate
	wire amb_can = amb_can_b[22];
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			amb_lock <= 1'b0;
			amb_lock_k <= 2'd0;
		end else if (|s_i_req_valid) begin
			if (amb_can_b[21])
				amb_lock <= 1'b0;
			else if (!amb_lock) begin
				amb_lock <= 1'b1;
				amb_lock_k <= amb_pick;
			end
		end
	end
	wire [2:0] amb_k0_m, amb_k1_m;
	wire [36:0] amb_k0_b, amb_k1_b;
	genvar gi_ak;
	generate
		for (gi_ak = 0; gi_ak < 3; gi_ak = gi_ak + 1) begin : g_amb_k_mid
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_akm0 (.I0(amb_k[0]), .O(amb_k0_m[gi_ak]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_akm1 (.I0(amb_k[1]), .O(amb_k1_m[gi_ak]));
		end
		for (gi_ak = 0; gi_ak < 37; gi_ak = gi_ak + 1) begin : g_amb_k_buf
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_ak0 (.I0(amb_k0_m[gi_ak / 13]), .O(amb_k0_b[gi_ak]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_ak1 (.I0(amb_k1_m[gi_ak / 13]), .O(amb_k1_b[gi_ak]));
		end
	endgenerate
	wire amb_req_write = amb_k1_b[36] ?
		(amb_k0_b[36] ? s_i_req_write[3] : s_i_req_write[2]) :
		(amb_k0_b[36] ? s_i_req_write[1] : s_i_req_write[0]);
	wire [SLA_W-1:0] amb_req_line;
	assign amb_req_line[15:0] = amb_k1_b[34] ?
		(amb_k0_b[34] ? s_i_req_line[3*SLA_W +: 16] : s_i_req_line[2*SLA_W +: 16]) :
		(amb_k0_b[34] ? s_i_req_line[1*SLA_W +: 16] : s_i_req_line[0*SLA_W +: 16]);
	assign amb_req_line[SLA_W-1:16] = amb_k1_b[35] ?
		(amb_k0_b[35] ? s_i_req_line[3*SLA_W + 16 +: (SLA_W-16)] : s_i_req_line[2*SLA_W + 16 +: (SLA_W-16)]) :
		(amb_k0_b[35] ? s_i_req_line[1*SLA_W + 16 +: (SLA_W-16)] : s_i_req_line[0*SLA_W + 16 +: (SLA_W-16)]);
	wire [LINE_BYTES-1:0] amb_req_be;
	assign amb_req_be[15:0] = amb_k1_b[32] ?
		(amb_k0_b[32] ? s_i_req_be[3*LINE_BYTES +: 16] : s_i_req_be[2*LINE_BYTES +: 16]) :
		(amb_k0_b[32] ? s_i_req_be[1*LINE_BYTES +: 16] : s_i_req_be[0*LINE_BYTES +: 16]);
	assign amb_req_be[LINE_BYTES-1:16] = amb_k1_b[33] ?
		(amb_k0_b[33] ? s_i_req_be[3*LINE_BYTES + 16 +: (LINE_BYTES-16)] : s_i_req_be[2*LINE_BYTES + 16 +: (LINE_BYTES-16)]) :
		(amb_k0_b[33] ? s_i_req_be[1*LINE_BYTES + 16 +: (LINE_BYTES-16)] : s_i_req_be[0*LINE_BYTES + 16 +: (LINE_BYTES-16)]);
	wire [SLB-1:0] amb_req_wdata;
	genvar gi_aw;
	generate
		for (gi_aw = 0; gi_aw < LINE_BYTES; gi_aw = gi_aw + 1) begin : g_amb_wdata
			assign amb_req_wdata[gi_aw*8 +: 8] = amb_k1_b[gi_aw & 31] ?
				(amb_k0_b[gi_aw & 31] ? s_i_req_wdata[3*SLB + gi_aw*8 +: 8] : s_i_req_wdata[2*SLB + gi_aw*8 +: 8]) :
				(amb_k0_b[gi_aw & 31] ? s_i_req_wdata[1*SLB + gi_aw*8 +: 8] : s_i_req_wdata[0*SLB + gi_aw*8 +: 8]);
		end
	endgenerate
	wire [5:0] amb_tag_low = amb_k1_b[36] ?
		(amb_k0_b[36] ? s_i_req_tag[3*8 +: 6] : s_i_req_tag[2*8 +: 6]) :
		(amb_k0_b[36] ? s_i_req_tag[1*8 +: 6] : s_i_req_tag[0*8 +: 6]);
	wire [7:0] amb_req_tag = {amb_k1_b[36], amb_k0_b[36], amb_tag_low};

	reg req_valid_r;
	(* extract_reset = "no" *) reg req_write_r;
	(* extract_reset = "no" *) reg [SLA_W-1:0] req_line_r;
	(* extract_reset = "no" *) reg [LINE_BYTES-1:0] req_be_r;
	(* extract_reset = "no" *) reg [SLB-1:0] req_wdata_r;
	(* extract_reset = "no" *) reg [7:0] req_tag_r;
	genvar gi_rw;
	generate
		for (gi_rw = 0; gi_rw < 16; gi_rw = gi_rw + 1) begin : g_req_wdata_ce
			always @(posedge clk or posedge cp_rst_high) begin
				if (cp_rst_high)
					req_wdata_r[gi_rw*16 +: 16] <= 16'd0;
				else if (amb_can_b[gi_rw])
					req_wdata_r[gi_rw*16 +: 16] <= amb_req_wdata[gi_rw*16 +: 16];
			end
		end
	endgenerate
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			req_valid_r <= 1'b0;
			req_write_r <= 1'b0;
			req_tag_r   <= 8'd0;
		end else if (amb_can_b[20]) begin
			req_valid_r <= |s_i_req_valid;
			req_write_r <= amb_req_write;
			req_tag_r   <= amb_req_tag;
		end
	end
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high)
			req_line_r[15:0] <= 16'd0;
		else if (amb_can_b[18])
			req_line_r[15:0] <= amb_req_line[15:0];
	end
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high)
			req_line_r[SLA_W-1:16] <= {(SLA_W-16){1'b0}};
		else if (amb_can_b[19])
			req_line_r[SLA_W-1:16] <= amb_req_line[SLA_W-1:16];
	end
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high)
			req_be_r[15:0] <= 16'd0;
		else if (amb_can_b[16])
			req_be_r[15:0] <= amb_req_be[15:0];
	end
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high)
			req_be_r[LINE_BYTES-1:16] <= {(LINE_BYTES-16){1'b0}};
		else if (amb_can_b[17])
			req_be_r[LINE_BYTES-1:16] <= amb_req_be[LINE_BYTES-1:16];
	end
	assign req_valid = req_valid_r;
	assign req_write = req_write_r;
	assign req_line  = req_line_r;
	assign req_be    = req_be_r;
	assign req_wdata = req_wdata_r;
	assign req_tag   = req_tag_r;
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h1F00)) u_rdy0 (
		.I0(amb_lock_k[0]), .I1(amb_lock_k[1]), .I2(amb_lock), .I3(amb_can), .O(s_i_req_ready[0])
	);
	wire rdy1_lut;
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'h202F_0000)) u_rdy1 (
		.I0(amb_lock_k[0]), .I1(amb_lock_k[1]), .I2(amb_lock), .I3(s_i_req_valid[0]), .I4(amb_can), .O(rdy1_lut)
	);
	assign s_i_req_ready[1] = rdy1_lut && s_i_req_valid[1];
	assign s_i_req_ready[2] = amb_can && ({amb_k1_b[20], amb_k0_b[20]} == 2'd2) && s_i_req_valid[2];
	assign s_i_req_ready[3] = amb_can && ({amb_k1_b[20], amb_k0_b[20]} == 2'd3) && s_i_req_valid[3];
	wire rsp_tag_hi_z;
	(* DONT_TOUCH = "TRUE" *) LUT6 #(.INIT(64'h0000000000000001)) u_rthz (
		.I0(rsp_tag[2]), .I1(rsp_tag[3]), .I2(rsp_tag[4]),
		.I3(rsp_tag[5]), .I4(rsp_tag[6]), .I5(rsp_tag[7]),
		.O(rsp_tag_hi_z)
	);
	assign s_i_rsp_valid[0] = rsp_valid && rsp_tag_hi_z;
	assign s_i_rsp_valid[1] = rsp_valid && (rsp_tag[7:6] == 2'd1);
	assign s_i_rsp_valid[2] = rsp_valid && (rsp_tag[7:6] == 2'd2);
	assign s_i_rsp_valid[3] = rsp_valid && (rsp_tag[7:6] == 2'd3);
	assign s_i_rsp_write = rsp_write;
	assign s_i_rsp_tag = {2'b00, rsp_tag[5:0]};
	assign s_i_rsp_rdata = rsp_rdata;
	assign s_i_rsp_error = rsp_error;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg amb_lock;
	reg [1:0] amb_lock_k;
	wire [1:0] amb_pick = s_i_req_valid[0] ? 2'd0 :
		s_i_req_valid[1] ? 2'd1 :
		s_i_req_valid[2] ? 2'd2 : 2'd3;
	wire [1:0] amb_k;
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFF00_4545)) u_amb_k0 (
		.I0(s_i_req_valid[0]), .I1(s_i_req_valid[1]), .I2(s_i_req_valid[2]),
		.I3(amb_lock_k[0]), .I4(amb_lock), .O(amb_k[0])
	);
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'hF011)) u_amb_k1 (
		.I0(s_i_req_valid[0]), .I1(s_i_req_valid[1]),
		.I2(amb_lock_k[1]), .I3(amb_lock), .O(amb_k[1])
	);
	wire [2:0] amb_can_m;
	wire [23:0] amb_can_b;
	genvar gi_ac;
	generate
		for (gi_ac = 0; gi_ac < 3; gi_ac = gi_ac + 1) begin : g_ac_mid
			(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'hD)) u_ac_m (.I0(req_valid_r), .I1(req_ready), .O(amb_can_m[gi_ac]));
		end
		for (gi_ac = 0; gi_ac < 24; gi_ac = gi_ac + 1) begin : g_ac_buf
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_ac_b (.I0(amb_can_m[gi_ac >> 3]), .O(amb_can_b[gi_ac]));
		end
	endgenerate
	wire amb_can = amb_can_b[22];
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			amb_lock <= 1'b0;
			amb_lock_k <= 2'd0;
		end else if (|s_i_req_valid) begin
			if (amb_can_b[21])
				amb_lock <= 1'b0;
			else if (!amb_lock) begin
				amb_lock <= 1'b1;
				amb_lock_k <= amb_pick;
			end
		end
	end
	wire [2:0] amb_k0_m, amb_k1_m;
	wire [36:0] amb_k0_b, amb_k1_b;
	genvar gi_ak;
	generate
		for (gi_ak = 0; gi_ak < 3; gi_ak = gi_ak + 1) begin : g_amb_k_mid
			assign amb_k0_m[gi_ak] = amb_k[0];
			assign amb_k1_m[gi_ak] = amb_k[1];
		end
		for (gi_ak = 0; gi_ak < 37; gi_ak = gi_ak + 1) begin : g_amb_k_buf
			assign amb_k0_b[gi_ak] = amb_k0_m[gi_ak / 13];
			assign amb_k1_b[gi_ak] = amb_k1_m[gi_ak / 13];
		end
	endgenerate
	wire amb_req_write = amb_k1_b[36] ?
		(amb_k0_b[36] ? s_i_req_write[3] : s_i_req_write[2]) :
		(amb_k0_b[36] ? s_i_req_write[1] : s_i_req_write[0]);
	wire [SLA_W-1:0] amb_req_line;
	assign amb_req_line[15:0] = amb_k1_b[34] ?
		(amb_k0_b[34] ? s_i_req_line[3*SLA_W +: 16] : s_i_req_line[2*SLA_W +: 16]) :
		(amb_k0_b[34] ? s_i_req_line[1*SLA_W +: 16] : s_i_req_line[0*SLA_W +: 16]);
	assign amb_req_line[SLA_W-1:16] = amb_k1_b[35] ?
		(amb_k0_b[35] ? s_i_req_line[3*SLA_W + 16 +: (SLA_W-16)] : s_i_req_line[2*SLA_W + 16 +: (SLA_W-16)]) :
		(amb_k0_b[35] ? s_i_req_line[1*SLA_W + 16 +: (SLA_W-16)] : s_i_req_line[0*SLA_W + 16 +: (SLA_W-16)]);
	wire [LINE_BYTES-1:0] amb_req_be;
	assign amb_req_be[15:0] = amb_k1_b[32] ?
		(amb_k0_b[32] ? s_i_req_be[3*LINE_BYTES +: 16] : s_i_req_be[2*LINE_BYTES +: 16]) :
		(amb_k0_b[32] ? s_i_req_be[1*LINE_BYTES +: 16] : s_i_req_be[0*LINE_BYTES +: 16]);
	assign amb_req_be[LINE_BYTES-1:16] = amb_k1_b[33] ?
		(amb_k0_b[33] ? s_i_req_be[3*LINE_BYTES + 16 +: (LINE_BYTES-16)] : s_i_req_be[2*LINE_BYTES + 16 +: (LINE_BYTES-16)]) :
		(amb_k0_b[33] ? s_i_req_be[1*LINE_BYTES + 16 +: (LINE_BYTES-16)] : s_i_req_be[0*LINE_BYTES + 16 +: (LINE_BYTES-16)]);
	wire [SLB-1:0] amb_req_wdata;
	genvar gi_aw;
	generate
		for (gi_aw = 0; gi_aw < LINE_BYTES; gi_aw = gi_aw + 1) begin : g_amb_wdata
			assign amb_req_wdata[gi_aw*8 +: 8] = amb_k1_b[gi_aw & 31] ?
				(amb_k0_b[gi_aw & 31] ? s_i_req_wdata[3*SLB + gi_aw*8 +: 8] : s_i_req_wdata[2*SLB + gi_aw*8 +: 8]) :
				(amb_k0_b[gi_aw & 31] ? s_i_req_wdata[1*SLB + gi_aw*8 +: 8] : s_i_req_wdata[0*SLB + gi_aw*8 +: 8]);
		end
	endgenerate
	wire [5:0] amb_tag_low = amb_k1_b[36] ?
		(amb_k0_b[36] ? s_i_req_tag[3*8 +: 6] : s_i_req_tag[2*8 +: 6]) :
		(amb_k0_b[36] ? s_i_req_tag[1*8 +: 6] : s_i_req_tag[0*8 +: 6]);
	wire [7:0] amb_req_tag = {amb_k1_b[36], amb_k0_b[36], amb_tag_low};

	reg req_valid_r;
	(* extract_reset = "no" *) reg req_write_r;
	(* extract_reset = "no" *) reg [SLA_W-1:0] req_line_r;
	(* extract_reset = "no" *) reg [LINE_BYTES-1:0] req_be_r;
	(* extract_reset = "no" *) reg [SLB-1:0] req_wdata_r;
	(* extract_reset = "no" *) reg [7:0] req_tag_r;
	genvar gi_rw;
	generate
		for (gi_rw = 0; gi_rw < 16; gi_rw = gi_rw + 1) begin : g_req_wdata_ce
			always @(posedge clk or posedge cp_rst_high) begin
				if (cp_rst_high)
					req_wdata_r[gi_rw*16 +: 16] <= 16'd0;
				else if (amb_can_b[gi_rw])
					req_wdata_r[gi_rw*16 +: 16] <= amb_req_wdata[gi_rw*16 +: 16];
			end
		end
	endgenerate
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			req_valid_r <= 1'b0;
			req_write_r <= 1'b0;
			req_tag_r   <= 8'd0;
		end else if (amb_can_b[20]) begin
			req_valid_r <= |s_i_req_valid;
			req_write_r <= amb_req_write;
			req_tag_r   <= amb_req_tag;
		end
	end
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high)
			req_line_r[15:0] <= 16'd0;
		else if (amb_can_b[18])
			req_line_r[15:0] <= amb_req_line[15:0];
	end
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high)
			req_line_r[SLA_W-1:16] <= {(SLA_W-16){1'b0}};
		else if (amb_can_b[19])
			req_line_r[SLA_W-1:16] <= amb_req_line[SLA_W-1:16];
	end
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high)
			req_be_r[15:0] <= 16'd0;
		else if (amb_can_b[16])
			req_be_r[15:0] <= amb_req_be[15:0];
	end
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high)
			req_be_r[LINE_BYTES-1:16] <= {(LINE_BYTES-16){1'b0}};
		else if (amb_can_b[17])
			req_be_r[LINE_BYTES-1:16] <= amb_req_be[LINE_BYTES-1:16];
	end
	assign req_valid = req_valid_r;
	assign req_write = req_write_r;
	assign req_line  = req_line_r;
	assign req_be    = req_be_r;
	assign req_wdata = req_wdata_r;
	assign req_tag   = req_tag_r;
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h1F00)) u_rdy0 (
		.I0(amb_lock_k[0]), .I1(amb_lock_k[1]), .I2(amb_lock), .I3(amb_can), .O(s_i_req_ready[0])
	);
	wire rdy1_lut;
	(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'h202F_0000)) u_rdy1 (
		.I0(amb_lock_k[0]), .I1(amb_lock_k[1]), .I2(amb_lock), .I3(s_i_req_valid[0]), .I4(amb_can), .O(rdy1_lut)
	);
	assign s_i_req_ready[1] = rdy1_lut && s_i_req_valid[1];
	assign s_i_req_ready[2] = amb_can && ({amb_k1_b[20], amb_k0_b[20]} == 2'd2) && s_i_req_valid[2];
	assign s_i_req_ready[3] = amb_can && ({amb_k1_b[20], amb_k0_b[20]} == 2'd3) && s_i_req_valid[3];
	wire rsp_tag_hi_z;
	(* DONT_TOUCH = "TRUE" *) LUT6 #(.INIT(64'h0000000000000001)) u_rthz (
		.I0(rsp_tag[2]), .I1(rsp_tag[3]), .I2(rsp_tag[4]),
		.I3(rsp_tag[5]), .I4(rsp_tag[6]), .I5(rsp_tag[7]),
		.O(rsp_tag_hi_z)
	);
	assign s_i_rsp_valid[0] = rsp_valid && rsp_tag_hi_z;
	assign s_i_rsp_valid[1] = rsp_valid && (rsp_tag[7:6] == 2'd1);
	assign s_i_rsp_valid[2] = rsp_valid && (rsp_tag[7:6] == 2'd2);
	assign s_i_rsp_valid[3] = rsp_valid && (rsp_tag[7:6] == 2'd3);
	assign s_i_rsp_write = rsp_write;
	assign s_i_rsp_tag = {2'b00, rsp_tag[5:0]};
	assign s_i_rsp_rdata = rsp_rdata;
	assign s_i_rsp_error = rsp_error;
`elsif SYNTH_ASIC
	localparam integer AMB_PW = 1 + SLA_W + LINE_BYTES + SLB + 8;
	localparam integer AMB_SL_W = 6;
	localparam integer AMB_NSL = (AMB_PW + AMB_SL_W - 1) / AMB_SL_W;
	localparam integer AMB_GRP_SZ = 2;
	localparam integer AMB_NGRP = (AMB_NSL + AMB_GRP_SZ - 1) / AMB_GRP_SZ;
	localparam integer AMB_TOP_SZ = 4;
	localparam integer AMB_NTOP = (AMB_NGRP + AMB_TOP_SZ - 1) / AMB_TOP_SZ;

	wire [4*AMB_PW-1:0] amb_in_d;
	genvar gm_a;
	generate
		for (gm_a = 0; gm_a < 4; gm_a = gm_a + 1) begin : g_amb_pack
			localparam [1:0] GM_A_ID = gm_a;
			assign amb_in_d[gm_a*AMB_PW +: AMB_PW] = {
				s_i_req_write[gm_a],
				s_i_req_line[gm_a*SLA_W +: SLA_W],
				s_i_req_be[gm_a*LINE_BYTES +: LINE_BYTES],
				s_i_req_wdata[gm_a*SLB +: SLB],
				GM_A_ID,
				s_i_req_tag[gm_a*8 +: 6]
			};
		end
	endgenerate
	wire unused_amb_tag = &{1'b0,
		s_i_req_tag[7:6], s_i_req_tag[15:14], s_i_req_tag[23:22], s_i_req_tag[31:30]};

	wire amb_any = |s_i_req_valid;
	wire [1:0] amb_pick = {
		!s_i_req_valid[0] && !s_i_req_valid[1] && (s_i_req_valid[2] || s_i_req_valid[3]),
		(!s_i_req_valid[0] && s_i_req_valid[1]) ||
			(!s_i_req_valid[0] && !s_i_req_valid[1] && !s_i_req_valid[2] && s_i_req_valid[3])
	};

	(* keep = "true", equivalent_register_removal = "no" *) reg amb_lock_c, amb_lk0_c, amb_lk1_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg amb_out_v_c, amb_skid_v_c, amb_in_rdy_c;
	wire amb_c_inv = amb_lock_c || amb_any;
	wire [1:0] amb_c_k = amb_lock_c ? {amb_lk1_c, amb_lk0_c} : amb_pick;
	wire amb_c_skid_rdy = req_ready && amb_skid_v_c;
	wire amb_c_pass_ok  = req_ready || !amb_out_v_c;
	wire amb_c_in_rdy   = amb_c_inv && amb_in_rdy_c;
	wire amb_c_set_skid = !amb_skid_v_c && !amb_c_pass_ok && amb_c_in_rdy;

	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			amb_lock_c   <= 1'b0;
			amb_lk0_c    <= 1'b0;
			amb_lk1_c    <= 1'b0;
			amb_out_v_c  <= 1'b0;
			amb_skid_v_c <= 1'b0;
			amb_in_rdy_c <= 1'b1;
		end else begin
			amb_lock_c <= amb_c_inv && !amb_in_rdy_c;
			amb_lk0_c  <= amb_c_k[0];
			amb_lk1_c  <= amb_c_k[1];
			if (amb_c_skid_rdy) begin
				amb_out_v_c  <= 1'b1;
				amb_skid_v_c <= 1'b0;
				amb_in_rdy_c <= 1'b1;
			end else if (!amb_skid_v_c && amb_c_pass_ok) begin
				amb_out_v_c  <= amb_c_in_rdy;
			end else if (amb_c_set_skid) begin
				amb_skid_v_c <= 1'b1;
				amb_in_rdy_c <= 1'b0;
			end
		end
	end

	assign req_valid = amb_out_v_c;
	genvar gm_r;
	generate
		for (gm_r = 0; gm_r < 4; gm_r = gm_r + 1) begin : g_amb_rdy
			localparam [1:0] GM_R_ID = gm_r;
			assign s_i_req_ready[gm_r] = amb_c_in_rdy && (amb_c_k == GM_R_ID);
		end
	endgenerate

	(* keep = "true", equivalent_register_removal = "no" *) reg [AMB_NTOP-1:0] amb_lock_t, amb_lk0_t, amb_lk1_t;
	(* keep = "true", equivalent_register_removal = "no" *) reg [AMB_NTOP-1:0] amb_out_v_t, amb_skid_v_t, amb_in_rdy_t;
	wire [AMB_NTOP-1:0] amb_t_inv, amb_t_k0, amb_t_k1;
	wire [AMB_NTOP-1:0] amb_t_skid_rdy, amb_t_pass_ok, amb_t_in_rdy, amb_t_set_skid, amb_t_next_lock;

	(* keep = "true", equivalent_register_removal = "no" *) reg [AMB_NGRP-1:0] amb_out_v_g, amb_skid_v_g, amb_in_rdy_g;
	wire [AMB_NGRP-1:0] amb_g_skid_rdy, amb_g_pass_ok, amb_g_in_rdy, amb_g_set_skid;

	(* keep = "true", equivalent_register_removal = "no" *) reg [AMB_NSL-1:0] amb_lock_sl, amb_lk0_sl, amb_lk1_sl, amb_skid_v_sl;
	reg [AMB_PW-1:0] amb_out_d_r, amb_skid_d_r;

	genvar gt_a, gg_a, gs_a;
	generate
		for (gt_a = 0; gt_a < AMB_NTOP; gt_a = gt_a + 1) begin : g_amb_top
			assign amb_t_inv[gt_a]       = amb_lock_t[gt_a] || amb_any;
			assign amb_t_k0[gt_a]        = amb_lock_t[gt_a] ? amb_lk0_t[gt_a] : amb_pick[0];
			assign amb_t_k1[gt_a]        = amb_lock_t[gt_a] ? amb_lk1_t[gt_a] : amb_pick[1];
			assign amb_t_skid_rdy[gt_a]  = req_ready && amb_skid_v_t[gt_a];
			assign amb_t_pass_ok[gt_a]   = req_ready || !amb_out_v_t[gt_a];
			assign amb_t_in_rdy[gt_a]    = amb_t_inv[gt_a] && amb_in_rdy_t[gt_a];
			assign amb_t_set_skid[gt_a]  = !amb_skid_v_t[gt_a] && !amb_t_pass_ok[gt_a] && amb_t_in_rdy[gt_a];
			assign amb_t_next_lock[gt_a] = amb_t_inv[gt_a] && !amb_in_rdy_t[gt_a];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					amb_lock_t[gt_a]   <= 1'b0;
					amb_lk0_t[gt_a]    <= 1'b0;
					amb_lk1_t[gt_a]    <= 1'b0;
					amb_out_v_t[gt_a]  <= 1'b0;
					amb_skid_v_t[gt_a] <= 1'b0;
					amb_in_rdy_t[gt_a] <= 1'b1;
				end else begin
					amb_lock_t[gt_a] <= amb_t_next_lock[gt_a];
					amb_lk0_t[gt_a]  <= amb_t_k0[gt_a];
					amb_lk1_t[gt_a]  <= amb_t_k1[gt_a];
					if (amb_t_skid_rdy[gt_a]) begin
						amb_out_v_t[gt_a]  <= 1'b1;
						amb_skid_v_t[gt_a] <= 1'b0;
						amb_in_rdy_t[gt_a] <= 1'b1;
					end else if (!amb_skid_v_t[gt_a] && amb_t_pass_ok[gt_a]) begin
						amb_out_v_t[gt_a]  <= amb_t_in_rdy[gt_a];
					end else if (amb_t_set_skid[gt_a]) begin
						amb_skid_v_t[gt_a] <= 1'b1;
						amb_in_rdy_t[gt_a] <= 1'b0;
					end
				end
			end
		end

		for (gg_a = 0; gg_a < AMB_NGRP; gg_a = gg_a + 1) begin : g_amb_grp
			localparam integer GT = gg_a / AMB_TOP_SZ;
			assign amb_g_skid_rdy[gg_a] = amb_t_skid_rdy[GT] && amb_skid_v_g[gg_a];
			assign amb_g_pass_ok[gg_a]  = amb_t_pass_ok[GT] || !amb_out_v_g[gg_a];
			assign amb_g_in_rdy[gg_a]   = amb_t_in_rdy[GT] && amb_in_rdy_g[gg_a];
			assign amb_g_set_skid[gg_a] = !amb_skid_v_g[gg_a] && !amb_g_pass_ok[gg_a] && amb_g_in_rdy[gg_a];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					amb_out_v_g[gg_a]  <= 1'b0;
					amb_skid_v_g[gg_a] <= 1'b0;
					amb_in_rdy_g[gg_a] <= 1'b1;
				end else begin
					if (amb_g_skid_rdy[gg_a]) begin
						amb_out_v_g[gg_a]  <= 1'b1;
						amb_skid_v_g[gg_a] <= 1'b0;
						amb_in_rdy_g[gg_a] <= 1'b1;
					end else if (!amb_skid_v_g[gg_a] && amb_g_pass_ok[gg_a]) begin
						amb_out_v_g[gg_a]  <= amb_g_in_rdy[gg_a];
					end else if (amb_g_set_skid[gg_a]) begin
						amb_skid_v_g[gg_a] <= 1'b1;
						amb_in_rdy_g[gg_a] <= 1'b0;
					end
				end
			end
		end

		for (gs_a = 0; gs_a < AMB_NSL; gs_a = gs_a + 1) begin : g_amb_sl
			localparam integer GG = gs_a / AMB_GRP_SZ;
			localparam integer GT = GG / AMB_TOP_SZ;
			localparam integer LO = gs_a * AMB_SL_W;
			localparam integer HI = ((gs_a + 1) * AMB_SL_W > AMB_PW) ? (AMB_PW - 1) : ((gs_a + 1) * AMB_SL_W - 1);
			localparam integer SW = HI - LO + 1;

			wire [1:0] k_sl = amb_lock_sl[gs_a] ?
				{amb_lk1_sl[gs_a], amb_lk0_sl[gs_a]} : {amb_t_k1[GT], amb_t_k0[GT]};
			wire [SW-1:0] d0_sl = amb_in_d[0*AMB_PW + LO +: SW];
			wire [SW-1:0] d1_sl = amb_in_d[1*AMB_PW + LO +: SW];
			wire [SW-1:0] d2_sl = amb_in_d[2*AMB_PW + LO +: SW];
			wire [SW-1:0] d3_sl = amb_in_d[3*AMB_PW + LO +: SW];
			wire [SW-1:0] mux_lo = k_sl[0] ? d1_sl : d0_sl;
			wire [SW-1:0] mux_hi = k_sl[0] ? d3_sl : d2_sl;
			wire [SW-1:0] sel_sl = k_sl[1] ? mux_hi : mux_lo;

			wire load_out_sl  = (amb_g_skid_rdy[GG] && amb_skid_v_sl[gs_a]) ||
				(!amb_skid_v_sl[gs_a] && amb_g_in_rdy[GG] && amb_g_pass_ok[GG]);
			wire load_skid_sl = !amb_skid_v_sl[gs_a] && amb_g_set_skid[GG];
			wire [SW-1:0] next_out_sl = amb_skid_v_sl[gs_a] ? amb_skid_d_r[LO +: SW] : sel_sl;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					amb_lock_sl[gs_a]       <= 1'b0;
					amb_lk0_sl[gs_a]        <= 1'b0;
					amb_lk1_sl[gs_a]        <= 1'b0;
					amb_skid_v_sl[gs_a]     <= 1'b0;
					amb_out_d_r[LO +: SW]   <= {SW{1'b0}};
					amb_skid_d_r[LO +: SW]  <= {SW{1'b0}};
				end else begin
					amb_lock_sl[gs_a] <= amb_t_next_lock[GT];
					amb_lk0_sl[gs_a]  <= k_sl[0];
					amb_lk1_sl[gs_a]  <= k_sl[1];
					if (amb_g_skid_rdy[GG])
						amb_skid_v_sl[gs_a] <= 1'b0;
					else if (amb_g_set_skid[GG])
						amb_skid_v_sl[gs_a] <= 1'b1;
					if (load_out_sl)
						amb_out_d_r[LO +: SW] <= next_out_sl;
					if (load_skid_sl)
						amb_skid_d_r[LO +: SW] <= sel_sl;
				end
			end
		end
	endgenerate

	assign {req_write, req_line, req_be, req_wdata, req_tag} = amb_out_d_r;

	assign s_i_rsp_valid[0] = rsp_valid && (rsp_tag[7:6] == 2'd0);
	assign s_i_rsp_valid[1] = rsp_valid && (rsp_tag[7:6] == 2'd1);
	assign s_i_rsp_valid[2] = rsp_valid && (rsp_tag[7:6] == 2'd2);
	assign s_i_rsp_valid[3] = rsp_valid && (rsp_tag[7:6] == 2'd3);
	assign s_i_rsp_write    = rsp_write;
	assign s_i_rsp_tag      = {2'b00, rsp_tag[5:0]};
	assign s_i_rsp_rdata    = rsp_rdata;
	assign s_i_rsp_error    = rsp_error;
`else
	wire amb_req_valid, amb_req_ready, amb_req_write;
	wire [SLA_W-1:0] amb_req_line;
	wire [LINE_BYTES-1:0] amb_req_be;
	wire [SLB-1:0] amb_req_wdata;
	wire [7:0] amb_req_tag;

	am_amb_mux #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .N(4), .ID_W(2)
	) u_amb (
		.clk(clk), .rst_n(rst_n),
		.i_req_valid(s_i_req_valid), .i_req_ready(s_i_req_ready),
		.i_req_write(s_i_req_write), .i_req_line(s_i_req_line), .i_req_be(s_i_req_be),
		.i_req_wdata(s_i_req_wdata), .i_req_tag(s_i_req_tag),
		.i_rsp_valid(s_i_rsp_valid), .i_rsp_write(s_i_rsp_write), .i_rsp_tag(s_i_rsp_tag),
		.i_rsp_rdata(s_i_rsp_rdata), .i_rsp_error(s_i_rsp_error),
		.o_req_valid(amb_req_valid), .o_req_ready(amb_req_ready), .o_req_write(amb_req_write),
		.o_req_line(amb_req_line), .o_req_be(amb_req_be), .o_req_wdata(amb_req_wdata),
		.o_req_tag(amb_req_tag),
		.o_rsp_valid(rsp_valid), .o_rsp_write(rsp_write), .o_rsp_tag(rsp_tag),
		.o_rsp_rdata(rsp_rdata), .o_rsp_error(rsp_error)
	);

	am_skid #(.WIDTH(1 + SLA_W + LINE_BYTES + SLB + 8)) u_amb_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(amb_req_valid), .in_ready(amb_req_ready),
		.in_data({amb_req_write, amb_req_line, amb_req_be, amb_req_wdata, amb_req_tag}),
		.out_valid(req_valid), .out_ready(req_ready),
		.out_data({req_write, req_line, req_be, req_wdata, req_tag})
	);
`endif

	/* Only the fence unit's (requester 1) requests carry the protection side band. */
	wire s_f_req_chk;
	wire [5:0] s_f_req_slot;
	wire s_pick_f = req_tag[7:6] == 2'd1;
	assign req_chk = s_pick_f && s_f_req_chk;
	assign req_slot = s_pick_f ? s_f_req_slot : 6'd0;

	/* The MC holds the blocks' new requests; its client 0 (this) is exempt. */
	assign mc_quiesce = s_quiesce;

	/* The ring. */
	wire s_n_valid, s_n_ready, s_n_last;
	wire [31:0] s_n_data;
	wire [1:0] s_queue_id;
	wire s_preempt_ev;
	wire s_dma_req_valid, s_dma_empty, s_dma_busy;
	wire [31:0] s_dma_src_base, s_dma_dst_base, s_dma_src_row_stride, s_dma_dst_row_stride;
	wire [31:0] s_dma_src_slice_stride, s_dma_dst_slice_stride;
	wire [15:0] s_dma_copy_w, s_dma_copy_h, s_dma_copy_d;

	wire s_n_valid_raw, s_n_ready_raw;
	wire [31:0] s_n_data_raw;

	wire [7:0] s_ring_v_tag;
	assign v_tag = (v_hdr[7:0] != 8'd0) ? {3'd0, active_slot_5} : s_ring_v_tag;
	atg_cp_ring #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.CLASS_V(HAS_CPU != 0),
		.GHCI_ONLY(1),
		.HAS_SECONDARY_RING(HAS_SECONDARY_RING),
`ifdef SYNTH_ASIC
		.HAS_HCR_REP(1)
`else
		.HAS_HCR_REP(0)
`endif
	) u_ring (
		.clk(clk), .rst_n(rst_n), .core_rst_n(s_core_rst_n),
		.hcr_we(hcr_we_ring), .hcr_widx(hcr_widx_ring), .hcr_wdata(reg_wdata_ring),
		.hcr_wmask(hcr_wmask_ring), .hcr_ridx(hcr_ridx_ring),
`ifdef SYNTH_ASIC
		.hcr_ridx_rep(s_hcr_ridx_ring_rep),
`else
		.hcr_ridx_rep(60'd0),
`endif
		.hcr_rdata(s_ring_rdata),
		.run(s_run), .halt(s_halt), .step(s_step), .open(open_ring),
		.n_valid(s_n_valid_raw), .n_ready(s_n_ready_raw), .n_data(s_n_data_raw), .n_last(s_n_last),
		.v_valid(v_valid), .v_addr(v_addr), .v_addr_hi(v_addr_hi), .v_dwords(v_dwords), .v_tag(s_ring_v_tag),
		.v_hdr(v_hdr), .v_done(v_done),
		.dma_req_valid(s_dma_req_valid), .dma_req_ready(1'b1),
		.dma_src_base(s_dma_src_base), .dma_dst_base(s_dma_dst_base),
		.dma_src_row_stride(s_dma_src_row_stride), .dma_dst_row_stride(s_dma_dst_row_stride),
		.dma_src_slice_stride(s_dma_src_slice_stride), .dma_dst_slice_stride(s_dma_dst_slice_stride),
		.dma_copy_w(s_dma_copy_w), .dma_copy_h(s_dma_copy_h), .dma_copy_d(s_dma_copy_d),
		.dma_done(1'b0), .dma_empty(s_dma_empty), .dma_busy(s_dma_busy),
		.empty(s_ring_empty), .retire(s_retire), .busy(s_ring_busy),
		.queue_id(s_queue_id), .preempt_ev(s_preempt_ev),
		.fault(s_ring_fault), .fault_rep(s_ring_fault_rep), .fault_kind(s_ring_fault_kind), .fault_addr(s_ring_fault_addr), .fault_addr_hi(s_ring_fault_addr_hi),
		.fault_tag(s_ring_fault_tag),
		.req_valid(s_i_req_valid[0]), .req_ready(s_i_req_ready[0]),
		.req_write(s_i_req_write[0]), .req_line(s_i_req_line[0*SLA_W +: SLA_W]),
		.req_be(s_i_req_be[0*LINE_BYTES +: LINE_BYTES]),
		.req_wdata(s_i_req_wdata[0*SLB +: SLB]), .req_tag(s_i_req_tag[0*8 +: 8]),
		.rsp_valid(s_i_rsp_valid[0]), .rsp_write(s_i_rsp_write), .rsp_tag(s_i_rsp_tag),
		.rsp_rdata(s_i_rsp_rdata), .rsp_error(rsp_err_b[0])
	);

`ifdef SYNTH_KINTEX7
	reg        rs_in_ready, rs_out_valid, rs_skid_valid;
	(* max_fanout = 16, extract_reset = "no" *) reg [31:0] rs_out_data, rs_skid_data;
	wire [1:0] rs_load_out_b, rs_load_skid_b, rs_skid_sel_b;
	wire rs_load_skid_raw = s_n_valid_raw && rs_in_ready;
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'hF8CC)) u_rslo0 (
		.I0(rs_out_valid), .I1(s_n_ready), .I2(s_n_valid_raw), .I3(rs_skid_valid), .O(rs_load_out_b[0])
	);
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'hF8CC)) u_rslo1 (
		.I0(rs_out_valid), .I1(s_n_ready), .I2(s_n_valid_raw), .I3(rs_skid_valid), .O(rs_load_out_b[1])
	);
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_rsls0 (.I0(rs_load_skid_raw), .O(rs_load_skid_b[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_rsls1 (.I0(rs_load_skid_raw), .O(rs_load_skid_b[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_rsss0 (.I0(rs_skid_valid),    .O(rs_skid_sel_b[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_rsss1 (.I0(rs_skid_valid),    .O(rs_skid_sel_b[1]));

	wire [31:0] rs_out_next;
	genvar gi_rso;
	generate
		for (gi_rso = 0; gi_rso < 32; gi_rso = gi_rso + 1) begin : g_rs_out_mux
			(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'hCA)) u_rsom (
				.I0(s_n_data_raw[gi_rso]),
				.I1(rs_skid_data[gi_rso]),
				.I2(rs_skid_sel_b[gi_rso >= 16 ? 1 : 0]),
				.O(rs_out_next[gi_rso])
			);
		end
	endgenerate

	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv) begin
			rs_in_ready   <= 1'b1;
			rs_out_valid  <= 1'b0;
			rs_skid_valid <= 1'b0;
			rs_out_data   <= 32'd0;
			rs_skid_data  <= 32'd0;
		end else begin
			if (rs_skid_valid) begin
				if (s_n_ready) begin
					rs_out_valid  <= 1'b1;
					rs_skid_valid <= 1'b0;
					rs_in_ready   <= 1'b1;
				end
			end else begin
				if (s_n_ready || !rs_out_valid) begin
					rs_out_valid <= s_n_valid_raw;
				end else if (s_n_valid_raw && rs_in_ready) begin
					rs_skid_valid <= 1'b1;
					rs_in_ready   <= 1'b0;
				end
			end
			if (rs_load_out_b[0])  rs_out_data[15:0]   <= rs_out_next[15:0];
			if (rs_load_out_b[1])  rs_out_data[31:16]  <= rs_out_next[31:16];
			if (rs_load_skid_b[0]) rs_skid_data[15:0]  <= s_n_data_raw[15:0];
			if (rs_load_skid_b[1]) rs_skid_data[31:16] <= s_n_data_raw[31:16];
		end
	end
	assign s_n_ready_raw = rs_in_ready;
	assign s_n_valid     = rs_out_valid;
	assign s_n_data      = rs_out_data;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg        rs_in_ready, rs_out_valid, rs_skid_valid;
	(* max_fanout = 16, extract_reset = "no" *) reg [31:0] rs_out_data, rs_skid_data;
	wire [1:0] rs_load_out_b, rs_load_skid_b, rs_skid_sel_b;
	wire rs_load_skid_raw = s_n_valid_raw && rs_in_ready;
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'hF8CC)) u_rslo0 (
		.I0(rs_out_valid), .I1(s_n_ready), .I2(s_n_valid_raw), .I3(rs_skid_valid), .O(rs_load_out_b[0])
	);
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'hF8CC)) u_rslo1 (
		.I0(rs_out_valid), .I1(s_n_ready), .I2(s_n_valid_raw), .I3(rs_skid_valid), .O(rs_load_out_b[1])
	);
	assign rs_load_skid_b[0] = rs_load_skid_raw;
	assign rs_load_skid_b[1] = rs_load_skid_raw;
	assign rs_skid_sel_b[0] = rs_skid_valid;
	assign rs_skid_sel_b[1] = rs_skid_valid;

	wire [31:0] rs_out_next;
	genvar gi_rso;
	generate
		for (gi_rso = 0; gi_rso < 32; gi_rso = gi_rso + 1) begin : g_rs_out_mux
			(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'hCA)) u_rsom (
				.I0(s_n_data_raw[gi_rso]),
				.I1(rs_skid_data[gi_rso]),
				.I2(rs_skid_sel_b[gi_rso >= 16 ? 1 : 0]),
				.O(rs_out_next[gi_rso])
			);
		end
	endgenerate

	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv) begin
			rs_in_ready   <= 1'b1;
			rs_out_valid  <= 1'b0;
			rs_skid_valid <= 1'b0;
			rs_out_data   <= 32'd0;
			rs_skid_data  <= 32'd0;
		end else begin
			if (rs_skid_valid) begin
				if (s_n_ready) begin
					rs_out_valid  <= 1'b1;
					rs_skid_valid <= 1'b0;
					rs_in_ready   <= 1'b1;
				end
			end else begin
				if (s_n_ready || !rs_out_valid) begin
					rs_out_valid <= s_n_valid_raw;
				end else if (s_n_valid_raw && rs_in_ready) begin
					rs_skid_valid <= 1'b1;
					rs_in_ready   <= 1'b0;
				end
			end
			if (rs_load_out_b[0])  rs_out_data[15:0]   <= rs_out_next[15:0];
			if (rs_load_out_b[1])  rs_out_data[31:16]  <= rs_out_next[31:16];
			if (rs_load_skid_b[0]) rs_skid_data[15:0]  <= s_n_data_raw[15:0];
			if (rs_load_skid_b[1]) rs_skid_data[31:16] <= s_n_data_raw[31:16];
		end
	end
	assign s_n_ready_raw = rs_in_ready;
	assign s_n_valid     = rs_out_valid;
	assign s_n_data      = rs_out_data;
`elsif SYNTH_ASIC
	reg        rs_in_ready;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] rs_out_valid_b, rs_skid_valid_b;
	reg [31:0] rs_out_data, rs_skid_data;
	wire [7:0] rs_load_out_b = {8{s_n_ready}} | ~rs_out_valid_b;
	wire       rs_stall_g    = rs_skid_valid_b[0] || (rs_out_valid_b[0] && s_n_valid_raw && rs_in_ready);
	genvar gi_rs;
	generate
		for (gi_rs = 0; gi_rs < 8; gi_rs = gi_rs + 1) begin : g_rs_b
			always @(posedge clk or posedge s_core_rst_misc_b[5]) begin
				if (s_core_rst_misc_b[5]) begin
					rs_out_valid_b[gi_rs]  <= 1'b0;
					rs_skid_valid_b[gi_rs] <= 1'b0;
					rs_out_data[gi_rs*4 +: 4]  <= 4'd0;
					rs_skid_data[gi_rs*4 +: 4] <= 4'd0;
				end else begin
					rs_skid_valid_b[gi_rs] <= !s_n_ready && rs_stall_g;
					rs_out_valid_b[gi_rs]  <= rs_skid_valid_b[gi_rs] || s_n_valid_raw || (rs_out_valid_b[gi_rs] && !s_n_ready);
					if (rs_load_out_b[gi_rs])
						rs_out_data[gi_rs*4 +: 4] <= rs_skid_valid_b[gi_rs] ? rs_skid_data[gi_rs*4 +: 4] : s_n_data_raw[gi_rs*4 +: 4];
					if (!rs_skid_valid_b[gi_rs])
						rs_skid_data[gi_rs*4 +: 4] <= s_n_data_raw[gi_rs*4 +: 4];
				end
			end
		end
	endgenerate
	always @(posedge clk or posedge s_core_rst_misc_b[6]) begin
		if (s_core_rst_misc_b[6])
			rs_in_ready <= 1'b1;
		else
			rs_in_ready <= s_n_ready || !rs_stall_g;
	end
	assign s_n_ready_raw = rs_in_ready;
	assign s_n_valid     = rs_out_valid_b[0];
	assign s_n_data      = rs_out_data;
`else
	reg        rs_in_ready, rs_out_valid, rs_skid_valid;
	reg [31:0] rs_out_data, rs_skid_data;
	wire       rs_load_out = s_n_ready || !rs_out_valid;
	wire       rs_stall_g  = rs_skid_valid || (rs_out_valid && s_n_valid_raw && rs_in_ready);
	always @(posedge clk or posedge s_core_rst_misc_b[7]) begin
		if (s_core_rst_misc_b[7]) begin
			rs_in_ready   <= 1'b1;
			rs_out_valid  <= 1'b0;
			rs_skid_valid <= 1'b0;
			rs_out_data   <= 32'd0;
			rs_skid_data  <= 32'd0;
		end else begin
			rs_skid_valid <= !s_n_ready && rs_stall_g;
			rs_in_ready   <=  s_n_ready || !rs_stall_g;
			rs_out_valid  <= rs_skid_valid || s_n_valid_raw || (rs_out_valid && !s_n_ready);
			if (rs_load_out)
				rs_out_data <= rs_skid_valid ? rs_skid_data : s_n_data_raw;
			if (!rs_skid_valid)
				rs_skid_data <= s_n_data_raw;
		end
	end
	assign s_n_ready_raw = rs_in_ready;
	assign s_n_valid     = rs_out_valid;
	assign s_n_data      = rs_out_data;
`endif

	/* The sequencer; it stops only in FAULTED and RESETTING. */
	wire s_kick, s_disp_wait, s_ev_flip;
	wire [2:0] s_kick_code;
	wire [3:0] s_seq_inv;
	wire s_seq_occ_clear;
	wire s_f_valid, s_f_ready, s_f_irq, s_f_mem, s_f_flush, s_f_busy, s_f_addr_hi_nz;
`ifdef SYNTH_KINTEX7
	wire s_f_busy_ctl;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fbc (.I0(s_f_busy), .O(s_f_busy_ctl));
`else
	wire s_f_busy_ctl = s_f_busy;
`endif
	wire [1:0] s_f_op;
	wire [63:0] s_f_addr;
	wire [31:0] s_f_value, s_f_aux;
	wire lc_halting, lc_halted, s_seq_abort, s_seq_abort_seq;
	wire unused_lc_st = &{1'b0, s_lc_state};

	reg step_active;
`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv) begin
			step_active <= 1'b0;
		end else begin
			if (!lc_halted || s_seq_abort)
				step_active <= 1'b0;
			else if (s_step)
				step_active <= 1'b1;
			else if (s_n_valid && s_n_ready && (s_seq_st == 4'd0))
				step_active <= 1'b0;
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv) begin
			step_active <= 1'b0;
		end else begin
			if (!lc_halted || s_seq_abort)
				step_active <= 1'b0;
			else if (s_step)
				step_active <= 1'b1;
			else if (s_n_valid && s_n_ready && (s_seq_st == 4'd0))
				step_active <= 1'b0;
		end
	end
`else
	always @(posedge clk or posedge s_core_rst_misc_b[8]) begin
		if (s_core_rst_misc_b[8]) begin
			step_active <= 1'b0;
		end else begin
			if (!lc_halted || s_seq_abort)
				step_active <= 1'b0;
			else if (s_step)
				step_active <= 1'b1;
			else if (s_n_valid && s_n_ready && (s_seq_st == 4'd0))
				step_active <= 1'b0;
		end
	end
`endif
`ifdef SYNTH_KINTEX7
	wire s_seq_halt = lc_halting || s_seq_abort || (lc_halted && !step_active && !s_step);
	wire step_hold_n_w = !s_seq_halt;
	wire s_seq_halt_a_n = !s_seq_halt;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire s_seq_halt = lc_halting || s_seq_abort || (lc_halted && !step_active && !s_step);
	wire step_hold_n_w = !s_seq_halt;
	wire s_seq_halt_a_n = !s_seq_halt;
`else
	wire step_hold_n_w  = !(lc_halted && !(step_active | s_step));
	wire s_seq_halt_a_n = !(lc_halting | s_seq_abort);
	wire s_seq_halt     = !(s_seq_halt_a_n & step_hold_n_w);
`endif

	wire s_fw_valid, s_fw_ready;
	wire [31:0] s_fw_data;
	wire [6:0] s_fw_side;

`ifdef SYNTH_KINTEX7
	reg        fw_in_ready, fw_out_valid, fw_skid_valid;
	(* max_fanout = 16, extract_reset = "no" *) reg [31:0] fw_out_data, fw_skid_data;
	(* max_fanout = 16, extract_reset = "no" *) reg [6:0] fw_out_side, fw_skid_side;
	wire [6:0] fw_side_next = fw_skid_sel_b[4] ? fw_skid_side : fw_side;
	wire [4:0] fw_load_out_b, fw_load_skid_b, fw_skid_sel_b;
	wire fw_load_skid_raw = fw_valid && fw_in_ready;
	genvar gi_fwc;
	generate
		for (gi_fwc = 0; gi_fwc < 5; gi_fwc = gi_fwc + 1) begin : g_fw_ctl_buf
			(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'hF8CC)) u_fwlo (
				.I0(fw_out_valid), .I1(s_fw_ready), .I2(fw_valid), .I3(fw_skid_valid), .O(fw_load_out_b[gi_fwc])
			);
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fwls (.I0(fw_load_skid_raw), .O(fw_load_skid_b[gi_fwc]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fwss (.I0(fw_skid_valid),    .O(fw_skid_sel_b[gi_fwc]));
		end
	endgenerate

	wire [31:0] fw_out_next;
	genvar gi_fwo;
	generate
		for (gi_fwo = 0; gi_fwo < 32; gi_fwo = gi_fwo + 1) begin : g_fw_out_mux
			(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'hCA)) u_fwom (
				.I0(fw_data[gi_fwo]),
				.I1(fw_skid_data[gi_fwo]),
				.I2(fw_skid_sel_b[gi_fwo >> 3]),
				.O(fw_out_next[gi_fwo])
			);
		end
	endgenerate

	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv) begin
			fw_in_ready   <= 1'b1;
			fw_out_valid  <= 1'b0;
			fw_skid_valid <= 1'b0;
			fw_out_data   <= 32'd0;
			fw_out_side   <= 7'd0;
			fw_skid_data  <= 32'd0;
			fw_skid_side  <= 7'd0;
		end else begin
			if (fw_skid_valid) begin
				if (s_fw_ready) begin
					fw_out_valid  <= 1'b1;
					fw_skid_valid <= 1'b0;
					fw_in_ready   <= 1'b1;
				end
			end else begin
				if (s_fw_ready || !fw_out_valid) begin
					fw_out_valid <= fw_valid;
				end else if (fw_valid && fw_in_ready) begin
					fw_skid_valid <= 1'b1;
					fw_in_ready   <= 1'b0;
				end
			end
			if (fw_load_out_b[0])  fw_out_data[7:0]    <= fw_out_next[7:0];
			if (fw_load_out_b[1])  fw_out_data[15:8]   <= fw_out_next[15:8];
			if (fw_load_out_b[2])  fw_out_data[23:16]  <= fw_out_next[23:16];
			if (fw_load_out_b[3])  fw_out_data[31:24]  <= fw_out_next[31:24];
			if (fw_load_out_b[4])  fw_out_side         <= fw_side_next;
			if (fw_load_skid_b[0]) fw_skid_data[7:0]   <= fw_data[7:0];
			if (fw_load_skid_b[1]) fw_skid_data[15:8]  <= fw_data[15:8];
			if (fw_load_skid_b[2]) fw_skid_data[23:16] <= fw_data[23:16];
			if (fw_load_skid_b[3]) fw_skid_data[31:24] <= fw_data[31:24];
			if (fw_load_skid_b[4]) fw_skid_side        <= fw_side;
		end
	end
	assign fw_ready   = fw_in_ready;
	assign s_fw_valid = fw_out_valid;
	assign s_fw_data  = fw_out_data;
	assign s_fw_side  = fw_out_side;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg        fw_in_ready, fw_out_valid, fw_skid_valid;
	(* max_fanout = 16, extract_reset = "no" *) reg [31:0] fw_out_data, fw_skid_data;
	(* max_fanout = 16, extract_reset = "no" *) reg [6:0] fw_out_side, fw_skid_side;
	wire [6:0] fw_side_next = fw_skid_sel_b[0] ? fw_skid_side : fw_side;
	wire [1:0] fw_load_out_b, fw_load_skid_b, fw_skid_sel_b;
	wire fw_load_skid_raw = fw_valid && fw_in_ready;
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'hF8CC)) u_fwlo0 (
		.I0(fw_out_valid), .I1(s_fw_ready), .I2(fw_valid), .I3(fw_skid_valid), .O(fw_load_out_b[0])
	);
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'hF8CC)) u_fwlo1 (
		.I0(fw_out_valid), .I1(s_fw_ready), .I2(fw_valid), .I3(fw_skid_valid), .O(fw_load_out_b[1])
	);
	assign fw_load_skid_b[0] = fw_load_skid_raw;
	assign fw_load_skid_b[1] = fw_load_skid_raw;
	assign fw_skid_sel_b[0] = fw_skid_valid;
	assign fw_skid_sel_b[1] = fw_skid_valid;

	wire [31:0] fw_out_next;
	genvar gi_fwo;
	generate
		for (gi_fwo = 0; gi_fwo < 32; gi_fwo = gi_fwo + 1) begin : g_fw_out_mux
			(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'hCA)) u_fwom (
				.I0(fw_data[gi_fwo]),
				.I1(fw_skid_data[gi_fwo]),
				.I2(fw_skid_sel_b[gi_fwo >= 16 ? 1 : 0]),
				.O(fw_out_next[gi_fwo])
			);
		end
	endgenerate

	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv) begin
			fw_in_ready   <= 1'b1;
			fw_out_valid  <= 1'b0;
			fw_skid_valid <= 1'b0;
			fw_out_data   <= 32'd0;
			fw_out_side   <= 7'd0;
			fw_skid_data  <= 32'd0;
			fw_skid_side  <= 7'd0;
		end else begin
			if (fw_skid_valid) begin
				if (s_fw_ready) begin
					fw_out_valid  <= 1'b1;
					fw_skid_valid <= 1'b0;
					fw_in_ready   <= 1'b1;
				end
			end else begin
				if (s_fw_ready || !fw_out_valid) begin
					fw_out_valid <= fw_valid;
				end else if (fw_valid && fw_in_ready) begin
					fw_skid_valid <= 1'b1;
					fw_in_ready   <= 1'b0;
				end
			end
			if (fw_load_out_b[0])  fw_out_data[15:0]   <= fw_out_next[15:0];
			if (fw_load_out_b[1])  fw_out_data[31:16]  <= fw_out_next[31:16];
			if (fw_load_out_b[0])  fw_out_side         <= fw_side_next;
			if (fw_load_skid_b[0]) fw_skid_data[15:0]  <= fw_data[15:0];
			if (fw_load_skid_b[1]) fw_skid_data[31:16] <= fw_data[31:16];
			if (fw_load_skid_b[0]) fw_skid_side        <= fw_side;
		end
	end
	assign fw_ready   = fw_in_ready;
	assign s_fw_valid = fw_out_valid;
	assign s_fw_data  = fw_out_data;
	assign s_fw_side  = fw_out_side;
`elsif SYNTH_ASIC
	reg        fw_in_ready;
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] fw_out_valid_b, fw_skid_valid_b;
	reg [31:0] fw_out_data, fw_skid_data;
	reg [6:0]  fw_out_side, fw_skid_side;
	wire [9:0] fw_load_out_b = {10{s_fw_ready}} | ~fw_out_valid_b;
	wire       fw_stall_g    = fw_skid_valid_b[0] || (fw_out_valid_b[0] && fw_valid && fw_in_ready);
	genvar gi_fw;
	generate
		for (gi_fw = 0; gi_fw < 8; gi_fw = gi_fw + 1) begin : g_fw_b
			always @(posedge clk or posedge s_core_rst_misc_b[9]) begin
				if (s_core_rst_misc_b[9]) begin
					fw_out_valid_b[gi_fw]  <= 1'b0;
					fw_skid_valid_b[gi_fw] <= 1'b0;
					fw_out_data[gi_fw*4 +: 4]  <= 4'd0;
					fw_skid_data[gi_fw*4 +: 4] <= 4'd0;
				end else begin
					fw_skid_valid_b[gi_fw] <= !s_fw_ready && fw_stall_g;
					fw_out_valid_b[gi_fw]  <= fw_skid_valid_b[gi_fw] || fw_valid || (fw_out_valid_b[gi_fw] && !s_fw_ready);
					if (fw_load_out_b[gi_fw])
						fw_out_data[gi_fw*4 +: 4] <= fw_skid_valid_b[gi_fw] ? fw_skid_data[gi_fw*4 +: 4] : fw_data[gi_fw*4 +: 4];
					if (!fw_skid_valid_b[gi_fw])
						fw_skid_data[gi_fw*4 +: 4] <= fw_data[gi_fw*4 +: 4];
				end
			end
		end
	endgenerate
	always @(posedge clk or posedge s_core_rst_misc_b[10]) begin
		if (s_core_rst_misc_b[10]) begin
			fw_in_ready          <= 1'b1;
			fw_out_valid_b[9:8]  <= 2'd0;
			fw_skid_valid_b[9:8] <= 2'd0;
			fw_out_side          <= 7'd0;
			fw_skid_side         <= 7'd0;
		end else begin
			fw_skid_valid_b[9:8] <= {2{!s_fw_ready && fw_stall_g}};
			fw_in_ready          <=  s_fw_ready || !fw_stall_g;
			fw_out_valid_b[9:8]  <= fw_skid_valid_b[9:8] | {2{fw_valid}} | (fw_out_valid_b[9:8] & {2{!s_fw_ready}});
			if (fw_load_out_b[8])
				fw_out_side[3:0] <= fw_skid_valid_b[8] ? fw_skid_side[3:0] : fw_side[3:0];
			if (fw_load_out_b[9])
				fw_out_side[6:4] <= fw_skid_valid_b[9] ? fw_skid_side[6:4] : fw_side[6:4];
			if (!fw_skid_valid_b[8])
				fw_skid_side[3:0] <= fw_side[3:0];
			if (!fw_skid_valid_b[9])
				fw_skid_side[6:4] <= fw_side[6:4];
		end
	end
	assign fw_ready   = fw_in_ready;
	assign s_fw_valid = fw_out_valid_b[0];
	assign s_fw_data  = fw_out_data;
	assign s_fw_side  = fw_out_side;
`else
	reg        fw_in_ready, fw_out_valid, fw_skid_valid;
	reg [31:0] fw_out_data, fw_skid_data;
	reg [6:0]  fw_out_side, fw_skid_side;
	wire       fw_load_out = s_fw_ready || !fw_out_valid;
	wire       fw_stall_g  = fw_skid_valid || (fw_out_valid && fw_valid && fw_in_ready);
	always @(posedge clk or posedge s_core_rst_misc_b[11]) begin
		if (s_core_rst_misc_b[11]) begin
			fw_in_ready   <= 1'b1;
			fw_out_valid  <= 1'b0;
			fw_skid_valid <= 1'b0;
			fw_out_data   <= 32'd0;
			fw_out_side   <= 7'd0;
			fw_skid_data  <= 32'd0;
			fw_skid_side  <= 7'd0;
		end else begin
			fw_skid_valid <= !s_fw_ready && fw_stall_g;
			fw_in_ready   <=  s_fw_ready || !fw_stall_g;
			fw_out_valid  <= fw_skid_valid || fw_valid || (fw_out_valid && !s_fw_ready);
			if (fw_load_out) begin
				fw_out_data <= fw_skid_valid ? fw_skid_data : fw_data;
				fw_out_side <= fw_skid_valid ? fw_skid_side : fw_side;
			end
			if (!fw_skid_valid) begin
				fw_skid_data <= fw_data;
				fw_skid_side <= fw_side;
			end
		end
	end
	assign fw_ready   = fw_in_ready;
	assign s_fw_valid = fw_out_valid;
	assign s_fw_data  = fw_out_data;
	assign s_fw_side  = fw_out_side;
`endif

	wire s_seq_cs_mesh;
	wire s_disp_pkt_clr, s_disp_pay_we, s_disp_enq_valid, s_disp_enq_ready;
	wire s_disp_pkt_invalid, s_disp_pkt_absent;
	wire [3:0] s_disp_pay_idx;
	wire [31:0] s_disp_pay_data, s_disp_hdr;
	atg_cp_seq #(
		.UNITS(UNITS),
		.HAS_VSYNC(HAS_VSYNC),
		.HAS_DISP(HAS_DISP),
		.HAS_CURSOR(DISP_PLANES > 1),
		.HAS_I2C(DC_HAS_I2C),
		.HAS_HW_WALKER(HAS_HW_WALKER),
		.HAS_PROT(HAS_PROT),
		.HAS_MESH(HAS_MESH),
		.HAS_SECONDARY_RING(HAS_SECONDARY_RING),
		.HAS_CPU(HAS_CPU),
		.HAS_INDIRECT_DRAW(HAS_INDIRECT_DRAW),
		.GHCI_ONLY(1)
	) u_seq (
		.clk(clk), .rst_n(s_core_rst_n),
		.n_valid(s_n_valid), .n_ready(s_n_ready), .n_data(s_n_data),
		.fw_valid(s_fw_valid), .fw_ready(s_fw_ready), .fw_data(s_fw_data),
		.fw_active(fw_act_b[0]), .fw_side(s_fw_side), .halt(s_seq_halt), .seq_abort(s_seq_abort_seq),
		.uop_we(s_uop_we), .uop_we_state_rep(s_uop_we_state_rep), .uop_idx(s_uop_idx), .uop_wdata(s_uop_wdata),
		.kick(s_kick), .kick_code(s_kick_code), .cs_mesh(s_seq_cs_mesh), .inv(s_seq_inv),
		.busy_in({s_disp_wait, busy_ext[7:2], blt_busy, busy_ext[0]}), .vsync(vsync),
		.l2_flush_done(l2_flush_done), .l2_idle(l2_idle),
		.f_valid(s_f_valid), .f_ready(s_f_ready), .f_op(s_f_op), .f_addr(s_f_addr),
		.f_value(s_f_value), .f_aux(s_f_aux), .f_irq(s_f_irq),
		.f_mem(s_f_mem), .f_flush(s_f_flush), .f_64(s_f_64), .f_addr_hi_nz(s_f_addr_hi_nz), .f_busy(s_f_busy),
		.occ_count(occ_count), .occ_clear(s_seq_occ_clear),
		.busy(s_seq_busy), .cmd_active(s_cmd_active), .seq_st(s_seq_st),
		.fault(s_seq_fault), .fault_rep(s_seq_fault_rep), .fault_kind(s_seq_fault_kind), .fault_addr(s_seq_fault_addr),
		.fault_tag(s_seq_fault_tag),
		.fault_tag_nz(s_seq_fault_tag_nz),
		.u_fw(u_fw), .u_side(u_side), .u_req(u_req), .u_ok(u_ok), .u_active(u_active),
		.caps_r_idx(s_seq_caps_r_idx),
		.caps_r_data(s_caps_r_data),
		.caps_fw_stall(caps_fw_stall_seq),
		.bound_session(s_seq_bound_sess_16),
		.bound_session_cam0(s_seq_bound_sess_cam0),
		.bound_session_cam1(s_seq_bound_sess_cam1),
		.sess_open_pulse(s_seq_sess_open_p),
		.sess_close_pulse(s_seq_sess_close_p),
		.sess_op_id(s_seq_sess_op_id),
		.bsess_pulse(s_seq_bsess_p),
		.bound_sess_closed(bound_sess_closed_w),
		.disp_pkt_clr(s_disp_pkt_clr),
		.disp_pay_we(s_disp_pay_we),
		.disp_pay_idx(s_disp_pay_idx),
		.disp_pay_data(s_disp_pay_data),
		.disp_hdr(s_disp_hdr),
		.disp_enq_valid(s_disp_enq_valid),
		.disp_enq_ready(s_disp_enq_ready),
		.disp_pkt_invalid(s_disp_pkt_invalid),
		.disp_pkt_absent(s_disp_pkt_absent),
		.desc_bind_valid(desc_bind_valid),
		.desc_bind_cs(desc_bind_cs),
		.desc_bind_kind(desc_bind_kind),
		.desc_bind_set(desc_bind_set),
		.desc_bind_va(desc_bind_va),
		.desc_bind_size(desc_bind_size),
		.desc_inval(desc_inval)
	);
`ifdef SYNTH_KINTEX7
	genvar ut_g;
	generate
		for (ut_g = 0; ut_g < 5; ut_g = ut_g + 1) begin : g_utag_lo
			(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'hFFFE0002)) u_utag_lo (
				.I0(s_seq_fault_tag[ut_g]), .I1(eff_bound_g0_w), .I2(eff_bound_g1_w), .I3(eff_bound_g2_w),
				.I4(active_slot_5[ut_g]), .O(u_tag[ut_g])
			);
		end
		for (ut_g = 5; ut_g < 8; ut_g = ut_g + 1) begin : g_utag_hi
			(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0100)) u_utag_hi (
				.I0(eff_bound_g0_w), .I1(eff_bound_g1_w), .I2(eff_bound_g2_w),
				.I3(s_seq_fault_tag[ut_g]), .O(u_tag[ut_g])
			);
		end
	endgenerate
`else
	assign u_tag = (|eff_bound_sess_16) ? {3'd0, active_slot_5} : s_seq_fault_tag;
`endif

	/* The kick codes (atg_cp_seq's K_*). */
	reg blt_kick_r, draw_kick_r, cs_kick_r, cs_mesh_r, lc_kick_r, raw_kick_r, occ_clear_r;
	reg perf_reset_r, kick_flip_r, kick_idle_r;
	reg [3:0] inv_r;
	wire [7:0] sk_dec = {
		s_kick_code == 3'd7, s_kick_code == 3'd6, s_kick_code == 3'd5, s_kick_code == 3'd4,
		s_kick_code == 3'd3, s_kick_code == 3'd2, s_kick_code == 3'd1, s_kick_code == 3'd0
	};
`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv) begin
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv) begin
`else
	always @(posedge clk or posedge s_core_rst_misc_b[12]) begin
		if (s_core_rst_misc_b[12]) begin
`endif
			blt_kick_r   <= 1'b0;
			draw_kick_r  <= 1'b0;
			cs_kick_r    <= 1'b0;
			cs_mesh_r    <= 1'b0;
			lc_kick_r    <= 1'b0;
			raw_kick_r   <= 1'b0;
			inv_r        <= 4'd0;
			occ_clear_r  <= 1'b0;
			perf_reset_r <= 1'b0;
			kick_flip_r  <= 1'b0;
			kick_idle_r  <= 1'b0;
		end else begin
			blt_kick_r   <= s_host_kick[0] || (s_kick && sk_dec[0]);
			draw_kick_r  <= s_host_kick[1] || (s_kick && sk_dec[1]);
			cs_kick_r    <= s_host_kick[2] || (s_kick && sk_dec[2]);
			cs_mesh_r    <= s_seq_cs_mesh;
			lc_kick_r    <= s_kick && sk_dec[3];
			raw_kick_r   <= s_kick && sk_dec[4];
			inv_r        <= s_seq_inv;
			occ_clear_r  <= s_seq_occ_clear;
			perf_reset_r <= s_kick && sk_dec[5];
			kick_flip_r  <= s_kick && sk_dec[6];
			kick_idle_r  <= s_kick && sk_dec[7];
		end
	end
	assign blt_kick = blt_kick_r;
	assign draw_kick = draw_kick_r;
	assign cs_kick = cs_kick_r;
	assign cs_mesh = cs_mesh_r;
	assign lc_kick = lc_kick_r;
	assign raw_kick = raw_kick_r;
	assign inv = inv_r;
	assign occ_clear = occ_clear_r;
	assign s_perf_reset = perf_reset_r;
	wire s_kick_flip = kick_flip_r;
	wire s_kick_idle = kick_idle_r;

	/* Fences. */
	wire s_ev_fence, s_f_64;
`ifdef SYNTH_KINTEX7
	reg cp_fence_ev_r;
	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv)
			cp_fence_ev_r <= 1'b0;
		else
			cp_fence_ev_r <= s_ev_fence;
	end
	assign cp_fence_ev = cp_fence_ev_r;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg cp_fence_ev_r;
	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv)
			cp_fence_ev_r <= 1'b0;
		else
			cp_fence_ev_r <= s_ev_fence;
	end
	assign cp_fence_ev = cp_fence_ev_r;
`else
	assign cp_fence_ev = s_ev_fence;
`endif

	wire f_addr_oob = s_f_valid && (ADDR_W < 64) && s_f_addr_hi_nz;
`ifdef SYNTH_KINTEX7
	wire [3:0] f_oob_b;
	genvar gi_foob;
	generate
		for (gi_foob = 0; gi_foob < 4; gi_foob = gi_foob + 1) begin : g_foob_buf
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_foob (.I0(f_addr_oob), .O(f_oob_b[gi_foob]));
		end
	endgenerate
`else
	wire [3:0] f_oob_b = {4{f_addr_oob}};
`endif
	wire s_f_ready_raw;
	assign s_f_ready = s_f_ready_raw && !f_addr_oob;
	assign s_fence_fault = s_fence_fault_raw || f_addr_oob;
	assign s_fence_fault_rep = s_fence_fault_rep_raw | {7{f_addr_oob}};
	assign s_fence_fault_kind = f_addr_oob ? GHCI_FAULT_KIND_AXI_ERROR : s_fence_fault_kind_raw;
	assign s_fence_fault_addr[15:0]  = f_oob_b[0] ? s_f_addr[15:0]  : s_fence_fault_addr_raw[15:0];
	assign s_fence_fault_addr[31:16] = f_oob_b[1] ? s_f_addr[31:16] : s_fence_fault_addr_raw[31:16];
	assign s_fence_fault_addr_hi[15:0]  = f_oob_b[2] ? s_f_addr[47:32] : s_fence_fault_addr_hi_raw[15:0];
	assign s_fence_fault_addr_hi[31:16] = f_oob_b[3] ? s_f_addr[63:48] : s_fence_fault_addr_hi_raw[31:16];
	assign s_fence_fault_tag = f_addr_oob ? {2'd0, f_slot} : s_fence_fault_tag_raw;

	atg_cp_fence #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
`ifdef SYNTH_ASIC
		.HAS_HCR_REP(1)
`else
		.HAS_HCR_REP(0)
`endif
	) u_fence (
		.clk(clk), .rst_n(s_core_rst_n),
		.hcr_we(hcr_we_fence), .hcr_widx(hcr_widx_fence), .hcr_wdata(reg_wdata_fence),
		.hcr_wmask(hcr_wmask_fence), .hcr_ridx(hcr_ridx_fence),
`ifdef SYNTH_ASIC
		.hcr_ridx_rep(s_hcr_ridx_fence_rep),
`else
		.hcr_ridx_rep(30'd0),
`endif
		.hcr_rdata(s_fence_rdata),
		.f_valid(s_f_valid && !f_addr_oob), .f_ready(s_f_ready_raw), .f_op(s_f_op), .f_addr(s_f_addr[ADDR_W-1:0]),
		.f_value(s_f_value), .f_aux(s_f_aux), .f_irq(s_f_irq),
		.f_mem(s_f_mem), .f_flush(s_f_flush), .f_64(s_f_64), .f_chk(f_chk),
		.f_slot(f_slot), .f_busy(s_f_busy),
		.ev_fence(s_ev_fence), .fence_last(cp_fence_last),
		.fault(s_fence_fault_raw), .fault_rep(s_fence_fault_rep_raw), .fault_kind(s_fence_fault_kind_raw),
		.fault_addr(s_fence_fault_addr_raw), .fault_addr_hi(s_fence_fault_addr_hi_raw), .fault_tag(s_fence_fault_tag_raw),
		.req_valid(s_i_req_valid[1]), .req_ready(s_i_req_ready[1]),
		.req_write(s_i_req_write[1]), .req_line(s_i_req_line[1*SLA_W +: SLA_W]),
		.req_be(s_i_req_be[1*LINE_BYTES +: LINE_BYTES]),
		.req_wdata(s_i_req_wdata[1*SLB +: SLB]), .req_tag(s_i_req_tag[1*8 +: 8]),
		.req_chk(s_f_req_chk), .req_slot(s_f_req_slot),
		.rsp_valid(s_i_rsp_valid[1]), .rsp_write(s_i_rsp_write), .rsp_tag(s_i_rsp_tag),
		.rsp_rdata(s_i_rsp_rdata), .rsp_error(rsp_err_b[1])
	);

	/* Interrupts and the debug port. */

	wire s_disp_irq;
	atg_cp_irq u_irq (
		.clk(clk), .rst_n(rst_n), .core_rst_n(s_core_rst_n),
		.ctrl_irq_global(s_ctrl_irq_global),
		.hcr_we(hcr_we_irq), .hcr_widx(hcr_widx_irq), .hcr_wdata(reg_wdata_irq),
		.hcr_wmask(hcr_wmask_irq), .hcr_ridx(hcr_ridx_irq), .hcr_rdata(s_irq_rdata),
		.ev({s_ev_halted, 1'b0, 1'b0, s_disp_irq, s_ev_wdt, s_ev_fault, cp_fence_ev}),
		.irq(irq)
	);

	atg_cp_dbg #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) u_dbg (
		.clk(clk), .rst_n(s_core_rst_n),
		.hcr_we(hcr_we_dbg), .hcr_widx(hcr_widx_dbg), .hcr_wdata(reg_wdata_dbg),
		.hcr_wmask(hcr_wmask_dbg), .hcr_ridx(hcr_ridx_dbg), .hcr_rdata(s_dbg_rdata),
		.ev_done(s_dbg_done), .dbg_busy(s_dbg_busy),
		.req_valid(s_i_req_valid[2]), .req_ready(s_i_req_ready[2]),
		.req_write(s_i_req_write[2]), .req_line(s_i_req_line[2*SLA_W +: SLA_W]),
		.req_be(s_i_req_be[2*LINE_BYTES +: LINE_BYTES]),
		.req_wdata(s_i_req_wdata[2*SLB +: SLB]), .req_tag(s_i_req_tag[2*8 +: 8]),
		.rsp_valid(s_i_rsp_valid[2]), .rsp_write(s_i_rsp_write), .rsp_tag(s_i_rsp_tag),
		.rsp_rdata(s_i_rsp_rdata), .rsp_error(rsp_err_b[2])
	);

	/* The GHCI 1.0 Display Controller side (DSQ, 0x50..0x57, Event Ring; board reset). */
	generate
	if (HAS_DISP != 0) begin : g_disp
		atg_cp_disp #(
			.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.NPLANES(DISP_PLANES),
			.HAS_CURSOR(DISP_PLANES > 1),
			.HAS_I2C(DC_HAS_I2C),
			.HAS_BOOT_DISP(HAS_BOOT_DISP),
			.HAS_FMT_SRGB(HAS_FMT_SRGB),
			.HAS_FMT_RGB565(HAS_FMT_RGB565),
			.DC_TEST_MODE(DC_TEST_MODE),
			.LOCAL_BASE(LOCAL_BASE), .LOCAL_BYTES(LOCAL_BYTES),
			.HOST_LIMIT(HOST_LIMIT)
		) u_disp (
			.clk(clk), .rst_n(rst_n),
			.lc_state(s_lc_state),
			.cp_halted(s_cp_halted),
			.cp_faulted(s_cp_faulted),
			.disp_reset_wait(s_disp_reset_wait),
			.disp_reset_pulse(s_disp_reset_pulse),
			.disp_reset_busy(s_disp_reset_busy),
			.disp_wait(s_disp_wait),
			.disp_pkt_clr(s_disp_pkt_clr),
			.disp_pay_we(s_disp_pay_we),
			.disp_pay_idx(s_disp_pay_idx),
			.disp_pay_data(s_disp_pay_data),
			.disp_hdr(s_disp_hdr),
			.disp_enq_valid(s_disp_enq_valid),
			.disp_enq_ready(s_disp_enq_ready),
			.disp_pkt_invalid(s_disp_pkt_invalid),
			.disp_pkt_absent(s_disp_pkt_absent),
			.seq_tag(s_seq_fault_tag),
			.submit_epoch(submit_epoch),
			.done_epoch(done_epoch),
			.aperture_base(aperture_base),
			.aperture_limit(aperture_limit),
			.timestamp_lo(s_ts_lo),
			.timestamp_hi(s_ts_hi),
			.disp_takeover(s_disp_takeover),
			.d_we(d_we), .d_idx(d_idx), .d_wdata(d_wdata), .d_wmask(d_wmask), .d_ridx(d_ridx),
			.d_rdata(d_rdata), .flip_valid(flip_valid), .flip_plane(flip_plane),
			.flip_base(flip_base), .taken(taken), .taken_cancel(taken_cancel),
			.dc_pending(dc_pending), .dc_idle(dc_idle), .frame_count(frame_count),
			.dc_err(dc_err), .dc_ev(dc_ev),
			.req_valid(s_i_req_valid[3]), .req_ready(s_i_req_ready[3]),
			.req_write(s_i_req_write[3]), .req_line(s_i_req_line[3*SLA_W +: SLA_W]),
			.req_be(s_i_req_be[3*LINE_BYTES +: LINE_BYTES]),
			.req_wdata(s_i_req_wdata[3*SLB +: SLB]), .req_tag(s_i_req_tag[3*8 +: 8]),
			.rsp_valid(s_i_rsp_valid[3]), .rsp_write(s_i_rsp_write), .rsp_tag(s_i_rsp_tag),
			.rsp_rdata(s_i_rsp_rdata), .rsp_error(s_i_rsp_error),
			.ev_flip(s_ev_flip), .disp_irq(s_disp_irq)
		);
	end else begin : g_no_disp
		assign s_disp_reset_busy = 1'b0;
		assign s_disp_wait = 1'b0;
		assign s_disp_takeover = 1'b0;
		assign s_disp_enq_ready = 1'b0;
		assign s_disp_pkt_invalid = 1'b0;
		assign s_disp_pkt_absent = 1'b0;
		assign s_ev_flip = 1'b0;
		assign s_disp_irq = 1'b0;
		assign d_we = 1'b0;
		assign d_idx = 6'd0;
		assign d_wdata = 32'd0;
		assign d_wmask = 32'd0;
		assign d_ridx = 6'd0;
		assign flip_valid = 1'b0;
		assign flip_plane = 1'b0;
		assign flip_base = 32'd0;
		assign dc_err = 2'b00;
		assign s_i_req_valid[3] = 1'b0;
		assign s_i_req_write[3] = 1'b0;
		assign s_i_req_line[3*SLA_W +: SLA_W] = {SLA_W{1'b0}};
		assign s_i_req_be[3*LINE_BYTES +: LINE_BYTES] = {LINE_BYTES{1'b0}};
		assign s_i_req_wdata[3*SLB +: SLB] = {SLB{1'b0}};
		assign s_i_req_tag[3*8 +: 8] = 8'd0;
		wire unused_no_disp = &{1'b0, s_i_req_ready[3], s_i_rsp_valid[3], d_rdata, taken,
			taken_cancel, dc_pending, dc_idle, frame_count, dc_ev, s_kick_flip, s_kick_idle,
			s_disp_pkt_clr, s_disp_pay_we, s_disp_pay_idx, s_disp_pay_data, s_disp_hdr,
			s_disp_enq_valid, s_disp_reset_wait, s_disp_reset_pulse, s_cp_halted, s_cp_faulted,
			s_ts_lo, s_ts_hi};
	end
	endgenerate

	/* Indirect draw fetcher (Phase 008, ws002-p008) */
	wire ind_cmd_valid = 1'b0;
	wire ind_cmd_ready;
	wire [31:0] ind_arg_buffer_addr = 32'd0;
	wire [31:0] ind_draw_count = 32'd0;
	wire [31:0] ind_stride = 32'd0;
	wire ind_is_indexed = 1'b0;
	wire ind_dma_req_valid;
	wire ind_dma_req_ready = 1'b0;
	wire [25:0] ind_dma_req_line;
	wire ind_dma_rsp_valid = 1'b0;
	wire [255:0] ind_dma_rsp_data = 256'd0;
	wire ind_draw_valid;
	wire ind_draw_ready = 1'b1;
	wire [31:0] ind_vertex_count;
	wire [31:0] ind_instance_count;
	wire [31:0] ind_first_vertex;
	wire [31:0] ind_first_instance;
	wire [31:0] ind_first_index;
	wire [31:0] ind_vertex_offset;

	atg_cp_indirect u_indirect (
		.clk(clk),
		.rst_n(s_core_rst_n),
		.cmd_valid(ind_cmd_valid),
		.cmd_ready(ind_cmd_ready),
		.arg_buffer_addr(ind_arg_buffer_addr),
		.draw_count(ind_draw_count),
		.stride(ind_stride),
		.is_indexed(ind_is_indexed),
		.dma_req_valid(ind_dma_req_valid),
		.dma_req_ready(ind_dma_req_ready),
		.dma_req_line(ind_dma_req_line),
		.dma_rsp_valid(ind_dma_rsp_valid),
		.dma_rsp_data(ind_dma_rsp_data),
		.draw_valid(ind_draw_valid),
		.draw_ready(ind_draw_ready),
		.vertex_count(ind_vertex_count),
		.instance_count(ind_instance_count),
		.first_vertex(ind_first_vertex),
		.first_instance(ind_first_instance),
		.first_index(ind_first_index),
		.vertex_offset(ind_vertex_offset)
	);

	wire unused_indirect = &{1'b0, ind_cmd_ready, ind_dma_req_valid, ind_dma_req_line,
		ind_draw_valid, ind_vertex_count, ind_instance_count, ind_first_vertex,
		ind_first_instance, ind_first_index, ind_vertex_offset};

	wire unused_ok = &{1'b0, busy_ext[1], s_i_rsp_tag, s_n_last, fw_last, s_queue_id, s_preempt_ev, unused_indirect,
		dc_ev, dc_irq_display, cpu_result, s_retire, s_dbg_done, s_ev_flip, s_kick_flip, s_kick_idle,
		hcr_we_disp, hcr_widx_disp, hcr_wmask_disp, reg_wdata_disp, hcr_ridx_disp,
		s_f_addr[63:32], sb_re,
		s_dma_req_valid, s_dma_empty, s_dma_busy,
		s_dma_src_base, s_dma_dst_base, s_dma_src_row_stride, s_dma_dst_row_stride,
		s_dma_src_slice_stride, s_dma_dst_slice_stride,
		s_dma_copy_w, s_dma_copy_h, s_dma_copy_d};
endmodule

`default_nettype wire
