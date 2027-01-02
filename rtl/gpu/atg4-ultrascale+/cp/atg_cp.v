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
	parameter CPU_IMEM_INIT = "",
	parameter CPU_DMEM_INIT = "",
	parameter CPU_DMEM_INIT_B0 = "",
	parameter CPU_DMEM_INIT_B1 = "",
	parameter CPU_DMEM_INIT_B2 = "",
	parameter CPU_DMEM_INIT_B3 = "",
	parameter CPU_IMEM_WORDS = 8192,
	parameter CPU_DMEM_WORDS = 4096,
	parameter HAS_VSYNC = 0,	/* vsync is connected (CAPS[10], WAIT_VSYNC) */
	parameter HAS_DISP = 0,	/* a DISP2 display controller (atg_dc in atg_top): CAPS[3], the DISP2 capability, atg_cp_disp */
	parameter DISP_PLANES = 2,	/* its planes: 2 with the cursor plane */
	parameter DC_HAS_I2C = 0,	/* ADV7511 I2C master present (atg_dc) */
	parameter DC_TEST_MODE = 0,	/* 1: simulation test mode (1 fixed mode) */
	parameter DC_FIXED_VGA = 0,	/* 1: one fixed 640x480@60 mode (atg_cp_disp, CAPS) */
	parameter [31:0] DC_VGA_PCLK_KHZ = 32'd25200,	/* that mode's pixel clock (DC_FIXED_VGA) */
	parameter [7:0] DC_CLIENT = 8'hFF,	/* its MC client (refusals are not device faults) */
	parameter HAS_DBG = 0,	/* a debug bridge outside the host bus (JTAG; the DBG capability) */
	parameter PACKED = 0,	/* the SU has the packed arithmetic (CAPS[28]) */
	parameter SUBGROUP = 0,	/* the SU has shfl/vote/ballot (CAPS[24]) */
	parameter MS4 = 0,	/* 4x multisampling in the RX, ROP, TU, SU and BLT (CAPS[29]) */
	parameter CORE1 = 0,	/* Vulkan 1.0 core rendering (CAPS[30], CAPS[9]) */
	parameter HAS_ETC = 0,	/* the TU's ETC2/EAC decoder (FMT reports those formats) */
	parameter HAS_BC = 0,	/* the TU's BC1..BC5 decoder (FMT reports those formats) */
	parameter HAS_BC6H = 0,	/* its BC6H decoder (with HAS_BC; not complete) */
	parameter HAS_BC7 = 0,	/* its BC7 decoder (with HAS_BC; not complete) */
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
	parameter HAS_D32S8 = 0,
	parameter HAS_S8 = 0,
	parameter HAS_FBLEND = 0,
	parameter HAS_MESH = 0,
	parameter HAS_INDIRECT_DRAW = 0,
	parameter HAS_SECONDARY_RING = 0,
	parameter HAS_HW_WALKER = 0,
	parameter HAS_VF = 0,
	parameter HAS_RX = 0,
	parameter HAS_TEX_ARRAY = 1,
	parameter HAS_TEX_3D_CUBE = 1,
	parameter HAS_SEAMLESS_CUBE = 1,
	parameter HAS_TEX_TRILINEAR = 1,
	parameter HAS_TEX_MIPMAP = 1,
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
	parameter C_DC = 8'hFF,
	parameter C_SU = 8,
	parameter BLT_SCALE = 0,
	parameter BLT_BLEND = 0,
	parameter BLT_TILE = 0,
	parameter RX_ENABLE_CPOLY = 0,
	parameter RX_ENABLE_POLYGON_MODE = 0,
	parameter RX_ENABLE_EARLY_Z = 0,
	parameter RX_COARSE_SCAN = 0,
	parameter ROP_ENABLE_LOGICOP = 0,
	parameter ROP_DUAL_SOURCE = 0,
	parameter HAS_BOOT_DISP = 0,
	parameter [31:0] BOOT_DISP_FORMAT = 32'd0,
	parameter [31:0] BOOT_DISP_WIDTH = 32'd0,
	parameter [31:0] BOOT_DISP_HEIGHT = 32'd0,
	parameter [31:0] BOOT_DISP_STRIDE = 32'd0,
	parameter [31:0] BOOT_DISP_FB_OFFSET_LO = 32'd0,
	parameter [31:0] BOOT_DISP_FB_OFFSET_HI = 32'd0,
	parameter GHCI_MINOR = 0,
	parameter VK13_PROFILE = 0,
	parameter MAX_VIEWPORTS = 1,
	parameter MAX_FB_LAYERS = 1,
	parameter NUM_DC = 1,
	parameter ENABLE_EDS = 0,
	parameter ENABLE_DISPATCH_BASE = 0,
	parameter ENABLE_TEXEL_BUFFER = 0,
	parameter ENABLE_DS_RESOLVE = 0,
	parameter ENABLE_OPT_STORAGE_IMAGE = 0,
	parameter ENABLE_SYNC2 = 0,
	parameter ENABLE_DEPTH_BOUNDS = 0,
	parameter ENABLE_DYNAMIC_RENDERING = 0,
	parameter ENABLE_SEPARATE_DS_LAYOUTS = 0,
	parameter ENABLE_NON_UNIFORM_TEX_IDX = 0,
	parameter ENABLE_ZERO_INIT_WG_MEM = 0,
	parameter ENABLE_STORAGE_8BIT = 0,
	parameter ENABLE_STORAGE_16BIT = 0,
	parameter ENABLE_SHADER_INT8 = 0,
	parameter ENABLE_INT64_ATOMIC = 0,
	parameter ENABLE_INT_DOT_PRODUCT = 0,
	parameter ENABLE_ASTC = 0,
	parameter ENABLE_ASTC_HDR = 0,
	parameter ENABLE_SAMPLER_MINMAX = 0,
	parameter ENABLE_MIRROR_CLAMP_TO_EDGE = 1,
	parameter ENABLE_SAMPLER_YCBCR = 0,
	parameter ENABLE_INLINE_UNIFORM_BLOCK = 0,
	parameter ENABLE_MULTIVIEW = 0,
	parameter ENABLE_PROTECTED_MEMORY = 0,
	parameter ENABLE_VULKAN_MEMORY_MODEL = 0,
	parameter ENABLE_DISP_PROTECTED = 0,
	parameter HAS_L2 = 0,
	parameter L2_WAYS = 16,
	parameter L2_SET_W = 8,
	parameter TU_L1_CACHE_KB = 8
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

	/* Diagnostics (0x07C) */
	input wire [31:0] diag_pipe_fsm,

	output wire irq,
	input wire mem_ready,

	output wire core_rst_n,
	output wire sess_abort,
	output wire win_en,	/* MEM WINDOW_CTRL.ENABLE: the local window is open (rst_n only) */

	output wire mc_quiesce,
	output wire mc_flush,
	output wire [3:0] mc_flush_rep,
	output wire l2_flush,
	input wire l2_flush_done,
	input wire l2_idle,
	output wire rop_wait,
	input wire mc_bus_stall,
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
	output wire req_nocache,
	output wire req_prot,
	output wire req_virt,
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
	input wire [7:0] busy_ext,	/* STATUS[7:2] bits of VF, RX, ROP, TU, SU and reserved, 0; [0] the units'
					 * memory requests not yet answered (atg_mc's !unit_idle) */
	input wire vsync,
	input wire [1:0] x_fault,	/* fault sources: 0 the SUs (ISA), 1 the other blocks */
	input wire [7:0] x_fault_kind,
	input wire [63:0] x_fault_addr,
	input wire [63:0] x_fault_addr1,
	input wire [15:0] x_fault_tag,
	input wire [3:0] su_fault_stage,
	input wire [1:0] x_fault_wr,

	output wire hcr_we,	/* the HCR snoop bus for atg_cpu/prot/mmu */
	output wire [9:0] hcr_widx,
	output wire [31:0] hcr_wdata,
	output wire [31:0] hcr_wmask,
	output wire [9:0] hcr_ridx,
	input wire [31:0] x_rdata,
	output wire [7:0] v_tag,
	input wire [5:0] v_slot,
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
	output wire cp_idle,
	input wire prot_sess_open,
	input wire [15:0] sess_protected,
	/* CPU MC port (C_CPU) */
	output wire cpu_req_valid,
	input wire cpu_req_ready,
	output wire cpu_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] cpu_req_line,
	output wire [LINE_BYTES-1:0] cpu_req_be,
	output wire [LINE_BYTES*8-1:0] cpu_req_wdata,
	output wire [7:0] cpu_req_tag,
	output wire cpu_req_chk,
	output wire cpu_req_tbl,
	output wire [5:0] cpu_req_slot,
	output wire cpu_req_nocache,
	output wire cpu_req_prot,
	output wire cpu_req_virt,
	output wire [3:0] cpu_req_session,
	input wire cpu_rsp_valid,
	input wire cpu_rsp_write,
	input wire [7:0] cpu_rsp_tag,
	input wire [LINE_BYTES*8-1:0] cpu_rsp_rdata,
	input wire cpu_rsp_error,
	input wire [39:0] occ_count,	/* the occlusion counter (atg_rop, QUERY) */
	output wire occ_clear,
	output wire desc_bind_valid,
	output wire desc_bind_cs,
	output wire desc_bind_kind,
	output wire [2:0] desc_bind_set,
	output wire [63:0] desc_bind_va,
	output wire [15:0] desc_bind_size,
	output wire desc_inval,

	/* The DISP2 display controller (atg_dc[0..NUM_DC-1]; HAS_DISP), through atg_cp_disp. */
	output wire [NUM_DC-1:0] d_we,
	output wire [5:0] d_idx,
	output wire [31:0] d_wdata,
	output wire [31:0] d_wmask,
	output wire [5:0] d_ridx,
	input wire [NUM_DC*32-1:0] d_rdata,
	output wire [NUM_DC-1:0] flip_valid,
	output wire flip_plane,
	output wire [31:0] flip_base,
	input wire [NUM_DC*2-1:0] taken,
	input wire [NUM_DC*2-1:0] taken_cancel,
	input wire [NUM_DC*2-1:0] dc_pending,
	input wire [NUM_DC-1:0] dc_idle,
	input wire [NUM_DC*32-1:0] frame_count,
	output wire [NUM_DC*2-1:0] dc_err,
	input wire [NUM_DC*3-1:0] dc_ev,	/* one-cycle pulses: [0] VBLANK, [1] DISP_ERROR, [2] HOTPLUG */
	input wire [NUM_DC-1:0] dc_irq_display,
	output wire disp_prot_chk_valid,
	output wire [ADDR_W-1:0] disp_prot_chk_pa,
	input wire disp_prot_chk_ready,
	input wire disp_prot_chk_hit,
	/* Firmware sub-bus (for prot/mmu + internal CAPS read interface) */
	output wire sb_we,
	output wire sb_re,
	output wire [5:0] sb_idx,
	output wire [31:0] sb_wdata,
	input wire [31:0] sb_rdata_ext,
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
	/* Internal CP <-> atg_cpu wires */
	wire [31:0] diag_cp_pc, diag_cp_status;
	wire [31:0] cpu_hcr_rdata;
	wire        v_valid, v_done;
	wire [31:0] v_addr, v_addr_hi, v_hdr, bind_epoch;
	wire [15:0] v_dwords;
	wire        fw_valid, fw_ready, fw_last, fw_active;
	wire [31:0] fw_data;
	wire [6:0]  fw_side;
	wire [9:0]  cpu_st_ridx;
	wire [31:0] cpu_st_rdata, cp_fence_last;
	wire        cp_fence_ev, cp_halt, cp_open;
	wire        cpu_fault, cpu_stall, cpu_result, wdt_hold_fw, cpu_fw_prot_zero_done;
	wire [31:0] cpu_fault_addr;
	wire        fw_prot_zero_done = HAS_PMEM_EFF ? cpu_fw_prot_zero_done : 1'b1;
	reg  [31:0] sb_rdata;
	/* verilator lint_off WIDTHTRUNC */
	localparam [3:0] LS4 = LINE_SHIFT;
	/* verilator lint_on WIDTHTRUNC */
	localparam [31:0] ISA = UNITS[6] ? 32'h47534931 : 32'd0;	/* "GSI1" */
	/* Host extended capability list (MEM 0x080, PROT 0x100, CPFW 0x020; legacy DISP2 0x400 removed in GHCI 1.0) */
	localparam [10:0] XCAP_HOST = 11'h020 |
		((LOCAL_BYTES != 32'd0 || HOST_LIMIT != 32'd0) ? 11'h080 : 11'h000) |
		(HAS_PROT != 0 ? 11'h100 : 11'h000);

	/* Capability block dw18 EXTCAP_PRESENT (DBG, PERF, VEND, CPFW, MEM, PROT, FMT) */
	localparam [10:0] XCAP_BLOCK = 11'h004 | 11'h008 | 11'h020 |
		(HAS_DBG != 0 ? 11'h002 : 11'h000) |
		((LOCAL_BYTES != 32'd0 || HOST_LIMIT != 32'd0) ? 11'h080 : 11'h000) | 11'h200 |
		(HAS_PROT != 0 ? 11'h100 : 11'h000);

	localparam HAS_ASTC_EFF = (GHCI_MINOR != 0) && (ENABLE_ASTC != 0) && (HAS_TU != 0) && (HAS_FFILT != 0);
	localparam HAS_ASTC_HDR_EFF = HAS_ASTC_EFF && (ENABLE_ASTC_HDR != 0);
	localparam HAS_YCBCR_EFF = (GHCI_MINOR != 0) && (ENABLE_SAMPLER_YCBCR != 0) && (HAS_TU != 0);
	localparam integer FMT_COUNT = (GHCI_MINOR == 0) ? 160 :
		(HAS_YCBCR_EFF ? 214 : (HAS_ASTC_HDR_EFF ? 206 : (HAS_ASTC_EFF ? 188 : 160)));
	localparam integer FMT2_FIRST_REG = (GHCI_MINOR != 0) ? (32 + ((FMT_COUNT + 1) & ~1)) : 0;
	localparam integer CAP_DWORDS = (GHCI_MINOR != 0) ? (FMT2_FIRST_REG + 2 * FMT_COUNT) : (32 + FMT_COUNT);
	localparam HAS_PMEM_EFF = (GHCI_MINOR != 0) && (ENABLE_PROTECTED_MEMORY != 0) && (HAS_HW_WALKER != 0) && (LOCAL_BYTES != 32'd0);
	localparam CAP_DISP_PROT_EFF = (ENABLE_DISP_PROTECTED != 0) && (HAS_DISP != 0) && (HAS_PMEM_EFF != 0);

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
	wire cp_rst_high;
	LUT1 #(.INIT(2'h1)) u_cp_rst (.I0(rst_n), .O(cp_rst_high));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire cp_rst_high;
	assign cp_rst_high = |(((2'h1) >> (rst_n)) & 1'b1);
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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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

	wire s_run, s_halt, s_step, s_open, s_quiesce, s_mc_flush, s_ctrl_irq_global;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire s_ring_fault, s_seq_fault, s_disp_fault;
	(* max_fanout = 16 *) wire s_fence_fault;
`else
	wire s_ring_fault, s_seq_fault, s_fence_fault, s_disp_fault;
`endif
	wire fw_active_eff, v_done_ring;
	wire s_i_rsp_write, s_i_rsp_error;
`ifdef SYNTH_KINTEX7
	reg hcr_we_ctl, hcr_we_fence, hcr_we_dbg, hcr_we_disp, hcr_we_irq;
	wire hcr_we_ring = s_hcr_we;

	wire [9:0] s_hcr_ridx_ctl, s_hcr_ridx_ring;
	wire [9:0] hcr_ridx_ctl   = s_hcr_ridx_ctl;
	wire [9:0] hcr_ridx_ring  = s_hcr_ridx_ring;
	wire [9:0] hcr_ridx_fence = s_hcr_ridx;
	wire [9:0] hcr_ridx_dbg   = s_hcr_ridx;
	wire [9:0] hcr_ridx_disp  = s_hcr_ridx;
	wire [9:0] hcr_ridx_irq   = s_hcr_ridx;
	reg [9:0] hcr_widx_ctl, hcr_widx_fence, hcr_widx_dbg, hcr_widx_disp, hcr_widx_irq;
	wire [9:0] hcr_widx_ring = s_hcr_widx;

	reg [31:0] hcr_wmask_ctl, hcr_wmask_fence, hcr_wmask_dbg, hcr_wmask_irq, hcr_wmask_disp;
	wire [31:0] hcr_wmask_ring = s_hcr_wmask;

	wire [31:0] reg_wdata_regs = reg_wdata;
	wire [31:0] reg_wdata_ring = s_hcr_wdata;
	reg [31:0] reg_wdata_ctl, reg_wdata_fence, reg_wdata_dbg, reg_wdata_irq, reg_wdata_state, reg_wdata_disp;

	wire [3:0] reg_wstrb_regs = reg_wstrb;
	wire [16:0] reg_waddr_regs = reg_waddr;

	reg alias_we_state;
	reg [9:0] alias_idx_state;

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
			reg_wdata_irq   <= s_hcr_wdata;
			reg_wdata_state <= s_hcr_wdata;
			reg_wdata_disp  <= s_hcr_wdata;
			alias_we_state  <= s_alias_we;
			alias_idx_state <= s_alias_idx;
		end
	end

	wire [1:0] blt_err_b, cpu_fault_b;
	wire [2:0] rsp_err_b;
	LUT1 #(.INIT(2'h2)) u_be0 (.I0(blt_error), .O(blt_err_b[0]));
	LUT1 #(.INIT(2'h2)) u_be1 (.I0(blt_error), .O(blt_err_b[1]));
	LUT1 #(.INIT(2'h2)) u_cf0 (.I0(cpu_fault), .O(cpu_fault_b[0]));
	LUT1 #(.INIT(2'h2)) u_cf1 (.I0(cpu_fault), .O(cpu_fault_b[1]));
	LUT1 #(.INIT(2'h2)) u_re0 (.I0(s_i_rsp_error), .O(rsp_err_b[0]));
	LUT1 #(.INIT(2'h2)) u_re1 (.I0(s_i_rsp_error), .O(rsp_err_b[1]));
	LUT1 #(.INIT(2'h2)) u_re2 (.I0(s_i_rsp_error), .O(rsp_err_b[2]));

	wire [1:0] x_fault_b0, x_fault_b1;
	LUT1 #(.INIT(2'h2)) u_xf0_0 (.I0(x_fault[0]), .O(x_fault_b0[0]));
	LUT1 #(.INIT(2'h2)) u_xf0_1 (.I0(x_fault[0]), .O(x_fault_b0[1]));
	LUT1 #(.INIT(2'h2)) u_xf1_0 (.I0(x_fault[1]), .O(x_fault_b1[0]));
	LUT1 #(.INIT(2'h2)) u_xf1_1 (.I0(x_fault[1]), .O(x_fault_b1[1]));

	wire [1:0] fw_act_b;
	LUT1 #(.INIT(2'h2)) u_fa0 (.I0(fw_active_eff), .O(fw_act_b[0]));
	LUT1 #(.INIT(2'h2)) u_fa1 (.I0(fw_active_eff), .O(fw_act_b[1]));

	wire [1:0] ring_fault_b, seq_fault_b;
	LUT1 #(.INIT(2'h2)) u_rf0 (.I0(s_ring_fault), .O(ring_fault_b[0]));
	LUT1 #(.INIT(2'h2)) u_rf1 (.I0(s_ring_fault), .O(ring_fault_b[1]));
	LUT1 #(.INIT(2'h2)) u_sf0 (.I0(s_seq_fault), .O(seq_fault_b[0]));
	LUT1 #(.INIT(2'h2)) u_sf1 (.I0(s_seq_fault), .O(seq_fault_b[1]));
	wire [1:0] fence_fault_b;

	wire mc_flush_state;
	LUT1 #(.INIT(2'h2)) u_mcf (.I0(s_mc_flush), .O(mc_flush_state));

	wire open_ring, open_state, open_out;
	LUT1 #(.INIT(2'h2)) u_op_r (.I0(s_open), .O(open_ring));
	LUT1 #(.INIT(2'h2)) u_op_s (.I0(s_open), .O(open_state));
	LUT1 #(.INIT(2'h2)) u_op_o (.I0(s_open), .O(open_out));
`elsif SYNTH_KINTEX_ULTRASCALE
	reg hcr_we_ctl, hcr_we_fence, hcr_we_dbg, hcr_we_disp, hcr_we_irq;
	wire hcr_we_ring = s_hcr_we;

	wire [9:0] s_hcr_ridx_ctl, s_hcr_ridx_ring;
	wire [9:0] hcr_ridx_ctl   = s_hcr_ridx_ctl;
	wire [9:0] hcr_ridx_ring  = s_hcr_ridx_ring;
	wire [9:0] hcr_ridx_fence = s_hcr_ridx;
	wire [9:0] hcr_ridx_dbg   = s_hcr_ridx;
	wire [9:0] hcr_ridx_disp  = s_hcr_ridx;
	wire [9:0] hcr_ridx_irq   = s_hcr_ridx;
	reg [9:0] hcr_widx_ctl, hcr_widx_fence, hcr_widx_dbg, hcr_widx_disp, hcr_widx_irq;
	wire [9:0] hcr_widx_ring = s_hcr_widx;

	reg [31:0] hcr_wmask_ctl, hcr_wmask_fence, hcr_wmask_dbg, hcr_wmask_irq, hcr_wmask_disp;
	wire [31:0] hcr_wmask_ring = s_hcr_wmask;

	wire [31:0] reg_wdata_regs = reg_wdata;
	wire [31:0] reg_wdata_ring = s_hcr_wdata;
	reg [31:0] reg_wdata_ctl, reg_wdata_fence, reg_wdata_dbg, reg_wdata_irq, reg_wdata_state, reg_wdata_disp;

	wire [3:0] reg_wstrb_regs = reg_wstrb;
	wire [16:0] reg_waddr_regs = reg_waddr;

	reg alias_we_state;
	reg [9:0] alias_idx_state;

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
			reg_wdata_irq   <= s_hcr_wdata;
			reg_wdata_state <= s_hcr_wdata;
			reg_wdata_disp  <= s_hcr_wdata;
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
	assign fw_act_b[0] = fw_active_eff;
	assign fw_act_b[1] = fw_active_eff;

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
	wire [1:0] fw_act_b = {2{fw_active_eff}};
	wire [1:0] ring_fault_b = {2{s_ring_fault}};
	wire [1:0] seq_fault_b = {2{s_seq_fault}};
	wire [1:0] fence_fault_b;
	wire mc_flush_state = s_mc_flush_rep[0];
	wire open_ring = s_open;
	wire open_state = s_open;
	wire open_out = s_open;
	reg hcr_we_ctl, hcr_we_fence, hcr_we_dbg, hcr_we_disp, hcr_we_irq;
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
	reg [9:0] hcr_widx_ctl, hcr_widx_fence, hcr_widx_dbg, hcr_widx_disp, hcr_widx_irq;
	wire [9:0] hcr_widx_ring = s_hcr_widx;
	reg [15:0] hcr_wstrb_ctl;
	reg [7:0] hcr_wstrb_fence, hcr_wstrb_dbg, hcr_wstrb_irq, hcr_wstrb_disp;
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
	reg [31:0] reg_wdata_ctl, reg_wdata_fence, reg_wdata_dbg, reg_wdata_irq, reg_wdata_state, reg_wdata_disp;
	wire [3:0] reg_wstrb_regs   = reg_wstrb;
	wire [16:0] reg_waddr_regs  = reg_waddr;
	reg alias_we_state;
	reg [9:0] alias_idx_state;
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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
			reg_wdata_irq   <= s_hcr_wdata;
			reg_wdata_state <= s_hcr_wdata;
			reg_wdata_disp  <= s_hcr_wdata;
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
	wire [1:0] fw_act_b = {2{fw_active_eff}};
	wire [1:0] ring_fault_b = {2{s_ring_fault}};
	wire [1:0] seq_fault_b = {2{s_seq_fault}};
	wire [1:0] fence_fault_b;
	wire mc_flush_state = s_mc_flush;
	wire open_ring = s_open;
	wire open_state = s_open;
	wire open_out = s_open;
	reg hcr_we_ctl, hcr_we_fence, hcr_we_dbg, hcr_we_disp, hcr_we_irq;
	wire hcr_we_ring = s_hcr_we;
	wire [9:0] hcr_ridx_ctl = s_hcr_ridx;
	wire [9:0] hcr_ridx_ring = s_hcr_ridx;
	wire [9:0] hcr_ridx_fence = s_hcr_ridx;
	wire [9:0] hcr_ridx_dbg = s_hcr_ridx;
	wire [9:0] hcr_ridx_disp = s_hcr_ridx;
	wire [9:0] hcr_ridx_irq = s_hcr_ridx;
	reg [9:0] hcr_widx_ctl, hcr_widx_fence, hcr_widx_dbg, hcr_widx_disp, hcr_widx_irq;
	wire [9:0] hcr_widx_ring = s_hcr_widx;
	reg [31:0] hcr_wmask_ctl, hcr_wmask_fence, hcr_wmask_dbg, hcr_wmask_irq, hcr_wmask_disp;
	wire [31:0] hcr_wmask_ring = s_hcr_wmask;
	wire [31:0] reg_wdata_regs = reg_wdata;
	wire [31:0] reg_wdata_ring = s_hcr_wdata;
	reg [31:0] reg_wdata_ctl, reg_wdata_fence, reg_wdata_dbg, reg_wdata_irq, reg_wdata_state, reg_wdata_disp;
	wire [3:0] reg_wstrb_regs = reg_wstrb;
	wire [16:0] reg_waddr_regs = reg_waddr;
	reg alias_we_state;
	reg [9:0] alias_idx_state;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
			reg_wdata_irq   <= s_hcr_wdata;
			reg_wdata_state <= s_hcr_wdata;
			reg_wdata_disp  <= s_hcr_wdata;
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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
	reg [9:0] caps_index;
	reg [31:0] caps_data;
	reg caps_fw_stall;
`ifdef SYNTH_KINTEX7
	reg caps_fw_stall_d0, caps_fw_stall_d1, caps_fw_stall_idx_lo, caps_fw_stall_idx_hi, caps_fw_stall_seq;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg caps_fw_stall_d0, caps_fw_stall_d1, caps_fw_stall_idx_lo, caps_fw_stall_idx_hi, caps_fw_stall_seq;
`else
	wire caps_fw_stall_d0 = caps_fw_stall;
	wire caps_fw_stall_d1 = caps_fw_stall;
	wire caps_fw_stall_idx_lo = caps_fw_stall;
	wire caps_fw_stall_idx_hi = caps_fw_stall;
	wire caps_fw_stall_seq = caps_fw_stall;
`endif
	wire [9:0] s_seq_caps_r_idx;
	wire [31:0] s_caps_r_data;

`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			caps_index <= 10'd0;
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
				caps_index <= sb_wdata[9:0];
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
			caps_index <= 10'd0;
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
				caps_index <= sb_wdata[9:0];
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
	reg [2:0] caps_fw_stall_b;
	reg caps_fw_stall_ridx_lo, caps_fw_stall_ridx_hi;
	reg [9:0] s_caps_r_idx_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			caps_index <= 10'd0;
			caps_data <= 32'd0;
			caps_fw_stall <= 1'b0;
			caps_fw_stall_ridx_lo <= 1'b0;
			caps_fw_stall_ridx_hi <= 1'b0;
			caps_fw_stall_b <= 3'd0;
			s_caps_r_idx_r <= 10'd0;
		end else begin
			caps_fw_stall <= 1'b0;
			caps_fw_stall_ridx_lo <= 1'b0;
			caps_fw_stall_ridx_hi <= 1'b0;
			caps_fw_stall_b <= 3'd0;
			if (sb_we && (sb_idx == 6'h34)) begin
				caps_index <= sb_wdata[9:0];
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
	reg [9:0] s_caps_r_idx_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			caps_index <= 10'd0;
			caps_data <= 32'd0;
			caps_fw_stall <= 1'b0;
			s_caps_r_idx_r <= 10'd0;
		end else begin
			caps_fw_stall <= 1'b0;
			if (sb_we && (sb_idx == 6'h34)) begin
				caps_index <= sb_wdata[9:0];
				caps_fw_stall <= 1'b1;
				s_caps_r_idx_r <= sb_wdata[9:0];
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
	wire [9:0] s_caps_r_idx;
	genvar gi_cr;
	generate
		for (gi_cr = 0; gi_cr < 10; gi_cr = gi_cr + 1) begin : g_caps_ridx_mux
			LUT3 #(.INIT(8'hCA)) u_crim (
				.I0(s_seq_caps_r_idx[gi_cr]), .I1(caps_index[gi_cr]),
				.I2(gi_cr < 5 ? caps_fw_stall_idx_lo : caps_fw_stall_idx_hi),
				.O(s_caps_r_idx[gi_cr])
			);
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [9:0] s_caps_r_idx;
	genvar gi_cr;
	generate
		for (gi_cr = 0; gi_cr < 10; gi_cr = gi_cr + 1) begin : g_caps_ridx_mux
			assign s_caps_r_idx[gi_cr] = |(((8'hCA) >> ({gi_cr < 5 ? caps_fw_stall_idx_lo : caps_fw_stall_idx_hi, caps_index[gi_cr], s_seq_caps_r_idx[gi_cr]})) & 1'b1);
		end
	endgenerate
`elsif SYNTH_ASIC
	wire [9:0] s_caps_r_idx = {
		caps_fw_stall_ridx_hi ? caps_index[9:5] : s_caps_r_idx_r[9:5],
		caps_fw_stall_ridx_lo ? caps_index[4:0] : s_caps_r_idx_r[4:0]
	};
`else
	wire [9:0] s_caps_r_idx = s_caps_r_idx_r;
`endif

	reg fault_log_en_r, fault_log_irq_pulse_r, cli_fault_clr_r, fw_fault_addr_ovr_v_r;
	reg fw_async_fault_r, mmu_cli_fault_pend_r;
	reg [3:0] fw_async_fault_kind_r;
	reg [15:0] fw_fault_syndrome_r;
	reg [63:0] fw_fault_addr_ovr_r;
	wire [31:0] cli_fault_info, cli_fault_sess;
	wire [63:0] cli_fault_addr;

	wire s_ev_halted, s_ev_fault;
`ifdef SYNTH_KINTEX7
	wire s_core_rst_n;
`else
	wire s_core_rst_n;
`endif
	always @(posedge clk or negedge s_core_rst_n) begin
		if (!s_core_rst_n) begin
			fault_log_en_r <= 1'b0;
			fault_log_irq_pulse_r <= 1'b0;
			cli_fault_clr_r <= 1'b0;
			fw_async_fault_r <= 1'b0;
			mmu_cli_fault_pend_r <= 1'b0;
			fw_async_fault_kind_r <= 4'd0;
			fw_fault_syndrome_r <= 16'd0;
			fw_fault_addr_ovr_v_r <= 1'b0;
			fw_fault_addr_ovr_r <= 64'd0;
		end else begin
			fault_log_irq_pulse_r <= 1'b0;
			cli_fault_clr_r <= 1'b0;
			fw_async_fault_r <= 1'b0;
			if (sb_we && (sb_idx == 6'h3C) && sb_wdata[0])
				mmu_cli_fault_pend_r <= 1'b0;
			else if (mmu_fault && (mmu_fault_session != 4'd0))
				mmu_cli_fault_pend_r <= 1'b1;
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
			if (sb_we && (sb_idx == 6'h19))
				fw_fault_syndrome_r <= sb_wdata[15:0];
			else if (s_ev_fault || fault_session_clear)
				fw_fault_syndrome_r <= 16'd0;
			if (sb_we && (sb_idx == 6'h1E)) begin
				fw_fault_addr_ovr_r[31:0] <= sb_wdata;
				fw_fault_addr_ovr_v_r <= 1'b1;
			end else if (sb_we && (sb_idx == 6'h1F)) begin
				fw_fault_addr_ovr_r[63:32] <= sb_wdata;
				fw_fault_addr_ovr_v_r <= 1'b1;
			end else if (s_ev_fault || fault_session_clear) begin
				fw_fault_addr_ovr_v_r <= 1'b0;
			end
		end
	end

	wire [31:0] s_ts_lo, s_ts_hi;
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
			6'h34: sb_rdata = {22'd0, caps_index};
			6'h35: sb_rdata = caps_data;
			6'h36: sb_rdata = s_boot_caps;
			6'h3E: sb_rdata = s_cap_dev_caps;
			6'h3F: sb_rdata = {24'd0, UNITS};
			default: sb_rdata = 32'd0;
			endcase
		end
	end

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
		.DC_FIXED_VGA(DC_FIXED_VGA),
		.HAS_TU(HAS_TU),
		.TU_BILINEAR(TU_BILINEAR),
		.HAS_FFILT(HAS_FFILT),
		.HAS_ROP(HAS_ROP),
		.HAS_ROP_PACK(HAS_ROP_PACK),
		.HAS_D16(HAS_D16),
		.HAS_D24S8(HAS_D24S8),
		.HAS_D32F(HAS_D32F),
		.HAS_STENCIL(HAS_STENCIL),
		.HAS_D32S8(HAS_D32S8),
		.HAS_S8(HAS_S8),
		.HAS_FBLEND(HAS_FBLEND),
		.HAS_VF(HAS_VF),
		.HAS_RX(HAS_RX),
		.HAS_TEX_ARRAY(HAS_TEX_ARRAY),
		.HAS_TEX_3D_CUBE(HAS_TEX_3D_CUBE),
		.HAS_SEAMLESS_CUBE(HAS_SEAMLESS_CUBE),
		.HAS_TEX_TRILINEAR(HAS_TEX_TRILINEAR),
		.HAS_TEX_MIPMAP(HAS_TEX_MIPMAP),
		.HAS_FMT_SRGB(HAS_FMT_SRGB),
		.HAS_FMT_RGB565(HAS_FMT_RGB565),
		.HAS_MESH(HAS_MESH),
		.HAS_ETC(HAS_ETC),
		.HAS_BC(HAS_BC),
		.HAS_BC6H(HAS_BC6H),
		.HAS_BC7(HAS_BC7),
		.MS4(MS4),
		.HAS_PROT(HAS_PROT),
		.PROT_SLOTS(PROT_SLOTS),
		.PROT_GRANTS(PROT_GRANTS),
		.HAS_INDIRECT_DRAW(HAS_INDIRECT_DRAW),
		.HAS_SECONDARY_RING(HAS_SECONDARY_RING),
		.HAS_HW_WALKER(HAS_HW_WALKER),
		.HAS_DBG(HAS_DBG),
		.HAS_BOOT_DISP(HAS_BOOT_DISP),
		.XCAP_MASK(XCAP_BLOCK),
		.PERF_SRC(32'hFFFF0801),
		.RX_ENABLE_CPOLY(RX_ENABLE_CPOLY),
		.RX_ENABLE_POLYGON_MODE(RX_ENABLE_POLYGON_MODE),
		.RX_ENABLE_EARLY_Z(RX_ENABLE_EARLY_Z),
		.RX_COARSE_SCAN(RX_COARSE_SCAN),
		.ROP_ENABLE_LOGICOP(ROP_ENABLE_LOGICOP),
		.ROP_DUAL_SOURCE(ROP_DUAL_SOURCE),
		.GHCI_MINOR(GHCI_MINOR),
		.VK13_PROFILE(VK13_PROFILE),
		.MAX_VIEWPORTS(MAX_VIEWPORTS),
		.MAX_FB_LAYERS(MAX_FB_LAYERS),
		.NUM_DC(NUM_DC),
		.ENABLE_EDS(ENABLE_EDS),
		.ENABLE_DISPATCH_BASE(ENABLE_DISPATCH_BASE),
		.ENABLE_TEXEL_BUFFER(ENABLE_TEXEL_BUFFER),
		.ENABLE_DS_RESOLVE(ENABLE_DS_RESOLVE),
		.ENABLE_OPT_STORAGE_IMAGE(ENABLE_OPT_STORAGE_IMAGE),
		.ENABLE_SYNC2(ENABLE_SYNC2),
		.ENABLE_DEPTH_BOUNDS(ENABLE_DEPTH_BOUNDS),
		.ENABLE_DYNAMIC_RENDERING(ENABLE_DYNAMIC_RENDERING),
		.ENABLE_SEPARATE_DS_LAYOUTS(ENABLE_SEPARATE_DS_LAYOUTS),
		.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX),
		.ENABLE_ZERO_INIT_WG_MEM(ENABLE_ZERO_INIT_WG_MEM),
		.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
		.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
		.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
		.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
		.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
		.ENABLE_ASTC(ENABLE_ASTC),
		.ENABLE_ASTC_HDR(ENABLE_ASTC_HDR),
		.ENABLE_SAMPLER_MINMAX(ENABLE_SAMPLER_MINMAX),
		.ENABLE_MIRROR_CLAMP_TO_EDGE(ENABLE_MIRROR_CLAMP_TO_EDGE),
		.ENABLE_SAMPLER_YCBCR(ENABLE_SAMPLER_YCBCR),
		.ENABLE_INLINE_UNIFORM_BLOCK(ENABLE_INLINE_UNIFORM_BLOCK),
		.ENABLE_MULTIVIEW(ENABLE_MULTIVIEW),
		.ENABLE_PROTECTED_MEMORY(ENABLE_PROTECTED_MEMORY),
		.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL),
		.ENABLE_DISP_PROTECTED(ENABLE_DISP_PROTECTED),
		.HAS_L2(HAS_L2),
		.L2_WAYS(L2_WAYS),
		.L2_SET_W(L2_SET_W),
		.TU_L1_CACHE_KB(TU_L1_CACHE_KB),
		.LINE_BYTES(LINE_BYTES)
	) u_caps (
		.clk(clk),
		.rst_n(rst_n),
		.r_idx(s_caps_r_idx),
		.r_data(s_caps_r_data),
		.cap_dwords_out(),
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
	wire s_ev_wdt;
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
		.HAS_BC6H(HAS_BC6H),
		.HAS_BC7(HAS_BC7),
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
		.MRT_COUNT(MRT_COUNT),
		.GHCI_MINOR(GHCI_MINOR),
		.ENABLE_PROTECTED_MEMORY(HAS_PMEM_EFF)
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
		.x_rdata(x_rdata | cpu_hcr_rdata), .perf_busy({2'd0, !mc_idle, blt_busy}),
		.perf_reset(s_perf_reset), .win_en(win_en),
		.diag_cp_pc(diag_cp_pc), .diag_cp_status(diag_cp_status), .diag_pipe_fsm(diag_pipe_fsm), .diag_snap(s_ev_wdt),
		.cap_boot_caps(s_boot_caps),
		.disp_takeover(s_disp_takeover),
		.timestamp_lo(s_ts_lo), .timestamp_hi(s_ts_hi)
	);

	/* Control: state machine, RESET order, watchdog, faults. */
	wire [3:0] s_mc_flush_rep;
	wire [2:0] s_mc_flush_state_rep;
	wire [3:0] s_cp_state;
	wire [2:0] s_lc_state;
	wire [2:0] s_host_kick;
	wire s_replay_busy;
	wire s_ring_empty, s_retire, s_ring_busy, s_seq_busy, s_cmd_active;
	wire [3:0] s_seq_st;
	wire s_lock_fault;
	wire s_dbg_done, s_dbg_busy;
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

`ifdef SYNTH_KINTEX7
	wire s_core_rst_inv;
	LUT1 #(.INIT(2'h1)) u_top_rst_inv (.I0(s_core_rst_n), .O(s_core_rst_inv));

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
	always @(posedge clk or negedge s_core_rst_n) begin
		if (!s_core_rst_n) begin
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

	wire [15:0] s_seq_bound_sess_16;
	wire s_seq_sess_open_p, s_seq_sess_close_p, s_seq_bsess_p;
	wire [15:0] s_seq_sess_op_id;
	reg [31:0] bind_epoch_r;
	wire [31:0] bind_epoch_next;
	am_add #(.W(32)) u_bind_epoch_add (.a(bind_epoch_r), .b(32'd1), .ci(1'b0), .s(bind_epoch_next), .co());
	assign bind_epoch = bind_epoch_r;
	wire s_uop_we;
	wire [9:0] s_uop_idx;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			bind_epoch_r <= 32'd0;
		else if (s_seq_bsess_p || (s_uop_we && (s_uop_idx == 10'h1FC)))
			bind_epoch_r <= bind_epoch_next;
	end
	wire [31:0] s_uop_wdata;
	wire [15:0] eff_bound_sess_16;
	wire        eff_bound_sess_nz;
	wire [4:0]  active_slot_5;
	wire        bound_sess_closed_w;
	genvar sc_g;
	generate
	if ((HAS_HW_WALKER != 0) || (HAS_PROT != 0)) begin : g_sess_cam
`ifdef SYNTH_KINTEX_ULTRASCALE
		(* max_fanout = 8 *)
`endif
		reg [15:0] fw_bound_sess_r;
`ifdef SYNTH_KINTEX_ULTRASCALE
		(* max_fanout = 8 *) reg fw_bound_sess_nz_r;
		assign eff_bound_sess_nz = fw_bound_sess_nz_r;
`else
		assign eff_bound_sess_nz = |eff_bound_sess_16;
`endif
		always @(posedge clk or negedge s_core_rst_n) begin
			if (!s_core_rst_n) begin
				fw_bound_sess_r <= 16'd0;
`ifdef SYNTH_KINTEX_ULTRASCALE
				fw_bound_sess_nz_r <= 1'b0;
`endif
			end else if (s_uop_we && (s_uop_idx == 10'h1FC)) begin
				fw_bound_sess_r <= s_uop_wdata[15:0];
`ifdef SYNTH_KINTEX_ULTRASCALE
				fw_bound_sess_nz_r <= |s_uop_wdata[15:0];
`endif
			end
		end
		assign eff_bound_sess_16 = fw_bound_sess_r;
		wire u_sess_open_p  = s_seq_sess_open_p  || (s_uop_we && (s_uop_idx == 10'h1FD));
		wire u_sess_close_p = s_seq_sess_close_p || (s_uop_we && (s_uop_idx == 10'h1FE));
		wire [15:0] u_sess_op_id = (s_uop_we && (s_uop_idx == 10'h1FD || s_uop_idx == 10'h1FE)) ? s_uop_wdata[15:0] : s_seq_sess_op_id;

		reg [30:1] sess_cam_v;
		reg [30:1] sess_faulted;
		reg [15:0] sess_cam_id [1:30];
		reg [4:0] sess_slot_hit, sess_slot_free;
		reg sess_cam_found, sess_cam_full;
`ifdef SYNTH_KINTEX_ULTRASCALE
		reg sess_cam_found_r;
		reg [30:1] sess_cam_match_r;
		(* max_fanout = 8 *) reg [4:0] sess_slot_hit_r;
		reg sess_faulted_hit_r;
		reg s_uop_1fd_we_r;
		reg [4:0] s_uop_1fd_slot_r;
		reg [15:0] s_uop_1fd_id_r;
		reg s_open_we_r, s_close_we_r;
		reg [15:0] s_open_id_r, s_close_id_r;
		reg s_open_hit_r, s_open_full_r;
		reg [4:0] s_open_free_r;
`endif
		integer sc_i;
		wire [30:1] sess_cam_match;
		for (sc_g = 1; sc_g <= 30; sc_g = sc_g + 1) begin : g_sc_match
			assign sess_cam_match[sc_g] = sess_cam_v[sc_g] && (sess_cam_id[sc_g] == eff_bound_sess_16);
		end
		always @(*) begin
			sess_cam_found = 1'b0;
			sess_cam_full = 1'b1;
			sess_slot_hit = 5'd0;
			sess_slot_free = 5'd0;
			for (sc_i = 30; sc_i >= 1; sc_i = sc_i - 1) begin
				if (!sess_cam_v[sc_i]) begin
					sess_slot_free = sc_i[4:0];
					sess_cam_full = 1'b0;
				end
`ifdef SYNTH_KINTEX_ULTRASCALE
				if (sess_cam_match_r[sc_i]) begin
`else
				if (sess_cam_match[sc_i]) begin
`endif
					sess_cam_found = 1'b1;
					sess_slot_hit = sc_i[4:0];
				end
			end
		end
		always @(posedge clk or negedge s_core_rst_n) begin
			if (!s_core_rst_n) begin
				sess_cam_v <= 30'd0;
				sess_faulted <= 30'd0;
				for (sc_i = 1; sc_i <= 30; sc_i = sc_i + 1)
					sess_cam_id[sc_i] <= 16'd0;
`ifdef SYNTH_KINTEX_ULTRASCALE
				sess_cam_match_r <= 30'd0;
				sess_cam_found_r <= 1'b0;
				sess_slot_hit_r    <= 5'd0;
				sess_faulted_hit_r <= 1'b0;
				s_uop_1fd_we_r   <= 1'b0;
				s_uop_1fd_slot_r <= 5'd0;
				s_uop_1fd_id_r   <= 16'd0;
				s_open_we_r      <= 1'b0;
				s_open_id_r      <= 16'd0;
				s_close_we_r     <= 1'b0;
				s_close_id_r     <= 16'd0;
				s_open_hit_r     <= 1'b0;
				s_open_full_r    <= 1'b0;
				s_open_free_r    <= 5'd0;
`endif
			end else begin
`ifdef SYNTH_KINTEX_ULTRASCALE
				sess_cam_match_r <= sess_cam_match;
				sess_cam_found_r <= sess_cam_found;
				sess_slot_hit_r    <= sess_slot_hit;
				sess_faulted_hit_r <= sess_faulted[sess_slot_hit];
				s_uop_1fd_we_r   <= (s_uop_we && (s_uop_idx == 10'h1FD)) && (|s_uop_wdata[20:16]) && (s_uop_wdata[20:16] <= 5'd30) && (|s_uop_wdata[15:0]);
				s_uop_1fd_slot_r <= s_uop_wdata[20:16];
				s_uop_1fd_id_r   <= s_uop_wdata[15:0];
				s_open_we_r      <= s_seq_sess_open_p && (|s_seq_sess_op_id);
				s_open_id_r      <= s_seq_sess_op_id;
				s_close_we_r     <= u_sess_close_p;
				s_close_id_r     <= u_sess_op_id;
				begin : g_cam_open_pre
					reg open_hit_c, open_full_c;
					reg [4:0] open_free_c;
					open_hit_c = 1'b0;
					open_full_c = 1'b1;
					open_free_c = 5'd0;
					for (sc_i = ((HAS_HW_WALKER != 0) ? 15 : 30); sc_i >= 1; sc_i = sc_i - 1) begin
						if (!sess_cam_v[sc_i]) begin
							open_free_c = sc_i[4:0];
							open_full_c = 1'b0;
						end
						if (sess_cam_v[sc_i] && (sess_cam_id[sc_i] == s_seq_sess_op_id)) open_hit_c = 1'b1;
					end
					for (sc_i = 30; sc_i > 15; sc_i = sc_i - 1) begin
						if ((HAS_HW_WALKER != 0) && sess_cam_v[sc_i] && (sess_cam_id[sc_i] == s_seq_sess_op_id)) open_hit_c = 1'b1;
					end
					s_open_hit_r  <= open_hit_c;
					s_open_full_r <= open_full_c;
					s_open_free_r <= open_free_c;
				end
`endif
				if (fault_session_clear && (|fault_session_tag[4:0]) && (fault_session_tag <= 8'd30))
					sess_faulted[fault_session_tag[4:0]] <= 1'b1;
`ifdef SYNTH_KINTEX_ULTRASCALE
				if (s_close_we_r) begin
					for (sc_i = 1; sc_i <= 30; sc_i = sc_i + 1)
						if (sess_cam_v[sc_i] && (sess_cam_id[sc_i] == s_close_id_r)) begin
							sess_cam_v[sc_i] <= 1'b0;
							sess_faulted[sc_i] <= 1'b0;
						end
				end
				if (s_uop_1fd_we_r) begin
					sess_cam_v[s_uop_1fd_slot_r] <= 1'b1;
					sess_faulted[s_uop_1fd_slot_r] <= 1'b0;
					sess_cam_id[s_uop_1fd_slot_r] <= s_uop_1fd_id_r;
				end else if (s_open_we_r) begin
					if (!s_open_hit_r && !s_open_full_r) begin
						sess_cam_v[s_open_free_r] <= 1'b1;
						sess_faulted[s_open_free_r] <= 1'b0;
						sess_cam_id[s_open_free_r] <= s_open_id_r;
					end
				end
`else
				if (u_sess_close_p) begin
					for (sc_i = 1; sc_i <= 30; sc_i = sc_i + 1)
						if (sess_cam_v[sc_i] && (sess_cam_id[sc_i] == u_sess_op_id)) begin
							sess_cam_v[sc_i] <= 1'b0;
							sess_faulted[sc_i] <= 1'b0;
						end
				end else if ((s_uop_we && (s_uop_idx == 10'h1FD)) && (|s_uop_wdata[20:16]) && (s_uop_wdata[20:16] <= 5'd30) && (|s_uop_wdata[15:0])) begin
					sess_cam_v[s_uop_wdata[20:16]] <= 1'b1;
					sess_faulted[s_uop_wdata[20:16]] <= 1'b0;
					sess_cam_id[s_uop_wdata[20:16]] <= s_uop_wdata[15:0];
				end else if (s_seq_sess_open_p && (|s_seq_sess_op_id)) begin : g_cam_open
					reg open_hit, open_full;
					reg [4:0] open_free;
					open_hit = 1'b0;
					open_full = 1'b1;
					open_free = 5'd0;
					for (sc_i = ((HAS_HW_WALKER != 0) ? 15 : 30); sc_i >= 1; sc_i = sc_i - 1) begin
						if (!sess_cam_v[sc_i]) begin
							open_free = sc_i[4:0];
							open_full = 1'b0;
						end
						if (sess_cam_v[sc_i] && (sess_cam_id[sc_i] == s_seq_sess_op_id)) open_hit = 1'b1;
					end
					for (sc_i = 30; sc_i > 15; sc_i = sc_i - 1) begin
						if ((HAS_HW_WALKER != 0) && sess_cam_v[sc_i] && (sess_cam_id[sc_i] == s_seq_sess_op_id)) open_hit = 1'b1;
					end
					if (!open_hit && !open_full) begin
						sess_cam_v[open_free] <= 1'b1;
						sess_faulted[open_free] <= 1'b0;
						sess_cam_id[open_free] <= s_seq_sess_op_id;
					end
				end
`endif
			end
		end
`ifdef SYNTH_KINTEX_ULTRASCALE
		(* max_fanout = 8 *) reg [4:0] active_slot_5_r;
		(* max_fanout = 8 *) reg       bound_sess_closed_r;
		always @(posedge clk or negedge s_core_rst_n) begin
			if (!s_core_rst_n) begin
				active_slot_5_r     <= 5'd0;
				bound_sess_closed_r <= 1'b0;
			end else begin
				active_slot_5_r     <= (fw_bound_sess_nz_r && sess_cam_found_r) ? sess_slot_hit_r : 5'd0;
				bound_sess_closed_r <= fw_bound_sess_nz_r && (!sess_cam_found_r || sess_faulted_hit_r || ((HAS_HW_WALKER != 0) && sess_slot_hit_r[4]));
			end
		end
		assign active_slot_5 = active_slot_5_r;
		assign bound_sess_closed_w = bound_sess_closed_r;
`else
		assign active_slot_5 = (|eff_bound_sess_16 && sess_cam_found) ? sess_slot_hit : 5'd0;
		assign bound_sess_closed_w = (|eff_bound_sess_16) && (!sess_cam_found || sess_faulted[sess_slot_hit] || ((HAS_HW_WALKER != 0) && sess_slot_hit[4]));
`endif
		wire unused_sess_cam = &{1'b0, u_sess_open_p, sess_cam_full, sess_slot_free};
	end else begin : g_no_sess_cam
		assign eff_bound_sess_16 = 16'd0;
		assign eff_bound_sess_nz = 1'b0;
		assign active_slot_5 = 5'd0;
		assign bound_sess_closed_w = 1'b0;
		wire unused_no_sess = &{1'b0, s_seq_bound_sess_16, s_seq_sess_open_p, s_seq_sess_close_p,
			s_seq_sess_op_id, fault_session_clear, fault_session_tag};
	end
	endgenerate
	assign active_session = active_slot_5[3:0];
	assign active_sess_id = eff_bound_sess_16;

`ifdef SYNTH_KINTEX_ULTRASCALE
	wire s_disp_reset_busy, s_disp_reset_wait, s_disp_reset_pulse, s_cp_halted;
	(* max_fanout = 16 *) wire s_cp_faulted;
`else
	wire s_disp_reset_busy, s_disp_reset_wait, s_disp_reset_pulse, s_cp_halted, s_cp_faulted;
`endif
	assign s_disp_fault = 1'b0;
	assign s_disp_fault_kind = 4'd0;
	assign s_disp_fault_addr = 32'd0;
	assign s_disp_fault_tag = 8'd0;
	wire s_seq_fault_tag_nz;
	wire [7:0] seq_fault_slot_tag = (|s_seq_fault_tag) ?
		(eff_bound_sess_nz ? {3'd0, active_slot_5} : s_seq_fault_tag) : 8'd0;
	wire seq_fault_slot_tag_nz = s_seq_fault_tag_nz && (!eff_bound_sess_nz || (|active_slot_5));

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
		.C_DC(C_DC),
		.C_SU(C_SU),
		.HAS_PROT(HAS_PROT),
		.HAS_HW_WALKER(HAS_HW_WALKER),
		.VA_BITS(VA_BITS),
`ifdef SYNTH_ASIC
		.HAS_HCR_REP(1),
		.HAS_SF_REP(1),
`else
		.HAS_HCR_REP(0),
		.HAS_SF_REP(0),
`endif
		.USE_SRC_TAG_NZ(1)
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
		.mc_idle(mc_idle), .l2_idle(l2_idle), .units_busy(|{busy_ext[7:2], blt_busy}), .mc_bus_stall(mc_bus_stall), .mem_ready(mem_ready),
		.busy_in({busy_ext[7:2], blt_busy, cp_busy0_ctl}),
		.ring_empty(s_ring_empty), .ring_busy(ring_busy_ctl), .cmd_active(s_cmd_active || v_valid),
		.wdt_hold((!s_cmd_active && cpu_stall) || s_disp_wait || wdt_hold_fw),
		.replay_busy(s_replay_busy),
		.seq_st(s_seq_st), .f_busy(s_f_busy),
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
		.src_tag_nz({(|s_disp_fault_tag), (|x_fault_tag[15:8]), seq_fault_slot_tag_nz, 1'b0, (|x_fault_tag[7:0]),
			(|s_fence_fault_tag), 1'b0, seq_fault_slot_tag_nz, (|s_ring_fault_tag)}),
		.src_stage({4'd0, 4'd0, 4'd0, 4'd0, su_effective_stage, 4'd0, 4'd0, 4'd0, 4'd0}),
		.src_wr({1'b0, x_fault_wr[1], 1'b0, 1'b0, x_fault_wr[0], 1'b0, 1'b0, 1'b0, 1'b0}),
		.seq_fault_is_fw(u_fw && seq_fault_b[0] && !ring_fault_b[0]),
		.fault_log_en(fault_log_en_r),
		.fault_log_irq_pulse(fault_log_irq_pulse_r),
		.fw_fault_syndrome(fw_fault_syndrome_r),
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
		.cp_faulted(s_cp_faulted),
		.sess_abort(sess_abort)
	);

	assign core_rst_n = s_core_rst_n;
	assign mc_flush = s_mc_flush;
	assign mc_flush_rep = s_mc_flush_rep;
	wire s_f_valid, s_f_ready, s_f_irq, s_f_mem, s_f_flush, s_f_busy;
	assign l2_flush = s_f_flush;
	assign cp_halt = s_halt;
	assign cp_open = open_out;
	assign cp_idle = (s_lc_state == 3'd0) && (s_cp_state == 4'd0);

	/* The state register file. */
	wire [11:0] s_uop_we_state_rep;

	atg_cp_state #(
`ifdef SYNTH_ASIC
		.HAS_WE_REP(1),
		.HAS_REPLAY_REP(1),
`else
		.HAS_WE_REP(0),
		.HAS_REPLAY_REP(0),
`endif
		.HAS_ALIAS_RD(0)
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
	wire [7:0] s_i_rsp_tag;
	wire [SLB-1:0] s_i_rsp_rdata;

`ifdef SYNTH_KINTEX7
	reg amb_lock;
	reg [1:0] amb_lock_k;
	wire [1:0] amb_pick = s_i_req_valid[0] ? 2'd0 :
		s_i_req_valid[1] ? 2'd1 :
		s_i_req_valid[2] ? 2'd2 : 2'd3;
	wire [1:0] amb_k;
	LUT5 #(.INIT(32'hFF00_4545)) u_amb_k0 (
		.I0(s_i_req_valid[0]), .I1(s_i_req_valid[1]), .I2(s_i_req_valid[2]),
		.I3(amb_lock_k[0]), .I4(amb_lock), .O(amb_k[0])
	);
	LUT4 #(.INIT(16'hF011)) u_amb_k1 (
		.I0(s_i_req_valid[0]), .I1(s_i_req_valid[1]),
		.I2(amb_lock_k[1]), .I3(amb_lock), .O(amb_k[1])
	);
	wire amb_can = !req_valid_r || req_ready;
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			amb_lock <= 1'b0;
			amb_lock_k <= 2'd0;
		end else if (|s_i_req_valid) begin
			if (amb_can)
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
			LUT1 #(.INIT(2'h2)) u_akm0 (.I0(amb_k[0]), .O(amb_k0_m[gi_ak]));
			LUT1 #(.INIT(2'h2)) u_akm1 (.I0(amb_k[1]), .O(amb_k1_m[gi_ak]));
		end
		for (gi_ak = 0; gi_ak < 37; gi_ak = gi_ak + 1) begin : g_amb_k_buf
			LUT1 #(.INIT(2'h2)) u_ak0 (.I0(amb_k0_m[gi_ak / 13]), .O(amb_k0_b[gi_ak]));
			LUT1 #(.INIT(2'h2)) u_ak1 (.I0(amb_k1_m[gi_ak / 13]), .O(amb_k1_b[gi_ak]));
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
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			req_valid_r <= 1'b0;
			req_write_r <= 1'b0;
			req_line_r  <= {SLA_W{1'b0}};
			req_be_r    <= {LINE_BYTES{1'b0}};
			req_wdata_r <= {SLB{1'b0}};
			req_tag_r   <= 8'd0;
		end else if (amb_can) begin
			req_valid_r <= |s_i_req_valid;
			req_write_r <= amb_req_write;
			req_line_r  <= amb_req_line;
			req_be_r    <= amb_req_be;
			req_wdata_r <= amb_req_wdata;
			req_tag_r   <= amb_req_tag;
		end
	end
	assign req_valid = req_valid_r;
	assign req_write = req_write_r;
	assign req_line  = req_line_r;
	assign req_be    = req_be_r;
	assign req_wdata = req_wdata_r;
	assign req_tag   = req_tag_r;
	LUT4 #(.INIT(16'h1F00)) u_rdy0 (
		.I0(amb_lock_k[0]), .I1(amb_lock_k[1]), .I2(amb_lock), .I3(amb_can), .O(s_i_req_ready[0])
	);
	wire rdy1_lut;
	LUT5 #(.INIT(32'h202F_0000)) u_rdy1 (
		.I0(amb_lock_k[0]), .I1(amb_lock_k[1]), .I2(amb_lock), .I3(s_i_req_valid[0]), .I4(amb_can), .O(rdy1_lut)
	);
	assign s_i_req_ready[1] = rdy1_lut && s_i_req_valid[1];
	assign s_i_req_ready[2] = amb_can && ({amb_k1_b[20], amb_k0_b[20]} == 2'd2) && s_i_req_valid[2];
	assign s_i_req_ready[3] = amb_can && ({amb_k1_b[20], amb_k0_b[20]} == 2'd3) && s_i_req_valid[3];
	wire rsp_tag_hi_z;
	LUT6 #(.INIT(64'h0000000000000001)) u_rthz (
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
	assign amb_k[0] = |(((32'hFF00_4545) >> ({amb_lock, amb_lock_k[0], s_i_req_valid[2], s_i_req_valid[1], s_i_req_valid[0]})) & 1'b1);
	assign amb_k[1] = |(((16'hF011) >> ({amb_lock, amb_lock_k[1], s_i_req_valid[1], s_i_req_valid[0]})) & 1'b1);
	reg req_valid_r;
	wire amb_can = !req_valid_r || req_ready;
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			amb_lock <= 1'b0;
			amb_lock_k <= 2'd0;
		end else if (|s_i_req_valid) begin
			if (amb_can)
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

	(* extract_reset = "no" *) reg req_write_r;
	(* extract_reset = "no" *) reg [SLA_W-1:0] req_line_r;
	(* extract_reset = "no" *) reg [LINE_BYTES-1:0] req_be_r;
	reg [SLB-1:0] req_wdata_r;
	(* extract_reset = "no" *) reg [7:0] req_tag_r;
	always @(posedge clk or posedge cp_rst_high) begin
		if (cp_rst_high) begin
			req_valid_r <= 1'b0;
			req_write_r <= 1'b0;
			req_line_r  <= {SLA_W{1'b0}};
			req_be_r    <= {LINE_BYTES{1'b0}};
			req_tag_r   <= 8'd0;
		end else if (amb_can) begin
			req_valid_r <= |s_i_req_valid;
			req_write_r <= amb_req_write;
			req_line_r  <= amb_req_line;
			req_be_r    <= amb_req_be;
			req_tag_r   <= amb_req_tag;
		end
	end
	always @(posedge clk) begin
		if (amb_can)
			req_wdata_r <= amb_req_wdata;
	end
	assign req_valid = req_valid_r;
	assign req_write = req_write_r;
	assign req_line  = req_line_r;
	assign req_be    = req_be_r;
	assign req_wdata = req_wdata_r;
	assign req_tag   = req_tag_r;
	assign s_i_req_ready[0] = |(((16'h1F00) >> ({amb_can, amb_lock, amb_lock_k[1], amb_lock_k[0]})) & 1'b1);
	wire rdy1_lut;
	assign rdy1_lut = |(((32'h202F_0000) >> ({amb_can, s_i_req_valid[0], amb_lock, amb_lock_k[1], amb_lock_k[0]})) & 1'b1);
	assign s_i_req_ready[1] = rdy1_lut && s_i_req_valid[1];
	assign s_i_req_ready[2] = amb_can && ({amb_k1_b[20], amb_k0_b[20]} == 2'd2) && s_i_req_valid[2];
	assign s_i_req_ready[3] = amb_can && ({amb_k1_b[20], amb_k0_b[20]} == 2'd3) && s_i_req_valid[3];
	wire rsp_tag_hi_z;
	assign rsp_tag_hi_z = |(((64'h0000000000000001) >> ({rsp_tag[7], rsp_tag[6], rsp_tag[5], rsp_tag[4], rsp_tag[3], rsp_tag[2]})) & 1'b1);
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

	reg amb_lock_c, amb_lk0_c, amb_lk1_c;
	reg amb_out_v_c, amb_skid_v_c, amb_in_rdy_c;
	wire amb_c_inv = amb_lock_c || amb_any;
	wire [1:0] amb_c_k = amb_lock_c ? {amb_lk1_c, amb_lk0_c} : amb_pick;
	wire amb_c_skid_rdy = req_ready && amb_skid_v_c;
	wire amb_c_pass_ok  = req_ready || !amb_out_v_c;
	wire amb_c_in_rdy   = amb_c_inv && amb_in_rdy_c;
	wire amb_c_set_skid = !amb_skid_v_c && !amb_c_pass_ok && amb_c_in_rdy;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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

	reg [AMB_NTOP-1:0] amb_lock_t, amb_lk0_t, amb_lk1_t;
	reg [AMB_NTOP-1:0] amb_out_v_t, amb_skid_v_t, amb_in_rdy_t;
	wire [AMB_NTOP-1:0] amb_t_inv, amb_t_k0, amb_t_k1;
	wire [AMB_NTOP-1:0] amb_t_skid_rdy, amb_t_pass_ok, amb_t_in_rdy, amb_t_set_skid, amb_t_next_lock;

	reg [AMB_NGRP-1:0] amb_out_v_g, amb_skid_v_g, amb_in_rdy_g;
	wire [AMB_NGRP-1:0] amb_g_skid_rdy, amb_g_pass_ok, amb_g_in_rdy, amb_g_set_skid;

	reg [AMB_NSL-1:0] amb_lock_sl, amb_lk0_sl, amb_lk1_sl, amb_skid_v_sl;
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

	am_skid_usp #(.WIDTH(1 + SLA_W + LINE_BYTES + SLB + 8)) u_amb_skid (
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
	assign req_nocache = 1'b1;
	assign req_prot = 1'b0;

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

	wire s_n_valid_pre, s_n_ready_pre;
	wire [31:0] s_n_data_pre;
	wire s_n_valid_raw, s_n_ready_raw;
	wire [31:0] s_n_data_raw;

	am_skid_usp #(.WIDTH(32), .RST_DATA(0)) u_ring_out_skid (
		.clk(clk), .rst_n(s_core_rst_n),
		.in_valid(s_n_valid_pre), .in_ready(s_n_ready_pre), .in_data(s_n_data_pre),
		.out_valid(s_n_valid_raw), .out_ready(s_n_ready_raw), .out_data(s_n_data_raw)
	);

	wire [7:0] s_ring_v_tag;
	assign v_tag = (v_hdr[7:0] != 8'd0) ? {3'd0, active_slot_5} : s_ring_v_tag;
	atg_cp_ring #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.CLASS_V(1),
		.GHCI_ONLY(1),
		.HAS_SECONDARY_RING(HAS_SECONDARY_RING),
		.GHCI_MINOR(GHCI_MINOR),
		.HAS_PMEM(HAS_PMEM_EFF),
`ifdef SYNTH_ASIC
		.HAS_HCR_REP(1)
`else
		.HAS_HCR_REP(0)
`endif
	) u_ring (
		.clk(clk), .rst_n(rst_n), .core_rst_n(s_core_rst_n),
		.fw_prot_zero_done(fw_prot_zero_done),
		.hcr_we(hcr_we_ring), .hcr_widx(hcr_widx_ring), .hcr_wdata(reg_wdata_ring),
		.hcr_wmask(hcr_wmask_ring), .hcr_ridx(hcr_ridx_ring),
`ifdef SYNTH_ASIC
		.hcr_ridx_rep(s_hcr_ridx_ring_rep),
`else
		.hcr_ridx_rep(60'd0),
`endif
		.hcr_rdata(s_ring_rdata),
		.run(s_run), .halt(s_halt), .step(s_step), .open(open_ring),
		.n_valid(s_n_valid_pre), .n_ready(s_n_ready_pre), .n_data(s_n_data_pre), .n_last(s_n_last),
		.v_valid(v_valid), .v_addr(v_addr), .v_addr_hi(v_addr_hi), .v_dwords(v_dwords), .v_tag(s_ring_v_tag),
		.v_hdr(v_hdr), .v_done(v_done_ring),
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
	(* extract_reset = "no" *) reg [31:0] rs_out_data, rs_skid_data;
	wire [1:0] rs_load_out_b, rs_load_skid_b, rs_skid_sel_b;
	wire rs_load_skid_raw = s_n_valid_raw && rs_in_ready;
	LUT4 #(.INIT(16'hCCD0)) u_rslo0 (
		.I0(rs_out_valid), .I1(s_n_ready), .I2(s_n_valid_raw), .I3(rs_skid_valid), .O(rs_load_out_b[0])
	);
	LUT4 #(.INIT(16'hCCD0)) u_rslo1 (
		.I0(rs_out_valid), .I1(s_n_ready), .I2(s_n_valid_raw), .I3(rs_skid_valid), .O(rs_load_out_b[1])
	);
	LUT1 #(.INIT(2'h2)) u_rsls0 (.I0(rs_load_skid_raw), .O(rs_load_skid_b[0]));
	LUT1 #(.INIT(2'h2)) u_rsls1 (.I0(rs_load_skid_raw), .O(rs_load_skid_b[1]));
	LUT1 #(.INIT(2'h2)) u_rsss0 (.I0(rs_skid_valid),    .O(rs_skid_sel_b[0]));
	LUT1 #(.INIT(2'h2)) u_rsss1 (.I0(rs_skid_valid),    .O(rs_skid_sel_b[1]));

	wire [31:0] rs_out_next;
	genvar gi_rso;
	generate
		for (gi_rso = 0; gi_rso < 32; gi_rso = gi_rso + 1) begin : g_rs_out_mux
			LUT3 #(.INIT(8'hCA)) u_rsom (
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
	(* extract_reset = "no" *) reg [31:0] rs_out_data, rs_skid_data;
	wire [1:0] rs_load_out_b, rs_load_skid_b, rs_skid_sel_b;
	wire rs_load_skid_raw = s_n_valid_raw && rs_in_ready;
	assign rs_load_out_b[0] = |(((16'hCCD0) >> ({rs_skid_valid, s_n_valid_raw, s_n_ready, rs_out_valid})) & 1'b1);
	assign rs_load_out_b[1] = |(((16'hCCD0) >> ({rs_skid_valid, s_n_valid_raw, s_n_ready, rs_out_valid})) & 1'b1);
	assign rs_load_skid_b[0] = rs_load_skid_raw;
	assign rs_load_skid_b[1] = rs_load_skid_raw;
	assign rs_skid_sel_b[0] = rs_skid_valid;
	assign rs_skid_sel_b[1] = rs_skid_valid;

	wire [31:0] rs_out_next;
	genvar gi_rso;
	generate
		for (gi_rso = 0; gi_rso < 32; gi_rso = gi_rso + 1) begin : g_rs_out_mux
			assign rs_out_next[gi_rso] = rs_skid_sel_b[gi_rso >= 16 ? 1 : 0] ? rs_skid_data[gi_rso] : s_n_data_raw[gi_rso];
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
	reg [7:0] rs_out_valid_b, rs_skid_valid_b;
	reg [31:0] rs_out_data, rs_skid_data;
	wire [7:0] rs_load_out_b = {8{s_n_ready}} | ~rs_out_valid_b;
	wire       rs_stall_g    = rs_skid_valid_b[0] || (rs_out_valid_b[0] && s_n_valid_raw && rs_in_ready);
	genvar gi_rs;
	generate
		for (gi_rs = 0; gi_rs < 8; gi_rs = gi_rs + 1) begin : g_rs_b
			always @(posedge clk or negedge s_core_rst_n) begin
				if (!s_core_rst_n) begin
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
	always @(posedge clk or negedge s_core_rst_n) begin
		if (!s_core_rst_n)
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
	always @(posedge clk or negedge s_core_rst_n) begin
		if (!s_core_rst_n) begin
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
	wire [1:0] s_f_op;
	wire [63:0] s_f_addr;
	wire [31:0] s_f_value, s_f_aux;
	wire lc_halting, lc_halted, s_seq_abort, s_seq_abort_seq;
	wire unused_lc_st = &{1'b0, s_lc_state};
	/*
	 * The units' busy bits towards the sequencer, registered at the CP:
	 * busy_ext[7:2] and blt_busy (bit 0).  A unit's kick (and a STATE write
	 * of the TU) is ORed in, so the sequencer sees a unit busy no later
	 * than from the unregistered bits; the bit falls one cycle later.
	 */
	reg [6:0] seq_busy_r;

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
	always @(posedge clk or negedge s_core_rst_n) begin
		if (!s_core_rst_n) begin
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
	wire s_seq_halt = (lc_halting && !fw_active_eff) || s_seq_abort || (lc_halted && !step_active && !s_step);
	wire step_hold_n_w = !s_seq_halt;
	wire s_seq_halt_a_n = !s_seq_halt;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire s_seq_halt = (lc_halting && !fw_active_eff) || s_seq_abort || (lc_halted && !step_active && !s_step);
	wire step_hold_n_w = !s_seq_halt;
	wire s_seq_halt_a_n = !s_seq_halt;
`else
	wire step_hold_n_w  = !(lc_halted && !(step_active | s_step));
	wire s_seq_halt_a_n = !((lc_halting && !fw_active_eff) | s_seq_abort);
	wire s_seq_halt     = !(s_seq_halt_a_n & step_hold_n_w);
`endif

	wire s_fw_valid, s_fw_ready, s_fw_skid_valid;
	wire [31:0] s_fw_data;
	wire [6:0] s_fw_side;

`ifdef SYNTH_KINTEX7
	reg        fw_in_ready, fw_out_valid, fw_skid_valid;
	(* extract_reset = "no" *) reg [31:0] fw_out_data, fw_skid_data;
	(* extract_reset = "no" *) reg [6:0] fw_out_side, fw_skid_side;
	wire [6:0] fw_side_next = fw_skid_sel_b[0] ? fw_skid_side : fw_side;
	wire [1:0] fw_load_out_b, fw_load_skid_b, fw_skid_sel_b;
	wire fw_load_skid_raw = fw_valid && fw_in_ready;
	LUT4 #(.INIT(16'hCCD0)) u_fwlo0 (
		.I0(fw_out_valid), .I1(s_fw_ready), .I2(fw_valid), .I3(fw_skid_valid), .O(fw_load_out_b[0])
	);
	LUT4 #(.INIT(16'hCCD0)) u_fwlo1 (
		.I0(fw_out_valid), .I1(s_fw_ready), .I2(fw_valid), .I3(fw_skid_valid), .O(fw_load_out_b[1])
	);
	LUT1 #(.INIT(2'h2)) u_fwls0 (.I0(fw_load_skid_raw), .O(fw_load_skid_b[0]));
	LUT1 #(.INIT(2'h2)) u_fwls1 (.I0(fw_load_skid_raw), .O(fw_load_skid_b[1]));
	LUT1 #(.INIT(2'h2)) u_fwss0 (.I0(fw_skid_valid),    .O(fw_skid_sel_b[0]));
	LUT1 #(.INIT(2'h2)) u_fwss1 (.I0(fw_skid_valid),    .O(fw_skid_sel_b[1]));

	wire [31:0] fw_out_next;
	genvar gi_fwo;
	generate
		for (gi_fwo = 0; gi_fwo < 32; gi_fwo = gi_fwo + 1) begin : g_fw_out_mux
			LUT3 #(.INIT(8'hCA)) u_fwom (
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
	assign s_fw_skid_valid = fw_skid_valid;
	assign s_fw_data  = fw_out_data;
	assign s_fw_side  = fw_out_side;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg        fw_in_ready, fw_out_valid, fw_skid_valid;
	(* extract_reset = "no" *) reg [31:0] fw_out_data, fw_skid_data;
	(* extract_reset = "no" *) reg [6:0] fw_out_side, fw_skid_side;
	wire [1:0] fw_load_out_b, fw_load_skid_b, fw_skid_sel_b;
	wire [6:0] fw_side_next = fw_skid_sel_b[0] ? fw_skid_side : fw_side;
	wire fw_load_skid_raw = fw_valid && fw_in_ready;
	assign fw_load_out_b[0] = |(((16'hCCD0) >> ({fw_skid_valid, fw_valid, s_fw_ready, fw_out_valid})) & 1'b1);
	assign fw_load_out_b[1] = |(((16'hCCD0) >> ({fw_skid_valid, fw_valid, s_fw_ready, fw_out_valid})) & 1'b1);
	assign fw_load_skid_b[0] = fw_load_skid_raw;
	assign fw_load_skid_b[1] = fw_load_skid_raw;
	assign fw_skid_sel_b[0] = fw_skid_valid;
	assign fw_skid_sel_b[1] = fw_skid_valid;

	wire [31:0] fw_out_next;
	genvar gi_fwo;
	generate
		for (gi_fwo = 0; gi_fwo < 32; gi_fwo = gi_fwo + 1) begin : g_fw_out_mux
			assign fw_out_next[gi_fwo] = fw_skid_sel_b[gi_fwo >= 16 ? 1 : 0] ? fw_skid_data[gi_fwo] : fw_data[gi_fwo];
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
	assign s_fw_skid_valid = fw_skid_valid;
	assign s_fw_data  = fw_out_data;
	assign s_fw_side  = fw_out_side;
`elsif SYNTH_ASIC
	reg        fw_in_ready;
	reg [9:0] fw_out_valid_b, fw_skid_valid_b;
	reg [31:0] fw_out_data, fw_skid_data;
	reg [6:0]  fw_out_side, fw_skid_side;
	wire [9:0] fw_load_out_b = {10{s_fw_ready}} | ~fw_out_valid_b;
	wire       fw_stall_g    = fw_skid_valid_b[0] || (fw_out_valid_b[0] && fw_valid && fw_in_ready);
	genvar gi_fw;
	generate
		for (gi_fw = 0; gi_fw < 8; gi_fw = gi_fw + 1) begin : g_fw_b
			always @(posedge clk or negedge s_core_rst_n) begin
				if (!s_core_rst_n) begin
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
	always @(posedge clk or negedge s_core_rst_n) begin
		if (!s_core_rst_n) begin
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
	assign s_fw_skid_valid = fw_skid_valid_b[0];
	assign s_fw_data  = fw_out_data;
	assign s_fw_side  = fw_out_side;
`else
	reg        fw_in_ready, fw_out_valid, fw_skid_valid;
	reg [31:0] fw_out_data, fw_skid_data;
	reg [6:0]  fw_out_side, fw_skid_side;
	wire       fw_load_out = s_fw_ready || !fw_out_valid;
	wire       fw_stall_g  = fw_skid_valid || (fw_out_valid && fw_valid && fw_in_ready);
	always @(posedge clk or negedge s_core_rst_n) begin
		if (!s_core_rst_n) begin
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
	assign s_fw_skid_valid = fw_skid_valid;
	assign s_fw_data  = fw_out_data;
	assign s_fw_side  = fw_out_side;
`endif

	/* Hold class-V packet completion until UOP_FIFO, fw skid, and sequencer drain. */
	reg v_done_pend_r;
	wire fw_buf_busy   = s_fw_valid || s_fw_skid_valid || fw_valid;
	wire v_done_req    = (v_done && v_valid) || v_done_pend_r;
	assign v_done_ring   = v_done_req && !fw_buf_busy && !s_seq_busy;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *) wire fw_active_eff_w = fw_active || v_done_req;
	assign fw_active_eff = fw_active_eff_w;
`else
	assign fw_active_eff = fw_active || v_done_req;
`endif
`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv)
			v_done_pend_r <= 1'b0;
		else if (v_done_ring)
			v_done_pend_r <= 1'b0;
		else if (v_done && v_valid)
			v_done_pend_r <= 1'b1;
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge s_core_rst_inv) begin
		if (s_core_rst_inv)
			v_done_pend_r <= 1'b0;
		else if (v_done_ring)
			v_done_pend_r <= 1'b0;
		else if (v_done && v_valid)
			v_done_pend_r <= 1'b1;
	end
`else
	always @(posedge clk or negedge s_core_rst_n) begin
		if (!s_core_rst_n)
			v_done_pend_r <= 1'b0;
		else if (v_done_ring)
			v_done_pend_r <= 1'b0;
		else if (v_done && v_valid)
			v_done_pend_r <= 1'b1;
	end
`endif

	wire s_f_addr_oob_pre;
	wire s_seq_cs_mesh;
	wire s_disp_pkt_clr, s_disp_pay_we, s_disp_enq_valid, s_disp_enq_ready;
	wire s_disp_pkt_invalid, s_disp_pkt_absent;
	wire [3:0] s_disp_pay_idx;
	wire [31:0] s_disp_pay_data, s_disp_hdr;
	wire s_cli_fault_pending = cli_fault_sess[0] || fault_session_clear ||
		(mmu_fault && (mmu_fault_session != 4'd0)) || mmu_cli_fault_pend_r;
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
		.HAS_INDIRECT_DRAW(HAS_INDIRECT_DRAW),
		.GHCI_ONLY(1),
		.GHCI_MINOR(GHCI_MINOR),
		.ENABLE_SYNC2(ENABLE_SYNC2),
		.ENABLE_INLINE_UNIFORM_BLOCK(ENABLE_INLINE_UNIFORM_BLOCK),
		.MAX_VIEWPORTS(MAX_VIEWPORTS),
		.CAP_DWORDS(CAP_DWORDS),
		.ADDR_W(ADDR_W)
	) u_seq (
		.clk(clk), .rst_n(s_core_rst_n),
		.n_valid(s_n_valid), .n_ready(s_n_ready), .n_data(s_n_data),
		.fw_valid(s_fw_valid), .fw_ready(s_fw_ready), .fw_data(s_fw_data),
		.fw_active(fw_act_b[0]), .fw_side(s_fw_side), .halt(s_seq_halt), .seq_abort(s_seq_abort_seq),
		.uop_we(s_uop_we), .uop_we_state_rep(s_uop_we_state_rep), .uop_idx(s_uop_idx), .uop_wdata(s_uop_wdata),
		.kick(s_kick), .kick_code(s_kick_code), .cs_mesh(s_seq_cs_mesh), .inv(s_seq_inv),
		.busy_in({s_disp_wait, seq_busy_r, busy_ext[0]}), .vsync(vsync),
		.l2_flush_done(l2_flush_done), .l2_idle(l2_idle), .rop_wait(rop_wait),
		.f_valid(s_f_valid), .f_ready(s_f_ready), .f_op(s_f_op), .f_addr(s_f_addr),
		.f_value(s_f_value), .f_aux(s_f_aux), .f_irq(s_f_irq),
		.f_mem(s_f_mem), .f_flush(s_f_flush), .f_64(s_f_64), .f_addr_oob_pre(s_f_addr_oob_pre), .f_busy(s_f_busy),
		.occ_count(occ_count), .occ_clear(s_seq_occ_clear),
		.busy(s_seq_busy), .cmd_active(s_cmd_active), .seq_st(s_seq_st),
		.fault(s_seq_fault), .fault_rep(s_seq_fault_rep), .fault_kind(s_seq_fault_kind), .fault_addr(s_seq_fault_addr),
		.fault_tag(s_seq_fault_tag), .fault_tag_nz(s_seq_fault_tag_nz),
		.u_fw(u_fw), .u_side(u_side), .u_req(u_req), .u_ok(u_ok), .u_active(u_active),
		.caps_r_idx(s_seq_caps_r_idx),
		.caps_r_data(s_caps_r_data),
		.caps_fw_stall(caps_fw_stall_seq),
		.bound_session(s_seq_bound_sess_16),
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
		.desc_inval(desc_inval),
		.cli_fault_pending(s_cli_fault_pending)
	);
	assign u_tag = eff_bound_sess_nz ? {3'd0, active_slot_5} : s_seq_fault_tag;

	/* The kick codes (atg_cp_seq's K_*). */
	reg blt_kick_r, draw_kick_r, cs_kick_r, cs_mesh_r, lc_kick_r, raw_kick_r, occ_clear_r;
	reg perf_reset_r, kick_flip_r, kick_idle_r;
	reg [3:0] inv_r;
	/* The STATE writes after which the TU is busy (as in the TU's own busy bit towards the CP). */
	wire seq_tu_st_hit = st_we && ((st_idx[9:8] == 2'b10) ||
		(!st_idx[9] && (st_idx[8] ? (!st_idx[7] || (st_idx[6:4] == 3'd0)) : (st_idx[7] && (|st_idx[6:4])))));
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
	always @(posedge clk or negedge s_core_rst_n) begin
		if (!s_core_rst_n) begin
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
			seq_busy_r   <= 7'd0;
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
			seq_busy_r   <= {busy_ext[7],
				busy_ext[6] || cs_kick_r || lc_kick_r,
				busy_ext[5] || seq_tu_st_hit,
				busy_ext[4],
				busy_ext[3] || raw_kick_r,
				busy_ext[2] || draw_kick_r,
				blt_busy || blt_kick_r};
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

	wire s_f_ready_raw;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire f_addr_oob_raw = !(s_f_op == 2'd0 && !s_f_mem) && (ADDR_W < 64) && s_f_addr_oob_pre;
	(* max_fanout = 8 *) wire f_addr_oob = s_f_valid && f_addr_oob_raw;
	(* max_fanout = 8 *) wire s_f_ready_ku = s_f_ready_raw && !f_addr_oob_raw;
	assign s_f_ready = s_f_ready_ku;
`else
	wire f_addr_oob = s_f_valid && !(s_f_op == 2'd0 && !s_f_mem) && (ADDR_W < 64) && (|(s_f_addr >> ADDR_W));
	assign s_f_ready = s_f_ready_raw && !f_addr_oob;
`endif
	assign s_fence_fault = s_fence_fault_raw || f_addr_oob;
	assign s_fence_fault_rep = s_fence_fault_rep_raw | {7{f_addr_oob}};
	assign s_fence_fault_kind = f_addr_oob ? GHCI_FAULT_KIND_AXI_ERROR : s_fence_fault_kind_raw;
	assign s_fence_fault_addr = f_addr_oob ? s_f_addr[31:0] : s_fence_fault_addr_raw;
	assign s_fence_fault_addr_hi = f_addr_oob ? s_f_addr[63:32] : s_fence_fault_addr_hi_raw;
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
			.FIXED_VGA(DC_FIXED_VGA), .VGA_PCLK_KHZ(DC_VGA_PCLK_KHZ),
			.LOCAL_BASE(LOCAL_BASE), .LOCAL_BYTES(LOCAL_BYTES),
			.HOST_LIMIT(HOST_LIMIT),
			.NUM_DC(NUM_DC),
			.HAS_PMEM(HAS_PMEM_EFF),
			.CAP_DISP_PROTECTED(CAP_DISP_PROT_EFF)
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
			.prot_chk_valid(disp_prot_chk_valid),
			.prot_chk_pa(disp_prot_chk_pa),
			.prot_chk_ready(disp_prot_chk_ready),
			.prot_chk_hit(disp_prot_chk_hit),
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
		assign d_we = {NUM_DC{1'b0}};
		assign d_idx = 6'd0;
		assign d_wdata = 32'd0;
		assign d_wmask = 32'd0;
		assign d_ridx = 6'd0;
		assign flip_valid = {NUM_DC{1'b0}};
		assign flip_plane = 1'b0;
		assign flip_base = 32'd0;
		assign dc_err = {(NUM_DC*2){1'b0}};
		assign disp_prot_chk_valid = 1'b0;
		assign disp_prot_chk_pa = {ADDR_W{1'b0}};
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
			s_ts_lo, s_ts_hi, disp_prot_chk_ready, disp_prot_chk_hit};
	end
	endgenerate

	/* Indirect draw fetcher */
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

	atg_cpu #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.IMEM_WORDS(CPU_IMEM_WORDS), .DMEM_WORDS(CPU_DMEM_WORDS),
		.IMEM_INIT(CPU_IMEM_INIT), .DMEM_INIT(CPU_DMEM_INIT),
		.DMEM_INIT_B0(CPU_DMEM_INIT_B0), .DMEM_INIT_B1(CPU_DMEM_INIT_B1),
		.DMEM_INIT_B2(CPU_DMEM_INIT_B2), .DMEM_INIT_B3(CPU_DMEM_INIT_B3)
	) cpu (
		.clk(clk), .rst_n(s_core_rst_n), .por_n(rst_n),
		.hcr_we(hcr_we), .hcr_widx(hcr_widx), .hcr_wdata(hcr_wdata),
		.hcr_wmask(hcr_wmask), .hcr_ridx(hcr_ridx), .hcr_rdata(cpu_hcr_rdata),
		.v_valid(v_valid), .v_addr(v_addr), .v_addr_hi(v_addr_hi), .v_dwords(v_dwords), .v_tag(v_tag),
		.v_hdr(v_hdr), .bind_epoch(bind_epoch), .v_done(v_done),
		.fw_valid(fw_valid), .fw_ready(fw_ready), .fw_data(fw_data), .fw_last(fw_last),
		.fw_active(fw_active), .fw_side(fw_side),
		.sb_we(sb_we), .sb_re(sb_re), .sb_idx(sb_idx), .sb_wdata(sb_wdata),
		.prot_rdata(sb_rdata_ext | sb_rdata), .v_slot(v_slot),
		.st_ridx(cpu_st_ridx), .st_rdata(cpu_st_rdata), .fence_last(cp_fence_last),
		.fence_ev(cp_fence_ev), .halt_req(cp_halt), .open(cp_open),
		.diag_cp_pc(diag_cp_pc), .diag_cp_status(diag_cp_status),
		.ev_result(cpu_result), .stall(cpu_stall), .fault(cpu_fault),
		.fault_addr(cpu_fault_addr),
		.req_valid(cpu_req_valid), .req_ready(cpu_req_ready),
		.req_write(cpu_req_write), .req_line(cpu_req_line),
		.req_be(cpu_req_be), .req_wdata(cpu_req_wdata),
		.req_tag(cpu_req_tag),
		.req_chk(cpu_req_chk), .req_tbl(cpu_req_tbl), .req_slot(cpu_req_slot),
		.req_nocache(cpu_req_nocache), .req_prot(cpu_req_prot),
		.req_virt(cpu_req_virt), .req_session(cpu_req_session),
		.wdt_hold_fw(wdt_hold_fw), .fw_prot_zero_done(cpu_fw_prot_zero_done),
		.rsp_valid(cpu_rsp_valid), .rsp_write(cpu_rsp_write), .rsp_tag(cpu_rsp_tag),
		.rsp_rdata(cpu_rsp_rdata), .rsp_error(cpu_rsp_error)
	);

	assign req_virt = 1'b0;
	wire unused_indirect = &{1'b0, ind_cmd_ready, ind_dma_req_valid, ind_dma_req_line,
		ind_draw_valid, ind_vertex_count, ind_instance_count, ind_first_vertex,
		ind_first_instance, ind_first_index, ind_vertex_offset};

	wire unused_ok = &{1'b0, busy_ext[1], s_i_rsp_tag, s_n_last, fw_last, s_queue_id, s_preempt_ev, unused_indirect,
		dc_ev, dc_irq_display, cpu_result, sess_protected, s_retire, s_dbg_done, s_ev_flip, s_kick_flip, s_kick_idle,
		hcr_we_disp, hcr_widx_disp, hcr_wmask_disp, reg_wdata_disp, hcr_ridx_disp,
		s_f_addr[63:32], sb_re, sb_rdata_ext, v_slot, v_hdr, bind_epoch, cp_fence_last, cp_fence_ev, cp_halt, cp_open, cpu_fw_prot_zero_done,
		s_dma_req_valid, s_dma_empty, s_dma_busy,
		s_dma_src_base, s_dma_dst_base, s_dma_src_row_stride, s_dma_dst_row_stride,
		s_dma_src_slice_stride, s_dma_dst_slice_stride,
		s_dma_copy_w, s_dma_copy_h, s_dma_copy_d};
endmodule

`default_nettype wire
