/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_mmu: Control-processor sub-bus & fault adapter for atg_mmu.
 *
 * Decodes the CP firmware window sub-bus addresses 0x36..0x3F:
 *   0x36  HW_BOOT_CAPS       (R)   BOOT_CAPS (VA/PA widths, HW_WALKER/PROT bits)
 *   0x37  HW_MMU_FAULT_VA_HI (R)   Faulting GPU VA [VA_BITS-1:32] (0 if <=32)
 *   0x38  HW_MMU_SESSION     (RW)  [3:0] target session for ROOT_PT update
 *   0x39  HW_MMU_ROOT_PT     (W)   [31:0] root PT PPN low (commits root write)
 *   0x3A  HW_MMU_FLUSH       (W)   [0] trigger, [1] all, [7:4] session
 *   0x3B  HW_MMU_INFLIGHT    (R)   [15:0] exact total in-flight bridge count
 *   0x3C  HW_MMU_STATUS      (RW1C) [0] valid, [4:1] kind, [8:5] sess, [12:9] client
 *   0x3D  HW_MMU_FAULT_VA    (R)   Faulting GPU VA [31:0]
 *   0x3E  HW_DEVICE_CAPS     (R)   DEVICE_CAPS
 *   0x3F  HW_MMU_ROOT_PT_HI  (RW)  Upper PPN bits [PPN_BITS-33:0] when PA > 44
 *
 * Also sums the NUM_CLIENTS 8-bit bridge inflight counters via a registered
 * binary am_add tree (Rule 1 <= 1 LUT pre/post) and captures faults from
 * either atg_mmu (walker page/perm fault) or am_mmu_bridge (L1/L2 cached hit
 * perm violation), emitting a registered 1-cycle fault pulse to atg_cp_ctl.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_mmu #(
	parameter VA_BITS = 32,
	parameter PA_BITS = 40,
	parameter PPN_BITS = PA_BITS - 12,
	parameter NUM_CLIENTS = 5,
	parameter FC_W = (NUM_CLIENTS > 8) ? 4 : 3,
	parameter USE_MAP_PORT = 0,
	parameter HAS_PMEM = 0,
	parameter [NUM_CLIENTS*8-1:0] CLIENT_MC_MAP = {NUM_CLIENTS{8'd0}}
) (
	input wire clk,
	input wire rst_n,

	/* CP firmware window sub-bus */
	input wire sb_we,
	input wire sb_re,
	input wire [5:0] sb_idx,
	input wire [31:0] sb_wdata,
	output reg [31:0] sb_rdata,

	/* Static capabilities exposed to CP firmware */
	input wire [31:0] boot_caps,
	input wire [31:0] device_caps,

	/* Control & flush to atg_mmu */
	output reg cp_pt_root_we,
	output reg [3:0] cp_pt_root_session,
	output reg [PPN_BITS-1:0] cp_pt_root_base,
	output reg cp_flush_trigger,
	output reg cp_flush_all,
	output reg [3:0] cp_flush_session,
	input wire mmu_flush_busy,

	/* Exact per-bridge in-flight counts [7:0] per client */
	input wire [NUM_CLIENTS*8-1:0] bridge_inflight,
	input wire [NUM_CLIENTS*8-1:0] client_mc_map,

	/* Fault from atg_mmu (walker trap) */
	input wire mmu_fault_valid,
	input wire [3:0] mmu_fault_kind,
	input wire [3:0] mmu_fault_session,
	input wire [FC_W-1:0] mmu_fault_client,
	input wire mmu_mc_client_valid,
	input wire [7:0] mmu_mc_client,
	input wire [VA_BITS-1:0] mmu_fault_addr,
	input wire mmu_fault_write,

	/* Cached-TLB permission fault from am_mmu_bridge instances */
	input wire [NUM_CLIENTS-1:0] brg_fault_valid,
	input wire [NUM_CLIENTS*4-1:0] brg_fault_session,
	input wire [NUM_CLIENTS*VA_BITS-1:0] brg_fault_addr,
	input wire [NUM_CLIENTS-1:0] brg_fault_write,

	/* Registered fault event to atg_cp_ctl */
	output reg ctl_fault_valid,
	output reg [3:0] ctl_fault_kind,
	output reg [3:0] ctl_fault_session,
	output reg [15:0] ctl_fault_sess_id,
	output reg [7:0] ctl_fault_mc_client,
	output reg [VA_BITS-1:0] ctl_fault_addr,
	output reg ctl_fault_write,

	/* Session active HCR readback & SU scrub handshake when HAS_PROT=0 & HAS_HW_WALKER=1 */
	input wire [9:0] hcr_ridx,
	output wire [31:0] hcr_rdata,
	input wire fault_session_clear,
	input wire [7:0] fault_session_tag,
	input wire [1:0] u_req,
	input wire [3:0] active_session,
	input wire drain_ok,
	input wire scrub_busy,
	input wire su_kick,
	output wire u_ok,
	output reg sw_inv,
	output wire su_scrub,
	output wire [15:0] active_sess_id,
	output reg [15:0] sess_protected
);
	`include "ghci_regs.vh"
	localparam [5:0] W_BOOT_CAPS       = 6'h36;
	localparam [5:0] W_MMU_FAULT_VA_HI = 6'h37;
	localparam [5:0] W_MMU_SESSION     = 6'h38;
	localparam [5:0] W_MMU_ROOT_PT     = 6'h39;
	localparam [5:0] W_MMU_FLUSH       = 6'h3A;
	localparam [5:0] W_MMU_INFLIGHT    = 6'h3B;
	localparam [5:0] W_MMU_STATUS      = 6'h3C;
	localparam [5:0] W_MMU_FAULT_VA    = 6'h3D;
	localparam [5:0] W_DEVICE_CAPS     = 6'h3E;
	localparam [5:0] W_MMU_ROOT_PT_HI  = 6'h3F;

	localparam [3:0] FAULT_PERM_VIOLATION = 4'd10;

	reg [3:0]  r_session;
	reg [31:0] r_root_hi;
	reg [15:1] r_session_active;
	reg [15:0] r_slot_sess_id [0:15];
	reg [15:0] r_sact_sess_id;
	localparam [2:0] MS_IDLE = 3'd0, MS_DRAIN = 3'd1, MS_INV = 3'd2, MS_SCRUB = 3'd3, MS_WAIT = 3'd4;
	reg [2:0]  mmu_sc_st;
	reg [1:0]  mmu_sw_cnt;
	reg        r_resid_valid, r_resid_dirty;
	reg [3:0]  r_resid_sess;

	reg        r_fault_valid;
	reg        r_fault_write;
	reg [3:0]  r_fault_kind;
	reg [3:0]  r_fault_sess;
	reg [3:0]  r_fault_client;
	reg [VA_BITS-1:0] r_fault_addr;

	/* Registered 16-entry binary adder tree for exact inflight_total[15:0] */
	reg [15:0] sum_s0 [0:7];
	reg [15:0] sum_s1 [0:3];
	reg [15:0] sum_s2 [0:1];
	reg [15:0] r_inflight_total;

	wire [15:0] in16 [0:15];
	wire [15:0] add_s0 [0:7];
	wire [15:0] add_s1 [0:3];
	wire [15:0] add_s2 [0:1];
	wire [15:0] add_s3;
	wire [7:0]  co_s0;
	wire [3:0]  co_s1;
	wire [1:0]  co_s2;
	wire        co_s3;

	genvar g;
	generate
		for (g = 0; g < 16; g = g + 1) begin : g_in
			if (g < NUM_CLIENTS) begin : g_live
				assign in16[g] = {8'd0, bridge_inflight[g*8 +: 8]};
			end else begin : g_zero
				assign in16[g] = 16'd0;
			end
		end
		for (g = 0; g < 8; g = g + 1) begin : g_s0
			am_add #(.W(16)) u_a0 (.a(in16[2*g]), .b(in16[2*g+1]), .ci(1'b0), .s(add_s0[g]), .co(co_s0[g]));
		end
		for (g = 0; g < 4; g = g + 1) begin : g_s1
			am_add #(.W(16)) u_a1 (.a(sum_s0[2*g]), .b(sum_s0[2*g+1]), .ci(1'b0), .s(add_s1[g]), .co(co_s1[g]));
		end
		for (g = 0; g < 2; g = g + 1) begin : g_s2
			am_add #(.W(16)) u_a2 (.a(sum_s1[2*g]), .b(sum_s1[2*g+1]), .ci(1'b0), .s(add_s2[g]), .co(co_s2[g]));
		end
	endgenerate
	am_add #(.W(16)) u_a3 (.a(sum_s2[0]), .b(sum_s2[1]), .ci(1'b0), .s(add_s3), .co(co_s3));

	integer k;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (k = 0; k < 8; k = k + 1) sum_s0[k] <= 16'd0;
			for (k = 0; k < 4; k = k + 1) sum_s1[k] <= 16'd0;
			for (k = 0; k < 2; k = k + 1) sum_s2[k] <= 16'd0;
			r_inflight_total <= 16'd0;
		end else begin
			for (k = 0; k < 8; k = k + 1) sum_s0[k] <= add_s0[k];
			for (k = 0; k < 4; k = k + 1) sum_s1[k] <= add_s1[k];
			for (k = 0; k < 2; k = k + 1) sum_s2[k] <= add_s2[k];
			r_inflight_total <= add_s3;
		end
	end

	/* 2-stage registered fault capture pipeline (Rule 3 + fanout <= 16) */
	localparam integer N_VA_SL     = (VA_BITS + 9) / 10;
	localparam integer N_VA_S0_SL  = (VA_BITS + 5) / 6;
	localparam integer N_PPN_SL    = (PPN_BITS + 11) / 12;

	reg        r_s0_mmu_fv_ctl;
	reg        r_s0_mmu_fv_fk;
	reg        r_s0_mmu_fv_fs;
	reg        r_s0_mmu_fv_fc;
	reg [N_VA_S0_SL-1:0] r_s0_mmu_fv_va;
	reg [3:0]         r_s0_mmu_fk;
	reg [3:0]         r_s0_mmu_fs;
	reg [FC_W-1:0]    r_s0_mmu_fc;
	reg               r_s0_mmu_mc_v;
	reg [7:0]         r_s0_mmu_mc_c;
	reg [VA_BITS-1:0] r_s0_mmu_fa;
	reg               r_s0_mmu_fw;

	reg [NUM_CLIENTS-1:0] r_s0_brg_fv_ctl;
	reg [NUM_CLIENTS-1:0] r_s0_brg_fv_meta;
	reg [NUM_CLIENTS-1:0] r_s0_brg_fv_va [0:N_VA_S0_SL-1];
	reg [NUM_CLIENTS*4-1:0]       r_s0_brg_fs;
	reg [NUM_CLIENTS*VA_BITS-1:0] r_s0_brg_fa;
	reg [NUM_CLIENTS-1:0]         r_s0_brg_fw;

	integer s0v;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_s0_mmu_fv_ctl  <= 1'b0;
			r_s0_mmu_fv_fk   <= 1'b0;
			r_s0_mmu_fv_fs   <= 1'b0;
			r_s0_mmu_fv_fc   <= 1'b0;
			r_s0_mmu_fv_va   <= {N_VA_S0_SL{1'b0}};
			r_s0_mmu_fk      <= 4'd0;
			r_s0_mmu_fs      <= 4'd0;
			r_s0_mmu_fc      <= {FC_W{1'b0}};
			r_s0_mmu_mc_v    <= 1'b0;
			r_s0_mmu_mc_c    <= 8'd0;
			r_s0_mmu_fa      <= {VA_BITS{1'b0}};
			r_s0_mmu_fw      <= 1'b0;
			r_s0_brg_fv_ctl  <= {NUM_CLIENTS{1'b0}};
			r_s0_brg_fv_meta <= {NUM_CLIENTS{1'b0}};
			for (s0v = 0; s0v < N_VA_S0_SL; s0v = s0v + 1)
				r_s0_brg_fv_va[s0v] <= {NUM_CLIENTS{1'b0}};
			r_s0_brg_fs      <= {(NUM_CLIENTS*4){1'b0}};
			r_s0_brg_fa      <= {(NUM_CLIENTS*VA_BITS){1'b0}};
			r_s0_brg_fw      <= {NUM_CLIENTS{1'b0}};
		end else begin
			r_s0_mmu_fv_ctl  <= mmu_fault_valid;
			r_s0_mmu_fv_fk   <= mmu_fault_valid;
			r_s0_mmu_fv_fs   <= mmu_fault_valid;
			r_s0_mmu_fv_fc   <= mmu_fault_valid;
			r_s0_mmu_fv_va   <= {N_VA_S0_SL{mmu_fault_valid}};
			r_s0_mmu_fk      <= mmu_fault_kind;
			r_s0_mmu_fs      <= mmu_fault_session;
			r_s0_mmu_fc      <= mmu_fault_client;
			r_s0_mmu_mc_v    <= mmu_mc_client_valid;
			r_s0_mmu_mc_c    <= mmu_mc_client;
			r_s0_mmu_fw      <= mmu_fault_write;
			r_s0_mmu_fa      <= mmu_fault_addr;
			r_s0_brg_fv_ctl  <= brg_fault_valid;
			r_s0_brg_fv_meta <= brg_fault_valid;
			for (s0v = 0; s0v < N_VA_S0_SL; s0v = s0v + 1)
				r_s0_brg_fv_va[s0v] <= brg_fault_valid;
			r_s0_brg_fs      <= brg_fault_session;
			r_s0_brg_fa      <= brg_fault_addr;
			r_s0_brg_fw      <= brg_fault_write;
		end
	end

	/* Priority select among bridge permission faults (lowest client wins) */
	wire brg_any = |r_s0_brg_fv_ctl;
	reg [FC_W-1:0] brg_cid;
	reg [3:0]      brg_sess;
	reg            brg_wr;
	integer bc;
	always @(*) begin
		brg_cid  = {FC_W{1'b0}};
		brg_sess = 4'd0;
		brg_wr   = 1'b0;
		for (bc = NUM_CLIENTS - 1; bc >= 0; bc = bc - 1) begin
			if (r_s0_brg_fv_meta[bc]) begin
				brg_cid  = bc[FC_W-1:0];
				brg_sess = r_s0_brg_fs[bc*4 +: 4];
				brg_wr   = r_s0_brg_fw[bc];
			end
		end
	end

	wire [VA_BITS-1:0] brg_addr;
	genvar gva;
	generate
		for (gva = 0; gva < N_VA_S0_SL; gva = gva + 1) begin : g_brg_va_sl
			localparam integer VB = gva * 6;
			localparam integer VW = (VB + 6 <= VA_BITS) ? 6 : (VA_BITS - VB);
			reg [VW-1:0] va_sl;
			wire [NUM_CLIENTS-1:0] brg_fv_cur = r_s0_brg_fv_va[gva];
			integer bci;
			always @(*) begin
				va_sl = {VW{1'b0}};
				for (bci = NUM_CLIENTS - 1; bci >= 0; bci = bci - 1) begin
					if (brg_fv_cur[bci])
						va_sl = r_s0_brg_fa[bci*VA_BITS + VB +: VW];
				end
			end
			assign brg_addr[VB +: VW] = r_s0_mmu_fv_va[gva] ? r_s0_mmu_fa[VB +: VW] : va_sl;
		end
	endgenerate

	wire s0_any_fault    = r_s0_mmu_fv_ctl || brg_any;
	wire [3:0]  f_kind   = r_s0_mmu_fv_fk ? r_s0_mmu_fk : FAULT_PERM_VIOLATION;
	wire [3:0]  f_sess   = r_s0_mmu_fv_fs ? r_s0_mmu_fs : brg_sess;
	wire [FC_W-1:0] f_cl = r_s0_mmu_fv_fc ? r_s0_mmu_fc : brg_cid;

	reg [7:0] f_mc_client;
	integer mc_i;
	always @(*) begin
		f_mc_client = 8'd0;
		if (r_s0_mmu_fv_fc && r_s0_mmu_mc_v) begin
			f_mc_client = r_s0_mmu_mc_c;
		end else begin
			for (mc_i = 0; mc_i < NUM_CLIENTS; mc_i = mc_i + 1) begin
				if (f_cl == mc_i[FC_W-1:0])
					f_mc_client = (USE_MAP_PORT != 0) ? client_mc_map[mc_i*8 +: 8] : CLIENT_MC_MAP[mc_i*8 +: 8];
			end
		end
	end

	wire [7:0] f_cl8 = (r_s0_mmu_fv_fc && r_s0_mmu_mc_v) ? r_s0_mmu_mc_c : {{(8-FC_W){1'b0}}, f_cl};
	wire [3:0] f_cl4 = f_cl8[3:0];

	reg        r_s1_any_ctl_v;
	reg        r_s1_any_ctl_m;
	reg        r_s1_any_ctl_c;
	reg        r_s1_any_r_st;
	reg [N_VA_SL-1:0] r_s1_any_ctl_va;
	reg [N_VA_SL-1:0] r_s1_any_r_va;
	reg [3:0]         r_s1_f_kind;
	reg [3:0]         r_s1_f_sess;
	reg [3:0]         r_s1_f_cl4;
	reg [7:0]         r_s1_f_mc_client;
	reg [VA_BITS-1:0] r_s1_f_va;
	reg               r_s1_f_write;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_s1_any_ctl_v   <= 1'b0;
			r_s1_any_ctl_m   <= 1'b0;
			r_s1_any_ctl_c   <= 1'b0;
			r_s1_any_r_st    <= 1'b0;
			r_s1_any_ctl_va  <= {N_VA_SL{1'b0}};
			r_s1_any_r_va    <= {N_VA_SL{1'b0}};
			r_s1_f_kind      <= 4'd0;
			r_s1_f_sess      <= 4'd0;
			r_s1_f_cl4       <= 4'd0;
			r_s1_f_mc_client <= 8'd0;
			r_s1_f_va        <= {VA_BITS{1'b0}};
			r_s1_f_write     <= 1'b0;
		end else begin
			r_s1_any_ctl_v   <= s0_any_fault;
			r_s1_any_ctl_m   <= s0_any_fault;
			r_s1_any_ctl_c   <= s0_any_fault;
			r_s1_any_r_st    <= s0_any_fault;
			r_s1_any_ctl_va  <= {N_VA_SL{s0_any_fault}};
			r_s1_any_r_va    <= {N_VA_SL{s0_any_fault}};
			r_s1_f_kind      <= f_kind;
			r_s1_f_sess      <= f_sess;
			r_s1_f_cl4       <= f_cl4;
			r_s1_f_mc_client <= f_mc_client;
			r_s1_f_va        <= brg_addr;
			r_s1_f_write     <= r_s0_mmu_fv_ctl ? r_s0_mmu_fw : brg_wr;
		end
	end

	/* Sub-bus write decode: 1-cycle registered low-fanout write-enable/payload FFs */
	reg [31:0]         r_sb_wdata_pt;
	wire [63:0] root_comb64 = {r_root_hi, r_sb_wdata_pt};

	reg                r_sb_we_sess;
	reg                r_sb_we_flush;
	reg                r_sb_we_root_ctl;
	reg [2:0]          r_sb_we_root_hi;
	reg [N_PPN_SL-1:0] r_sb_we_root_pt;
	reg [3:0]          r_sact_we_g;
	reg [10:0]         r_sact_wdata_a;
	reg [10:0]         r_sact_wdata_b;
	reg [31:0]         r_sb_wdata_hi;
	reg [7:0]          r_sb_wdata_ctl;

	wire we_status = sb_we && (sb_idx == W_MMU_STATUS);

	wire flt_c_n_a = ~fault_session_clear;
	wire flt_c_n_b = ~fault_session_clear;
	wire flt_clr_lo = !flt_c_n_a && (fault_session_tag[7:4] == 4'd0);
	wire flt_clr_hi = !flt_c_n_b && (fault_session_tag[7:4] == 4'd0);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_sb_we_sess     <= 1'b0;
			r_sb_we_flush    <= 1'b0;
			r_sb_we_root_ctl <= 1'b0;
			r_sb_we_root_hi  <= 3'd0;
			r_sb_we_root_pt  <= {N_PPN_SL{1'b0}};
			r_sact_we_g      <= 4'd0;
			r_sact_wdata_a   <= 11'd0;
			r_sact_wdata_b   <= 11'd0;
			r_sact_sess_id   <= 16'd0;
			r_sb_wdata_hi    <= 32'd0;
			r_sb_wdata_pt    <= 32'd0;
			r_sb_wdata_ctl   <= 8'd0;
		end else begin
			r_sb_we_sess     <= sb_we && (sb_idx == W_MMU_SESSION) && !sb_wdata[8] && !sb_wdata[9];
			r_sb_we_flush    <= sb_we && (sb_idx == W_MMU_FLUSH);
			r_sb_we_root_ctl <= sb_we && (sb_idx == W_MMU_ROOT_PT);
			r_sb_we_root_hi  <= {3{sb_we && (sb_idx == W_MMU_ROOT_PT_HI)}};
			r_sb_we_root_pt  <= {N_PPN_SL{sb_we && (sb_idx == W_MMU_ROOT_PT)}};
			r_sact_we_g      <= {4{sb_we && (sb_idx == W_MMU_SESSION)}};
			r_sact_wdata_a   <= sb_wdata[10:0];
			r_sact_wdata_b   <= sb_wdata[10:0];
			r_sact_sess_id   <= (sb_wdata[31:16] != 16'd0) ? sb_wdata[31:16] : {12'd0, sb_wdata[3:0]};
			r_sb_wdata_hi    <= sb_wdata;
			r_sb_wdata_pt    <= sb_wdata;
			r_sb_wdata_ctl   <= sb_wdata[7:0];
		end
	end

	wire sact_set_lo = r_sact_we_g[0] & r_sact_wdata_a[8];
	wire sact_set_hi = r_sact_we_g[1] & r_sact_wdata_b[8];
	wire sact_clr_lo = r_sact_we_g[2] & r_sact_wdata_a[9];
	wire sact_clr_hi = r_sact_we_g[3] & r_sact_wdata_b[9];

	genvar gsi;
	generate
		for (gsi = 1; gsi < 16; gsi = gsi + 1) begin : g_sact
			wire is_sb_si  = (((gsi < 8) ? r_sact_wdata_a[3:0] : r_sact_wdata_b[3:0]) == gsi[3:0]);
			wire is_flt_si = (fault_session_tag[3:0] == gsi[3:0]);
			wire prot_in   = (HAS_PMEM != 0) ? ((gsi < 8) ? r_sact_wdata_a[10] : r_sact_wdata_b[10]) : 1'b0;
			wire set_en = ((gsi < 8) ? sact_set_lo : sact_set_hi) & is_sb_si;
			wire clr_sb = ((gsi < 8) ? sact_clr_lo : sact_clr_hi) & is_sb_si;
			wire clr_fl = ((gsi < 8) ? flt_clr_lo : flt_clr_hi) & is_flt_si;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					r_session_active[gsi] <= 1'b0;
					r_slot_sess_id[gsi]   <= 16'd0;
					sess_protected[gsi]   <= 1'b0;
				end else begin
					if (clr_sb) begin
						r_session_active[gsi] <= 1'b0;
						r_slot_sess_id[gsi]   <= 16'd0;
						sess_protected[gsi]   <= 1'b0;
					end else if (set_en) begin
						r_session_active[gsi] <= 1'b1;
						r_slot_sess_id[gsi]   <= r_sact_sess_id;
						sess_protected[gsi]   <= prot_in;
					end else if (clr_fl) begin
						r_session_active[gsi] <= 1'b0;
						sess_protected[gsi]   <= 1'b0;
					end
				end
			end
		end

		for (gva = 0; gva < N_VA_SL; gva = gva + 1) begin : g_flt_va_sl
			localparam integer VB = gva * 10;
			localparam integer VW = (VB + 10 <= VA_BITS) ? 10 : (VA_BITS - VB);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					ctl_fault_addr[VB +: VW] <= {VW{1'b0}};
					r_fault_addr[VB +: VW]   <= {VW{1'b0}};
				end else begin
					if (r_s1_any_ctl_va[gva]) ctl_fault_addr[VB +: VW] <= r_s1_f_va[VB +: VW];
					if (r_s1_any_r_va[gva] && (!r_fault_valid || (we_status && sb_wdata[0]))) r_fault_addr[VB +: VW] <= r_s1_f_va[VB +: VW];
				end
			end
		end
	endgenerate

	genvar gpp;
	generate
		for (gpp = 0; gpp < N_PPN_SL; gpp = gpp + 1) begin : g_root_pt_sl
			localparam integer PB = gpp * 12;
			localparam integer PW = (PB + 12 <= PPN_BITS) ? 12 : (PPN_BITS - PB);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					cp_pt_root_base[PB +: PW] <= {PW{1'b0}};
				else if (r_sb_we_root_pt[gpp])
					cp_pt_root_base[PB +: PW] <= root_comb64[PB +: PW];
			end
		end
	endgenerate

	wire [15:0] r_s1_f_sess_id_w = r_slot_sess_id[r_s1_f_sess];
	wire [1:0] mmu_sw_cnt_n;
	wire msw_co;
	am_add #(.W(2)) u_msw (.a(mmu_sw_cnt), .b(2'd0), .ci(1'b1), .s(mmu_sw_cnt_n), .co(msw_co));

	wire mmu_need_scrub = r_resid_valid && (r_resid_dirty || (r_resid_sess != active_session));
	wire resid_clr_hit = r_resid_valid && (
		(sact_clr_lo && (r_sact_wdata_a[3:0] == r_resid_sess)) ||
		(fault_session_clear && (fault_session_tag[7:4] == 4'd0) && (fault_session_tag[3:0] == r_resid_sess))
	);
	assign u_ok = (mmu_sc_st == MS_IDLE) && (!u_req[0] || !mmu_need_scrub);
	assign su_scrub = (mmu_sc_st == MS_SCRUB);
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg [15:0] active_sess_id_r;
	assign active_sess_id = active_sess_id_r;
`else
	assign active_sess_id = r_slot_sess_id[active_session];
`endif

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
`ifdef SYNTH_KINTEX_ULTRASCALE
			active_sess_id_r    <= 16'd0;
`endif
			r_slot_sess_id[0]   <= 16'd0;
			sess_protected[0]   <= 1'b0;
			mmu_sc_st           <= MS_IDLE;
			mmu_sw_cnt          <= 2'd0;
			sw_inv              <= 1'b0;
			r_resid_valid       <= 1'b1;
			r_resid_dirty       <= 1'b1;
			r_resid_sess        <= 4'd0;
			r_session           <= 4'd0;
			r_root_hi           <= 32'd0;
			cp_pt_root_we       <= 1'b0;
			cp_pt_root_session  <= 4'd0;
			cp_flush_trigger    <= 1'b0;
			cp_flush_all        <= 1'b0;
			cp_flush_session    <= 4'd0;
			r_fault_valid       <= 1'b0;
			r_fault_write       <= 1'b0;
			r_fault_kind        <= 4'd0;
			r_fault_sess        <= 4'd0;
			r_fault_client      <= 4'd0;
			ctl_fault_valid     <= 1'b0;
			ctl_fault_kind      <= 4'd0;
			ctl_fault_session   <= 4'd0;
			ctl_fault_sess_id   <= 16'd0;
			ctl_fault_mc_client <= 8'd0;
			ctl_fault_write     <= 1'b0;
		end else begin
`ifdef SYNTH_KINTEX_ULTRASCALE
			active_sess_id_r <= r_slot_sess_id[active_session];
`endif
			cp_pt_root_we    <= 1'b0;
			cp_flush_trigger <= 1'b0;
			cp_flush_all     <= 1'b0;
			sw_inv           <= 1'b0;
			ctl_fault_valid  <= r_s1_any_ctl_v;

			if (r_s1_any_ctl_m) begin
				ctl_fault_kind    <= r_s1_f_kind;
				ctl_fault_session <= r_s1_f_sess;
				ctl_fault_sess_id <= r_s1_f_sess_id_w;
				ctl_fault_write   <= r_s1_f_write;
			end
			if (resid_clr_hit)
				r_resid_dirty <= 1'b1;
			case (mmu_sc_st)
			MS_IDLE:
				if ((u_req[0] || su_kick) && mmu_need_scrub) begin
					mmu_sc_st <= MS_DRAIN;
				end else if (u_req[1] || su_kick) begin
					r_resid_valid <= 1'b1;
					r_resid_sess  <= active_session;
					r_resid_dirty <= 1'b0;
				end
			MS_DRAIN:
				if (drain_ok) begin
					sw_inv    <= 1'b1;
					mmu_sc_st <= MS_INV;
				end
			MS_INV: begin
				mmu_sc_st <= MS_SCRUB;
			end
			MS_SCRUB: begin
				mmu_sw_cnt <= 2'd0;
				mmu_sc_st  <= MS_WAIT;
			end
			default: begin
				if (mmu_sw_cnt != 2'd2) begin
					mmu_sw_cnt <= mmu_sw_cnt_n;
				end else if (!scrub_busy) begin
					mmu_sc_st     <= MS_IDLE;
					r_resid_valid <= 1'b0;
					r_resid_dirty <= 1'b0;
				end
			end
			endcase
			if (r_s1_any_ctl_c) begin
				ctl_fault_mc_client <= r_s1_f_mc_client;
			end
			if (r_s1_any_r_st && (!r_fault_valid || (we_status && sb_wdata[0]))) begin
				r_fault_valid  <= 1'b1;
				r_fault_write  <= r_s1_f_write;
				r_fault_kind   <= r_s1_f_kind;
				r_fault_sess   <= r_s1_f_sess;
				r_fault_client <= r_s1_f_cl4;
			end else if (we_status && sb_wdata[0]) begin
				r_fault_valid <= 1'b0;
			end

			if (r_sb_we_sess)
				r_session <= r_sb_wdata_ctl[3:0];
			if (r_sb_we_root_hi[0])
				r_root_hi[10:0]  <= r_sb_wdata_hi[10:0];
			if (r_sb_we_root_hi[1])
				r_root_hi[21:11] <= r_sb_wdata_hi[21:11];
			if (r_sb_we_root_hi[2])
				r_root_hi[31:22] <= r_sb_wdata_hi[31:22];
			if (r_sb_we_root_ctl) begin
				cp_pt_root_we      <= 1'b1;
				cp_pt_root_session <= r_session;
			end
			if (r_sb_we_flush) begin
				cp_flush_trigger <= r_sb_wdata_ctl[0];
				cp_flush_all     <= r_sb_wdata_ctl[1];
				cp_flush_session <= r_sb_wdata_ctl[7:4];
			end
		end
	end

	reg r_flush_pending;
	wire w_flush_busy = r_flush_pending || mmu_flush_busy;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_flush_pending <= 1'b0;
		else if (r_sb_we_flush && r_sb_wdata_ctl[0])
			r_flush_pending <= 1'b1;
		else if (!cp_flush_trigger && !mmu_flush_busy)
			r_flush_pending <= 1'b0;
	end

	wire [63:0] fault_va64 = {{(64-VA_BITS){1'b0}}, r_fault_addr};
	wire [31:0] w_fault_va_hi = fault_va64[63:32];
	wire [31:0] w_session     = {28'd0, r_session};
	wire [31:0] w_flush       = {31'd0, w_flush_busy};
	wire [31:0] w_inflight    = {16'd0, r_inflight_total};
	wire [31:0] w_status      = {17'd0, w_flush_busy, r_fault_write, r_fault_client, r_fault_sess, r_fault_kind, r_fault_valid};
	wire [31:0] w_fault_va_lo = fault_va64[31:0];

	genvar gsb;
	generate
		for (gsb = 0; gsb < 4; gsb = gsb + 1) begin : g_sb_rd_byte
			localparam integer SB_LO = gsb * 8;
			wire sb_re_n_sl = ~sb_re;
			wire [5:0] sb_idx_n_sl = ~sb_idx;
			reg [7:0] rdata_b;
			always @(*) begin
				case (~sb_idx_n_sl)
				W_BOOT_CAPS:       rdata_b = boot_caps[SB_LO +: 8];
				W_MMU_FAULT_VA_HI: rdata_b = w_fault_va_hi[SB_LO +: 8];
				W_MMU_SESSION:     rdata_b = w_session[SB_LO +: 8];
				W_MMU_FLUSH:       rdata_b = w_flush[SB_LO +: 8];
				W_MMU_INFLIGHT:    rdata_b = w_inflight[SB_LO +: 8];
				W_MMU_STATUS:      rdata_b = w_status[SB_LO +: 8];
				W_MMU_FAULT_VA:    rdata_b = w_fault_va_lo[SB_LO +: 8];
				W_DEVICE_CAPS:     rdata_b = device_caps[SB_LO +: 8];
				default:           rdata_b = 8'd0;
				endcase
				sb_rdata[SB_LO +: 8] = sb_re_n_sl ? 8'd0 : rdata_b;
			end
		end
	endgenerate

	function [2:0] pop4;
		input [3:0] b;
		case (b)
		4'h0: pop4 = 3'd0;
		4'h1, 4'h2, 4'h4, 4'h8: pop4 = 3'd1;
		4'h3, 4'h5, 4'h6, 4'h9, 4'hA, 4'hC: pop4 = 3'd2;
		4'h7, 4'hB, 4'hD, 4'hE: pop4 = 3'd3;
		4'hF: pop4 = 3'd4;
		endcase
	endfunction

	wire [15:0] mmu_act_vec = {r_session_active, 1'b0};
	wire [3:0] mac_s0 [0:1];
	wire [4:0] mmu_active_cnt;
	wire [1:0] mac_co0;
	wire mac_co1;
	am_add #(.W(4)) u_mac0 (.a({1'b0, pop4(mmu_act_vec[3:0])}),  .b({1'b0, pop4(mmu_act_vec[7:4])}),   .ci(1'b0), .s(mac_s0[0]), .co(mac_co0[0]));
	am_add #(.W(4)) u_mac1 (.a({1'b0, pop4(mmu_act_vec[11:8])}), .b({1'b0, pop4(mmu_act_vec[15:12])}), .ci(1'b0), .s(mac_s0[1]), .co(mac_co0[1]));
	am_add #(.W(5)) u_mac2 (.a({1'b0, mac_s0[0]}), .b({1'b0, mac_s0[1]}), .ci(1'b0), .s(mmu_active_cnt), .co(mac_co1));

	assign hcr_rdata = (hcr_ridx == HCR_IDX_SESSION_ACTIVE) ? {27'd0, mmu_active_cnt} : 32'd0;

	wire unused_ok = &{1'b0, co_s0, co_s1, co_s2, co_s3, root_comb64, msw_co, mac_co0, mac_co1};
endmodule

`default_nettype wire
