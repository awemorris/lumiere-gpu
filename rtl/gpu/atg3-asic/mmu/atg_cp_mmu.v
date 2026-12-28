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

	/* Exact per-bridge in-flight counts [7:0] per client */
	input wire [NUM_CLIENTS*8-1:0] bridge_inflight,
	input wire [NUM_CLIENTS*8-1:0] client_mc_map,

	/* Fault from atg_mmu (walker trap) */
	input wire mmu_fault_valid,
	input wire [3:0] mmu_fault_kind,
	input wire [3:0] mmu_fault_session,
	input wire [FC_W-1:0] mmu_fault_client,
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

	/* 2-level registered reset tree (FO <= 16 per node) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] r_rst_n_s0;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_rst_n_s0 <= 10'd0;
		else        r_rst_n_s0 <= 10'h3FF;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [14:0] r_rst_n_sum;
	always @(posedge clk or negedge r_rst_n_s0[0]) begin
		if (!r_rst_n_s0[0]) r_rst_n_sum <= 15'd0;
		else                r_rst_n_sum <= 15'h7FFF;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] r_rst_n_misc;
	always @(posedge clk or negedge r_rst_n_s0[1]) begin
		if (!r_rst_n_s0[1]) r_rst_n_misc <= 16'd0;
		else                r_rst_n_misc <= 16'hFFFF;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] r_rst_n_sact_a;
	always @(posedge clk or negedge r_rst_n_s0[2]) begin
		if (!r_rst_n_s0[2]) r_rst_n_sact_a <= 16'd0;
		else                r_rst_n_sact_a <= 16'hFFFF;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] r_rst_n_sact_b;
	always @(posedge clk or negedge r_rst_n_s0[3]) begin
		if (!r_rst_n_s0[3]) r_rst_n_sact_b <= 16'd0;
		else                r_rst_n_sact_b <= 16'hFFFF;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] r_rst_n_sb;
	always @(posedge clk or negedge r_rst_n_s0[4]) begin
		if (!r_rst_n_s0[4]) r_rst_n_sb <= 16'd0;
		else                r_rst_n_sb <= 16'hFFFF;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] r_rst_n_flt;
	always @(posedge clk or negedge r_rst_n_s0[5]) begin
		if (!r_rst_n_s0[5]) r_rst_n_flt <= 16'd0;
		else                r_rst_n_flt <= 16'hFFFF;
	end

	reg [3:0]  r_session;
	reg [31:0] r_root_hi;
	reg [15:1] r_session_active;
	reg [15:0] r_slot_sess_id [0:15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] r_sact_sess_id_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] r_sact_sess_id_hi;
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

	generate
		for (g = 0; g < 8; g = g + 1) begin : g_sum_s0_ff
			always @(posedge clk or negedge r_rst_n_sum[g]) begin
				if (!r_rst_n_sum[g]) sum_s0[g] <= 16'd0;
				else                 sum_s0[g] <= add_s0[g];
			end
		end
		for (g = 0; g < 4; g = g + 1) begin : g_sum_s1_ff
			always @(posedge clk or negedge r_rst_n_sum[8 + g]) begin
				if (!r_rst_n_sum[8 + g]) sum_s1[g] <= 16'd0;
				else                     sum_s1[g] <= add_s1[g];
			end
		end
		for (g = 0; g < 2; g = g + 1) begin : g_sum_s2_ff
			always @(posedge clk or negedge r_rst_n_sum[12 + g]) begin
				if (!r_rst_n_sum[12 + g]) sum_s2[g] <= 16'd0;
				else                      sum_s2[g] <= add_s2[g];
			end
		end
	endgenerate
	always @(posedge clk or negedge r_rst_n_sum[14]) begin
		if (!r_rst_n_sum[14]) r_inflight_total <= 16'd0;
		else                  r_inflight_total <= add_s3;
	end

	/* 2-stage registered fault capture pipeline (Rule 3 + fanout <= 16) */
	localparam integer N_VA_SL     = (VA_BITS + 9) / 10;
	localparam integer N_VA_S0_SL  = (VA_BITS + 5) / 6;
	localparam integer N_PPN_SL    = (PPN_BITS + 11) / 12;

	(* keep = "true", equivalent_register_removal = "no" *) reg        r_s0_mmu_fv_ctl;
	(* keep = "true", equivalent_register_removal = "no" *) reg        r_s0_mmu_fv_fk;
	(* keep = "true", equivalent_register_removal = "no" *) reg        r_s0_mmu_fv_fs;
	(* keep = "true", equivalent_register_removal = "no" *) reg        r_s0_mmu_fv_fc;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_VA_S0_SL-1:0] r_s0_mmu_fv_va;
	reg [3:0]         r_s0_mmu_fk;
	reg [3:0]         r_s0_mmu_fs;
	reg [FC_W-1:0]    r_s0_mmu_fc;
	reg [VA_BITS-1:0] r_s0_mmu_fa;
	reg               r_s0_mmu_fw;

	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] r_s0_brg_fv_ctl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] r_s0_brg_fv_meta;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] r_s0_brg_fv_va [0:N_VA_S0_SL-1];
	reg [NUM_CLIENTS*4-1:0]       r_s0_brg_fs;
	reg [NUM_CLIENTS*VA_BITS-1:0] r_s0_brg_fa;
	reg [NUM_CLIENTS-1:0]         r_s0_brg_fw;

	always @(posedge clk or negedge r_rst_n_flt[0]) begin
		if (!r_rst_n_flt[0]) begin
			r_s0_mmu_fv_ctl  <= 1'b0;
			r_s0_mmu_fv_fk   <= 1'b0;
			r_s0_mmu_fv_fs   <= 1'b0;
			r_s0_mmu_fv_fc   <= 1'b0;
			r_s0_mmu_fv_va   <= {N_VA_S0_SL{1'b0}};
		end else begin
			r_s0_mmu_fv_ctl  <= mmu_fault_valid;
			r_s0_mmu_fv_fk   <= mmu_fault_valid;
			r_s0_mmu_fv_fs   <= mmu_fault_valid;
			r_s0_mmu_fv_fc   <= mmu_fault_valid;
			r_s0_mmu_fv_va   <= {N_VA_S0_SL{mmu_fault_valid}};
		end
	end
	always @(posedge clk or negedge r_rst_n_flt[1]) begin
		if (!r_rst_n_flt[1]) begin
			r_s0_mmu_fk      <= 4'd0;
			r_s0_mmu_fs      <= 4'd0;
			r_s0_mmu_fc      <= {FC_W{1'b0}};
			r_s0_mmu_fw      <= 1'b0;
		end else begin
			r_s0_mmu_fk      <= mmu_fault_kind;
			r_s0_mmu_fs      <= mmu_fault_session;
			r_s0_mmu_fc      <= mmu_fault_client;
			r_s0_mmu_fw      <= mmu_fault_write;
		end
	end
	generate
		for (g = 0; g < N_VA_SL; g = g + 1) begin : g_s0_mmu_fa_sl
			localparam integer VB = g * 10;
			localparam integer VW = (VB + 10 <= VA_BITS) ? 10 : (VA_BITS - VB);
			(* keep = "true", equivalent_register_removal = "no" *) reg r_rst_n_s0_mfa;
			always @(posedge clk or negedge r_rst_n_s0[6]) begin
				if (!r_rst_n_s0[6]) r_rst_n_s0_mfa <= 1'b0;
				else                r_rst_n_s0_mfa <= 1'b1;
			end
			always @(posedge clk or negedge r_rst_n_s0_mfa) begin
				if (!r_rst_n_s0_mfa) r_s0_mmu_fa[VB +: VW] <= {VW{1'b0}};
				else                 r_s0_mmu_fa[VB +: VW] <= mmu_fault_addr[VB +: VW];
			end
		end
	endgenerate
	integer s0v;
	always @(posedge clk or negedge r_rst_n_flt[2]) begin
		if (!r_rst_n_flt[2]) begin
			r_s0_brg_fv_ctl  <= {NUM_CLIENTS{1'b0}};
			r_s0_brg_fv_meta <= {NUM_CLIENTS{1'b0}};
		end else begin
			r_s0_brg_fv_ctl  <= brg_fault_valid;
			r_s0_brg_fv_meta <= brg_fault_valid;
		end
	end
	generate
		for (g = 0; g < N_VA_S0_SL; g = g + 1) begin : g_s0_brg_fv_va
			(* keep = "true", equivalent_register_removal = "no" *) reg r_rst_n_bfv;
			always @(posedge clk or negedge r_rst_n_s0[6]) begin
				if (!r_rst_n_s0[6]) r_rst_n_bfv <= 1'b0;
				else                r_rst_n_bfv <= 1'b1;
			end
			always @(posedge clk or negedge r_rst_n_bfv) begin
				if (!r_rst_n_bfv) r_s0_brg_fv_va[g] <= {NUM_CLIENTS{1'b0}};
				else              r_s0_brg_fv_va[g] <= brg_fault_valid;
			end
		end
		for (g = 0; g < NUM_CLIENTS; g = g + 1) begin : g_s0_brg_meta
			(* keep = "true", equivalent_register_removal = "no" *) reg r_rst_n_bm;
			always @(posedge clk or negedge r_rst_n_s0[7]) begin
				if (!r_rst_n_s0[7]) r_rst_n_bm <= 1'b0;
				else                r_rst_n_bm <= 1'b1;
			end
			always @(posedge clk or negedge r_rst_n_bm) begin
				if (!r_rst_n_bm) begin
					r_s0_brg_fs[g*4 +: 4] <= 4'd0;
					r_s0_brg_fw[g]        <= 1'b0;
				end else begin
					r_s0_brg_fs[g*4 +: 4] <= brg_fault_session[g*4 +: 4];
					r_s0_brg_fw[g]        <= brg_fault_write[g];
				end
			end
			genvar gbf;
			for (gbf = 0; gbf < N_VA_SL; gbf = gbf + 1) begin : g_s0_brg_fa_sl
				localparam integer VB = gbf * 10;
				localparam integer VW = (VB + 10 <= VA_BITS) ? 10 : (VA_BITS - VB);
				(* keep = "true", equivalent_register_removal = "no" *) reg r_rst_n_bfa;
				always @(posedge clk or negedge r_rst_n_s0[9]) begin
					if (!r_rst_n_s0[9]) r_rst_n_bfa <= 1'b0;
					else                r_rst_n_bfa <= 1'b1;
				end
				always @(posedge clk or negedge r_rst_n_bfa) begin
					if (!r_rst_n_bfa) r_s0_brg_fa[g*VA_BITS + VB +: VW] <= {VW{1'b0}};
					else              r_s0_brg_fa[g*VA_BITS + VB +: VW] <= brg_fault_addr[g*VA_BITS + VB +: VW];
				end
			end
		end
	endgenerate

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
		for (mc_i = 0; mc_i < NUM_CLIENTS; mc_i = mc_i + 1) begin
			if (f_cl == mc_i[FC_W-1:0])
				f_mc_client = (USE_MAP_PORT != 0) ? client_mc_map[mc_i*8 +: 8] : CLIENT_MC_MAP[mc_i*8 +: 8];
		end
	end

	wire [7:0] f_cl8 = {{(8-FC_W){1'b0}}, f_cl};
	wire [3:0] f_cl4 = f_cl8[3:0];

	(* keep = "true", equivalent_register_removal = "no" *) reg        r_s1_any_ctl_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg        r_s1_any_ctl_m0;
	(* keep = "true", equivalent_register_removal = "no" *) reg        r_s1_any_ctl_m1;
	(* keep = "true", equivalent_register_removal = "no" *) reg        r_s1_any_ctl_m2;
	(* keep = "true", equivalent_register_removal = "no" *) reg        r_s1_any_ctl_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg        r_s1_any_r_st;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_VA_SL-1:0] r_s1_any_ctl_va;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_VA_SL-1:0] r_s1_any_r_va;
	reg [3:0]         r_s1_f_kind;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]         r_s1_f_sess_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]         r_s1_f_sess_hi;
	reg [3:0]         r_s1_f_cl4;
	reg [7:0]         r_s1_f_mc_client;
	reg [VA_BITS-1:0] r_s1_f_va;
	reg               r_s1_f_write;

	always @(posedge clk or negedge r_rst_n_flt[3]) begin
		if (!r_rst_n_flt[3]) begin
			r_s1_any_ctl_v   <= 1'b0;
			r_s1_any_ctl_m0  <= 1'b0;
			r_s1_any_ctl_m1  <= 1'b0;
			r_s1_any_ctl_m2  <= 1'b0;
			r_s1_any_ctl_c   <= 1'b0;
			r_s1_any_r_st    <= 1'b0;
			r_s1_any_ctl_va  <= {N_VA_SL{1'b0}};
			r_s1_any_r_va    <= {N_VA_SL{1'b0}};
		end else begin
			r_s1_any_ctl_v   <= s0_any_fault;
			r_s1_any_ctl_m0  <= s0_any_fault;
			r_s1_any_ctl_m1  <= s0_any_fault;
			r_s1_any_ctl_m2  <= s0_any_fault;
			r_s1_any_ctl_c   <= s0_any_fault;
			r_s1_any_r_st    <= s0_any_fault;
			r_s1_any_ctl_va  <= {N_VA_SL{s0_any_fault}};
			r_s1_any_r_va    <= {N_VA_SL{s0_any_fault}};
		end
	end
	always @(posedge clk or negedge r_rst_n_flt[4]) begin
		if (!r_rst_n_flt[4]) begin
			r_s1_f_kind      <= 4'd0;
			r_s1_f_sess_lo   <= 4'd0;
			r_s1_f_sess_hi   <= 4'd0;
			r_s1_f_cl4       <= 4'd0;
		end else begin
			r_s1_f_kind      <= f_kind;
			r_s1_f_sess_lo   <= f_sess;
			r_s1_f_sess_hi   <= f_sess;
			r_s1_f_cl4       <= f_cl4;
		end
	end
	always @(posedge clk or negedge r_rst_n_flt[5]) begin
		if (!r_rst_n_flt[5]) begin
			r_s1_f_mc_client <= 8'd0;
			r_s1_f_write     <= 1'b0;
		end else begin
			r_s1_f_mc_client <= f_mc_client;
			r_s1_f_write     <= r_s0_mmu_fv_ctl ? r_s0_mmu_fw : brg_wr;
		end
	end
	generate
		for (g = 0; g < N_VA_SL; g = g + 1) begin : g_s1_f_va_sl
			localparam integer VB = g * 10;
			localparam integer VW = (VB + 10 <= VA_BITS) ? 10 : (VA_BITS - VB);
			always @(posedge clk or negedge r_rst_n_flt[6 + g]) begin
				if (!r_rst_n_flt[6 + g]) r_s1_f_va[VB +: VW] <= {VW{1'b0}};
				else                     r_s1_f_va[VB +: VW] <= brg_addr[VB +: VW];
			end
		end
	endgenerate

	/* Sub-bus write decode: 1-cycle registered low-fanout write-enable/payload FFs */
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0]         r_sb_wdata_pt;
	wire [63:0] root_comb64 = {r_root_hi, r_sb_wdata_pt};

	(* keep = "true", equivalent_register_removal = "no" *) reg                r_sb_we_sess;
	(* keep = "true", equivalent_register_removal = "no" *) reg                r_sb_we_flush;
	(* keep = "true", equivalent_register_removal = "no" *) reg                r_sb_we_root_ctl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]          r_sb_we_root_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_PPN_SL-1:0] r_sb_we_root_pt;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0]          r_sact_we_g;
	(* keep = "true", equivalent_register_removal = "no" *) reg [10:0]         r_sact_wdata_a;
	(* keep = "true", equivalent_register_removal = "no" *) reg [10:0]         r_sact_wdata_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0]         r_sb_wdata_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0]          r_sb_wdata_ctl;

	wire we_status = sb_we && (sb_idx == W_MMU_STATUS);

	(* keep = "true" *) wire flt_c_n_a = ~fault_session_clear;
	(* keep = "true" *) wire flt_c_n_b = ~fault_session_clear;
	wire flt_clr_lo = !flt_c_n_a && (fault_session_tag[7:4] == 4'd0);
	wire flt_clr_hi = !flt_c_n_b && (fault_session_tag[7:4] == 4'd0);

	always @(posedge clk or negedge r_rst_n_sb[0]) begin
		if (!r_rst_n_sb[0]) begin
			r_sb_we_sess     <= 1'b0;
			r_sb_we_flush    <= 1'b0;
			r_sb_we_root_ctl <= 1'b0;
			r_sb_we_root_hi  <= 3'd0;
			r_sb_we_root_pt  <= {N_PPN_SL{1'b0}};
		end else begin
			r_sb_we_sess     <= sb_we && (sb_idx == W_MMU_SESSION) && !sb_wdata[8] && !sb_wdata[9];
			r_sb_we_flush    <= sb_we && (sb_idx == W_MMU_FLUSH);
			r_sb_we_root_ctl <= sb_we && (sb_idx == W_MMU_ROOT_PT);
			r_sb_we_root_hi  <= {3{sb_we && (sb_idx == W_MMU_ROOT_PT_HI)}};
			r_sb_we_root_pt  <= {N_PPN_SL{sb_we && (sb_idx == W_MMU_ROOT_PT)}};
		end
	end
	always @(posedge clk or negedge r_rst_n_sb[1]) begin
		if (!r_rst_n_sb[1]) begin
			r_sact_we_g      <= 8'd0;
			r_sb_wdata_ctl   <= 8'd0;
		end else begin
			r_sact_we_g      <= {8{sb_we && (sb_idx == W_MMU_SESSION)}};
			r_sb_wdata_ctl   <= sb_wdata[7:0];
		end
	end
	always @(posedge clk or negedge r_rst_n_sb[2]) begin
		if (!r_rst_n_sb[2]) begin
			r_sact_wdata_a   <= 11'd0;
		end else begin
			r_sact_wdata_a   <= sb_wdata[10:0];
		end
	end
	always @(posedge clk or negedge r_rst_n_sb[3]) begin
		if (!r_rst_n_sb[3]) begin
			r_sact_wdata_b   <= 11'd0;
		end else begin
			r_sact_wdata_b   <= sb_wdata[10:0];
		end
	end
	always @(posedge clk or negedge r_rst_n_sb[4]) begin
		if (!r_rst_n_sb[4]) r_sact_sess_id_lo <= 16'd0;
		else                r_sact_sess_id_lo <= (sb_wdata[31:16] != 16'd0) ? sb_wdata[31:16] : {12'd0, sb_wdata[3:0]};
	end
	always @(posedge clk or negedge r_rst_n_sb[5]) begin
		if (!r_rst_n_sb[5]) r_sact_sess_id_hi <= 16'd0;
		else                r_sact_sess_id_hi <= (sb_wdata[31:16] != 16'd0) ? sb_wdata[31:16] : {12'd0, sb_wdata[3:0]};
	end
	always @(posedge clk or negedge r_rst_n_sb[6]) begin
		if (!r_rst_n_sb[6]) r_sb_wdata_hi[15:0] <= 16'd0;
		else                r_sb_wdata_hi[15:0] <= sb_wdata[15:0];
	end
	always @(posedge clk or negedge r_rst_n_sb[7]) begin
		if (!r_rst_n_sb[7]) r_sb_wdata_hi[31:16] <= 16'd0;
		else                r_sb_wdata_hi[31:16] <= sb_wdata[31:16];
	end
	always @(posedge clk or negedge r_rst_n_sb[8]) begin
		if (!r_rst_n_sb[8]) r_sb_wdata_pt[15:0] <= 16'd0;
		else                r_sb_wdata_pt[15:0] <= sb_wdata[15:0];
	end
	always @(posedge clk or negedge r_rst_n_sb[9]) begin
		if (!r_rst_n_sb[9]) r_sb_wdata_pt[31:16] <= 16'd0;
		else                r_sb_wdata_pt[31:16] <= sb_wdata[31:16];
	end

	wire sact_set_lo_a = r_sact_we_g[0] & r_sact_wdata_a[8];
	wire sact_set_lo_b = r_sact_we_g[1] & r_sact_wdata_a[8];
	wire sact_set_hi_a = r_sact_we_g[2] & r_sact_wdata_b[8];
	wire sact_set_hi_b = r_sact_we_g[3] & r_sact_wdata_b[8];
	wire sact_clr_lo_a = r_sact_we_g[4] & r_sact_wdata_a[9];
	wire sact_clr_lo_b = r_sact_we_g[5] & r_sact_wdata_a[9];
	wire sact_clr_hi_a = r_sact_we_g[6] & r_sact_wdata_b[9];
	wire sact_clr_hi_b = r_sact_we_g[7] & r_sact_wdata_b[9];
	wire sact_clr_lo   = sact_clr_lo_a;

	genvar gsi;
	generate
		for (gsi = 1; gsi < 16; gsi = gsi + 1) begin : g_sact
			wire is_sb_si  = (((gsi < 8) ? r_sact_wdata_a[3:0] : r_sact_wdata_b[3:0]) == gsi[3:0]);
			wire is_flt_si = (fault_session_tag[3:0] == gsi[3:0]);
			wire prot_in   = (HAS_PMEM != 0) ? ((gsi < 8) ? r_sact_wdata_a[10] : r_sact_wdata_b[10]) : 1'b0;
			wire set_en_a  = ((gsi < 8) ? sact_set_lo_a : sact_set_hi_a) & is_sb_si;
			wire set_en_b  = ((gsi < 8) ? sact_set_lo_b : sact_set_hi_b) & is_sb_si;
			wire clr_sb_a  = ((gsi < 8) ? sact_clr_lo_a : sact_clr_hi_a) & is_sb_si;
			wire clr_sb_b  = ((gsi < 8) ? sact_clr_lo_b : sact_clr_hi_b) & is_sb_si;
			wire clr_fl    = ((gsi < 8) ? flt_clr_lo : flt_clr_hi) & is_flt_si;
			always @(posedge clk or negedge r_rst_n_sact_a[gsi]) begin
				if (!r_rst_n_sact_a[gsi]) begin
					r_session_active[gsi]      <= 1'b0;
					r_slot_sess_id[gsi][7:0]   <= 8'd0;
					sess_protected[gsi]        <= 1'b0;
				end else begin
					if (clr_sb_a) begin
						r_session_active[gsi]    <= 1'b0;
						r_slot_sess_id[gsi][7:0] <= 8'd0;
						sess_protected[gsi]      <= 1'b0;
					end else if (set_en_a) begin
						r_session_active[gsi]    <= 1'b1;
						r_slot_sess_id[gsi][7:0] <= r_sact_sess_id_lo[7:0];
						sess_protected[gsi]      <= prot_in;
					end else if (clr_fl) begin
						r_session_active[gsi]    <= 1'b0;
						sess_protected[gsi]      <= 1'b0;
					end
				end
			end
			always @(posedge clk or negedge r_rst_n_sact_b[gsi]) begin
				if (!r_rst_n_sact_b[gsi]) begin
					r_slot_sess_id[gsi][15:8] <= 8'd0;
				end else begin
					if (clr_sb_b) begin
						r_slot_sess_id[gsi][15:8] <= 8'd0;
					end else if (set_en_b) begin
						r_slot_sess_id[gsi][15:8] <= r_sact_sess_id_hi[15:8];
					end
				end
			end
		end

		for (gva = 0; gva < N_VA_SL; gva = gva + 1) begin : g_flt_va_sl
			localparam integer VB = gva * 10;
			localparam integer VW = (VB + 10 <= VA_BITS) ? 10 : (VA_BITS - VB);
			(* keep = "true", equivalent_register_removal = "no" *) reg r_rst_n_cva, r_rst_n_rva;
			always @(posedge clk or negedge r_rst_n_s0[8]) begin
				if (!r_rst_n_s0[8]) begin
					r_rst_n_cva <= 1'b0;
					r_rst_n_rva <= 1'b0;
				end else begin
					r_rst_n_cva <= 1'b1;
					r_rst_n_rva <= 1'b1;
				end
			end
			always @(posedge clk or negedge r_rst_n_cva) begin
				if (!r_rst_n_cva) ctl_fault_addr[VB +: VW] <= {VW{1'b0}};
				else if (r_s1_any_ctl_va[gva]) ctl_fault_addr[VB +: VW] <= r_s1_f_va[VB +: VW];
			end
			always @(posedge clk or negedge r_rst_n_rva) begin
				if (!r_rst_n_rva) r_fault_addr[VB +: VW] <= {VW{1'b0}};
				else if (r_s1_any_r_va[gva] && (!r_fault_valid || (we_status && sb_wdata[0]))) r_fault_addr[VB +: VW] <= r_s1_f_va[VB +: VW];
			end
		end
	endgenerate

	genvar gpp;
	generate
		for (gpp = 0; gpp < N_PPN_SL; gpp = gpp + 1) begin : g_root_pt_sl
			localparam integer PB = gpp * 12;
			localparam integer PW = (PB + 12 <= PPN_BITS) ? 12 : (PPN_BITS - PB);
			(* keep = "true", equivalent_register_removal = "no" *) reg r_rst_n_rpt;
			always @(posedge clk or negedge r_rst_n_s0[9]) begin
				if (!r_rst_n_s0[9]) r_rst_n_rpt <= 1'b0;
				else                r_rst_n_rpt <= 1'b1;
			end
			always @(posedge clk or negedge r_rst_n_rpt) begin
				if (!r_rst_n_rpt)
					cp_pt_root_base[PB +: PW] <= {PW{1'b0}};
				else if (r_sb_we_root_pt[gpp])
					cp_pt_root_base[PB +: PW] <= root_comb64[PB +: PW];
			end
		end
	endgenerate

	wire [15:0] r_s1_f_sess_id_w;
	genvar gsid;
	generate
		for (gsid = 0; gsid < 8; gsid = gsid + 1) begin : g_f_sid_lo
			assign r_s1_f_sess_id_w[gsid]   = r_slot_sess_id[r_s1_f_sess_lo][gsid];
			assign r_s1_f_sess_id_w[8+gsid] = r_slot_sess_id[r_s1_f_sess_hi][8+gsid];
		end
	endgenerate
	wire [1:0] mmu_sw_cnt_n;
	wire msw_co;
	am_add #(.W(2)) u_msw (.a(mmu_sw_cnt), .b(2'd0), .ci(1'b1), .s(mmu_sw_cnt_n), .co(msw_co));

	(* keep = "true" *) wire [3:0] active_sess_n_a = ~active_session;
	(* keep = "true" *) wire [3:0] active_sess_n_b = ~active_session;
	wire [3:0] active_sess_a = ~active_sess_n_a;
	wire [3:0] active_sess_b = ~active_sess_n_b;

	wire mmu_need_scrub = r_resid_valid && (r_resid_dirty || (r_resid_sess != active_session));
	wire resid_clr_hit = r_resid_valid && (
		(sact_clr_lo && (r_sact_wdata_a[3:0] == r_resid_sess)) ||
		(fault_session_clear && (fault_session_tag[7:4] == 4'd0) && (fault_session_tag[3:0] == r_resid_sess))
	);
	assign u_ok = (mmu_sc_st == MS_IDLE) && (!u_req[0] || !mmu_need_scrub);
	assign su_scrub = (mmu_sc_st == MS_SCRUB);
	generate
		for (gsid = 0; gsid < 8; gsid = gsid + 1) begin : g_act_sid
			assign active_sess_id[gsid]   = r_slot_sess_id[active_sess_a][gsid];
			assign active_sess_id[8+gsid] = r_slot_sess_id[active_sess_b][8+gsid];
		end
	endgenerate

	always @(posedge clk or negedge r_rst_n_misc[0]) begin
		if (!r_rst_n_misc[0]) begin
			r_slot_sess_id[0][7:0]  <= 8'd0;
			r_slot_sess_id[0][15:8] <= 8'd0;
			sess_protected[0]       <= 1'b0;
		end else begin
			sess_protected[0] <= 1'b0;
		end
	end
	always @(posedge clk or negedge r_rst_n_misc[1]) begin
		if (!r_rst_n_misc[1]) begin
			mmu_sc_st     <= MS_IDLE;
			mmu_sw_cnt    <= 2'd0;
			sw_inv        <= 1'b0;
			r_resid_valid <= 1'b1;
			r_resid_dirty <= 1'b1;
			r_resid_sess  <= 4'd0;
		end else begin
			sw_inv <= 1'b0;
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
		end
	end
	always @(posedge clk or negedge r_rst_n_misc[2]) begin
		if (!r_rst_n_misc[2]) begin
			r_session          <= 4'd0;
			cp_pt_root_we      <= 1'b0;
			cp_pt_root_session <= 4'd0;
			cp_flush_trigger   <= 1'b0;
			cp_flush_all       <= 1'b0;
			cp_flush_session   <= 4'd0;
		end else begin
			cp_pt_root_we    <= 1'b0;
			cp_flush_trigger <= 1'b0;
			cp_flush_all     <= 1'b0;
			if (r_sb_we_sess)
				r_session <= r_sb_wdata_ctl[3:0];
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
	always @(posedge clk or negedge r_rst_n_misc[3]) begin
		if (!r_rst_n_misc[3]) r_root_hi[10:0] <= 11'd0;
		else if (r_sb_we_root_hi[0]) r_root_hi[10:0] <= r_sb_wdata_hi[10:0];
	end
	always @(posedge clk or negedge r_rst_n_misc[4]) begin
		if (!r_rst_n_misc[4]) r_root_hi[21:11] <= 11'd0;
		else if (r_sb_we_root_hi[1]) r_root_hi[21:11] <= r_sb_wdata_hi[21:11];
	end
	always @(posedge clk or negedge r_rst_n_misc[5]) begin
		if (!r_rst_n_misc[5]) r_root_hi[31:22] <= 10'd0;
		else if (r_sb_we_root_hi[2]) r_root_hi[31:22] <= r_sb_wdata_hi[31:22];
	end
	always @(posedge clk or negedge r_rst_n_misc[6]) begin
		if (!r_rst_n_misc[6]) begin
			r_fault_valid  <= 1'b0;
			r_fault_write  <= 1'b0;
			r_fault_kind   <= 4'd0;
			r_fault_sess   <= 4'd0;
			r_fault_client <= 4'd0;
		end else begin
			if (r_s1_any_r_st && (!r_fault_valid || (we_status && sb_wdata[0]))) begin
				r_fault_valid  <= 1'b1;
				r_fault_write  <= r_s1_f_write;
				r_fault_kind   <= r_s1_f_kind;
				r_fault_sess   <= r_s1_f_sess_lo;
				r_fault_client <= r_s1_f_cl4;
			end else if (we_status && sb_wdata[0]) begin
				r_fault_valid <= 1'b0;
			end
		end
	end
	always @(posedge clk or negedge r_rst_n_misc[7]) begin
		if (!r_rst_n_misc[7]) begin
			ctl_fault_valid   <= 1'b0;
			ctl_fault_kind    <= 4'd0;
			ctl_fault_session <= 4'd0;
			ctl_fault_write   <= 1'b0;
		end else begin
			ctl_fault_valid <= r_s1_any_ctl_v;
			if (r_s1_any_ctl_m0) begin
				ctl_fault_kind    <= r_s1_f_kind;
				ctl_fault_session <= r_s1_f_sess_hi;
				ctl_fault_write   <= r_s1_f_write;
			end
		end
	end
	always @(posedge clk or negedge r_rst_n_misc[8]) begin
		if (!r_rst_n_misc[8]) ctl_fault_sess_id[7:0] <= 8'd0;
		else if (r_s1_any_ctl_m1) ctl_fault_sess_id[7:0] <= r_s1_f_sess_id_w[7:0];
	end
	always @(posedge clk or negedge r_rst_n_misc[9]) begin
		if (!r_rst_n_misc[9]) ctl_fault_sess_id[15:8] <= 8'd0;
		else if (r_s1_any_ctl_m2) ctl_fault_sess_id[15:8] <= r_s1_f_sess_id_w[15:8];
	end
	always @(posedge clk or negedge r_rst_n_misc[10]) begin
		if (!r_rst_n_misc[10]) ctl_fault_mc_client <= 8'd0;
		else if (r_s1_any_ctl_c) ctl_fault_mc_client <= r_s1_f_mc_client;
	end

	wire [63:0] fault_va64 = {{(64-VA_BITS){1'b0}}, r_fault_addr};
	wire [31:0] w_fault_va_hi = fault_va64[63:32];
	wire [31:0] w_session     = {28'd0, r_session};
	wire [31:0] w_inflight    = {16'd0, r_inflight_total};
	wire [31:0] w_status      = {18'd0, r_fault_write, r_fault_client, r_fault_sess, r_fault_kind, r_fault_valid};
	wire [31:0] w_fault_va_lo = fault_va64[31:0];

	genvar gsb;
	generate
		for (gsb = 0; gsb < 4; gsb = gsb + 1) begin : g_sb_rd_byte
			localparam integer SB_LO = gsb * 8;
			(* keep = "true" *) wire sb_re_n_sl = ~sb_re;
			(* keep = "true" *) wire [5:0] sb_idx_n_sl = ~sb_idx;
			reg [7:0] rdata_b;
			always @(*) begin
				case (~sb_idx_n_sl)
				W_BOOT_CAPS:       rdata_b = boot_caps[SB_LO +: 8];
				W_MMU_FAULT_VA_HI: rdata_b = w_fault_va_hi[SB_LO +: 8];
				W_MMU_SESSION:     rdata_b = w_session[SB_LO +: 8];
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

	wire [15:0] mmu_act_vec = {r_session_active, 1'b0};
	wire [2:0] pop4_w [0:3];
	wire [3:0] p4_co;
	genvar gp4;
	generate
		for (gp4 = 0; gp4 < 4; gp4 = gp4 + 1) begin : g_pop4
			wire [3:0] nib = mmu_act_vec[gp4*4 +: 4];
			wire [1:0] p2_lo = {nib[0] & nib[1], nib[0] ^ nib[1]};
			wire [1:0] p2_hi = {nib[2] & nib[3], nib[2] ^ nib[3]};
			am_add #(.W(3)) u_p4 (.a({1'b0, p2_lo}), .b({1'b0, p2_hi}), .ci(1'b0), .s(pop4_w[gp4]), .co(p4_co[gp4]));
		end
	endgenerate

	reg [2:0] r_pop4 [0:3];
	always @(posedge clk or negedge r_rst_n_misc[12]) begin
		if (!r_rst_n_misc[12]) begin
			r_pop4[0] <= 3'd0; r_pop4[1] <= 3'd0;
			r_pop4[2] <= 3'd0; r_pop4[3] <= 3'd0;
		end else begin
			r_pop4[0] <= pop4_w[0]; r_pop4[1] <= pop4_w[1];
			r_pop4[2] <= pop4_w[2]; r_pop4[3] <= pop4_w[3];
		end
	end

	wire [3:0] mac_s0 [0:1];
	wire [4:0] mmu_active_cnt_w;
	wire [1:0] mac_co0;
	wire mac_co1;
	am_add #(.W(4)) u_mac0 (.a({1'b0, r_pop4[0]}), .b({1'b0, r_pop4[1]}), .ci(1'b0), .s(mac_s0[0]), .co(mac_co0[0]));
	am_add #(.W(4)) u_mac1 (.a({1'b0, r_pop4[2]}), .b({1'b0, r_pop4[3]}), .ci(1'b0), .s(mac_s0[1]), .co(mac_co0[1]));

	reg [3:0] r_mac_s0 [0:1];
	reg [4:0] r_mmu_active_cnt;
	always @(posedge clk or negedge r_rst_n_misc[13]) begin
		if (!r_rst_n_misc[13]) begin
			r_mac_s0[0] <= 4'd0;
			r_mac_s0[1] <= 4'd0;
		end else begin
			r_mac_s0[0] <= mac_s0[0];
			r_mac_s0[1] <= mac_s0[1];
		end
	end
	always @(posedge clk or negedge r_rst_n_misc[11]) begin
		if (!r_rst_n_misc[11]) r_mmu_active_cnt <= 5'd0;
		else                   r_mmu_active_cnt <= mmu_active_cnt_w;
	end
	am_add #(.W(5)) u_mac2 (.a({1'b0, r_mac_s0[0]}), .b({1'b0, r_mac_s0[1]}), .ci(1'b0), .s(mmu_active_cnt_w), .co(mac_co1));

	assign hcr_rdata = (hcr_ridx == HCR_IDX_SESSION_ACTIVE) ? {27'd0, r_mmu_active_cnt} : 32'd0;

	wire unused_ok = &{1'b0, co_s0, co_s1, co_s2, co_s3, root_comb64, msw_co, p4_co, mac_co0, mac_co1};
endmodule

`default_nettype wire
