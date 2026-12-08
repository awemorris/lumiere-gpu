/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mmu: Memory Management Unit.
 * Translates GPU virtual addresses (VA) to physical addresses (PA).
 * Multi-level TLB architecture with hardware page table walker.
 * Supports multiple client pipelines concurrently (SU, TU, ROP, CP, VDEC).
 * See spec/gpu/mmu/atg_mmu.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mmu #(
	parameter NUM_CLIENTS = 5,
	parameter MAX_SESSIONS = 16,
	parameter VA_BITS = 32,
	parameter PA_BITS = 32,
	parameter VPN_BITS = VA_BITS - 12,
	parameter PPN_BITS = PA_BITS - 12,
	parameter FC_W = (NUM_CLIENTS > 8) ? 4 : 3,
`ifdef SYNTH_KINTEX7
	parameter REG_CLIENT_OUT = 1
`elsif SYNTH_KINTEX_ULTRASCALE
	parameter REG_CLIENT_OUT = 1
`else
	parameter REG_CLIENT_OUT = 0
`endif
) (
	input wire clk,
	input wire rst_n,

	/* Translation Client Interfaces (per-client request/ack) */
	input  wire [NUM_CLIENTS-1:0]         client_req_valid,
	input  wire [NUM_CLIENTS*4-1:0]       client_req_session,
	input  wire [NUM_CLIENTS*VA_BITS-1:0] client_req_va,
	input  wire [NUM_CLIENTS*2-1:0]       client_req_type,
	output reg  [NUM_CLIENTS-1:0]         client_ack,
	output reg  [NUM_CLIENTS*PA_BITS-1:0] client_pa,
	output reg  [NUM_CLIENTS*6-1:0]       client_flags,
	output reg  [NUM_CLIENTS-1:0]         client_fault,

	/* In-flight transaction counter monitoring (for cache/barrier flush) */
	input  wire        mem_req_fire,
	input  wire        mem_rsp_fire,
	output wire [15:0] inflight_count,

	/* Host / Control Processor Management Interface */
	input wire        cp_pt_root_we,
	input wire [3:0]  cp_pt_root_session,
	input wire [PPN_BITS-1:0] cp_pt_root_base,

	input wire        cp_flush_trigger,
	input wire        cp_flush_all,
	input wire [3:0]  cp_flush_session,

	/* Fault reporting to CP / Host */
	(* max_fanout = 16 *) output reg                fault_valid,
	(* max_fanout = 16 *) output reg [3:0]          fault_kind,
	(* max_fanout = 16 *) output reg [3:0]          fault_session,
	(* max_fanout = 16 *) output reg [FC_W-1:0]     fault_client,
	(* max_fanout = 16 *) output reg [VA_BITS-1:0]  fault_addr,
	output reg                                  fault_write,

	/* Walker Memory Read Master interface (to MC) */
	output wire               walker_mem_req_valid,
	output wire [PA_BITS-1:0] walker_mem_req_addr,
	input  wire               walker_mem_req_ready,
	input  wire               walker_mem_rsp_valid,
	input  wire [63:0]        walker_mem_rsp_data,
	input  wire               walker_mem_rsp_error
);
	/* Clock buffer under Kintex-7 to mark clock tree as GLOBAL_CLOCK */
`ifdef SYNTH_KINTEX7
	wire clk_bufg;
	BUFG u_clk_bufg (.I(clk), .O(clk_bufg));
	(* keep = "true" *) wire clk_mmu = clk_bufg;
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true" *) wire clk_mmu = clk;
`else
	(* keep = "true" *) wire clk_mmu = clk;
`endif
`ifdef SYNTH_KINTEX7
	wire rst_inv;
	LUT1 #(.INIT(2'h1)) u_rst_inv (.I0(rst_n), .O(rst_inv));
	wire rst_global = rst_inv;
	wire rst_mmu_int = rst_inv;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire rst_inv;
	LUT1 #(.INIT(2'h1)) u_rst_inv (.I0(rst_n), .O(rst_inv));
	wire rst_global = rst_inv;
	wire rst_mmu_int = rst_inv;
`else
	wire rst_global = ~rst_n;
	wire rst_mmu_int = rst_global;
`endif
	wire rst_active = rst_mmu_int;

	/* Buffered input client valid signals to control input port fanout */
	(* keep = "true", max_fanout = 16 *) wire [NUM_CLIENTS-1:0] req_valid_buf = client_req_valid;

	/* Session Root Page Directory Base Table [PA_BITS-1:12] (replicated write pipeline -> <= 10 loads) */
	reg [PPN_BITS-1:0] session_root_pt [0:MAX_SESSIONS-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_pt_root_we_a, r_pt_root_we_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_pt_root_sess_a [0:3];
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_pt_root_sess_b [0:3];
	(* keep = "true", equivalent_register_removal = "no" *) reg [PPN_BITS-1:0] r_pt_root_base;

	integer sr_i;
	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			r_pt_root_we_a <= 4'd0;
			r_pt_root_we_b <= 4'd0;
			for (sr_i = 0; sr_i < 4; sr_i = sr_i + 1) begin
				r_pt_root_sess_a[sr_i] <= 4'd0;
				r_pt_root_sess_b[sr_i] <= 4'd0;
			end
			r_pt_root_base <= {PPN_BITS{1'b0}};
		end else begin
			r_pt_root_we_a <= {4{cp_pt_root_we}};
			r_pt_root_we_b <= {4{cp_pt_root_we}};
			for (sr_i = 0; sr_i < 4; sr_i = sr_i + 1) begin
				r_pt_root_sess_a[sr_i] <= cp_pt_root_session;
				r_pt_root_sess_b[sr_i] <= cp_pt_root_session;
			end
			r_pt_root_base <= cp_pt_root_base;
		end
	end

	localparam integer SR_LO_W = PPN_BITS / 2;
	localparam integer SR_HI_W = PPN_BITS - SR_LO_W;
	genvar gsr;
	generate
		for (gsr = 0; gsr < MAX_SESSIONS; gsr = gsr + 1) begin : g_srpt
			wire sr_we_lo = r_pt_root_we_a[gsr >> 2] && (r_pt_root_sess_a[gsr >> 2] == gsr[3:0]);
			wire sr_we_hi = r_pt_root_we_b[gsr >> 2] && (r_pt_root_sess_b[gsr >> 2] == gsr[3:0]);
			always @(posedge clk_mmu or posedge rst_mmu_int) begin
				if (rst_mmu_int) begin
					session_root_pt[gsr] <= {PPN_BITS{1'b0}};
				end else begin
					if (sr_we_lo) session_root_pt[gsr][0       +: SR_LO_W] <= r_pt_root_base[0       +: SR_LO_W];
					if (sr_we_hi) session_root_pt[gsr][SR_LO_W +: SR_HI_W] <= r_pt_root_base[SR_LO_W +: SR_HI_W];
				end
			end
		end
	endgenerate

	/* In-flight transaction counter (registered 1-cycle edge pulse -> <= 8 loads per FF) */
	(* max_fanout = 16 *) reg [15:0] r_inflight;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_if_up_lo, r_if_up_hi, r_if_dn_lo, r_if_dn_hi;
	wire [15:0] next_if_inc, next_if_dec;
	wire if_inc_co_unused, if_dec_bo_unused;

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			r_if_up_lo <= 1'b0;
			r_if_up_hi <= 1'b0;
			r_if_dn_lo <= 1'b0;
			r_if_dn_hi <= 1'b0;
		end else begin
			r_if_up_lo <= mem_req_fire & ~mem_rsp_fire;
			r_if_up_hi <= mem_req_fire & ~mem_rsp_fire;
			r_if_dn_lo <= mem_rsp_fire & ~mem_req_fire;
			r_if_dn_hi <= mem_rsp_fire & ~mem_req_fire;
		end
	end

	am_add #(.W(16)) u_if_add (
		.a(r_inflight),
		.b(16'd1),
		.ci(1'b0),
		.s(next_if_inc),
		.co(if_inc_co_unused)
	);
	am_sub #(.W(16)) u_if_sub (
		.a(r_inflight),
		.b(16'd1),
		.bi(1'b0),
		.d(next_if_dec),
		.bo(if_dec_bo_unused)
	);

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			r_inflight <= 16'd0;
		end else begin
			if (r_if_up_lo)      r_inflight[7:0]  <= next_if_inc[7:0];
			else if (r_if_dn_lo) r_inflight[7:0]  <= next_if_dec[7:0];
			if (r_if_up_hi)      r_inflight[15:8] <= next_if_inc[15:8];
			else if (r_if_dn_hi) r_inflight[15:8] <= next_if_dec[15:8];
		end
	end
	wire if_co_unused = if_inc_co_unused | if_dec_bo_unused;
	assign inflight_count = r_inflight;

	localparam PA_HI_W  = PA_BITS - 16;
	localparam VPN_HI_W = VPN_BITS - 10;

	/* Active client registers */
	localparam integer N_ACT_VPN_LO_SL = 2;
	localparam integer N_ACT_VPN_HI_SL = (VPN_HI_W + 5) / 6;
	localparam integer N_ACT_OFF_SL    = 2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] active_client;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] active_client_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] active_client_flt;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] active_client_l1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] active_client_ref_a;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] active_client_ref_b;
	reg [3:0]          active_session;
	reg [VPN_BITS-1:0] active_vpn;
	reg [11:0]         active_offset;
	reg [1:0]          active_type;

	/* Destination-specific session and VPN registers to decouple fanout */
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]          l1_ref_sess_c [0:NUM_CLIENTS-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]          l2_ref_sess;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]          wlk_session;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]          l2_lk_session;

	(* keep = "true", equivalent_register_removal = "no" *) reg [VPN_BITS-1:0] l1_ref_vpn_c  [0:NUM_CLIENTS-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [VPN_BITS-1:0] l2_ref_vpn;
	(* keep = "true", equivalent_register_removal = "no" *) reg [VPN_BITS-1:0] wlk_vpn;
	(* keep = "true", equivalent_register_removal = "no" *) reg [VPN_BITS-1:0] flt_vpn;

	/* Replicated state decode registers per client to isolate state fanout */
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] st_is_refill_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] st_is_idle_c;

	/* Per-client L1 TLBs */
	wire [NUM_CLIENTS-1:0]          l1_hit;
	wire [NUM_CLIENTS-1:0]          l1_miss;
	wire [NUM_CLIENTS-1:0]          l1_hit_w1;
	wire [NUM_CLIENTS*PPN_BITS-1:0] l1_hit_pfn;
	wire [NUM_CLIENTS*6-1:0]        l1_hit_flags;
	wire [NUM_CLIENTS*PPN_BITS-1:0] l1_pfn_w0;
	wire [NUM_CLIENTS*PPN_BITS-1:0] l1_pfn_w1;
	wire [NUM_CLIENTS*6-1:0]        l1_flags_w0;
	wire [NUM_CLIENTS*6-1:0]        l1_flags_w1;
	(* max_fanout = 16 *) reg [NUM_CLIENTS-1:0] l1_refill_we;
	wire [PPN_BITS-1:0]    l1_refill_pfn;
	wire [5:0]             l1_refill_flags;

	wire [NUM_CLIENTS-1:0] out_done_mask;

	wire [3:0] cp_fl_sess_l1 [0:NUM_CLIENTS-1];
	wire [3:0] cp_fl_sess_l2;
	wire [NUM_CLIENTS-1:0] cp_fl_trig_l1, cp_fl_all_l1;
	wire cp_fl_trig_l2, cp_fl_all_l2;
	genvar gc, gfs;
	generate
`ifdef SYNTH_KINTEX7
		for (gfs = 0; gfs < 4; gfs = gfs + 1) begin : g_fs_l2
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fsl2 (.I0(cp_flush_session[gfs]), .O(cp_fl_sess_l2[gfs]));
		end
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ftl2 (.I0(cp_flush_trigger), .O(cp_fl_trig_l2));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fal2 (.I0(cp_flush_all), .O(cp_fl_all_l2));
`else
		assign cp_fl_sess_l2 = cp_flush_session;
		assign cp_fl_trig_l2 = cp_flush_trigger;
		assign cp_fl_all_l2  = cp_flush_all;
`endif
	for (gc = 0; gc < NUM_CLIENTS; gc = gc + 1) begin : g_l1
`ifdef SYNTH_KINTEX7
		for (gfs = 0; gfs < 4; gfs = gfs + 1) begin : g_fs_l1
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fsl1 (.I0(cp_flush_session[gfs]), .O(cp_fl_sess_l1[gc][gfs]));
		end
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ftl1 (.I0(cp_flush_trigger), .O(cp_fl_trig_l1[gc]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fal1 (.I0(cp_flush_all), .O(cp_fl_all_l1[gc]));
`else
		assign cp_fl_sess_l1[gc] = cp_flush_session;
		assign cp_fl_trig_l1[gc] = cp_flush_trigger;
		assign cp_fl_all_l1[gc]  = cp_flush_all;
`endif
		wire [3:0]          c_sess = client_req_session[gc*4 +: 4];
		wire [VPN_BITS-1:0] c_vpn  = client_req_va[gc*VA_BITS + 12 +: VPN_BITS];
		wire                cl_req_val = req_valid_buf[gc] & st_is_idle_c[gc] & ~out_done_mask[gc];

`ifdef SYNTH_KINTEX7
		wire [VPN_BITS-1:0] c_vpn_l1;
		assign c_vpn_l1[2:0] = c_vpn[2:0];
		assign c_vpn_l1[VPN_BITS-1:10] = c_vpn[VPN_BITS-1:10];
		genvar gcv;
		for (gcv = 3; gcv < 10; gcv = gcv + 1) begin : g_cv_b
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_cvpn (.I0(c_vpn[gcv]), .O(c_vpn_l1[gcv]));
		end
`else
		wire [VPN_BITS-1:0] c_vpn_l1 = c_vpn;
`endif
`ifdef SYNTH_KINTEX7
		wire [2:0] c_set_pfn_lo;
		wire [2:0] c_set_pfn_hi;
		wire [2:0] c_set_flg;
		wire [2:0] c_set_hit;
		LUT1 #(.INIT(2'h2)) u_b_pfn_lo_0 (.I0(client_req_va[gc*VA_BITS+12]), .O(c_set_pfn_lo[0]));
		LUT1 #(.INIT(2'h2)) u_b_pfn_lo_1 (.I0(client_req_va[gc*VA_BITS+13]), .O(c_set_pfn_lo[1]));
		LUT1 #(.INIT(2'h2)) u_b_pfn_lo_2 (.I0(client_req_va[gc*VA_BITS+14]), .O(c_set_pfn_lo[2]));
		LUT1 #(.INIT(2'h2)) u_b_pfn_hi_0 (.I0(client_req_va[gc*VA_BITS+12]), .O(c_set_pfn_hi[0]));
		LUT1 #(.INIT(2'h2)) u_b_pfn_hi_1 (.I0(client_req_va[gc*VA_BITS+13]), .O(c_set_pfn_hi[1]));
		LUT1 #(.INIT(2'h2)) u_b_pfn_hi_2 (.I0(client_req_va[gc*VA_BITS+14]), .O(c_set_pfn_hi[2]));
		LUT1 #(.INIT(2'h2)) u_b_flg_0    (.I0(client_req_va[gc*VA_BITS+12]), .O(c_set_flg[0]));
		LUT1 #(.INIT(2'h2)) u_b_flg_1    (.I0(client_req_va[gc*VA_BITS+13]), .O(c_set_flg[1]));
		LUT1 #(.INIT(2'h2)) u_b_flg_2    (.I0(client_req_va[gc*VA_BITS+14]), .O(c_set_flg[2]));
		LUT1 #(.INIT(2'h2)) u_b_hit_0    (.I0(client_req_va[gc*VA_BITS+12]), .O(c_set_hit[0]));
		LUT1 #(.INIT(2'h2)) u_b_hit_1    (.I0(client_req_va[gc*VA_BITS+13]), .O(c_set_hit[1]));
		LUT1 #(.INIT(2'h2)) u_b_hit_2    (.I0(client_req_va[gc*VA_BITS+14]), .O(c_set_hit[2]));
`elsif SYNTH_KINTEX_ULTRASCALE
		wire [2:0] c_set_pfn_lo;
		wire [2:0] c_set_pfn_hi;
		wire [2:0] c_set_flg;
		wire [2:0] c_set_hit;
		assign c_set_pfn_lo[0] = client_req_va[gc*VA_BITS+12];
		assign c_set_pfn_lo[1] = client_req_va[gc*VA_BITS+13];
		assign c_set_pfn_lo[2] = client_req_va[gc*VA_BITS+14];
		assign c_set_pfn_hi[0] = client_req_va[gc*VA_BITS+12];
		assign c_set_pfn_hi[1] = client_req_va[gc*VA_BITS+13];
		assign c_set_pfn_hi[2] = client_req_va[gc*VA_BITS+14];
		assign c_set_flg[0] = client_req_va[gc*VA_BITS+12];
		assign c_set_flg[1] = client_req_va[gc*VA_BITS+13];
		assign c_set_flg[2] = client_req_va[gc*VA_BITS+14];
		assign c_set_hit[0] = client_req_va[gc*VA_BITS+12];
		assign c_set_hit[1] = client_req_va[gc*VA_BITS+13];
		assign c_set_hit[2] = client_req_va[gc*VA_BITS+14];
`else
		wire [2:0] c_set_pfn_lo = client_req_va[gc*VA_BITS+12 +: 3];
		wire [2:0] c_set_pfn_hi = client_req_va[gc*VA_BITS+12 +: 3];
		wire [2:0] c_set_flg    = client_req_va[gc*VA_BITS+12 +: 3];
		wire [2:0] c_set_hit    = client_req_va[gc*VA_BITS+12 +: 3];
`endif

		wire [VPN_BITS-1:0] c_ref_vpn = l1_ref_vpn_c[gc];
		wire [3:0]          c_ref_sess = l1_ref_sess_c[gc];
		wire [PPN_BITS-1:0] c_ref_pfn = r_refill_pfn_c[gc];
		wire [5:0]          c_ref_flg = r_refill_flags_c[gc];

		atg_tlb_l1 #(
			.ENTRIES(16),
			.VA_BITS(VA_BITS),
			.PA_BITS(PA_BITS)
		) u_l1 (
			.clk(clk_mmu),
			.rst_active(rst_global),
			.flush_trigger(cp_fl_trig_l1[gc]),
			.flush_all(cp_fl_all_l1[gc]),
			.flush_session(cp_fl_sess_l1[gc]),
			.req_valid(cl_req_val),
			.req_session(c_sess),
			.req_vpn(c_vpn_l1),
			.req_set_pfn_lo(c_set_pfn_lo),
			.req_set_pfn_hi(c_set_pfn_hi),
			.req_set_flg(c_set_flg),
			.req_set_hit(c_set_hit),
			.hit(l1_hit[gc]),
			.miss(l1_miss[gc]),
			.hit_pfn(l1_hit_pfn[gc*PPN_BITS +: PPN_BITS]),
			.hit_flags(l1_hit_flags[gc*6 +: 6]),
			.hit_w1(l1_hit_w1[gc]),
			.pfn_w0(l1_pfn_w0[gc*PPN_BITS +: PPN_BITS]),
			.pfn_w1(l1_pfn_w1[gc*PPN_BITS +: PPN_BITS]),
			.flags_w0(l1_flags_w0[gc*6 +: 6]),
			.flags_w1(l1_flags_w1[gc*6 +: 6]),
			.refill_we(l1_refill_we[gc]),
			.refill_session(c_ref_sess),
			.refill_vpn(c_ref_vpn),
			.refill_pfn(c_ref_pfn),
			.refill_flags(c_ref_flg)
		);
	end
	endgenerate

	/* Dedicated L2 write address registers per slice (fanout <= 15 per net) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w0_vpn_a, l2_ref_w0_vpn_b, l2_ref_w0_vpn_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w0_pfn_a, l2_ref_w0_pfn_b, l2_ref_w0_pfn_c, l2_ref_w0_pfn_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w0_flg_a, l2_ref_w0_flg_b;

	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w1_vpn_a, l2_ref_w1_vpn_b, l2_ref_w1_vpn_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w1_pfn_a, l2_ref_w1_pfn_b, l2_ref_w1_pfn_c, l2_ref_w1_pfn_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w1_flg_a, l2_ref_w1_flg_b;

	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w2_vpn_a, l2_ref_w2_vpn_b, l2_ref_w2_vpn_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w2_pfn_a, l2_ref_w2_pfn_b, l2_ref_w2_pfn_c, l2_ref_w2_pfn_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w2_flg_a, l2_ref_w2_flg_b;

	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w3_vpn_a, l2_ref_w3_vpn_b, l2_ref_w3_vpn_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w3_pfn_a, l2_ref_w3_pfn_b, l2_ref_w3_pfn_c, l2_ref_w3_pfn_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_ref_w3_flg_a, l2_ref_w3_flg_b;

	/* Dedicated L2 lookup set registers (fanout <= 14 per net) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_lookup_set_w0_vpn, l2_lookup_set_w0_pfn_lo, l2_lookup_set_w0_pfn_hi, l2_lookup_set_w0_flg, l2_lookup_set_w0_sl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_lookup_set_w1_vpn, l2_lookup_set_w1_pfn_lo, l2_lookup_set_w1_pfn_hi, l2_lookup_set_w1_flg, l2_lookup_set_w1_sl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_lookup_set_w2_vpn, l2_lookup_set_w2_pfn_lo, l2_lookup_set_w2_pfn_hi, l2_lookup_set_w2_flg, l2_lookup_set_w2_sl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] l2_lookup_set_w3_vpn, l2_lookup_set_w3_pfn_lo, l2_lookup_set_w3_pfn_hi, l2_lookup_set_w3_flg, l2_lookup_set_w3_sl;

	/* Replicated L1 refill signals per client to strictly limit fanout <= 16 */
	(* keep = "true", equivalent_register_removal = "no" *) reg [PPN_BITS-1:0] r_refill_pfn_c   [0:NUM_CLIENTS-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0]          r_refill_flags_c [0:NUM_CLIENTS-1];

	/* Dedicated L2 refill signals */
	(* keep = "true", equivalent_register_removal = "no" *) reg [PPN_BITS-1:0] r_refill_pfn_l2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0]          r_refill_flags_l2;

	/* Shared L2 TLB (Hit latency: 2 clock cycles) */
	(* keep = "true", equivalent_register_removal = "no" *) reg                l2_lookup_valid;
	(* keep = "true", equivalent_register_removal = "no" *) reg  [3:0]         l2_lookup_session;
	(* keep = "true", equivalent_register_removal = "no" *) reg [VPN_BITS-1:0] l2_lookup_vpn;
	wire               l2_hit;
	wire [PPN_BITS-1:0] l2_hit_pfn;
	wire [5:0]         l2_hit_flags;

	(* keep = "true", equivalent_register_removal = "no" *) reg l2_refill_we_w0, l2_refill_we_w1, l2_refill_we_w2, l2_refill_we_w3;
	(* keep = "true", equivalent_register_removal = "no" *) reg l2_refill_we_sl0, l2_refill_we_sl1, l2_refill_we_sl2, l2_refill_we_sl3;

	atg_tlb_l2 #(
		.SETS(64),
		.VA_BITS(VA_BITS),
		.PA_BITS(PA_BITS)
	) u_l2 (
		.clk(clk_mmu),
		.rst_active(rst_global),
		.flush_trigger(cp_fl_trig_l2),
		.flush_all(cp_fl_all_l2),
		.flush_session(cp_fl_sess_l2),
		.lookup_valid(l2_lookup_valid),
		.lookup_session(l2_lk_session),
		.lookup_vpn(l2_lookup_vpn),
		.lookup_set_w0_vpn(l2_lookup_set_w0_vpn),
		.lookup_set_w0_pfn_lo(l2_lookup_set_w0_pfn_lo),
		.lookup_set_w0_pfn_hi(l2_lookup_set_w0_pfn_hi),
		.lookup_set_w0_flg(l2_lookup_set_w0_flg),
		.lookup_set_w0_sl(l2_lookup_set_w0_sl),
		.lookup_set_w1_vpn(l2_lookup_set_w1_vpn),
		.lookup_set_w1_pfn_lo(l2_lookup_set_w1_pfn_lo),
		.lookup_set_w1_pfn_hi(l2_lookup_set_w1_pfn_hi),
		.lookup_set_w1_flg(l2_lookup_set_w1_flg),
		.lookup_set_w1_sl(l2_lookup_set_w1_sl),
		.lookup_set_w2_vpn(l2_lookup_set_w2_vpn),
		.lookup_set_w2_pfn_lo(l2_lookup_set_w2_pfn_lo),
		.lookup_set_w2_pfn_hi(l2_lookup_set_w2_pfn_hi),
		.lookup_set_w2_flg(l2_lookup_set_w2_flg),
		.lookup_set_w2_sl(l2_lookup_set_w2_sl),
		.lookup_set_w3_vpn(l2_lookup_set_w3_vpn),
		.lookup_set_w3_pfn_lo(l2_lookup_set_w3_pfn_lo),
		.lookup_set_w3_pfn_hi(l2_lookup_set_w3_pfn_hi),
		.lookup_set_w3_flg(l2_lookup_set_w3_flg),
		.lookup_set_w3_sl(l2_lookup_set_w3_sl),
		.hit(l2_hit),
		.hit_pfn(l2_hit_pfn),
		.hit_flags(l2_hit_flags),
		.refill_we_w0(l2_refill_we_w0),
		.refill_we_w1(l2_refill_we_w1),
		.refill_we_w2(l2_refill_we_w2),
		.refill_we_w3(l2_refill_we_w3),
		.refill_we_sl0(l2_refill_we_sl0),
		.refill_we_sl1(l2_refill_we_sl1),
		.refill_we_sl2(l2_refill_we_sl2),
		.refill_we_sl3(l2_refill_we_sl3),
		.refill_session(l2_ref_sess),
		.refill_vpn(l2_ref_vpn),
		.refill_set_w0_vpn_a(l2_ref_w0_vpn_a),
		.refill_set_w0_vpn_b(l2_ref_w0_vpn_b),
		.refill_set_w0_vpn_c(l2_ref_w0_vpn_c),
		.refill_set_w0_pfn_a(l2_ref_w0_pfn_a),
		.refill_set_w0_pfn_b(l2_ref_w0_pfn_b),
		.refill_set_w0_pfn_c(l2_ref_w0_pfn_c),
		.refill_set_w0_pfn_d(l2_ref_w0_pfn_d),
		.refill_set_w0_flg_a(l2_ref_w0_flg_a),
		.refill_set_w0_flg_b(l2_ref_w0_flg_b),
		.refill_set_w1_vpn_a(l2_ref_w1_vpn_a),
		.refill_set_w1_vpn_b(l2_ref_w1_vpn_b),
		.refill_set_w1_vpn_c(l2_ref_w1_vpn_c),
		.refill_set_w1_pfn_a(l2_ref_w1_pfn_a),
		.refill_set_w1_pfn_b(l2_ref_w1_pfn_b),
		.refill_set_w1_pfn_c(l2_ref_w1_pfn_c),
		.refill_set_w1_pfn_d(l2_ref_w1_pfn_d),
		.refill_set_w1_flg_a(l2_ref_w1_flg_a),
		.refill_set_w1_flg_b(l2_ref_w1_flg_b),
		.refill_set_w2_vpn_a(l2_ref_w2_vpn_a),
		.refill_set_w2_vpn_b(l2_ref_w2_vpn_b),
		.refill_set_w2_vpn_c(l2_ref_w2_vpn_c),
		.refill_set_w2_pfn_a(l2_ref_w2_pfn_a),
		.refill_set_w2_pfn_b(l2_ref_w2_pfn_b),
		.refill_set_w2_pfn_c(l2_ref_w2_pfn_c),
		.refill_set_w2_pfn_d(l2_ref_w2_pfn_d),
		.refill_set_w2_flg_a(l2_ref_w2_flg_a),
		.refill_set_w2_flg_b(l2_ref_w2_flg_b),
		.refill_set_w3_vpn_a(l2_ref_w3_vpn_a),
		.refill_set_w3_vpn_b(l2_ref_w3_vpn_b),
		.refill_set_w3_vpn_c(l2_ref_w3_vpn_c),
		.refill_set_w3_pfn_a(l2_ref_w3_pfn_a),
		.refill_set_w3_pfn_b(l2_ref_w3_pfn_b),
		.refill_set_w3_pfn_c(l2_ref_w3_pfn_c),
		.refill_set_w3_pfn_d(l2_ref_w3_pfn_d),
		.refill_set_w3_flg_a(l2_ref_w3_flg_a),
		.refill_set_w3_flg_b(l2_ref_w3_flg_b),
		.refill_pfn(r_refill_pfn_l2),
		.refill_flags(r_refill_flags_l2)
	);

	/* Hardware Page Table Walker */
	(* max_fanout = 16 *) reg walker_start_fsm;
	(* max_fanout = 16 *) reg walker_start_meta;
	wire               walker_busy;
	wire               walker_done;
	wire               walker_fault;
	wire [3:0]         walker_fault_kind;
	wire [PPN_BITS-1:0] walker_out_pfn;
	wire [5:0]         walker_out_flags;

	/* Decoupled session root table read multiplexers (<= 16 fanout per select bit) */
	wire [3:0] wlk_sess_g0, wlk_sess_g1, wlk_sess_g2, wlk_sess_g3;
	wire [3:0] wlk_sess_g4, wlk_sess_g5, wlk_sess_g6, wlk_sess_g7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] wlk_sess_g0_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] wlk_sess_g1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] wlk_sess_g2_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] wlk_sess_g3_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] wlk_sess_g4_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] wlk_sess_g5_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] wlk_sess_g6_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] wlk_sess_g7_r;
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'h2)) u_b_ws0_0 (.I0(wlk_session[0]), .O(wlk_sess_g0[0]));
	LUT1 #(.INIT(2'h2)) u_b_ws0_1 (.I0(wlk_session[1]), .O(wlk_sess_g0[1]));
	LUT1 #(.INIT(2'h2)) u_b_ws0_2 (.I0(wlk_session[2]), .O(wlk_sess_g0[2]));
	LUT1 #(.INIT(2'h2)) u_b_ws0_3 (.I0(wlk_session[3]), .O(wlk_sess_g0[3]));

	LUT1 #(.INIT(2'h2)) u_b_ws1_0 (.I0(wlk_session[0]), .O(wlk_sess_g1[0]));
	LUT1 #(.INIT(2'h2)) u_b_ws1_1 (.I0(wlk_session[1]), .O(wlk_sess_g1[1]));
	LUT1 #(.INIT(2'h2)) u_b_ws1_2 (.I0(wlk_session[2]), .O(wlk_sess_g1[2]));
	LUT1 #(.INIT(2'h2)) u_b_ws1_3 (.I0(wlk_session[3]), .O(wlk_sess_g1[3]));

	LUT1 #(.INIT(2'h2)) u_b_ws2_0 (.I0(wlk_session[0]), .O(wlk_sess_g2[0]));
	LUT1 #(.INIT(2'h2)) u_b_ws2_1 (.I0(wlk_session[1]), .O(wlk_sess_g2[1]));
	LUT1 #(.INIT(2'h2)) u_b_ws2_2 (.I0(wlk_session[2]), .O(wlk_sess_g2[2]));
	LUT1 #(.INIT(2'h2)) u_b_ws2_3 (.I0(wlk_session[3]), .O(wlk_sess_g2[3]));

	LUT1 #(.INIT(2'h2)) u_b_ws3_0 (.I0(wlk_session[0]), .O(wlk_sess_g3[0]));
	LUT1 #(.INIT(2'h2)) u_b_ws3_1 (.I0(wlk_session[1]), .O(wlk_sess_g3[1]));
	LUT1 #(.INIT(2'h2)) u_b_ws3_2 (.I0(wlk_session[2]), .O(wlk_sess_g3[2]));
	LUT1 #(.INIT(2'h2)) u_b_ws3_3 (.I0(wlk_session[3]), .O(wlk_sess_g3[3]));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign wlk_sess_g0[0] = wlk_session[0];
	assign wlk_sess_g0[1] = wlk_session[1];
	assign wlk_sess_g0[2] = wlk_session[2];
	assign wlk_sess_g0[3] = wlk_session[3];

	assign wlk_sess_g1[0] = wlk_session[0];
	assign wlk_sess_g1[1] = wlk_session[1];
	assign wlk_sess_g1[2] = wlk_session[2];
	assign wlk_sess_g1[3] = wlk_session[3];

	assign wlk_sess_g2[0] = wlk_session[0];
	assign wlk_sess_g2[1] = wlk_session[1];
	assign wlk_sess_g2[2] = wlk_session[2];
	assign wlk_sess_g2[3] = wlk_session[3];

	assign wlk_sess_g3[0] = wlk_session[0];
	assign wlk_sess_g3[1] = wlk_session[1];
	assign wlk_sess_g3[2] = wlk_session[2];
	assign wlk_sess_g3[3] = wlk_session[3];
`else
	assign wlk_sess_g0 = wlk_sess_g0_r;
	assign wlk_sess_g1 = wlk_sess_g1_r;
	assign wlk_sess_g2 = wlk_sess_g2_r;
	assign wlk_sess_g3 = wlk_sess_g3_r;
	assign wlk_sess_g4 = wlk_sess_g4_r;
	assign wlk_sess_g5 = wlk_sess_g5_r;
	assign wlk_sess_g6 = wlk_sess_g6_r;
	assign wlk_sess_g7 = wlk_sess_g7_r;
`endif

	wire [PPN_BITS-1:0] root_pt_g0 = session_root_pt[wlk_sess_g0];
	wire [PPN_BITS-1:0] root_pt_g1 = session_root_pt[wlk_sess_g1];
	wire [PPN_BITS-1:0] root_pt_g2 = session_root_pt[wlk_sess_g2];
	wire [PPN_BITS-1:0] root_pt_g3 = session_root_pt[wlk_sess_g3];
	wire [PPN_BITS-1:0] root_pt_g4 = session_root_pt[wlk_sess_g4];
	wire [PPN_BITS-1:0] root_pt_g5 = session_root_pt[wlk_sess_g5];
	wire [PPN_BITS-1:0] root_pt_g6 = session_root_pt[wlk_sess_g6];
	wire [PPN_BITS-1:0] root_pt_g7 = session_root_pt[wlk_sess_g7];
	localparam PO0 = PPN_BITS / 8;
	localparam PO1 = PPN_BITS / 8;
	localparam PO2 = PPN_BITS / 8;
	localparam PO3 = PPN_BITS / 8;
	localparam PO4 = PPN_BITS / 8;
	localparam PO5 = PPN_BITS / 8;
	localparam PO6 = PPN_BITS / 8;
	localparam PO7 = PPN_BITS - PO0 - PO1 - PO2 - PO3 - PO4 - PO5 - PO6;
	wire [PPN_BITS-1:0] walker_root_pt = {
		root_pt_g7[PO0+PO1+PO2+PO3+PO4+PO5+PO6 +: PO7],
		root_pt_g6[PO0+PO1+PO2+PO3+PO4+PO5     +: PO6],
		root_pt_g5[PO0+PO1+PO2+PO3+PO4         +: PO5],
		root_pt_g4[PO0+PO1+PO2+PO3             +: PO4],
		root_pt_g3[PO0+PO1+PO2                 +: PO3],
		root_pt_g2[PO0+PO1                     +: PO2],
		root_pt_g1[PO0                         +: PO1],
		root_pt_g0[0                           +: PO0]
	};

	atg_mmu_walker #(
		.VA_BITS(VA_BITS),
		.PA_BITS(PA_BITS)
	) u_walker (
		.clk(clk_mmu),
		.rst_active(rst_global),
		.start_fsm(walker_start_fsm),
		.start_meta(walker_start_meta),
		.session_id(wlk_session),
		.vpn(wlk_vpn),
		.access_type(active_type),
		.root_pt(walker_root_pt),
		.busy(walker_busy),
		.done(walker_done),
		.fault(walker_fault),
		.fault_kind(walker_fault_kind),
		.out_pfn(walker_out_pfn),
		.out_flags(walker_out_flags),
		.req_valid(walker_mem_req_valid),
		.req_addr(walker_mem_req_addr),
		.req_ready(walker_mem_req_ready),
		.rsp_valid(walker_mem_rsp_valid),
		.rsp_data(walker_mem_rsp_data),
		.rsp_error(walker_mem_rsp_error)
	);

	/* MMU State Machine */
	localparam [2:0] S_IDLE     = 3'd0;
	localparam [2:0] S_L2_LOOKUP= 3'd1;
	localparam [2:0] S_L2_WAIT  = 3'd4;
	localparam [2:0] S_L2_WAIT2 = 3'd6;
	localparam [2:0] S_L2_CHECK = 3'd5;
	localparam [2:0] S_WALK     = 3'd2;
	localparam [2:0] S_REFILL   = 3'd3;

	localparam integer NG_OUT      = (NUM_CLIENTS + 1) / 2;
	localparam integer N_OUT_PA_SL = (PA_BITS + 11) / 12;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [2:0] state;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [2:0] state_ce;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [2:0] state_ce2;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [2:0] state_ce3;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [2:0] state_ce4;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]      state_out_g [0:NG_OUT-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_out_g   [0:NG_OUT-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]      state_wlk_g;
	(* max_fanout = 16 *) reg                r_refill_fault;
	(* keep = "true", equivalent_register_removal = "no" *) reg [PPN_BITS-1:0] r_refill_pfn;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0]          r_refill_flags;
	assign l1_refill_pfn   = r_refill_pfn;
	assign l1_refill_flags = r_refill_flags;

	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] r_ref_out_ack;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] r_ref_out_flt;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] r_ref_out_flg;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_OUT_PA_SL-1:0] r_ref_out_pa_sel [0:NUM_CLIENTS-1];

	/* Registered output registers (used in ASIC synthesis for zero feedthrough) */
	(* max_fanout = 16 *) reg [NUM_CLIENTS-1:0]         r_client_ack;
	(* max_fanout = 16 *) reg [NUM_CLIENTS-1:0]         r_client_fault;
	(* max_fanout = 16 *) reg [NUM_CLIENTS*PA_BITS-1:0] r_client_pa;
	(* max_fanout = 16 *) reg [NUM_CLIENTS*6-1:0]       r_client_flags;

	assign out_done_mask = (REG_CLIENT_OUT != 0) ? (r_client_ack | r_client_fault) : {NUM_CLIENTS{1'b0}};

	genvar gout;
	generate
	for (gout = 0; gout < NUM_CLIENTS; gout = gout + 1) begin : g_client_out
		wire [FC_W-1:0] act_ref_g = (gout < (NUM_CLIENTS / 2)) ? active_client_ref_a : active_client_ref_b;
		(* keep = "true", dont_touch = "true" *) wire refill_now_hi  = st_is_refill_c[gout] & (act_ref_g == gout[FC_W-1:0]);
		(* keep = "true", dont_touch = "true" *) wire refill_now_hi2 = st_is_refill_c[gout] & (act_ref_g == gout[FC_W-1:0]);
		(* keep = "true", dont_touch = "true" *) wire refill_now_lo  = st_is_refill_c[gout] & (act_ref_g == gout[FC_W-1:0]);
		(* keep = "true", dont_touch = "true" *) wire refill_now_flg = st_is_refill_c[gout] & (act_ref_g == gout[FC_W-1:0]);
		(* keep = "true", dont_touch = "true" *) wire refill_now_ctl = st_is_refill_c[gout] & (act_ref_g == gout[FC_W-1:0]);

		reg [PA_BITS-1:16] r_l1_pa_w0_hi;
		reg [15:0]         r_l1_pa_w0_lo;
		reg [5:0]          r_l1_flg_w0;
		reg [PA_BITS-1:16] r_l1_pa_w1_hi;
		reg [15:0]         r_l1_pa_w1_lo;
		reg [5:0]          r_l1_flg_w1;
		(* keep = "true", equivalent_register_removal = "no" *) reg r_l1_hit_w1_pa, r_l1_hit_w1_pb;
		(* keep = "true", equivalent_register_removal = "no" *) reg r_l1_hit_w1_flg;
		reg [PA_BITS-1:16] r_ref_pa_hi;
		reg [15:0]         r_ref_pa_lo;
		reg [5:0]          r_ref_flg;

		(* keep = "true", equivalent_register_removal = "no" *) reg r_is_refill_hi;
		(* keep = "true", equivalent_register_removal = "no" *) reg r_is_refill_lo;
		(* keep = "true", equivalent_register_removal = "no" *) reg r_is_refill_flg;

		(* keep = "true", equivalent_register_removal = "no" *) reg r_client_ack_l1;
		(* keep = "true", equivalent_register_removal = "no" *) reg r_client_ack_ref;

		always @(posedge clk_mmu or posedge rst_mmu_int) begin
			if (rst_mmu_int) begin
				r_l1_pa_w0_hi   <= {(PA_BITS-16){1'b0}};
				r_l1_pa_w0_lo   <= 16'd0;
				r_l1_flg_w0     <= 6'd0;
				r_l1_pa_w1_hi   <= {(PA_BITS-16){1'b0}};
				r_l1_pa_w1_lo   <= 16'd0;
				r_l1_flg_w1     <= 6'd0;
				r_l1_hit_w1_pa  <= 1'b0;
				r_l1_hit_w1_pb  <= 1'b0;
				r_l1_hit_w1_flg <= 1'b0;
				r_ref_pa_hi     <= {(PA_BITS-16){1'b0}};
				r_ref_pa_lo     <= 16'd0;
				r_ref_flg       <= 6'd0;
			end else begin
				r_l1_pa_w0_hi   <= l1_pfn_w0[gout*PPN_BITS + 4 +: PA_HI_W];
				r_l1_pa_w0_lo   <= {l1_pfn_w0[gout*PPN_BITS +: 4], client_req_va[gout*VA_BITS +: 12]};
				r_l1_flg_w0     <= l1_flags_w0[gout*6 +: 6];

				r_l1_pa_w1_hi   <= l1_pfn_w1[gout*PPN_BITS + 4 +: PA_HI_W];
				r_l1_pa_w1_lo   <= {l1_pfn_w1[gout*PPN_BITS +: 4], client_req_va[gout*VA_BITS +: 12]};
				r_l1_flg_w1     <= l1_flags_w1[gout*6 +: 6];

				r_l1_hit_w1_pa  <= l1_hit_w1[gout];
				r_l1_hit_w1_pb  <= l1_hit_w1[gout];
				r_l1_hit_w1_flg <= l1_hit_w1[gout];

				if (refill_now_hi)  r_ref_pa_hi[23:16]         <= r_refill_pfn[11:4];
				if (refill_now_hi2) r_ref_pa_hi[PA_BITS-1:24]  <= r_refill_pfn[PPN_BITS-1:12];
				if (refill_now_lo)  r_ref_pa_lo <= {r_refill_pfn[3:0], active_offset};
				if (refill_now_flg) r_ref_flg   <= r_refill_flags;
			end
		end

		always @(posedge clk_mmu or posedge rst_mmu_int) begin
			if (rst_mmu_int) begin
				r_client_ack_l1      <= 1'b0;
				r_client_ack_ref     <= 1'b0;
				r_client_fault[gout] <= 1'b0;
				r_is_refill_hi       <= 1'b0;
				r_is_refill_lo       <= 1'b0;
				r_is_refill_flg      <= 1'b0;
			end else begin
				/* l1_hit[gout] already requires st_is_idle_c[gout] == 1 (0 during S_REFILL) */
				r_client_ack_l1 <= l1_hit[gout];
				if (st_is_refill_c[gout]) begin
					r_client_ack_ref     <= refill_now_ctl & !r_refill_fault;
					r_client_fault[gout] <= refill_now_ctl & r_refill_fault;
					r_is_refill_hi       <= refill_now_ctl;
					r_is_refill_lo       <= refill_now_ctl;
					r_is_refill_flg      <= refill_now_ctl;
				end else begin
					r_client_ack_ref     <= 1'b0;
					r_client_fault[gout] <= 1'b0;
					r_is_refill_hi       <= 1'b0;
					r_is_refill_lo       <= 1'b0;
					r_is_refill_flg      <= 1'b0;
				end
			end
		end

		wire [PA_BITS-1:16] l1_pa_hi_mux = {
			r_l1_hit_w1_pa ? r_l1_pa_w1_hi[PA_BITS-1:24] : r_l1_pa_w0_hi[PA_BITS-1:24],
			r_l1_hit_w1_pb ? r_l1_pa_w1_hi[23:16] : r_l1_pa_w0_hi[23:16]
		};
		wire [15:0]         l1_pa_lo_mux = r_l1_hit_w1_pb  ? r_l1_pa_w1_lo : r_l1_pa_w0_lo;
		wire [5:0]          l1_flg_mux   = r_l1_hit_w1_flg ? r_l1_flg_w1   : r_l1_flg_w0;

		always @(*) begin
			r_client_ack[gout]                        = r_client_ack_l1 | r_client_ack_ref;
			r_client_pa[gout*PA_BITS + 16 +: PA_HI_W] = r_is_refill_hi  ? r_ref_pa_hi : l1_pa_hi_mux;
			r_client_pa[gout*PA_BITS + 0  +: 16]      = r_is_refill_lo  ? r_ref_pa_lo : l1_pa_lo_mux;
			r_client_flags[gout*6 +: 6]               = r_is_refill_flg ? r_ref_flg   : l1_flg_mux;
		end
	end
	endgenerate

	genvar go_grp, go_pa;
	generate
	for (go_grp = 0; go_grp < NUM_CLIENTS; go_grp = go_grp + 1) begin : g_ref_out_sel
		localparam integer GO = go_grp / 2;
		wire is_ref_g = (state_out_g[GO] == S_L2_CHECK && l2_hit) ||
		                (state_out_g[GO] == S_WALK && (walker_done || walker_fault));
		wire is_flt_g = (state_out_g[GO] == S_WALK && walker_fault);
		wire ref_hit_c = is_ref_g && (act_out_g[GO] == go_grp[FC_W-1:0]);
		always @(posedge clk_mmu or posedge rst_mmu_int) begin
			if (rst_mmu_int) begin
				r_ref_out_ack[go_grp]    <= 1'b0;
				r_ref_out_flt[go_grp]    <= 1'b0;
				r_ref_out_flg[go_grp]    <= 1'b0;
				r_ref_out_pa_sel[go_grp] <= {N_OUT_PA_SL{1'b0}};
			end else begin
				r_ref_out_ack[go_grp]    <= ref_hit_c && !is_flt_g;
				r_ref_out_flt[go_grp]    <= ref_hit_c && is_flt_g;
				r_ref_out_flg[go_grp]    <= ref_hit_c;
				r_ref_out_pa_sel[go_grp] <= {N_OUT_PA_SL{ref_hit_c}};
			end
		end
	end
	if (REG_CLIENT_OUT != 0) begin : g_reg_out
		always @(*) begin
			client_ack   = r_client_ack;
			client_fault = r_client_fault;
			client_pa    = r_client_pa;
			client_flags = r_client_flags;
		end
	end else begin : g_comb_out
		wire [PA_BITS-1:0] ref_pa_full = {r_refill_pfn, active_offset};
		for (go_grp = 0; go_grp < NUM_CLIENTS; go_grp = go_grp + 1) begin : g_c_out
			wire [PPN_BITS-1:0] l1_pfn_c = l1_hit_pfn[go_grp*PPN_BITS +: PPN_BITS];
			wire [11:0]         l1_off_c = client_req_va[go_grp*VA_BITS +: 12];
			wire [5:0]          l1_fg_c  = l1_hit_flags[go_grp*6 +: 6];
			wire [5:0]          comb_fg_c = ~((~({6{r_ref_out_flg[go_grp]}} & r_refill_flags)) & (~l1_fg_c));
			always @(*) begin
				client_ack[go_grp]          = l1_hit[go_grp] | r_ref_out_ack[go_grp];
				client_fault[go_grp]        = r_ref_out_flt[go_grp];
				client_flags[go_grp*6 +: 6] = comb_fg_c;
			end
			for (go_pa = 0; go_pa < N_OUT_PA_SL; go_pa = go_pa + 1) begin : g_pa_sl
				localparam integer OPB = go_pa * 12;
				localparam integer OPW = (OPB + 12 <= PA_BITS) ? 12 : (PA_BITS - OPB);
				wire [OPW-1:0] l1_pa_sl;
				if (go_pa == 0) begin : g_pa0
					assign l1_pa_sl = {OPW{l1_hit[go_grp]}} & l1_off_c[0 +: OPW];
				end else begin : g_pan
					assign l1_pa_sl = l1_pfn_c[(OPB-12) +: OPW];
				end
				wire [OPW-1:0] comb_pa_sl = ~((~({OPW{r_ref_out_pa_sel[go_grp][go_pa]}} & ref_pa_full[OPB +: OPW])) & (~l1_pa_sl));
				always @(*) begin
					client_pa[go_grp*PA_BITS + OPB +: OPW] = comb_pa_sl;
				end
			end
		end
	end
	endgenerate

	/* Client miss priority grant logic (replicated per consumer group for <= 12 gate fanout) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] r_client_miss_a;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] r_client_miss_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] r_client_miss_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] r_client_miss_d;
	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			r_client_miss_a <= {NUM_CLIENTS{1'b0}};
			r_client_miss_b <= {NUM_CLIENTS{1'b0}};
			r_client_miss_c <= {NUM_CLIENTS{1'b0}};
			r_client_miss_d <= {NUM_CLIENTS{1'b0}};
		end else begin
			r_client_miss_a <= l1_miss;
			r_client_miss_b <= l1_miss;
			r_client_miss_c <= l1_miss;
			r_client_miss_d <= l1_miss;
		end
	end

	wire any_miss_a = |r_client_miss_a;
	wire any_miss_b = |r_client_miss_b;
	wire any_miss_c = |r_client_miss_c;
	wire any_miss_d = |r_client_miss_d;
	reg [FC_W-1:0] next_client_a;
	reg [FC_W-1:0] next_client_b;
	reg [FC_W-1:0] next_client_c;
	reg [FC_W-1:0] next_client_d;
	integer nc;
	always @(*) begin
		next_client_a = {FC_W{1'b0}};
		next_client_b = {FC_W{1'b0}};
		next_client_c = {FC_W{1'b0}};
		next_client_d = {FC_W{1'b0}};
		for (nc = NUM_CLIENTS - 1; nc >= 0; nc = nc - 1) begin
			if (r_client_miss_a[nc]) next_client_a = nc[FC_W-1:0];
			if (r_client_miss_b[nc]) next_client_b = nc[FC_W-1:0];
			if (r_client_miss_c[nc]) next_client_c = nc[FC_W-1:0];
			if (r_client_miss_d[nc]) next_client_d = nc[FC_W-1:0];
		end
	end

	/* Active client context registers with replicated client select to avoid high fanout */
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_vpn_lo_a;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_vpn_lo_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_vpn_lo_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_vpn_lo_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_vpn_lk_a;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_vpn_lk_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_vpn_rf0;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_vpn_rf1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_vpn_rf2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_vpn_rf3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_vpn_hi [0:N_ACT_VPN_HI_SL-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_off_a;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_off_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [FC_W-1:0] act_client_meta;

`ifdef SYNTH_KINTEX7
	wire act_ce_a, act_ce_a2, act_ce_b, act_ce_b2, act_ce_c, act_ce_c2, act_ce_d;
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_acea (.I0(any_miss_a), .I1(state_ce[0]),  .I2(state_ce[1]),  .I3(state_ce[2]),  .O(act_ce_a));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_aceb (.I0(any_miss_b), .I1(state_ce[0]),  .I2(state_ce[1]),  .I3(state_ce[2]),  .O(act_ce_b));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_acea2(.I0(any_miss_a), .I1(state_ce2[0]), .I2(state_ce2[1]), .I3(state_ce2[2]), .O(act_ce_a2));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_aceb2(.I0(any_miss_b), .I1(state_ce2[0]), .I2(state_ce2[1]), .I3(state_ce2[2]), .O(act_ce_b2));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_acec (.I0(any_miss_c), .I1(state_ce3[0]), .I2(state_ce3[1]), .I3(state_ce3[2]), .O(act_ce_c));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_acec2(.I0(any_miss_d), .I1(state_ce3[0]), .I2(state_ce3[1]), .I3(state_ce3[2]), .O(act_ce_c2));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_aced (.I0(any_miss_d), .I1(state_ce[0]),  .I2(state_ce[1]),  .I3(state_ce[2]),  .O(act_ce_d));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire act_ce_a, act_ce_a2, act_ce_b, act_ce_b2, act_ce_c, act_ce_c2, act_ce_d;
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_acea (.I0(any_miss_a), .I1(state_ce[0]),  .I2(state_ce[1]),  .I3(state_ce[2]),  .O(act_ce_a));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_aceb (.I0(any_miss_b), .I1(state_ce[0]),  .I2(state_ce[1]),  .I3(state_ce[2]),  .O(act_ce_b));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_acea2(.I0(any_miss_a), .I1(state_ce2[0]), .I2(state_ce2[1]), .I3(state_ce2[2]), .O(act_ce_a2));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_aceb2(.I0(any_miss_b), .I1(state_ce2[0]), .I2(state_ce2[1]), .I3(state_ce2[2]), .O(act_ce_b2));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_acec (.I0(any_miss_c), .I1(state_ce3[0]), .I2(state_ce3[1]), .I3(state_ce3[2]), .O(act_ce_c));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_acec2(.I0(any_miss_d), .I1(state_ce3[0]), .I2(state_ce3[1]), .I3(state_ce3[2]), .O(act_ce_c2));
	(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_aced (.I0(any_miss_d), .I1(state_ce[0]),  .I2(state_ce[1]),  .I3(state_ce[2]),  .O(act_ce_d));
`else
	wire act_ce_a  = (state_ce  == S_IDLE && any_miss_a);
	wire act_ce_a2 = (state_ce  == S_IDLE && any_miss_b);
	wire act_ce_b  = (state_ce2 == S_IDLE && any_miss_a);
	wire act_ce_b2 = (state_ce2 == S_IDLE && any_miss_b);
	wire act_ce_c  = (state_ce3 == S_IDLE && any_miss_c);
	wire act_ce_c2 = (state_ce3 == S_IDLE && any_miss_d);
	wire act_ce_d  = (state_ce4 == S_IDLE && any_miss_c);
`endif

	integer aoi;
	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			active_client       <= {FC_W{1'b0}};
			active_client_hi    <= {FC_W{1'b0}};
			active_client_flt   <= {FC_W{1'b0}};
		end else if (act_ce_a) begin
			active_client       <= next_client_a;
			active_client_hi    <= next_client_a;
			active_client_flt   <= next_client_a;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			active_client_l1    <= {FC_W{1'b0}};
			active_client_ref_a <= {FC_W{1'b0}};
			active_client_ref_b <= {FC_W{1'b0}};
		end else if (act_ce_a2) begin
			active_client_l1    <= next_client_a;
			active_client_ref_a <= next_client_a;
			active_client_ref_b <= next_client_a;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			for (aoi = 0; aoi < NG_OUT; aoi = aoi + 1)
				act_out_g[aoi] <= {FC_W{1'b0}};
			act_client_vpn_rf2 <= {FC_W{1'b0}};
		end else if (act_ce_d) begin
			for (aoi = 0; aoi < NG_OUT; aoi = aoi + 1)
				act_out_g[aoi] <= next_client_d;
			act_client_vpn_rf2 <= next_client_d;
		end
	end

	integer avhi;
	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			act_client_vpn_lo_a <= {FC_W{1'b0}};
			act_client_vpn_lo_b <= {FC_W{1'b0}};
			act_client_vpn_lo_c <= {FC_W{1'b0}};
			act_client_vpn_lo_d <= {FC_W{1'b0}};
		end else if (act_ce_b) begin
			act_client_vpn_lo_a <= next_client_b;
			act_client_vpn_lo_b <= next_client_b;
			act_client_vpn_lo_c <= next_client_b;
			act_client_vpn_lo_d <= next_client_b;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			act_client_off_a    <= {FC_W{1'b0}};
			act_client_off_b    <= {FC_W{1'b0}};
			act_client_meta     <= {FC_W{1'b0}};
		end else if (act_ce_b2) begin
			act_client_off_a    <= next_client_b;
			act_client_off_b    <= next_client_b;
			act_client_meta     <= next_client_b;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			act_client_vpn_lk_a <= {FC_W{1'b0}};
			act_client_vpn_lk_b <= {FC_W{1'b0}};
			act_client_vpn_rf0  <= {FC_W{1'b0}};
			act_client_vpn_rf1  <= {FC_W{1'b0}};
		end else if (act_ce_c) begin
			act_client_vpn_lk_a <= next_client_c;
			act_client_vpn_lk_b <= next_client_c;
			act_client_vpn_rf0  <= next_client_c;
			act_client_vpn_rf1  <= next_client_c;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			act_client_vpn_rf3  <= {FC_W{1'b0}};
			for (avhi = 0; avhi < N_ACT_VPN_HI_SL; avhi = avhi + 1)
				act_client_vpn_hi[avhi] <= {FC_W{1'b0}};
		end else if (act_ce_c2) begin
			act_client_vpn_rf3  <= next_client_c;
			for (avhi = 0; avhi < N_ACT_VPN_HI_SL; avhi = avhi + 1)
				act_client_vpn_hi[avhi] <= next_client_c;
		end
	end

	/* Registered 1-cycle enables for S_L2_LOOKUP latch stage (<= 12 fanout per FF) */
	(* keep = "true", equivalent_register_removal = "no" *) reg r_en_act_vpn_hi, r_en_act_vpn_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS-1:0] r_en_l1_vpn_hi, r_en_l1_vpn_lo, r_en_l1_sess;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_en_l2_ref_vpn_hi, r_en_l2_ref_vpn_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_en_wlk_vpn_hi, r_en_wlk_vpn_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_en_flt_vpn_hi, r_en_flt_vpn_lo;
	(* keep = "true", dont_touch = "true" *) reg r_en_act_meta, r_en_act_offset;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_en_l2_meta, r_en_wlk_sess_a, r_en_wlk_sess_b, r_en_wlk_sess_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_en_l2_lk_vpn_hi, r_en_l2_lk_vpn_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_en_l2_lk_w0_a, r_en_l2_lk_w0_b, r_en_l2_lk_w0_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_en_l2_lk_w1_a, r_en_l2_lk_w1_b, r_en_l2_lk_w1_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_en_l2_lk_w2_a, r_en_l2_lk_w2_b, r_en_l2_lk_w2_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_en_l2_lk_w3_a, r_en_l2_lk_w3_b, r_en_l2_lk_w3_c;

	(* keep = "true", equivalent_register_removal = "no" *) reg ce_w0_vpn_a, ce_w0_vpn_b, ce_w0_pfn_a, ce_w0_pfn_b, ce_w0_flg;
	(* keep = "true", equivalent_register_removal = "no" *) reg ce_w1_vpn_a, ce_w1_vpn_b, ce_w1_pfn_a, ce_w1_pfn_b, ce_w1_flg;
	(* keep = "true", equivalent_register_removal = "no" *) reg ce_w2_vpn_a, ce_w2_vpn_b, ce_w2_pfn_a, ce_w2_pfn_b, ce_w2_flg;
	(* keep = "true", equivalent_register_removal = "no" *) reg ce_w3_vpn_a, ce_w3_vpn_b, ce_w3_pfn_a, ce_w3_pfn_b, ce_w3_flg;

	wire kick_idle_0 = (state_ce  == S_IDLE && any_miss_c);
	wire kick_idle_1 = (state_ce  == S_IDLE && any_miss_d);
	wire kick_idle_2 = (state_ce2 == S_IDLE && any_miss_c);
	wire kick_idle_3 = (state_ce4 == S_IDLE && any_miss_a);
	wire kick_idle_4 = (state_ce4 == S_IDLE && any_miss_b);
	wire kick_idle_5 = (state_ce4 == S_IDLE && any_miss_d);

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			r_en_act_vpn_hi    <= 1'b0; r_en_act_vpn_lo    <= 1'b0;
			r_en_l1_vpn_hi     <= {NUM_CLIENTS{1'b0}};
			r_en_l1_vpn_lo     <= {NUM_CLIENTS{1'b0}};
			r_en_l1_sess       <= {NUM_CLIENTS{1'b0}};
			r_en_l2_ref_vpn_hi <= 1'b0; r_en_l2_ref_vpn_lo <= 1'b0;
			r_en_wlk_vpn_hi    <= 1'b0; r_en_wlk_vpn_lo    <= 1'b0;
			r_en_flt_vpn_hi    <= 1'b0; r_en_flt_vpn_lo    <= 1'b0;
			r_en_act_meta      <= 1'b0; r_en_act_offset    <= 1'b0;
			r_en_l2_meta       <= 1'b0; r_en_wlk_sess_a    <= 1'b0; r_en_wlk_sess_b <= 1'b0; r_en_wlk_sess_c <= 1'b0;
			r_en_l2_lk_vpn_hi  <= 1'b0; r_en_l2_lk_vpn_lo  <= 1'b0;
			r_en_l2_lk_w0_a    <= 1'b0; r_en_l2_lk_w0_b    <= 1'b0; r_en_l2_lk_w0_c <= 1'b0;
			r_en_l2_lk_w1_a    <= 1'b0; r_en_l2_lk_w1_b    <= 1'b0; r_en_l2_lk_w1_c <= 1'b0;
			r_en_l2_lk_w2_a    <= 1'b0; r_en_l2_lk_w2_b    <= 1'b0; r_en_l2_lk_w2_c <= 1'b0;
			r_en_l2_lk_w3_a    <= 1'b0; r_en_l2_lk_w3_b    <= 1'b0; r_en_l2_lk_w3_c <= 1'b0;
			ce_w0_vpn_a <= 1'b0; ce_w0_vpn_b <= 1'b0; ce_w0_pfn_a <= 1'b0; ce_w0_pfn_b <= 1'b0; ce_w0_flg <= 1'b0;
			ce_w1_vpn_a <= 1'b0; ce_w1_vpn_b <= 1'b0; ce_w1_pfn_a <= 1'b0; ce_w1_pfn_b <= 1'b0; ce_w1_flg <= 1'b0;
			ce_w2_vpn_a <= 1'b0; ce_w2_vpn_b <= 1'b0; ce_w2_pfn_a <= 1'b0; ce_w2_pfn_b <= 1'b0; ce_w2_flg <= 1'b0;
			ce_w3_vpn_a <= 1'b0; ce_w3_vpn_b <= 1'b0; ce_w3_pfn_a <= 1'b0; ce_w3_pfn_b <= 1'b0; ce_w3_flg <= 1'b0;
		end else begin
			r_en_act_vpn_hi    <= kick_idle_0; r_en_act_vpn_lo    <= kick_idle_0;
			r_en_l1_vpn_hi     <= {NUM_CLIENTS{kick_idle_0}};
			r_en_l1_vpn_lo     <= {NUM_CLIENTS{kick_idle_1}};
			r_en_l1_sess       <= {NUM_CLIENTS{kick_idle_1}};
			r_en_l2_ref_vpn_hi <= kick_idle_0; r_en_l2_ref_vpn_lo <= kick_idle_0;
			r_en_wlk_vpn_hi    <= kick_idle_0; r_en_wlk_vpn_lo    <= kick_idle_0;
			r_en_flt_vpn_hi    <= kick_idle_2; r_en_flt_vpn_lo    <= kick_idle_2;
			r_en_act_meta      <= kick_idle_2; r_en_act_offset    <= kick_idle_2;
			r_en_l2_meta       <= kick_idle_2; r_en_wlk_sess_a    <= kick_idle_2; r_en_wlk_sess_b <= kick_idle_2; r_en_wlk_sess_c <= kick_idle_2;
			r_en_l2_lk_vpn_hi  <= kick_idle_2; r_en_l2_lk_vpn_lo  <= kick_idle_2;
			r_en_l2_lk_w0_a    <= kick_idle_3; r_en_l2_lk_w0_b    <= kick_idle_3; r_en_l2_lk_w0_c <= kick_idle_3;
			r_en_l2_lk_w1_a    <= kick_idle_3; r_en_l2_lk_w1_b    <= kick_idle_3; r_en_l2_lk_w1_c <= kick_idle_3;
			r_en_l2_lk_w2_a    <= kick_idle_3; r_en_l2_lk_w2_b    <= kick_idle_3; r_en_l2_lk_w2_c <= kick_idle_3;
			r_en_l2_lk_w3_a    <= kick_idle_3; r_en_l2_lk_w3_b    <= kick_idle_3; r_en_l2_lk_w3_c <= kick_idle_3;
			ce_w0_vpn_a <= kick_idle_4; ce_w0_vpn_b <= kick_idle_4; ce_w0_pfn_a <= kick_idle_4; ce_w0_pfn_b <= kick_idle_4; ce_w0_flg <= kick_idle_4;
			ce_w1_vpn_a <= kick_idle_4; ce_w1_vpn_b <= kick_idle_4; ce_w1_pfn_a <= kick_idle_4; ce_w1_pfn_b <= kick_idle_4; ce_w1_flg <= kick_idle_4;
			ce_w2_vpn_a <= kick_idle_5; ce_w2_vpn_b <= kick_idle_5; ce_w2_pfn_a <= kick_idle_5; ce_w2_pfn_b <= kick_idle_5; ce_w2_flg <= kick_idle_5;
			ce_w3_vpn_a <= kick_idle_5; ce_w3_vpn_b <= kick_idle_5; ce_w3_pfn_a <= kick_idle_5; ce_w3_pfn_b <= kick_idle_5; ce_w3_flg <= kick_idle_5;
		end
	end

	reg [3:0]          sel_session;
	reg [9:0]          sel_vpn_lo_a, sel_vpn_lo_b;
	reg [5:0]          raw_lo_lk_a, raw_lo_lk_b;
	reg [5:0]          raw_lo_ref_0, raw_lo_ref_1, raw_lo_ref_2, raw_lo_ref_3;
	wire [VPN_HI_W-1:0] sel_vpn_hi;
	reg [11:0]         sel_offset;
	reg [1:0]          sel_type;
	integer            sci;

	genvar gvhs;
	generate
		for (gvhs = 0; gvhs < N_ACT_VPN_HI_SL; gvhs = gvhs + 1) begin : g_sel_vhi_sl
			localparam integer HB = gvhs * 6;
			localparam integer HW = (HB + 6 <= VPN_HI_W) ? 6 : (VPN_HI_W - HB);
			reg [HW-1:0] vhi_sl;
			wire [FC_W-1:0] act_hi_cur = act_client_vpn_hi[gvhs];
			integer sci_h;
			always @(*) begin
				vhi_sl = {HW{1'b0}};
				for (sci_h = 0; sci_h < NUM_CLIENTS; sci_h = sci_h + 1) begin
					if (act_hi_cur == sci_h[FC_W-1:0])
						vhi_sl = client_req_va[sci_h*VA_BITS + 22 + HB +: HW];
				end
			end
			assign sel_vpn_hi[HB +: HW] = vhi_sl;
		end
	endgenerate

	always @(*) begin
		sel_vpn_lo_a[4:0] = 5'd0;
		sel_vpn_lo_a[9:5] = 5'd0;
		sel_vpn_lo_b[4:0] = 5'd0;
		sel_vpn_lo_b[9:5] = 5'd0;
		raw_lo_lk_a  = 6'd0;
		raw_lo_lk_b  = 6'd0;
		raw_lo_ref_0 = 6'd0;
		raw_lo_ref_1 = 6'd0;
		raw_lo_ref_2 = 6'd0;
		raw_lo_ref_3 = 6'd0;
		sel_offset[5:0]  = 6'd0;
		sel_offset[11:6] = 6'd0;
		sel_session  = 4'd0;
		sel_type     = 2'd0;
		for (sci = 0; sci < NUM_CLIENTS; sci = sci + 1) begin
			if (act_client_vpn_lo_a == sci[FC_W-1:0])
				sel_vpn_lo_a[4:0] = client_req_va[sci*VA_BITS + 12 +: 5];
			if (act_client_vpn_lo_b == sci[FC_W-1:0])
				sel_vpn_lo_a[9:5] = client_req_va[sci*VA_BITS + 17 +: 5];
			if (act_client_vpn_lo_c == sci[FC_W-1:0])
				sel_vpn_lo_b[4:0] = client_req_va[sci*VA_BITS + 12 +: 5];
			if (act_client_vpn_lo_d == sci[FC_W-1:0])
				sel_vpn_lo_b[9:5] = client_req_va[sci*VA_BITS + 17 +: 5];
			if (act_client_vpn_lk_a == sci[FC_W-1:0])
				raw_lo_lk_a = client_req_va[sci*VA_BITS + 12 +: 6];
			if (act_client_vpn_lk_b == sci[FC_W-1:0])
				raw_lo_lk_b = client_req_va[sci*VA_BITS + 12 +: 6];
			if (act_client_vpn_rf0 == sci[FC_W-1:0])
				raw_lo_ref_0 = client_req_va[sci*VA_BITS + 12 +: 6];
			if (act_client_vpn_rf1 == sci[FC_W-1:0])
				raw_lo_ref_1 = client_req_va[sci*VA_BITS + 12 +: 6];
			if (act_client_vpn_rf2 == sci[FC_W-1:0])
				raw_lo_ref_2 = client_req_va[sci*VA_BITS + 12 +: 6];
			if (act_client_vpn_rf3 == sci[FC_W-1:0])
				raw_lo_ref_3 = client_req_va[sci*VA_BITS + 12 +: 6];
			if (act_client_off_a == sci[FC_W-1:0])
				sel_offset[5:0] = client_req_va[sci*VA_BITS +: 6];
			if (act_client_off_b == sci[FC_W-1:0])
				sel_offset[11:6] = client_req_va[sci*VA_BITS + 6 +: 6];
			if (act_client_meta == sci[FC_W-1:0]) begin
				sel_session = client_req_session[sci*4 +: 4];
				sel_type    = client_req_type[sci*2 +: 2];
			end
		end
	end

	wire [5:0] sel_vpn_lk_w0_a, sel_vpn_lk_w0_b;
	wire [5:0] sel_vpn_lk_w1_a, sel_vpn_lk_w1_b;
	wire [5:0] sel_vpn_lk_w2_a, sel_vpn_lk_w2_b;
	wire [5:0] sel_vpn_lk_w3_a, sel_vpn_lk_w3_b;
	wire [5:0] sel_vpn_ref_w0_vpn, sel_vpn_ref_w0_pfn, sel_vpn_ref_w0_flg;
	wire [5:0] sel_vpn_ref_w1_vpn, sel_vpn_ref_w1_pfn, sel_vpn_ref_w1_flg;
	wire [5:0] sel_vpn_ref_w2_vpn, sel_vpn_ref_w2_pfn, sel_vpn_ref_w2_flg;
	wire [5:0] sel_vpn_ref_w3_vpn, sel_vpn_ref_w3_pfn, sel_vpn_ref_w3_flg;

`ifdef SYNTH_KINTEX7
	genvar gbit;
	generate
	for (gbit = 0; gbit < 6; gbit = gbit + 1) begin : g_lk_buf
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_lk0_a (.I0(raw_lo_lk_a[gbit]), .O(sel_vpn_lk_w0_a[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_lk0_b (.I0(raw_lo_lk_a[gbit]), .O(sel_vpn_lk_w0_b[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_lk1_a (.I0(raw_lo_lk_a[gbit]), .O(sel_vpn_lk_w1_a[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_lk1_b (.I0(raw_lo_lk_a[gbit]), .O(sel_vpn_lk_w1_b[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_lk2_a (.I0(raw_lo_lk_b[gbit]), .O(sel_vpn_lk_w2_a[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_lk2_b (.I0(raw_lo_lk_b[gbit]), .O(sel_vpn_lk_w2_b[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_lk3_a (.I0(raw_lo_lk_b[gbit]), .O(sel_vpn_lk_w3_a[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_lk3_b (.I0(raw_lo_lk_b[gbit]), .O(sel_vpn_lk_w3_b[gbit]));

		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf0_v (.I0(raw_lo_ref_0[gbit]), .O(sel_vpn_ref_w0_vpn[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf0_p (.I0(raw_lo_ref_0[gbit]), .O(sel_vpn_ref_w0_pfn[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf0_f (.I0(raw_lo_ref_0[gbit]), .O(sel_vpn_ref_w0_flg[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf1_v (.I0(raw_lo_ref_1[gbit]), .O(sel_vpn_ref_w1_vpn[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf1_p (.I0(raw_lo_ref_1[gbit]), .O(sel_vpn_ref_w1_pfn[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf1_f (.I0(raw_lo_ref_1[gbit]), .O(sel_vpn_ref_w1_flg[gbit]));

		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf2_v (.I0(raw_lo_ref_2[gbit]), .O(sel_vpn_ref_w2_vpn[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf2_p (.I0(raw_lo_ref_2[gbit]), .O(sel_vpn_ref_w2_pfn[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf2_f (.I0(raw_lo_ref_2[gbit]), .O(sel_vpn_ref_w2_flg[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf3_v (.I0(raw_lo_ref_3[gbit]), .O(sel_vpn_ref_w3_vpn[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf3_p (.I0(raw_lo_ref_3[gbit]), .O(sel_vpn_ref_w3_pfn[gbit]));
		(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_b_rf3_f (.I0(raw_lo_ref_3[gbit]), .O(sel_vpn_ref_w3_flg[gbit]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gbit;
	generate
	for (gbit = 0; gbit < 6; gbit = gbit + 1) begin : g_lk_buf
		assign sel_vpn_lk_w0_a[gbit] = raw_lo_lk_a[gbit];
		assign sel_vpn_lk_w0_b[gbit] = raw_lo_lk_a[gbit];
		assign sel_vpn_lk_w1_a[gbit] = raw_lo_lk_a[gbit];
		assign sel_vpn_lk_w1_b[gbit] = raw_lo_lk_a[gbit];
		assign sel_vpn_lk_w2_a[gbit] = raw_lo_lk_b[gbit];
		assign sel_vpn_lk_w2_b[gbit] = raw_lo_lk_b[gbit];
		assign sel_vpn_lk_w3_a[gbit] = raw_lo_lk_b[gbit];
		assign sel_vpn_lk_w3_b[gbit] = raw_lo_lk_b[gbit];

		assign sel_vpn_ref_w0_vpn[gbit] = raw_lo_ref_0[gbit];
		assign sel_vpn_ref_w0_pfn[gbit] = raw_lo_ref_0[gbit];
		assign sel_vpn_ref_w0_flg[gbit] = raw_lo_ref_0[gbit];
		assign sel_vpn_ref_w1_vpn[gbit] = raw_lo_ref_1[gbit];
		assign sel_vpn_ref_w1_pfn[gbit] = raw_lo_ref_1[gbit];
		assign sel_vpn_ref_w1_flg[gbit] = raw_lo_ref_1[gbit];

		assign sel_vpn_ref_w2_vpn[gbit] = raw_lo_ref_2[gbit];
		assign sel_vpn_ref_w2_pfn[gbit] = raw_lo_ref_2[gbit];
		assign sel_vpn_ref_w2_flg[gbit] = raw_lo_ref_2[gbit];
		assign sel_vpn_ref_w3_vpn[gbit] = raw_lo_ref_3[gbit];
		assign sel_vpn_ref_w3_pfn[gbit] = raw_lo_ref_3[gbit];
		assign sel_vpn_ref_w3_flg[gbit] = raw_lo_ref_3[gbit];
	end
	endgenerate
`else
	assign sel_vpn_lk_w0_a = raw_lo_lk_a;
	assign sel_vpn_lk_w0_b = raw_lo_lk_a;
	assign sel_vpn_lk_w1_a = raw_lo_lk_a;
	assign sel_vpn_lk_w1_b = raw_lo_lk_a;
	assign sel_vpn_lk_w2_a = raw_lo_lk_b;
	assign sel_vpn_lk_w2_b = raw_lo_lk_b;
	assign sel_vpn_lk_w3_a = raw_lo_lk_b;
	assign sel_vpn_lk_w3_b = raw_lo_lk_b;

	assign sel_vpn_ref_w0_vpn = raw_lo_ref_0;
	assign sel_vpn_ref_w0_pfn = raw_lo_ref_0;
	assign sel_vpn_ref_w0_flg = raw_lo_ref_0;
	assign sel_vpn_ref_w1_vpn = raw_lo_ref_1;
	assign sel_vpn_ref_w1_pfn = raw_lo_ref_1;
	assign sel_vpn_ref_w1_flg = raw_lo_ref_1;

	assign sel_vpn_ref_w2_vpn = raw_lo_ref_2;
	assign sel_vpn_ref_w2_pfn = raw_lo_ref_2;
	assign sel_vpn_ref_w2_flg = raw_lo_ref_2;
	assign sel_vpn_ref_w3_vpn = raw_lo_ref_3;
	assign sel_vpn_ref_w3_pfn = raw_lo_ref_3;
	assign sel_vpn_ref_w3_flg = raw_lo_ref_3;
`endif

	integer smi;
`ifdef SYNTH_KINTEX7
	wire [3:0] sel_session_act, sel_session_l2;
	genvar gi_ssa;
	generate
		for (gi_ssa = 0; gi_ssa < 4; gi_ssa = gi_ssa + 1) begin : g_ssa_buf
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_ssab (.I0(sel_session[gi_ssa]), .O(sel_session_act[gi_ssa]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_ssal (.I0(sel_session[gi_ssa]), .O(sel_session_l2[gi_ssa]));
		end
	endgenerate
`else
	wire [3:0] sel_session_act = sel_session;
	wire [3:0] sel_session_l2 = sel_session;
`endif
	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			active_session    <= 4'd0;
			active_type       <= 2'd0;
			for (smi = 0; smi < NUM_CLIENTS; smi = smi + 1)
				l1_ref_sess_c[smi] <= 4'd0;
			l2_ref_sess       <= 4'd0;
			wlk_session       <= 4'd0;
			wlk_sess_g0_r     <= 4'd0;
			wlk_sess_g1_r     <= 4'd0;
			wlk_sess_g2_r     <= 4'd0;
			wlk_sess_g3_r     <= 4'd0;
			wlk_sess_g4_r     <= 4'd0;
			wlk_sess_g5_r     <= 4'd0;
			wlk_sess_g6_r     <= 4'd0;
			wlk_sess_g7_r     <= 4'd0;
			l2_lk_session     <= 4'd0;
			l2_lookup_session <= 4'd0;
		end else begin
			if (r_en_act_meta) begin
				active_session <= sel_session_act;
				active_type    <= sel_type;
			end
			for (smi = 0; smi < NUM_CLIENTS; smi = smi + 1)
				if (r_en_l1_sess[smi]) l1_ref_sess_c[smi] <= sel_session;
			if (r_en_l2_meta) begin
				l2_ref_sess       <= sel_session_l2;
				l2_lk_session     <= sel_session_l2;
				l2_lookup_session <= sel_session_l2;
			end
			if (r_en_wlk_sess_a) begin
				wlk_session   <= sel_session;
				wlk_sess_g0_r <= sel_session;
				wlk_sess_g1_r <= sel_session;
			end
			if (r_en_wlk_sess_c) begin
				wlk_sess_g4_r <= sel_session;
				wlk_sess_g5_r <= sel_session;
			end
			if (r_en_wlk_sess_b) begin
				wlk_sess_g2_r <= sel_session;
				wlk_sess_g3_r <= sel_session;
				wlk_sess_g6_r <= sel_session;
				wlk_sess_g7_r <= sel_session;
			end
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			active_offset <= 12'd0;
		end else if (r_en_act_offset) begin
			active_offset <= sel_offset;
		end
	end

	integer svi;
	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			active_vpn[VPN_BITS-1:10] <= {VPN_HI_W{1'b0}};
			active_vpn[9:0]           <= 10'd0;
			for (svi = 0; svi < NUM_CLIENTS; svi = svi + 1)
				l1_ref_vpn_c[svi] <= {VPN_BITS{1'b0}};
			l2_ref_vpn                <= {VPN_BITS{1'b0}};
			wlk_vpn                   <= {VPN_BITS{1'b0}};
			flt_vpn                   <= {VPN_BITS{1'b0}};
		end else begin
			if (r_en_act_vpn_hi) active_vpn[VPN_BITS-1:10] <= sel_vpn_hi;
			if (r_en_act_vpn_lo) active_vpn[9:0]           <= sel_vpn_lo_a;
			for (svi = 0; svi < NUM_CLIENTS; svi = svi + 1) begin
				if (r_en_l1_vpn_hi[svi]) l1_ref_vpn_c[svi][VPN_BITS-1:10] <= sel_vpn_hi;
				if (r_en_l1_vpn_lo[svi]) l1_ref_vpn_c[svi][9:0]           <= sel_vpn_lo_b;
			end
			if (r_en_l2_ref_vpn_hi) l2_ref_vpn[VPN_BITS-1:10] <= sel_vpn_hi;
			if (r_en_l2_ref_vpn_lo) l2_ref_vpn[9:0]           <= sel_vpn_lo_a;
			if (r_en_wlk_vpn_hi)    wlk_vpn[VPN_BITS-1:10]    <= sel_vpn_hi;
			if (r_en_wlk_vpn_lo)    wlk_vpn[9:0]              <= sel_vpn_lo_a;
			if (r_en_flt_vpn_hi)    flt_vpn[VPN_BITS-1:10]    <= sel_vpn_hi;
			if (r_en_flt_vpn_lo)    flt_vpn[9:0]              <= sel_vpn_lo_a;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w0_vpn_a <= 6'h00; l2_ref_w0_vpn_b <= 6'h00; l2_ref_w0_vpn_c <= 6'h00;
		end else begin
			if (ce_w0_vpn_a) begin l2_ref_w0_vpn_a <= sel_vpn_ref_w0_vpn; l2_ref_w0_vpn_b <= sel_vpn_ref_w0_vpn; end
			if (ce_w0_vpn_b)       l2_ref_w0_vpn_c <= sel_vpn_ref_w0_vpn;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w0_pfn_a <= 6'h00; l2_ref_w0_pfn_b <= 6'h00; l2_ref_w0_pfn_c <= 6'h00; l2_ref_w0_pfn_d <= 6'h00;
		end else begin
			if (ce_w0_pfn_a) begin l2_ref_w0_pfn_a <= sel_vpn_ref_w0_pfn; l2_ref_w0_pfn_b <= sel_vpn_ref_w0_pfn; end
			if (ce_w0_pfn_b) begin l2_ref_w0_pfn_c <= sel_vpn_ref_w0_pfn; l2_ref_w0_pfn_d <= sel_vpn_ref_w0_pfn; end
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w0_flg_a <= 6'h00; l2_ref_w0_flg_b <= 6'h00;
		end else if (ce_w0_flg) begin
			l2_ref_w0_flg_a <= sel_vpn_ref_w0_flg; l2_ref_w0_flg_b <= sel_vpn_ref_w0_flg;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w1_vpn_a <= 6'h01; l2_ref_w1_vpn_b <= 6'h01; l2_ref_w1_vpn_c <= 6'h01;
		end else begin
			if (ce_w1_vpn_a) begin l2_ref_w1_vpn_a <= sel_vpn_ref_w1_vpn; l2_ref_w1_vpn_b <= sel_vpn_ref_w1_vpn; end
			if (ce_w1_vpn_b)       l2_ref_w1_vpn_c <= sel_vpn_ref_w1_vpn;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w1_pfn_a <= 6'h01; l2_ref_w1_pfn_b <= 6'h01; l2_ref_w1_pfn_c <= 6'h01; l2_ref_w1_pfn_d <= 6'h01;
		end else begin
			if (ce_w1_pfn_a) begin l2_ref_w1_pfn_a <= sel_vpn_ref_w1_pfn; l2_ref_w1_pfn_b <= sel_vpn_ref_w1_pfn; end
			if (ce_w1_pfn_b) begin l2_ref_w1_pfn_c <= sel_vpn_ref_w1_pfn; l2_ref_w1_pfn_d <= sel_vpn_ref_w1_pfn; end
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w1_flg_a <= 6'h01; l2_ref_w1_flg_b <= 6'h01;
		end else if (ce_w1_flg) begin
			l2_ref_w1_flg_a <= sel_vpn_ref_w1_flg; l2_ref_w1_flg_b <= sel_vpn_ref_w1_flg;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w2_vpn_a <= 6'h02; l2_ref_w2_vpn_b <= 6'h02; l2_ref_w2_vpn_c <= 6'h02;
		end else begin
			if (ce_w2_vpn_a) begin l2_ref_w2_vpn_a <= sel_vpn_ref_w2_vpn; l2_ref_w2_vpn_b <= sel_vpn_ref_w2_vpn; end
			if (ce_w2_vpn_b)       l2_ref_w2_vpn_c <= sel_vpn_ref_w2_vpn;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w2_pfn_a <= 6'h02; l2_ref_w2_pfn_b <= 6'h02; l2_ref_w2_pfn_c <= 6'h02; l2_ref_w2_pfn_d <= 6'h02;
		end else begin
			if (ce_w2_pfn_a) begin l2_ref_w2_pfn_a <= sel_vpn_ref_w2_pfn; l2_ref_w2_pfn_b <= sel_vpn_ref_w2_pfn; end
			if (ce_w2_pfn_b) begin l2_ref_w2_pfn_c <= sel_vpn_ref_w2_pfn; l2_ref_w2_pfn_d <= sel_vpn_ref_w2_pfn; end
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w2_flg_a <= 6'h02; l2_ref_w2_flg_b <= 6'h02;
		end else if (ce_w2_flg) begin
			l2_ref_w2_flg_a <= sel_vpn_ref_w2_flg; l2_ref_w2_flg_b <= sel_vpn_ref_w2_flg;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w3_vpn_a <= 6'h03; l2_ref_w3_vpn_b <= 6'h03; l2_ref_w3_vpn_c <= 6'h03;
		end else begin
			if (ce_w3_vpn_a) begin l2_ref_w3_vpn_a <= sel_vpn_ref_w3_vpn; l2_ref_w3_vpn_b <= sel_vpn_ref_w3_vpn; end
			if (ce_w3_vpn_b)       l2_ref_w3_vpn_c <= sel_vpn_ref_w3_vpn;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w3_pfn_a <= 6'h03; l2_ref_w3_pfn_b <= 6'h03; l2_ref_w3_pfn_c <= 6'h03; l2_ref_w3_pfn_d <= 6'h03;
		end else begin
			if (ce_w3_pfn_a) begin l2_ref_w3_pfn_a <= sel_vpn_ref_w3_pfn; l2_ref_w3_pfn_b <= sel_vpn_ref_w3_pfn; end
			if (ce_w3_pfn_b) begin l2_ref_w3_pfn_c <= sel_vpn_ref_w3_pfn; l2_ref_w3_pfn_d <= sel_vpn_ref_w3_pfn; end
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_ref_w3_flg_a <= 6'h03; l2_ref_w3_flg_b <= 6'h03;
		end else if (ce_w3_flg) begin
			l2_ref_w3_flg_a <= sel_vpn_ref_w3_flg; l2_ref_w3_flg_b <= sel_vpn_ref_w3_flg;
		end
	end

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			l2_lookup_vpn[VPN_BITS-1:10] <= {VPN_HI_W{1'b0}};
			l2_lookup_vpn[9:0]           <= 10'd0;
			l2_lookup_set_w0_vpn      <= 6'h00;
			l2_lookup_set_w0_pfn_lo   <= 6'h00;
			l2_lookup_set_w0_pfn_hi   <= 6'h00;
			l2_lookup_set_w0_flg      <= 6'h00;
			l2_lookup_set_w0_sl       <= 6'h00;
			l2_lookup_set_w1_vpn      <= 6'h01;
			l2_lookup_set_w1_pfn_lo   <= 6'h01;
			l2_lookup_set_w1_pfn_hi   <= 6'h01;
			l2_lookup_set_w1_flg      <= 6'h01;
			l2_lookup_set_w1_sl       <= 6'h01;
			l2_lookup_set_w2_vpn      <= 6'h02;
			l2_lookup_set_w2_pfn_lo   <= 6'h02;
			l2_lookup_set_w2_pfn_hi   <= 6'h02;
			l2_lookup_set_w2_flg      <= 6'h02;
			l2_lookup_set_w2_sl       <= 6'h02;
			l2_lookup_set_w3_vpn      <= 6'h03;
			l2_lookup_set_w3_pfn_lo   <= 6'h03;
			l2_lookup_set_w3_pfn_hi   <= 6'h03;
			l2_lookup_set_w3_flg      <= 6'h03;
			l2_lookup_set_w3_sl       <= 6'h03;
		end else begin
			if (r_en_l2_lk_vpn_hi) l2_lookup_vpn[VPN_BITS-1:10] <= sel_vpn_hi;
			if (r_en_l2_lk_vpn_lo) l2_lookup_vpn[9:0]           <= sel_vpn_lo_a;
			if (r_en_l2_lk_w0_a) begin
				l2_lookup_set_w0_vpn    <= sel_vpn_lk_w0_a;
				l2_lookup_set_w0_pfn_lo <= sel_vpn_lk_w0_a;
			end
			if (r_en_l2_lk_w0_b) begin
				l2_lookup_set_w0_pfn_hi <= sel_vpn_lk_w0_a;
				l2_lookup_set_w0_flg    <= sel_vpn_lk_w0_b;
			end
			if (r_en_l2_lk_w0_c) l2_lookup_set_w0_sl <= sel_vpn_lk_w0_b;
			if (r_en_l2_lk_w1_a) begin
				l2_lookup_set_w1_vpn    <= sel_vpn_lk_w1_a;
				l2_lookup_set_w1_pfn_lo <= sel_vpn_lk_w1_a;
			end
			if (r_en_l2_lk_w1_b) begin
				l2_lookup_set_w1_pfn_hi <= sel_vpn_lk_w1_a;
				l2_lookup_set_w1_flg    <= sel_vpn_lk_w1_b;
			end
			if (r_en_l2_lk_w1_c) l2_lookup_set_w1_sl <= sel_vpn_lk_w1_b;
			if (r_en_l2_lk_w2_a) begin
				l2_lookup_set_w2_vpn    <= sel_vpn_lk_w2_a;
				l2_lookup_set_w2_pfn_lo <= sel_vpn_lk_w2_a;
			end
			if (r_en_l2_lk_w2_b) begin
				l2_lookup_set_w2_pfn_hi <= sel_vpn_lk_w2_a;
				l2_lookup_set_w2_flg    <= sel_vpn_lk_w2_b;
			end
			if (r_en_l2_lk_w2_c) l2_lookup_set_w2_sl <= sel_vpn_lk_w2_b;
			if (r_en_l2_lk_w3_a) begin
				l2_lookup_set_w3_vpn    <= sel_vpn_lk_w3_a;
				l2_lookup_set_w3_pfn_lo <= sel_vpn_lk_w3_a;
			end
			if (r_en_l2_lk_w3_b) begin
				l2_lookup_set_w3_pfn_hi <= sel_vpn_lk_w3_a;
				l2_lookup_set_w3_flg    <= sel_vpn_lk_w3_b;
			end
			if (r_en_l2_lk_w3_c) l2_lookup_set_w3_sl <= sel_vpn_lk_w3_b;
		end
	end

	/* Unconditional refill payload capture (sliced <= 6-bit select per FF -> <= 12 fanout) */
	localparam integer N_WLK_PFN_SL = (PPN_BITS + 5) / 6;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_WLK_PFN_SL-1:0] r_st_is_walk_pfn_top;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_WLK_PFN_SL-1:0] r_st_is_walk_pfn_l2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_WLK_PFN_SL-1:0] r_st_is_walk_pfn_c [0:NUM_CLIENTS-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_CLIENTS+1:0]  r_st_is_walk_flg;

	wire [PPN_BITS-1:0] next_ref_pfn_top;
	wire [PPN_BITS-1:0] next_ref_pfn_l2;
	wire [5:0]          next_ref_flg_top = r_st_is_walk_flg[0] ? walker_out_flags : l2_hit_flags;
	wire [5:0]          next_ref_flg_l2  = r_st_is_walk_flg[1] ? walker_out_flags : l2_hit_flags;

	genvar gwp, gwc;
	generate
		for (gwp = 0; gwp < N_WLK_PFN_SL; gwp = gwp + 1) begin : g_wlk_pfn_sl
			localparam integer PB = gwp * 6;
			localparam integer PW = (PB + 6 <= PPN_BITS) ? 6 : (PPN_BITS - PB);
			assign next_ref_pfn_top[PB +: PW] = r_st_is_walk_pfn_top[gwp] ? walker_out_pfn[PB +: PW] : l2_hit_pfn[PB +: PW];
			assign next_ref_pfn_l2[PB +: PW]  = r_st_is_walk_pfn_l2[gwp]  ? walker_out_pfn[PB +: PW] : l2_hit_pfn[PB +: PW];
		end
		for (gwc = 0; gwc < NUM_CLIENTS; gwc = gwc + 1) begin : g_wlk_pfn_c
			wire [PPN_BITS-1:0] next_ref_pfn_c;
			for (gwp = 0; gwp < N_WLK_PFN_SL; gwp = gwp + 1) begin : g_sl
				localparam integer PB = gwp * 6;
				localparam integer PW = (PB + 6 <= PPN_BITS) ? 6 : (PPN_BITS - PB);
				assign next_ref_pfn_c[PB +: PW] = r_st_is_walk_pfn_c[gwc][gwp] ? walker_out_pfn[PB +: PW] : l2_hit_pfn[PB +: PW];
			end
			always @(posedge clk_mmu or posedge rst_mmu_int) begin
				if (rst_mmu_int) begin
					r_refill_pfn_c[gwc]   <= {PPN_BITS{1'b0}};
					r_refill_flags_c[gwc] <= 6'd0;
				end else begin
					r_refill_pfn_c[gwc]   <= next_ref_pfn_c;
					r_refill_flags_c[gwc] <= r_st_is_walk_flg[2 + gwc] ? walker_out_flags : l2_hit_flags;
				end
			end
		end
	endgenerate

	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			r_refill_pfn      <= {PPN_BITS{1'b0}};
			r_refill_flags    <= 6'd0;
			r_refill_pfn_l2   <= {PPN_BITS{1'b0}};
			r_refill_flags_l2 <= 6'd0;
		end else begin
			r_refill_pfn      <= next_ref_pfn_top;
			r_refill_flags    <= next_ref_flg_top;
			r_refill_pfn_l2   <= next_ref_pfn_l2;
			r_refill_flags_l2 <= next_ref_flg_l2;
		end
	end

	/* Fault reporting data registers (sliced <= 12-bit enables) */
	localparam integer N_FLT_VA_SL = (VA_BITS + 11) / 12;
	(* keep = "true", equivalent_register_removal = "no" *) reg                   r_st_is_walk_fmeta;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_FLT_VA_SL-1:0] r_st_is_walk_fva;
	wire ce_fault_meta = r_st_is_walk_fmeta & walker_fault;
	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			fault_kind    <= 4'd0;
			fault_session <= 4'd0;
			fault_client  <= {FC_W{1'b0}};
			fault_write   <= 1'b0;
		end else if (ce_fault_meta) begin
			fault_kind    <= walker_fault_kind;
			fault_session <= active_session;
			fault_client  <= active_client_flt;
			fault_write   <= (active_type == 2'd1);
		end
	end

	wire [VA_BITS-1:0] next_fault_addr = {flt_vpn, active_offset};
	genvar gfva;
	generate
		for (gfva = 0; gfva < N_FLT_VA_SL; gfva = gfva + 1) begin : g_flt_addr_sl
			localparam integer FB = gfva * 12;
			localparam integer FW = (FB + 12 <= VA_BITS) ? 12 : (VA_BITS - FB);
			wire ce_fault_va_sl = r_st_is_walk_fva[gfva] & walker_fault;
			always @(posedge clk_mmu or posedge rst_mmu_int) begin
				if (rst_mmu_int)
					fault_addr[FB +: FW] <= {FW{1'b0}};
				else if (ce_fault_va_sl)
					fault_addr[FB +: FW] <= next_fault_addr[FB +: FW];
			end
		end
	endgenerate

	wire next_is_refill = (next_state_out == S_REFILL);
	wire next_is_idle   = (state_ce2 == S_REFILL) || (state_ce2 == S_IDLE && !any_miss_b);
	wire next_is_walk_0 = (next_state_out == S_WALK);
	wire next_is_walk_1 = (next_state_wlk == S_WALK);
	wire next_is_walk_2 = (state_wlk_g == S_L2_CHECK && !l2_hit) || (state_wlk_g == S_WALK && !walker_done && !walker_fault);

	integer swi;
	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			st_is_refill_c       <= {NUM_CLIENTS{1'b0}};
			st_is_idle_c         <= {NUM_CLIENTS{1'b1}};
			r_st_is_walk_pfn_top <= {N_WLK_PFN_SL{1'b0}};
			r_st_is_walk_pfn_l2  <= {N_WLK_PFN_SL{1'b0}};
			for (swi = 0; swi < NUM_CLIENTS; swi = swi + 1)
				r_st_is_walk_pfn_c[swi] <= {N_WLK_PFN_SL{1'b0}};
			r_st_is_walk_flg     <= {(NUM_CLIENTS+2){1'b0}};
			r_st_is_walk_fmeta   <= 1'b0;
			r_st_is_walk_fva     <= {N_FLT_VA_SL{1'b0}};
		end else begin
			st_is_refill_c       <= {NUM_CLIENTS{next_is_refill}};
			st_is_idle_c         <= {NUM_CLIENTS{next_is_idle}};
			r_st_is_walk_pfn_top <= {N_WLK_PFN_SL{next_is_walk_0}};
			r_st_is_walk_pfn_l2  <= {N_WLK_PFN_SL{next_is_walk_0}};
			for (swi = 0; swi < NUM_CLIENTS; swi = swi + 1) begin
				if (swi < 4)
					r_st_is_walk_pfn_c[swi] <= {N_WLK_PFN_SL{next_is_walk_1}};
				else
					r_st_is_walk_pfn_c[swi] <= {N_WLK_PFN_SL{next_is_walk_2}};
			end
			r_st_is_walk_flg     <= {(NUM_CLIENTS+2){next_is_walk_0}};
			r_st_is_walk_fmeta   <= next_is_walk_2;
			r_st_is_walk_fva     <= {N_FLT_VA_SL{next_is_walk_2}};
		end
	end

	/* MMU State Machine Control (split next-state cones for <= 12 gate fanout) */
	reg [2:0] next_state_out, next_state_wlk;
	always @(*) begin
		next_state_out = state_ce;
		case (state_ce)
		S_IDLE:      if (any_miss_d)                 next_state_out = S_L2_LOOKUP;
		S_L2_LOOKUP:                                 next_state_out = S_L2_WAIT;
		S_L2_WAIT:                                   next_state_out = S_L2_WAIT2;
		S_L2_WAIT2:                                  next_state_out = S_L2_CHECK;
		S_L2_CHECK:  if (l2_hit)                     next_state_out = S_REFILL;
		             else                            next_state_out = S_WALK;
		S_WALK:      if (walker_done | walker_fault) next_state_out = S_REFILL;
		S_REFILL:                                    next_state_out = S_IDLE;
		default:                                     next_state_out = S_IDLE;
		endcase
	end

	always @(*) begin
		next_state_wlk = state_ce2;
		case (state_ce2)
		S_IDLE:      if (any_miss_c)                 next_state_wlk = S_L2_LOOKUP;
		S_L2_LOOKUP:                                 next_state_wlk = S_L2_WAIT;
		S_L2_WAIT:                                   next_state_wlk = S_L2_WAIT2;
		S_L2_WAIT2:                                  next_state_wlk = S_L2_CHECK;
		S_L2_CHECK:  if (l2_hit)                     next_state_wlk = S_REFILL;
		             else                            next_state_wlk = S_WALK;
		S_WALK:      if (walker_done | walker_fault) next_state_wlk = S_REFILL;
		S_REFILL:                                    next_state_wlk = S_IDLE;
		default:                                     next_state_wlk = S_IDLE;
		endcase
	end

	integer sti;
	always @(posedge clk_mmu or posedge rst_mmu_int) begin
		if (rst_mmu_int) begin
			walker_start_fsm  <= 1'b0;
			walker_start_meta <= 1'b0;
			l1_refill_we      <= {NUM_CLIENTS{1'b0}};
			l2_refill_we_w0   <= 1'b0;
			l2_refill_we_w1   <= 1'b0;
			l2_refill_we_w2   <= 1'b0;
			l2_refill_we_w3   <= 1'b0;
			l2_refill_we_sl0  <= 1'b0;
			l2_refill_we_sl1  <= 1'b0;
			l2_refill_we_sl2  <= 1'b0;
			l2_refill_we_sl3  <= 1'b0;
			l2_lookup_valid   <= 1'b0;
			fault_valid       <= 1'b0;
			state             <= S_IDLE;
			state_ce          <= S_IDLE;
			state_ce2         <= S_IDLE;
			state_ce3         <= S_IDLE;
			state_ce4         <= S_IDLE;
			for (sti = 0; sti < NG_OUT; sti = sti + 1)
				state_out_g[sti] <= S_IDLE;
			state_wlk_g <= S_IDLE;
			r_refill_fault    <= 1'b0;
		end else begin
			walker_start_fsm  <= 1'b0;
			walker_start_meta <= 1'b0;
			l1_refill_we      <= {NUM_CLIENTS{1'b0}};
			l2_refill_we_w0   <= 1'b0;
			l2_refill_we_w1   <= 1'b0;
			l2_refill_we_w2   <= 1'b0;
			l2_refill_we_w3   <= 1'b0;
			l2_refill_we_sl0  <= 1'b0;
			l2_refill_we_sl1  <= 1'b0;
			l2_refill_we_sl2  <= 1'b0;
			l2_refill_we_sl3  <= 1'b0;
			l2_lookup_valid   <= 1'b0;
			fault_valid       <= 1'b0;

			state     <= next_state_out;
			state_ce  <= next_state_out;
			state_ce2 <= next_state_wlk;
			state_ce3 <= next_state_wlk;
			state_ce4 <= next_state_out;
			for (sti = 0; sti < NG_OUT; sti = sti + 1)
				state_out_g[sti] <= next_state_out;
			state_wlk_g <= next_state_wlk;

			case (state)
			S_L2_LOOKUP: begin
				l2_lookup_valid <= 1'b1;
			end

			S_L2_CHECK: begin
				if (l2_hit) begin
					/* L2 hit: refill L1 */
					l1_refill_we[active_client_l1] <= 1'b1;
					r_refill_fault                 <= 1'b0;
				end else begin
					/* L2 miss: kick Hardware Walker */
					walker_start_fsm  <= 1'b1;
					walker_start_meta <= 1'b1;
				end
			end

			S_WALK: begin
				if (walker_done) begin
					/* Successful walk: refill L2 and L1 */
					l2_refill_we_w0                <= 1'b1;
					l2_refill_we_w1                <= 1'b1;
					l2_refill_we_w2                <= 1'b1;
					l2_refill_we_w3                <= 1'b1;
					l2_refill_we_sl0               <= 1'b1;
					l2_refill_we_sl1               <= 1'b1;
					l2_refill_we_sl2               <= 1'b1;
					l2_refill_we_sl3               <= 1'b1;
					l1_refill_we[active_client_l1] <= 1'b1;
					r_refill_fault                 <= 1'b0;
				end else if (walker_fault) begin
					/* Trap fault internally: prevent bus access */
					r_refill_fault <= 1'b1;
					fault_valid    <= 1'b1;
				end
			end

			default: begin
			end
			endcase
		end
	end

	wire unused_ok = &{1'b0, if_co_unused, walker_busy};
endmodule

`default_nettype wire
