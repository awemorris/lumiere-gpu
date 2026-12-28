/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tlb_l1: 16-entry 2-way set-associative L1 TLB per client (8 sets x 2 ways).
 * Hit latency: 1 clock cycle (clean <= 4 LUT levels).
 * Translates virtual page number (VPN) to physical frame number (PFN).
 * See spec/gpu/mmu/atg_mmu.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tlb_l1 #(
	parameter ENTRIES = 16,
	parameter VA_BITS = 32,
	parameter PA_BITS = 32,
	parameter VPN_BITS = VA_BITS - 12,
	parameter PPN_BITS = PA_BITS - 12,
	parameter SET_W = 3,
	parameter SETS = 8,
	parameter REM_VPN = VPN_BITS - SET_W,	/* 20 - 3 = 17 bits */
	parameter TAG_W = 4 + REM_VPN		/* 4 + 17 = 21 bits */
) (
	input wire clk,
	input wire rst_active,

	/* Translation Lookup Request (Combinatorial 1-cycle hit) */
	input  wire                req_valid,
	input  wire [3:0]          req_session,
	input  wire [VPN_BITS-1:0] req_vpn,
	input  wire [SET_W-1:0]    req_set_pfn_lo,
	input  wire [SET_W-1:0]    req_set_pfn_hi,
	input  wire [SET_W-1:0]    req_set_flg,
	input  wire [SET_W-1:0]    req_set_hit,

	(* max_fanout = 16 *) output wire                 hit,
	(* max_fanout = 16 *) output wire                 miss,
	output wire [PPN_BITS-1:0] hit_pfn,
	output wire [PPN_BITS-1:0] hit_pfn_n,
	output wire [6:0]          hit_flags,	/* [0]=V, [1]=R, [2]=W, [3]=X, [4]=C, [5]=WC, [6]=P */
	output wire [6:0]          hit_flags_n,
	output wire                hit_w1,
	output wire [PPN_BITS-1:0] pfn_w0,
	output wire [PPN_BITS-1:0] pfn_w1,
	output wire [6:0]          flags_w0,
	output wire [6:0]          flags_w1,

	/* Refill Interface (from L2 or Walker) */
	input wire                refill_we,
	input wire [3:0]          refill_session,
	input wire [VPN_BITS-1:0] refill_vpn,
	input wire [PPN_BITS-1:0] refill_pfn,
	input wire [6:0]          refill_flags,

	/* Invalidation Interface */
	input wire        flush_trigger,
	input wire        flush_all,
	input wire [3:0]  flush_session
);
	/* Clock and reset net naming to prevent anonymous net violations */
	(* keep = "true" *) wire clk_l1 = clk;
	(* keep = "true" *) wire rst_l1_int = rst_active;

	/* Registered reset tree: rst_l1_int (FO=14) -> per-set / per-group FFs (FO<=16) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [SETS+5:0] r_rst_s0;
	always @(posedge clk_l1 or posedge rst_l1_int) begin
		if (rst_l1_int) r_rst_s0 <= {(SETS+6){1'b1}};
		else            r_rst_s0 <= {(SETS+6){1'b0}};
	end
	wire rst_top_0 = r_rst_s0[SETS+0];
	wire rst_top_1 = r_rst_s0[SETS+1];
	wire rst_top_2 = r_rst_s0[SETS+2];
	wire rst_top_3 = r_rst_s0[SETS+3];
	wire rst_top_4 = r_rst_s0[SETS+4];
	wire rst_top_5 = r_rst_s0[SETS+5];

	wire [TAG_W-1:0] req_tag = {req_session, req_vpn[VPN_BITS-1:SET_W]};

	wire [SET_W-1:0] refill_set = refill_vpn[SET_W-1:0];
	wire [TAG_W-1:0] refill_tag = {refill_session, refill_vpn[VPN_BITS-1:SET_W]};
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0]        r_ref_tag_w0_lo, r_ref_tag_w1_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg [TAG_W-11:0] r_ref_tag_w0_hi, r_ref_tag_w1_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [SET_W-1:0]  r_ref_set_a, r_ref_set_b;
	always @(posedge clk_l1 or posedge rst_top_0) begin
		if (rst_top_0) begin
			r_ref_tag_w0_lo <= 10'd0;
			r_ref_set_a     <= {SET_W{1'b0}};
		end else begin
			r_ref_tag_w0_lo <= refill_tag[9:0];
			r_ref_set_a     <= refill_set;
		end
	end
	always @(posedge clk_l1 or posedge rst_top_1) begin
		if (rst_top_1) begin
			r_ref_tag_w0_hi <= {(TAG_W-10){1'b0}};
			r_ref_set_b     <= {SET_W{1'b0}};
		end else begin
			r_ref_tag_w0_hi <= refill_tag[TAG_W-1:10];
			r_ref_set_b     <= refill_set;
		end
	end
	always @(posedge clk_l1 or posedge rst_top_2) begin
		if (rst_top_2) r_ref_tag_w1_lo <= 10'd0;
		else           r_ref_tag_w1_lo <= refill_tag[9:0];
	end
	always @(posedge clk_l1 or posedge rst_top_3) begin
		if (rst_top_3) r_ref_tag_w1_hi <= {(TAG_W-10){1'b0}};
		else           r_ref_tag_w1_hi <= refill_tag[TAG_W-1:10];
	end
	wire [TAG_W-1:0] refill_tag_w0 = {r_ref_tag_w0_hi, r_ref_tag_w0_lo};
	wire [TAG_W-1:0] refill_tag_w1 = {r_ref_tag_w1_hi, r_ref_tag_w1_lo};

	/* 3:8 Set Active Decoders (split across replicated FFs for <= 10 gate fanout) */
	(* dont_touch = "true" *) wire [SETS-1:0] set_active;
	wire [SETS-1:0] set_active_v;
	assign set_active[0]   = (r_ref_set_a == 3'd0);
	assign set_active[1]   = (r_ref_set_a == 3'd1);
	assign set_active[2]   = (r_ref_set_a == 3'd2);
	assign set_active[3]   = (r_ref_set_a == 3'd3);
	assign set_active[4]   = (r_ref_set_a == 3'd4);
	assign set_active[5]   = (r_ref_set_a == 3'd5);
	assign set_active[6]   = (r_ref_set_a == 3'd6);
	assign set_active[7]   = (r_ref_set_a == 3'd7);
	assign set_active_v[0] = (r_ref_set_b == 3'd0);
	assign set_active_v[1] = (r_ref_set_b == 3'd1);
	assign set_active_v[2] = (r_ref_set_b == 3'd2);
	assign set_active_v[3] = (r_ref_set_b == 3'd3);
	assign set_active_v[4] = (r_ref_set_b == 3'd4);
	assign set_active_v[5] = (r_ref_set_b == 3'd5);
	assign set_active_v[6] = (r_ref_set_b == 3'd6);
	assign set_active_v[7] = (r_ref_set_b == 3'd7);

	/* Registered flush signals replicated per 2 sets (<= 10 fanout per FF, 0 port fanout) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_fl_trig;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_fl_all;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_fl_sess [0:3];
	integer gfi;
	always @(posedge clk_l1 or posedge rst_top_4) begin
		if (rst_top_4) begin
			r_fl_trig <= 4'd0;
			r_fl_all  <= 4'd0;
		end else begin
			r_fl_trig <= {4{flush_trigger}};
			r_fl_all  <= {4{flush_all}};
		end
	end
	always @(posedge clk_l1 or posedge rst_top_5) begin
		if (rst_top_5) begin
			for (gfi = 0; gfi < 4; gfi = gfi + 1)
				r_fl_sess[gfi] <= 4'd0;
		end else begin
			for (gfi = 0; gfi < 4; gfi = gfi + 1)
				r_fl_sess[gfi] <= flush_session;
		end
	end

	/* Per-set match and read signals */
	wire [SETS-1:0]      set_hit;
	wire [SETS-1:0]      set_miss;
	wire [SETS-1:0]      set_hit_w1;
	wire [SETS-1:0]      set_hit_w1_pa;
	wire [SETS-1:0]      set_hit_w1_pb;
	wire [SETS-1:0]      set_hit_w1_pc;
	wire [SETS-1:0]      set_hit_w0_pa;
	wire [SETS-1:0]      set_hit_w0_pb;
	wire [SETS-1:0]      set_hit_w0_pc;
	wire [9:0]           set_w0_pfn_lo [0:SETS-1];
	wire [PPN_BITS-11:0] set_w0_pfn_hi [0:SETS-1];
	wire [6:0]           set_w0_flags  [0:SETS-1];
	wire [9:0]           set_w1_pfn_lo [0:SETS-1];
	wire [PPN_BITS-11:0] set_w1_pfn_hi [0:SETS-1];
	wire [6:0]           set_w1_flags  [0:SETS-1];

	localparam integer N_TAG_SL = (TAG_W + 6) / 7;
	localparam integer DATA_BITS = PPN_BITS + 7;
	localparam integer N_DATA_SL = (DATA_BITS + 12) / 13;

	genvar gs;
	generate
	for (gs = 0; gs < SETS; gs = gs + 1) begin : g_set
		wire rst_set_root = r_rst_s0[gs];
		(* keep = "true", equivalent_register_removal = "no" *) reg r_rst_set_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_TAG_SL-1:0] r_rst_tag_w0, r_rst_tag_w1;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_DATA_SL-1:0] r_rst_data_w0, r_rst_data_w1;
		always @(posedge clk_l1 or posedge rst_set_root) begin
			if (rst_set_root) begin
				r_rst_set_v   <= 1'b1;
				r_rst_tag_w0  <= {N_TAG_SL{1'b1}};
				r_rst_tag_w1  <= {N_TAG_SL{1'b1}};
				r_rst_data_w0 <= {N_DATA_SL{1'b1}};
				r_rst_data_w1 <= {N_DATA_SL{1'b1}};
			end else begin
				r_rst_set_v   <= 1'b0;
				r_rst_tag_w0  <= {N_TAG_SL{1'b0}};
				r_rst_tag_w1  <= {N_TAG_SL{1'b0}};
				r_rst_data_w0 <= {N_DATA_SL{1'b0}};
				r_rst_data_w1 <= {N_DATA_SL{1'b0}};
			end
		end

		wire cur_set_active   = set_active[gs];
		wire cur_set_active_v = set_active_v[gs];
		wire fl_trig_gs = r_fl_trig[gs >> 1];
		wire fl_all_gs  = r_fl_all[gs >> 1];
		wire [3:0] fl_sess_gs = r_fl_sess[gs >> 1];

		(* keep = "true", equivalent_register_removal = "no" *) reg w0_valid;
		(* keep = "true", equivalent_register_removal = "no" *) reg w0_valid_pa;
		(* keep = "true", equivalent_register_removal = "no" *) reg w0_valid_pb;
		(* keep = "true", equivalent_register_removal = "no" *) reg w0_valid_pc;
		(* keep = "true", equivalent_register_removal = "no" *) reg w1_valid;
		(* keep = "true", equivalent_register_removal = "no" *) reg w1_valid_pa;
		(* keep = "true", equivalent_register_removal = "no" *) reg w1_valid_pb;
		(* keep = "true", equivalent_register_removal = "no" *) reg w1_valid_pc;
		(* keep = "true", equivalent_register_removal = "no" *) reg set_alloc_ptr;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_TAG_SL-1:0]  r_alloc_ptr_t;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_DATA_SL-1:0] r_alloc_ptr_d;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_TAG_SL-1:0]  r_set_act_t;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_DATA_SL-1:0] r_set_act_d;

		wire [TAG_W-1:0]     w0_tag;
		wire [TAG_W-1:0]     w1_tag;
		wire [TAG_W-1:0]     w0_tag_n;
		wire [TAG_W-1:0]     w1_tag_n;
		reg  [9:0]           w0_pfn_lo;
		reg  [PPN_BITS-11:0] w0_pfn_hi;
		reg  [9:0]           w1_pfn_lo;
		reg  [PPN_BITS-11:0] w1_pfn_hi;
		reg  [6:0]           w0_flags;
		reg  [6:0]           w1_flags;

		wire [DATA_BITS-1:0] r_w0_data;
		wire [DATA_BITS-1:0] r_w1_data;
		wire [DATA_BITS-1:0] ref_data_vec = {refill_flags, refill_pfn};

		/* Replicated write enables per <=7-bit tag / <=13-bit data slice (<= 14 fanout) */
		wire [N_TAG_SL-1:0]  we0_tag_sl, we1_tag_sl;
		wire [N_DATA_SL-1:0] we0_data_sl, we1_data_sl;
		genvar gts, gds;
		for (gts = 0; gts < N_TAG_SL; gts = gts + 1) begin : g_wt
			wire we0_t = refill_we & r_set_act_t[gts] & ~r_alloc_ptr_t[gts];
			wire we1_t = refill_we & r_set_act_t[gts] &  r_alloc_ptr_t[gts];
			assign we0_tag_sl[gts] = we0_t;
			assign we1_tag_sl[gts] = we1_t;
		end
		for (gds = 0; gds < N_DATA_SL; gds = gds + 1) begin : g_wd
			wire we0_d = refill_we & r_set_act_d[gds] & ~r_alloc_ptr_d[gds];
			wire we1_d = refill_we & r_set_act_d[gds] &  r_alloc_ptr_d[gds];
			assign we0_data_sl[gds] = we0_d;
			assign we1_data_sl[gds] = we1_d;
		end

		always @(posedge clk_l1 or posedge r_rst_set_v) begin
			if (r_rst_set_v) begin
				w0_valid      <= 1'b0;
				w0_valid_pa   <= 1'b0;
				w0_valid_pb   <= 1'b0;
				w0_valid_pc   <= 1'b0;
				w1_valid      <= 1'b0;
				w1_valid_pa   <= 1'b0;
				w1_valid_pb   <= 1'b0;
				w1_valid_pc   <= 1'b0;
				set_alloc_ptr <= 1'b0;
				r_alloc_ptr_t <= {N_TAG_SL{1'b0}};
				r_alloc_ptr_d <= {N_DATA_SL{1'b0}};
				r_set_act_t   <= {N_TAG_SL{1'b0}};
				r_set_act_d   <= {N_DATA_SL{1'b0}};
			end else begin
				r_set_act_t <= {N_TAG_SL{refill_set == gs[SET_W-1:0]}};
				r_set_act_d <= {N_DATA_SL{refill_set == gs[SET_W-1:0]}};
				if (fl_all_gs) begin
					w0_valid    <= 1'b0;
					w0_valid_pa <= 1'b0;
					w0_valid_pb <= 1'b0;
					w0_valid_pc <= 1'b0;
					w1_valid    <= 1'b0;
					w1_valid_pa <= 1'b0;
					w1_valid_pb <= 1'b0;
					w1_valid_pc <= 1'b0;
				end else if (fl_trig_gs) begin
					if (w0_tag[TAG_W-1:TAG_W-4] == fl_sess_gs) begin
						w0_valid    <= 1'b0;
						w0_valid_pa <= 1'b0;
						w0_valid_pb <= 1'b0;
						w0_valid_pc <= 1'b0;
					end
					if (w1_tag[TAG_W-1:TAG_W-4] == fl_sess_gs) begin
						w1_valid    <= 1'b0;
						w1_valid_pa <= 1'b0;
						w1_valid_pb <= 1'b0;
						w1_valid_pc <= 1'b0;
					end
				end

				if (refill_we && cur_set_active_v) begin
					set_alloc_ptr <= ~set_alloc_ptr;
					r_alloc_ptr_t <= ~r_alloc_ptr_t;
					r_alloc_ptr_d <= ~r_alloc_ptr_d;
					if (set_alloc_ptr == 1'b0) begin
						w0_valid    <= 1'b1;
						w0_valid_pa <= 1'b1;
						w0_valid_pb <= 1'b1;
						w0_valid_pc <= 1'b1;
					end else begin
						w1_valid    <= 1'b1;
						w1_valid_pa <= 1'b1;
						w1_valid_pb <= 1'b1;
						w1_valid_pc <= 1'b1;
					end
				end
			end
		end

		for (gts = 0; gts < N_TAG_SL; gts = gts + 1) begin : g_reg_tag
			localparam integer TB = gts * 7;
			localparam integer TW = (TB + 7 <= TAG_W) ? 7 : (TAG_W - TB);
			wire rst_t_w0 = r_rst_tag_w0[gts];
			wire rst_t_w1 = r_rst_tag_w1[gts];
			(* keep = "true", equivalent_register_removal = "no" *) reg [TW-1:0] w0_t_sl, w0_tn_sl, w1_t_sl, w1_tn_sl;
			always @(posedge clk_l1 or posedge rst_t_w0) begin
				if (rst_t_w0) begin
					w0_t_sl  <= {TW{1'b0}};
					w0_tn_sl <= {TW{1'b1}};
				end else if (we0_tag_sl[gts]) begin
					w0_t_sl  <= refill_tag_w0[TB +: TW];
					w0_tn_sl <= ~refill_tag_w0[TB +: TW];
				end
			end
			always @(posedge clk_l1 or posedge rst_t_w1) begin
				if (rst_t_w1) begin
					w1_t_sl  <= {TW{1'b0}};
					w1_tn_sl <= {TW{1'b1}};
				end else if (we1_tag_sl[gts]) begin
					w1_t_sl  <= refill_tag_w1[TB +: TW];
					w1_tn_sl <= ~refill_tag_w1[TB +: TW];
				end
			end
			assign w0_tag[TB +: TW]   = w0_t_sl;
			assign w0_tag_n[TB +: TW] = w0_tn_sl;
			assign w1_tag[TB +: TW]   = w1_t_sl;
			assign w1_tag_n[TB +: TW] = w1_tn_sl;
		end

		for (gds = 0; gds < N_DATA_SL; gds = gds + 1) begin : g_reg_data
			localparam integer DB = gds * 13;
			localparam integer DW = (DB + 13 <= DATA_BITS) ? 13 : (DATA_BITS - DB);
			wire rst_d_w0 = r_rst_data_w0[gds];
			wire rst_d_w1 = r_rst_data_w1[gds];
			(* keep = "true", equivalent_register_removal = "no" *) reg [DW-1:0] w0_d_sl, w1_d_sl;
			always @(posedge clk_l1 or posedge rst_d_w0) begin
				if (rst_d_w0) w0_d_sl <= {DW{1'b0}};
				else if (we0_data_sl[gds]) w0_d_sl <= ref_data_vec[DB +: DW];
			end
			always @(posedge clk_l1 or posedge rst_d_w1) begin
				if (rst_d_w1) w1_d_sl <= {DW{1'b0}};
				else if (we1_data_sl[gds]) w1_d_sl <= ref_data_vec[DB +: DW];
			end
			assign r_w0_data[DB +: DW] = w0_d_sl;
			assign r_w1_data[DB +: DW] = w1_d_sl;
		end

		always @(*) begin
			w0_pfn_lo = r_w0_data[9:0];
			w0_pfn_hi = r_w0_data[PPN_BITS-1:10];
			w0_flags  = r_w0_data[PPN_BITS +: 7];
			w1_pfn_lo = r_w1_data[9:0];
			w1_pfn_hi = r_w1_data[PPN_BITS-1:10];
			w1_flags  = r_w1_data[PPN_BITS +: 7];
		end

		wire set_en_gs = (req_set_hit == gs[SET_W-1:0]) & req_valid;
		/* Pure 2-input NAND2/NOR2 active-HIGH mismatch compare + NOR3/NAND3 reduction -> depth <= 10 cmos3 */
		localparam integer N_CMP_BITS = (TAG_W + 2 <= 24) ? 24 : 32;
		localparam integer N_N1 = N_CMP_BITS / 2;
		localparam integer N_O2 = N_N1 / 2;
		localparam integer N_N3 = N_O2 / 2;
		localparam integer N_O4 = (N_N3 + 1) / 2;
		wire [N_CMP_BITS-1:0] ne0_pad, ne1_pad;
		genvar gtk;
		for (gtk = 0; gtk < N_CMP_BITS; gtk = gtk + 1) begin : g_teq_pad
			if (gtk < TAG_W) begin : g_t
				assign ne0_pad[gtk] = (w0_tag[gtk] & ~req_tag[gtk]) | (w0_tag_n[gtk] & req_tag[gtk]);
				assign ne1_pad[gtk] = (w1_tag[gtk] & ~req_tag[gtk]) | (w1_tag_n[gtk] & req_tag[gtk]);
			end else if (gtk == TAG_W) begin : g_v
				assign ne0_pad[gtk] = ~w0_valid;
				assign ne1_pad[gtk] = ~w1_valid;
			end else if (gtk == TAG_W + 1) begin : g_s
				assign ne0_pad[gtk] = ~set_en_gs;
				assign ne1_pad[gtk] = ~set_en_gs;
			end else begin : g_c
				assign ne0_pad[gtk] = 1'b0;
				assign ne1_pad[gtk] = 1'b0;
			end
		end
		wire [N_N1-1:0] d0_n1, d1_n1;
		wire [N_O2-1:0] d0_o2, d1_o2;
		wire [N_N3-1:0] d0_n3, d1_n3;
		for (gtk = 0; gtk < N_N1; gtk = gtk + 1) begin : g_n1
			assign d0_n1[gtk] = ~(ne0_pad[gtk*2] | ne0_pad[gtk*2+1]);
			assign d1_n1[gtk] = ~(ne1_pad[gtk*2] | ne1_pad[gtk*2+1]);
		end
		for (gtk = 0; gtk < N_O2; gtk = gtk + 1) begin : g_o2
			assign d0_o2[gtk] = ~(d0_n1[gtk*2] & d0_n1[gtk*2+1]);
			assign d1_o2[gtk] = ~(d1_n1[gtk*2] & d1_n1[gtk*2+1]);
		end
		for (gtk = 0; gtk < N_N3; gtk = gtk + 1) begin : g_n3
			assign d0_n3[gtk] = ~(d0_o2[gtk*2] | d0_o2[gtk*2+1]);
			assign d1_n3[gtk] = ~(d1_o2[gtk*2] | d1_o2[gtk*2+1]);
		end
		wire w0_miss_gs, w1_miss_gs;
		wire w0_miss_pa_gs, w0_miss_pb_gs, w0_miss_pc_gs;
		wire w1_miss_pa_gs, w1_miss_pb_gs, w1_miss_pc_gs;
		if (N_N3 == 3) begin : g_h24
			wire d0_o4_0 = ~(d0_n3[0] & d0_n3[1]);
			wire d0_o4_1 = ~d0_n3[2];
			wire d1_o4_0 = ~(d1_n3[0] & d1_n3[1]);
			wire d1_o4_1 = ~d1_n3[2];
			wire w0_hit_gs = ~(d0_o4_0 | d0_o4_1);
			wire w1_hit_gs = ~(d1_o4_0 | d1_o4_1);
			wire d0_n1_v_pa = ~(ne0_pad[TAG_W-1] | (~w0_valid_pa) | (~set_en_gs));
			wire d0_n1_v_pb = ~(ne0_pad[TAG_W-1] | (~w0_valid_pb) | (~set_en_gs));
			wire d0_n1_v_pc = ~(ne0_pad[TAG_W-1] | (~w0_valid_pc) | (~set_en_gs));
			wire d1_n1_v_pa = ~(ne1_pad[TAG_W-1] | (~w1_valid_pa) | (~set_en_gs));
			wire d1_n1_v_pb = ~(ne1_pad[TAG_W-1] | (~w1_valid_pb) | (~set_en_gs));
			wire d1_n1_v_pc = ~(ne1_pad[TAG_W-1] | (~w1_valid_pc) | (~set_en_gs));
			wire d0_o2_5_pa = ~(d0_n1_v_pa & d0_n1[11]);
			wire d0_o2_5_pb = ~(d0_n1_v_pb & d0_n1[11]);
			wire d0_o2_5_pc = ~(d0_n1_v_pc & d0_n1[11]);
			wire d1_o2_5_pa = ~(d1_n1_v_pa & d1_n1[11]);
			wire d1_o2_5_pb = ~(d1_n1_v_pb & d1_n1[11]);
			wire d1_o2_5_pc = ~(d1_n1_v_pc & d1_n1[11]);
			wire d0_n3_2_pa = ~(d0_o2[4] | d0_o2_5_pa);
			wire d0_n3_2_pb = ~(d0_o2[4] | d0_o2_5_pb);
			wire d0_n3_2_pc = ~(d0_o2[4] | d0_o2_5_pc);
			wire d1_n3_2_pa = ~(d1_o2[4] | d1_o2_5_pa);
			wire d1_n3_2_pb = ~(d1_o2[4] | d1_o2_5_pb);
			wire d1_n3_2_pc = ~(d1_o2[4] | d1_o2_5_pc);
			wire d0_o4_1_pa = ~d0_n3_2_pa;
			wire d0_o4_1_pb = ~d0_n3_2_pb;
			wire d0_o4_1_pc = ~d0_n3_2_pc;
			wire d1_o4_1_pa = ~d1_n3_2_pa;
			wire d1_o4_1_pb = ~d1_n3_2_pb;
			wire d1_o4_1_pc = ~d1_n3_2_pc;
			assign w0_miss_gs    = w0_hit_gs;
			assign w1_miss_gs    = w1_hit_gs;
			assign w0_miss_pa_gs = ~(d0_o4_0 | d0_o4_1_pa);
			assign w0_miss_pb_gs = ~(d0_o4_0 | d0_o4_1_pb);
			assign w0_miss_pc_gs = ~(d0_o4_0 | d0_o4_1_pc);
			assign w1_miss_pa_gs = ~(d1_o4_0 | d1_o4_1_pa);
			assign w1_miss_pb_gs = ~(d1_o4_0 | d1_o4_1_pb);
			assign w1_miss_pc_gs = ~(d1_o4_0 | d1_o4_1_pc);
		end else begin : g_h32
			/* Fold w0/w1_valid_p{a,b,c} at the final pair leaf (same depth as w0_valid, no extra post-AND gate) */
			wire [N_O4-1:0] d0_o4, d1_o4;
			assign d0_o4[0] = ~(d0_n3[0] & d0_n3[1]);
			assign d0_o4[1] = ~(d0_n3[2] & d0_n3[3]);
			assign d1_o4[0] = ~(d1_n3[0] & d1_n3[1]);
			assign d1_o4[1] = ~(d1_n3[2] & d1_n3[3]);
			wire d0_n1_va = ~(ne0_pad[28] | (~w0_valid_pa));
			wire d0_n1_vb = ~(ne0_pad[28] | (~w0_valid_pb));
			wire d0_n1_vc = ~(ne0_pad[28] | (~w0_valid_pc));
			wire d1_n1_va = ~(ne1_pad[28] | (~w1_valid_pa));
			wire d1_n1_vb = ~(ne1_pad[28] | (~w1_valid_pb));
			wire d1_n1_vc = ~(ne1_pad[28] | (~w1_valid_pc));
			wire d0_o2_7a = ~(d0_n1_va & d0_n1[15]);
			wire d0_o2_7b = ~(d0_n1_vb & d0_n1[15]);
			wire d0_o2_7c = ~(d0_n1_vc & d0_n1[15]);
			wire d1_o2_7a = ~(d1_n1_va & d1_n1[15]);
			wire d1_o2_7b = ~(d1_n1_vb & d1_n1[15]);
			wire d1_o2_7c = ~(d1_n1_vc & d1_n1[15]);
			wire d0_n3_3a = ~(d0_o2[6] | d0_o2_7a);
			wire d0_n3_3b = ~(d0_o2[6] | d0_o2_7b);
			wire d0_n3_3c = ~(d0_o2[6] | d0_o2_7c);
			wire d1_n3_3a = ~(d1_o2[6] | d1_o2_7a);
			wire d1_n3_3b = ~(d1_o2[6] | d1_o2_7b);
			wire d1_n3_3c = ~(d1_o2[6] | d1_o2_7c);
			wire d0_o4_1a = ~(d0_n3[2] & d0_n3_3a);
			wire d0_o4_1b = ~(d0_n3[2] & d0_n3_3b);
			wire d0_o4_1c = ~(d0_n3[2] & d0_n3_3c);
			wire d1_o4_1a = ~(d1_n3[2] & d1_n3_3a);
			wire d1_o4_1b = ~(d1_n3[2] & d1_n3_3b);
			wire d1_o4_1c = ~(d1_n3[2] & d1_n3_3c);
			assign w0_miss_gs    = ~(d0_o4[0] | d0_o4[1]);
			assign w1_miss_gs    = ~(d1_o4[0] | d1_o4[1]);
			assign w0_miss_pa_gs = ~(d0_o4[0] | d0_o4_1a);
			assign w0_miss_pb_gs = ~(d0_o4[0] | d0_o4_1b);
			assign w0_miss_pc_gs = ~(d0_o4[0] | d0_o4_1c);
			assign w1_miss_pa_gs = ~(d1_o4[0] | d1_o4_1a);
			assign w1_miss_pb_gs = ~(d1_o4[0] | d1_o4_1b);
			assign w1_miss_pc_gs = ~(d1_o4[0] | d1_o4_1c);
		end
		assign set_hit[gs]        = ~(w0_miss_gs | w1_miss_gs);
		assign set_miss[gs]       = w1_miss_gs;
		assign set_hit_w1[gs]     = 1'b0;
		assign set_hit_w0_pa[gs]  = w0_miss_pa_gs;
		assign set_hit_w0_pb[gs]  = w0_miss_pb_gs;
		assign set_hit_w0_pc[gs]  = w0_miss_pc_gs;
		assign set_hit_w1_pa[gs]  = w1_miss_pa_gs;
		assign set_hit_w1_pb[gs]  = w1_miss_pb_gs;
		assign set_hit_w1_pc[gs]  = w1_miss_pc_gs;
		assign set_w0_pfn_lo[gs] = w0_pfn_lo;
		assign set_w0_pfn_hi[gs] = w0_pfn_hi;
		assign set_w0_flags[gs]  = w0_flags;
		assign set_w1_pfn_lo[gs] = w1_pfn_lo;
		assign set_w1_pfn_hi[gs] = w1_pfn_hi;
		assign set_w1_flags[gs]  = w1_flags;
	end
	endgenerate

	/* Decoupled 8:1 Multiplexers (<= 20 fanout per select bit) */
	wire [SET_W-1:0] sel_pfn_lo_a, sel_pfn_lo_b;
	wire [SET_W-1:0] sel_pfn_hi_a, sel_pfn_hi_b;
	wire [SET_W-1:0] sel_flg_a,    sel_flg_b;
	assign sel_pfn_lo_a = req_set_pfn_lo;
	assign sel_pfn_lo_b = req_vpn[SET_W-1:0];
	assign sel_pfn_hi_a = req_set_pfn_hi;
	assign sel_pfn_hi_b = req_set_flg;
	assign sel_flg_a    = req_set_flg;
	assign sel_flg_b    = req_vpn[SET_W-1:0];

	wire [9:0]           w0_pfn_lo_sel = set_w0_pfn_lo[sel_pfn_lo_a];
	wire [PPN_BITS-11:0] w0_pfn_hi_sel = set_w0_pfn_hi[sel_pfn_hi_a];
	wire [9:0]           w1_pfn_lo_sel = set_w1_pfn_lo[sel_pfn_lo_b];
	wire [PPN_BITS-11:0] w1_pfn_hi_sel;
	genvar gwh;
	generate
		for (gwh = 0; gwh < PPN_BITS - 10; gwh = gwh + 1) begin : g_w1_phi_mux
			wire [SET_W-1:0] s_wh = (gwh < 4) ? sel_pfn_lo_a : ((gwh < 8) ? sel_pfn_hi_a : sel_pfn_hi_b);
			assign w1_pfn_hi_sel[gwh] = set_w1_pfn_hi[s_wh][gwh];
		end
	endgenerate
	wire [6:0]           w0_flags_sel  = set_w0_flags[sel_flg_a];
	wire [6:0]           w1_flags_sel;
	assign w1_flags_sel[3:0] = set_w1_flags[sel_flg_a][3:0];
	assign w1_flags_sel[6:4] = set_w1_flags[sel_flg_b][6:4];

	assign pfn_w0   = {w0_pfn_hi_sel, w0_pfn_lo_sel};
	assign pfn_w1   = {w1_pfn_hi_sel, w1_pfn_lo_sel};
	assign flags_w0 = w0_flags_sel;
	assign flags_w1 = w1_flags_sel;

	/* Pure 2-input tree over 8 sets -> depth <= 11 cmos3 */
	wire [3:0] m_n0, m_o1, m_pa_o, m_pb_o, m_pc_o, m0_pa_o, m0_pb_o, m0_pc_o;
	wire [1:0] m_o0, m_n1, m_pa_n, m_pb_n, m_pc_n, m0_pa_n, m0_pb_n, m0_pc_n;
	wire hit_all_c, hit_w1_n_c, hit_pa_n_c, hit_pb_n_c, hit_pc_n_c;
	wire hit_w0_pa_n_c, hit_w0_pb_n_c, hit_w0_pc_n_c;
	generate
		if (SETS == 8) begin : g_match8
			genvar gm;
			for (gm = 0; gm < 4; gm = gm + 1) begin : g_m_o
				/* set_hit is active-LOW (0=hit), set_miss/w0/w1 slices are active-HIGH (1=hit) */
				assign m_n0[gm]    = ~(set_hit[gm*2]       & set_hit[gm*2+1]);
				assign m_o1[gm]    = ~(set_miss[gm*2]      | set_miss[gm*2+1]);
				assign m_pa_o[gm]  = ~(set_hit_w1_pa[gm*2] | set_hit_w1_pa[gm*2+1]);
				assign m_pb_o[gm]  = ~(set_hit_w1_pb[gm*2] | set_hit_w1_pb[gm*2+1]);
				assign m_pc_o[gm]  = ~(set_hit_w1_pc[gm*2] | set_hit_w1_pc[gm*2+1]);
				assign m0_pa_o[gm] = ~(set_hit_w0_pa[gm*2] | set_hit_w0_pa[gm*2+1]);
				assign m0_pb_o[gm] = ~(set_hit_w0_pb[gm*2] | set_hit_w0_pb[gm*2+1]);
				assign m0_pc_o[gm] = ~(set_hit_w0_pc[gm*2] | set_hit_w0_pc[gm*2+1]);
			end
			assign m_o0[0]       = ~(m_n0[0]    | m_n0[1]);
			assign m_o0[1]       = ~(m_n0[2]    | m_n0[3]);
			assign m_n1[0]       = ~(m_o1[0]    & m_o1[1]);
			assign m_n1[1]       = ~(m_o1[2]    & m_o1[3]);
			assign m_pa_n[0]     = ~(m_pa_o[0]  & m_pa_o[1]);
			assign m_pa_n[1]     = ~(m_pa_o[2]  & m_pa_o[3]);
			assign m_pb_n[0]     = ~(m_pb_o[0]  & m_pb_o[1]);
			assign m_pb_n[1]     = ~(m_pb_o[2]  & m_pb_o[3]);
			assign m_pc_n[0]     = ~(m_pc_o[0]  & m_pc_o[1]);
			assign m_pc_n[1]     = ~(m_pc_o[2]  & m_pc_o[3]);
			assign m0_pa_n[0]    = ~(m0_pa_o[0] & m0_pa_o[1]);
			assign m0_pa_n[1]    = ~(m0_pa_o[2] & m0_pa_o[3]);
			assign m0_pb_n[0]    = ~(m0_pb_o[0] & m0_pb_o[1]);
			assign m0_pb_n[1]    = ~(m0_pb_o[2] & m0_pb_o[3]);
			assign m0_pc_n[0]    = ~(m0_pc_o[0] & m0_pc_o[1]);
			assign m0_pc_n[1]    = ~(m0_pc_o[2] & m0_pc_o[3]);
			assign hit_all_c     = ~(m_o0[0]    & m_o0[1]);
			assign hit_w1_n_c    = ~(m_n1[0]    | m_n1[1]);
			assign hit_pa_n_c    = ~(m_pa_n[0]  | m_pa_n[1]);
			assign hit_pb_n_c    = ~(m_pb_n[0]  | m_pb_n[1]);
			assign hit_pc_n_c    = ~(m_pc_n[0]  | m_pc_n[1]);
			assign hit_w0_pa_n_c = ~(m0_pa_n[0] | m0_pa_n[1]);
			assign hit_w0_pb_n_c = ~(m0_pb_n[0] | m0_pb_n[1]);
			assign hit_w0_pc_n_c = ~(m0_pc_n[0] | m0_pc_n[1]);
		end else begin : g_match_gen
			assign m_n0   = 4'd0; assign m_o1   = 4'd0;
			assign m_pa_o = 4'd0; assign m_pb_o = 4'd0; assign m_pc_o = 4'd0;
			assign m0_pa_o = 4'd0; assign m0_pb_o = 4'd0; assign m0_pc_o = 4'd0;
			assign m_o0   = 2'd0; assign m_n1   = 2'd0;
			assign m_pa_n = 2'd0; assign m_pb_n = 2'd0; assign m_pc_n = 2'd0;
			assign m0_pa_n = 2'd0; assign m0_pb_n = 2'd0; assign m0_pc_n = 2'd0;
			assign hit_all_c     = ~(&set_hit);
			assign hit_w1_n_c    = ~(|set_miss);
			assign hit_pa_n_c    = ~(|set_hit_w1_pa);
			assign hit_pb_n_c    = ~(|set_hit_w1_pb);
			assign hit_pc_n_c    = ~(|set_hit_w1_pc);
			assign hit_w0_pa_n_c = ~(|set_hit_w0_pa);
			assign hit_w0_pb_n_c = ~(|set_hit_w0_pb);
			assign hit_w0_pc_n_c = ~(|set_hit_w0_pc);
		end
	endgenerate
	assign hit_w1 = ~hit_w1_n_c;
	assign hit   = hit_all_c;
	assign miss  = ~(hit_all_c | (~req_valid));
	localparam integer PFN_T0 = (PPN_BITS >= 7)  ? 7  : PPN_BITS;
	localparam integer PFN_T1 = (PPN_BITS >= 14) ? 14 : PPN_BITS;
	wire [PFN_T0-1:0] hp_w0_a = ~({PFN_T0{hit_w0_pa_n_c}} | (~pfn_w0[PFN_T0-1:0]));
	wire [PFN_T0-1:0] hp_w1_a = ~({PFN_T0{hit_pa_n_c}}    | (~pfn_w1[PFN_T0-1:0]));
	assign hit_pfn_n[PFN_T0-1:0] = ~(hp_w0_a | hp_w1_a);
	assign hit_pfn[PFN_T0-1:0]   = ~hit_pfn_n[PFN_T0-1:0];
	generate
		if (PPN_BITS > 7) begin : g_hp_b
			localparam integer PBW = PFN_T1 - 7;
			wire [PBW-1:0] hp_w0_b = ~({PBW{hit_w0_pb_n_c}} | (~pfn_w0[PFN_T1-1:7]));
			wire [PBW-1:0] hp_w1_b = ~({PBW{hit_pb_n_c}}    | (~pfn_w1[PFN_T1-1:7]));
			assign hit_pfn_n[PFN_T1-1:7] = ~(hp_w0_b | hp_w1_b);
			assign hit_pfn[PFN_T1-1:7]   = ~hit_pfn_n[PFN_T1-1:7];
		end
		if (PPN_BITS > 14) begin : g_hp_c
			localparam integer PCW = PPN_BITS - 14;
			wire [PCW-1:0] hp_w0_c = ~({PCW{hit_w0_pc_n_c}} | (~pfn_w0[PPN_BITS-1:14]));
			wire [PCW-1:0] hp_w1_c = ~({PCW{hit_pc_n_c}}    | (~pfn_w1[PPN_BITS-1:14]));
			assign hit_pfn_n[PPN_BITS-1:14] = ~(hp_w0_c | hp_w1_c);
			assign hit_pfn[PPN_BITS-1:14]   = ~hit_pfn_n[PPN_BITS-1:14];
		end
	endgenerate
	wire [6:0] hf_w0_c = ~({7{hit_w0_pc_n_c}} | (~flags_w0));
	wire [6:0] hf_w1_c = ~({7{hit_pc_n_c}}    | (~flags_w1));
	assign hit_flags_n = ~(hf_w0_c | hf_w1_c);
	assign hit_flags   = ~hit_flags_n;
	wire unused_sh_w1 = &{1'b0, set_hit_w1};
endmodule

`default_nettype wire
