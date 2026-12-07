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
	output wire [5:0]          hit_flags,	/* [0]=V, [1]=LOCAL, [2]=W, [3]=X, [4]=D, [5]=A */
	output wire                hit_w1,
	output wire [PPN_BITS-1:0] pfn_w0,
	output wire [PPN_BITS-1:0] pfn_w1,
	output wire [5:0]          flags_w0,
	output wire [5:0]          flags_w1,

	/* Refill Interface (from L2 or Walker) */
	input wire                refill_we,
	input wire [3:0]          refill_session,
	input wire [VPN_BITS-1:0] refill_vpn,
	input wire [PPN_BITS-1:0] refill_pfn,
	input wire [5:0]          refill_flags,

	/* Invalidation Interface */
	input wire        flush_trigger,
	input wire        flush_all,
	input wire [3:0]  flush_session
);
	/* Clock and reset net naming to prevent anonymous net violations */
	(* keep = "true" *) wire clk_l1 = clk;
	(* keep = "true" *) wire rst_l1_int = rst_active;

	wire [TAG_W-1:0] req_tag = {req_session, req_vpn[VPN_BITS-1:SET_W]};

	wire [SET_W-1:0] refill_set = refill_vpn[SET_W-1:0];
	wire [TAG_W-1:0] refill_tag = {refill_session, refill_vpn[VPN_BITS-1:SET_W]};
`ifdef SYNTH_KINTEX7
	wire [TAG_W-1:0] refill_tag_w0, refill_tag_w1;
	genvar grt;
	generate
		for (grt = 0; grt < TAG_W; grt = grt + 1) begin : g_rt_buf
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_rtw0 (.I0(refill_tag[grt]), .O(refill_tag_w0[grt]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_rtw1 (.I0(refill_tag[grt]), .O(refill_tag_w1[grt]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [TAG_W-1:0] refill_tag_w0, refill_tag_w1;
	genvar grt;
	generate
		for (grt = 0; grt < TAG_W; grt = grt + 1) begin : g_rt_buf
			assign refill_tag_w0[grt] = refill_tag[grt];
			assign refill_tag_w1[grt] = refill_tag[grt];
		end
	endgenerate
`else
	(* keep = "true", equivalent_register_removal = "no" *) reg [TAG_W-1:0] r_ref_tag_w0, r_ref_tag_w1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [SET_W-1:0] r_ref_set_a, r_ref_set_b;
	always @(posedge clk_l1 or posedge rst_l1_int) begin
		if (rst_l1_int) begin
			r_ref_tag_w0 <= {TAG_W{1'b0}};
			r_ref_tag_w1 <= {TAG_W{1'b0}};
			r_ref_set_a  <= {SET_W{1'b0}};
			r_ref_set_b  <= {SET_W{1'b0}};
		end else begin
			r_ref_tag_w0 <= refill_tag;
			r_ref_tag_w1 <= refill_tag;
			r_ref_set_a  <= refill_set;
			r_ref_set_b  <= refill_set;
		end
	end
	wire [TAG_W-1:0] refill_tag_w0 = r_ref_tag_w0;
	wire [TAG_W-1:0] refill_tag_w1 = r_ref_tag_w1;
`endif

	/* 3:8 Set Active Decoders (split across replicated FFs for <= 10 gate fanout) */
	(* dont_touch = "true" *) wire [SETS-1:0] set_active;
	wire [SETS-1:0] set_active_v;
`ifdef SYNTH_KINTEX7
	assign set_active[0] = (refill_set == 3'd0);
	assign set_active[1] = (refill_set == 3'd1);
	assign set_active[2] = (refill_set == 3'd2);
	assign set_active[3] = (refill_set == 3'd3);
	assign set_active[4] = (refill_set == 3'd4);
	assign set_active[5] = (refill_set == 3'd5);
	assign set_active[6] = (refill_set == 3'd6);
	assign set_active[7] = (refill_set == 3'd7);
	assign set_active_v  = set_active;
`elsif SYNTH_KINTEX_ULTRASCALE
	assign set_active[0] = (refill_set == 3'd0);
	assign set_active[1] = (refill_set == 3'd1);
	assign set_active[2] = (refill_set == 3'd2);
	assign set_active[3] = (refill_set == 3'd3);
	assign set_active[4] = (refill_set == 3'd4);
	assign set_active[5] = (refill_set == 3'd5);
	assign set_active[6] = (refill_set == 3'd6);
	assign set_active[7] = (refill_set == 3'd7);
	assign set_active_v  = set_active;
`else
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
`endif

	/* Registered flush signals replicated per 2 sets (<= 10 fanout per FF, 0 port fanout) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_fl_trig;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_fl_all;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_fl_sess [0:3];
	integer gfi;
	always @(posedge clk_l1 or posedge rst_l1_int) begin
		if (rst_l1_int) begin
			r_fl_trig <= 4'd0;
			r_fl_all  <= 4'd0;
			for (gfi = 0; gfi < 4; gfi = gfi + 1)
				r_fl_sess[gfi] <= 4'd0;
		end else begin
			r_fl_trig <= {4{flush_trigger}};
			r_fl_all  <= {4{flush_all}};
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
	wire [SETS-1:0]      set_hit_w1_flg;
	wire [9:0]           set_w0_pfn_lo [0:SETS-1];
	wire [PPN_BITS-11:0] set_w0_pfn_hi [0:SETS-1];
	wire [5:0]           set_w0_flags  [0:SETS-1];
	wire [9:0]           set_w1_pfn_lo [0:SETS-1];
	wire [PPN_BITS-11:0] set_w1_pfn_hi [0:SETS-1];
	wire [5:0]           set_w1_flags  [0:SETS-1];

	localparam integer N_TAG_SL = (TAG_W + 4) / 5;
	localparam integer DATA_BITS = PPN_BITS + 6;
	localparam integer N_DATA_SL = (DATA_BITS + 9) / 10;

	genvar gs;
	generate
	for (gs = 0; gs < SETS; gs = gs + 1) begin : g_set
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

		(* keep = "true", equivalent_register_removal = "no" *) reg [TAG_W-1:0]     w0_tag;
		(* keep = "true", equivalent_register_removal = "no" *) reg [TAG_W-1:0]     w1_tag;
		(* keep = "true", equivalent_register_removal = "no" *) reg [TAG_W-1:0]     w0_tag_n;
		(* keep = "true", equivalent_register_removal = "no" *) reg [TAG_W-1:0]     w1_tag_n;
		(* keep = "true", equivalent_register_removal = "no" *) reg [9:0]           w0_pfn_lo;
		(* keep = "true", equivalent_register_removal = "no" *) reg [PPN_BITS-11:0] w0_pfn_hi;
		(* keep = "true", equivalent_register_removal = "no" *) reg [9:0]           w1_pfn_lo;
		(* keep = "true", equivalent_register_removal = "no" *) reg [PPN_BITS-11:0] w1_pfn_hi;
		(* keep = "true", equivalent_register_removal = "no" *) reg [5:0]           w0_flags;
		(* keep = "true", equivalent_register_removal = "no" *) reg [5:0]           w1_flags;

		(* keep = "true", equivalent_register_removal = "no" *) reg [DATA_BITS-1:0] r_w0_data;
		(* keep = "true", equivalent_register_removal = "no" *) reg [DATA_BITS-1:0] r_w1_data;
		wire [DATA_BITS-1:0] ref_data_vec = {refill_flags, refill_pfn};

		/* Replicated write enables per <=7-bit tag / <=13-bit data slice (<= 14 fanout) */
		wire [N_TAG_SL-1:0]  we0_tag_sl, we1_tag_sl;
		wire [N_DATA_SL-1:0] we0_data_sl, we1_data_sl;
		genvar gts, gds;
		for (gts = 0; gts < N_TAG_SL; gts = gts + 1) begin : g_wt
			(* keep = "true" *) wire we0_t = refill_we & cur_set_active & (set_alloc_ptr == 1'b0);
			(* keep = "true" *) wire we1_t = refill_we & cur_set_active & (set_alloc_ptr == 1'b1);
			assign we0_tag_sl[gts] = we0_t;
			assign we1_tag_sl[gts] = we1_t;
		end
		for (gds = 0; gds < N_DATA_SL; gds = gds + 1) begin : g_wd
			(* keep = "true" *) wire we0_d = refill_we & cur_set_active & (set_alloc_ptr == 1'b0);
			(* keep = "true" *) wire we1_d = refill_we & cur_set_active & (set_alloc_ptr == 1'b1);
			assign we0_data_sl[gds] = we0_d;
			assign we1_data_sl[gds] = we1_d;
		end

		always @(posedge clk_l1 or posedge rst_l1_int) begin
			if (rst_l1_int) begin
				w0_valid      <= 1'b0;
				w0_valid_pa   <= 1'b0;
				w0_valid_pb   <= 1'b0;
				w0_valid_pc   <= 1'b0;
				w1_valid      <= 1'b0;
				w1_valid_pa   <= 1'b0;
				w1_valid_pb   <= 1'b0;
				w1_valid_pc   <= 1'b0;
				set_alloc_ptr <= 1'b0;
			end else begin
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
			localparam integer TB = gts * 5;
			localparam integer TW = (TB + 5 <= TAG_W) ? 5 : (TAG_W - TB);
			always @(posedge clk_l1 or posedge rst_l1_int) begin
				if (rst_l1_int) begin
					w0_tag[TB +: TW]   <= {TW{1'b0}};
					w0_tag_n[TB +: TW] <= {TW{1'b1}};
					w1_tag[TB +: TW]   <= {TW{1'b0}};
					w1_tag_n[TB +: TW] <= {TW{1'b1}};
				end else begin
					if (we0_tag_sl[gts]) begin
						w0_tag[TB +: TW]   <= refill_tag_w0[TB +: TW];
						w0_tag_n[TB +: TW] <= ~refill_tag_w0[TB +: TW];
					end
					if (we1_tag_sl[gts]) begin
						w1_tag[TB +: TW]   <= refill_tag_w1[TB +: TW];
						w1_tag_n[TB +: TW] <= ~refill_tag_w1[TB +: TW];
					end
				end
			end
		end

		for (gds = 0; gds < N_DATA_SL; gds = gds + 1) begin : g_reg_data
			localparam integer DB = gds * 10;
			localparam integer DW = (DB + 10 <= DATA_BITS) ? 10 : (DATA_BITS - DB);
			always @(posedge clk_l1 or posedge rst_l1_int) begin
				if (rst_l1_int) begin
					r_w0_data[DB +: DW] <= {DW{1'b0}};
					r_w1_data[DB +: DW] <= {DW{1'b0}};
				end else begin
					if (we0_data_sl[gds]) r_w0_data[DB +: DW] <= ref_data_vec[DB +: DW];
					if (we1_data_sl[gds]) r_w1_data[DB +: DW] <= ref_data_vec[DB +: DW];
				end
			end
		end

		always @(*) begin
			w0_pfn_lo = r_w0_data[9:0];
			w0_pfn_hi = r_w0_data[PPN_BITS-1:10];
			w0_flags  = r_w0_data[PPN_BITS +: 6];
			w1_pfn_lo = r_w1_data[9:0];
			w1_pfn_hi = r_w1_data[PPN_BITS-1:10];
			w1_flags  = r_w1_data[PPN_BITS +: 6];
		end

`ifdef SYNTH_KINTEX7
		/* Level 1: ceil(TAG_W/3) groups of <=3-bit equality checks per way (1 LUT each) */
		localparam N_TEQ    = (TAG_W + 2) / 3;
		localparam N_TEQ_LO = (N_TEQ + 1) / 2;
		wire [N_TEQ-1:0] eq0_c, eq1_c;
		genvar gtc;
		for (gtc = 0; gtc < N_TEQ; gtc = gtc + 1) begin : g_teq
			localparam TB = gtc * 3;
			localparam TW = (TB + 3 <= TAG_W) ? 3 : (TAG_W - TB);
			assign eq0_c[gtc] = (w0_tag[TB +: TW] == req_tag[TB +: TW]);
			assign eq1_c[gtc] = (w1_tag[TB +: TW] == req_tag[TB +: TW]);
		end

		/* Level 2: combine into hi/lo intermediate terms */
		wire m0_lo = &eq0_c[N_TEQ_LO-1:0];
		wire m0_hi = (&eq0_c[N_TEQ-1:N_TEQ_LO]) & w0_valid;

		wire m1_lo = &eq1_c[N_TEQ_LO-1:0];
		wire m1_hi = (&eq1_c[N_TEQ-1:N_TEQ_LO]) & w1_valid;

		/* Level 3: per-set hit/miss indicators (<= 5 inputs -> 1 LUT each, folds req_valid) */
		assign set_hit[gs]        = req_valid & ((m0_lo & m0_hi) | (m1_lo & m1_hi));
		assign set_miss[gs]       = req_valid & ~((m0_lo & m0_hi) | (m1_lo & m1_hi));
		assign set_hit_w1[gs]     = (m1_lo & m1_hi);
		assign set_hit_w1_pa[gs]  = (m1_lo & m1_hi);
		assign set_hit_w1_pb[gs]  = (m1_lo & m1_hi);
		assign set_hit_w1_flg[gs] = (m1_lo & m1_hi);
`elsif SYNTH_KINTEX_ULTRASCALE
		/* Level 1: ceil(TAG_W/3) groups of <=3-bit equality checks per way (1 LUT each) */
		localparam N_TEQ    = (TAG_W + 2) / 3;
		localparam N_TEQ_LO = (N_TEQ + 1) / 2;
		wire [N_TEQ-1:0] eq0_c, eq1_c;
		genvar gtc;
		for (gtc = 0; gtc < N_TEQ; gtc = gtc + 1) begin : g_teq
			localparam TB = gtc * 3;
			localparam TW = (TB + 3 <= TAG_W) ? 3 : (TAG_W - TB);
			assign eq0_c[gtc] = (w0_tag[TB +: TW] == req_tag[TB +: TW]);
			assign eq1_c[gtc] = (w1_tag[TB +: TW] == req_tag[TB +: TW]);
		end

		/* Level 2: combine into hi/lo intermediate terms */
		wire m0_lo = &eq0_c[N_TEQ_LO-1:0];
		wire m0_hi = (&eq0_c[N_TEQ-1:N_TEQ_LO]) & w0_valid;

		wire m1_lo = &eq1_c[N_TEQ_LO-1:0];
		wire m1_hi = (&eq1_c[N_TEQ-1:N_TEQ_LO]) & w1_valid;

		/* Level 3: per-set hit/miss indicators (<= 5 inputs -> 1 LUT each, folds req_valid) */
		assign set_hit[gs]        = req_valid & ((m0_lo & m0_hi) | (m1_lo & m1_hi));
		assign set_miss[gs]       = req_valid & ~((m0_lo & m0_hi) | (m1_lo & m1_hi));
		assign set_hit_w1[gs]     = (m1_lo & m1_hi);
		assign set_hit_w1_pa[gs]  = (m1_lo & m1_hi);
		assign set_hit_w1_pb[gs]  = (m1_lo & m1_hi);
		assign set_hit_w1_flg[gs] = (m1_lo & m1_hi);
`else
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
			wire [N_O4-1:0] d0_o4, d1_o4;
			assign d0_o4[0] = ~(d0_n3[0] & d0_n3[1]);
			assign d0_o4[1] = ~(d0_n3[2] & d0_n3[3]);
			assign d1_o4[0] = ~(d1_n3[0] & d1_n3[1]);
			assign d1_o4[1] = ~(d1_n3[2] & d1_n3[3]);
			assign w0_miss_gs    = ~(d0_o4[0] | d0_o4[1]);
			assign w1_miss_gs    = ~(d1_o4[0] | d1_o4[1]);
			assign w0_miss_pa_gs = (~(d0_o4[0] | d0_o4[1])) & w0_valid_pa;
			assign w0_miss_pb_gs = (~(d0_o4[0] | d0_o4[1])) & w0_valid_pb;
			assign w0_miss_pc_gs = (~(d0_o4[0] | d0_o4[1])) & w0_valid_pc;
			assign w1_miss_pa_gs = (~(d1_o4[0] | d1_o4[1])) & w1_valid_pa;
			assign w1_miss_pb_gs = (~(d1_o4[0] | d1_o4[1])) & w1_valid_pb;
			assign w1_miss_pc_gs = (~(d1_o4[0] | d1_o4[1])) & w1_valid_pc;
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
`endif
		assign set_w0_pfn_lo[gs] = w0_pfn_lo;
		assign set_w0_pfn_hi[gs] = w0_pfn_hi;
		assign set_w0_flags[gs]  = w0_flags;
		assign set_w1_pfn_lo[gs] = w1_pfn_lo;
		assign set_w1_pfn_hi[gs] = w1_pfn_hi;
		assign set_w1_flags[gs]  = w1_flags;
	end
	endgenerate

	/* Decoupled 8:1 Multiplexers (<= 20 fanout per select bit) */
	wire [SET_W-1:0] sel_pfn_lo_a, sel_pfn_lo_a2, sel_pfn_lo_a3, sel_pfn_lo_b, sel_pfn_lo_b2;
	wire [SET_W-1:0] sel_pfn_hi_a, sel_pfn_hi_a2, sel_pfn_hi_a3, sel_pfn_hi_b;
	wire [SET_W-1:0] sel_flg_a, sel_flg_a2, sel_flg_b;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_a0  (.I0(req_set_pfn_lo[0]), .O(sel_pfn_lo_a[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_a1  (.I0(req_set_pfn_lo[1]), .O(sel_pfn_lo_a[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_a2  (.I0(req_set_pfn_lo[2]), .O(sel_pfn_lo_a[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_a20 (.I0(req_set_pfn_lo[0]), .O(sel_pfn_lo_a2[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_a21 (.I0(req_set_pfn_lo[1]), .O(sel_pfn_lo_a2[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_a22 (.I0(req_set_pfn_lo[2]), .O(sel_pfn_lo_a2[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_a30 (.I0(req_set_pfn_lo[0]), .O(sel_pfn_lo_a3[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_a31 (.I0(req_set_pfn_lo[1]), .O(sel_pfn_lo_a3[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_a32 (.I0(req_set_pfn_lo[2]), .O(sel_pfn_lo_a3[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_b0  (.I0(req_set_pfn_lo[0]), .O(sel_pfn_lo_b[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_b1  (.I0(req_set_pfn_lo[1]), .O(sel_pfn_lo_b[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_b2  (.I0(req_set_pfn_lo[2]), .O(sel_pfn_lo_b[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_b20 (.I0(req_set_pfn_lo[0]), .O(sel_pfn_lo_b2[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_b21 (.I0(req_set_pfn_lo[1]), .O(sel_pfn_lo_b2[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_plo_b22 (.I0(req_set_pfn_lo[2]), .O(sel_pfn_lo_b2[2]));

	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_a0  (.I0(req_set_pfn_hi[0]), .O(sel_pfn_hi_a[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_a1  (.I0(req_set_pfn_hi[1]), .O(sel_pfn_hi_a[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_a2  (.I0(req_set_pfn_hi[2]), .O(sel_pfn_hi_a[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_a20 (.I0(req_set_pfn_hi[0]), .O(sel_pfn_hi_a2[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_a21 (.I0(req_set_pfn_hi[1]), .O(sel_pfn_hi_a2[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_a22 (.I0(req_set_pfn_hi[2]), .O(sel_pfn_hi_a2[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_a30 (.I0(req_set_pfn_hi[0]), .O(sel_pfn_hi_a3[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_a31 (.I0(req_set_pfn_hi[1]), .O(sel_pfn_hi_a3[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_a32 (.I0(req_set_pfn_hi[2]), .O(sel_pfn_hi_a3[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_b0  (.I0(req_set_pfn_hi[0]), .O(sel_pfn_hi_b[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_b1  (.I0(req_set_pfn_hi[1]), .O(sel_pfn_hi_b[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_phi_b2  (.I0(req_set_pfn_hi[2]), .O(sel_pfn_hi_b[2]));

	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_fla_0   (.I0(req_set_flg[0]), .O(sel_flg_a[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_fla_1   (.I0(req_set_flg[1]), .O(sel_flg_a[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_fla_2   (.I0(req_set_flg[2]), .O(sel_flg_a[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_fla2_0  (.I0(req_set_flg[0]), .O(sel_flg_a2[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_fla2_1  (.I0(req_set_flg[1]), .O(sel_flg_a2[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_fla2_2  (.I0(req_set_flg[2]), .O(sel_flg_a2[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_flb_0   (.I0(req_set_flg[0]), .O(sel_flg_b[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_flb_1   (.I0(req_set_flg[1]), .O(sel_flg_b[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_b_flb_2   (.I0(req_set_flg[2]), .O(sel_flg_b[2]));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign sel_pfn_lo_a[0] = req_set_pfn_lo[0];
	assign sel_pfn_lo_a[1] = req_set_pfn_lo[1];
	assign sel_pfn_lo_a[2] = req_set_pfn_lo[2];
	assign sel_pfn_lo_a2 = sel_pfn_lo_a;
	assign sel_pfn_lo_a3 = sel_pfn_lo_a;
	assign sel_pfn_lo_b[0] = req_set_pfn_lo[0];
	assign sel_pfn_lo_b[1] = req_set_pfn_lo[1];
	assign sel_pfn_lo_b[2] = req_set_pfn_lo[2];
	assign sel_pfn_lo_b2 = sel_pfn_lo_b;

	assign sel_pfn_hi_a[0] = req_set_pfn_hi[0];
	assign sel_pfn_hi_a[1] = req_set_pfn_hi[1];
	assign sel_pfn_hi_a[2] = req_set_pfn_hi[2];
	assign sel_pfn_hi_a2 = sel_pfn_hi_a;
	assign sel_pfn_hi_a3 = sel_pfn_hi_a;
	assign sel_pfn_hi_b[0] = req_set_pfn_hi[0];
	assign sel_pfn_hi_b[1] = req_set_pfn_hi[1];
	assign sel_pfn_hi_b[2] = req_set_pfn_hi[2];
	assign sel_flg_a = req_set_flg;
	assign sel_flg_a2 = req_set_flg;
	assign sel_flg_b = req_set_flg;
`else
	assign sel_pfn_lo_a  = req_set_pfn_lo;
	assign sel_pfn_lo_a2 = req_set_pfn_lo;
	assign sel_pfn_lo_a3 = req_set_pfn_lo;
	assign sel_pfn_lo_b  = req_vpn[SET_W-1:0];
	assign sel_pfn_lo_b2 = req_vpn[SET_W-1:0];
	assign sel_pfn_hi_a  = req_set_pfn_hi;
	assign sel_pfn_hi_a2 = req_set_pfn_hi;
	assign sel_pfn_hi_a3 = req_set_pfn_hi;
	assign sel_pfn_hi_b  = req_set_flg;
	assign sel_flg_a     = req_set_flg;
	assign sel_flg_a2    = req_set_flg;
	assign sel_flg_b     = req_vpn[SET_W-1:0];
`endif

	wire [9:0]           w0_pfn_lo_sel = {set_w0_pfn_lo[sel_pfn_lo_a2][9:5], set_w0_pfn_lo[sel_pfn_lo_a][4:0]};
	wire [PPN_BITS-11:0] w0_pfn_hi_sel = {set_w0_pfn_hi[sel_pfn_hi_a2][PPN_BITS-11:5], set_w0_pfn_hi[sel_pfn_hi_a][4:0]};
	wire [9:0]           w1_pfn_lo_sel = {set_w1_pfn_lo[sel_pfn_lo_b2][9:5], set_w1_pfn_lo[sel_pfn_lo_b][4:0]};
	wire [PPN_BITS-11:0] w1_pfn_hi_sel;
	genvar gwh;
	generate
		for (gwh = 0; gwh < PPN_BITS - 10; gwh = gwh + 1) begin : g_w1_phi_mux
			wire [SET_W-1:0] s_wh = (gwh < 4) ? sel_pfn_lo_a3 : ((gwh < 8) ? sel_pfn_hi_a3 : sel_pfn_hi_b);
			assign w1_pfn_hi_sel[gwh] = set_w1_pfn_hi[s_wh][gwh];
		end
	endgenerate
	wire [5:0]           w0_flags_sel  = set_w0_flags[sel_flg_a];
	wire [5:0]           w1_flags_sel;
	assign w1_flags_sel[3:0] = set_w1_flags[sel_flg_a2][3:0];
	assign w1_flags_sel[5:4] = set_w1_flags[sel_flg_b][5:4];

	assign pfn_w0   = {w0_pfn_hi_sel, w0_pfn_lo_sel};
	assign pfn_w1   = {w1_pfn_hi_sel, w1_pfn_lo_sel};
	assign flags_w0 = w0_flags_sel;
	assign flags_w1 = w1_flags_sel;

`ifdef SYNTH_KINTEX7
	assign hit_w1    = set_hit_w1[req_set_hit];
`elsif SYNTH_KINTEX_ULTRASCALE
	assign hit_w1    = set_hit_w1[req_set_hit];
`else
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
`endif
`ifdef SYNTH_KINTEX7
	generate
		if (SETS == 8) begin : g_hit_mux8
			wire hit_lo, hit_hi, miss_lo, miss_hi;
			(* DONT_TOUCH = "TRUE" *) LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_hit_lo (
				.I0(set_hit[0]), .I1(set_hit[1]), .I2(set_hit[2]), .I3(set_hit[3]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(hit_lo)
			);
			(* DONT_TOUCH = "TRUE" *) LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_hit_hi (
				.I0(set_hit[4]), .I1(set_hit[5]), .I2(set_hit[6]), .I3(set_hit[7]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(hit_hi)
			);
			(* DONT_TOUCH = "TRUE" *) MUXF7 u_hit_f7 (.I0(hit_lo), .I1(hit_hi), .S(req_set_hit[2]), .O(hit));

			(* DONT_TOUCH = "TRUE" *) LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_miss_lo (
				.I0(set_miss[0]), .I1(set_miss[1]), .I2(set_miss[2]), .I3(set_miss[3]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(miss_lo)
			);
			(* DONT_TOUCH = "TRUE" *) LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_miss_hi (
				.I0(set_miss[4]), .I1(set_miss[5]), .I2(set_miss[6]), .I3(set_miss[7]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(miss_hi)
			);
			(* DONT_TOUCH = "TRUE" *) MUXF7 u_miss_f7 (.I0(miss_lo), .I1(miss_hi), .S(req_set_hit[2]), .O(miss));
		end else begin : g_hit_mux_gen
			assign hit  = set_hit[req_set_hit];
			assign miss = set_miss[req_set_hit];
		end
	endgenerate
	assign hit_pfn   = hit_w1 ? pfn_w1 : pfn_w0;
	assign hit_flags = hit_w1 ? flags_w1 : flags_w0;
`elsif SYNTH_KINTEX_ULTRASCALE
	generate
		if (SETS == 8) begin : g_hit_mux8
			wire hit_lo, hit_hi, miss_lo, miss_hi;
			(* DONT_TOUCH = "TRUE" *) LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_hit_lo (
				.I0(set_hit[0]), .I1(set_hit[1]), .I2(set_hit[2]), .I3(set_hit[3]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(hit_lo)
			);
			(* DONT_TOUCH = "TRUE" *) LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_hit_hi (
				.I0(set_hit[4]), .I1(set_hit[5]), .I2(set_hit[6]), .I3(set_hit[7]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(hit_hi)
			);
			(* DONT_TOUCH = "TRUE" *) MUXF7 u_hit_f7 (.I0(hit_lo), .I1(hit_hi), .S(req_set_hit[2]), .O(hit));

			(* DONT_TOUCH = "TRUE" *) LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_miss_lo (
				.I0(set_miss[0]), .I1(set_miss[1]), .I2(set_miss[2]), .I3(set_miss[3]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(miss_lo)
			);
			(* DONT_TOUCH = "TRUE" *) LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_miss_hi (
				.I0(set_miss[4]), .I1(set_miss[5]), .I2(set_miss[6]), .I3(set_miss[7]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(miss_hi)
			);
			(* DONT_TOUCH = "TRUE" *) MUXF7 u_miss_f7 (.I0(miss_lo), .I1(miss_hi), .S(req_set_hit[2]), .O(miss));
		end else begin : g_hit_mux_gen
			assign hit  = set_hit[req_set_hit];
			assign miss = set_miss[req_set_hit];
		end
	endgenerate
	assign hit_pfn   = hit_w1 ? pfn_w1 : pfn_w0;
	assign hit_flags = hit_w1 ? flags_w1 : flags_w0;
`else
	assign hit   = hit_all_c;
	assign miss  = ~(hit_all_c | (~req_valid));
	localparam integer PFN_T0 = (PPN_BITS >= 7)  ? 7  : PPN_BITS;
	localparam integer PFN_T1 = (PPN_BITS >= 14) ? 14 : PPN_BITS;
	wire [PFN_T0-1:0] hp_w0_a = ~({PFN_T0{hit_w0_pa_n_c}} | (~pfn_w0[PFN_T0-1:0]));
	wire [PFN_T0-1:0] hp_w1_a = ~({PFN_T0{hit_pa_n_c}}    | (~pfn_w1[PFN_T0-1:0]));
	assign hit_pfn[PFN_T0-1:0] = hp_w0_a | hp_w1_a;
	generate
		if (PPN_BITS > 7) begin : g_hp_b
			localparam integer PBW = PFN_T1 - 7;
			wire [PBW-1:0] hp_w0_b = ~({PBW{hit_w0_pb_n_c}} | (~pfn_w0[PFN_T1-1:7]));
			wire [PBW-1:0] hp_w1_b = ~({PBW{hit_pb_n_c}}    | (~pfn_w1[PFN_T1-1:7]));
			assign hit_pfn[PFN_T1-1:7] = hp_w0_b | hp_w1_b;
		end
		if (PPN_BITS > 14) begin : g_hp_c
			localparam integer PCW = PPN_BITS - 14;
			wire [PCW-1:0] hp_w0_c = ~({PCW{hit_w0_pc_n_c}} | (~pfn_w0[PPN_BITS-1:14]));
			wire [PCW-1:0] hp_w1_c = ~({PCW{hit_pc_n_c}}    | (~pfn_w1[PPN_BITS-1:14]));
			assign hit_pfn[PPN_BITS-1:14] = hp_w0_c | hp_w1_c;
		end
	endgenerate
	wire [5:0] hf_w0_c = ~({6{hit_w0_pc_n_c}} | (~flags_w0));
	wire [5:0] hf_w1_c = ~({6{hit_pc_n_c}}    | (~flags_w1));
	assign hit_flags = hf_w0_c | hf_w1_c;
	wire unused_sh_w1 = &{1'b0, set_hit_w1, set_hit_w1_flg};
`endif
endmodule

`default_nettype wire
