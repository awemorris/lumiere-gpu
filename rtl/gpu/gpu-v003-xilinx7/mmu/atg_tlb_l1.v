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

	output wire                 hit,
	output wire                 miss,
output wire [PPN_BITS-1:0] hit_pfn,
	output wire [6:0]          hit_flags,	/* [0]=V, [1]=R, [2]=W, [3]=X, [4]=C, [5]=WC, [6]=P */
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
	wire clk_l1 = clk;
	wire rst_l1_int = rst_active;

wire [TAG_W-1:0] req_tag = {req_session, req_vpn[VPN_BITS-1:SET_W]};

wire [SET_W-1:0] refill_set = refill_vpn[SET_W-1:0];
wire [TAG_W-1:0] refill_tag = {refill_session, refill_vpn[VPN_BITS-1:SET_W]};
wire [TAG_W-1:0] refill_tag_w0, refill_tag_w1;
	genvar grt;
	generate
		for (grt = 0; grt < TAG_W; grt = grt + 1) begin : g_rt_buf
			assign refill_tag_w0[grt] = refill_tag[grt];
			assign refill_tag_w1[grt] = refill_tag[grt];
		end
	endgenerate

	/* 3:8 Set Active Decoders (split across replicated FFs for <= 10 gate fanout) */
	wire [SETS-1:0] set_active;
wire [SETS-1:0] set_active_v;
assign set_active[0] = (refill_set == 3'd0);
assign set_active[1] = (refill_set == 3'd1);
assign set_active[2] = (refill_set == 3'd2);
assign set_active[3] = (refill_set == 3'd3);
assign set_active[4] = (refill_set == 3'd4);
assign set_active[5] = (refill_set == 3'd5);
assign set_active[6] = (refill_set == 3'd6);
assign set_active[7] = (refill_set == 3'd7);
assign set_active_v  = set_active;

	/* Registered flush signals replicated per 2 sets (<= 10 fanout per FF, 0 port fanout) */
	reg [3:0] r_fl_trig;
	reg [3:0] r_fl_all;
	reg [3:0] r_fl_sess [0:3];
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
	wire cur_set_active   = set_active[gs];
	wire cur_set_active_v = set_active_v[gs];
	wire fl_trig_gs = r_fl_trig[gs >> 1];
	wire fl_all_gs  = r_fl_all[gs >> 1];
	wire [3:0] fl_sess_gs = r_fl_sess[gs >> 1];

		reg w0_valid;
		reg w0_valid_pa;
		reg w0_valid_pb;
		reg w0_valid_pc;
		reg w1_valid;
		reg w1_valid_pa;
		reg w1_valid_pb;
		reg w1_valid_pc;
		reg set_alloc_ptr;

		reg [TAG_W-1:0]     w0_tag;
		reg [TAG_W-1:0]     w1_tag;
		reg [TAG_W-1:0]     w0_tag_n;
		reg [TAG_W-1:0]     w1_tag_n;
		reg [9:0]           w0_pfn_lo;
		reg [PPN_BITS-11:0] w0_pfn_hi;
		reg [9:0]           w1_pfn_lo;
		reg [PPN_BITS-11:0] w1_pfn_hi;
		reg [6:0]           w0_flags;
		reg [6:0]           w1_flags;

		reg [DATA_BITS-1:0] r_w0_data;
		reg [DATA_BITS-1:0] r_w1_data;
	wire [DATA_BITS-1:0] ref_data_vec = {refill_flags, refill_pfn};

		/* Replicated write enables per <=7-bit tag / <=13-bit data slice (<= 14 fanout) */
	wire [N_TAG_SL-1:0]  we0_tag_sl, we1_tag_sl;
	wire [N_DATA_SL-1:0] we0_data_sl, we1_data_sl;
		genvar gts, gds;
		for (gts = 0; gts < N_TAG_SL; gts = gts + 1) begin : g_wt
			wire we0_t = refill_we & cur_set_active & (set_alloc_ptr == 1'b0);
			wire we1_t = refill_we & cur_set_active & (set_alloc_ptr == 1'b1);
		assign we0_tag_sl[gts] = we0_t;
		assign we1_tag_sl[gts] = we1_t;
		end
		for (gds = 0; gds < N_DATA_SL; gds = gds + 1) begin : g_wd
			wire we0_d = refill_we & cur_set_active & (set_alloc_ptr == 1'b0);
			wire we1_d = refill_we & cur_set_active & (set_alloc_ptr == 1'b1);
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
		localparam integer TB = gts * 7;
		localparam integer TW = (TB + 7 <= TAG_W) ? 7 : (TAG_W - TB);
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
		localparam integer DB = gds * 13;
		localparam integer DW = (DB + 13 <= DATA_BITS) ? 13 : (DATA_BITS - DB);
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
			w0_flags  = r_w0_data[PPN_BITS +: 7];
			w1_pfn_lo = r_w1_data[9:0];
			w1_pfn_hi = r_w1_data[PPN_BITS-1:10];
			w1_flags  = r_w1_data[PPN_BITS +: 7];
		end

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
assign sel_pfn_lo_a[0] = req_set_pfn_lo[0];
assign sel_pfn_lo_a[1] = req_set_pfn_lo[1];
assign sel_pfn_lo_a[2] = req_set_pfn_lo[2];
assign sel_pfn_lo_b[0] = req_set_pfn_lo[0];
assign sel_pfn_lo_b[1] = req_set_pfn_lo[1];
assign sel_pfn_lo_b[2] = req_set_pfn_lo[2];

assign sel_pfn_hi_a[0] = req_set_pfn_hi[0];
assign sel_pfn_hi_a[1] = req_set_pfn_hi[1];
assign sel_pfn_hi_a[2] = req_set_pfn_hi[2];
assign sel_pfn_hi_b[0] = req_set_pfn_hi[0];
assign sel_pfn_hi_b[1] = req_set_pfn_hi[1];
assign sel_pfn_hi_b[2] = req_set_pfn_hi[2];
assign sel_flg_a = req_set_flg;
assign sel_flg_b = req_set_flg;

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

assign hit_w1    = set_hit_w1[req_set_hit];
	generate
		if (SETS == 8) begin : g_hit_mux8
		wire hit_lo, hit_hi, miss_lo, miss_hi;
			LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_hit_lo (
				.I0(set_hit[0]), .I1(set_hit[1]), .I2(set_hit[2]), .I3(set_hit[3]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(hit_lo)
			);
			LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_hit_hi (
				.I0(set_hit[4]), .I1(set_hit[5]), .I2(set_hit[6]), .I3(set_hit[7]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(hit_hi)
			);
			 MUXF7 u_hit_f7 (.I0(hit_lo), .I1(hit_hi), .S(req_set_hit[2]), .O(hit));

			LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_miss_lo (
				.I0(set_miss[0]), .I1(set_miss[1]), .I2(set_miss[2]), .I3(set_miss[3]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(miss_lo)
			);
			LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_miss_hi (
				.I0(set_miss[4]), .I1(set_miss[5]), .I2(set_miss[6]), .I3(set_miss[7]),
				.I4(req_set_hit[0]), .I5(req_set_hit[1]), .O(miss_hi)
			);
			 MUXF7 u_miss_f7 (.I0(miss_lo), .I1(miss_hi), .S(req_set_hit[2]), .O(miss));
		end else begin : g_hit_mux_gen
		assign hit  = set_hit[req_set_hit];
		assign miss = set_miss[req_set_hit];
		end
	endgenerate
assign hit_pfn   = hit_w1 ? pfn_w1 : pfn_w0;
assign hit_flags = hit_w1 ? flags_w1 : flags_w0;
endmodule

`default_nettype wire
