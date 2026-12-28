/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tlb_l2: 256-entry 4-way set-associative L2 TLB (64 sets x 4 ways).
 * Hit latency: 2 clock cycles.
 * Shared across execution units; handles misses from L1 TLBs.
 * See spec/gpu/mmu/atg_mmu.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_ram64x1d_array #(
	parameter WIDTH = 1
) (
	input wire clk,
	input wire we,
	input wire [5:0] waddr,
	input wire [WIDTH-1:0] din,
	input wire [5:0] raddr,
	output wire [WIDTH-1:0] dout
);

	reg [WIDTH-1:0] mem [0:63];
	always @(posedge clk) begin
		if (we) mem[waddr] <= din;
	end
	assign dout = mem[raddr];

endmodule

module atg_tlb_l2 #(
	parameter SETS = 64,
	parameter VA_BITS = 32,
	parameter PA_BITS = 32,
	parameter VPN_BITS = VA_BITS - 12,
	parameter PPN_BITS = PA_BITS - 12,
	parameter SET_W = 6,
	parameter REM_VPN = VPN_BITS - SET_W,
	parameter TAG_W = 4 + REM_VPN		/* {session_id[3:0], vpn[VPN_BITS-1:6]} = 18 bits */
) (
	input wire clk,
	input wire rst_active,

	/* Lookup Request (from L1 miss) */
	input  wire                lookup_valid,
	input  wire [3:0]          lookup_session,
	input  wire [VPN_BITS-1:0] lookup_vpn,
	input  wire [5:0]          lookup_set_w0_vpn,
	input  wire [5:0]          lookup_set_w0_pfn_lo,
	input  wire [5:0]          lookup_set_w0_pfn_hi,
	input  wire [5:0]          lookup_set_w0_flg,
	input  wire [5:0]          lookup_set_w0_sl,
	input  wire [5:0]          lookup_set_w1_vpn,
	input  wire [5:0]          lookup_set_w1_pfn_lo,
	input  wire [5:0]          lookup_set_w1_pfn_hi,
	input  wire [5:0]          lookup_set_w1_flg,
	input  wire [5:0]          lookup_set_w1_sl,
	input  wire [5:0]          lookup_set_w2_vpn,
	input  wire [5:0]          lookup_set_w2_pfn_lo,
	input  wire [5:0]          lookup_set_w2_pfn_hi,
	input  wire [5:0]          lookup_set_w2_flg,
	input  wire [5:0]          lookup_set_w2_sl,
	input  wire [5:0]          lookup_set_w3_vpn,
	input  wire [5:0]          lookup_set_w3_pfn_lo,
	input  wire [5:0]          lookup_set_w3_pfn_hi,
	input  wire [5:0]          lookup_set_w3_flg,
	input  wire [5:0]          lookup_set_w3_sl,
	output reg                 hit,
	output reg  [PPN_BITS-1:0] hit_pfn,
	output reg  [6:0]          hit_flags,

	/* Refill Interface (from Hardware Page Table Walker) */
	input wire                refill_we_w0,
	input wire                refill_we_w1,
	input wire                refill_we_w2,
	input wire                refill_we_w3,
	input wire                refill_we_sl0,
	input wire                refill_we_sl1,
	input wire                refill_we_sl2,
	input wire                refill_we_sl3,
	input wire [3:0]          refill_session,
	input wire [VPN_BITS-1:0] refill_vpn,

	/* Dedicated write addresses per slice (<= 5 RAM cells per address net) */
	input wire [5:0]          refill_set_w0_vpn_a,
	input wire [5:0]          refill_set_w0_vpn_b,
	input wire [5:0]          refill_set_w0_vpn_c,
	input wire [5:0]          refill_set_w0_pfn_a,
	input wire [5:0]          refill_set_w0_pfn_b,
	input wire [5:0]          refill_set_w0_pfn_c,
	input wire [5:0]          refill_set_w0_pfn_d,
	input wire [5:0]          refill_set_w0_flg_a,
	input wire [5:0]          refill_set_w0_flg_b,

	input wire [5:0]          refill_set_w1_vpn_a,
	input wire [5:0]          refill_set_w1_vpn_b,
	input wire [5:0]          refill_set_w1_vpn_c,
	input wire [5:0]          refill_set_w1_pfn_a,
	input wire [5:0]          refill_set_w1_pfn_b,
	input wire [5:0]          refill_set_w1_pfn_c,
	input wire [5:0]          refill_set_w1_pfn_d,
	input wire [5:0]          refill_set_w1_flg_a,
	input wire [5:0]          refill_set_w1_flg_b,

	input wire [5:0]          refill_set_w2_vpn_a,
	input wire [5:0]          refill_set_w2_vpn_b,
	input wire [5:0]          refill_set_w2_vpn_c,
	input wire [5:0]          refill_set_w2_pfn_a,
	input wire [5:0]          refill_set_w2_pfn_b,
	input wire [5:0]          refill_set_w2_pfn_c,
	input wire [5:0]          refill_set_w2_pfn_d,
	input wire [5:0]          refill_set_w2_flg_a,
	input wire [5:0]          refill_set_w2_flg_b,

	input wire [5:0]          refill_set_w3_vpn_a,
	input wire [5:0]          refill_set_w3_vpn_b,
	input wire [5:0]          refill_set_w3_vpn_c,
	input wire [5:0]          refill_set_w3_pfn_a,
	input wire [5:0]          refill_set_w3_pfn_b,
	input wire [5:0]          refill_set_w3_pfn_c,
	input wire [5:0]          refill_set_w3_pfn_d,
	input wire [5:0]          refill_set_w3_flg_a,
	input wire [5:0]          refill_set_w3_flg_b,

	input wire [PPN_BITS-1:0] refill_pfn,
	input wire [6:0]          refill_flags,

	/* Invalidation Interface */
	input wire        flush_trigger,
	input wire        flush_all,
	input wire [3:0]  flush_session
);
	/* Clock and reset naming to prevent anonymous net violations */
	(* keep = "true" *) wire clk_l2 = clk;
	(* keep = "true" *) wire rst_l2_int = rst_active;

	/* Registered reset tree: rst_l2_int (FO=11 <= 16) -> per-group leaves (FO <= 16) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [10:0] r_rst_s0;
	always @(posedge clk_l2 or posedge rst_l2_int) begin
		if (rst_l2_int) r_rst_s0 <= 11'h7FF;
		else            r_rst_s0 <= 11'h000;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0]  r_rst_top;
	always @(posedge clk_l2 or posedge r_rst_s0[8]) begin
		if (r_rst_s0[8]) r_rst_top <= 10'h3FF;
		else             r_rst_top <= 10'h000;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] r_rst_st1;
	always @(posedge clk_l2 or posedge r_rst_s0[9]) begin
		if (r_rst_s0[9]) r_rst_st1 <= 12'hFFF;
		else             r_rst_st1 <= 12'h000;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  r_rst_fl;
	always @(posedge clk_l2 or posedge r_rst_s0[10]) begin
		if (r_rst_s0[10]) r_rst_fl <= 2'b11;
		else              r_rst_fl <= 2'b00;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_fl_trig_g, r_fl_all_g;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_fl_sess_g [0:3];
	integer gfli;
	always @(posedge clk_l2 or posedge r_rst_fl[0]) begin
		if (r_rst_fl[0]) begin
			r_fl_trig_g <= 4'd0;
			r_fl_all_g  <= 4'd0;
		end else begin
			r_fl_trig_g <= {4{flush_trigger}};
			r_fl_all_g  <= {4{flush_all}};
		end
	end
	always @(posedge clk_l2 or posedge r_rst_fl[1]) begin
		if (r_rst_fl[1]) begin
			for (gfli = 0; gfli < 4; gfli = gfli + 1)
				r_fl_sess_g[gfli] <= 4'd0;
		end else begin
			for (gfli = 0; gfli < 4; gfli = gfli + 1)
				r_fl_sess_g[gfli] <= flush_session;
		end
	end

	wire [TAG_W-1:0] lookup_tag = {lookup_session, lookup_vpn[VPN_BITS-1:6]};
	wire [5:0]       refill_set_in = refill_vpn[5:0];

	/* Replacement pointer per set distributed into 16 slices */
	wire [31:0] sl_cur_ptr_out;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] r_cur_ptr_g0, r_cur_ptr_g1, r_cur_ptr_g2, r_cur_ptr_g3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] r_cur_ptr_w0, r_cur_ptr_w1, r_cur_ptr_w2, r_cur_ptr_w3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] r_cur_ptr_inc [0:7];

	/* Input register stage for refill signals to decouple port fanout */
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]          r_ref_sess_ram, r_ref_sess_ram_b;
	(* max_fanout = 16 *) reg [REM_VPN-1:0]  r_ref_vpn;
	wire [PPN_BITS-1:0] r_ref_pfn;
	(* max_fanout = 16 *) reg [6:0]          r_ref_flags;

	wire [1:0] cur_ptr_w0, cur_ptr_w1, cur_ptr_w2, cur_ptr_w3, cur_ptr_g;

	always @(posedge clk_l2 or posedge r_rst_top[0]) begin
		if (r_rst_top[0]) begin
			r_cur_ptr_g0   <= 2'd0;
			r_cur_ptr_g1   <= 2'd0;
			r_cur_ptr_g2   <= 2'd0;
			r_cur_ptr_g3   <= 2'd0;
			r_cur_ptr_w0   <= 2'd0;
			r_cur_ptr_w1   <= 2'd0;
			r_cur_ptr_w2   <= 2'd0;
			r_cur_ptr_w3   <= 2'd0;
		end else begin
			r_cur_ptr_g0   <= cur_ptr_g;
			r_cur_ptr_g1   <= cur_ptr_g;
			r_cur_ptr_g2   <= cur_ptr_g;
			r_cur_ptr_g3   <= cur_ptr_g;
			r_cur_ptr_w0   <= cur_ptr_w0;
			r_cur_ptr_w1   <= cur_ptr_w1;
			r_cur_ptr_w2   <= cur_ptr_w2;
			r_cur_ptr_w3   <= cur_ptr_w3;
		end
	end
	integer gpi;
	always @(posedge clk_l2 or posedge r_rst_top[1]) begin
		if (r_rst_top[1]) begin
			for (gpi = 0; gpi < 8; gpi = gpi + 1)
				r_cur_ptr_inc[gpi] <= 2'd0;
		end else begin
			for (gpi = 0; gpi < 8; gpi = gpi + 1)
				r_cur_ptr_inc[gpi] <= cur_ptr_g;
		end
	end
	always @(posedge clk_l2 or posedge r_rst_top[2]) begin
		if (r_rst_top[2]) begin
			r_ref_sess_ram   <= 4'd0;
			r_ref_sess_ram_b <= 4'd0;
			r_ref_flags      <= 7'd0;
		end else begin
			r_ref_sess_ram   <= refill_session;
			r_ref_sess_ram_b <= refill_session;
			r_ref_flags      <= refill_flags;
		end
	end
	always @(posedge clk_l2 or posedge r_rst_top[3]) begin
		if (r_rst_top[3]) r_ref_vpn <= {REM_VPN{1'b0}};
		else              r_ref_vpn <= refill_vpn[VPN_BITS-1:6];
	end
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0]           r_ref_pfn_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg [PPN_BITS-11:0] r_ref_pfn_hi;
	always @(posedge clk_l2 or posedge r_rst_top[4]) begin
		if (r_rst_top[4]) r_ref_pfn_lo <= 10'd0;
		else              r_ref_pfn_lo <= refill_pfn[9:0];
	end
	always @(posedge clk_l2 or posedge r_rst_top[4]) begin
		if (r_rst_top[4]) r_ref_pfn_hi <= {(PPN_BITS-10){1'b0}};
		else              r_ref_pfn_hi <= refill_pfn[PPN_BITS-1:10];
	end
	assign r_ref_pfn = {r_ref_pfn_hi, r_ref_pfn_lo};

	wire [1:0] next_ptr_g [0:7];
	wire [7:0] ptr_co_unused;
	genvar gadd;
	generate
		for (gadd = 0; gadd < 8; gadd = gadd + 1) begin : g_ptr_inc
			am_add #(.W(2)) u_ptr_inc (
				.a(r_cur_ptr_inc[gadd]),
				.b(2'd1),
				.ci(1'b0),
				.s(next_ptr_g[gadd]),
				.co(ptr_co_unused[gadd])
			);
		end
	endgenerate

	/* Sliced Write Enables per way and field (2-level 4:1 LUT6 tree: 4 LUTs max) */
	assign cur_ptr_w0[0] = sl_cur_ptr_out[{refill_set_w0_flg_a[5:2], 1'b0}];
	assign cur_ptr_w0[1] = sl_cur_ptr_out[{refill_set_w0_flg_b[5:2], 1'b1}];
	assign cur_ptr_w1[0] = sl_cur_ptr_out[{refill_set_w1_flg_a[5:2], 1'b0}];
	assign cur_ptr_w1[1] = sl_cur_ptr_out[{refill_set_w1_flg_b[5:2], 1'b1}];
	assign cur_ptr_w2[0] = sl_cur_ptr_out[{refill_set_w2_flg_a[5:2], 1'b0}];
	assign cur_ptr_w2[1] = sl_cur_ptr_out[{refill_set_w2_flg_b[5:2], 1'b1}];
	assign cur_ptr_w3[0] = sl_cur_ptr_out[{refill_set_w3_flg_a[5:2], 1'b0}];
	assign cur_ptr_w3[1] = sl_cur_ptr_out[{refill_set_w3_flg_b[5:2], 1'b1}];
	assign cur_ptr_g[0]  = sl_cur_ptr_out[{refill_set_w0_vpn_c[5:2], 1'b0}];
	assign cur_ptr_g[1]  = sl_cur_ptr_out[{refill_set_w1_vpn_c[5:2], 1'b1}];
	(* keep = "true", equivalent_register_removal = "no" *) reg we0_vpn_a, we0_vpn_b, we0_vpn_c, we0_sess;
	(* keep = "true", equivalent_register_removal = "no" *) reg we0_pfn_a, we0_pfn_b, we0_pfn_c, we0_pfn_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg we0_flg_a, we0_flg_b;

	(* keep = "true", equivalent_register_removal = "no" *) reg we1_vpn_a, we1_vpn_b, we1_vpn_c, we1_sess;
	(* keep = "true", equivalent_register_removal = "no" *) reg we1_pfn_a, we1_pfn_b, we1_pfn_c, we1_pfn_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg we1_flg_a, we1_flg_b;

	(* keep = "true", equivalent_register_removal = "no" *) reg we2_vpn_a, we2_vpn_b, we2_vpn_c, we2_sess;
	(* keep = "true", equivalent_register_removal = "no" *) reg we2_pfn_a, we2_pfn_b, we2_pfn_c, we2_pfn_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg we2_flg_a, we2_flg_b;

	(* keep = "true", equivalent_register_removal = "no" *) reg we3_vpn_a, we3_vpn_b, we3_vpn_c, we3_sess;
	(* keep = "true", equivalent_register_removal = "no" *) reg we3_pfn_a, we3_pfn_b, we3_pfn_c, we3_pfn_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg we3_flg_a, we3_flg_b;

	always @(posedge clk_l2 or posedge r_rst_top[5]) begin
		if (r_rst_top[5]) begin
			we0_vpn_a <= 1'b0; we0_vpn_b <= 1'b0; we0_vpn_c <= 1'b0; we0_sess <= 1'b0;
			we0_pfn_a <= 1'b0; we0_pfn_b <= 1'b0; we0_pfn_c <= 1'b0; we0_pfn_d <= 1'b0;
			we0_flg_a <= 1'b0; we0_flg_b <= 1'b0;
		end else begin
			we0_vpn_a <= refill_we_w0 & (r_cur_ptr_w0 == 2'd0);
			we0_vpn_b <= refill_we_w0 & (r_cur_ptr_w0 == 2'd0);
			we0_vpn_c <= refill_we_w0 & (r_cur_ptr_w0 == 2'd0);
			we0_sess  <= refill_we_w0 & (r_cur_ptr_w0 == 2'd0);
			we0_pfn_a <= refill_we_w0 & (r_cur_ptr_w0 == 2'd0);
			we0_pfn_b <= refill_we_w0 & (r_cur_ptr_w0 == 2'd0);
			we0_pfn_c <= refill_we_w0 & (r_cur_ptr_w0 == 2'd0);
			we0_pfn_d <= refill_we_w0 & (r_cur_ptr_w0 == 2'd0);
			we0_flg_a <= refill_we_w0 & (r_cur_ptr_w0 == 2'd0);
			we0_flg_b <= refill_we_w0 & (r_cur_ptr_w0 == 2'd0);
		end
	end
	always @(posedge clk_l2 or posedge r_rst_top[6]) begin
		if (r_rst_top[6]) begin
			we1_vpn_a <= 1'b0; we1_vpn_b <= 1'b0; we1_vpn_c <= 1'b0; we1_sess <= 1'b0;
			we1_pfn_a <= 1'b0; we1_pfn_b <= 1'b0; we1_pfn_c <= 1'b0; we1_pfn_d <= 1'b0;
			we1_flg_a <= 1'b0; we1_flg_b <= 1'b0;
		end else begin
			we1_vpn_a <= refill_we_w1 & (r_cur_ptr_w1 == 2'd1);
			we1_vpn_b <= refill_we_w1 & (r_cur_ptr_w1 == 2'd1);
			we1_vpn_c <= refill_we_w1 & (r_cur_ptr_w1 == 2'd1);
			we1_sess  <= refill_we_w1 & (r_cur_ptr_w1 == 2'd1);
			we1_pfn_a <= refill_we_w1 & (r_cur_ptr_w1 == 2'd1);
			we1_pfn_b <= refill_we_w1 & (r_cur_ptr_w1 == 2'd1);
			we1_pfn_c <= refill_we_w1 & (r_cur_ptr_w1 == 2'd1);
			we1_pfn_d <= refill_we_w1 & (r_cur_ptr_w1 == 2'd1);
			we1_flg_a <= refill_we_w1 & (r_cur_ptr_w1 == 2'd1);
			we1_flg_b <= refill_we_w1 & (r_cur_ptr_w1 == 2'd1);
		end
	end
	always @(posedge clk_l2 or posedge r_rst_top[7]) begin
		if (r_rst_top[7]) begin
			we2_vpn_a <= 1'b0; we2_vpn_b <= 1'b0; we2_vpn_c <= 1'b0; we2_sess <= 1'b0;
			we2_pfn_a <= 1'b0; we2_pfn_b <= 1'b0; we2_pfn_c <= 1'b0; we2_pfn_d <= 1'b0;
			we2_flg_a <= 1'b0; we2_flg_b <= 1'b0;
		end else begin
			we2_vpn_a <= refill_we_w2 & (r_cur_ptr_w2 == 2'd2);
			we2_vpn_b <= refill_we_w2 & (r_cur_ptr_w2 == 2'd2);
			we2_vpn_c <= refill_we_w2 & (r_cur_ptr_w2 == 2'd2);
			we2_sess  <= refill_we_w2 & (r_cur_ptr_w2 == 2'd2);
			we2_pfn_a <= refill_we_w2 & (r_cur_ptr_w2 == 2'd2);
			we2_pfn_b <= refill_we_w2 & (r_cur_ptr_w2 == 2'd2);
			we2_pfn_c <= refill_we_w2 & (r_cur_ptr_w2 == 2'd2);
			we2_pfn_d <= refill_we_w2 & (r_cur_ptr_w2 == 2'd2);
			we2_flg_a <= refill_we_w2 & (r_cur_ptr_w2 == 2'd2);
			we2_flg_b <= refill_we_w2 & (r_cur_ptr_w2 == 2'd2);
		end
	end
	always @(posedge clk_l2 or posedge r_rst_top[8]) begin
		if (r_rst_top[8]) begin
			we3_vpn_a <= 1'b0; we3_vpn_b <= 1'b0; we3_vpn_c <= 1'b0; we3_sess <= 1'b0;
			we3_pfn_a <= 1'b0; we3_pfn_b <= 1'b0; we3_pfn_c <= 1'b0; we3_pfn_d <= 1'b0;
			we3_flg_a <= 1'b0; we3_flg_b <= 1'b0;
		end else begin
			we3_vpn_a <= refill_we_w3 & (r_cur_ptr_w3 == 2'd3);
			we3_vpn_b <= refill_we_w3 & (r_cur_ptr_w3 == 2'd3);
			we3_vpn_c <= refill_we_w3 & (r_cur_ptr_w3 == 2'd3);
			we3_sess  <= refill_we_w3 & (r_cur_ptr_w3 == 2'd3);
			we3_pfn_a <= refill_we_w3 & (r_cur_ptr_w3 == 2'd3);
			we3_pfn_b <= refill_we_w3 & (r_cur_ptr_w3 == 2'd3);
			we3_pfn_c <= refill_we_w3 & (r_cur_ptr_w3 == 2'd3);
			we3_pfn_d <= refill_we_w3 & (r_cur_ptr_w3 == 2'd3);
			we3_flg_a <= refill_we_w3 & (r_cur_ptr_w3 == 2'd3);
			we3_flg_b <= refill_we_w3 & (r_cur_ptr_w3 == 2'd3);
		end
	end

	/* Sliced Way Distributed Dual-Port RAM Arrays using RAM64X1D primitives (WIDTH <= 5) */
	localparam N_VPN_SL = (REM_VPN + 4) / 5;
	localparam N_PFN_SL = (PPN_BITS + 4) / 5;

	wire [REM_VPN-1:0]  dout0_vpn, dout1_vpn, dout2_vpn, dout3_vpn;
	wire [PPN_BITS-1:0] dout0_pfn, dout1_pfn, dout2_pfn, dout3_pfn;

	wire [2:0] dout0_flg_a;
	wire [3:0] dout0_flg_b;
	wire [2:0] dout1_flg_a;
	wire [3:0] dout1_flg_b;
	wire [2:0] dout2_flg_a;
	wire [3:0] dout2_flg_b;
	wire [2:0] dout3_flg_a;
	wire [3:0] dout3_flg_b;

	genvar gvsl, gpsl;
	generate
		for (gvsl = 0; gvsl < N_VPN_SL; gvsl = gvsl + 1) begin : g_vpn_sl
			localparam VB = gvsl * 5;
			localparam VW = (VB + 5 <= REM_VPN) ? 5 : (REM_VPN - VB);
			wire we0_v = (gvsl == 0) ? we0_vpn_a : ((gvsl == 1) ? we0_vpn_b : we0_vpn_c);
			wire we1_v = (gvsl == 0) ? we1_vpn_a : ((gvsl == 1) ? we1_vpn_b : we1_vpn_c);
			wire we2_v = (gvsl == 0) ? we2_vpn_a : ((gvsl == 1) ? we2_vpn_b : we2_vpn_c);
			wire we3_v = (gvsl == 0) ? we3_vpn_a : ((gvsl == 1) ? we3_vpn_b : we3_vpn_c);
			wire [5:0] wa0_v = (gvsl == 0) ? refill_set_w0_vpn_a : ((gvsl == 1) ? refill_set_w0_vpn_b : refill_set_w0_vpn_c);
			wire [5:0] wa1_v = (gvsl == 0) ? refill_set_w1_vpn_a : ((gvsl == 1) ? refill_set_w1_vpn_b : refill_set_w1_vpn_c);
			wire [5:0] wa2_v = (gvsl == 0) ? refill_set_w2_vpn_a : ((gvsl == 1) ? refill_set_w2_vpn_b : refill_set_w2_vpn_c);
			wire [5:0] wa3_v = (gvsl == 0) ? refill_set_w3_vpn_a : ((gvsl == 1) ? refill_set_w3_vpn_b : refill_set_w3_vpn_c);
			atg_ram64x1d_array #(.WIDTH(VW)) u_ram_w0_vpn (.clk(clk_l2), .we(we0_v), .waddr(wa0_v), .din(r_ref_vpn[VB +: VW]), .raddr(lookup_set_w0_vpn), .dout(dout0_vpn[VB +: VW]));
			atg_ram64x1d_array #(.WIDTH(VW)) u_ram_w1_vpn (.clk(clk_l2), .we(we1_v), .waddr(wa1_v), .din(r_ref_vpn[VB +: VW]), .raddr(lookup_set_w1_vpn), .dout(dout1_vpn[VB +: VW]));
			atg_ram64x1d_array #(.WIDTH(VW)) u_ram_w2_vpn (.clk(clk_l2), .we(we2_v), .waddr(wa2_v), .din(r_ref_vpn[VB +: VW]), .raddr(lookup_set_w2_vpn), .dout(dout2_vpn[VB +: VW]));
			atg_ram64x1d_array #(.WIDTH(VW)) u_ram_w3_vpn (.clk(clk_l2), .we(we3_v), .waddr(wa3_v), .din(r_ref_vpn[VB +: VW]), .raddr(lookup_set_w3_vpn), .dout(dout3_vpn[VB +: VW]));
		end

		for (gpsl = 0; gpsl < N_PFN_SL; gpsl = gpsl + 1) begin : g_pfn_sl
			localparam PB = gpsl * 5;
			localparam PW = (PB + 5 <= PPN_BITS) ? 5 : (PPN_BITS - PB);
			localparam IS_HI = (gpsl >= (N_PFN_SL / 2)) ? 1 : 0;
			wire we0_p = (gpsl == 0) ? we0_pfn_a : ((gpsl == 1) ? we0_pfn_b : ((gpsl == 2) ? we0_pfn_c : we0_pfn_d));
			wire we1_p = (gpsl == 0) ? we1_pfn_a : ((gpsl == 1) ? we1_pfn_b : ((gpsl == 2) ? we1_pfn_c : we1_pfn_d));
			wire we2_p = (gpsl == 0) ? we2_pfn_a : ((gpsl == 1) ? we2_pfn_b : ((gpsl == 2) ? we2_pfn_c : we2_pfn_d));
			wire we3_p = (gpsl == 0) ? we3_pfn_a : ((gpsl == 1) ? we3_pfn_b : ((gpsl == 2) ? we3_pfn_c : we3_pfn_d));
			wire [5:0] wa0_p = (gpsl == 0) ? refill_set_w0_pfn_a : ((gpsl == 1) ? refill_set_w0_pfn_b : ((gpsl == 2) ? refill_set_w0_pfn_c : refill_set_w0_pfn_d));
			wire [5:0] wa1_p = (gpsl == 0) ? refill_set_w1_pfn_a : ((gpsl == 1) ? refill_set_w1_pfn_b : ((gpsl == 2) ? refill_set_w1_pfn_c : refill_set_w1_pfn_d));
			wire [5:0] wa2_p = (gpsl == 0) ? refill_set_w2_pfn_a : ((gpsl == 1) ? refill_set_w2_pfn_b : ((gpsl == 2) ? refill_set_w2_pfn_c : refill_set_w2_pfn_d));
			wire [5:0] wa3_p = (gpsl == 0) ? refill_set_w3_pfn_a : ((gpsl == 1) ? refill_set_w3_pfn_b : ((gpsl == 2) ? refill_set_w3_pfn_c : refill_set_w3_pfn_d));
			wire [5:0] ra0_p = IS_HI ? lookup_set_w0_pfn_hi : lookup_set_w0_pfn_lo;
			wire [5:0] ra1_p = IS_HI ? lookup_set_w1_pfn_hi : lookup_set_w1_pfn_lo;
			wire [5:0] ra2_p = IS_HI ? lookup_set_w2_pfn_hi : lookup_set_w2_pfn_lo;
			wire [5:0] ra3_p = IS_HI ? lookup_set_w3_pfn_hi : lookup_set_w3_pfn_lo;
			atg_ram64x1d_array #(.WIDTH(PW)) u_ram_w0_pfn (.clk(clk_l2), .we(we0_p), .waddr(wa0_p), .din(r_ref_pfn[PB +: PW]), .raddr(ra0_p), .dout(dout0_pfn[PB +: PW]));
			atg_ram64x1d_array #(.WIDTH(PW)) u_ram_w1_pfn (.clk(clk_l2), .we(we1_p), .waddr(wa1_p), .din(r_ref_pfn[PB +: PW]), .raddr(ra1_p), .dout(dout1_pfn[PB +: PW]));
			atg_ram64x1d_array #(.WIDTH(PW)) u_ram_w2_pfn (.clk(clk_l2), .we(we2_p), .waddr(wa2_p), .din(r_ref_pfn[PB +: PW]), .raddr(ra2_p), .dout(dout2_pfn[PB +: PW]));
			atg_ram64x1d_array #(.WIDTH(PW)) u_ram_w3_pfn (.clk(clk_l2), .we(we3_p), .waddr(wa3_p), .din(r_ref_pfn[PB +: PW]), .raddr(ra3_p), .dout(dout3_pfn[PB +: PW]));
		end
	endgenerate

	atg_ram64x1d_array #(.WIDTH(3)) u_ram_w0_flg_a (.clk(clk_l2), .we(we0_flg_a), .waddr(refill_set_w0_flg_a), .din(r_ref_flags[2:0]), .raddr(lookup_set_w0_flg),    .dout(dout0_flg_a));
	atg_ram64x1d_array #(.WIDTH(4)) u_ram_w0_flg_b (.clk(clk_l2), .we(we0_flg_b), .waddr(refill_set_w0_flg_b), .din(r_ref_flags[6:3]), .raddr(lookup_set_w0_flg),    .dout(dout0_flg_b));

	atg_ram64x1d_array #(.WIDTH(3)) u_ram_w1_flg_a (.clk(clk_l2), .we(we1_flg_a), .waddr(refill_set_w1_flg_a), .din(r_ref_flags[2:0]), .raddr(lookup_set_w1_flg),    .dout(dout1_flg_a));
	atg_ram64x1d_array #(.WIDTH(4)) u_ram_w1_flg_b (.clk(clk_l2), .we(we1_flg_b), .waddr(refill_set_w1_flg_b), .din(r_ref_flags[6:3]), .raddr(lookup_set_w1_flg),    .dout(dout1_flg_b));

	atg_ram64x1d_array #(.WIDTH(3)) u_ram_w2_flg_a (.clk(clk_l2), .we(we2_flg_a), .waddr(refill_set_w2_flg_a), .din(r_ref_flags[2:0]), .raddr(lookup_set_w2_flg),    .dout(dout2_flg_a));
	atg_ram64x1d_array #(.WIDTH(4)) u_ram_w2_flg_b (.clk(clk_l2), .we(we2_flg_b), .waddr(refill_set_w2_flg_b), .din(r_ref_flags[6:3]), .raddr(lookup_set_w2_flg),    .dout(dout2_flg_b));

	atg_ram64x1d_array #(.WIDTH(3)) u_ram_w3_flg_a (.clk(clk_l2), .we(we3_flg_a), .waddr(refill_set_w3_flg_a), .din(r_ref_flags[2:0]), .raddr(lookup_set_w3_flg),    .dout(dout3_flg_a));
	atg_ram64x1d_array #(.WIDTH(4)) u_ram_w3_flg_b (.clk(clk_l2), .we(we3_flg_b), .waddr(refill_set_w3_flg_b), .din(r_ref_flags[6:3]), .raddr(lookup_set_w3_flg),    .dout(dout3_flg_b));

	/* Distributed session RAMs (read path for Stage 1 tag compare, eliminates 256-bit muxes) */
	wire [3:0] dout0_sess, dout1_sess, dout2_sess, dout3_sess;
	atg_ram64x1d_array #(.WIDTH(4)) u_ram_w0_sess (.clk(clk_l2), .we(we0_sess), .waddr(refill_set_w0_vpn_a), .din(r_ref_sess_ram), .raddr(lookup_set_w0_sl), .dout(dout0_sess));
	atg_ram64x1d_array #(.WIDTH(4)) u_ram_w1_sess (.clk(clk_l2), .we(we1_sess), .waddr(refill_set_w1_vpn_a), .din(r_ref_sess_ram), .raddr(lookup_set_w1_sl), .dout(dout1_sess));
	atg_ram64x1d_array #(.WIDTH(4)) u_ram_w2_sess (.clk(clk_l2), .we(we2_sess), .waddr(refill_set_w2_vpn_a), .din(r_ref_sess_ram), .raddr(lookup_set_w2_sl), .dout(dout2_sess));
	atg_ram64x1d_array #(.WIDTH(4)) u_ram_w3_sess (.clk(clk_l2), .we(we3_sess), .waddr(refill_set_w3_vpn_a), .din(r_ref_sess_ram), .raddr(lookup_set_w3_sl), .dout(dout3_sess));

	/* Replicated buffer trees for slice read selects (<= 10 fanout per buffer) */
	wire [1:0] l2_set_w0_sl_g [0:7];
	wire [1:0] l2_set_w1_sl_g [0:7];
	wire [1:0] l2_set_w2_sl_g [0:7];
	wire [1:0] l2_set_w3_sl_g [0:7];

	/* Buffered upper set bits for 16:1 muxes (<= 12 fanout per buffer) */
	wire [3:0] l2_set_w0_sl_hi_a, l2_set_w0_sl_hi_b;
	wire [3:0] l2_set_w1_sl_hi_a, l2_set_w1_sl_hi_b;
	wire [3:0] l2_set_w2_sl_hi_a, l2_set_w2_sl_hi_b;
	wire [3:0] l2_set_w3_sl_hi_a, l2_set_w3_sl_hi_b;

	/* Buffered refill set bits for 16 slices (<= 16 fanout per buffer) */
	wire [1:0] ref_set_in_g [0:7];
	wire [3:0] ref_set_hi_g [0:7];

	genvar gsb, gsb_i;
	generate
		for (gsb = 0; gsb < 8; gsb = gsb + 1) begin : g_sl_buf8
			assign l2_set_w0_sl_g[gsb] = lookup_set_w0_sl[1:0];
			assign l2_set_w1_sl_g[gsb] = lookup_set_w1_sl[1:0];
			assign l2_set_w2_sl_g[gsb] = lookup_set_w2_sl[1:0];
			assign l2_set_w3_sl_g[gsb] = lookup_set_w3_sl[1:0];
			assign ref_set_in_g[gsb]   = refill_set_in[1:0];
			assign ref_set_hi_g[gsb]   = refill_set_in[5:2];
		end
		assign l2_set_w0_sl_hi_a = lookup_set_w0_sl[5:2];
		assign l2_set_w0_sl_hi_b = lookup_set_w0_sl[5:2];
		assign l2_set_w1_sl_hi_a = lookup_set_w1_sl[5:2];
		assign l2_set_w1_sl_hi_b = lookup_set_w1_sl[5:2];
		assign l2_set_w2_sl_hi_a = lookup_set_w2_sl[5:2];
		assign l2_set_w2_sl_hi_b = lookup_set_w2_sl[5:2];
		assign l2_set_w3_sl_hi_a = lookup_set_w3_sl[5:2];
		assign l2_set_w3_sl_hi_b = lookup_set_w3_sl[5:2];
	endgenerate


	/* 16 Slices: Distributed Flush registers, Replacement pointers, and Valid/Session storage */
	wire [15:0] sl_v0_out, sl_v1_out, sl_v2_out, sl_v3_out;

	/* Replacement pointer & refill session registers per slice (<= 16 loads per FF) */
	genvar gsl;
	generate
	for (gsl = 0; gsl < 16; gsl = gsl + 1) begin : g_slice
		wire [3:0] sl_id = gsl[3:0];

		wire rst_gsl_root = r_rst_s0[gsl >> 1];
		(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] r_rst_gsl;
		always @(posedge clk_l2 or posedge rst_gsl_root) begin
			if (rst_gsl_root) r_rst_gsl <= 8'hFF;
			else              r_rst_gsl <= 8'h00;
		end

		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_sl_sess_0, r_sl_sess_1, r_sl_sess_2, r_sl_sess_3;
		(* keep = "true", equivalent_register_removal = "no" *) reg       r_sl_trig_0, r_sl_trig_1, r_sl_trig_2, r_sl_trig_3;
		(* keep = "true", equivalent_register_removal = "no" *) reg       r_sl_all_0,  r_sl_all_1,  r_sl_all_2,  r_sl_all_3;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] sl_ref_sess_local;

		wire [3:0] fl_sess_g = r_fl_sess_g[gsl >> 2];
		wire       fl_trig_g = r_fl_trig_g[gsl >> 2];
		wire       fl_all_g  = r_fl_all_g[gsl >> 2];

		always @(posedge clk_l2 or posedge r_rst_gsl[0]) begin
			if (r_rst_gsl[0]) begin
				r_sl_sess_0 <= 4'd0; r_sl_sess_1 <= 4'd0;
				r_sl_trig_0 <= 1'b0; r_sl_trig_1 <= 1'b0;
				r_sl_all_0  <= 1'b0; r_sl_all_1  <= 1'b0;
			end else begin
				r_sl_sess_0 <= fl_sess_g; r_sl_sess_1 <= fl_sess_g;
				r_sl_trig_0 <= fl_trig_g; r_sl_trig_1 <= fl_trig_g;
				r_sl_all_0  <= fl_all_g;  r_sl_all_1  <= fl_all_g;
			end
		end
		always @(posedge clk_l2 or posedge r_rst_gsl[1]) begin
			if (r_rst_gsl[1]) begin
				r_sl_sess_2 <= 4'd0; r_sl_sess_3 <= 4'd0;
				r_sl_trig_2 <= 1'b0; r_sl_trig_3 <= 1'b0;
				r_sl_all_2  <= 1'b0; r_sl_all_3  <= 1'b0;
				sl_ref_sess_local <= 4'd0;
			end else begin
				r_sl_sess_2 <= fl_sess_g; r_sl_sess_3 <= fl_sess_g;
				r_sl_trig_2 <= fl_trig_g; r_sl_trig_3 <= fl_trig_g;
				r_sl_all_2  <= fl_all_g;  r_sl_all_3  <= fl_all_g;
				sl_ref_sess_local <= (gsl < 8) ? r_ref_sess_ram : r_ref_sess_ram_b;
			end
		end

		/* 4 sets of replacement pointers per slice */
		reg [1:0] sl_alloc_ptr [0:3];

		/* 4 sets of valid bits and session IDs */
		reg [3:0] v0, v1, v2, v3;
		reg [3:0] sess0 [0:3];
		reg [3:0] sess1 [0:3];
		reg [3:0] sess2 [0:3];
		reg [3:0] sess3 [0:3];

		wire [1:0] sl_next_ptr = next_ptr_g[gsl >> 1];

		wire [1:0] sl_cur_ref_lo = ref_set_in_g[gsl >> 1];
		wire [3:0] sl_cur_ref_hi = ref_set_hi_g[gsl >> 1];

		wire [1:0] sl_cur_ptr_local =
			(gsl < 4)  ? r_cur_ptr_g0 :
			(gsl < 8)  ? r_cur_ptr_g1 :
			(gsl < 12) ? r_cur_ptr_g2 : r_cur_ptr_g3;

		wire sl_ref_we_in = (gsl < 4)  ? refill_we_sl0 :
		                    (gsl < 8)  ? refill_we_sl1 :
		                    (gsl < 12) ? refill_we_sl2 : refill_we_sl3;

		/* Local registered match and lower set address to isolate fanout */
		(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] sl_cur_set_lo;
		(* keep = "true", equivalent_register_removal = "no" *) reg       sl_match_w01;
		(* keep = "true", equivalent_register_removal = "no" *) reg       sl_match_w23;
		(* keep = "true", equivalent_register_removal = "no" *) reg       sl_match_ptr;

		always @(posedge clk_l2 or posedge r_rst_gsl[2]) begin
			if (r_rst_gsl[2]) begin
				sl_match_w01  <= 1'b0;
				sl_match_w23  <= 1'b0;
				sl_match_ptr  <= 1'b0;
			end else begin
				sl_cur_set_lo <= sl_cur_ref_lo;
				sl_match_w01  <= (sl_cur_ref_hi == sl_id) & sl_ref_we_in;
				sl_match_w23  <= (sl_cur_ref_hi == sl_id) & sl_ref_we_in;
				sl_match_ptr  <= (sl_cur_ref_hi == sl_id) & sl_ref_we_in;
			end
		end

		wire we_sl0 = sl_match_w01 & (sl_cur_ptr_local == 2'd0);
		wire we_sl1 = sl_match_w01 & (sl_cur_ptr_local == 2'd1);
		wire we_sl2 = sl_match_w23 & (sl_cur_ptr_local == 2'd2);
		wire we_sl3 = sl_match_w23 & (sl_cur_ptr_local == 2'd3);

		integer si;
		always @(posedge clk_l2 or posedge r_rst_gsl[3]) begin
			if (r_rst_gsl[3]) begin
				sl_alloc_ptr[0] <= 2'd0;
				sl_alloc_ptr[1] <= 2'd0;
				sl_alloc_ptr[2] <= 2'd0;
				sl_alloc_ptr[3] <= 2'd0;
				v0 <= 4'd0;
				v1 <= 4'd0;
			end else begin
				if (sl_match_ptr)
					sl_alloc_ptr[sl_cur_set_lo] <= sl_next_ptr;
				if (r_sl_all_0)
					v0 <= 4'd0;
				else if (r_sl_trig_0) begin
					for (si = 0; si < 4; si = si + 1)
						if (sess0[si] == r_sl_sess_0) v0[si] <= 1'b0;
				end
				if (r_sl_all_1)
					v1 <= 4'd0;
				else if (r_sl_trig_1) begin
					for (si = 0; si < 4; si = si + 1)
						if (sess1[si] == r_sl_sess_1) v1[si] <= 1'b0;
				end
				if (we_sl0) v0[sl_cur_set_lo] <= 1'b1;
				if (we_sl1) v1[sl_cur_set_lo] <= 1'b1;
			end
		end
		always @(posedge clk_l2 or posedge r_rst_gsl[4]) begin
			if (r_rst_gsl[4]) begin
				v2 <= 4'd0;
				v3 <= 4'd0;
			end else begin
				if (r_sl_all_2)
					v2 <= 4'd0;
				else if (r_sl_trig_2) begin
					for (si = 0; si < 4; si = si + 1)
						if (sess2[si] == r_sl_sess_2) v2[si] <= 1'b0;
				end
				if (r_sl_all_3)
					v3 <= 4'd0;
				else if (r_sl_trig_3) begin
					for (si = 0; si < 4; si = si + 1)
						if (sess3[si] == r_sl_sess_3) v3[si] <= 1'b0;
				end
				if (we_sl2) v2[sl_cur_set_lo] <= 1'b1;
				if (we_sl3) v3[sl_cur_set_lo] <= 1'b1;
			end
		end
		always @(posedge clk_l2 or posedge r_rst_gsl[5]) begin
			if (r_rst_gsl[5]) begin
				for (si = 0; si < 4; si = si + 1) sess0[si] <= 4'd0;
			end else if (we_sl0) begin
				sess0[sl_cur_set_lo] <= sl_ref_sess_local;
			end
		end
		always @(posedge clk_l2 or posedge r_rst_gsl[6]) begin
			if (r_rst_gsl[6]) begin
				for (si = 0; si < 4; si = si + 1) sess1[si] <= 4'd0;
			end else if (we_sl1) begin
				sess1[sl_cur_set_lo] <= sl_ref_sess_local;
			end
		end
		always @(posedge clk_l2 or posedge r_rst_gsl[7]) begin
			if (r_rst_gsl[7]) begin
				for (si = 0; si < 4; si = si + 1) begin
					sess2[si] <= 4'd0;
					sess3[si] <= 4'd0;
				end
			end else begin
				if (we_sl2) sess2[sl_cur_set_lo] <= sl_ref_sess_local;
				if (we_sl3) sess3[sl_cur_set_lo] <= sl_ref_sess_local;
			end
		end

		/* Distribute 4:1 valid read across distinct lookup_set ports & lookup_vpn[1:0] (<= 15 loads per bit) */
		wire [1:0] sl_r_set0 = (gsl < 3)  ? lookup_set_w0_sl[1:0] :
		                       (gsl < 6)  ? lookup_set_w0_flg[1:0] :
		                       (gsl < 9)  ? lookup_set_w0_pfn_lo[1:0] :
		                       (gsl < 12) ? lookup_set_w0_pfn_hi[1:0] :
		                       (gsl < 15) ? lookup_set_w0_vpn[1:0] : lookup_vpn[1:0];
		wire [1:0] sl_r_set1 = (gsl < 3)  ? lookup_set_w1_sl[1:0] :
		                       (gsl < 6)  ? lookup_set_w1_flg[1:0] :
		                       (gsl < 9)  ? lookup_set_w1_pfn_lo[1:0] :
		                       (gsl < 12) ? lookup_set_w1_pfn_hi[1:0] :
		                       (gsl < 15) ? lookup_set_w1_vpn[1:0] : lookup_vpn[1:0];
		wire [1:0] sl_r_set2 = (gsl < 3)  ? lookup_set_w2_sl[1:0] :
		                       (gsl < 6)  ? lookup_set_w2_flg[1:0] :
		                       (gsl < 9)  ? lookup_set_w2_pfn_lo[1:0] :
		                       (gsl < 12) ? lookup_set_w2_pfn_hi[1:0] :
		                       (gsl < 15) ? lookup_set_w2_vpn[1:0] : lookup_vpn[1:0];
		wire [1:0] sl_r_set3 = (gsl < 3)  ? lookup_set_w3_sl[1:0] :
		                       (gsl < 6)  ? lookup_set_w3_flg[1:0] :
		                       (gsl < 9)  ? lookup_set_w3_pfn_lo[1:0] :
		                       (gsl < 12) ? lookup_set_w3_pfn_hi[1:0] :
		                       (gsl < 15) ? lookup_set_w3_vpn[1:0] : lookup_vpn[1:0];

		wire [1:0] sl_ptr_rset = (gsl < 2)  ? refill_set_w0_vpn_b[1:0] :
		                         (gsl < 4)  ? refill_set_w0_pfn_b[1:0] :
		                         (gsl < 6)  ? refill_set_w1_vpn_b[1:0] :
		                         (gsl < 8)  ? refill_set_w1_pfn_b[1:0] :
		                         (gsl < 10) ? refill_set_w2_vpn_b[1:0] :
		                         (gsl < 12) ? refill_set_w2_pfn_b[1:0] :
		                         (gsl < 14) ? refill_set_w3_vpn_b[1:0] : refill_set_w3_pfn_b[1:0];

		/* Read 4:1 multiplexer within slice */
		assign sl_cur_ptr_out[gsl*2 +: 2] = sl_alloc_ptr[sl_ptr_rset];
		assign sl_v0_out[gsl]             = v0[sl_r_set0];
		assign sl_v1_out[gsl]             = v1[sl_r_set1];
		assign sl_v2_out[gsl]             = v2[sl_r_set2];
		assign sl_v3_out[gsl]             = v3[sl_r_set3];
	end
	endgenerate

	/* 16:1 multiplexer across slices for valid bits only (<= 8 fanout) */
	wire read_v0 = sl_v0_out[l2_set_w0_sl_hi_a];
	wire read_v1 = sl_v1_out[l2_set_w1_sl_hi_a];
	wire read_v2 = sl_v2_out[l2_set_w2_sl_hi_a];
	wire read_v3 = sl_v3_out[l2_set_w3_sl_hi_a];

	wire [3:0] read_sess0 = dout0_sess;
	wire [3:0] read_sess1 = dout1_sess;
	wire [3:0] read_sess2 = dout2_sess;
	wire [3:0] read_sess3 = dout3_sess;

	/* Combined flag outputs from RAM slices */
	wire [6:0] dout0_flags = {dout0_flg_b, dout0_flg_a};
	wire [6:0] dout1_flags = {dout1_flg_b, dout1_flg_a};
	wire [6:0] dout2_flags = {dout2_flg_b, dout2_flg_a};
	wire [6:0] dout3_flags = {dout3_flg_b, dout3_flg_a};

	/* Stage 1: Pipeline registers for Set Read (Clean 1-cycle boundary) */
	localparam integer N_L2_OUT_SL = (PPN_BITS + 5) / 6;
	(* keep = "true", equivalent_register_removal = "no" *) reg                r1_valid;
	wire [TAG_W-1:0] r1_lookup_tag_w0, r1_lookup_tag_w1, r1_lookup_tag_w2, r1_lookup_tag_w3;
	wire [TAG_W-1:0] r1_lookup_tag_n0, r1_lookup_tag_n1, r1_lookup_tag_n2, r1_lookup_tag_n3;
	wire [TAG_W-1:0] r1_lookup_tag = r1_lookup_tag_w0;
	(* keep = "true", equivalent_register_removal = "no" *) reg [8:0]        r1_lt_w0_lo, r1_lt_w1_lo, r1_lt_w2_lo, r1_lt_w3_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg [TAG_W-10:0] r1_lt_w0_hi, r1_lt_w1_hi, r1_lt_w2_hi, r1_lt_w3_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [8:0]        r1_lt_n0_lo, r1_lt_n1_lo, r1_lt_n2_lo, r1_lt_n3_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg [TAG_W-10:0] r1_lt_n0_hi, r1_lt_n1_hi, r1_lt_n2_hi, r1_lt_n3_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg                r1_v0, r1_v1, r1_v2, r1_v3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_L2_OUT_SL:0] r1_v0_sl, r1_v1_sl, r1_v2_sl, r1_v3_sl;
	(* max_fanout = 16 *) reg [TAG_W-1:0]    r1_tag0, r1_tag1, r1_tag2, r1_tag3;
	(* max_fanout = 16 *) reg [PPN_BITS-1:0] r1_pfn0, r1_pfn1, r1_pfn2, r1_pfn3;
	(* max_fanout = 16 *) reg [6:0]          r1_flags0, r1_flags1, r1_flags2, r1_flags3;

	assign r1_lookup_tag_w0 = {r1_lt_w0_hi, r1_lt_w0_lo};
	assign r1_lookup_tag_w1 = {r1_lt_w1_hi, r1_lt_w1_lo};
	assign r1_lookup_tag_w2 = {r1_lt_w2_hi, r1_lt_w2_lo};
	assign r1_lookup_tag_w3 = {r1_lt_w3_hi, r1_lt_w3_lo};
	assign r1_lookup_tag_n0 = {r1_lt_n0_hi, r1_lt_n0_lo};
	assign r1_lookup_tag_n1 = {r1_lt_n1_hi, r1_lt_n1_lo};
	assign r1_lookup_tag_n2 = {r1_lt_n2_hi, r1_lt_n2_lo};
	assign r1_lookup_tag_n3 = {r1_lt_n3_hi, r1_lt_n3_lo};

	always @(posedge clk_l2 or posedge r_rst_st1[0]) begin
		if (r_rst_st1[0]) begin
			r1_valid <= 1'b0; r1_v0 <= 1'b0; r1_v1 <= 1'b0; r1_v2 <= 1'b0; r1_v3 <= 1'b0;
		end else begin
			r1_valid <= lookup_valid; r1_v0 <= read_v0; r1_v1 <= read_v1; r1_v2 <= read_v2; r1_v3 <= read_v3;
		end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[1]) begin
		if (r_rst_st1[1]) begin
			r1_v0_sl <= {(N_L2_OUT_SL+1){1'b0}}; r1_v1_sl <= {(N_L2_OUT_SL+1){1'b0}};
		end else begin
			r1_v0_sl <= {(N_L2_OUT_SL+1){read_v0}}; r1_v1_sl <= {(N_L2_OUT_SL+1){read_v1}};
		end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[2]) begin
		if (r_rst_st1[2]) begin
			r1_v2_sl <= {(N_L2_OUT_SL+1){1'b0}}; r1_v3_sl <= {(N_L2_OUT_SL+1){1'b0}};
		end else begin
			r1_v2_sl <= {(N_L2_OUT_SL+1){read_v2}}; r1_v3_sl <= {(N_L2_OUT_SL+1){read_v3}};
		end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[3]) begin
		if (r_rst_st1[3]) begin r1_lt_w0_lo <= 9'd0; end else begin r1_lt_w0_lo <= lookup_tag[8:0]; end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[4]) begin
		if (r_rst_st1[4]) begin r1_lt_w0_hi <= {(TAG_W-9){1'b0}}; end else begin r1_lt_w0_hi <= lookup_tag[TAG_W-1:9]; end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[5]) begin
		if (r_rst_st1[5]) begin r1_lt_w1_lo <= 9'd0; end else begin r1_lt_w1_lo <= lookup_tag[8:0]; end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[6]) begin
		if (r_rst_st1[6]) begin r1_lt_w1_hi <= {(TAG_W-9){1'b0}}; end else begin r1_lt_w1_hi <= lookup_tag[TAG_W-1:9]; end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[7]) begin
		if (r_rst_st1[7]) begin r1_lt_w2_lo <= 9'd0; end else begin r1_lt_w2_lo <= lookup_tag[8:0]; end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[8]) begin
		if (r_rst_st1[8]) begin r1_lt_w2_hi <= {(TAG_W-9){1'b0}}; end else begin r1_lt_w2_hi <= lookup_tag[TAG_W-1:9]; end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[9]) begin
		if (r_rst_st1[9]) begin r1_lt_w3_lo <= 9'd0; end else begin r1_lt_w3_lo <= lookup_tag[8:0]; end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[10]) begin
		if (r_rst_st1[10]) begin r1_lt_w3_hi <= {(TAG_W-9){1'b0}}; end else begin r1_lt_w3_hi <= lookup_tag[TAG_W-1:9]; end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[11]) begin
		if (r_rst_st1[11]) begin
			r1_lt_n0_lo <= 9'h1FF; r1_lt_n1_lo <= 9'h1FF;
		end else begin
			r1_lt_n0_lo <= ~lookup_tag[8:0]; r1_lt_n1_lo <= ~lookup_tag[8:0];
		end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[11]) begin
		if (r_rst_st1[11]) begin
			r1_lt_n2_lo <= 9'h1FF; r1_lt_n3_lo <= 9'h1FF;
		end else begin
			r1_lt_n2_lo <= ~lookup_tag[8:0]; r1_lt_n3_lo <= ~lookup_tag[8:0];
		end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[3]) begin
		if (r_rst_st1[3]) begin
			r1_lt_n0_hi <= {(TAG_W-9){1'b1}}; r1_lt_n1_hi <= {(TAG_W-9){1'b1}};
		end else begin
			r1_lt_n0_hi <= ~lookup_tag[TAG_W-1:9]; r1_lt_n1_hi <= ~lookup_tag[TAG_W-1:9];
		end
	end
	always @(posedge clk_l2 or posedge r_rst_st1[4]) begin
		if (r_rst_st1[4]) begin
			r1_lt_n2_hi <= {(TAG_W-9){1'b1}}; r1_lt_n3_hi <= {(TAG_W-9){1'b1}};
		end else begin
			r1_lt_n2_hi <= ~lookup_tag[TAG_W-1:9]; r1_lt_n3_hi <= ~lookup_tag[TAG_W-1:9];
		end
	end

	/* Data payload from RAM64X1D primitives (0 RAM output logic levels) */
	always @(posedge clk_l2) begin
		r1_tag0   <= {read_sess0, dout0_vpn};
		r1_tag1   <= {read_sess1, dout1_vpn};
		r1_tag2   <= {read_sess2, dout2_vpn};
		r1_tag3   <= {read_sess3, dout3_vpn};
		r1_pfn0   <= dout0_pfn;
		r1_pfn1   <= dout1_pfn;
		r1_pfn2   <= dout2_pfn;
		r1_pfn3   <= dout3_pfn;
		r1_flags0 <= dout0_flags;
		r1_flags1 <= dout1_flags;
		r1_flags2 <= dout2_flags;
		r1_flags3 <= dout3_flags;
	end

	/* Stage 2: 4-Way Compare (<= 3 LUT levels) */
	localparam N_TEQ    = (TAG_W + 2) / 3;
	localparam N_TEQ_LO = (N_TEQ + 1) / 2;
	wire [N_TEQ-1:0] eq0_c, eq1_c, eq2_c, eq3_c;
	genvar gl2c;
	generate
		for (gl2c = 0; gl2c < N_TEQ; gl2c = gl2c + 1) begin : g_l2eq
			localparam TB = gl2c * 3;
			localparam TW = (TB + 3 <= TAG_W) ? 3 : (TAG_W - TB);
			assign eq0_c[gl2c] = (r1_tag0[TB +: TW] == r1_lookup_tag[TB +: TW]);
			assign eq1_c[gl2c] = (r1_tag1[TB +: TW] == r1_lookup_tag[TB +: TW]);
			assign eq2_c[gl2c] = (r1_tag2[TB +: TW] == r1_lookup_tag[TB +: TW]);
			assign eq3_c[gl2c] = (r1_tag3[TB +: TW] == r1_lookup_tag[TB +: TW]);
		end
	endgenerate

	wire m0_lo = &eq0_c[N_TEQ_LO-1:0];
	wire m0_hi = (&eq0_c[N_TEQ-1:N_TEQ_LO]) & r1_v0;

	wire m1_lo = &eq1_c[N_TEQ_LO-1:0];
	wire m1_hi = (&eq1_c[N_TEQ-1:N_TEQ_LO]) & r1_v1;

	wire m2_lo = &eq2_c[N_TEQ_LO-1:0];
	wire m2_hi = (&eq2_c[N_TEQ-1:N_TEQ_LO]) & r1_v2;

	wire m3_lo = &eq3_c[N_TEQ_LO-1:0];
	wire m3_hi = (&eq3_c[N_TEQ-1:N_TEQ_LO]) & r1_v3;

	wire m0_hit, m1_hit, m2_hit, m3_hit;
	wire [PPN_BITS-1:0] next_pfn;
	wire [6:0] next_flags;

	/* ASIC Stage 2: pure 2-input NAND2/NOR2 tree with valid folded into leaf (<= 12 cmos3, FO <= 12) */
	localparam integer N_L2_CMP = (TAG_W + 1 <= 20) ? 20 : 28;
	localparam integer N_L2_N1  = N_L2_CMP / 2;
	localparam integer N_L2_O2  = (N_L2_N1 + 1) / 2;
	localparam integer N_L2_N3  = (N_L2_O2 + 1) / 2;
	wire [N_L2_CMP-1:0] l2_eq0_pad, l2_eq1_pad, l2_eq2_pad, l2_eq3_pad;
	genvar gk2;
	generate
		for (gk2 = 0; gk2 < N_L2_CMP; gk2 = gk2 + 1) begin : g_l2_pad
			if (gk2 < TAG_W) begin : g_t
				assign l2_eq0_pad[gk2] = ~((r1_tag0[gk2] & r1_lookup_tag_n0[gk2]) | ((~r1_tag0[gk2]) & r1_lookup_tag_w0[gk2]));
				assign l2_eq1_pad[gk2] = ~((r1_tag1[gk2] & r1_lookup_tag_n1[gk2]) | ((~r1_tag1[gk2]) & r1_lookup_tag_w1[gk2]));
				assign l2_eq2_pad[gk2] = ~((r1_tag2[gk2] & r1_lookup_tag_n2[gk2]) | ((~r1_tag2[gk2]) & r1_lookup_tag_w2[gk2]));
				assign l2_eq3_pad[gk2] = ~((r1_tag3[gk2] & r1_lookup_tag_n3[gk2]) | ((~r1_tag3[gk2]) & r1_lookup_tag_w3[gk2]));
			end else begin : g_c
				assign l2_eq0_pad[gk2] = 1'b1;
				assign l2_eq1_pad[gk2] = 1'b1;
				assign l2_eq2_pad[gk2] = 1'b1;
				assign l2_eq3_pad[gk2] = 1'b1;
			end
		end
	endgenerate

	/* Shared tag compare up to N_L2_N1 - 1 (last pair holds valid bit) */
	wire [N_L2_N1-2:0] l2_d0_n1, l2_d1_n1, l2_d2_n1, l2_d3_n1;
	wire [N_L2_O2-2:0] l2_d0_o2, l2_d1_o2, l2_d2_o2, l2_d3_o2;
	wire [N_L2_N3-2:0] l2_d0_n3, l2_d1_n3, l2_d2_n3, l2_d3_n3;
	generate
		for (gk2 = 0; gk2 < N_L2_N1 - 1; gk2 = gk2 + 1) begin : g_l2_n1
			assign l2_d0_n1[gk2] = ~(l2_eq0_pad[gk2*2] & l2_eq0_pad[gk2*2+1]);
			assign l2_d1_n1[gk2] = ~(l2_eq1_pad[gk2*2] & l2_eq1_pad[gk2*2+1]);
			assign l2_d2_n1[gk2] = ~(l2_eq2_pad[gk2*2] & l2_eq2_pad[gk2*2+1]);
			assign l2_d3_n1[gk2] = ~(l2_eq3_pad[gk2*2] & l2_eq3_pad[gk2*2+1]);
		end
		for (gk2 = 0; gk2 < N_L2_O2 - 1; gk2 = gk2 + 1) begin : g_l2_o2
			assign l2_d0_o2[gk2] = ~(l2_d0_n1[gk2*2] | l2_d0_n1[gk2*2+1]);
			assign l2_d1_o2[gk2] = ~(l2_d1_n1[gk2*2] | l2_d1_n1[gk2*2+1]);
			assign l2_d2_o2[gk2] = ~(l2_d2_n1[gk2*2] | l2_d2_n1[gk2*2+1]);
			assign l2_d3_o2[gk2] = ~(l2_d3_n1[gk2*2] | l2_d3_n1[gk2*2+1]);
		end
		for (gk2 = 0; gk2 < N_L2_N3 - 1; gk2 = gk2 + 1) begin : g_l2_n3
			assign l2_d0_n3[gk2] = ~(l2_d0_o2[gk2*2] & l2_d0_o2[gk2*2+1]);
			assign l2_d1_n3[gk2] = ~(l2_d1_o2[gk2*2] & l2_d1_o2[gk2*2+1]);
			assign l2_d2_n3[gk2] = ~(l2_d2_o2[gk2*2] & l2_d2_o2[gk2*2+1]);
			assign l2_d3_n3[gk2] = ~(l2_d3_o2[gk2*2] & l2_d3_o2[gk2*2+1]);
		end
	endgenerate

	wire l2_m0_tag_lo = ~(l2_d0_n3[0] | l2_d0_n3[1]);
	wire l2_m1_tag_lo = ~(l2_d1_n3[0] | l2_d1_n3[1]);
	wire l2_m2_tag_lo = ~(l2_d2_n3[0] | l2_d2_n3[1]);
	wire l2_m3_tag_lo = ~(l2_d3_n3[0] | l2_d3_n3[1]);

	/* Helper macro-like generate per slice: folds valid into the remaining leaf pair */
	wire [N_L2_OUT_SL:0] sl_miss_0, sl_miss_1, sl_miss_2, sl_miss_3;
	genvar gos;
	generate
		for (gos = 0; gos <= N_L2_OUT_SL; gos = gos + 1) begin : g_sl_hit
			wire v0_i = (gos == N_L2_OUT_SL) ? r1_v0_sl[N_L2_OUT_SL] : r1_v0_sl[gos];
			wire v1_i = (gos == N_L2_OUT_SL) ? r1_v1_sl[N_L2_OUT_SL] : r1_v1_sl[gos];
			wire v2_i = (gos == N_L2_OUT_SL) ? r1_v2_sl[N_L2_OUT_SL] : r1_v2_sl[gos];
			wire v3_i = (gos == N_L2_OUT_SL) ? r1_v3_sl[N_L2_OUT_SL] : r1_v3_sl[gos];
			if (N_L2_CMP == 20) begin : g_c20
				wire n1_9_0 = ~v0_i;
				wire n1_9_1 = ~v1_i;
				wire n1_9_2 = ~v2_i;
				wire n1_9_3 = ~v3_i;
				wire o2_4_0 = ~(l2_d0_n1[8] | n1_9_0);
				wire o2_4_1 = ~(l2_d1_n1[8] | n1_9_1);
				wire o2_4_2 = ~(l2_d2_n1[8] | n1_9_2);
				wire o2_4_3 = ~(l2_d3_n1[8] | n1_9_3);
				wire n3_2_0 = ~o2_4_0;
				wire n3_2_1 = ~o2_4_1;
				wire n3_2_2 = ~o2_4_2;
				wire n3_2_3 = ~o2_4_3;
				wire o4_1_0 = ~n3_2_0;
				wire o4_1_1 = ~n3_2_1;
				wire o4_1_2 = ~n3_2_2;
				wire o4_1_3 = ~n3_2_3;
				assign sl_miss_0[gos] = ~(l2_m0_tag_lo & o4_1_0);
				assign sl_miss_1[gos] = ~(l2_m1_tag_lo & o4_1_1);
				assign sl_miss_2[gos] = ~(l2_m2_tag_lo & o4_1_2);
				assign sl_miss_3[gos] = ~(l2_m3_tag_lo & o4_1_3);
			end else begin : g_c28
				wire n1_13_0 = ~v0_i;
				wire n1_13_1 = ~v1_i;
				wire n1_13_2 = ~v2_i;
				wire n1_13_3 = ~v3_i;
				wire o2_6_0 = ~(l2_d0_n1[12] | n1_13_0);
				wire o2_6_1 = ~(l2_d1_n1[12] | n1_13_1);
				wire o2_6_2 = ~(l2_d2_n1[12] | n1_13_2);
				wire o2_6_3 = ~(l2_d3_n1[12] | n1_13_3);
				wire n3_3_0 = ~o2_6_0;
				wire n3_3_1 = ~o2_6_1;
				wire n3_3_2 = ~o2_6_2;
				wire n3_3_3 = ~o2_6_3;
				wire o4_1_0 = ~(l2_d0_n3[2] | n3_3_0);
				wire o4_1_1 = ~(l2_d1_n3[2] | n3_3_1);
				wire o4_1_2 = ~(l2_d2_n3[2] | n3_3_2);
				wire o4_1_3 = ~(l2_d3_n3[2] | n3_3_3);
				assign sl_miss_0[gos] = ~(l2_m0_tag_lo & o4_1_0);
				assign sl_miss_1[gos] = ~(l2_m1_tag_lo & o4_1_1);
				assign sl_miss_2[gos] = ~(l2_m2_tag_lo & o4_1_2);
				assign sl_miss_3[gos] = ~(l2_m3_tag_lo & o4_1_3);
			end
		end
	endgenerate

	wire h01_hit  = ~(sl_miss_0[N_L2_OUT_SL] & sl_miss_1[N_L2_OUT_SL]);
	wire h23_hit  = ~(sl_miss_2[N_L2_OUT_SL] & sl_miss_3[N_L2_OUT_SL]);
	wire any_hit_n = ~(h01_hit | h23_hit);
	wire next_hit = r1_valid & (~any_hit_n);

	generate
		for (gos = 0; gos < N_L2_OUT_SL; gos = gos + 1) begin : g_pfn_out_sl
			localparam integer OB = gos * 6;
			localparam integer OW = (OB + 6 <= PPN_BITS) ? 6 : (PPN_BITS - OB);
			wire sl_sel0 = ~sl_miss_0[gos];
			wire sl_sel1 = ~sl_miss_1[gos];
			wire sl_sel2 = ~sl_miss_2[gos];
			wire sl_sel3 = ~sl_miss_3[gos];
			wire [OW-1:0] p0_n = ~({OW{sl_sel0}} & r1_pfn0[OB +: OW]);
			wire [OW-1:0] p1_n = ~({OW{sl_sel1}} & r1_pfn1[OB +: OW]);
			wire [OW-1:0] p2_n = ~({OW{sl_sel2}} & r1_pfn2[OB +: OW]);
			wire [OW-1:0] p3_n = ~({OW{sl_sel3}} & r1_pfn3[OB +: OW]);
			wire [OW-1:0] p01  = ~(p0_n & p1_n);
			wire [OW-1:0] p23  = ~(p2_n & p3_n);
			assign next_pfn[OB +: OW] = ~(~(p01 | p23));
		end
	endgenerate

	wire fl_sel0 = ~sl_miss_0[N_L2_OUT_SL];
	wire fl_sel1 = ~sl_miss_1[N_L2_OUT_SL];
	wire fl_sel2 = ~sl_miss_2[N_L2_OUT_SL];
	wire fl_sel3 = ~sl_miss_3[N_L2_OUT_SL];
	wire [6:0] fl0_n = ~({7{fl_sel0}} & r1_flags0);
	wire [6:0] fl1_n = ~({7{fl_sel1}} & r1_flags1);
	wire [6:0] fl2_n = ~({7{fl_sel2}} & r1_flags2);
	wire [6:0] fl3_n = ~({7{fl_sel3}} & r1_flags3);
	wire [6:0] fl01  = ~(fl0_n & fl1_n);
	wire [6:0] fl23  = ~(fl2_n & fl3_n);
	assign next_flags = ~(~(fl01 | fl23));

	assign m0_hit = ~sl_miss_0[N_L2_OUT_SL];
	assign m1_hit = ~sl_miss_1[N_L2_OUT_SL];
	assign m2_hit = ~sl_miss_2[N_L2_OUT_SL];
	assign m3_hit = ~sl_miss_3[N_L2_OUT_SL];

	/* Registered Stage 2 outputs (0 logic levels on MMU hit path) */
	always @(posedge clk_l2 or posedge r_rst_top[9]) begin
		if (r_rst_top[9]) begin
			hit       <= 1'b0;
			hit_pfn   <= {PPN_BITS{1'b0}};
			hit_flags <= 7'd0;
		end else begin
			hit       <= next_hit;
			hit_pfn   <= next_pfn;
			hit_flags <= next_flags;
		end
	end

	wire unused_ok = &{1'b0, ptr_co_unused, eq0_c, eq1_c, eq2_c, eq3_c, m0_lo, m0_hi, m1_lo, m1_hi, m2_lo, m2_hi, m3_lo, m3_hi, m0_hit, m1_hit, m2_hit, m3_hit};
endmodule

`default_nettype wire
