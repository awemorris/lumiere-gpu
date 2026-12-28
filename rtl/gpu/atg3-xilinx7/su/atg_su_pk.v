/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_pk: The 16-bit packed unit:
 * fadd2/fsub2/fmul2/ffma2/fmin2/fmax2/fcmp2, iadd2/isub2/imul2, swaph, and
 * the always-present packh/unpackh. Short pipeline (SHORT_LAT = 6 stages).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_pk #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter PACKED = 0,	/* Packed arithmetic present (0: only packh/unpackh/swaph) */
	parameter SHORT_LAT = 6,	/* Cycles from x_valid to the short result (one fixed pipeline for classes a and f, design §3.1.1) */
	parameter PK_SHARED = 0,	/* With PACKED: the fp16 operations on atg_su_fpu (above) */
	parameter ENABLE_SHADER_INT8 = 0,	/* 4x8-bit integer ops (custom-2 f3=5..7) */
	parameter ENABLE_INT_DOT_PRODUCT = 0	/* 4x8/2x16 integer dot product (custom-2 f3=3 fmt=01) */
) (
input wire clk,
input wire rst_n,
	/* Issued instruction, one lane group per cycle (from atg_su_opd, shared by all units) */
input wire x_valid,
input wire [WARP_W-1:0] x_warp,
input wire [GRP_W-1:0] x_grp,
input wire x_last,
input wire [SBE_W:0] x_sbe,
input wire [15:0] x_pc,
input wire [UOP_W-1:0] x_uop,
input wire [NPHYS*32-1:0] x_a,
input wire [NPHYS*32-1:0] x_b,
input wire [NPHYS*32-1:0] x_c,
input wire [2*NPHYS-1:0] x_mask,
input wire [31:0] x_info,
output wire x_ready,
	/* Short result to atg_su_wb (exactly SHORT_LAT cycles after x_valid) */
output wire s_valid,
output wire [7:0] s_valid_rep,
output wire [WARP_W-1:0] s_warp,
output wire [GRP_W-1:0] s_grp,
output wire [6:0] s_rd,
output wire [NPHYS*32-1:0] s_data,
output wire [NPHYS-1:0] s_lanes
);
`include "atg_su_uop.vh"

localparam DW = NPHYS * 32;
localparam CW = 1 + WARP_W + GRP_W + 7 + NPHYS;
localparam SH = PK_SHARED != 0 && PACKED != 0;
	localparam HAS_EXT = (ENABLE_SHADER_INT8 != 0) || (ENABLE_INT_DOT_PRODUCT != 0);

	localparam [7:0]
		ATG_PK_IADD4    = 8'd16,
		ATG_PK_ISUB4    = 8'd17,
		ATG_PK_IMUL4    = 8'd18,
		ATG_PK_IMIN4    = 8'd19,
		ATG_PK_IMAX4    = 8'd20,
		ATG_PK_UMIN4    = 8'd21,
		ATG_PK_UMAX4    = 8'd22,
		ATG_PK_ICMPLT4  = 8'd23,
		ATG_PK_ICMPGE4  = 8'd24,
		ATG_PK_ICMPEQ4  = 8'd25,
		ATG_PK_ICMPNE4  = 8'd26,
		ATG_PK_ICMPULT4 = 8'd27,
		ATG_PK_ICMPUGE4 = 8'd28,
		ATG_PK_SEXTB    = 8'd29,
		ATG_PK_ZEXTB    = 8'd30,
		ATG_PK_PACKB4   = 8'd31,
		ATG_PK_DOT      = 8'd32;

wire rst_p = !rst_n;

	wire [7:0] op8 = x_uop[ATG_UOP_OP +: 8];
	wire [3:0] op = op8[3:0];
	wire is_ext_op = (op8[7:4] != 4'd0);
	/* PK_SHARED: an fp16 operation goes to atg_su_fpu; busy is the cycle
	 * after it is taken (as atg_su_fpu's). */
	wire pk_fp = !is_ext_op && (op <= ATG_PK_FMAX2[3:0] || (op >= ATG_PK_FCMPLT2[3:0] && op <= ATG_PK_FCMPNE2[3:0]));
reg busy;
wire grp = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK && x_uop[ATG_UOP_WRD] && !busy;
wire mine = grp && !(SH && pk_fp);
	always @(posedge clk or posedge rst_p)
		if (rst_p)
			busy <= 1'b0;
		else
			busy <= SH && grp && pk_fp;
wire [2:0] rm = x_uop[ATG_UOP_RM +: 3];
wire [1:0] hsel = x_uop[ATG_UOP_HSEL +: 2];
	wire [2:0] sub3 = x_uop[ATG_UOP_SUB +: 3];
	wire sub = sub3[0];
wire sat = x_uop[ATG_UOP_MOD + 6];
	wire [DW-1:0] pk16_data;
	wire [DW-1:0] ext_data;
	wire          ext_sel_out;

wire is_unpack = (op == ATG_PK_UNPACKH[3:0]);
wire is_swaph  = (op == ATG_PK_SWAPH[3:0]);
wire is_packh  = (op == ATG_PK_PACKH[3:0]);
wire ovr_lo = is_unpack || is_swaph || (!is_packh && (PACKED == 0 || hsel == 2'd2));
wire ovr_hi = is_unpack || is_swaph || (!is_packh && (PACKED == 0 || hsel == 2'd1));
wire hsel_swap = (hsel == 2'd3);

wire [3:0] op_q0, op_q1;
wire [2:0] rm_q0, rm_q1;
wire sat_q0, sat_q1, mine_q0, mine_q1;
wire ovr_lo_q0, ovr_lo_q1, ovr_hi_q0, ovr_hi_q1;
wire hsel_sw_q0, hsel_sw_q1;
	genvar gqb;
	generate
		for (gqb = 0; gqb < 4; gqb = gqb + 1) begin : g_q_op
			assign op_q0[gqb] = op[gqb];
			assign op_q1[gqb] = op[gqb];
		end
		for (gqb = 0; gqb < 3; gqb = gqb + 1) begin : g_q_rm
			assign rm_q0[gqb] = rm[gqb];
			assign rm_q1[gqb] = rm[gqb];
		end
	endgenerate
	assign sat_q0 = sat;
	assign sat_q1 = sat;
	assign mine_q0 = mine;
	assign mine_q1 = mine;
	assign ovr_lo_q0 = ovr_lo;
	assign ovr_lo_q1 = ovr_lo;
	assign ovr_hi_q0 = ovr_hi;
	assign ovr_hi_q1 = ovr_hi;
	assign hsel_sw_q0 = hsel_swap;
	assign hsel_sw_q1 = hsel_swap;

	genvar l;
	generate
	for (l = 0; l < NPHYS; l = l + 1) begin : g_lane
	wire [3:0] op_lane = (l < 4) ? op_q0 : op_q1;
	wire [2:0] rm_lane = (l < 4) ? rm_q0 : rm_q1;
	wire sat_lane      = (l < 4) ? sat_q0 : sat_q1;
	wire mine_lane     = (l < 4) ? mine_q0 : mine_q1;
	wire ovr_lo_lane   = (l < 4) ? ovr_lo_q0 : ovr_lo_q1;
	wire ovr_hi_lane   = (l < 4) ? ovr_hi_q0 : ovr_hi_q1;
	wire hsel_sw_lane  = (l < 4) ? hsel_sw_q0 : hsel_sw_q1;

`ifdef __ICARUS__
	wire [31:0] la  = mine ? x_a[l*32 +: 32] : 32'd0;
	wire [31:0] lb0 = mine ? x_b[l*32 +: 32] : 32'd0;
	wire [31:0] lc  = mine ? x_c[l*32 +: 32] : 32'd0;
`else
	wire [31:0] la = x_a[l*32 +: 32];
	wire [31:0] lb0 = x_b[l*32 +: 32];
	wire [31:0] lc = x_c[l*32 +: 32];
`endif
	wire hsel_sw_lo_l, hsel_sw_hi_l;
		assign hsel_sw_lo_l = hsel_sw_lane;
		assign hsel_sw_hi_l = hsel_sw_lane;
	wire [15:0] lb_lo = hsel_sw_lo_l ? lb0[31:16] : lb0[15:0];
	wire [15:0] lb_hi = hsel_sw_hi_l ? lb0[15:0]  : lb0[31:16];
	wire [31:0] lb = {lb_hi, lb_lo};
	wire sub_l;
	wire [3:0] op_lo_l, op_hi_l;
	wire [2:0] rm_lo_l, rm_hi_l;
	wire sat_lo_l, sat_hi_l;
	wire mine_lo_l, mine_hi_l;
	wire ovr_lo_l, ovr_hi_l;
		genvar gob;
		for (gob = 0; gob < 4; gob = gob + 1) begin : g_op_buf
			assign op_lo_l[gob] = op_lane[gob];
			assign op_hi_l[gob] = op_lane[gob];
		end
		for (gob = 0; gob < 3; gob = gob + 1) begin : g_rm_buf
			assign rm_lo_l[gob] = rm_lane[gob];
			assign rm_hi_l[gob] = rm_lane[gob];
		end
		assign sat_lo_l = sat_lane;
		assign sat_hi_l = sat_lane;
		assign mine_lo_l = mine_lane;
		assign mine_hi_l = mine_lane;
		assign ovr_lo_l = ovr_lo_lane;
		assign ovr_hi_l = ovr_hi_lane;
		assign sub_l = sub;
	wire [15:0] un_h = sub_l ? la[31:16] : la[15:0];
	wire        un_e1f = (un_h[14:10] == 5'h1F);
	wire        un_ez  = (un_h[14:10] == 5'd0);
	wire        un_mnz = (un_h[9:0]   != 10'd0);
	wire [7:0]  un_en  = {un_h[14], {3{~un_h[14]}}, un_h[13:10]};
	wire [31:0] un = un_e1f ? (un_mnz ? 32'h7FC00000 : {un_h[15], 8'hFF, 23'd0}) :
		                 un_ez  ? {un_h[15], 31'd0} :
		                          {un_h[15], un_en, un_h[9:0], 13'd0};

	wire is_unpack_lo = (op_lo_l == ATG_PK_UNPACKH[3:0]);
	wire is_swaph_lo  = (op_lo_l == ATG_PK_SWAPH[3:0]);
	wire [15:0] ovr_val_lo = is_unpack_lo ? un[15:0]  : is_swaph_lo ? la[31:16] : (PACKED != 0 ? la[15:0]  : 16'd0);

	wire is_unpack_hi = (op_hi_l == ATG_PK_UNPACKH[3:0]);
	wire is_swaph_hi  = (op_hi_l == ATG_PK_SWAPH[3:0]);
	wire [15:0] ovr_val_hi = is_unpack_hi ? un[31:16] : is_swaph_hi ? la[15:0]  : (PACKED != 0 ? la[31:16] : 16'd0);

	wire [15:0] lo, hi;
		atg_su_pk_half #(.ARITH(PACKED), .FP(!SH), .LAT(SHORT_LAT)) u_lo (
			.clk(clk), .rst_n(rst_n),
			.valid_in(mine_lo_l), .ovr_en(ovr_lo_l), .ovr_val(ovr_val_lo),
			.o(op_lo_l), .ha(la[15:0]), .hb(lb[15:0]), .hc(lc[15:0]), .r(rm_lo_l), .sat(sat_lo_l), .xw(la),
			.y(lo)
		);
		atg_su_pk_half #(.ARITH(PACKED), .FP(!SH), .LAT(SHORT_LAT)) u_hi (
			.clk(clk), .rst_n(rst_n),
			.valid_in(mine_hi_l), .ovr_en(ovr_hi_l), .ovr_val(ovr_val_hi),
			.o(op_hi_l), .ha(la[31:16]), .hb(lb[31:16]), .hc(lc[31:16]), .r(rm_hi_l), .sat(sat_hi_l), .xw(lb0),
			.y(hi)
		);
		assign pk16_data[l*32 +: 32] = {hi, lo};

		if (HAS_EXT) begin : g_ext_lane
			/*
			 * 5-stage pipelined Int8 + Int Dot Product unit for 7-Series
			 * (breaks opd RF mux -> DSP48E1 -> DSP48E1 chain; total latency = SHORT_LAT >= 5).
			 */
			wire dot_is2_0  = (sub3 >= 3'd3);
			wire dot_a_sg_0 = (sub3 != 3'd1) && (sub3 != 3'd4);
			wire dot_b_sg_0 = (sub3 == 3'd0) || (sub3 == 3'd3);
			wire dot_uns_0  = (sub3 == 3'd1) || (sub3 == 3'd4);

			/* Stage 1: input operand registers (isolates opd mux & absorbs into DSP AREG/BREG) */
			reg [31:0] s1_la, s1_lb, s1_lc;
			reg [7:0]  s1_op8;
			reg [1:0]  s1_sub2;
			reg        s1_is_dot, s1_dot_is2, s1_dot_uns, s1_sat;
			reg signed [8:0]  s1_da8_0, s1_da8_1, s1_da8_2, s1_da8_3;
			reg signed [8:0]  s1_db8_0, s1_db8_1, s1_db8_2, s1_db8_3;
			reg signed [16:0] s1_da16_0, s1_da16_1, s1_db16_0, s1_db16_1;
			always @(posedge clk) begin
				s1_la      <= la;
				s1_lb      <= lb0;
				s1_lc      <= lc;
				s1_op8     <= op8;
				s1_sub2    <= sub3[1:0];
				s1_is_dot  <= (ENABLE_INT_DOT_PRODUCT != 0) && (op8 == ATG_PK_DOT);
				s1_dot_is2 <= dot_is2_0;
				s1_dot_uns <= dot_uns_0;
				s1_sat     <= sat;
				s1_da8_0   <= {dot_a_sg_0 ? la[7]   : 1'b0, la[7:0]};
				s1_da8_1   <= {dot_a_sg_0 ? la[15]  : 1'b0, la[15:8]};
				s1_da8_2   <= {dot_a_sg_0 ? la[23]  : 1'b0, la[23:16]};
				s1_da8_3   <= {dot_a_sg_0 ? la[31]  : 1'b0, la[31:24]};
				s1_db8_0   <= {dot_b_sg_0 ? lb0[7]  : 1'b0, lb0[7:0]};
				s1_db8_1   <= {dot_b_sg_0 ? lb0[15] : 1'b0, lb0[15:8]};
				s1_db8_2   <= {dot_b_sg_0 ? lb0[23] : 1'b0, lb0[23:16]};
				s1_db8_3   <= {dot_b_sg_0 ? lb0[31] : 1'b0, lb0[31:24]};
				s1_da16_0  <= {dot_a_sg_0 ? la[15]  : 1'b0, la[15:0]};
				s1_da16_1  <= {dot_a_sg_0 ? la[31]  : 1'b0, la[31:16]};
				s1_db16_0  <= {dot_b_sg_0 ? lb0[15] : 1'b0, lb0[15:0]};
				s1_db16_1  <= {dot_b_sg_0 ? lb0[31] : 1'b0, lb0[31:16]};
			end

			/* Stage 2: Int8 ALU + single-level registered DSP48E1 products */
			reg [31:0] int8_c;
			integer bi;
			reg [7:0] a8, b8, r8, sel_b;
			reg [15:0] m8;
			always @(*) begin
				int8_c = 32'd0;
				sel_b = s1_la[s1_sub2*8 +: 8];
				a8 = 8'd0;
				b8 = 8'd0;
				r8 = 8'd0;
				m8 = 16'd0;
				if (ENABLE_SHADER_INT8 != 0) begin
					if (s1_op8 == ATG_PK_SEXTB) begin
						int8_c = {{24{sel_b[7]}}, sel_b};
					end else if (s1_op8 == ATG_PK_ZEXTB) begin
						int8_c = {24'd0, sel_b};
					end else if (s1_op8 == ATG_PK_PACKB4) begin
						int8_c = {s1_lb[15:0], s1_la[15:0]};
					end else begin
						for (bi = 0; bi < 4; bi = bi + 1) begin
							a8 = s1_la[bi*8 +: 8];
							b8 = s1_lb[bi*8 +: 8];
							m8 = {8'd0, a8} * {8'd0, b8};
							case (s1_op8)
							ATG_PK_IADD4:    r8 = a8 + b8;
							ATG_PK_ISUB4:    r8 = a8 - b8;
							ATG_PK_IMUL4:    r8 = m8[7:0];
							ATG_PK_IMIN4:    r8 = ($signed(a8) < $signed(b8)) ? a8 : b8;
							ATG_PK_IMAX4:    r8 = ($signed(a8) > $signed(b8)) ? a8 : b8;
							ATG_PK_UMIN4:    r8 = (a8 < b8) ? a8 : b8;
							ATG_PK_UMAX4:    r8 = (a8 > b8) ? a8 : b8;
							ATG_PK_ICMPLT4:  r8 = ($signed(a8) <  $signed(b8)) ? 8'hFF : 8'h00;
							ATG_PK_ICMPGE4:  r8 = ($signed(a8) >= $signed(b8)) ? 8'hFF : 8'h00;
							ATG_PK_ICMPEQ4:  r8 = (a8 == b8) ? 8'hFF : 8'h00;
							ATG_PK_ICMPNE4:  r8 = (a8 != b8) ? 8'hFF : 8'h00;
							ATG_PK_ICMPULT4: r8 = (a8 <  b8) ? 8'hFF : 8'h00;
							ATG_PK_ICMPUGE4: r8 = (a8 >= b8) ? 8'hFF : 8'h00;
							default:         r8 = 8'd0;
							endcase
							int8_c[bi*8 +: 8] = r8;
						end
					end
				end
			end

			reg [31:0] s2_int8, s2_lc;
			reg        s2_is_dot, s2_dot_is2, s2_dot_uns, s2_sat;
			reg signed [17:0] s2_dp8_0, s2_dp8_1, s2_dp8_2, s2_dp8_3;
			reg signed [33:0] s2_dp16_0, s2_dp16_1;
			always @(posedge clk) begin
				s2_int8    <= int8_c;
				s2_lc      <= s1_lc;
				s2_is_dot  <= s1_is_dot;
				s2_dot_is2 <= s1_dot_is2;
				s2_dot_uns <= s1_dot_uns;
				s2_sat     <= s1_sat;
				if (ENABLE_INT_DOT_PRODUCT != 0) begin
					s2_dp8_0  <= s1_da8_0 * s1_db8_0;
					s2_dp8_1  <= s1_da8_1 * s1_db8_1;
					s2_dp8_2  <= s1_da8_2 * s1_db8_2;
					s2_dp8_3  <= s1_da8_3 * s1_db8_3;
					s2_dp16_0 <= s1_da16_0 * s1_db16_0;
					s2_dp16_1 <= s1_da16_1 * s1_db16_1;
				end else begin
					s2_dp8_0  <= 18'sd0;
					s2_dp8_1  <= 18'sd0;
					s2_dp8_2  <= 18'sd0;
					s2_dp8_3  <= 18'sd0;
					s2_dp16_0 <= 34'sd0;
					s2_dp16_1 <= 34'sd0;
				end
			end

			/* Stage 3: pairwise 8-bit sum + 8b/16b product select */
			wire signed [18:0] dp8_01_s2 = {s2_dp8_0[17], s2_dp8_0} + {s2_dp8_1[17], s2_dp8_1};
			wire signed [18:0] dp8_23_s2 = {s2_dp8_2[17], s2_dp8_2} + {s2_dp8_3[17], s2_dp8_3};

			reg [31:0] s3_int8, s3_lc;
			reg signed [33:0] s3_p0, s3_p1;
			reg        s3_is_dot, s3_dot_uns, s3_sat;
			always @(posedge clk) begin
				s3_int8    <= s2_int8;
				s3_lc      <= s2_lc;
				s3_is_dot  <= s2_is_dot;
				s3_dot_uns <= s2_dot_uns;
				s3_sat     <= s2_sat;
				s3_p0      <= (ENABLE_INT_DOT_PRODUCT != 0) ?
					(s2_dot_is2 ? s2_dp16_0 : {{15{dp8_01_s2[18]}}, dp8_01_s2}) : 34'sd0;
				s3_p1      <= (ENABLE_INT_DOT_PRODUCT != 0) ?
					(s2_dot_is2 ? s2_dp16_1 : {{15{dp8_23_s2[18]}}, dp8_23_s2}) : 34'sd0;
			end

			/* Stage 4: 36-bit accumulate with accumulator operand c */
			wire signed [35:0] s3_c_ext = s3_dot_uns ? {4'd0, s3_lc} : {{4{s3_lc[31]}}, s3_lc};
			reg [31:0] s4_int8;
			reg signed [35:0] s4_sum36;
			reg        s4_is_dot, s4_dot_uns, s4_sat;
			always @(posedge clk) begin
				s4_int8    <= s3_int8;
				s4_is_dot  <= s3_is_dot;
				s4_dot_uns <= s3_dot_uns;
				s4_sat     <= s3_sat;
				s4_sum36   <= {{2{s3_p0[33]}}, s3_p0} + {{2{s3_p1[33]}}, s3_p1} + s3_c_ext;
			end

			/* Stage 5: saturation + final select */
			reg [31:0] dot_res_c;
			always @(*) begin
				if (!s4_sat) begin
					dot_res_c = s4_sum36[31:0];
				end else if (s4_dot_uns) begin
					dot_res_c = (|s4_sum36[35:32]) ? 32'hFFFF_FFFF : s4_sum36[31:0];
				end else begin
					if (s4_sum36[35] && (s4_sum36[34:31] != 4'b1111))
						dot_res_c = 32'h8000_0000;
					else if (!s4_sum36[35] && (|s4_sum36[34:31]))
						dot_res_c = 32'h7FFF_FFFF;
					else
						dot_res_c = s4_sum36[31:0];
				end
			end

			reg [31:0] s5_res;
			always @(posedge clk)
				s5_res <= s4_is_dot ? dot_res_c : s4_int8;

			if (SHORT_LAT > 5) begin : g_ext_delay
				(* shreg_extract = "no" *) reg [31:0] ext_d [0:SHORT_LAT-6];
				integer ed;
				always @(posedge clk) begin
					ext_d[0] <= s5_res;
					for (ed = 1; ed < SHORT_LAT - 5; ed = ed + 1)
						ext_d[ed] <= ext_d[ed-1];
				end
				assign ext_data[l*32 +: 32] = ext_d[SHORT_LAT-6];
			end else begin : g_ext_nodelay
				assign ext_data[l*32 +: 32] = s5_res;
			end
		end else begin : g_no_ext_lane
			assign ext_data[l*32 +: 32] = 32'd0;
				end
			end
	endgenerate

	generate
	if (HAS_EXT) begin : g_ext_sel_pipe
		(* shreg_extract = "no" *) reg [SHORT_LAT-1:0] ext_sel_r;
		integer ek;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				ext_sel_r <= {SHORT_LAT{1'b0}};
			end else begin
				ext_sel_r[0] <= mine && is_ext_op;
				for (ek = 1; ek < SHORT_LAT; ek = ek + 1)
					ext_sel_r[ek] <= ext_sel_r[ek-1];
				end
			end
		assign ext_sel_out = ext_sel_r[SHORT_LAT-1];
		assign s_data = ext_sel_out ? ext_data : pk16_data;
	end else begin : g_no_ext_sel
		assign ext_sel_out = 1'b0;
		assign s_data = pk16_data;
	end
	endgenerate

	/* SHORT_LAT stages of control pipeline matching u_lo / u_hi */
	reg [CW-1:0] pipe [0:SHORT_LAT-1];
	reg [7:0] pipe_v_rep;
	integer k;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			for (k = 0; k < SHORT_LAT; k = k + 1)
				pipe[k] <= {CW{1'b0}};
			pipe_v_rep <= 8'd0;
		end else begin
			pipe[0][CW-1] <= mine;
			for (k = 1; k < SHORT_LAT; k = k + 1)
				pipe[k][CW-1] <= pipe[k-1][CW-1];
			pipe_v_rep <= (SHORT_LAT > 1) ? {8{pipe[SHORT_LAT-2][CW-1]}} : {8{mine}};
			pipe[0][CW-2:0] <= {x_warp, x_grp, x_uop[ATG_UOP_RD +: 7], x_mask[NPHYS-1:0]};
			for (k = 1; k < SHORT_LAT; k = k + 1)
				pipe[k][CW-2:0] <= pipe[k-1][CW-2:0];
		end
	end

wire [CW-1:0] o_ctrl = pipe[SHORT_LAT-1];
assign s_valid = o_ctrl[CW-1];
assign s_valid_rep = pipe_v_rep;
assign s_warp  = o_ctrl[CW-2 -: WARP_W];
assign s_grp   = o_ctrl[CW-2-WARP_W -: GRP_W];
assign s_rd    = o_ctrl[CW-2-WARP_W-GRP_W -: 7];
assign s_lanes = o_ctrl[NPHYS-1:0];
assign x_ready = !busy;

wire unused_ok = &{1'b0, x_last, x_sbe, x_pc, x_mask[2*NPHYS-1:NPHYS], x_info, x_uop,
		(NWARPS != 0)};
endmodule

`default_nettype wire
