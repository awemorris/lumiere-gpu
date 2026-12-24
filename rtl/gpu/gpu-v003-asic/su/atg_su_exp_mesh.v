/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_exp_mesh: Unified Meshlet Primitive Export Sequencer.
 *
 * Reads culled primitive topology and corresponding vertex attributes directly
 * from Local Data Share (LDS) via a dedicated read port (Port B), formats each
 * primitive into a 702-bit triangle package (compatible with atg_rx_setup cl_tri),
 * and streams it directly to the rasterizer via a 2-stage skid buffer.
 *
 * Features:
 *   - Meshlet size: up to 64 vertices, 126 primitives.
 *   - Autonomous LDS burst DMA export upon Mesh Shader completion.
 *   - Fast hardware culling skip (culled primitives take 1 cycle to discard).
 *   - 2-stage Skid Buffer for full wire-speed throughput and backpressure handling.
 *   - Zero additional Block RAM overhead (shares existing LDS).
 *
 * See spec/gpu/su/atg_su_exp.md and plan/ws004/phase001/mesh_shader_proposal.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_exp_mesh #(
	parameter AW = 10,		/* LDS word address width (10 for 4 KiB, 12 for 16 KiB) */
	parameter DATA_W = 32		/* LDS word data width */
) (
	input wire clk,
	input wire rst_n,

	/* Kick & Configuration Interface */
	input wire kick_valid,
	input wire [15:0] kick_mesh_id,
	input wire [7:0] kick_prim_count,
	input wire [7:0] kick_vert_count,
	input wire [AW-1:0] kick_prim_base,
	input wire [AW-1:0] kick_pos_base,
	input wire [AW-1:0] kick_var_base,
	output wire busy,
	output reg done,

	/* LDS Port B Read Interface */
	output reg lds_rd_en,
	output reg [AW-1:0] lds_rd_addr,
	input wire [DATA_W-1:0] lds_rd_data,

	/* Mesh Stream Output to RX (atg_rx_setup) */
	output wire mesh_valid,
	input wire mesh_ready,
	output wire [701:0] mesh_tri,
	output wire mesh_last,
	output wire [15:0] mesh_id
);

	/* State Machine */
	localparam [3:0]
		S_IDLE        = 4'd0,
		S_PRIM_REQ    = 4'd1,
		S_PRIM_WAIT   = 4'd2,
		S_PRIM_LATCH  = 4'd3,
		S_VERT_REQ    = 4'd4,
		S_VERT_WAIT   = 4'd5,
		S_SKID_WAIT   = 4'd6,
		S_DRAIN_WAIT  = 4'd7,
		S_PRIM_WAIT2  = 4'd8;

	reg [3:0] st;

	/* Latched Meshlet parameters */
	reg [15:0] mesh_id_reg;
	reg [7:0] prim_count_reg;
	reg [7:0] cur_prim_idx;
	reg [AW-1:0] base_prim;
	reg [AW-1:0] base_pos;
	reg [AW-1:0] base_var;

	/* Current primitive under assembly */
	reg [7:0] v0_idx, v1_idx, v2_idx;
	reg [7:0] prim_flags;
	reg [4:0] req_w;	/* 0..20: words requested */
	reg [4:0] cap_w;	/* 0..21: words captured */
	reg lds_rd_en_d1;
	reg lds_rd_en_d2;
	wire lds_data_v = lds_rd_en_d2;

	/* 21 words of triangle vertex data */
	wire [31:0] tri_words [0:20];

	/* Arithmetic helper wires using am_add */
	wire [7:0] next_prim_idx;
	wire co_prim;
	am_add #(.W(8)) u_next_prim (.a(cur_prim_idx), .b(8'd0), .ci(1'b1), .s(next_prim_idx), .co(co_prim));

	wire [4:0] next_req_w;
	wire co_req_w;
	am_add #(.W(5)) u_next_req_w (.a(req_w), .b(5'd0), .ci(1'b1), .s(next_req_w), .co(co_req_w));

	wire [4:0] next_cap_w;
	wire co_cap_w;
	am_add #(.W(5)) u_next_cap_w (.a(cap_w), .b(5'd0), .ci(1'b1), .s(next_cap_w), .co(co_cap_w));

	/* Primitive Index Address Calculation: base_prim + cur_prim_idx (split carry-select <= 6 cmos3) */
	wire [AW-1:0] prim_addr_calc;
	wire [AW-1:0] prim_off = {{(AW > 8 ? AW - 8 : 0){1'b0}}, cur_prim_idx[AW > 8 ? 7 : AW-1 : 0]};
	wire [5:0] pa_lo;
	wire pa_lo_co, co_pa0, co_pa1;
	wire [AW-7:0] pa_hi0, pa_hi1;
	am_add #(.W(6)) u_paddr_lo (.a(base_prim[5:0]), .b(prim_off[5:0]), .ci(1'b0), .s(pa_lo), .co(pa_lo_co));
	am_add #(.W(AW-6)) u_paddr_h0 (.a(base_prim[AW-1:6]), .b(prim_off[AW-1:6]), .ci(1'b0), .s(pa_hi0), .co(co_pa0));
	am_add #(.W(AW-6)) u_paddr_h1 (.a(base_prim[AW-1:6]), .b(prim_off[AW-1:6]), .ci(1'b1), .s(pa_hi1), .co(co_pa1));
	assign prim_addr_calc = {pa_lo_co ? pa_hi1 : pa_hi0, pa_lo};
	wire co_paddr = &{1'b0, co_pa0, co_pa1};

	/* Registered Vertex Word Control for req_w (0..20) + split carry-select adder */
	reg [7:0] req_v_r;
	reg [AW-1:0] req_base_r;
	reg [1:0] req_comp_r;
	reg prim_is_last_r;
	wire [7:0] next_prim_p1;
	wire co_prim_p1;
	am_add #(.W(8)) u_next_prim_p1 (.a(cur_prim_idx), .b(8'd2), .ci(1'b0), .s(next_prim_p1), .co(co_prim_p1));

	wire [1:0] next_req_vsel = (req_w < 5'd6) ? 2'd0 : (req_w < 5'd13) ? 2'd1 : 2'd2;
	wire next_req_is_var = (req_w >= 5'd3 && req_w <= 5'd5) ||
	                       (req_w >= 5'd10 && req_w <= 5'd12) ||
	                       (req_w >= 5'd17 && req_w <= 5'd19);
	reg [1:0] next_comp_off;
	always @(*) begin
		case (req_w)
		5'd6, 5'd13:         next_comp_off = 2'd0;
		5'd0, 5'd7, 5'd14:   next_comp_off = 2'd1;
		5'd1, 5'd8, 5'd15:   next_comp_off = 2'd2;
		5'd2, 5'd9, 5'd16:   next_comp_off = 2'd3;
		5'd3, 5'd10, 5'd17:  next_comp_off = 2'd0;
		5'd4, 5'd11, 5'd18:  next_comp_off = 2'd1;
		default:             next_comp_off = 2'd2;	/* 5, 12, 19 */
		endcase
	end

	wire [9:0] v_scaled_10 = {req_v_r, req_comp_r};
	wire [AW-1:0] v_scaled = {{(AW > 10 ? AW - 10 : 0){1'b0}}, v_scaled_10[AW > 10 ? 9 : AW-1 : 0]};

	wire [AW-1:0] vert_word_addr;
	wire [5:0] va_lo;
	wire va_lo_co, co_va0, co_va1;
	wire [AW-7:0] va_hi0, va_hi1;
	am_add #(.W(6)) u_bpv_lo (.a(req_base_r[5:0]), .b(v_scaled[5:0]), .ci(1'b0), .s(va_lo), .co(va_lo_co));
	am_add #(.W(AW-6)) u_bpv_h0 (.a(req_base_r[AW-1:6]), .b(v_scaled[AW-1:6]), .ci(1'b0), .s(va_hi0), .co(co_va0));
	am_add #(.W(AW-6)) u_bpv_h1 (.a(req_base_r[AW-1:6]), .b(v_scaled[AW-1:6]), .ci(1'b1), .s(va_hi1), .co(co_va1));
	assign vert_word_addr = {va_lo_co ? va_hi1 : va_hi0, va_lo};
	wire co_bpv = &{1'b0, co_va0, co_va1};
	wire co_vwa = 1'b0;

	/* Skid Buffer Signals */
	reg skid_push_valid;
	reg skid_push_last;
	wire [701:0] skid_push_data;
	wire skid_push_ready;
	wire skid_empty;

	/* Assembled 702-bit Triangle Data */
	assign skid_push_data = {
		2'd2,			/* kind: 2 = triangle */
		prim_flags[3],		/* raw screen-space flag */
		prim_flags[2:0],	/* control flags */
		v2_idx, v1_idx, v0_idx,	/* index triplet (24 bits) */
		tri_words[20], tri_words[19], tri_words[18],	/* V2 Varying (96 bits) */
		tri_words[13], tri_words[12], tri_words[11],	/* V1 Varying (96 bits) */
		tri_words[6],  tri_words[5],  tri_words[4],	/* V0 Varying (96 bits) */
		tri_words[17], tri_words[16], tri_words[15], tri_words[14],	/* V2 Pos (128 bits) */
		tri_words[10], tri_words[9],  tri_words[8],  tri_words[7],	/* V1 Pos (128 bits) */
		tri_words[3],  tri_words[2],  tri_words[1],  tri_words[0]	/* V0 Pos (128 bits) */
	};

	assign busy = (st != S_IDLE);

	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_mesh0, en_post_mesh1, en_post_mesh2, en_post_mesh3, en_post_mesh4, en_post_mesh5, en_post_mesh6;
	reg [DATA_W-1:0] lds_rd_d_a_r, lds_rd_d_b_r;
	reg lds_rd_en_d3;
	wire lds_cap_dv = lds_rd_en_d3;
	wire prim_latch_en0a = (st == S_PRIM_LATCH) && en_post_mesh5[11];
	wire prim_latch_en0b = (st == S_PRIM_LATCH) && en_post_mesh5[12];
	wire prim_latch_en1a = (st == S_PRIM_LATCH) && en_post_mesh5[13];
	wire prim_latch_en1b = (st == S_PRIM_LATCH) && en_post_mesh5[14];
	wire pl_cap_ce       = (st == S_PRIM_LATCH && !lds_rd_d_b_r[31]) && en_post_mesh5[15];
	wire next_req_is_var_lo = next_req_is_var && en_post_mesh6[0];
	wire next_req_is_var_hi = next_req_is_var && en_post_mesh6[1];
	wire kick_en_raw = (st == S_IDLE) && kick_valid;
	wire kick_en0a = kick_en_raw && en_post_mesh0[0];
	wire kick_en0b = kick_en_raw && en_post_mesh0[1];
	wire kick_en1a = kick_en_raw && en_post_mesh0[2];
	wire kick_en1b = kick_en_raw && en_post_mesh0[3];
	wire kick_en2a = kick_en_raw && en_post_mesh0[4];
	wire kick_en2b = kick_en_raw && en_post_mesh0[5];
	wire pl_v_ce0   = (st == S_PRIM_LATCH && !lds_rd_d_b_r[31]) && en_post_mesh0[6];
	wire pl_v_ce1   = (st == S_PRIM_LATCH && !lds_rd_d_b_r[31]) && en_post_mesh0[7];
	wire pl_v_ce2a  = (st == S_PRIM_LATCH && !lds_rd_d_b_r[31]) && en_post_mesh0[8];
	wire pl_v_ce2b  = (st == S_PRIM_LATCH && !lds_rd_d_b_r[31]) && en_post_mesh6[2];
	wire vert_r_ce0 = (st == S_VERT_REQ) && en_post_mesh0[9];
	wire vert_r_ce1 = (st == S_VERT_REQ) && en_post_mesh0[10];
	wire vert_r_ce2 = (st == S_VERT_REQ) && en_post_mesh0[11];
	wire rst_p = !rst_n;
	wire [3:0] lds_dv_g = {4{lds_cap_dv}} & en_post_mesh4[3:0];
	wire [4:0] cap_w_g0 = cap_w & {5{en_post_mesh4[4]}};
	wire [4:0] cap_w_g1 = cap_w & {5{en_post_mesh4[5]}};
	wire [4:0] cap_w_g2 = cap_w & {5{en_post_mesh4[6]}};
	wire [4:0] cap_w_g3 = cap_w & {5{en_post_mesh4[7]}};
	genvar gtw;
	generate
		for (gtw = 0; gtw < 21; gtw = gtw + 1) begin : g_tw_we
			wire [31:0] tw_din = (gtw < 11) ? lds_rd_d_a_r : lds_rd_d_b_r;
			wire tw_dv         = lds_dv_g[gtw / 6];
			wire [4:0] tw_cw   = (gtw < 6) ? cap_w_g0 : (gtw < 12) ? cap_w_g1 : (gtw < 18) ? cap_w_g2 : cap_w_g3;
			wire tw_eq_s       = tw_dv && (tw_cw == gtw[4:0]);
			wire tw_we_lo_s    = tw_eq_s && en_post_mesh4[8 + (gtw % 4)];
			wire tw_we_hi_s    = tw_eq_s && en_post_mesh4[12 + (gtw % 4)];
			(* shreg_extract = "no" *) reg [15:0] tw_lo_r, tw_hi_r;
			always @(posedge clk) begin
				if (tw_we_lo_s)
					tw_lo_r <= tw_din[15:0];
				if (tw_we_hi_s)
					tw_hi_r <= tw_din[31:16];
			end
			assign tri_words[gtw] = {tw_hi_r, tw_lo_r};
		end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_post_mesh0 <= 16'd0;
			en_post_mesh1 <= 16'd0;
			en_post_mesh2 <= 16'd0;
			en_post_mesh3 <= 16'd0;
			en_post_mesh4 <= 16'd0;
			en_post_mesh5 <= 16'd0;
			en_post_mesh6 <= 16'd0;
			lds_rd_d_a_r <= {DATA_W{1'b0}};
			lds_rd_d_b_r <= {DATA_W{1'b0}};
			lds_rd_en_d3 <= 1'b0;
			st <= S_IDLE;
			done <= 1'b0;
			lds_rd_en <= 1'b0;
			lds_rd_addr <= {AW{1'b0}};
			mesh_id_reg <= 16'd0;
			prim_count_reg <= 8'd0;
			cur_prim_idx <= 8'd0;
			prim_is_last_r <= 1'b0;
			base_prim <= {AW{1'b0}};
			base_pos <= {AW{1'b0}};
			base_var <= {AW{1'b0}};
			v0_idx <= 8'd0;
			v1_idx <= 8'd0;
			v2_idx <= 8'd0;
			prim_flags <= 8'd0;
			req_w <= 5'd0;
			req_v_r <= 8'd0;
			req_base_r <= {AW{1'b0}};
			req_comp_r <= 2'd0;
			cap_w <= 5'd0;
			lds_rd_en_d1 <= 1'b0;
			lds_rd_en_d2 <= 1'b0;
			skid_push_valid <= 1'b0;
			skid_push_last <= 1'b0;
		end else begin
			en_post_mesh0 <= 16'hFFFF;
			en_post_mesh1 <= 16'hFFFF;
			en_post_mesh2 <= 16'hFFFF;
			en_post_mesh3 <= 16'hFFFF;
			en_post_mesh4 <= 16'hFFFF;
			en_post_mesh5 <= 16'hFFFF;
			en_post_mesh6 <= 16'hFFFF;
			lds_rd_d_a_r <= lds_rd_data;
			lds_rd_d_b_r <= lds_rd_data;
			lds_rd_en_d3 <= lds_rd_en_d2;
			done <= 1'b0;
			case (st)
			S_IDLE: begin
				if (kick_valid) begin
					if (kick_prim_count == 8'd0) begin
						done <= 1'b1;
						st <= S_IDLE;
					end else begin
						st <= S_PRIM_REQ;
					end
				end
			end
			S_PRIM_REQ: begin
				lds_rd_en <= 1'b1;
				lds_rd_addr <= prim_addr_calc;
				st <= S_PRIM_WAIT;
			end
			S_PRIM_WAIT: begin
				lds_rd_en <= 1'b0;
				st <= S_PRIM_WAIT2;
			end
			S_PRIM_WAIT2: begin
				st <= 4'd9; /* capture lds_rd_data into lds_rd_d_a_r/b_r */
			end
			4'd9: begin
				st <= S_PRIM_LATCH;
			end
			S_PRIM_LATCH: begin
				if (lds_rd_d_b_r[31]) begin
					if (prim_is_last_r)
						st <= S_DRAIN_WAIT;
					else
						st <= S_PRIM_REQ;
				end else begin
					st <= S_VERT_REQ;
				end
			end
			S_VERT_REQ: begin
				lds_rd_en <= 1'b1;
				lds_rd_addr <= vert_word_addr;
				if (req_w == 5'd20)
					st <= S_VERT_WAIT;
			end
			S_VERT_WAIT: begin
				lds_rd_en <= 1'b0;
				if (cap_w == 5'd21)
					st <= S_SKID_WAIT;
			end
			S_SKID_WAIT: begin
				if (skid_push_ready) begin
					if (prim_is_last_r)
						st <= S_DRAIN_WAIT;
					else
						st <= S_PRIM_REQ;
				end
			end
			S_DRAIN_WAIT: begin
				if (skid_empty) begin
					done <= 1'b1;
					st <= S_IDLE;
				end
			end
			default: st <= S_IDLE;
			endcase

			if (kick_en0a)
				mesh_id_reg <= kick_mesh_id;
			if (kick_en0b)
				prim_count_reg <= kick_prim_count;

			if (kick_en1a) begin
				cur_prim_idx <= 8'd0;
				prim_is_last_r <= (kick_prim_count == 8'd1);
			end else if ((st == S_PRIM_LATCH && lds_rd_d_b_r[31] && !prim_is_last_r) ||
			             (st == S_SKID_WAIT && skid_push_ready && !prim_is_last_r)) begin
				cur_prim_idx <= next_prim_idx;
				prim_is_last_r <= (next_prim_p1 == prim_count_reg);
			end
			if (kick_en1b)
				base_prim <= kick_prim_base;

			if (kick_en2a)
				base_pos <= kick_pos_base;
			if (kick_en2b)
				base_var <= kick_var_base;

			if (prim_latch_en0a)
				v0_idx <= lds_rd_d_b_r[7:0];
			if (prim_latch_en0b)
				v1_idx <= lds_rd_d_b_r[15:8];
			if (prim_latch_en1a)
				v2_idx <= lds_rd_d_b_r[23:16];

			skid_push_valid <= 1'b0;
			lds_rd_en_d1 <= lds_rd_en && (st == S_VERT_REQ || st == S_VERT_WAIT);
			lds_rd_en_d2 <= lds_rd_en_d1;

			if (prim_latch_en1b)
				prim_flags <= lds_rd_d_b_r[31:24];

			if (pl_v_ce0) begin
				req_w <= 5'd0;
				req_comp_r <= 2'd0;
			end else if (vert_r_ce0) begin
				req_w <= next_req_w;
				req_comp_r <= next_comp_off;
			end
			if (pl_v_ce1)
				req_v_r <= lds_rd_d_b_r[7:0];
			else if (vert_r_ce1)
				req_v_r <= (next_req_vsel == 2'd0) ? v0_idx : (next_req_vsel == 2'd1) ? v1_idx : v2_idx;
			if (pl_v_ce2a)
				req_base_r[4:0] <= base_pos[4:0];
			else if (vert_r_ce2)
				req_base_r[4:0] <= next_req_is_var_lo ? base_var[4:0] : base_pos[4:0];
			if (pl_v_ce2b)
				req_base_r[AW-1:5] <= base_pos[AW-1:5];
			else if (vert_r_ce2)
				req_base_r[AW-1:5] <= next_req_is_var_hi ? base_var[AW-1:5] : base_pos[AW-1:5];
			if (pl_cap_ce)
				cap_w <= 5'd0;
			else if (lds_cap_dv)
				cap_w <= next_cap_w;

			if (st == S_SKID_WAIT && skid_push_ready) begin
				skid_push_valid <= 1'b1;
				skid_push_last <= prim_is_last_r;
			end
		end
	end

	/* ----------------------------------------------------------------
	 * 2-Stage Skid Buffer (Full wire-speed output & backpressure)
	 * ---------------------------------------------------------------- */
	wire [701:0] s0_tri;
	reg s0_last;
	reg s0_valid;

	wire [701:0] s1_tri;
	reg s1_last;
	reg s1_valid;

	wire w_mesh_ready = mesh_ready;
	wire [10:0] m_rdy;
	wire [10:0] push_v_d;
	wire push_v_d_raw = (st == S_SKID_WAIT) && skid_push_ready;
	wire [3:0] push_v_g = {4{push_v_d_raw}} & en_post_mesh0[15:12];
	genvar gbf;
	generate
		for (gbf = 0; gbf < 11; gbf = gbf + 1) begin : g_skid_buf

			assign m_rdy[gbf] = mesh_ready && en_post_mesh1[gbf];
			assign push_v_d[gbf] = push_v_g[gbf / 3] && en_post_mesh5[gbf];

		end
	endgenerate
	assign skid_push_ready = !s0_valid || w_mesh_ready;
	assign skid_empty = !s0_valid && !s1_valid;

	assign mesh_valid = s1_valid;
	assign mesh_tri = s1_tri;
	assign mesh_last = s1_last;
	assign mesh_id = mesh_id_reg;

	genvar gsl;
	generate
		for (gsl = 0; gsl < 44; gsl = gsl + 1) begin : g_skid_sl
			localparam SL_B = gsl * 16;
			localparam SL_W = (SL_B + 16 <= 702) ? 16 : (702 - SL_B);
			localparam LO_W = (SL_W > 8) ? 8 : SL_W;
			localparam HI_W = (SL_W > 8) ? (SL_W - 8) : 0;
			wire sl_mrdy_lo = m_rdy[gsl / 4] && en_post_mesh2[gsl % 8];
			wire sl_mrdy_hi = m_rdy[gsl / 4] && en_post_mesh2[8 + (gsl % 8)];
			wire sl_push_d_lo = push_v_d[gsl / 4] && en_post_mesh3[gsl % 8];
			wire sl_push_d_hi = push_v_d[gsl / 4] && en_post_mesh3[8 + (gsl % 8)];
			reg s0_v_sl_lo, s1_v_sl_lo, push_v_sl_lo, push_v_sl_lo_b;
			reg s0_v_sl_hi, s1_v_sl_hi, push_v_sl_hi, push_v_sl_hi_b;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					s0_v_sl_lo   <= 1'b0; s1_v_sl_lo   <= 1'b0; push_v_sl_lo <= 1'b0; push_v_sl_lo_b <= 1'b0;
					s0_v_sl_hi   <= 1'b0; s1_v_sl_hi   <= 1'b0; push_v_sl_hi <= 1'b0; push_v_sl_hi_b <= 1'b0;
				end else begin
					push_v_sl_lo   <= sl_push_d_lo;
					push_v_sl_lo_b <= sl_push_d_lo;
					push_v_sl_hi   <= sl_push_d_hi;
					push_v_sl_hi_b <= sl_push_d_hi;
					if (sl_mrdy_lo && s1_v_sl_lo) begin
						if (s0_v_sl_lo) begin
							s1_v_sl_lo <= 1'b1;
							s0_v_sl_lo <= 1'b0;
						end else
							s1_v_sl_lo <= 1'b0;
					end
					if (push_v_sl_lo) begin
						if (!s1_v_sl_lo || (sl_mrdy_lo && s1_v_sl_lo && !s0_v_sl_lo))
							s1_v_sl_lo <= 1'b1;
						else
							s0_v_sl_lo <= 1'b1;
					end
					if (sl_mrdy_hi && s1_v_sl_hi) begin
						if (s0_v_sl_hi) begin
							s1_v_sl_hi <= 1'b1;
							s0_v_sl_hi <= 1'b0;
						end else
							s1_v_sl_hi <= 1'b0;
					end
					if (push_v_sl_hi) begin
						if (!s1_v_sl_hi || (sl_mrdy_hi && s1_v_sl_hi && !s0_v_sl_hi))
							s1_v_sl_hi <= 1'b1;
						else
							s0_v_sl_hi <= 1'b1;
					end
				end
			end
			wire s0_we_lo = push_v_sl_lo && s1_v_sl_lo && !(sl_mrdy_lo && !s0_v_sl_lo);
			wire s1_we_lo = (sl_mrdy_lo && s1_v_sl_lo && s0_v_sl_lo) ||
				(push_v_sl_lo && (!s1_v_sl_lo || (sl_mrdy_lo && s1_v_sl_lo && !s0_v_sl_lo)));
			wire s1_from_s0_lo = !push_v_sl_lo_b;
			(* shreg_extract = "no" *) reg [LO_W-1:0] s0_sl_lo, s1_sl_lo;
			always @(posedge clk) begin
				if (s0_we_lo)
					s0_sl_lo <= skid_push_data[SL_B +: LO_W];
				if (s1_we_lo)
					s1_sl_lo <= s1_from_s0_lo ? s0_sl_lo : skid_push_data[SL_B +: LO_W];
			end
			assign s0_tri[SL_B +: LO_W] = s0_sl_lo;
			assign s1_tri[SL_B +: LO_W] = s1_sl_lo;
			if (HI_W > 0) begin : g_skid_hi
				wire s0_we_hi = push_v_sl_hi && s1_v_sl_hi && !(sl_mrdy_hi && !s0_v_sl_hi);
				wire s1_we_hi = (sl_mrdy_hi && s1_v_sl_hi && s0_v_sl_hi) ||
					(push_v_sl_hi && (!s1_v_sl_hi || (sl_mrdy_hi && s1_v_sl_hi && !s0_v_sl_hi)));
				wire s1_from_s0_hi = !push_v_sl_hi_b;
				(* shreg_extract = "no" *) reg [HI_W-1:0] s0_sl_hi, s1_sl_hi;
				always @(posedge clk) begin
					if (s0_we_hi)
						s0_sl_hi <= skid_push_data[SL_B + 8 +: HI_W];
					if (s1_we_hi)
						s1_sl_hi <= s1_from_s0_hi ? s0_sl_hi : skid_push_data[SL_B + 8 +: HI_W];
				end
				assign s0_tri[SL_B + 8 +: HI_W] = s0_sl_hi;
				assign s1_tri[SL_B + 8 +: HI_W] = s1_sl_hi;
			end
		end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			s0_valid <= 1'b0;
			s0_last <= 1'b0;
			s1_valid <= 1'b0;
			s1_last <= 1'b0;
		end else begin
			/* Stage 1 drain / advance */
			if (w_mesh_ready && s1_valid) begin
				if (s0_valid) begin
					s1_last <= s0_last;
					s1_valid <= 1'b1;
					s0_valid <= 1'b0;
				end else begin
					s1_valid <= 1'b0;
				end
			end

			/* Stage 0 / Stage 1 load */
			if (skid_push_valid) begin
				if (!s1_valid || (w_mesh_ready && s1_valid && !s0_valid)) begin
					s1_last <= skid_push_last;
					s1_valid <= 1'b1;
				end else begin
					s0_last <= skid_push_last;
					s0_valid <= 1'b1;
				end
			end
		end
	end

	wire unused_ok = &{1'b0, kick_vert_count, prim_flags[7:4], co_prim, co_prim_p1, co_req_w, co_cap_w, co_paddr, co_bpv, co_vwa,
		v_scaled_10};
endmodule

`default_nettype wire
