/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_cpoly: the clipping polygon of one primitive: a buffer of up to
 * 10 vertices of 7 fp32 words {x, y, z, w, w0, w1, w2} (clip-space
 * position and the weights of the original vertices) and the cut of the
 * polygon, or of a line segment, by one plane at a time (Sutherland-Hodgman).
 *
 * 7-Series LUTRAM-optimized implementation: stores both 10-vertex halves in a
 * single 32x224 1W2R distributed RAM (RAM32M) and the 10 distance words in a
 * 16x32 1W2R distributed RAM, eliminating ~11k LUTs and ~5k FFs of discrete
 * FF arrays, 10:1 one-hot mux trees, and replicated fanout registers.
 * See spec/gpu/rx/atg_rx_cpoly.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_cpoly (
	input wire clk,
	input wire rst_n,
	input wire [127:0] vp,	/* x scale, y scale, x offset, y offset */
	input wire ld_we,
	input wire [3:0] ld_idx,
	input wire [223:0] ld_data,
	input wire [3:0] ld_n,
	input wire ld_line,
	input wire cmd_valid,
	output wire cmd_ready,
	input wire [2:0] cmd_plane,
	input wire cmd_first,
	output reg done,
	output reg [3:0] n_out,
	input wire [3:0] rd_idx,
	output reg [223:0] rd_data
);
	localparam [31:0] EPS   = 32'h37800000;	/* 2^-16 */
	localparam [31:0] GUARD = 32'h467FFC00;	/* 16383.0 */

	localparam [2:0] S_IDLE = 3'd0, S_DOP = 3'd1, S_DW = 3'd2, S_DEC = 3'd3,
		S_CUT = 3'd4, S_IOP = 3'd5, S_IW = 3'd6, S_DFETCH = 3'd7;
	reg [2:0] st;
	wire rst_sync = !rst_n;

	/* Two 10-vertex polygon halves in a single 32x224 1W2R distributed RAM (RAM32M). */
	(* ram_style = "distributed" *) reg [223:0] pb [0:31];
	/* 10 distance words in a 16x32 1W2R distributed RAM (RAM32M). */
	(* ram_style = "distributed" *) reg [31:0] dd [0:15];

	reg [127:0] r_vd;	/* registered vertex {x, y, z, w} for S_DOP */
	reg [223:0] r_va, r_vb;	/* edge endpoints for intersection */
	reg [223:0] r_pbp;	/* staged output vertex written to !half */
	reg half;		/* active polygon half */
	reg [3:0] n;		/* vertex count */
	reg line;
	reg r_cut_end;
	reg [2:0] plane;
	reg [3:0] i;		/* DIST: vertex index */
	reg [2:0] ph;		/* operation phase */
	reg r_d_last;

	reg [31:0] t0, t1;
	reg [3:0] k, m;		/* CUT: edge index, output vertex count */
	reg [3:0] pi, qi;	/* CUT: current vertex and successor */
	reg [1:0] cdone;	/* CUT: 1 = copy pi, 3 = write intersection */
	reg [9:0] r_ins;
	reg [9:0] r_ins_succ;
	reg r_ins_pi, r_ins_qi;
	reg [3:0] r_nm1;
	reg dec_step;
	reg [3:0] r_jsel;
	reg r_all_in, r_none_in;
	reg iop_rdy;
	reg [3:0] ia, ib;	/* edge inside and outside vertices */
	reg [2:0] c;		/* ISECT: word index 0..6 */
	reg [191:0] xi;		/* intersection words 0..5 */

	/* Inside: dist >= 0, -0 and denormals included, NaN outside. */
	function cin;
		input [31:0] d;
		cin = !(d[30:23] == 8'hFF && d[22:0] != 23'd0) && !(d[31] && d[30:23] != 8'd0);
	endfunction

	/* n - 1 and +1 increments */
	wire [3:0] nm1;
	wire nm1_bo_unused, c1_co_unused;
	am_sub #(.W(4)) u_nm1 (.a(n), .b(4'd0), .bi(1'b1), .d(nm1), .bo(nm1_bo_unused));
	wire [2:0] c1;
	am_add #(.W(3)) u_c1  (.a(c), .b(3'd0), .ci(1'b1), .s(c1),  .co(c1_co_unused));

	wire [3:0] i1  = {i[3] ^ (&i[2:0]), i[2] ^ (&i[1:0]), i[1] ^ i[0], ~i[0]};
	wire [3:0] m1  = {m[3] ^ (&m[2:0]), m[2] ^ (&m[1:0]), m[1] ^ m[0], ~m[0]};
	wire [3:0] k1  = {k[3] ^ (&k[2:0]), k[2] ^ (&k[1:0]), k[1] ^ k[0], ~k[0]};
	wire [2:0] ph1 = {ph[2] ^ (&ph[1:0]), ph[1] ^ ph[0], ~ph[0]};
	wire [3:0] j1  = {r_jsel[3] ^ (&r_jsel[2:0]), r_jsel[2] ^ (&r_jsel[1:0]), r_jsel[1] ^ r_jsel[0], ~r_jsel[0]};
	wire [3:0] qi1 = {qi[3] ^ (&qi[2:0]), qi[2] ^ (&qi[1:0]), qi[1] ^ qi[0], ~qi[0]};
	wire [3:0] q_init  = (r_jsel == r_nm1) ? 4'd0 : j1;
	wire [3:0] next_qi = (qi == r_nm1)     ? 4'd0 : qi1;

	/* all_in / none_in and first inside vertex after an outside one */
	wire [9:0] v_out_in, v_in_in, jsel_cand, ins_succ_w;
	wire [15:0] ins16 = {6'd0, r_ins};
	wire [9:0] prv = {r_ins[8:0], ins16[r_nm1]};
	genvar gi_v;
	generate
		for (gi_v = 0; gi_v < 10; gi_v = gi_v + 1) begin : g_vchk
			localparam integer SUCC_V = (gi_v + 1) % 10;
			assign v_out_in[gi_v]   = (gi_v[3:0] < n) && !r_ins[gi_v];
			assign v_in_in[gi_v]    = (gi_v[3:0] < n) &&  r_ins[gi_v];
			assign jsel_cand[gi_v]  = (gi_v[3:0] < n) &&  r_ins[gi_v] && !prv[gi_v];
			assign ins_succ_w[gi_v] = (r_nm1 == gi_v[3:0]) ? r_ins[0] : r_ins[SUCC_V];
		end
	endgenerate
	wire all_in  = (v_out_in == 10'd0);
	wire none_in = (v_in_in  == 10'd0);
	wire [3:0] jsel =
		jsel_cand[9] ? 4'd9 : jsel_cand[8] ? 4'd8 :
		jsel_cand[7] ? 4'd7 : jsel_cand[6] ? 4'd6 :
		jsel_cand[5] ? 4'd5 : jsel_cand[4] ? 4'd4 :
		jsel_cand[3] ? 4'd3 : jsel_cand[2] ? 4'd2 :
		jsel_cand[1] ? 4'd1 : 4'd0;

	wire [15:0] ins_succ16 = {6'd0, r_ins_succ};
	wire ins_cur_jsel  = ins16[r_jsel];
	wire ins_cur_pi    = ins16[pi];
	wire ins_cur_qi    = ins16[qi];
	wire ins_succ_jsel = ins_succ16[r_jsel];
	wire ins_succ_qi   = ins_succ16[qi];
	wire xing = (r_ins_pi != r_ins_qi) && (!line || k == 4'd0);

	/* Polygon buffer 1W2R distributed RAM access */
	wire pb_we_ld  = (st == S_IDLE) && ld_we;
	wire pb_we_cut = (st == S_CUT)  && cdone[0];
	wire pb_we     = pb_we_ld || pb_we_cut;
	wire [4:0] pb_waddr = pb_we_ld ? {half, ld_idx} : {!half, m};
	wire [223:0] pb_wdata = pb_we_ld ? ld_data : r_pbp;
	always @(posedge clk) begin
		if (pb_we)
			pb[pb_waddr] <= pb_wdata;
	end

	reg [3:0] pb_idx_a;
	always @(*) begin
		case (st)
		S_DFETCH: pb_idx_a = i;
		S_CUT:    pb_idx_a = pi;
		S_IOP:    pb_idx_a = ia;
		default:  pb_idx_a = rd_idx;
		endcase
	end
	wire [223:0] pb_rdata_a = pb[{half, pb_idx_a}];
	wire [223:0] pb_rdata_b = pb[{half, ib}];

	/* Distance 1W2R distributed RAM reads */
	wire [31:0] d_a = dd[ia];
	wire [31:0] d_b = dd[ib];

	/* FP operation selection */
	wire gy = (plane == 3'd5) || (plane == 3'd6);
	wire [31:0] g_c  = gy ? r_vd[63:32]  : r_vd[31:0];
	wire [31:0] g_sc = gy ? vp[63:32]    : vp[31:0];
	wire [31:0] g_of = gy ? vp[127:96]   : vp[95:64];

	reg [31:0] a_c, b_c;
	always @(*) begin
		case (c)
		3'd0: begin a_c = r_va[31:0];    b_c = r_vb[31:0];    end
		3'd1: begin a_c = r_va[63:32];   b_c = r_vb[63:32];   end
		3'd2: begin a_c = r_va[95:64];   b_c = r_vb[95:64];   end
		3'd3: begin a_c = r_va[127:96];  b_c = r_vb[127:96];  end
		3'd4: begin a_c = r_va[159:128]; b_c = r_vb[159:128]; end
		3'd5: begin a_c = r_va[191:160]; b_c = r_vb[191:160]; end
		default: begin a_c = r_va[223:192]; b_c = r_vb[223:192]; end
		endcase
	end

	reg [1:0] op;	/* 0 fadd, 1 fmul, 2 fdiv */
	reg op_sub;
	reg [31:0] op_a, op_b;
	always @(*) begin
		op = 2'd0;
		op_sub = 1'b0;
		op_a = 32'd0;
		op_b = 32'd0;
		if (st == S_DOP) begin
			case (plane)
			3'd0: begin
				op_sub = 1'b1;
				op_a = r_vd[127:96];
				op_b = EPS;
			end
			3'd2: begin
				op_sub = 1'b1;
				op_a = r_vd[127:96];
				op_b = r_vd[95:64];
			end
			default: begin
				case (ph)
				3'd0: begin op = 2'd1; op_a = g_of;  op_b = r_vd[127:96]; end
				3'd1: begin op = 2'd1; op_a = g_sc;  op_b = g_c;          end
				3'd2: begin op = 2'd0; op_a = t0;    op_b = t1;           end
				3'd3: begin op = 2'd1; op_a = GUARD; op_b = r_vd[127:96]; end
				default: begin
					op = 2'd0;
					op_sub = (plane == 3'd3 || plane == 3'd5);
					op_a = t1;
					op_b = t0;
				end
				endcase
			end
			endcase
		end else begin
			case (ph)
			3'd0: begin op = 2'd0; op_sub = 1'b1; op_a = d_a; op_b = d_b; end
			3'd1: begin op = 2'd2; op_sub = 1'b0; op_a = d_a; op_b = t0;  end
			3'd2: begin op = 2'd0; op_sub = 1'b1; op_a = b_c; op_b = a_c; end
			3'd3: begin op = 2'd1; op_sub = 1'b0; op_a = t0;  op_b = t1;  end
			default: begin op = 2'd0; op_sub = 1'b0; op_a = a_c; op_b = t0; end
			endcase
		end
	end

	wire fa_o, fm_o, fd_o, fd_busy;
	wire [31:0] fa_r, fm_r, fd_r;
	reg r_fa_v, r_fm_v, r_fd_v;
	reg [31:0] r_op_a, r_op_b;
	reg r_op_sub;

	atg_rx_fadd #(.LAT(4)) fadd (.clk(clk), .rst_n(rst_n), .i_valid(r_fa_v), .i_a(r_op_a),
		.i_b(r_op_b), .i_sub(r_op_sub), .o_valid(fa_o), .o_r(fa_r));
	atg_rx_fmul #(.LAT(4)) fmul (.clk(clk), .rst_n(rst_n), .i_valid(r_fm_v), .i_a(r_op_a),
		.i_b(r_op_b), .o_valid(fm_o), .o_r(fm_r));
	atg_rx_fdiv fdiv (.clk(clk), .rst_n(rst_n), .i_start(r_fd_v), .i_a(r_op_a),
		.i_b(r_op_b), .busy(fd_busy), .o_done(fd_o), .o_r(fd_r));

	wire res_v = fa_o || fm_o || fd_o;
	wire [31:0] res = fa_o ? fa_r : (fm_o ? fm_r : fd_r);
	wire [223:0] iw_full_w = {res, xi};

	/* The last operation of a distance: planes 0 and 2 have one, 3-6 five */
	wire d_last = (plane == 3'd0) || (plane == 3'd2) || (ph == 3'd4);
	assign cmd_ready = (st == S_IDLE);

	wire op_we  = ((st == S_DOP) && (plane != 3'd1)) || ((st == S_IOP) && iop_rdy);
	wire t0_we  = res_v && (((st == S_DW) && !r_d_last && (ph == 3'd0 || ph == 3'd2)) ||
	                        ((st == S_IW) && (ph == 3'd0 || ph == 3'd2 || ph == 3'd3)));
	wire t1_we  = res_v && (((st == S_DW) && !r_d_last && !(ph == 3'd0 || ph == 3'd2)) ||
	                        ((st == S_IW) && (ph == 3'd1)));
	wire dd_dop = (st == S_DOP) && (plane == 3'd1);
	wire dd_dw  = (st == S_DW)  && r_d_last && res_v;
	wire dd_we  = dd_dop || dd_dw;
	wire [31:0] dd_wdata = dd_dop ? r_vd[95:64] : res;
	wire ins_wdata = dd_dop ? cin(r_vd[95:64]) : cin(fa_r);

	wire vab_we = (st == S_IOP) && iop_rdy && (ph == 3'd0);
	wire pbp_cut_we = (st == S_CUT) && !r_cut_end && (cdone == 2'd0) && r_ins_pi;
	wire pbp_iw_we  = (st == S_IW)  && (ph == 3'd4) && (c == 3'd6) && res_v;

	always @(posedge clk) begin
		rd_data <= pb_rdata_a;
		if (st == S_DFETCH)
			r_vd <= pb_rdata_a[127:0];
		if (dd_we)
			dd[i] <= dd_wdata;
		if (vab_we) begin
			r_va <= pb_rdata_a;
			r_vb <= pb_rdata_b;
		end
		if (pbp_iw_we)
			r_pbp <= iw_full_w;
		else if (pbp_cut_we)
			r_pbp <= pb_rdata_a;
		if ((st == S_IW) && (ph == 3'd4) && res_v) begin
			case (c)
			3'd0: xi[31:0]    <= res;
			3'd1: xi[63:32]   <= res;
			3'd2: xi[95:64]   <= res;
			3'd3: xi[127:96]  <= res;
			3'd4: xi[159:128] <= res;
			3'd5: xi[191:160] <= res;
			default: ;
			endcase
		end
		if (op_we) begin
			r_op_a   <= op_a;
			r_op_b   <= op_b;
			r_op_sub <= op_sub;
		end
		if (t0_we)
			t0 <= res;
		if (t1_we)
			t1 <= res;
		r_nm1      <= nm1;
		r_ins_succ <= ins_succ_w;
		r_ins_pi   <= (st == S_DEC) ? ins_cur_jsel  : ((st == S_CUT) ? (cdone[1] ? r_ins_qi    : r_ins_pi) : ins_cur_pi);
		r_ins_qi   <= (st == S_DEC) ? ins_succ_jsel : ((st == S_CUT) ? (cdone[1] ? ins_succ_qi : r_ins_qi) : ins_cur_qi);
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			st        <= S_IDLE;
			half      <= 1'b0;
			n         <= 4'd0;
			line      <= 1'b0;
			r_cut_end <= 1'b0;
			n_out     <= 4'd0;
			pi        <= 4'd0;
			qi        <= 4'd0;
			ph        <= 3'd0;
			i         <= 4'd0;
			k         <= 4'd0;
			m         <= 4'd0;
			c         <= 3'd0;
			plane     <= 3'd0;
			cdone     <= 2'd0;
			dec_step  <= 1'b0;
			r_jsel    <= 4'd0;
			r_all_in  <= 1'b0;
			r_none_in <= 1'b0;
			r_d_last  <= 1'b0;
			iop_rdy   <= 1'b0;
			ia        <= 4'd0;
			ib        <= 4'd0;
			r_ins     <= 10'd0;
			done      <= 1'b0;
			r_fa_v    <= 1'b0;
			r_fm_v    <= 1'b0;
			r_fd_v    <= 1'b0;
		end else begin
			done   <= 1'b0;
			r_fa_v <= 1'b0;
			r_fm_v <= 1'b0;
			r_fd_v <= 1'b0;
			if (dd_we && i < 4'd10)
				r_ins[i] <= ins_wdata;

			case (st)
			S_IDLE: begin
				if (cmd_valid) begin
					i <= 4'd0;
					ph <= 3'd0;
					plane <= cmd_plane;
					if (cmd_first) begin
						n <= ld_n;
						line <= ld_line;
					end
					st <= S_DFETCH;
				end
			end
			S_DFETCH: begin
				st <= S_DOP;
			end
			S_DOP: begin
				r_d_last <= d_last;
				if (plane == 3'd1) begin
					i <= i1;
					dec_step <= 1'b0;
					st <= (i == r_nm1) ? S_DEC : S_DFETCH;
				end else begin
					r_fa_v <= (op == 2'd0);
					r_fm_v <= (op == 2'd1);
					r_fd_v <= (op == 2'd2);
					st <= S_DW;
				end
			end
			S_DW: begin
				if (res_v) begin
					if (r_d_last) begin
						ph <= 3'd0;
						i <= i1;
						dec_step <= 1'b0;
						st <= (i == r_nm1) ? S_DEC : S_DFETCH;
					end else begin
						ph <= ph1;
						st <= S_DOP;
					end
				end
			end
			S_DEC: begin
				if (!dec_step) begin
					r_jsel    <= line ? 4'd0 : jsel;
					r_all_in  <= all_in;
					r_none_in <= none_in;
					dec_step  <= 1'b1;
				end else begin
					dec_step <= 1'b0;
					if (r_all_in || r_none_in) begin
						done  <= 1'b1;
						n_out <= r_none_in ? 4'd0 : n;
						if (r_none_in)
							n <= 4'd0;
						st <= S_IDLE;
					end else begin
						pi <= r_jsel;
						qi <= q_init;
						k  <= 4'd0;
						m  <= 4'd0;
						cdone <= 2'd0;
						r_cut_end <= 1'b0;
						st <= S_CUT;
					end
				end
			end
			S_CUT: begin
				if (cdone[0]) begin
					m <= m1;
					if (cdone[1]) begin
						k <= k1;
						pi <= qi;
						qi <= next_qi;
						cdone <= 2'd0;
						r_cut_end <= line ? (k == 4'd1) : (k == r_nm1);
					end else begin
						cdone <= 2'd2;
					end
				end else if (r_cut_end) begin
					half  <= !half;
					n     <= m;
					n_out <= m;
					done  <= 1'b1;
					st    <= S_IDLE;
				end else if (cdone == 2'd0) begin
					cdone <= r_ins_pi ? 2'd1 : 2'd2;
				end else if (xing) begin
					ia <= r_ins_pi ? pi : qi;
					ib <= r_ins_pi ? qi : pi;
					ph <= 3'd0;
					c  <= 3'd0;
					iop_rdy <= 1'b0;
					st <= S_IOP;
				end else begin
					k <= k1;
					pi <= qi;
					qi <= next_qi;
					cdone <= 2'd0;
					r_cut_end <= line ? (k == 4'd1) : (k == r_nm1);
				end
			end
			S_IOP: begin
				if (!iop_rdy) begin
					iop_rdy <= 1'b1;
				end else begin
					r_fa_v <= (op == 2'd0);
					r_fm_v <= (op == 2'd1);
					r_fd_v <= (op == 2'd2);
					st <= S_IW;
				end
			end
			default: begin	/* S_IW */
				if (res_v) begin
					st <= S_IOP;
					ph <= (ph == 3'd4) ? 3'd2 : ph1;
					if (ph == 3'd4) begin
						c <= c1;
						iop_rdy <= 1'b0;
						if (c == 3'd6) begin
							cdone <= 2'd3;
							st <= S_CUT;
						end
					end
				end
			end
			endcase
		end
	end

	wire unused_ok = &{1'b0, fd_busy, nm1_bo_unused, c1_co_unused, ins16[15:10], ins_succ16[15:10]};
endmodule

`default_nettype wire
