/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_frag_lockstep_tb: verifies atg_rx_frag warp register sets, primitive
 * table COPY writes, launch order, backpressure (FIFO and result RAM full),
 * COPY/WR overlap, and 1x / 2x MSAA / 4x MSAA / centroid / sample-shading /
 * Early-DS modes on both ENABLE_MSAA=0 and ENABLE_MSAA=1 instances.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_frag_lockstep_tb;
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg sel = 1'b0; /* 0: ENABLE_MSAA=1, 1: ENABLE_MSAA=0 */
	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	reg t_load = 1'b0;
	reg [767:0] t_tri = 768'd0;
	reg [31:0] t_prim_id = 32'd0;
	reg [31:0] t_layer = 32'd0;
	reg [31:0] t_vp_idx = 32'd0;
	reg fq_valid = 1'b0;
	reg [31:0] fq_xy = 32'd0;
	reg [15:0] fq_scov = 16'd0;
	reg [3:0] fq_ccov = 4'd0;
	reg fq_end = 1'b0;
	reg fl_gnt = 1'b0;
	reg [31:0] pt_rdata = 32'd0;
	reg [15:0] seq = 16'd100;
	reg eds_req_ready = 1'b1;
	reg eds_rsp_valid = 1'b0;
	reg [15:0] eds_rsp_smask = 16'd0;

	wire [1:0] fq_ready_o, busy_o, pt_rd_o, pt_busy_o;
	wire [1:0] fl_req_o, fl_we_o, fl_pw_we_o, fl_go_o, sq_req_o;
	wire [1:0] eds_req_valid_o, eds_req_front_o;
	wire [7:0] pt_idx_o [0:1];
	wire [6:0] pt_word_o [0:1];
	wire [5:0] fl_reg_o [0:1];
	wire [4:0] fl_lane_o [0:1];
	wire [31:0] fl_data_o [0:1], fl_pw_data_o [0:1], fl_mask_o [0:1], eds_req_xy_o [0:1];
	wire [11:0] fl_pw_addr_o [0:1], eds_req_layer_o [0:1];
	wire [95:0] fl_info_o [0:1];
	wire [15:0] eds_req_smask_o [0:1];
	wire [511:0] eds_req_sdepth_o [0:1];

	atg_rx_frag #(.ENABLE_MSAA(1), .ENABLE_EARLY_DS(1)) dut_ms (
		.clk(clk), .rst_n(rst_n),
		.st_we(st_we && !sel), .st_idx(st_idx), .st_wdata(st_wdata), .sess_abort(1'b0),
		.t_load(t_load && !sel), .t_tri(t_tri),
		.t_prim_id(t_prim_id), .t_layer(t_layer), .t_vp_idx(t_vp_idx),
		.fq_valid(fq_valid && !sel), .fq_ready(fq_ready_o[0]),
		.fq_xy(fq_xy), .fq_scov(fq_scov), .fq_ccov(fq_ccov), .fq_end(fq_end),
		.busy(busy_o[0]),
		.pt_rd(pt_rd_o[0]), .pt_idx(pt_idx_o[0]), .pt_word(pt_word_o[0]), .pt_rdata(pt_rdata),
		.pt_busy(pt_busy_o[0]), .c_pt_busy(1'b0),
		.fl_req(fl_req_o[0]), .fl_gnt(fl_gnt && !sel),
		.fl_we(fl_we_o[0]), .fl_reg(fl_reg_o[0]), .fl_lane(fl_lane_o[0]), .fl_data(fl_data_o[0]),
		.fl_pw_we(fl_pw_we_o[0]), .fl_pw_addr(fl_pw_addr_o[0]), .fl_pw_data(fl_pw_data_o[0]),
		.fl_go(fl_go_o[0]), .fl_mask(fl_mask_o[0]), .fl_info(fl_info_o[0]),
		.eds_req_valid(eds_req_valid_o[0]), .eds_req_ready(eds_req_ready && !sel),
		.eds_req_xy(eds_req_xy_o[0]), .eds_req_smask(eds_req_smask_o[0]),
		.eds_req_sdepth(eds_req_sdepth_o[0]), .eds_req_front(eds_req_front_o[0]),
		.eds_req_layer(eds_req_layer_o[0]),
		.eds_rsp_valid(eds_rsp_valid && !sel), .eds_rsp_smask(eds_rsp_smask),
		.sq_req(sq_req_o[0]), .sq_seq(seq)
	);

	atg_rx_frag #(.ENABLE_MSAA(0), .ENABLE_EARLY_DS(1)) dut_1x (
		.clk(clk), .rst_n(rst_n),
		.st_we(st_we && sel), .st_idx(st_idx), .st_wdata(st_wdata), .sess_abort(1'b0),
		.t_load(t_load && sel), .t_tri(t_tri),
		.t_prim_id(t_prim_id), .t_layer(t_layer), .t_vp_idx(t_vp_idx),
		.fq_valid(fq_valid && sel), .fq_ready(fq_ready_o[1]),
		.fq_xy(fq_xy), .fq_scov(fq_scov), .fq_ccov(fq_ccov), .fq_end(fq_end),
		.busy(busy_o[1]),
		.pt_rd(pt_rd_o[1]), .pt_idx(pt_idx_o[1]), .pt_word(pt_word_o[1]), .pt_rdata(pt_rdata),
		.pt_busy(pt_busy_o[1]), .c_pt_busy(1'b0),
		.fl_req(fl_req_o[1]), .fl_gnt(fl_gnt && sel),
		.fl_we(fl_we_o[1]), .fl_reg(fl_reg_o[1]), .fl_lane(fl_lane_o[1]), .fl_data(fl_data_o[1]),
		.fl_pw_we(fl_pw_we_o[1]), .fl_pw_addr(fl_pw_addr_o[1]), .fl_pw_data(fl_pw_data_o[1]),
		.fl_go(fl_go_o[1]), .fl_mask(fl_mask_o[1]), .fl_info(fl_info_o[1]),
		.eds_req_valid(eds_req_valid_o[1]), .eds_req_ready(eds_req_ready && sel),
		.eds_req_xy(eds_req_xy_o[1]), .eds_req_smask(eds_req_smask_o[1]),
		.eds_req_sdepth(eds_req_sdepth_o[1]), .eds_req_front(eds_req_front_o[1]),
		.eds_req_layer(eds_req_layer_o[1]),
		.eds_rsp_valid(eds_rsp_valid && sel), .eds_rsp_smask(eds_rsp_smask),
		.sq_req(sq_req_o[1]), .sq_seq(seq)
	);

	wire fq_ready = fq_ready_o[sel];
	wire busy = busy_o[sel];
	wire pt_rd = pt_rd_o[sel];
	wire [7:0] pt_idx = pt_idx_o[sel];
	wire [6:0] pt_word = pt_word_o[sel];
	wire pt_busy = pt_busy_o[sel];
	wire fl_req = fl_req_o[sel];
	wire fl_we = fl_we_o[sel];
	wire [5:0] fl_reg = fl_reg_o[sel];
	wire [4:0] fl_lane = fl_lane_o[sel];
	wire [31:0] fl_data = fl_data_o[sel];
	wire fl_pw_we = fl_pw_we_o[sel];
	wire [11:0] fl_pw_addr = fl_pw_addr_o[sel];
	wire [31:0] fl_pw_data = fl_pw_data_o[sel];
	wire fl_go = fl_go_o[sel];
	wire [31:0] fl_mask = fl_mask_o[sel];
	wire [95:0] fl_info = fl_info_o[sel];
	wire eds_req_valid = eds_req_valid_o[sel];
	wire [15:0] eds_req_smask = eds_req_smask_o[sel];
	wire sq_req = sq_req_o[sel];

	/* Reference atg_rx_bary for exact expected register values */
	reg rb_start = 1'b0, rb_dz = 1'b0, rb_ms2 = 1'b0;
	reg [15:0] rb_qx = 16'd0, rb_qy = 16'd0;
	reg [11:0] rb_osel = 12'd0;
	wire rb_busy, rb_done;
	wire [127:0] rb_b0, rb_b1, rb_b2, rb_z, rb_ds;

	atg_rx_bary #(.ENABLE_MSAA(1)) u_ref_bary (
		.clk(clk), .rst_n(rst_n),
		.i_start(rb_start), .i_dz(rb_dz), .i_ms2(rb_ms2),
		.i_pl(t_tri[735:352]), .i_qx(rb_qx), .i_qy(rb_qy),
		.i_bx0(t_tri[303:288]), .i_by0(t_tri[319:304]), .i_osel(rb_osel),
		.busy(rb_busy), .o_done(rb_done),
		.o_b0(rb_b0), .o_b1(rb_b1), .o_b2(rb_b2), .o_z(rb_z), .o_ds(rb_ds),
		.i_ext_fa_v(1'b0), .i_ext_fa_a(32'd0), .i_ext_fa_b(32'd0),
		.o_ext_fa_v(), .o_ext_fa_r()
	);

	/* PT model (3-cycle read latency) */
	reg [31:0] pt_p1, pt_p2;
	always @(posedge clk) begin
		pt_p1 <= {pt_idx, 1'b0, pt_word, 16'hBEEF};
		pt_p2 <= pt_p1;
		pt_rdata <= pt_p2;
	end

	/* Capture arrays for up to 16 warps per test case */
	localparam MAXW = 16;
	localparam MAXPW = 128;
	reg [31:0] cap_reg [0:MAXW*32*10-1];
	reg [9:0]  cap_set [0:MAXW*32-1];
	reg [31:0] cap_mask [0:MAXW-1];
	reg [95:0] cap_info [0:MAXW-1];
	reg [11:0] cap_pwa [0:MAXW*MAXPW-1];
	reg [31:0] cap_pwd [0:MAXW*MAXPW-1];
	integer cap_npw [0:MAXW-1];
	integer cap_nw;
	integer overlap_cycles;
	integer backpressure_cycles;
	integer errors = 0;

	/* Grant and Early-DS responder */
	integer gdelay_cfg = 0;
	integer gwait = 0;
	reg granted = 1'b0;
	integer eds_mode = 0; /* 0: pass all, 1: reject odd quads, mask half on even */
	integer eds_seen = 0;
	reg eds_pend = 1'b0;
	reg [15:0] eds_rsp_hold = 16'd0;

	always @(posedge clk) begin
		fl_gnt <= 1'b0;
		eds_rsp_valid <= 1'b0;
		if (!rst_n) begin
			granted <= 1'b0;
			gwait <= 0;
			eds_pend <= 1'b0;
		end else begin
			if (fl_req && !fl_gnt && !granted) begin
				if (gwait >= gdelay_cfg) begin
					fl_gnt <= 1'b1;
					granted <= 1'b1;
					gwait <= 0;
				end else begin
					gwait <= gwait + 1;
				end
			end
			if (fl_go)
				granted <= 1'b0;
			if (sq_req)
				seq <= seq + 16'd1;

			if (eds_req_valid && eds_req_ready && !eds_pend) begin
				eds_pend <= 1'b1;
				if (eds_mode == 1) begin
					if (eds_seen[0])
						eds_rsp_hold <= 16'd0;
					else
						eds_rsp_hold <= eds_req_smask & 16'h5555;
				end else begin
					eds_rsp_hold <= eds_req_smask;
				end
				eds_seen <= eds_seen + 1;
			end else if (eds_pend) begin
				eds_pend <= 1'b0;
				eds_rsp_valid <= 1'b1;
				eds_rsp_smask <= eds_rsp_hold;
			end
		end
	end

	/* Output monitor */
	always @(posedge clk) begin
		#1;
		if (rst_n) begin
			if (pt_rd && !pt_busy) begin
				$display("FAIL atg_rx_frag_lockstep: pt_rd asserted while pt_busy=0");
				errors = errors + 1;
			end
			if (fl_we && fl_pw_we)
				overlap_cycles = overlap_cycles + 1;
			if (fq_valid && !fq_ready)
				backpressure_cycles = backpressure_cycles + 1;
			if (fl_we) begin
				if (!granted) begin
					$display("FAIL atg_rx_frag_lockstep: fl_we without grant");
					errors = errors + 1;
				end
				if (cap_nw < MAXW && fl_reg < 6'd10) begin
					if (cap_set[cap_nw * 32 + fl_lane][fl_reg]) begin
						$display("FAIL atg_rx_frag_lockstep: duplicate write warp=%0d lane=%0d reg=%0d",
							cap_nw, fl_lane, fl_reg);
						errors = errors + 1;
					end
					cap_set[cap_nw * 32 + fl_lane][fl_reg] = 1'b1;
					cap_reg[(cap_nw * 32 + fl_lane) * 10 + fl_reg] = fl_data;
				end else begin
					$display("FAIL atg_rx_frag_lockstep: out-of-range fl_we warp=%0d reg=%0d", cap_nw, fl_reg);
					errors = errors + 1;
				end
			end
			if (fl_pw_we) begin
				if (!granted) begin
					$display("FAIL atg_rx_frag_lockstep: fl_pw_we without grant");
					errors = errors + 1;
				end
				if (cap_nw < MAXW && cap_npw[cap_nw] < MAXPW) begin
					cap_pwa[cap_nw * MAXPW + cap_npw[cap_nw]] = fl_pw_addr;
					cap_pwd[cap_nw * MAXPW + cap_npw[cap_nw]] = fl_pw_data;
					cap_npw[cap_nw] = cap_npw[cap_nw] + 1;
				end else begin
					$display("FAIL atg_rx_frag_lockstep: table write overflow");
					errors = errors + 1;
				end
			end
			if (fl_go) begin
				if (cap_nw < MAXW) begin
					cap_mask[cap_nw] = fl_mask;
					cap_info[cap_nw] = fl_info;
					cap_nw = cap_nw + 1;
				end else begin
					$display("FAIL atg_rx_frag_lockstep: warp overflow");
					errors = errors + 1;
				end
			end
		end
	end

	/* Expected data for one test run */
	reg [31:0] exp_reg [0:MAXW*32*10-1];
	reg [31:0] exp_mask [0:MAXW-1];
	reg [95:0] exp_info [0:MAXW-1];
	reg [127:0] exp_ds;

	function [31:0] clamp_z_fn;
		input [31:0] z;
		input do_clamp;
		reg z_nan, z_gt1;
		begin
			z_nan = (&z[30:23]) && (|z[22:0]);
			z_gt1 = z[30] || ((&z[29:23]) && (|z[22:0]));
			if (!do_clamp) clamp_z_fn = z;
			else if (z[31] || z_nan) clamp_z_fn = 32'd0;
			else if (z_gt1) clamp_z_fn = 32'h3F800000;
			else clamp_z_fn = z;
		end
	endfunction

	function [31:0] coord_fp32;
		input [14:0] coord;
		input [2:0] frac;
		reg [18:0] v;
		integer b, msb;
		reg [7:0] exp_v;
		reg [22:0] mant_v;
		begin
			v = {1'b0, coord, frac};
			if (v == 19'd0) begin
				coord_fp32 = 32'd0;
			end else begin
				msb = 0;
				for (b = 0; b < 19; b = b + 1)
					if (v[b]) msb = b;
				exp_v = 8'd127 + msb[7:0] - 8'd3;
				if (msb <= 23)
					mant_v = v << (23 - msb);
				else
					mant_v = v >> (msb - 23);
				coord_fp32 = {1'b0, exp_v, mant_v};
			end
		end
	endfunction

	function [2:0] osel_x_frac;
		input ss;
		input [2:0] os;
		begin
			osel_x_frac = !ss ? 3'd4 :
				(os == 3'd1) ? 3'd3 : (os == 3'd2) ? 3'd7 :
				(os == 3'd3) ? 3'd1 : (os == 3'd4) ? 3'd5 :
				(os == 3'd5) ? 3'd6 : (os == 3'd6) ? 3'd2 : 3'd4;
		end
	endfunction

	function [2:0] osel_y_frac;
		input ss;
		input [2:0] os;
		begin
			osel_y_frac = !ss ? 3'd4 :
				(os == 3'd1) ? 3'd1 : (os == 3'd2) ? 3'd3 :
				(os == 3'd3) ? 3'd5 : (os == 3'd4) ? 3'd7 :
				(os == 3'd5) ? 3'd6 : (os == 3'd6) ? 3'd2 : 3'd4;
		end
	endfunction

	task clear_cap;
		integer i;
		begin
			cap_nw = 0;
			eds_seen = 0;
			for (i = 0; i < MAXW * 32; i = i + 1)
				cap_set[i] = 10'd0;
			for (i = 0; i < MAXW; i = i + 1)
				cap_npw[i] = 0;
		end
	endtask

	task wr_st(input [8:0] idx, input [31:0] val);
		begin
			@(negedge clk);
			st_we = 1'b1; st_idx = idx; st_wdata = val;
			@(posedge clk);
			@(negedge clk);
			st_we = 1'b0;
		end
	endtask

	task run_ref_dz(input is_ms2);
		integer to;
		begin
			@(negedge clk);
			rb_ms2 = is_ms2; rb_dz = 1'b1;
			@(posedge clk);
			@(negedge clk);
			rb_dz = 1'b0;
			to = 0;
			while (!rb_done && to < 100) begin
				@(posedge clk);
				to = to + 1;
			end
			exp_ds = rb_ds;
		end
	endtask

	task run_ref_bary(
		input [15:0] qx, input [15:0] qy, input [11:0] osel, input is_ms2,
		output [127:0] ob0, output [127:0] ob1, output [127:0] ob2, output [127:0] oz
	);
		integer to;
		begin
			@(negedge clk);
			rb_qx = qx; rb_qy = qy; rb_osel = osel; rb_ms2 = is_ms2; rb_start = 1'b1;
			@(posedge clk);
			@(negedge clk);
			rb_start = 1'b0;
			to = 0;
			while (!rb_done && to < 200) begin
				@(posedge clk);
				to = to + 1;
			end
			ob0 = rb_b0; ob1 = rb_b1; ob2 = rb_b2; oz = rb_z;
		end
	endtask

	/* Input quad list for a test case */
	reg [15:0] in_qx [0:63], in_qy [0:63], in_scov [0:63];
	reg [3:0]  in_ccov [0:63];

	/* Expanded logical quads after sample shading and Early-DS */
	reg [15:0] eq_qx [0:63], eq_qy [0:63], eq_scov [0:63];
	reg [3:0]  eq_ccov [0:63];
	reg [11:0] eq_osel [0:63];
	reg        eq_needc [0:63];

	task run_case(
		input is_1x,
		input [31:0] ms_ctrl_v,
		input [31:0] vc_v,
		input [31:0] dclamp_v,
		input use_eds,
		input integer e_mode,
		input integer n_in,
		input integer gdel,
		input [255:0] label
	);
		integer i, s, smax, neq, w, q, l, r, nr, exp_nw, exp_npw, p, vtx, wd, to;
		reg is_ms4, is_ms2, is_cent, is_ss, do_zclamp;
		reg [3:0] scv, smask;
		reg [15:0] sc_eff, sc_after;
		reg [3:0] cc_eff;
		reg [11:0] os_tmp;
		reg nc_tmp;
		reg [127:0] b0_v, b1_v, b2_v, z_v, cb0_v, cb1_v, cb2_v, cz_v;
		reg [31:0] cov32;
		reg [15:0] seq_start;
		reg [11:0] want_a;
		reg [31:0] want_d;
		reg [14:0] lx, ly;
		integer eds_cnt;
		begin
			sel = is_1x;
			gdelay_cfg = gdel;
			eds_mode = e_mode;
			clear_cap;

			is_ms4 = !is_1x && ((ms_ctrl_v[3:0] == 4'd1) || (ms_ctrl_v[3:0] == 4'd2));
			is_ms2 = !is_1x && (ms_ctrl_v[3:0] == 4'd1);
			is_cent = ms_ctrl_v[4];
			is_ss = !is_1x && is_ms4 && ms_ctrl_v[5];
			do_zclamp = !is_ms4 && !(dclamp_v[1] && !dclamp_v[0]);
			nr = is_cent ? 10 : 7;

			wr_st(GHCI_S_VARYING_COUNT, vc_v);
			wr_st(GHCI_S_MS_CTRL, ms_ctrl_v);
			wr_st(GHCI_S_DEPTH_CLAMP, dclamp_v);
			wr_st(9'h02C, use_eds ? 32'd1 : 32'd0);

			t_tri = 768'd0;
			t_tri[303:288] = 16'd4;
			t_tri[319:304] = 16'd6;
			t_tri[352 + 32*0  +: 32] = 32'h3C23D70A; /* Az = 0.01 */
			t_tri[352 + 32*1  +: 32] = 32'hBC23D70A; /* Bz = -0.01 */
			t_tri[352 + 32*2  +: 32] = 32'h3F000000; /* Cz = 0.5 */
			t_tri[352 + 32*3  +: 32] = 32'h3A83126F; /* A1/w = 0.001 */
			t_tri[352 + 32*4  +: 32] = 32'h3B03126F; /* B1/w = 0.002 */
			t_tri[352 + 32*5  +: 32] = 32'h3F800000; /* C1/w = 1.0 */
			t_tri[352 + 32*6  +: 32] = 32'h3D4CCCCD; /* Ab0 = 0.05 */
			t_tri[352 + 32*7  +: 32] = 32'hBD4CCCCD; /* Bb0 = -0.05 */
			t_tri[352 + 32*8  +: 32] = 32'h3E800000; /* Cb0 = 0.25 */
			t_tri[352 + 32*9  +: 32] = 32'hBDCCCCCD; /* Ab1 = -0.1 */
			t_tri[352 + 32*10 +: 32] = 32'h3D4CCCCD; /* Bb1 = 0.05 */
			t_tri[352 + 32*11 +: 32] = 32'h3E800000; /* Cb1 = 0.25 */
			t_tri[743:736] = 8'h11;
			t_tri[751:744] = 8'h22;
			t_tri[759:752] = 8'h33;
			t_tri[763]     = 1'b1;
			t_prim_id = 32'h00001234;
			t_layer   = 32'h00000005;
			t_vp_idx  = 32'h00000002;

			if (is_ms4)
				run_ref_dz(is_ms2);
			else
				exp_ds = 128'd0;

			/* Build expected logical quads and their reference register values */
			neq = 0;
			eds_cnt = 0;
			smax = is_ss ? (is_ms2 ? 1 : 3) : 0;
			for (i = 0; i < n_in; i = i + 1) begin
				for (s = 0; s <= smax; s = s + 1) begin
					if (is_ss) begin
						scv = {in_scov[i][12 + s], in_scov[i][8 + s], in_scov[i][4 + s], in_scov[i][s]};
						smask = (s == 0) ? 4'b0001 : (s == 1) ? 4'b0010 : (s == 2) ? 4'b0100 : 4'b1000;
						sc_eff = {
							scv[3] ? smask : 4'd0, scv[2] ? smask : 4'd0,
							scv[1] ? smask : 4'd0, scv[0] ? smask : 4'd0
						};
						cc_eff = scv;
					end else begin
						scv = 4'hF;
						sc_eff = in_scov[i];
						cc_eff = in_ccov[i];
					end
					if (!is_ss || (scv != 4'd0)) begin
						if (use_eds) begin
							if (e_mode == 1)
								sc_after = eds_cnt[0] ? 16'd0 : (sc_eff & 16'h5555);
							else
								sc_after = sc_eff;
							eds_cnt = eds_cnt + 1;
						end else begin
							sc_after = sc_eff;
						end
						if (sc_after != 16'd0 || !use_eds) begin
							for (l = 0; l < 4; l = l + 1) begin
								os_tmp[3*l +: 3] = is_ss ?
									(is_ms2 ? (s[0] ? 3'd6 : 3'd5) :
									 (s == 0) ? 3'd1 : (s == 1) ? 3'd2 : (s == 2) ? 3'd3 : 3'd4) :
									((cc_eff[l] || (sc_after[4*l +: 4] == 4'd0)) ? 3'd0 :
									 is_ms2 ? (sc_after[4*l] ? 3'd5 : 3'd6) :
									 sc_after[4*l+0] ? 3'd1 : sc_after[4*l+1] ? 3'd2 :
									 sc_after[4*l+2] ? 3'd3 : 3'd4);
							end
							nc_tmp = (!cc_eff[0] && (sc_after[3:0] != 4'd0)) ||
							         (!cc_eff[1] && (sc_after[7:4] != 4'd0)) ||
							         (!cc_eff[2] && (sc_after[11:8] != 4'd0)) ||
							         (!cc_eff[3] && (sc_after[15:12] != 4'd0));
							eq_qx[neq] = in_qx[i];
							eq_qy[neq] = in_qy[i];
							eq_scov[neq] = sc_after;
							eq_ccov[neq] = cc_eff;
							eq_osel[neq] = os_tmp;
							eq_needc[neq] = !is_ss && is_cent && is_ms4 && nc_tmp;
							neq = neq + 1;
						end
					end
				end
			end

			seq_start = seq;
			exp_nw = (neq + 7) / 8;
			for (w = 0; w < exp_nw; w = w + 1) begin
				cov32 = 32'd0;
				exp_mask[w] = 32'd0;
				for (q = 0; q < 8; q = q + 1) begin
					if (w * 8 + q < neq) begin
						i = w * 8 + q;
						exp_mask[w][4*q +: 4] = 4'hF;
						run_ref_bary(eq_qx[i], eq_qy[i], is_ss ? eq_osel[i] : 12'd0, is_ms2,
							b0_v, b1_v, b2_v, z_v);
						if (eq_needc[i])
							run_ref_bary(eq_qx[i], eq_qy[i], eq_osel[i], is_ms2, cb0_v, cb1_v, cb2_v, cz_v);
						else begin
							cb0_v = b0_v; cb1_v = b1_v; cb2_v = b2_v;
						end
						for (l = 0; l < 4; l = l + 1) begin
							cov32[4*q + l] = (eq_scov[i][4*l +: 4] != 4'd0);
							lx = {eq_qx[i][14:1], l[0] ? 1'b1 : eq_qx[i][0]};
							ly = {eq_qy[i][14:1], l[1] ? 1'b1 : eq_qy[i][0]};
							exp_reg[(w*32 + 4*q + l)*10 + 0] = b0_v[32*l +: 32];
							exp_reg[(w*32 + 4*q + l)*10 + 1] = b1_v[32*l +: 32];
							exp_reg[(w*32 + 4*q + l)*10 + 2] = b2_v[32*l +: 32];
							exp_reg[(w*32 + 4*q + l)*10 + 3] = clamp_z_fn(z_v[32*l +: 32], do_zclamp);
							exp_reg[(w*32 + 4*q + l)*10 + 4] = coord_fp32(lx, osel_x_frac(is_ss, eq_osel[i][2:0]));
							exp_reg[(w*32 + 4*q + l)*10 + 5] = coord_fp32(ly, osel_y_frac(is_ss, eq_osel[i][2:0]));
							exp_reg[(w*32 + 4*q + l)*10 + 6] = {28'd0, eq_scov[i][4*l +: 4]};
							exp_reg[(w*32 + 4*q + l)*10 + 7] = cb0_v[32*l +: 32];
							exp_reg[(w*32 + 4*q + l)*10 + 8] = cb1_v[32*l +: 32];
							exp_reg[(w*32 + 4*q + l)*10 + 9] = cb2_v[32*l +: 32];
						end
					end
				end
				exp_info[w] = {3'd0, t_prim_id, t_layer[11:0], 1'b1, seq_start + w[15:0], cov32};
			end

			/* Stream all quads back-to-back into DUT without waiting between warps */
			@(negedge clk);
			t_load = 1'b1;
			@(posedge clk);
			@(negedge clk);
			t_load = 1'b0;

			for (i = 0; i < n_in; i = i + 1) begin
				@(negedge clk);
				fq_valid = 1'b1;
				fq_xy = {in_qy[i], in_qx[i]};
				fq_scov = in_scov[i];
				fq_ccov = in_ccov[i];
				fq_end = 1'b0;
				@(posedge clk);
				while (!fq_ready)
					@(posedge clk);
			end
			@(negedge clk);
			fq_valid = 1'b1;
			fq_xy = 32'd0;
			fq_scov = 16'd0;
			fq_ccov = 4'd0;
			fq_end = 1'b1;
			@(posedge clk);
			while (!fq_ready)
				@(posedge clk);
			@(negedge clk);
			fq_valid = 1'b0;
			fq_end = 1'b0;

			to = 0;
			while ((busy || granted || fl_req) && to < 80000) begin
				@(posedge clk);
				to = to + 1;
			end
			if (to >= 80000) begin
				$display("FAIL atg_rx_frag_lockstep [%0s]: timeout busy=%b", label, busy);
				errors = errors + 1;
			end
			repeat (4) @(posedge clk);

			/* Compare warps, register sets, and COPY words */
			if (cap_nw !== exp_nw) begin
				$display("FAIL atg_rx_frag_lockstep [%0s]: warps got=%0d exp=%0d", label, cap_nw, exp_nw);
				errors = errors + 1;
			end
			exp_npw = 12 + 3 * vc_v + 3 + (is_ms4 ? 4 : 0);
			for (w = 0; w < exp_nw && w < cap_nw; w = w + 1) begin
				if (cap_mask[w] !== exp_mask[w] || cap_info[w] !== exp_info[w]) begin
					$display("FAIL atg_rx_frag_lockstep [%0s] w=%0d: mask=%h(exp %h) info=%h(exp %h)",
						label, w, cap_mask[w], exp_mask[w], cap_info[w], exp_info[w]);
					errors = errors + 1;
				end
				if (cap_npw[w] !== exp_npw) begin
					$display("FAIL atg_rx_frag_lockstep [%0s] w=%0d: npw=%0d exp=%0d",
						label, w, cap_npw[w], exp_npw);
					errors = errors + 1;
				end else begin
					for (p = 0; p < exp_npw; p = p + 1) begin
						if (p < 12) begin
							vtx = p / 4;
							wd = p % 4;
							want_a = {8'hF0, vtx[1:0], wd[1:0]};
							want_d = {t_tri[736 + 8*vtx +: 8], 6'd0, wd[1:0], 16'hBEEF};
						end else if (p < 12 + 3 * vc_v) begin
							vtx = (p - 12) / vc_v;
							wd = (p - 12) % vc_v;
							want_a = {4'd0, vtx[1:0], wd[5:0]};
							want_d = {t_tri[736 + 8*vtx +: 8], 1'b0, 7'd4 + wd[6:0], 16'hBEEF};
						end else if (p == 12 + 3 * vc_v) begin
							want_a = 12'hFFF;
							want_d = 32'd0;
						end else if (is_ms4 && p < 12 + 3 * vc_v + 5) begin
							wd = p - (12 + 3 * vc_v + 1);
							want_a = {10'h3FE, wd[1:0]};
							want_d = is_ss ? 32'd0 : exp_ds[32*wd +: 32];
						end else if (p == exp_npw - 2) begin
							want_a = 12'hF44;
							want_d = t_layer;
						end else begin
							want_a = 12'hF45;
							want_d = t_vp_idx;
						end
						if (cap_pwa[w*MAXPW + p] !== want_a || cap_pwd[w*MAXPW + p] !== want_d) begin
							$display("FAIL atg_rx_frag_lockstep [%0s] w=%0d pw=%0d: got (%h,%h) exp (%h,%h)",
								label, w, p, cap_pwa[w*MAXPW + p], cap_pwd[w*MAXPW + p], want_a, want_d);
							errors = errors + 1;
						end
					end
				end
				for (l = 0; l < 32; l = l + 1) begin
					if (exp_mask[w][l]) begin
						for (r = 0; r < nr; r = r + 1) begin
							if (!cap_set[w*32 + l][r] || cap_reg[(w*32 + l)*10 + r] !== exp_reg[(w*32 + l)*10 + r]) begin
								$display("FAIL atg_rx_frag_lockstep [%0s] w=%0d l=%0d r%0d: set=%b got=%h exp=%h",
									label, w, l, r, cap_set[w*32 + l][r],
									cap_reg[(w*32 + l)*10 + r], exp_reg[(w*32 + l)*10 + r]);
								errors = errors + 1;
							end
						end
					end else if (cap_set[w*32 + l] !== 10'd0) begin
						$display("FAIL atg_rx_frag_lockstep [%0s] w=%0d inactive lane %0d written", label, w, l);
						errors = errors + 1;
					end
				end
			end
		end
	endtask

	integer k;
	initial begin
		overlap_cycles = 0;
		backpressure_cycles = 0;
		repeat (3) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		/* Prepare 20 quads spanning 3 warps (8 + 8 + 4) to exercise wrap-around and FIFO full */
		for (k = 0; k < 20; k = k + 1) begin
			in_qx[k] = 16'd4 + (k * 2);
			in_qy[k] = 16'd6 + ((k / 4) * 2);
			in_scov[k] = 16'h1111;
			in_ccov[k] = 4'hF;
		end

		/* Case 1: Board config (ENABLE_MSAA=0), 20 quads, vc=8, backpressure (gdelay=60) */
		run_case(1'b1, 32'h00, 32'd8, 32'd0, 1'b0, 0, 20, 60, "1x_board_20q_bp");

		/* Case 2: Board config (ENABLE_MSAA=0), centroid + DEPTH_CLAMP[1], 10 quads, vc=0 */
		run_case(1'b1, 32'h10, 32'd0, 32'd2, 1'b0, 0, 10, 0, "1x_board_cent_dc_vc0");

		/* Case 3: Board config (ENABLE_MSAA=0), Early-DS partial reject, 12 quads */
		run_case(1'b1, 32'h00, 32'd2, 32'd0, 1'b1, 1, 12, 2, "1x_board_eds");

		/* Prepare 10 MSAA quads with mixed coverage and off-center centroid cases */
		for (k = 0; k < 10; k = k + 1) begin
			in_qx[k] = 16'd6 + (k * 2);
			in_qy[k] = 16'd8 + (k * 2);
			in_scov[k] = (k[0]) ? 16'h0213 : 16'h3201;
			in_ccov[k] = (k[0]) ? 4'b0101 : 4'b1010;
		end

		/* Case 4: 2x MSAA (RX_MSAA_SAMPLES=2, MS_CTRL=1), vc=4 */
		run_case(1'b0, 32'h01, 32'd4, 32'd0, 1'b0, 0, 10, 3, "ms2_normal");

		/* Case 5: 2x MSAA + centroid (MS_CTRL=0x11), vc=4 */
		run_case(1'b0, 32'h11, 32'd4, 32'd0, 1'b0, 0, 10, 1, "ms2_centroid");

		/* Case 6: 2x MSAA + sample shading (MS_CTRL=0x21), 5 quads -> up to 10 sample quads */
		run_case(1'b0, 32'h21, 32'd2, 32'd0, 1'b0, 0, 5, 2, "ms2_sample_sh");

		/* Case 7: 4x MSAA + centroid (MS_CTRL=0x12), 10 quads, backpressure */
		for (k = 0; k < 10; k = k + 1) begin
			in_scov[k] = (k[0]) ? 16'h8421 : 16'hF630;
			in_ccov[k] = (k[0]) ? 4'b0011 : 4'b1100;
		end
		run_case(1'b0, 32'h12, 32'd6, 32'd0, 1'b0, 0, 10, 40, "ms4_centroid_bp");

		/* Case 8: 4x MSAA + sample shading (MS_CTRL=0x22), 3 quads -> up to 12 sample quads */
		run_case(1'b0, 32'h22, 32'd2, 32'd0, 1'b0, 0, 3, 0, "ms4_sample_sh");

		/* Case 9: 4x MSAA + centroid + Early-DS (partial reject and mask reduction), 6 quads */
		run_case(1'b0, 32'h12, 32'd2, 32'd0, 1'b1, 1, 6, 0, "ms4_cent_eds");

		/* Case 10: Empty triangle (0 quads, only fq_end) */
		run_case(1'b1, 32'h00, 32'd4, 32'd0, 1'b0, 0, 0, 0, "empty_tri");

		/* Case 11: Consecutive 1-quad Early-DS triangles with gdelay=0 (xy pipeline lead time) */
		in_qx[0] = 16'd2; in_qy[0] = 16'd2; in_scov[0] = 16'h1111; in_ccov[0] = 4'hF;
		run_case(1'b1, 32'h00, 32'd0, 32'd0, 1'b1, 0, 1, 0, "1x_eds_1q_t0");
		in_qx[0] = 16'd14; in_qy[0] = 16'd18; in_scov[0] = 16'h1111; in_ccov[0] = 4'hF;
		run_case(1'b1, 32'h00, 32'd0, 32'd0, 1'b1, 0, 1, 0, "1x_eds_1q_t1");

		if (overlap_cycles == 0) begin
			$display("FAIL atg_rx_frag_lockstep: COPY and WR never overlapped (overlap_cycles=0)");
			errors = errors + 1;
		end
		if (backpressure_cycles == 0) begin
			$display("FAIL atg_rx_frag_lockstep: FIFO full backpressure never exercised");
			errors = errors + 1;
		end

		if (errors == 0)
			$display("PASS atg_rx_frag_lockstep (overlap=%0d bp=%0d)", overlap_cycles, backpressure_cycles);
		else
			$display("FAIL atg_rx_frag_lockstep (errors=%0d)", errors);
		$finish;
	end
endmodule

`default_nettype wire
