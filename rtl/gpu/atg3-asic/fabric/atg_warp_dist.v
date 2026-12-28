/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_warp_dist: K-way pipelined warp distributor for VF (vl_*) and RX (fl_*).
 *
 * Aggregates K child availability signals (c_vl_avail / c_fl_avail) upward
 * through a register stage and routes allocation requests + subsequent setup
 * strobes (vl_we..vl_go / fl_we..fl_go) down to the granted child with strict
 * flop-to-flop boundaries.
 *
 * Once a child subtree asserts c_*_gnt in response to c_*_req, this node locks
 * onto that child until the registered *_go pulse finishes passing downstream.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_warp_dist #(
	parameter K = 4
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	/* Upstream VF vertex warp port (from Spine / parent distributor) */
	input wire p_vl_req,
	output reg p_vl_gnt,
	output reg [7:0] p_vl_ptbase,
	output reg p_vl_avail,
	input wire p_vl_we,
	input wire [5:0] p_vl_reg,
	input wire [4:0] p_vl_lane,
	input wire [31:0] p_vl_data,
	input wire p_vl_go,
	input wire [31:0] p_vl_mask,
	input wire [7:0] p_vl_go_ptbase,

	/* Downstream K child VF ports */
	output reg [K-1:0] c_vl_req,
	input wire [K-1:0] c_vl_gnt,
	input wire [K*8-1:0] c_vl_ptbase,
	input wire [K-1:0] c_vl_avail,
	output reg [K-1:0] c_vl_we,
	output reg [5:0] c_vl_reg,
	output reg [4:0] c_vl_lane,
	output reg [31:0] c_vl_data,
	output reg [K-1:0] c_vl_go,
	output reg [31:0] c_vl_mask,
	output reg [7:0] c_vl_go_ptbase,

	/* Upstream RX fragment warp port */
	input wire p_fl_req,
	output reg p_fl_gnt,
	output reg p_fl_avail,
	input wire p_fl_we,
	input wire [5:0] p_fl_reg,
	input wire [4:0] p_fl_lane,
	input wire [31:0] p_fl_data,
	input wire p_fl_pw_we,
	input wire [11:0] p_fl_pw_addr,
	input wire [31:0] p_fl_pw_data,
	input wire p_fl_go,
	input wire [31:0] p_fl_mask,
	input wire [95:0] p_fl_info,

	/* Downstream K child RX ports */
	output reg [K-1:0] c_fl_req,
	input wire [K-1:0] c_fl_gnt,
	input wire [K-1:0] c_fl_avail,
	output reg [K-1:0] c_fl_we,
	output reg [5:0] c_fl_reg,
	output reg [4:0] c_fl_lane,
	output reg [31:0] c_fl_data,
	output reg [K-1:0] c_fl_pw_we,
	output reg [11:0] c_fl_pw_addr,
	output reg [31:0] c_fl_pw_data,
	output reg [K-1:0] c_fl_go,
	output reg [31:0] c_fl_mask,
	output reg [95:0] c_fl_info
);
	localparam KW = (K > 2) ? 2 : 1;

	/* 1-stage async-assert, sync-release reset tree (FO <= 16 per leaf) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [8:0] rst_n_b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_n_b <= 9'd0;
		else
			rst_n_b <= 9'b111111111;
	end
	wire rst_n_v0a = rst_n_b[0];
	wire rst_n_v0b = rst_n_b[6];
	wire rst_n_v1  = rst_n_b[1];
	wire rst_n_v2  = rst_n_b[2];
	wire rst_n_f0a = rst_n_b[3];
	wire rst_n_f0b = rst_n_b[7];
	wire rst_n_f1  = rst_n_b[4];
	wire rst_n_f2  = rst_n_b[5];
	wire rst_n_pt  = rst_n_b[8];

	/* ---- Vertex warp distributor (VF -> SU) ---- */
	localparam [1:0] V_IDLE = 2'd0, V_WAIT_GNT = 2'd1, V_LOCKED = 2'd2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] vl_st, vl_st_out, vl_st_we;
	(* keep = "true", equivalent_register_removal = "no" *) reg [KW-1:0] vl_owner, vl_owner_b0, vl_owner_pb0, vl_owner_pb1;
	reg [K-1:0]  vl_rr_ge_r;

	/* Parallel unrotated 2-way RR arbiter over c_vl_avail */
	wire [K-1:0] vl_avail_hi = c_vl_avail & vl_rr_ge_r;
	wire [K-1:0] vl_win_lo_1h, vl_win_hi_1h;
	assign vl_win_lo_1h[0] = c_vl_avail[0];
	assign vl_win_hi_1h[0] = vl_avail_hi[0];
	genvar gvk;
	generate
		for (gvk = 1; gvk < K; gvk = gvk + 1) begin : g_vl_pe
			assign vl_win_lo_1h[gvk] = c_vl_avail[gvk]  && !(|c_vl_avail[gvk-1:0]);
			assign vl_win_hi_1h[gvk] = vl_avail_hi[gvk] && !(|vl_avail_hi[gvk-1:0]);
		end
	endgenerate
	wire         vl_any     = |c_vl_avail;
	wire [K-1:0] vl_pick_oh = (|vl_avail_hi) ? vl_win_hi_1h : vl_win_lo_1h;
	wire [K-1:0] vl_nrr_ge;
	assign vl_nrr_ge[0] = vl_pick_oh[K - 1];
	generate
		for (gvk = 1; gvk < K; gvk = gvk + 1) begin : g_vl_nrr
			assign vl_nrr_ge[gvk] = vl_pick_oh[K - 1] || (|vl_pick_oh[gvk-1:0]);
		end
	endgenerate
	reg [KW-1:0] vl_pick;
	integer vpi;
	always @(*) begin
		vl_pick = {KW{1'b0}};
		for (vpi = 0; vpi < K; vpi = vpi + 1)
			if (vl_pick_oh[vpi])
				vl_pick = vpi[KW-1:0];
	end

	reg [3:0] vl_ptbase_lo, vl_ptbase_hi;
	integer vbi;
	always @(*) begin
		vl_ptbase_lo = 4'd0;
		vl_ptbase_hi = 4'd0;
		for (vbi = 0; vbi < K; vbi = vbi + 1) begin
			if (vl_owner_pb0 == vbi[KW-1:0])
				vl_ptbase_lo = c_vl_ptbase[vbi*8 +: 4];
			if (vl_owner_pb1 == vbi[KW-1:0])
				vl_ptbase_hi = c_vl_ptbase[vbi*8 + 4 +: 4];
		end
	end

	/* Data pipeline registers (no async reset needed) */
	always @(posedge clk) begin
		c_vl_reg       <= p_vl_reg;
		c_vl_lane      <= p_vl_lane;
		c_vl_data      <= p_vl_data;
		c_vl_mask      <= p_vl_mask;
		c_vl_go_ptbase <= p_vl_go_ptbase;
	end

	always @(posedge clk or negedge rst_n_v0a) begin
		if (!rst_n_v0a) begin
			vl_st     <= V_IDLE;
			vl_st_out <= V_IDLE;
			vl_st_we  <= V_IDLE;
		end else if (sess_abort) begin
			vl_st     <= V_IDLE;
			vl_st_out <= V_IDLE;
			vl_st_we  <= V_IDLE;
		end else begin
			case (vl_st)
			V_IDLE: begin
				if (p_vl_req && vl_any) begin
					vl_st     <= V_WAIT_GNT;
					vl_st_out <= V_WAIT_GNT;
					vl_st_we  <= V_WAIT_GNT;
				end
			end
			V_WAIT_GNT: begin
				if (c_vl_gnt[vl_owner]) begin
					vl_st     <= V_LOCKED;
					vl_st_out <= V_LOCKED;
					vl_st_we  <= V_LOCKED;
				end else if (!p_vl_req) begin
					vl_st     <= V_IDLE;
					vl_st_out <= V_IDLE;
					vl_st_we  <= V_IDLE;
				end
			end
			V_LOCKED: begin
				if (p_vl_go) begin
					vl_st     <= V_IDLE;
					vl_st_out <= V_IDLE;
					vl_st_we  <= V_IDLE;
				end
			end
			default: begin
				vl_st     <= V_IDLE;
				vl_st_out <= V_IDLE;
				vl_st_we  <= V_IDLE;
			end
			endcase
		end
	end

	always @(posedge clk or negedge rst_n_v0b) begin
		if (!rst_n_v0b) begin
			vl_owner     <= {KW{1'b0}};
			vl_owner_b0  <= {KW{1'b0}};
			vl_owner_pb0 <= {KW{1'b0}};
			vl_owner_pb1 <= {KW{1'b0}};
		end else if (sess_abort) begin
			vl_owner     <= {KW{1'b0}};
			vl_owner_b0  <= {KW{1'b0}};
			vl_owner_pb0 <= {KW{1'b0}};
			vl_owner_pb1 <= {KW{1'b0}};
		end else if (vl_st == V_IDLE && vl_any) begin
			vl_owner     <= vl_pick;
			vl_owner_b0  <= vl_pick;
			vl_owner_pb0 <= vl_pick;
			vl_owner_pb1 <= vl_pick;
		end
	end

	always @(posedge clk or negedge rst_n_v0b) begin
		if (!rst_n_v0b)
			vl_rr_ge_r <= {K{1'b1}};
		else if (sess_abort)
			vl_rr_ge_r <= {K{1'b1}};
		else if (vl_st == V_IDLE && p_vl_req && vl_any)
			vl_rr_ge_r <= vl_nrr_ge;
	end

	always @(posedge clk or negedge rst_n_v1) begin
		if (!rst_n_v1) begin
			p_vl_avail  <= 1'b0;
			p_vl_gnt    <= 1'b0;
			c_vl_req    <= {K{1'b0}};
		end else if (sess_abort) begin
			p_vl_avail  <= 1'b0;
			p_vl_gnt    <= 1'b0;
			c_vl_req    <= {K{1'b0}};
		end else begin
			p_vl_avail <= |c_vl_avail;
			p_vl_gnt   <= 1'b0;
			case (vl_st_out)
			V_IDLE: begin
				c_vl_req <= {K{1'b0}};
				if (p_vl_req && vl_any)
					c_vl_req <= vl_pick_oh;
			end
			V_WAIT_GNT: begin
				if (c_vl_gnt[vl_owner]) begin
					c_vl_req[vl_owner_b0] <= 1'b0;
					p_vl_gnt              <= 1'b1;
				end else if (!p_vl_req) begin
					c_vl_req <= {K{1'b0}};
				end
			end
			default: ;
			endcase
		end
	end

	always @(posedge clk or negedge rst_n_pt) begin
		if (!rst_n_pt)
			p_vl_ptbase <= 8'd0;
		else if (sess_abort)
			p_vl_ptbase <= 8'd0;
		else if (vl_st_out == V_WAIT_GNT && c_vl_gnt[vl_owner])
			p_vl_ptbase <= {vl_ptbase_hi, vl_ptbase_lo};
	end

	always @(posedge clk or negedge rst_n_v2) begin
		if (!rst_n_v2) begin
			c_vl_we <= {K{1'b0}};
			c_vl_go <= {K{1'b0}};
		end else if (sess_abort) begin
			c_vl_we <= {K{1'b0}};
			c_vl_go <= {K{1'b0}};
		end else begin
			c_vl_we <= {K{1'b0}};
			c_vl_go <= {K{1'b0}};
			if (vl_st_we == V_LOCKED) begin
				c_vl_we[vl_owner]    <= p_vl_we;
				c_vl_go[vl_owner_b0] <= p_vl_go;
			end
		end
	end

	/* ---- Fragment warp distributor (RX -> SU) ---- */
	localparam [1:0] F_IDLE = 2'd0, F_WAIT_GNT = 2'd1, F_LOCKED = 2'd2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] fl_st, fl_st_out, fl_st_we;
	(* keep = "true", equivalent_register_removal = "no" *) reg [KW-1:0] fl_owner, fl_owner_b0;
	reg [K-1:0]  fl_rr_ge_r;

	wire [K-1:0] fl_avail_hi = c_fl_avail & fl_rr_ge_r;
	wire [K-1:0] fl_win_lo_1h, fl_win_hi_1h;
	assign fl_win_lo_1h[0] = c_fl_avail[0];
	assign fl_win_hi_1h[0] = fl_avail_hi[0];
	generate
		for (gvk = 1; gvk < K; gvk = gvk + 1) begin : g_fl_pe
			assign fl_win_lo_1h[gvk] = c_fl_avail[gvk]  && !(|c_fl_avail[gvk-1:0]);
			assign fl_win_hi_1h[gvk] = fl_avail_hi[gvk] && !(|fl_avail_hi[gvk-1:0]);
		end
	endgenerate
	wire         fl_any     = |c_fl_avail;
	wire [K-1:0] fl_pick_oh = (|fl_avail_hi) ? fl_win_hi_1h : fl_win_lo_1h;
	wire [K-1:0] fl_nrr_ge;
	assign fl_nrr_ge[0] = fl_pick_oh[K - 1];
	generate
		for (gvk = 1; gvk < K; gvk = gvk + 1) begin : g_fl_nrr
			assign fl_nrr_ge[gvk] = fl_pick_oh[K - 1] || (|fl_pick_oh[gvk-1:0]);
		end
	endgenerate
	reg [KW-1:0] fl_pick;
	integer fpi;
	always @(*) begin
		fl_pick = {KW{1'b0}};
		for (fpi = 0; fpi < K; fpi = fpi + 1)
			if (fl_pick_oh[fpi])
				fl_pick = fpi[KW-1:0];
	end

	always @(posedge clk) begin
		c_fl_reg     <= p_fl_reg;
		c_fl_lane    <= p_fl_lane;
		c_fl_data    <= p_fl_data;
		c_fl_pw_addr <= p_fl_pw_addr;
		c_fl_pw_data <= p_fl_pw_data;
		c_fl_mask    <= p_fl_mask;
		c_fl_info    <= p_fl_info;
	end

	always @(posedge clk or negedge rst_n_f0a) begin
		if (!rst_n_f0a) begin
			fl_st     <= F_IDLE;
			fl_st_out <= F_IDLE;
			fl_st_we  <= F_IDLE;
		end else if (sess_abort) begin
			fl_st     <= F_IDLE;
			fl_st_out <= F_IDLE;
			fl_st_we  <= F_IDLE;
		end else begin
			case (fl_st)
			F_IDLE: begin
				if (p_fl_req && fl_any) begin
					fl_st     <= F_WAIT_GNT;
					fl_st_out <= F_WAIT_GNT;
					fl_st_we  <= F_WAIT_GNT;
				end
			end
			F_WAIT_GNT: begin
				if (c_fl_gnt[fl_owner]) begin
					fl_st     <= F_LOCKED;
					fl_st_out <= F_LOCKED;
					fl_st_we  <= F_LOCKED;
				end else if (!p_fl_req) begin
					fl_st     <= F_IDLE;
					fl_st_out <= F_IDLE;
					fl_st_we  <= F_IDLE;
				end
			end
			F_LOCKED: begin
				if (p_fl_go) begin
					fl_st     <= F_IDLE;
					fl_st_out <= F_IDLE;
					fl_st_we  <= F_IDLE;
				end
			end
			default: begin
				fl_st     <= F_IDLE;
				fl_st_out <= F_IDLE;
				fl_st_we  <= F_IDLE;
			end
			endcase
		end
	end

	always @(posedge clk or negedge rst_n_f0b) begin
		if (!rst_n_f0b) begin
			fl_owner    <= {KW{1'b0}};
			fl_owner_b0 <= {KW{1'b0}};
		end else if (sess_abort) begin
			fl_owner    <= {KW{1'b0}};
			fl_owner_b0 <= {KW{1'b0}};
		end else if (fl_st == F_IDLE && fl_any) begin
			fl_owner    <= fl_pick;
			fl_owner_b0 <= fl_pick;
		end
	end

	always @(posedge clk or negedge rst_n_f0b) begin
		if (!rst_n_f0b)
			fl_rr_ge_r <= {K{1'b1}};
		else if (sess_abort)
			fl_rr_ge_r <= {K{1'b1}};
		else if (fl_st == F_IDLE && p_fl_req && fl_any)
			fl_rr_ge_r <= fl_nrr_ge;
	end

	always @(posedge clk or negedge rst_n_f1) begin
		if (!rst_n_f1) begin
			p_fl_avail <= 1'b0;
			p_fl_gnt   <= 1'b0;
			c_fl_req   <= {K{1'b0}};
		end else if (sess_abort) begin
			p_fl_avail <= 1'b0;
			p_fl_gnt   <= 1'b0;
			c_fl_req   <= {K{1'b0}};
		end else begin
			p_fl_avail <= |c_fl_avail;
			p_fl_gnt   <= 1'b0;
			case (fl_st_out)
			F_IDLE: begin
				c_fl_req <= {K{1'b0}};
				if (p_fl_req && fl_any)
					c_fl_req <= fl_pick_oh;
			end
			F_WAIT_GNT: begin
				if (c_fl_gnt[fl_owner]) begin
					c_fl_req[fl_owner_b0] <= 1'b0;
					p_fl_gnt              <= 1'b1;
				end else if (!p_fl_req) begin
					c_fl_req <= {K{1'b0}};
				end
			end
			default: ;
			endcase
		end
	end

	always @(posedge clk or negedge rst_n_f2) begin
		if (!rst_n_f2) begin
			c_fl_we    <= {K{1'b0}};
			c_fl_pw_we <= {K{1'b0}};
			c_fl_go    <= {K{1'b0}};
		end else if (sess_abort) begin
			c_fl_we    <= {K{1'b0}};
			c_fl_pw_we <= {K{1'b0}};
			c_fl_go    <= {K{1'b0}};
		end else begin
			c_fl_we    <= {K{1'b0}};
			c_fl_pw_we <= {K{1'b0}};
			c_fl_go    <= {K{1'b0}};
			if (fl_st_we == F_LOCKED) begin
				c_fl_we[fl_owner]       <= p_fl_we;
				c_fl_pw_we[fl_owner_b0] <= p_fl_pw_we;
				c_fl_go[fl_owner_b0]    <= p_fl_go;
			end
		end
	end
endmodule

`default_nettype wire
