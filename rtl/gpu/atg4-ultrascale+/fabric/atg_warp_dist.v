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

	/* ---- Vertex warp distributor (VF -> SU) ---- */
	localparam [1:0] V_IDLE = 2'd0, V_WAIT_GNT = 2'd1, V_LOCKED = 2'd2;
	reg [1:0]    vl_st;
	reg [KW-1:0] vl_owner, vl_owner_b0, vl_owner_pb0, vl_owner_pb1;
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

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			vl_st          <= V_IDLE;
			vl_owner       <= {KW{1'b0}};
			vl_owner_b0    <= {KW{1'b0}};
			vl_owner_pb0   <= {KW{1'b0}};
			vl_owner_pb1   <= {KW{1'b0}};
			vl_rr_ge_r     <= {K{1'b1}};
			p_vl_avail     <= 1'b0;
			p_vl_gnt       <= 1'b0;
			p_vl_ptbase    <= 8'd0;
			c_vl_req       <= {K{1'b0}};
			c_vl_we        <= {K{1'b0}};
			c_vl_reg       <= 6'd0;
			c_vl_lane      <= 5'd0;
			c_vl_data      <= 32'd0;
			c_vl_go        <= {K{1'b0}};
			c_vl_mask      <= 32'd0;
			c_vl_go_ptbase <= 8'd0;
		end else if (sess_abort) begin
			vl_st          <= V_IDLE;
			vl_rr_ge_r     <= {K{1'b1}};
			p_vl_avail     <= 1'b0;
			p_vl_gnt       <= 1'b0;
			c_vl_req       <= {K{1'b0}};
			c_vl_we        <= {K{1'b0}};
			c_vl_go        <= {K{1'b0}};
		end else begin
			p_vl_avail <= |c_vl_avail;
			p_vl_gnt   <= 1'b0;
			c_vl_we    <= {K{1'b0}};
			c_vl_go    <= {K{1'b0}};

			/* Pipeline register slice for setup payload */
			c_vl_reg       <= p_vl_reg;
			c_vl_lane      <= p_vl_lane;
			c_vl_data      <= p_vl_data;
			c_vl_mask      <= p_vl_mask;
			c_vl_go_ptbase <= p_vl_go_ptbase;

			case (vl_st)
			V_IDLE: begin
				c_vl_req <= {K{1'b0}};
				if (p_vl_req && vl_any) begin
					vl_owner     <= vl_pick;
					vl_owner_b0  <= vl_pick;
					vl_owner_pb0 <= vl_pick;
					vl_owner_pb1 <= vl_pick;
					vl_rr_ge_r   <= vl_nrr_ge;
					c_vl_req     <= vl_pick_oh;
					vl_st        <= V_WAIT_GNT;
				end
			end

			V_WAIT_GNT: begin
				if (c_vl_gnt[vl_owner]) begin
					c_vl_req[vl_owner_b0] <= 1'b0;
					p_vl_gnt              <= 1'b1;
					p_vl_ptbase           <= {c_vl_ptbase[vl_owner_pb1*8 + 4 +: 4], c_vl_ptbase[vl_owner_pb0*8 +: 4]};
					vl_st                 <= V_LOCKED;
				end else if (!p_vl_req) begin
					c_vl_req <= {K{1'b0}};
					vl_st    <= V_IDLE;
				end
			end

			V_LOCKED: begin
				c_vl_we[vl_owner]    <= p_vl_we;
				c_vl_go[vl_owner_b0] <= p_vl_go;
				if (p_vl_go)
					vl_st <= V_IDLE;
			end

			default: vl_st <= V_IDLE;
			endcase
		end
	end

	/* ---- Fragment warp distributor (RX -> SU) ---- */
	localparam [1:0] F_IDLE = 2'd0, F_WAIT_GNT = 2'd1, F_LOCKED = 2'd2;
	reg [1:0]    fl_st;
	reg [KW-1:0] fl_owner, fl_owner_b0;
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

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fl_st        <= F_IDLE;
			fl_owner     <= {KW{1'b0}};
			fl_owner_b0  <= {KW{1'b0}};
			fl_rr_ge_r   <= {K{1'b1}};
			p_fl_avail   <= 1'b0;
			p_fl_gnt     <= 1'b0;
			c_fl_req     <= {K{1'b0}};
			c_fl_we      <= {K{1'b0}};
			c_fl_reg     <= 6'd0;
			c_fl_lane    <= 5'd0;
			c_fl_data    <= 32'd0;
			c_fl_pw_we   <= {K{1'b0}};
			c_fl_pw_addr <= 12'd0;
			c_fl_pw_data <= 32'd0;
			c_fl_go      <= {K{1'b0}};
			c_fl_mask    <= 32'd0;
			c_fl_info    <= 96'd0;
		end else if (sess_abort) begin
			fl_st        <= F_IDLE;
			fl_rr_ge_r   <= {K{1'b1}};
			p_fl_avail   <= 1'b0;
			p_fl_gnt     <= 1'b0;
			c_fl_req     <= {K{1'b0}};
			c_fl_we      <= {K{1'b0}};
			c_fl_pw_we   <= {K{1'b0}};
			c_fl_go      <= {K{1'b0}};
		end else begin
			p_fl_avail <= |c_fl_avail;
			p_fl_gnt   <= 1'b0;
			c_fl_we    <= {K{1'b0}};
			c_fl_pw_we <= {K{1'b0}};
			c_fl_go    <= {K{1'b0}};

			c_fl_reg     <= p_fl_reg;
			c_fl_lane    <= p_fl_lane;
			c_fl_data    <= p_fl_data;
			c_fl_pw_addr <= p_fl_pw_addr;
			c_fl_pw_data <= p_fl_pw_data;
			c_fl_mask    <= p_fl_mask;
			c_fl_info    <= p_fl_info;

			case (fl_st)
			F_IDLE: begin
				c_fl_req <= {K{1'b0}};
				if (p_fl_req && fl_any) begin
					fl_owner    <= fl_pick;
					fl_owner_b0 <= fl_pick;
					fl_rr_ge_r  <= fl_nrr_ge;
					c_fl_req    <= fl_pick_oh;
					fl_st       <= F_WAIT_GNT;
				end
			end

			F_WAIT_GNT: begin
				if (c_fl_gnt[fl_owner]) begin
					c_fl_req[fl_owner_b0] <= 1'b0;
					p_fl_gnt              <= 1'b1;
					fl_st                 <= F_LOCKED;
				end else if (!p_fl_req) begin
					c_fl_req <= {K{1'b0}};
					fl_st    <= F_IDLE;
				end
			end

			F_LOCKED: begin
				c_fl_we[fl_owner]       <= p_fl_we;
				c_fl_pw_we[fl_owner_b0] <= p_fl_pw_we;
				c_fl_go[fl_owner_b0]    <= p_fl_go;
				if (p_fl_go)
					fl_st <= F_IDLE;
			end

			default: fl_st <= F_IDLE;
			endcase
		end
	end
endmodule

`default_nettype wire
