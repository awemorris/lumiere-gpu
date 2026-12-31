/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_conv: Vertex Format Converter.
 * Convert up to 16 input attributes per vertex to internal 32-bit words
 * (fp32 or int32) and write into the SU vector registers (vl_we, vl_reg,
 * vl_lane, vl_data).
 *
 * Supports legacy formats 0..9 and extended VkFormat 1..184 via unified
 * atg_fmt_info and atg_fmt_cvt. Latency through converter is 7 cycles.
 *
 * Output destination mapping:
 *   ATTR_DST[k] [5:0]  base SU vector register for attribute k
 *   ATTR_DST[k] [7:6]  number of 32-bit components to output minus 1 (0..3)
 *   ATTR_DST[k] [31:24] VkFormat (0 = legacy, >0 = extended)
 *
 * System input registers (VS inputs):
 *   Reg 60: gl_VertexIndex (lane 0..31)
 *   Reg 61: gl_InstanceIndex (lane 0..31)
 *   Delivered when vb_seen is set after the last attribute of the warp.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf_conv
`ifdef CFG_HAS_STG
#(
	parameter NPHYS = 4,
	parameter BEAT_W = NPHYS * 32
)
`endif
(
	input wire clk,
	input wire rst_n,

	/* State setup from GHCI MMIO */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire sess_abort,

	/* Input attribute stream from atg_vf_fetch */
	input wire af_valid,
	output wire af_ready,
	input wire [3:0] af_attr,
	input wire [4:0] af_lane,
	input wire [127:0] af_raw,
	input wire af_oob,
	input wire af_last,

	/* Vertex and instance indices from vb stream */
	input wire vb_valid,
	input wire vb_ready,
	input wire [31:0] vb_index,
	input wire [31:0] vb_inst,
	input wire [4:0] vb_lane,

	/* Output to SU register file */
	output reg vl_we,
	output reg [5:0] vl_reg,
	output reg [4:0] vl_lane,
`ifdef CFG_HAS_STG
	output reg [NPHYS-1:0] vl_lmask,
	output reg [BEAT_W-1:0] vl_data,
`else
	output reg [31:0] vl_data,
`endif
	output reg conv_done
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	`include "atg_fmt_info.vh"

	/* Active-high reset nets */
	wire rst = !rst_n;
	wire rst_p = rst;
	wire rst_c = rst;
	wire rst_sys = rst;

	/* Registered MMIO inputs */
	reg [8:0] st_idx_r;
	reg [31:0] st_wdata_r;
	reg st_we_r;

	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys)
			st_we_r <= 1'b0;
		else
			st_we_r <= st_we;
	end

	always @(posedge clk) begin
		st_idx_r   <= st_idx;
		st_wdata_r <= st_wdata;
	end

	wire st_match_dst = (st_idx_r[8:4] == GHCI_S_ATTR_DST[8:4]);

	wire [8:0] s_off;
	wire so_bo_unused;
	am_sub #(.W(9)) u_s_off (.a(st_idx_r), .b(GHCI_S_ATTR), .bi(1'b0),
		.d(s_off), .bo(so_bo_unused));
	wire s_desc = (st_idx_r >= GHCI_S_ATTR) && (st_idx_r < GHCI_S_ATTR + 9'd32) && s_off[0];
	wire s_en_val = ({st_wdata_r[31:24], st_wdata_r[7:0]} != 16'd0);

	/* STATE: ATTR[k]_DESC 0x031 + 2k, ATTR_DST[k] 0x1C0 + k */
	(* ram_style = "distributed" *) reg [3:0] s_fmt [0:15];
	(* ram_style = "distributed" *) reg [7:0] s_dst [0:15];
	(* ram_style = "distributed" *) reg [7:0] s_vk [0:15];
	reg [15:0] s_en;

	integer s_init_i;
	initial begin
		s_en = 16'd0;
		for (s_init_i = 0; s_init_i < 16; s_init_i = s_init_i + 1) begin
			s_fmt[s_init_i] = 4'd0;
			s_dst[s_init_i] = 8'd0;
			s_vk[s_init_i] = 8'd0;
		end
	end

	always @(posedge clk) begin
		if (st_we_r && s_desc)
			s_fmt[s_off[4:1]] <= st_wdata_r[19:16];
		if (st_we_r && st_match_dst) begin
			s_dst[st_idx_r[3:0]] <= st_wdata_r[7:0];
			s_vk[st_idx_r[3:0]]  <= st_wdata_r[31:24];
			s_en[st_idx_r[3:0]]  <= s_en_val;
		end
	end

	/* Registered vertex/instance input capture for LUTRAM write */
	reg        vb_wr_r;
	reg [4:0]  vb_lane_r;
	reg [31:0] vb_idx_r, vb_inst_r;

	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys)
			vb_wr_r <= 1'b0;
		else if (sess_abort)
			vb_wr_r <= 1'b0;
		else
			vb_wr_r <= vb_valid && vb_ready;
	end

	always @(posedge clk) begin
		vb_lane_r <= vb_lane;
		vb_idx_r  <= vb_index;
		vb_inst_r <= vb_inst;
	end

	/* 32-entry LUTRAM storage for gl_VertexIndex and gl_InstanceIndex */
	(* ram_style = "distributed" *) reg [31:0] v_idx  [0:31];
	(* ram_style = "distributed" *) reg [31:0] v_inst [0:31];

	integer v_init_i;
	initial begin
		for (v_init_i = 0; v_init_i < 32; v_init_i = v_init_i + 1) begin
			v_idx[v_init_i]  = 32'd0;
			v_inst[v_init_i] = 32'd0;
		end
	end

	always @(posedge clk) begin
		if (vb_wr_r) begin
			v_idx[vb_lane_r]  <= vb_idx_r;
			v_inst[vb_lane_r] <= vb_inst_r;
		end
	end

	/* System input delivery FSM */
	reg [5:0] sys_cnt_ctrl;
	reg sys_active;
	reg [1:0] sys_active_b;
	reg sys_active_ctrl;

	wire sys_is_inst = sys_cnt_ctrl[0];
	wire [5:0] sys_cnt_ctrl_next;
	wire sc_ctrl_unused;
	am_add #(.W(6)) u_sys_cnt_ctrl (.a(sys_cnt_ctrl), .b(6'd0), .ci(1'b1),
		.s(sys_cnt_ctrl_next), .co(sc_ctrl_unused));

	reg [4:0] sys_lane_out;
	reg sys_is_inst_d;
	always @(posedge clk) begin
		sys_lane_out  <= sys_cnt_ctrl[5:1];
		sys_is_inst_d <= sys_is_inst;
	end

	wire [31:0] v_idx_rd_w  = v_idx[sys_lane_out];
	wire [31:0] v_inst_rd_w = v_inst[sys_lane_out];

	reg [31:0] v_idx_rd_r, v_inst_rd_r;
	reg [1:0] sys_is_inst_b;
	reg sys_is_inst_reg;
	reg [4:0] sys_lane_r;
	reg sys_active_d, sys_active_pipe, sys_active_prev;

	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			sys_active_d    <= 1'b0;
			sys_active_pipe <= 1'b0;
			sys_active_prev <= 1'b0;
		end else if (sess_abort) begin
			sys_active_d    <= 1'b0;
			sys_active_pipe <= 1'b0;
			sys_active_prev <= 1'b0;
		end else begin
			sys_active_d    <= sys_active;
			sys_active_pipe <= sys_active_d;
			sys_active_prev <= sys_active_pipe;
		end
	end

	always @(posedge clk) begin
		v_idx_rd_r      <= v_idx_rd_w;
		v_inst_rd_r     <= v_inst_rd_w;
		sys_is_inst_b   <= {2{sys_is_inst_d}};
		sys_is_inst_reg <= sys_is_inst_d;
		sys_lane_r      <= sys_lane_out;
	end

	wire [31:0] sys_data_pipe = {
		(sys_is_inst_b[1] ? v_inst_rd_r[31:16] : v_idx_rd_r[31:16]),
		(sys_is_inst_b[0] ? v_inst_rd_r[15:0]  : v_idx_rd_r[15:0])
	};
	wire [5:0] sys_reg_pipe = sys_is_inst_reg ? 6'd61 : 6'd60;

	/* Replicated Stage 0/1/c control FFs (4 groups for wide datapath CE fanout) */
	reg [3:0] s0_v_g, s1_v_g, c_v_g, s1_en_g;
	reg [1:0] c_i_g [0:3];
	reg [1:0] c_dst_g [0:3];
	reg c_v;
	reg [7:0] c_dst;
	reg [1:0] c_i, c_i_cvt;

	wire c_end = c_v && (c_i == c_dst[7:6]);
	wire c_ready = !c_v || c_end;
	wire s1_ready = !s1_v_g[0] || c_ready;
	wire s0_ready = !s0_v_g[0] || s1_ready;
	assign af_ready = s0_ready;

	wire [3:0] s0_take_d;
	wire [3:0] s1_take_g;
	wire [3:0] c_take_g;
	wire [3:0] c_en_g;
	genvar gg;
	generate
		for (gg = 0; gg < 4; gg = gg + 1) begin : g_pipe_ctrl
			assign s0_take_d[gg] = !s0_v_g[gg] || !s1_v_g[gg] || !c_v_g[gg] || (c_i_g[gg] == c_dst_g[gg]);
			assign s1_take_g[gg] = s0_v_g[gg] && (!s1_v_g[gg] || !c_v_g[gg] || (c_i_g[gg] == c_dst_g[gg]));
			assign c_take_g[gg]  = s1_v_g[gg] && (!c_v_g[gg] || (c_i_g[gg] == c_dst_g[gg]));
			assign c_en_g[gg]    = c_take_g[gg] && s1_en_g[gg];
		end
	endgenerate
	wire s0_take_v = af_valid && s0_take_d[0];

	/* Stage 0: capture af_* inputs */
	reg [127:0] s0_raw;
	reg [4:0] s0_lane;
	reg s0_oob;
	reg s0_last;
	reg [3:0] s0_attr_a, s0_attr_b;

	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			s0_v_g <= 4'd0;
		end else if (sess_abort) begin
			s0_v_g <= 4'd0;
		end else begin
			if (s0_take_v)
				s0_v_g <= 4'hF;
			else if (s1_take_g[0])
				s0_v_g <= 4'd0;
		end
	end

	always @(posedge clk) begin
		if (s0_take_d[0]) begin
			s0_lane   <= af_lane;
			s0_oob    <= af_oob;
			s0_last   <= af_last;
			s0_attr_a <= af_attr;
			s0_attr_b <= af_attr;
			s0_raw[31:0] <= af_raw[31:0];
		end
		if (s0_take_d[1]) s0_raw[63:32]  <= af_raw[63:32];
		if (s0_take_d[2]) s0_raw[95:64]  <= af_raw[95:64];
		if (s0_take_d[3]) s0_raw[127:96] <= af_raw[127:96];
	end

	/* Stage 1: state table lookup and legacy-to-GhciFormat mapping */
	wire [7:0] s_dst_val = s_dst[s0_attr_a];
	wire [7:0] s_vk_val  = s_vk[s0_attr_a];
	wire [3:0] s_fmt_val = s_fmt[s0_attr_b];
	wire       s_en_rd   = s_en[s0_attr_b];

	reg [7:0] leg_vk_w;
	always @(*) begin
		case (s_fmt_val)
		4'd0:    leg_vk_w = 8'h54; /* R32_SFLOAT */
		4'd1:    leg_vk_w = 8'h5C; /* R32G32_SFLOAT */
		4'd2:    leg_vk_w = 8'h64; /* R32G32B32_SFLOAT */
		4'd3:    leg_vk_w = 8'h6C; /* R32G32B32A32_SFLOAT */
		4'd4:    leg_vk_w = 8'h20; /* R8G8B8A8_UNORM */
		4'd5:    leg_vk_w = 8'h22; /* R8G8B8A8_UINT */
		4'd6:    leg_vk_w = 8'h3C; /* R16G16_SFLOAT */
		4'd7:    leg_vk_w = 8'h44; /* R16G16B16A16_SFLOAT */
		4'd8:    leg_vk_w = 8'h52; /* R32_UINT */
		4'd9:    leg_vk_w = 8'h5A; /* R32G32_UINT */
		default: leg_vk_w = 8'h00; /* reserved -> constant fill */
		endcase
	end
	wire [7:0] s_vk_eff_w = (s_vk_val != 8'd0) ? s_vk_val : leg_vk_w;

	reg [127:0] s1_raw;
	reg [4:0] s1_lane;
	reg s1_oob;
	reg s1_last;
	reg [7:0] s1_dst;
	reg [7:0] s1_vk_eff_0, s1_vk_eff_1;

	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			s1_v_g <= 4'd0;
		end else if (sess_abort) begin
			s1_v_g <= 4'd0;
		end else begin
			if (s1_take_g[0])
				s1_v_g <= 4'hF;
			else if (c_take_g[0])
				s1_v_g <= 4'd0;
		end
	end

	always @(posedge clk) begin
		if (s1_take_g[0]) begin
			s1_lane     <= s0_lane;
			s1_oob      <= s0_oob;
			s1_last     <= s0_last;
			s1_dst      <= s_dst_val;
			s1_en_g     <= {4{s_en_rd}};
			s1_vk_eff_0 <= s_vk_eff_w;
			s1_vk_eff_1 <= s_vk_eff_w;
			s1_raw[31:0] <= s0_raw[31:0];
		end
		if (s1_take_g[1]) s1_raw[63:32]  <= s0_raw[63:32];
		if (s1_take_g[2]) s1_raw[95:64]  <= s0_raw[95:64];
		if (s1_take_g[3]) s1_raw[127:96] <= s0_raw[127:96];
	end

	/* Stage c: unified atg_fmt_info lookup and atg_fmt_cvt feed */
	wire [67:0] raw_inf = atg_fmt_info(s1_vk_eff_0);
	(* rom_style = "distributed" *) wire [22:0] vk_feat = atg_fmt_feat(s1_vk_eff_1, 1'b0, 1'b0);
	wire vk_ok = vk_feat[21];

	wire [67:0] eff_inf = {
		raw_inf[67:9],
		s1_oob ? 3'd0 : raw_inf[8:6],
		raw_inf[5:1],
		raw_inf[0] && vk_ok
	};

	reg c_last;
	reg [127:0] c_raw;
	reg [4:0] c_lane;
	reg [67:0] c_inf;

	always @(posedge clk) begin
		if (c_en_g[0]) begin
			c_raw[31:0] <= s1_raw[31:0];
			c_lane      <= s1_lane;
			c_last      <= s1_last;
			c_dst       <= s1_dst;
			c_dst_g[0]  <= s1_dst[7:6];
			c_dst_g[1]  <= s1_dst[7:6];
			c_dst_g[2]  <= s1_dst[7:6];
			c_dst_g[3]  <= s1_dst[7:6];
		end
		if (c_en_g[1]) begin
			c_raw[63:32] <= s1_raw[63:32];
			c_inf[22:0]  <= eff_inf[22:0];
		end
		if (c_en_g[2]) begin
			c_raw[95:64] <= s1_raw[95:64];
			c_inf[45:23] <= eff_inf[45:23];
		end
		if (c_en_g[3]) begin
			c_raw[127:96] <= s1_raw[127:96];
			c_inf[67:46]  <= eff_inf[67:46];
		end
	end

	wire [31:0] cvt_out;
	(* ram_style = "distributed", rom_style = "distributed" *)
	atg_fmt_cvt #(.VERTEX_ONLY(1)) u_cvt (
		.clk(clk),
		.rst_n(rst_n),
		.i_raw(c_raw),
		.i_inf(c_inf),
		.i_k(c_i_cvt),
		.i_sten(1'b0),
		.o_val(cvt_out)
	);

	/* Component register index and increment */
	wire [5:0] reg_c;
	wire [1:0] c_i_next;
	wire rc_co_unused, cn_co_unused;
	am_add #(.W(6)) u_reg (.a(c_dst[5:0]), .b({4'd0, c_i}), .ci(1'b0),
		.s(reg_c), .co(rc_co_unused));
	am_add #(.W(2)) u_c_i (.a(c_i), .b(2'd0), .ci(1'b1), .s(c_i_next), .co(cn_co_unused));

	always @(posedge clk or posedge rst_c) begin
		if (rst_c) begin
			c_v <= 1'b0;
			c_v_g <= 4'd0;
			c_i <= 2'd0;
			c_i_cvt <= 2'd0;
			c_i_g[0] <= 2'd0;
			c_i_g[1] <= 2'd0;
			c_i_g[2] <= 2'd0;
			c_i_g[3] <= 2'd0;
		end else if (sess_abort) begin
			c_v <= 1'b0;
			c_v_g <= 4'd0;
		end else begin
			if (c_v) begin
				c_i <= c_i_next;
				c_i_cvt <= c_i_next;
				c_i_g[0] <= c_i_next;
				c_i_g[1] <= c_i_next;
				c_i_g[2] <= c_i_next;
				c_i_g[3] <= c_i_next;
			end
			if (c_end) begin
				c_v <= 1'b0;
				c_v_g <= 4'd0;
			end
			if (c_en_g[0]) begin
				c_v <= 1'b1;
				c_v_g <= 4'hF;
				c_i <= 2'd0;
				c_i_cvt <= 2'd0;
				c_i_g[0] <= 2'd0;
				c_i_g[1] <= 2'd0;
				c_i_g[2] <= 2'd0;
				c_i_g[3] <= 2'd0;
			end
		end
	end

	/* 7-stage pipeline metadata shift registers matching u_cvt latency */
	reg [6:0] p_v;
	reg [41:0] p_reg;
	reg [34:0] p_lane;
	reg [6:0] p_fin;

	wire in_fin = (c_end && c_last) || (c_take_g[0] && !s1_en_g[0] && s1_last);

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			p_v <= 7'd0;
			p_fin <= 7'd0;
		end else if (sess_abort) begin
			p_v <= 7'd0;
			p_fin <= 7'd0;
		end else begin
			p_v <= {p_v[5:0], c_v};
			p_fin <= {p_fin[5:0], in_fin};
		end
	end

	always @(posedge clk) begin
		p_reg <= {p_reg[35:0], reg_c};
		p_lane <= {p_lane[29:0], c_lane};
	end

	wire [5:0] out_reg = p_reg[41:36];
	wire [4:0] out_lane = p_lane[34:30];

	reg vb_seen;
	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys)
			vb_seen <= 1'b0;
		else if (sess_abort)
			vb_seen <= 1'b0;
		else if (vb_valid && vb_ready)
			vb_seen <= 1'b1;
		else if (conv_done)
			vb_seen <= 1'b0;
	end

	wire sys_start = p_fin[6] & vb_seen;

`ifdef CFG_HAS_STG
	/* NPHYS-lane beat coalescer: packs consecutive lanes of the same (reg, lane_group)
	 * into one BEAT_W beat on Link (1) so SU RF writes up to NPHYS lanes per cycle. */
	localparam integer LMOD_W = (NPHYS > 1) ? $clog2(NPHYS) : 1;
	wire in_we_nxt = sys_active_pipe || p_v[6];
	wire [5:0] in_reg_nxt  = sys_active_ctrl ? sys_reg_pipe : out_reg;
	wire [4:0] in_lane_nxt = sys_active_ctrl ? sys_lane_r : out_lane;
	wire [31:0] in_word_nxt = {
		sys_active_b[1] ? sys_data_pipe[31:16] : cvt_out[31:16],
		sys_active_b[0] ? sys_data_pipe[15:0]  : cvt_out[15:0]
	};
	reg buf_v;
	reg [5:0] buf_reg;
	reg [4:0] buf_lgrp;
	reg [NPHYS-1:0] buf_lmask;
	reg [BEAT_W-1:0] buf_data;
	reg conv_done_pend;

	wire [LMOD_W-1:0] in_lmod = in_lane_nxt[LMOD_W-1:0];
	wire [4:0] in_lgrp = {in_lane_nxt[4:LMOD_W], {LMOD_W{1'b0}}};
	wire can_merge = buf_v && in_we_nxt && (in_reg_nxt == buf_reg) &&
		(in_lgrp == buf_lgrp) && !buf_lmask[in_lmod];
	wire grp_full = can_merge && (in_lmod == {LMOD_W{1'b1}});
	wire need_flush = buf_v && (!in_we_nxt || !can_merge || grp_full);

	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			vl_we <= 1'b0;
			conv_done <= 1'b0;
			sys_active <= 1'b0;
			sys_active_b <= 2'd0;
			sys_active_ctrl <= 1'b0;
			sys_cnt_ctrl <= 6'd0;
			buf_v <= 1'b0;
			buf_reg <= 6'd0;
			buf_lgrp <= 5'd0;
			buf_lmask <= {NPHYS{1'b0}};
			buf_data <= {BEAT_W{1'b0}};
			conv_done_pend <= 1'b0;
		end else if (sess_abort) begin
			vl_we <= 1'b0;
			conv_done <= 1'b0;
			sys_active <= 1'b0;
			sys_active_b <= 2'd0;
			sys_active_ctrl <= 1'b0;
			sys_cnt_ctrl <= 6'd0;
			buf_v <= 1'b0;
			buf_lmask <= {NPHYS{1'b0}};
			conv_done_pend <= 1'b0;
		end else begin
			conv_done <= 1'b0;
			if (sys_active)
				sys_cnt_ctrl <= sys_cnt_ctrl_next;
			else if (sys_start)
				sys_cnt_ctrl <= 6'd0;

			if (sys_active) begin
				if (sys_cnt_ctrl == 6'd63)
					sys_active <= 1'b0;
			end else if (p_fin[6]) begin
				if (sys_start)
					sys_active <= 1'b1;
				else
					conv_done_pend <= 1'b1;
			end

			sys_active_b    <= {2{sys_active_d}};
			sys_active_ctrl <= sys_active_d;

			if (!sys_active_pipe && sys_active_prev)
				conv_done_pend <= 1'b1;

			/* Beat coalescer output */
			if (need_flush) begin
				vl_we <= 1'b1;
				vl_reg <= buf_reg;
				vl_lane <= buf_lgrp;
				for (bl = 0; bl < NPHYS; bl = bl + 1) begin
					if (grp_full && (bl[LMOD_W-1:0] == in_lmod)) begin
						vl_lmask[bl] <= 1'b1;
						vl_data[bl*32 +: 32] <= in_word_nxt;
					end else begin
						vl_lmask[bl] <= buf_lmask[bl];
						vl_data[bl*32 +: 32] <= buf_data[bl*32 +: 32];
					end
				end
			end else begin
				vl_we <= 1'b0;
			end

			/* Beat coalescer buffer update */
			if (grp_full) begin
				buf_v <= 1'b0;
				buf_lmask <= {NPHYS{1'b0}};
			end else if (can_merge) begin
				buf_lmask[in_lmod] <= 1'b1;
				buf_data[in_lmod*32 +: 32] <= in_word_nxt;
			end else if (in_we_nxt) begin
				buf_v <= 1'b1;
				buf_reg <= in_reg_nxt;
				buf_lgrp <= in_lgrp;
				buf_lmask <= ({{(NPHYS-1){1'b0}}, 1'b1} << in_lmod);
				buf_data[in_lmod*32 +: 32] <= in_word_nxt;
			end else if (need_flush) begin
				buf_v <= 1'b0;
				buf_lmask <= {NPHYS{1'b0}};
			end

			if (conv_done_pend && !in_we_nxt && (!buf_v || grp_full || need_flush)) begin
				conv_done <= 1'b1;
				conv_done_pend <= 1'b0;
			end
		end
	end
	integer bl;
`else
	always @(posedge clk or posedge rst_sys) begin
		if (rst_sys) begin
			vl_we <= 1'b0;
			conv_done <= 1'b0;
			sys_active <= 1'b0;
			sys_active_b <= 2'd0;
			sys_active_ctrl <= 1'b0;
			sys_cnt_ctrl <= 6'd0;
		end else if (sess_abort) begin
			vl_we <= 1'b0;
			conv_done <= 1'b0;
			sys_active <= 1'b0;
			sys_active_b <= 2'd0;
			sys_active_ctrl <= 1'b0;
			sys_cnt_ctrl <= 6'd0;
		end else begin
			conv_done <= 1'b0;
			if (sys_active)
				sys_cnt_ctrl <= sys_cnt_ctrl_next;
			else if (sys_start)
				sys_cnt_ctrl <= 6'd0;

			if (sys_active) begin
				if (sys_cnt_ctrl == 6'd63)
					sys_active <= 1'b0;
			end else if (p_fin[6]) begin
				if (sys_start)
					sys_active <= 1'b1;
				else
					conv_done <= 1'b1;
			end

			sys_active_b    <= {2{sys_active_d}};
			sys_active_ctrl <= sys_active_d;

			if (sys_active_pipe) begin
				vl_we <= 1'b1;
			end else begin
				if (!sys_active_pipe && sys_active_prev)
					conv_done <= 1'b1;
				vl_we <= p_v[6];
			end
		end
	end

	always @(posedge clk) begin
		vl_reg <= sys_active_ctrl ? sys_reg_pipe : out_reg;
		vl_lane <= sys_active_ctrl ? sys_lane_r : out_lane;
		vl_data[15:0]  <= sys_active_b[0] ? sys_data_pipe[15:0]  : cvt_out[15:0];
		vl_data[31:16] <= sys_active_b[1] ? sys_data_pipe[31:16] : cvt_out[31:16];
	end
`endif

	wire unused_ok = &{1'b0, st_wdata_r[23:20], st_wdata_r[15:8], s_off[8:5],
		so_bo_unused, vk_feat[22], vk_feat[20:0], sc_ctrl_unused,
		rc_co_unused, cn_co_unused};
endmodule

`default_nettype wire
